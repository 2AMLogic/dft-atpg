#!/usr/bin/env python3
"""Clean-room MIT licence guard, run by CI on every pull request.

Two checks, both described for contributors in CONTRIBUTING.md:

1. `LICENSE` and `dft-atpg/LICENSE` are tracked regular files whose bytes hash
   to the reviewed MIT text. The baseline is a constant in this file, so
   editing both licences identically still fails.
2. No tracked file carries a GPL/LGPL/AGPL licence declaration or says it was
   copied or imported from a third-party ATPG tool. Every path `git ls-files`
   reports is scanned, so a newly added file is covered wherever it lands.

A text scan flags declared provenance only. It cannot show that undeclared
text is original, which is why review of provenance records stays mandatory.

Exit status: 0 clean, 1 findings, 2 the check could not run.
"""

from __future__ import annotations

import argparse
import bisect
import fnmatch
import hashlib
import os
import re
import subprocess
import sys
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

MIT_LICENCE_SHA256 = "721f4ce18acb00e7641fe083b619ca06437aeff9f3ddd13244dd151b55ba4f72"
LICENCE_FILES = ("LICENSE", "dft-atpg/LICENSE")

# Files whose text is not scanned, each for a stated reason. Patterns are
# matched against the whole repository-relative path; `*` also spans `/`.
EXEMPT_PATHS = (
    ("CONTRIBUTING.md", "the clean-room policy, which names what is prohibited"),
    (
        "docs/specs/*.md",
        "spec-route specifications, which record their source's licence",
    ),
    ("docs/sources.md", "the spec-route source register"),
    ("scripts/check-licence.py", "this guard's pattern definitions"),
    ("scripts/test_check_licence.py", "this guard's synthetic test inputs"),
)

REGULAR_FILE_MODES = ("100644", "100755")
DEFAULT_MAX_DIAGNOSTICS = 100
EXCERPT_CHARS = 80

_GPL_ABBR = r"(?<![a-z])(?:agpl|lgpl|gpl)(?:v\d|(?![a-z]))"
_GPL = rf"(?:gnu )?(?:(?:(?:lesser|library|affero) )?general public licen[sc]e|{_GPL_ABBR})"
# A third-party origin: a tool the policy names, a copyleft licence family, or
# an unnamed tool of the same kind. `Fault` the tool is told from the ordinary
# word, and from this crate's own types, by its capital plus a tool noun or a
# repository-slug position. "External" is left out on purpose: it is the
# policy's own word for a permitted black-box oracle.
_THIRD_PARTY = (
    r"(?:atalanta"
    r"|(?<![a-z])(?-i:Fault) (?:tool|toolchain|repo|repository|distribution|dft|project)\b"
    r"|(?<=/)(?-i:Fault)\b"
    rf"|{_GPL_ABBR}|(?<![a-z])copyleft"
    r"|(?<![a-z])(?:third[- ]party|another|proprietary|commercial) (?:[\w-]+ ){0,2}?"
    r"(?:tools?|atpg|simulators?|test ?suites?|benchmark suites?)\b)"
)
_ARTICLES = r"(?:(?:the|an?|its|their|upstream|original|official) )*"
_COPY_VERBS = (
    r"(?:copied|imported|taken|lifted|borrowed|vendored|ported|transliterated|translated"
    r"|transcribed|adapted|downloaded)"
)
_ORIGIN_KEYS = (
    r"(?:source|origin|origin(?:al)?[-_ ]file|provenance|upstream|based[-_ ]on"
    r"|(?:imported|copied|taken|vendored|adapted|ported)[-_ ]from)"
)


@dataclass(frozen=True)
class Rule:
    rule_id: str
    pattern: re.Pattern[str]
    problem: str
    remedy: str


def _rule(rule_id: str, pattern: str, problem: str, remedy: str) -> Rule:
    return Rule(rule_id, re.compile(pattern, re.IGNORECASE), problem, remedy)


_REMOVE = "remove the copyleft-licensed text; its behaviour can only enter through the spec route"
_REWORD = (
    "remove the copied material; if this instead records an original construction, a "
    "published citation or a black-box oracle run, word it as CONTRIBUTING.md describes"
)
PROSE_RULES = (
    _rule(
        "copyleft-grant",
        r"\bunder (?:the |an? )?(?:terms (?:and conditions )?of )?"
        rf"(?:(?:either )?version [\d.]+ (?:only )?of )?(?:the )?{_GPL}",
        "licence notice grants use under a GPL-family licence",
        _REMOVE,
    ),
    _rule(
        "third-party-copy",
        rf"(?<![a-z]){_COPY_VERBS}(?: (?:verbatim|directly|unmodified|unchanged|wholesale|as[- ]is))? from "
        rf"{_ARTICLES}(?:[^\s;!?]*[^\s.,;:!?] ){{0,2}}?\S*?{_THIRD_PARTY}",
        "text says it was copied or imported from a third-party tool",
        _REWORD,
    ),
)

_SPDX_ID = r"(?:DocumentRef-[\w.-]+:)?[a-z0-9][\w.+-]*"
# Consume whole leading expression terms and their optional exceptions. The
# match group points to the offending term even in a long expression.
_LICENCE_VALUE = (
    rf"[\[( ]*(?:{_SPDX_ID}(?: WITH {_SPDX_ID})?[) ]*(?<![\w.+-])(?:AND|OR)\b[ (]*)*"
    rf"({_GPL}[\w.+-]*)"
)
FIELD_RULES = {
    "spdx": _rule(
        "spdx-copyleft",
        _LICENCE_VALUE,
        "SPDX tag names a GPL-family licence",
        _REMOVE,
    ),
    "licence": _rule(
        "copyleft-licence-field",
        _LICENCE_VALUE,
        "licence field declares a GPL-family licence",
        _REMOVE,
    ),
    "origin": _rule(
        "third-party-origin",
        rf"({_ARTICLES}\S*?{_THIRD_PARTY})",
        "origin field names a third-party tool",
        _REWORD,
    ),
}
_FIELD_HEADER = re.compile(
    r"(?<![\w.-])(?:"
    r"(?P<spdx>spdx-license-identifier *:)"
    r"|(?P<licence>[\"']?@?licen[sc]e(?:[-_ ]?(?:id|name|expression|type))?[\"']?"
    r"(?: *[:=]|(?<=@licen[sc]e) +))"
    rf"|(?P<origin>[\"'`*_]*{_ORIGIN_KEYS}[\"'`*_]* *[:=]))",
    re.IGNORECASE,
)


@dataclass(frozen=True, order=True)
class Finding:
    path: str
    line: int  # 0 when the finding is about the file as a whole.
    rule_id: str
    message: str

    def render(self) -> str:
        location = f"{self.path}:{self.line}" if self.line else self.path
        return f"{location}: [{self.rule_id}] {self.message}"


class GuardError(Exception):
    """The check could not run; distinct from a finding."""


_COMMENT_LEADER = re.compile(
    r"^\s*(?:(?://+[!/]?|/\*+|\*+/?|#+!?|;+|--+|%+|<!--+)\s*)*"
)
_WHITESPACE = re.compile(r"\s+")
_LINE_COMMENT = re.compile(r"//[/!]*|#+!?|;+|--+|%+|\*(?=\s|$)")
_RECORD_START = re.compile(
    r"[-*+>#]\s|\d+[.)]\s|\||"
    r"[\"'`*_]*[a-z][\w-]*(?:\s+[\w-]+)*[\"'`*_]*\s*(?:=|:(?!//|LicenseRef-))",
    re.IGNORECASE,
)
_VALUE_END = re.compile(r"[,\"'|;]|\*/|-->")


def field_records(
    raw_lines: list[str], lines: list[str]
) -> Iterator[tuple[int, list[str]]]:
    """Group a field's opening line and its continuation within a comment."""
    start, parts = 0, []
    previous_marker = block_end = ""
    for number, (raw, line) in enumerate(zip(raw_lines, lines), start=1):
        content = raw.lstrip()
        in_block = bool(block_end)
        if not in_block:
            if content.startswith("/*"):
                block_end = "*/"
            elif content.startswith("<!--"):
                block_end = "-->"
        marker = block_end
        if marker:
            if in_block and marker == "*/":
                content = content.removeprefix("*").lstrip()
            continues = in_block
        else:
            comment = _LINE_COMMENT.match(content)
            if comment:
                marker = comment.group()
                content = content[comment.end() :].lstrip()
            continues = bool(marker) and marker == previous_marker

        has_field = _FIELD_HEADER.search(line) is not None
        if parts and (
            not line or not continues or has_field or _RECORD_START.match(content)
        ):
            yield start, parts
            parts = []
        if has_field:
            start, parts = number, [line]
        elif parts:
            parts.append(line)

        if block_end and block_end in raw:
            block_end = ""
        previous_marker = marker
    if parts:
        yield start, parts


def field_value(text: str) -> str:
    text = text.lstrip(" `*_")
    if text.startswith(('"', "'")):
        return text[1:].partition(text[0])[0].lstrip()
    return _VALUE_END.split(text, maxsplit=1)[0]


def exemption_reason(path: str) -> str | None:
    for pattern, reason in EXEMPT_PATHS:
        if fnmatch.fnmatchcase(path, pattern):
            return reason
    return None


def tracked_files(repo: Path) -> dict[str, str]:
    """Map each tracked path to its index mode, from `git ls-files`."""
    try:
        top = subprocess.run(
            ["git", "-C", str(repo), "rev-parse", "--show-toplevel"],
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError as error:
        raise GuardError(f"cannot run git: {error}") from error
    if top.returncode != 0 or Path(top.stdout.strip()).resolve() != repo.resolve():
        raise GuardError(f"{repo} is not the top level of a git work tree")
    listing = subprocess.run(
        ["git", "-C", str(repo), "ls-files", "--stage", "-z"],
        capture_output=True,
        check=False,
    )
    if listing.returncode != 0:
        raise GuardError(f"git ls-files failed: {os.fsdecode(listing.stderr).strip()}")
    modes: dict[str, str] = {}
    for record in listing.stdout.split(b"\0"):
        if record:
            meta, _, raw_path = record.partition(b"\t")
            modes[os.fsdecode(raw_path)] = meta.split()[0].decode()
    return modes


def check_licence_files(repo: Path, modes: dict[str, str]) -> list[Finding]:
    findings = []
    for rel in LICENCE_FILES:
        path = repo / rel
        if (
            modes.get(rel) not in REGULAR_FILE_MODES
            or path.is_symlink()
            or not path.is_file()
        ):
            findings.append(
                Finding(
                    rel,
                    0,
                    "licence-missing",
                    "required MIT licence is missing, untracked or not a regular file; "
                    f"restore it with `git checkout origin/main -- {rel}`",
                )
            )
            continue
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        if digest != MIT_LICENCE_SHA256:
            findings.append(
                Finding(
                    rel,
                    0,
                    "licence-modified",
                    f"SHA-256 {digest} differs from the known-good MIT baseline "
                    f"{MIT_LICENCE_SHA256}; restore it with `git checkout origin/main -- {rel}`",
                )
            )
    return findings


def scan_text(path: str, text: str) -> list[Finding]:
    """Apply the prose and declaration rules with comment leaders removed."""
    raw_lines = text.split("\n")
    lines = [
        _WHITESPACE.sub(" ", _COMMENT_LEADER.sub("", raw)).strip() for raw in raw_lines
    ]
    starts, offset = [], 0
    for line in lines:
        starts.append(offset)
        offset += len(line) + 1
    joined = " ".join(lines)

    found: dict[tuple[int, str], Finding] = {}

    def record(rule: Rule, line: int, excerpt: str) -> None:
        if len(excerpt) > EXCERPT_CHARS:
            excerpt = excerpt[: EXCERPT_CHARS - 3] + "..."
        message = f'{rule.problem}: "{excerpt}"; {rule.remedy}'
        found.setdefault(
            (line, rule.rule_id), Finding(path, line, rule.rule_id, message)
        )

    for rule in PROSE_RULES:
        for match in rule.pattern.finditer(joined):
            record(rule, bisect.bisect_right(starts, match.start()), match.group())
    for number, parts in field_records(raw_lines, lines):
        headers = list(_FIELD_HEADER.finditer(parts[0]))
        declaration = " ".join(parts)
        for index, header in enumerate(headers):
            end = (
                headers[index + 1].start()
                if index + 1 < len(headers)
                else len(declaration)
            )
            rule = FIELD_RULES[header.lastgroup]
            match = rule.pattern.match(field_value(declaration[header.end() : end]))
            if match:
                record(rule, number, f"{header.group().strip()} {match.group(1)}")
    return list(found.values())


def run(repo: Path) -> tuple[list[Finding], int, int]:
    """Return the sorted findings and the counts of scanned and exempt files."""
    modes = tracked_files(repo)
    findings = check_licence_files(repo, modes)
    scanned = exempt = 0
    for rel in sorted(modes):
        path = repo / rel
        if (
            modes[rel] not in REGULAR_FILE_MODES
            or path.is_symlink()
            or not path.is_file()
        ):
            continue
        if exemption_reason(rel) is not None:
            exempt += 1
            continue
        scanned += 1
        findings.extend(
            scan_text(rel, path.read_bytes().decode("utf-8", errors="replace"))
        )
    return sorted(findings), scanned, exempt


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument(
        "--repo",
        type=Path,
        default=Path(__file__).resolve().parent.parent,
        help="top level of the git work tree to check (default: this repository)",
    )
    parser.add_argument(
        "--max-diagnostics",
        type=int,
        default=DEFAULT_MAX_DIAGNOSTICS,
        metavar="N",
        help=f"print at most N findings (default: {DEFAULT_MAX_DIAGNOSTICS}); the total is always reported",
    )
    args = parser.parse_args(argv)
    if args.max_diagnostics < 1:
        parser.error("--max-diagnostics must be at least 1")
    # Matched text is echoed back, so it must print under any locale.
    sys.stdout.reconfigure(errors="backslashreplace")

    try:
        findings, scanned, exempt = run(args.repo)
    except GuardError as error:
        print(f"licence check: ERROR - {error}", file=sys.stderr)
        return 2

    coverage = f"{scanned} tracked file(s) scanned, {exempt} exempt policy, specification and guard file(s)"
    if not findings:
        print(
            f"licence check: OK - both MIT licence files match the baseline; {coverage}"
        )
        return 0
    for finding in findings[: args.max_diagnostics]:
        print(finding.render())
    hidden = len(findings) - args.max_diagnostics
    if hidden > 0:
        print(
            f"... {hidden} more finding(s) not shown; raise --max-diagnostics to list them"
        )
    files = len({finding.path for finding in findings})
    print(
        f"licence check: FAILED - {len(findings)} finding(s) in {files} file(s); {coverage}"
    )
    print(
        "See CONTRIBUTING.md, sections 'The licence check' and 'Recording provenance'."
    )
    return 1


if __name__ == "__main__":
    sys.exit(main())
