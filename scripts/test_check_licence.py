#!/usr/bin/env python3
"""Tests for the clean-room MIT licence guard, `scripts/check-licence.py`.

Every intentionally prohibited input is written into a disposable git
repository under the system temporary directory, never into this tree. The
string literals below are those synthetic inputs, which is why this one file
is exempt from the scan it tests.

Run with `python3 scripts/test_check_licence.py`.
"""

from __future__ import annotations

import hashlib
import importlib.util
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
GUARD = REPO_ROOT / "scripts" / "check-licence.py"
LICENCE_FILES = ("LICENSE", "dft-atpg/LICENSE")
PINNED_MIT_SHA256 = "721f4ce18acb00e7641fe083b619ca06437aeff9f3ddd13244dd151b55ba4f72"


def run_guard(repo: Path, *args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(GUARD), "--repo", str(repo), *args],
        capture_output=True,
        text=True,
        check=False,
    )


class DisposableRepo:
    """A throwaway git repository holding the two known-good MIT licences."""

    def __init__(self) -> None:
        self._tmp = tempfile.TemporaryDirectory(prefix="licence-guard-test-")
        self.root = Path(self._tmp.name)
        self.git("init", "-q")
        for rel in LICENCE_FILES:
            self.write(rel, (REPO_ROOT / rel).read_bytes())

    def git(self, *args: str) -> None:
        subprocess.run(
            ["git", "-C", str(self.root), *args], check=True, capture_output=True
        )

    def write(self, rel: str, content: str | bytes, *, track: bool = True) -> None:
        path = self.root / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content.encode() if isinstance(content, str) else content)
        if track:
            self.git("add", "--", rel)

    def close(self) -> None:
        self._tmp.cleanup()


class GuardTestCase(unittest.TestCase):
    def setUp(self) -> None:
        self.repo = DisposableRepo()
        self.addCleanup(self.repo.close)

    def assert_passes(self) -> None:
        result = run_guard(self.repo.root)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("licence check: OK", result.stdout)

    def assert_fails(self, *expected: str) -> str:
        """The guard exits 1 and its output contains every `expected` string."""
        result = run_guard(self.repo.root)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("licence check: FAILED", result.stdout)
        for text in expected:
            self.assertIn(text, result.stdout)
        return result.stdout


class LicenceFileTests(GuardTestCase):
    def test_clean_repository_passes(self) -> None:
        self.assert_passes()

    def test_baseline_is_pinned_to_the_reviewed_mit_text(self) -> None:
        spec = importlib.util.spec_from_file_location("check_licence", GUARD)
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        self.addCleanup(sys.modules.pop, spec.name, None)
        spec.loader.exec_module(module)
        self.assertEqual(module.MIT_LICENCE_SHA256, PINNED_MIT_SHA256)
        self.assertEqual(module.LICENCE_FILES, LICENCE_FILES)
        for rel in LICENCE_FILES:
            digest = hashlib.sha256((REPO_ROOT / rel).read_bytes()).hexdigest()
            self.assertEqual(digest, PINNED_MIT_SHA256, rel)

    def test_modified_root_licence_fails(self) -> None:
        self.repo.write(
            "LICENSE", (REPO_ROOT / "LICENSE").read_text() + "\nExtra clause.\n"
        )
        output = self.assert_fails("LICENSE: [licence-modified]")
        self.assertNotIn("dft-atpg/LICENSE: [", output)

    def test_modified_crate_licence_fails(self) -> None:
        text = (REPO_ROOT / "LICENSE").read_text().replace("2026", "2027")
        self.repo.write("dft-atpg/LICENSE", text)
        output = self.assert_fails("dft-atpg/LICENSE: [licence-modified]")
        self.assertNotIn("\nLICENSE: [", "\n" + output)

    def test_identically_modified_licences_both_fail(self) -> None:
        text = (
            (REPO_ROOT / "LICENSE")
            .read_text()
            .replace("MIT License", "Some Other License")
        )
        for rel in LICENCE_FILES:
            self.repo.write(rel, text)
        self.assert_fails(
            "LICENSE: [licence-modified]",
            "dft-atpg/LICENSE: [licence-modified]",
            PINNED_MIT_SHA256,
        )

    def test_missing_root_licence_fails(self) -> None:
        self.repo.git("rm", "-q", "-f", "--", "LICENSE")
        self.assert_fails("LICENSE: [licence-missing]")

    def test_missing_crate_licence_fails(self) -> None:
        self.repo.git("rm", "-q", "-f", "--", "dft-atpg/LICENSE")
        self.assert_fails("dft-atpg/LICENSE: [licence-missing]")

    def test_untracked_licence_fails(self) -> None:
        self.repo.git("rm", "-q", "--cached", "--", "LICENSE")
        self.assertTrue((self.repo.root / "LICENSE").is_file())
        self.assert_fails("LICENSE: [licence-missing]")

    def test_licence_deleted_from_the_work_tree_fails(self) -> None:
        (self.repo.root / "dft-atpg/LICENSE").unlink()
        self.assert_fails("dft-atpg/LICENSE: [licence-missing]")


class CopyleftHeaderTests(GuardTestCase):
    def test_spdx_gpl_header_in_rust_source_fails(self) -> None:
        self.repo.write(
            "dft-atpg/src/podem.rs",
            "// SPDX-License-Identifier: GPL-3.0-or-later\n\npub fn backtrace() {}\n",
        )
        self.assert_fails("dft-atpg/src/podem.rs:1: [spdx-copyleft]")

    def test_spdx_lgpl_and_agpl_headers_fail(self) -> None:
        self.repo.write(
            "tools/sim.py",
            "#!/usr/bin/env python3\n# SPDX-License-Identifier: LGPL-2.1-only\n",
        )
        self.repo.write(
            "tools/web.js", "/* SPDX-License-Identifier: (MIT OR AGPL-3.0) */\n"
        )
        self.assert_fails(
            "tools/sim.py:2: [spdx-copyleft]", "tools/web.js:1: [spdx-copyleft]"
        )

    def test_gnu_notice_wrapped_over_comment_lines_fails(self) -> None:
        self.repo.write(
            "dft-atpg/src/fsim.c",
            "/*\n"
            " * This program is free software; you can redistribute it and/or modify\n"
            " * it under the terms of the GNU General Public\n"
            " * License as published by the Free Software Foundation.\n"
            " */\n",
        )
        self.assert_fails("dft-atpg/src/fsim.c:3: [copyleft-grant]")

    def test_short_form_grants_fail(self) -> None:
        self.repo.write(
            "a.v", "// This file is released under the GPLv2.\nmodule a; endmodule\n"
        )
        self.repo.write(
            "b.v", "// Licensed under the GNU Lesser General Public License v2.1\n"
        )
        self.repo.write("c.v", "// Distributed under the terms of the GNU AGPL.\n")
        self.assert_fails(
            "a.v:1: [copyleft-grant]",
            "b.v:1: [copyleft-grant]",
            "c.v:1: [copyleft-grant]",
        )

    def test_copyleft_licence_fields_fail(self) -> None:
        self.repo.write(
            "tools/gen/Cargo.toml",
            '[package]\nname = "gen"\nlicense = "GPL-3.0-only"\n',
        )
        self.repo.write(
            "tools/web/package.json",
            '{\n  "name": "web",\n  "license": "AGPL-3.0"\n}\n',
        )
        self.repo.write("tests/fixtures/c17.bench", "# License: LGPL-2.1\nINPUT(1)\n")
        self.assert_fails(
            "tools/gen/Cargo.toml:3: [copyleft-licence-field]",
            "tools/web/package.json:3: [copyleft-licence-field]",
            "tests/fixtures/c17.bench:1: [copyleft-licence-field]",
        )

    def test_later_copyleft_terms_in_expressions_fail(self) -> None:
        self.repo.write(
            "tools/gen/Cargo.toml", '[package]\nlicense = "MIT AND GPL-2.0-only"\n'
        )
        self.repo.write(
            "tests/fixtures/c17.bench",
            "# License: (Apache-2.0 WITH LLVM-exception OR (MIT AND LGPL-2.1-only))\n",
        )
        self.repo.write(
            "src/long.rs",
            "// SPDX-License-Identifier: " + "Apache-2.0 AND " * 20 + "AGPL-3.0-only\n",
        )
        self.assert_fails(
            "tools/gen/Cargo.toml:2: [copyleft-licence-field]",
            "tests/fixtures/c17.bench:1: [copyleft-licence-field]",
            "src/long.rs:1: [spdx-copyleft]",
            "AGPL-3.0-only",
        )

    def test_wrapped_licence_fields_fail_at_the_opening_line(self) -> None:
        self.repo.write(
            "f/a.bench",
            "# fixture\n# License: GNU Lesser General Public\n# License, version 2.1\n",
        )
        self.repo.write(
            "f/b.c", "/* SPDX-License-Identifier: MIT OR\n * GPL-3.0-only\n */\n"
        )
        self.repo.write(
            "f/c.v", "// License: (MIT OR\n// LGPL-2.1-only)\nmodule c; endmodule\n"
        )
        self.assert_fails(
            "f/a.bench:2: [copyleft-licence-field]",
            "f/b.c:1: [spdx-copyleft]",
            "f/c.v:1: [copyleft-licence-field]",
        )

    def test_licence_expressions_end_at_the_value_boundary(self) -> None:
        self.repo.write(
            "f/a.json", '{"license": "MIT OR ISC", "note": "GPL-3.0-only"}\n'
        )
        self.repo.write(
            "f/b.bench",
            "# License: MIT\n# Note: GPL-3.0-only is mentioned in the policy.\n",
        )
        self.repo.write(
            "f/c.rs", "// SPDX-License-Identifier: MIT; policy mentions GPL-3.0-only\n"
        )
        self.assert_passes()

    def test_permissive_declarations_pass(self) -> None:
        self.repo.write("a.rs", "// SPDX-License-Identifier: MIT\n")
        self.repo.write("b.rs", "// SPDX-License-Identifier: MIT OR Apache-2.0\n")
        self.repo.write("c.rs", "// SPDX-License-Identifier: BSD-3-Clause\n")
        self.repo.write(
            "Cargo.toml",
            '[workspace.package]\nlicense = "(Apache-2.0 WITH LLVM-exception) OR MIT"\n',
        )
        self.repo.write(
            "d.rs", "// SPDX-License-Identifier: " + "Apache-2.0 AND " * 20 + "MIT\n"
        )
        self.assert_passes()

    def test_naming_a_copyleft_licence_in_prose_passes(self) -> None:
        self.repo.write(
            "dft-atpg/tests/oracle.rs",
            "//! Atalanta (GPL) and any GPL/LGPL/AGPL engine are run only as\n"
            "//! external black-box binaries; nobody writing this crate reads them.\n",
        )
        self.repo.write(
            "README.md", "No GPL, LGPL or AGPL code enters this MIT repository.\n"
        )
        self.assert_passes()


class FixtureProvenanceTests(GuardTestCase):
    def test_fixture_copied_from_a_named_tool_fails(self) -> None:
        self.repo.write(
            "dft-atpg/tests/fixtures/c17.bench",
            "# c17\n# copied from Atalanta\nINPUT(1)\nOUTPUT(22)\n",
        )
        self.assert_fails("dft-atpg/tests/fixtures/c17.bench:2: [third-party-copy]")

    def test_copy_statement_wrapped_over_comment_lines_fails(self) -> None:
        self.repo.write(
            "dft-atpg/tests/fixtures/s27.v",
            "// Netlist imported verbatim from\n// the upstream Atalanta distribution.\nmodule s27; endmodule\n",
        )
        self.assert_fails("dft-atpg/tests/fixtures/s27.v:1: [third-party-copy]")

    def test_other_copy_statements_fail(self) -> None:
        self.repo.write(
            "f/a.pat", "* patterns taken from the Fault toolchain's test suite\n"
        )
        self.repo.write("f/b.bench", "# adapted from a GPL-licensed fault simulator\n")
        self.repo.write("f/c.stil", "// ported from a third-party ATPG tool\n")
        self.repo.write(
            "f/d.bench",
            "# downloaded from https://example.org/mirror/atalanta/c432.bench\n",
        )
        self.repo.write("src/e.rs", "// Transliterated from another ATPG engine.\n")
        self.repo.write(
            "src/f.rs",
            "// Lifted from https://example.org/someone/Fault/blob/main/sim.v\n",
        )
        self.assert_fails(
            "f/a.pat:1: [third-party-copy]",
            "f/b.bench:1: [third-party-copy]",
            "f/c.stil:1: [third-party-copy]",
            "f/d.bench:1: [third-party-copy]",
            "src/e.rs:1: [third-party-copy]",
            "src/f.rs:1: [third-party-copy]",
        )

    def test_third_party_origin_field_fails(self) -> None:
        self.repo.write(
            "f/a.bench", "# Source: Atalanta distribution, c17.bench\nINPUT(1)\n"
        )
        self.repo.write(
            "f/b.json",
            '{\n  "origin": "https://example.org/atalanta/c880.test",\n  "patterns": []\n}\n',
        )
        self.repo.write("f/c.v", "// Provenance: a commercial ATPG tool\n")
        self.assert_fails(
            "f/a.bench:1: [third-party-origin]",
            "f/b.json:2: [third-party-origin]",
            "f/c.v:1: [third-party-origin]",
        )

    def test_third_party_origin_field_after_entry_prefix_fails(self) -> None:
        # The fixtures README the policy prescribes is a list or a table.
        self.repo.write("f/a.md", "- Source: Atalanta distribution\n")
        self.repo.write("f/b.md", "* `c17.bench` - Source: Atalanta distribution\n")
        self.repo.write("f/c.md", "| c17.bench | Source: Atalanta distribution |\n")
        self.repo.write("f/d.md", "**Source:** Atalanta distribution\n")
        self.repo.write("f/e.md", "1. Source: Atalanta distribution\n")
        self.repo.write("f/f.md", "- origin: https://example.org/atalanta/c880.test\n")
        self.assert_fails(
            "f/a.md:1: [third-party-origin]",
            "f/b.md:1: [third-party-origin]",
            "f/c.md:1: [third-party-origin]",
            "f/d.md:1: [third-party-origin]",
            "f/e.md:1: [third-party-origin]",
            "f/f.md:1: [third-party-origin]",
        )

    def test_wrapped_origin_fields_fail_at_the_opening_line(self) -> None:
        self.repo.write(
            "f/a.bench", "# fixture\n# Provenance:\n# Atalanta distribution\n"
        )
        self.repo.write(
            "f/b.c", "/*\n * Source: the upstream\n * Fault toolchain\n */\n"
        )
        self.repo.write("f/c.v", "// Origin:\n// https://example.org/atalanta/c17\n")
        self.assert_fails(
            "f/a.bench:2: [third-party-origin]",
            "f/b.c:2: [third-party-origin]",
            "f/c.v:1: [third-party-origin]",
        )

    def test_origin_fields_do_not_join_unrelated_records(self) -> None:
        self.repo.write(
            "f/a.bench", "# Provenance:\n# Note: Atalanta was run as an oracle.\n"
        )
        self.repo.write(
            "f/b.bench", "# Provenance:\n#\n# Atalanta was run as an oracle.\n"
        )
        self.repo.write("f/c.md", "Provenance:\nAtalanta was run as an oracle.\n")
        self.repo.write(
            "f/d.c", "/* Provenance: */\n/* Atalanta was run as an oracle. */\n"
        )
        self.repo.write(
            "f/e.bench", "# Provenance:\n# - Atalanta was run as an oracle.\n"
        )
        self.repo.write(
            "f/f.v", "// Provenance:\n/* Atalanta was run as an oracle. */\n"
        )
        self.repo.write(
            "f/g.json", '{"provenance":"","oracle":"Atalanta was run as an oracle"}\n'
        )
        self.assert_passes()

    def test_origin_key_inside_a_longer_word_passes(self) -> None:
        self.repo.write("f/a.md", "- open-source: Atalanta-style naming only\n")
        self.repo.write("f/b.md", "- resource: the Fault tool is not named here\n")
        self.assert_passes()

    def test_citations_and_original_constructions_pass(self) -> None:
        self.repo.write(
            "dft-atpg/tests/fixtures/and_tree.bench",
            "# Provenance: original construction. Four-input AND tree; the six\n"
            "# collapsed fault classes are derived by hand in the test below.\n"
            "INPUT(a)\nINPUT(b)\n",
        )
        self.repo.write(
            "dft-atpg/tests/fixtures/podem_fig.bench",
            "# Provenance: Goel, IEEE Trans. Computers C-30(3), 1981, Fig. 4.\n"
            "# Source: Bushnell and Agrawal, Essentials of Electronic Testing, eq. 4.3\n",
        )
        self.repo.write(
            "dft-atpg/src/collapse.rs",
            "//! Equivalence classes derived from the fault list. Adapted from the\n"
            "//! dominance rules in Abramovici, Breuer and Friedman, section 4.2.\n"
            "//! Patterns Derived From Fault Collapsing are taken from Fault classes.\n"
            "//! The polarity is copied from Fault's stuck value, and the search is\n"
            "//! adapted from another engine module in this crate.\n",
        )
        self.assert_passes()

    def test_black_box_oracle_records_pass(self) -> None:
        self.repo.write(
            "dft-atpg/tests/fixtures/c17.expected.json",
            '{\n  "oracle": "Atalanta 2.0, run as an external black-box binary",\n  "coverage": 1.0\n}\n',
        )
        self.repo.write(
            "dft-atpg/tests/differential.rs",
            "// Oracle: Icarus Verilog 12.0 and Atalanta, run as external black-box\n"
            "// binaries; detected-fault counts are compared against Atalanta output.\n",
        )
        self.assert_passes()


class PolicyAndSpecificationTests(GuardTestCase):
    POLICY = (
        "| Atalanta, Fault | GPL / LGPL / AGPL | Run as external black-box programs only |\n"
        "A header such as `SPDX-License-Identifier: GPL-3.0-or-later`, a notice\n"
        "granting use under the terms of the GNU General Public License, or a\n"
        "fixture saying it was copied from Atalanta fails the licence check.\n"
    )
    SPEC = (
        "# Fault collapsing\n\n"
        "Source:    Atalanta, https://example.org/atalanta\n"
        "Revision:  v2.0\n"
        "Licence:   GPL-3.0-or-later\n"
        "Read on:   2026-12-21\n"
        "Scope:     equivalence collapsing\n"
    )

    def test_policy_and_specification_text_passes(self) -> None:
        self.repo.write("CONTRIBUTING.md", self.POLICY)
        self.repo.write("docs/specs/fault-collapsing.md", self.SPEC)
        self.repo.write("docs/specs/atalanta/patterns.md", self.SPEC)
        self.repo.write("docs/sources.md", self.SPEC)
        self.assert_passes()

    def test_policy_text_outside_the_policy_file_fails(self) -> None:
        self.repo.write("dft-atpg/CONTRIBUTING.md", self.POLICY)
        self.repo.write("docs/notes.md", self.POLICY)
        self.assert_fails(
            "dft-atpg/CONTRIBUTING.md:2: [spdx-copyleft]",
            "dft-atpg/CONTRIBUTING.md:3: [copyleft-grant]",
            "dft-atpg/CONTRIBUTING.md:4: [third-party-copy]",
            "docs/notes.md:2: [spdx-copyleft]",
        )

    def test_specification_header_outside_the_spec_route_fails(self) -> None:
        self.repo.write("docs/design/fault-collapsing.md", self.SPEC)
        self.assert_fails(
            "docs/design/fault-collapsing.md:3: [third-party-origin]",
            "docs/design/fault-collapsing.md:5: [copyleft-licence-field]",
        )

    def test_only_markdown_is_exempt_under_the_spec_directory(self) -> None:
        self.repo.write(
            "docs/specs/excerpt.c", "/* SPDX-License-Identifier: GPL-2.0 */\n"
        )
        self.assert_fails("docs/specs/excerpt.c:1: [spdx-copyleft]")

    def test_guard_test_inputs_are_exempt_only_at_their_own_path(self) -> None:
        synthetic = 'HEADER = "// SPDX-License-Identifier: GPL-2.0-only"\n'
        self.repo.write("scripts/check-licence.py", synthetic)
        self.repo.write("scripts/test_check_licence.py", synthetic)
        self.assert_passes()
        self.repo.write("scripts/test_other.py", synthetic)
        self.repo.write("dft-atpg/scripts/test_check_licence.py", synthetic)
        self.assert_fails(
            "scripts/test_other.py:1: [spdx-copyleft]",
            "dft-atpg/scripts/test_check_licence.py:1: [spdx-copyleft]",
        )


class ScopeAndReportTests(GuardTestCase):
    HEADER = "// SPDX-License-Identifier: GPL-2.0-only\n"

    def test_newly_added_tracked_file_is_scanned_anywhere_in_the_tree(self) -> None:
        self.repo.write("some/new/dir/vendored.rs", self.HEADER, track=False)
        self.assert_passes()
        self.repo.git("add", "--", "some/new/dir/vendored.rs")
        self.assert_fails("some/new/dir/vendored.rs:1: [spdx-copyleft]")

    def test_diagnostics_say_how_to_fix_the_finding(self) -> None:
        self.repo.write("a.rs", self.HEADER)
        output = self.assert_fails("a.rs:1: [spdx-copyleft]", "CONTRIBUTING.md")
        self.assertIn("1 finding(s) in 1 file(s)", output)

    def test_report_is_sorted_bounded_and_repeatable(self) -> None:
        for name in ("d.rs", "b.rs", "a.rs", "c.rs"):
            self.repo.write(name, self.HEADER)
        first = run_guard(self.repo.root, "--max-diagnostics", "2")
        second = run_guard(self.repo.root, "--max-diagnostics", "2")
        self.assertEqual(first.returncode, 1, first.stdout + first.stderr)
        self.assertEqual(first.stdout, second.stdout)
        reported = [
            line.split(":", 1)[0]
            for line in first.stdout.splitlines()
            if "[spdx-copyleft]" in line
        ]
        self.assertEqual(reported, ["a.rs", "b.rs"])
        self.assertIn("2 more finding(s) not shown", first.stdout)
        self.assertIn("4 finding(s) in 4 file(s)", first.stdout)

    def test_directory_that_is_not_a_git_work_tree_is_an_error(self) -> None:
        with tempfile.TemporaryDirectory(prefix="licence-guard-test-") as plain:
            result = run_guard(Path(plain))
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
        self.assertIn("git work tree", result.stderr)


class RealTreeTests(unittest.TestCase):
    def test_this_repository_passes(self) -> None:
        result = run_guard(REPO_ROOT)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("licence check: OK", result.stdout)


if __name__ == "__main__":
    unittest.main()
