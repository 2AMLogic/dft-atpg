# Contributing

## The one hard rule: written from scratch, and MIT-clean

`dft-atpg` is released under MIT. Everything in this repository is written from
scratch from published specifications, peer-reviewed papers, textbooks, and our
own measurements. No code, comments, lookup tables, error messages, or test
fixtures are copied or transliterated from another tool.

| Source | Licence | Rule |
|---|---|---|
| Published IEEE 1364/1800 Verilog, IEEE 1450 STIL, and IEEE 1149.1 JTAG standards; peer-reviewed testing textbooks and papers (Bushnell & Agrawal, Abramovici/Breuer/Friedman, Goel 1981 PODEM, Fujiwara & Shimono 1983 FAN, Larrabee 1992 Boolean-difference SAT ATPG); permissive ISC/MIT tools (Yosys, ABC) | n/a / permissive | Read freely; cite the paper, standard, or clause in the implementing module |
| Atalanta, Fault (GPL components), or any GPL/LGPL/AGPL fault simulator or ATPG engine | GPL / LGPL / AGPL | Run as external black-box programs only. Source strictly through the spec route below |

## The spec route for copyleft sources

1. **A spec issue names the source.** Title starts with `Spec:` and records the
   project, revision, and licence.
2. **The reading session writes only the spec.** Its PR touches `docs/specs/`
   and `docs/sources.md` only — zero Rust code, tests, or fixtures.
3. **The spec holds behaviour, not expression.** Mathematical definitions,
   observable semantics, file grammar, edge cases, and defaults — zero code
   excerpts or mirrored identifiers.
4. **A separate session reviews the spec** before merge.
5. **Implementing sessions read the spec, never the copyleft repository.**

## Recording provenance

The rule above is only reviewable if every file says where it came from. The
record lives in the file, so it travels with it.

**Contributors record:**

- **Engine code.** The module's doc comment cites what it implements: the
  paper, textbook or standard, down to the section, clause, equation,
  algorithm or figure where one exists
  ([`dft-atpg/src/sat/solver.rs`](dft-atpg/src/sat/solver.rs) is the model).
  First-principles work says so and states the definition it starts from.
- **Fixtures** (netlists, pattern sets, expected fault lists, coverage
  figures, golden reports). Each carries a `Provenance:` line in its header
  comment. A format with no comments gets a `README.md` beside it with one
  entry per file. The line is one of:
  - `Provenance: original construction.` followed by how the circuit was built
    and how its expected values were derived: a derivation by hand, or the
    script in this repository that generates it, with its arguments and seed.
  - `Provenance: <citation>`, naming the paper, textbook or standard and the
    figure, table, equation or clause the circuit or values come from.
- **Black-box comparisons.** A value checked against a permitted external tool
  is recorded as `Oracle: <tool> <version>, run as an external black-box
  binary`, with the command line. That records an observation of the tool's
  behaviour. Files that ship with the tool are not fixtures and are never
  committed.
- **The pull request description** lists each new or changed fixture with its
  provenance and names every external tool that was run.

**Reviewers check, before approving:**

- Every new or changed engine module and fixture has a provenance record. One
  without it is not approved.
- Each citation resolves to a published source that the table above permits,
  and the cited clause, equation or figure supports what the file contains.
- Each original construction can be re-derived: recompute a sample of the
  expected values by hand, or rerun the generating script and compare.
- Each oracle record states the tool, version and command, and the diff holds
  nothing from that tool's distribution.
- Changes under `docs/specs/` or to `docs/sources.md` follow
  [the spec route for copyleft sources](#the-spec-route-for-copyleft-sources).
- Text whose identifiers, comments or structure look like another tool's is
  questioned, whatever the licence check says.

## Running the external oracle tests

By default, `cargo test --workspace` skips replays when `iverilog` or `vvp`
is missing from `PATH`, skips mapping when `yosys` is missing, and skips
the scan equivalence proofs when `formal-lec` is missing. Set
`DFT_ATPG_REQUIRE_ORACLES` to make a missing executable fail the test.

On Ubuntu 24.04 x86-64, run the following from the repository root to use
the same binaries as CI. The first setup script needs `curl`, `sha256sum`
and `dpkg-deb`, the second `git`, `cargo` and `flock`. Yosys also needs the
`libtcl8.6` runtime.

```bash
oracle_bin="$(scripts/setup-oracles.sh)" && export PATH="$oracle_bin:$PATH"
formal_lec_bin="$(scripts/setup-formal-lec.sh)" && export PATH="$formal_lec_bin:$PATH"
DFT_ATPG_REQUIRE_ORACLES=1 cargo test --workspace -- --nocapture
python3 scripts/test_oracle_probes.py
```

The first script verifies the SHA-256 of the Ubuntu packages for Icarus
Verilog 12.0, Yosys 0.33 and its ABC helper on every run, and unpacks them
under `${XDG_CACHE_HOME:-$HOME/.cache}/dft-atpg/oracles` without root
privileges. The second builds `formal-lec` from the commit it pins, which
is the only copy of that commit in this repository because the tool has no
tag or version to cite, under the same directory. The last command checks
each probe with one executable hidden at a time.
On other platforms you can put your own installations on `PATH`.

## The licence check

CI runs `python3 scripts/check-licence.py`, then the guard's own tests
(`python3 scripts/test_check_licence.py`), on every pull request, merge-group
run and push to `main`. Run both before pushing. The guard checks two things.

**The MIT licence files.** `LICENSE` and `dft-atpg/LICENSE` must be tracked
regular files whose SHA-256 equals the baseline recorded in the script. The
baseline is a constant, not a comparison of one file with the other, so
changing both files in the same way still fails.

**Every tracked file.** The scan reads every regular file `git ls-files`
reports: sources, fixtures, manifests, documentation and tooling. A newly
added file is covered wherever it is placed, with no list to update. Symlinks
and submodule entries are not followed. The scan recognizes declarations
continued on adjacent comment lines. A new field, a blank line or the end of
the comment ends the declaration. Findings for wrapped fields point to the
opening line. Matching ignores case, except for the tool name `Fault`.

| Rule | Fails on | Example |
|---|---|---|
| `spdx-copyleft` | An SPDX tag with a GPL, LGPL or AGPL term anywhere in its expression | `SPDX-License-Identifier: MIT OR GPL-3.0-or-later` |
| `copyleft-grant` | A notice granting use under a GPL-family licence, by full name or abbreviation | `under the terms of the GNU General Public License`, `released under the GPLv2` |
| `copyleft-licence-field` | A `license` or `licence` metadata field with a GPL-family licence anywhere in its expression or as its stated licence name | `license = "MIT AND GPL-3.0-only"`, `License: LGPL-2.1` |
| `third-party-copy` | A statement that text was copied, imported, taken, lifted, borrowed, vendored, ported, transliterated, translated, transcribed, adapted or downloaded from a third party | `copied from Atalanta`, `ported from a third-party ATPG tool` |
| `third-party-origin` | A `Source:`, `Origin:`, `Provenance:`, `Upstream:`, `Based-on:` or `Copied-from:` style field whose value begins with a third party | `Source: Atalanta distribution` |

A third party, for the last two rules, is Atalanta, the Fault toolchain (or a
`/Fault` repository path), anything described as GPL, LGPL, AGPL or copyleft,
or an unnamed third-party, proprietary, commercial or "another" tool, ATPG,
simulator, test suite or benchmark suite.

Each finding is printed as `path:line: [rule] problem: "matched text"; remedy`,
sorted by path and line. At most 100 are printed (`--max-diagnostics`), and
the total is always reported.

**What passes.** Naming a licence or a tool is not a declaration, so "Atalanta
(GPL) is run only as an external black-box binary" passes in any file. So do
citations of published work ("Adapted from Bushnell and Agrawal, Algorithm
7.2") and `Provenance:` and `Oracle:` lines worded as described above.

**Exemptions.** Five paths are not scanned, because their job is to state
what is prohibited or to record a copyleft source:

| Path | Why |
|---|---|
| `CONTRIBUTING.md` | This policy, which quotes the prohibited headers |
| Markdown files under `docs/specs/` | Spec-route specifications, whose header records the source and its licence |
| `docs/sources.md` | The spec-route source register |
| `scripts/check-licence.py` | The pattern definitions |
| `scripts/test_check_licence.py` | Synthetic prohibited inputs, which the tests write into a disposable repository; no prohibited fixture is committed |

Each exemption is one exact path, or Markdown under one directory. The same
text anywhere else fails. Adding an exemption is a change to the guard and is
reviewed as one.

**Limits.** The scan sees only what a file says about itself. It cannot tell
whether text with no notice and no provenance statement was written from
scratch, and rewording gets past it. A green check is not evidence of original
authorship. The review in "Recording provenance" is.
