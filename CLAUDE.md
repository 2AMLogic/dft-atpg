# Working in dft-atpg

Clean-room MIT Rust scan-chain DRC/insertion, 64-way bit-parallel fault simulator, and PODEM/CDCL-SAT stuck-at and transition-delay ATPG engine. Read [`README.md`](README.md) for the plan and
[`CONTRIBUTING.md`](CONTRIBUTING.md) before writing code.

## Rules for this repo

- **Licence boundary.** Never copy or translate code, comments, grammars, or
  test files from another EDA tool. Copyleft tool sources (Atalanta, Fault (GPL components), or any GPL/LGPL/AGPL fault simulator or ATPG engine)
  may be opened **only** on a `Spec:` issue by a reading session that writes
  prose/math behavioural notes under `docs/specs/` and zero engine code
  (`CONTRIBUTING.md` §The spec route for copyleft sources).
- **Published specs and external oracles.** Implement from published format
  specifications, peer-reviewed literature, and first-principles math, and test
  differentially against external black-box binaries (`iapyx` and Icarus Verilog fault-injected gate-level simulation (run strictly as external black-box binaries) and analytical combinational benchmark circuits with exact fault-equivalence classes).
- **Bounded, deterministic agent output.** CLI and library query/report surfaces
  emit deterministic JSON schemas and enforce explicit pagination/truncation bounds
  on potentially large diagnostic lists.
- **No unmeasured performance claims.** Every speed or accuracy claim in docs
  must cite the benchmark, hardware, reference version, and reproducing command.
- **Public repo.** Nothing from any private 2AM Logic repository (unpublished
  designs, internal fleet topology, unreleased plans) enters code, docs, issues,
  or commit messages here.
- **Siblings first.** Coordinate shared interchange formats with `quine`, `formal-lec`, `iapyx`, `chronos`, `jtag-tap`, and `klayout-tools`
  rather than inventing duplicate ad-hoc schemas.
