# dft-atpg

Clean-room MIT Rust scan-chain DRC/insertion, 64-way bit-parallel fault simulator, and PODEM/CDCL-SAT stuck-at and transition-delay ATPG engine.

**Status: core components in development.** Main includes a levelized
primitive gate graph, a mapped structural Verilog reader, stuck-at fault
enumeration and structural collapse, a 64-pattern bit-parallel fault
simulator, launch-on-capture two-frame transition fault simulation and test
generation, launch-on-shift transition fault simulation and test generation, PODEM with a CDCL SAT fallback, pattern compaction and coverage reports, scan DRC
and balanced full-scan chain insertion, self-checking Verilog testbenches for
scan replay, stuck-at and transition fault diagnosis from failing-response
logs, stored fault dictionaries for both, and a CI check for the clean-room licence
boundary. The simulator also measures [two-net bridging fault coverage](dft-atpg/src/sim/bridge.rs)
for existing patterns. See [ROADMAP.md](ROADMAP.md) for the plan.

## Why build this

Manufactured silicon requires structural test patterns with measured fault coverage across single-stuck-at and launch-on-capture transition-delay fault universes. `dft-atpg` pairs with [quine](https://github.com/2AMLogic/quine), [formal-lec](https://github.com/2AMLogic/formal-lec), [chronos](https://github.com/2AMLogic/chronos), and [iapyx](https://github.com/2AMLogic/iapyx) to provide clean-room MIT Rust scan stitching, bit-parallel fault simulation, SAT/PODEM pattern generation, and self-checking Verilog/STIL testbench emission.

## The plan

1. **Licence gate, structural fault universe collapse, and 64-way bit-parallel fault simulator.** Parse mapped gate-level Verilog netlists, with the cells of a Liberty library expanded into primitives and faults on their pins ([`dft-atpg/src/fault/liberty.rs`](dft-atpg/src/fault/liberty.rs)), perform structural equivalence and dominance fault collapse, and simulate 64 patterns/faults per word with exact fault-dropping.
2. **Combinational and full-scan PODEM + CDCL-SAT stuck-at ATPG.** D-frontier / 5-valued and 9-valued implication engine with CDCL-SAT fallback on hard-to-detect faults, untestable/redundant fault proofs, and dynamic/reverse-order test compaction.
3. **Scan DRC and full-scan chain stitching.** Verify clock/reset controllability, replace DFFs with multiplexed scan cells, balance multi-chain lengths, and verify non-scan equivalence via `formal-lec`-compatible miters.
4. **Launch-on-capture (LOC) and launch-on-shift (LOS) transition-delay ATPG.** Two-frame slow-to-rise / slow-to-fall pattern generation with optional `chronos` slack-weighted small-delay prioritization. Under either scheme, [`dft-atpg/src/atpg/slack.rs`](dft-atpg/src/atpg/slack.rs) orders the targets by `chronos` setup slack and reports slack-weighted transition coverage; it does not propagate through longest paths, so it is not small-delay defect detection.
5. **Self-checking Verilog and IEEE 1450 STIL pattern export and fault-diagnosis locator.** Emit serial/parallel scan testbenches verified end-to-end against fault-injected netlists in `iapyx` / Icarus Verilog, plus failing-response fault dictionary / backtrace diagnosis.

## Correctness

Every module is tested against analytical and synthetic networks with known exact
answers and differentially checked against `iapyx` and Icarus Verilog fault-injected gate-level simulation (run strictly as external black-box binaries) and analytical combinational benchmark circuits with exact fault-equivalence classes — sharing zero
oracle source code.

## Licence

MIT. See [`LICENSE`](LICENSE) and [`CONTRIBUTING.md`](CONTRIBUTING.md).
