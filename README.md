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
for existing patterns, and
[ranks bridging fault candidates](dft-atpg/src/diagnosis/bridge.rs) from a
failing-response log over the net pairs a caller supplies. See
[ROADMAP.md](ROADMAP.md) for the plan.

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
oracle source code. Scan insertion is proved to keep the function of the design before it, and to shift every chain in the map order, by `formal-lec` run as an external black-box binary.

## Command line

`dft-atpg` reads a mapped sequential Verilog module and a chain count, inserts
scan, generates tests and writes the files that replay them. Save this as
`counter.v`:

```verilog
module counter (clk, en, q0, q1);
  input clk, en;
  output q0, q1;
  wire d0, d1, c1;

  \$_XOR_ x0 (.A(q0), .B(en), .Y(d0));
  \$_AND_ a0 (.A(q0), .B(en), .Y(c1));
  \$_XOR_ x1 (.A(q1), .B(c1), .Y(d1));

  \$_DFF_P_ bit0 (.C(clk), .D(d0), .Q(q0));
  \$_DFF_P_ bit1 (.C(clk), .D(d1), .Q(q1));
endmodule
```

Run it from a checkout of this repository:

```sh
cargo run --release -p dft-atpg -- --chains 2 --out-dir scan counter.v
```

| Output | Content |
|---|---|
| `scan/stitched.v` | the module with its scan chains, `scan_in`, `scan_out` and `scan_en` |
| `scan/chain_map.json` | the flip-flops of each chain (`dft-atpg/scan-chain-map/1`) |
| `scan/patterns.stil` | the tests as IEEE 1450 STIL |
| `scan/testbench.v` | a self-checking IEEE 1364 bench for the same tests |
| `scan/coverage.json` | the coverage report of the run |

Replay the tests with [Icarus Verilog](https://steveicarus.github.io/iverilog/).
The bench prints a `pass:` line and `vvp -N` exits 0; on a wrong response
it prints `mismatch:` and exits 1:

```sh
iverilog -o replay scan/stitched.v scan/testbench.v
vvp -N replay
```

`--mode` selects the test: `stuck-at` (the default), `loc` (transition delay,
launch on capture) or `los` (transition delay, launch on shift). Every mode
writes the same five files; `patterns.stil` and `testbench.v` hold its launch
sequence and `coverage.json` its fault model's counts. `loc` and `los` take no
flip-flop with a reset, and no logic or output that reads the clock. No mode takes
a flip-flop whose data or reset the clock reaches, directly or through logic.

A run that finds no detectable fault succeeds: `coverage.json` reports it, and
`patterns.stil` and `testbench.v` state that they hold 0 patterns.

### Supported input

One module in the
[mapped Verilog subset](dft-atpg/src/fault/verilog.rs), with these flip-flop
cells (pins `C`, `D`, `Q`, plus `R` for a reset):

| Cells | Flip-flop | Scan |
|---|---|---|
| `DFF`, `\$_DFF_P_` | rising edge | yes |
| `SDFF`, `\$_SDFF_PP0_` | synchronous reset to 0 | stuck-at only |
| `SDFF1`, `\$_SDFF_PP1_` | synchronous reset to 1 | stuck-at only |
| `DFF_N`, `\$_DFF_N_` | falling edge | rejected by DRC |
| `DFFR`, `ADFF`, `\$_DFF_PP0_`, `DFFS`, `ADFF1`, `\$_DFF_PP1_` | asynchronous reset | rejected by DRC |

Scan also needs one clock driven directly by a primary input, plain scalar
names (no vectors, escaped names or constants, and no net called `scan_in`,
`scan_out` or `scan_en`) and at most as many chains as flip-flops.

### Exit status

| Status | Meaning |
|---|---|
| 0 | success |
| 2 | invalid command line |
| 3 | bad input: unreadable or malformed source, `DFT_SCAN` cuts in place of flip-flops, or a design the chosen mode does not take |
| 4 | scan design-rule check rejected the design (including a module with no flip-flop) |
| 5 | an output could not be written |

After a nonzero status no new file is left and the files already in the output
directory are unchanged. This covers errors the command reports, not a process
that is killed part way.

## Licence

MIT. See [`LICENSE`](LICENSE) and [`CONTRIBUTING.md`](CONTRIBUTING.md).
