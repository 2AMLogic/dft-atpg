# Roadmap

`dft-atpg` is a clean-room, MIT-licensed Rust engine for structural
manufacturing test: scan-chain DRC and insertion, a 64-way bit-parallel fault
simulator, and PODEM / CDCL-SAT pattern generation for the single-stuck-at and
transition-delay fault universes ([`README.md`](README.md)). It is driving
toward test patterns with measured fault coverage, exported as self-checking
Verilog and IEEE 1450 STIL testbenches, and verified end to end against
fault-injected netlists run in `iapyx` and Icarus Verilog as external
black-box binaries. Everything is written from published standards, papers and
first-principles math, sharing no source with any oracle or other EDA tool
([`CONTRIBUTING.md`](CONTRIBUTING.md)).

Status as of 2026-12-21, `main` @ `32814c7`. This file orders the work. It is
not the evidence: the plan of record is [`README.md` §The plan](README.md#the-plan),
the rules are in [`CLAUDE.md`](CLAUDE.md) and [`CONTRIBUTING.md`](CONTRIBUTING.md),
and each item's acceptance criteria live in its issue.

## Where it stands

The repository is early: the seed plus one engine module. On `main`:

- The plan, the licence boundary and the spec route for copyleft sources
  ([`README.md`](README.md), [`CONTRIBUTING.md`](CONTRIBUTING.md),
  [`docs/specs/README.md`](docs/specs/README.md)).
- A Cargo workspace with one crate and CI running `cargo fmt`, `cargo clippy
  -D warnings` and `cargo test` on two runners
  ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)).
- A clean-room CDCL SAT solver with a CNF interface, in
  [`dft-atpg/src/sat/`](dft-atpg/src/sat/) (#10, closed). It is the only
  engine module; [`dft-atpg/src/lib.rs`](dft-atpg/src/lib.rs) exports nothing
  else.

Not on `main`: the netlist graph, the Verilog parser, the fault universe, the
fault simulator, PODEM, the CNF miter encoder, scan insertion, any exporter,
any external-oracle test, and the CI licence gate. No speed or accuracy figure
has been measured, so none is claimed
([`CLAUDE.md`](CLAUDE.md), "No unmeasured performance claims").
`README.md` still says "seed skeleton only", which predates the solver.

The five plan milestones are tracked by three epics: #1 (milestone 1), #2
(milestone 2) and #3 (milestones 3 and 5, stuck-at scope). Milestone 4 is
started: #53 adds transition faults and launch-on-capture two-frame fault
simulation, and #67 generates launch-on-capture tests for them, with PODEM and
the SAT fallback on a two-frame netlist
([`dft-atpg/src/atpg/transition.rs`](dft-atpg/src/atpg/transition.rs)). #72 adds
launch-on-shift simulation from the scan chain order
([`dft-atpg/src/sim/shift.rs`](dft-atpg/src/sim/shift.rs)). #106 generates
launch-on-shift tests for one transition fault at a time, with PODEM and
the SAT fallback on a two-frame netlist that has one free input per chain
([`dft-atpg/src/atpg/shift.rs`](dft-atpg/src/atpg/shift.rs)). #69 adds
stuck-at fault diagnosis from a failing-response log
([`dft-atpg/src/diagnosis/mod.rs`](dft-atpg/src/diagnosis/mod.rs)): every
fault equivalence class is simulated against the failures a tester saw and
ranked. #113 exports launch-on-shift tests as self-checking Verilog
benches from a batch of `LaunchOnShiftSimulator`
([`dft-atpg/src/export/launch.rs`](dft-atpg/src/export/launch.rs)),
replayed against Icarus Verilog. #118 writes those tests as IEEE 1450 STIL
([`dft-atpg/src/export/stil.rs`](dft-atpg/src/export/stil.rs)), the launch
and capture edges 4 time units apart as in the bench. #114 groups the
transition faults into equivalence classes
([`dft-atpg/src/fault/transition.rs`](dft-atpg/src/fault/transition.rs)),
and the launch-on-capture flow targets one representative per class while
reporting coverage over every fault. #119 adds transition fault diagnosis
from the failing responses of an at-speed test
([`dft-atpg/src/diagnosis/transition.rs`](dft-atpg/src/diagnosis/transition.rs)):
every transition fault class is simulated over the two frames of each
test, launch on capture or on shift, against the failures a tester saw and
ranked. #128 orders the launch-on-capture targets by setup slack, from
`chronos` guidance or per site and edge, and reports slack-weighted
transition coverage
([`dft-atpg/src/atpg/slack.rs`](dft-atpg/src/atpg/slack.rs)). #134 runs
launch on shift over every transition fault of a design, with fault
dropping, compaction over the load and the pushed-out bits, and the same
slack ordering and coverage report
([`dft-atpg/src/atpg/shift.rs`](dft-atpg/src/atpg/shift.rs)). #152 adds
bridging fault diagnosis
([`dft-atpg/src/diagnosis/bridge.rs`](dft-atpg/src/diagnosis/bridge.rs)):
every net pair a caller supplies is scored, under each resolution model
that closes no combinational loop, against the failures a tester saw and
ranked.

## Now

Three issues are curated and unblocked:

- **#5 Levelized primitive gate netlist** (`loom:very-important`). The shared
  graph, with stable stem and sink-pin identities and full-scan pseudo-primary
  endpoints. #6, #7 and #8 all wait on it, and through them all of
  milestone 2.
- **#4 Clean-room MIT licence gate in CI** (`loom:important`). Checks both
  `LICENSE` files against a known-good baseline and scans tracked sources and
  fixtures for copyleft headers.
- **#13 Scan DRC and balanced full-scan chain stitching.** Defines its own
  input representation and does not wait on the fault graph. Its chain-order
  map is the handoff to testbench export.

## Next

The rest of milestone 1 (#1), each waiting on #5:

- #6 Parse a bounded Yosys-mapped structural Verilog subset into the graph.
- #7 Enumerate and structurally collapse the single-stuck-at fault universe.
- #8 64-pattern bit-parallel stuck-at fault simulation with fault dropping
  (also waits on #7).

Then milestone 2 (#2), stuck-at ATPG:

- #9 Bounded five-valued PODEM with SCOAP-guided search. #135 extends
  the shared PODEM engine to all nine good/faulty pairs for stuck-at
  and both two-frame transition-delay searches.
- #11 Tseitin CNF fault miters and SAT fallback, on the solver from #10.
- #12 Fault dropping, X-aware pattern compaction and deterministic JSON
  coverage reports.

## Later

- #14 Self-checking IEEE 1364 Verilog testbenches for scan-pattern replay
  (after #13).
- #15 End-to-end check of ATPG scan replay against an external Icarus
  stuck-at oracle (after #12, #13 and #14). This closes #3.
- The parts of [`README.md` §The plan](README.md#the-plan) that no issue
  covers yet:
  - Milestone 3's check of non-scan equivalence through `formal-lec`: #120
    runs `formal-lec comb` as an external black-box binary on the fixtures
    of #13, written as flat netlists from the `Design` API. Not covered by
    any issue: the Verilog that `Stitched::verilog` writes, whose `always`
    blocks are outside what the reader of `formal-lec` takes.
  - Milestone 5's IEEE 1450 STIL export, parallel-load scan testbenches, the
    `iapyx` oracle run, and the rest of the fault dictionary / backtrace
    diagnosis: #69 ranks stuck-at classes from a failure log, #119 ranks
    transition classes from the failures of an at-speed test, #129 stores
    either as a fault dictionary that answers failure logs without
    simulating, and #152 ranks the two-net shorts a caller supplies from a
    failure log. Not covered by any issue: where those pairs come from,
    bridge dictionaries, and open fault diagnosis.

## Blocked and waiting

Every block today is an ordering dependency inside this repository; none
waits on another repository or on an operator decision.

| Item | Waits on |
|---|---|
| #6, #7 | #5 |
| #8 | #5, #7 |
| #9 | milestone 1 (#1) |
| #11 | milestone 1 (#1), #9 (#10 is done) |
| #12 | milestone 1 (#1), #11 |
| #14 | #13 |
| #15 | #12, #13, #14 |
| Epics #1, #2, #3 | their child issues above |

Pull request #17 (a Repo Skills version bump) is approved and held for a
merge-risk review; it is tooling, not engine work.

## Not planned

Ruled out by [`CONTRIBUTING.md`](CONTRIBUTING.md) and [`CLAUDE.md`](CLAUDE.md):

- Copying or translating code, comments, grammars, lookup tables, error
  messages or test fixtures from another EDA tool.
- Reading copyleft tool source (Atalanta, Fault's GPL components, any
  GPL/LGPL/AGPL fault simulator or ATPG engine) outside the `Spec:` issue
  route. Such tools run only as external black-box programs.
- Linking or sharing source with an oracle. `iapyx` and Icarus Verilog are run
  as external binaries.
- Inventing an interchange schema that duplicates one a sibling project
  already defines.
- Unbounded or non-deterministic report output.

## Open direction questions

1. Milestone 4 (launch-on-capture and launch-on-shift transition-delay ATPG) now has #53, filed once #15 had closed, for the fault list and the two-frame simulator, and #67 for launch-on-capture generation. Do launch on shift and `chronos` slack weighting follow in one issue or in separate ones?
2. Milestone 5 names IEEE 1450 STIL export, parallel-load testbenches and a fault dictionary / backtrace diagnosis locator, but #3 covers only serial Verilog replay. Which of the three comes first after #15, and is diagnosis in scope for the first usable release?
3. Milestone 3 says scan insertion is verified "via `formal-lec`-compatible miters", while #13 accepts on simulation of a fixture. #120 settles the miter format: flat structural Verilog over a small Liberty library, compared by `formal-lec comb` as an external black-box binary. Is a check of the Verilog that `Stitched::verilog` writes also required, which needs a reader for its `always` blocks?
4. The README names both `iapyx` and Icarus Verilog as oracles, but every filed oracle test (#14, #15) uses only `iverilog`/`vvp`. Is an `iapyx` fault-injected run required before a milestone is called done, or is Icarus alone sufficient for now?
