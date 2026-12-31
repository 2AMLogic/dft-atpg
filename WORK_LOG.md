# Work Log

Chronological record of completed work in this repository, maintained by the Guide role.

Entries are grouped by date, newest first. Each entry references the merged PR or closed issue.

<!-- Maintained automatically by the Guide triage agent. Manual edits are fine but may be overwritten. -->

## Archives

## Entries

### 2026-12-31

- **PR #150**: test: share the DesignBuilder helpers instead of copying them per test file
- **PR #149**: Stream every other copy in Icarus replay tests
- **Issue #148** (closed): Share the DesignBuilder test helpers instead of copying them per test file
- **Issue #144** (closed): Stream every_other samples in Icarus replay tests

### 2026-12-30

- **PR #145**: feat(fault): expand Liberty cells in the mapped Verilog reader with pin faults
- **Issue #140**: Read netlists mapped to a standard-cell library by taking cell functions from Liberty

### 2026-12-29

- **PR #142**: feat(cli): add dft-atpg command: mapped Verilog in, scan netlist, patterns and coverage out
- **PR #143**: feat(sim): measure pattern coverage for two-net bridging faults
- **PR #141**: refactor(export): share scan-load bit lookup across Verilog and STIL exporters
- **PR #137**: feat(atpg): add ShiftFlow launch-on-shift ATPG flow with compaction and slack coverage
- **PR #136**: Preserve all nine good/faulty values in PODEM
- **Issue #138** (closed): Add a dft-atpg command: mapped Verilog in, scan netlist, test patterns and coverage report out
- **Issue #139** (closed): Simulate two-net bridging faults and report which existing patterns detect them
- **Issue #132** (closed): Share scan-load bit lookup across Verilog and STIL exporters
- **Issue #134** (closed): Add ShiftFlow launch-on-shift ATPG flow with fault dropping, ShiftPattern compaction, and chronos slack-weighted coverage
- **Issue #135** (closed): Implement Muth 9-valued D-calculus implication engine in PODEM for multi-path reconvergent sensitization
- **PR #130**: Add precomputed fault dictionaries for stuck-at and transition diagnosis
- **Issue #129** (closed): Add precomputed fault dictionary construction, serialization, and failure-log lookup for stuck-at and transition diagnosis

### 2026-12-28

- **PR #131**: Slack-weighted transition fault ordering and coverage for launch on capture
- **PR #127**: refactor(export): build transition replay patterns from netlist indexes
- **PR #125**: feat(export): write a parallel-load scan testbench beside the serial one
- **PR #124**: feat(export): write launch-on-shift tests to STIL
- **PR #123**: diagnosis: rank transition fault classes from the failures of an at-speed test
- **Issue #128** (closed): Add timing-slack-weighted transition fault prioritization and small-delay coverage reporting
- **Issue #122** (closed): Use indexed netlist data to build transition replay patterns
- **Issue #121** (closed): Write a parallel-load scan testbench beside the serial one
- **Issue #118** (closed): Write launch-on-shift transition tests to STIL
- **Issue #119** (closed): Rank candidate transition faults from the failing responses of an at-speed test

### 2026-12-27

- **PR #115**: feat(export): replay launch-on-shift tests as a self-checking Verilog bench
- **Issue #113** (closed): Export launch-on-shift tests as a self-checking testbench and replay them in Icarus Verilog
- **PR #116**: fault: collapse equivalent transition faults
- **PR #111**: refactor(atpg): reuse the validated chain mapping in launch-on-shift replay
- **PR #109**: feat(export): write scan patterns as IEEE 1450 STIL
- **PR #108**: atpg: generate launch-on-shift transition tests with PODEM and the SAT fallback
- **Issue #114** (closed): Collapse equivalent transition faults
- **Issue #110** (closed): Reuse validated scan-chain mapping in launch-on-shift verification
- **Issue #107** (closed): Write scan patterns as IEEE 1450 STIL
- **Issue #106** (closed): Generate launch-on-shift transition tests with PODEM and the SAT fallback

### 2026-12-26

- **PR #104**: test(sat): reuse the shared netlist helpers in the miter unit tests
- **PR #103**: test: require pinned Icarus and Yosys oracle runs in CI
- **Issue #102** (closed): Reuse shared netlist helpers in SAT miter unit tests
- **Issue #71** (closed): Run the Icarus and Yosys oracle tests in CI, and fail there when a tool is missing

### 2026-12-25

- **PR #101**: diagnosis: rank stuck-at fault classes from the failures a tester saw (#69)
- **PR #100**: simplify: drop unread outputs fields from the wasm workbench report
- **PR #98**: simplify: remove unreachable "top" module fallback and GroupedPort::escaped (#79)
- **Issue #69** (closed): Rank candidate stuck-at faults from the failing responses of a scan test
- **Issue #99** (closed): simplify: drop the unread outputs fields from the wasm workbench report and the port metadata built for them
- **Issue #79** (closed): simplify: remove the unreachable "top" module fallback and the redundant GroupedPort::escaped field in the wasm workbench
- **PR #95**: atpg: return Counters from TransitionTestSet instead of three uncalled accessors
- **PR #96**: simplify: show the core's coverage report in the wasm workbench (#88)
- **PR #94**: simplify: share the design-building helpers of the export and scan unit tests through test_support
- **PR #93**: Simulate launch-on-shift transition tests using the scan chain order
- **Issue #90** (closed): simplify: return Counters from TransitionTestSet instead of three uncalled accessors
- **Issue #88** (closed): simplify: show the core's coverage report in the wasm workbench instead of rebuilding it in JavaScript
- **Issue #92** (closed): simplify: share the design-building helpers of the export and scan unit tests through test_support
- **Issue #72** (closed): Simulate launch-on-shift transition tests using the scan chain order
- **PR #89**: simplify: keep one seeded generator and one random_patterns helper in tests/common
- **PR #87**: atpg: generate launch-on-capture transition tests with PODEM and the SAT fallback
- **PR #84**: simplify: write the wasm workbench's flip-flop pin errors once each
- **PR #86**: simplify: write each repeated JSON shape in the wasm workbench once
- **PR #83**: Replay launch-on-capture transition tests in a testbench checked by Icarus (#68)
- **Issue #85** (closed): simplify: keep one seeded random generator and one random_patterns helper in tests/common
- **Issue #67** (closed): Generate launch-on-capture transition tests with PODEM and the SAT fallback
- **Issue #81** (closed): simplify: write the wasm workbench's flip-flop pin errors once each
- **Issue #80** (closed): simplify: write each repeated JSON shape in the wasm workbench once
- **Issue #68** (closed): Replay launch-on-capture transition tests in a Verilog testbench checked by Icarus
- **PR #78**: simplify: use tests/common helpers in unit tests instead of nine private copies
- **PR #77**: simplify: merge the wasm workbench's InputMeta/OutputMeta into one PortMeta
- **PR #76**: simplify: remove the seed-skeleton test and the stale placeholder text from the dft-atpg crate
- **Issue #73** (closed): simplify: use tests/common helpers in unit tests instead of eight private copies
- **Issue #75** (closed): simplify: merge the identical InputMeta/OutputMeta types and their two JSON loops in the wasm workbench
- **Issue #74** (closed): simplify: remove the seed-skeleton test and the stale placeholder text from the dft-atpg crate

### 2026-12-24

- **PR #66**: simplify: hold the TestSet in the wasm workbench's AtpgArtifacts
- **Issue #65** (closed): simplify: hold the TestSet in the wasm workbench's AtpgArtifacts instead of nine copied fields
- **PR #63**: refactor: give Flow a compaction switch and drop the wasm workbench's copy of the ATPG flow
- **PR #62**: simplify: share one GateKind-to-Verilog expression writer between the scan and wasm netlist outputs
- **PR #59**: fix: find wasm flip-flops with the core Verilog lexer (non-ASCII comments no longer break sequential modules)
- **PR #58**: fix: escape keyword-named nets in the combinational wasm output
- **PR #56**: feat: add transition faults and launch-on-capture two-frame fault simulation
- **Issue #60** (closed): simplify: replace the wasm workbench's copy of the ATPG flow with a Flow compaction switch
- **Issue #61** (closed): simplify: share one GateKind-to-Verilog expression writer between the scan and wasm netlist outputs
- **Issue #57** (closed): Replace the wasm crate's Verilog tokenizer with the core lexer (fixes non-ASCII comments breaking sequential modules)
- **Issue #55** (closed): Replace the wasm crate's copy of the Verilog identifier rule with the core's (fixes unescaped keyword names)
- **Issue #53** (closed): Add transition faults and launch-on-capture two-frame fault simulation

### 2026-12-22

- **PR #50**: test: share one truth-table oracle with the PODEM unit tests
- **Issue #47** (closed): Share one truth-table oracle and circuit set between the PODEM unit tests and the integration tests
- **PR #49**: test: check ATPG stuck-at claims on fault-injected scan replays in Icarus
- **PR #46**: feat: generate tests for a whole fault universe with compaction
- **PR #45**: feat: add CNF fault miters and a SAT fallback to PODEM
- **PR #44**: feat: read Yosys constants, vector assigns and escaped bit names
- **PR #42**: feat: add bounded PODEM test generation for stuck-at faults
- **PR #39**: feat: add 64-pattern bit-parallel three-valued fault simulator
- **PR #38**: test: share Boolean gate evaluation between scan and replay tests
- **PR #37**: feat: parse mapped structural Verilog into fault netlists
- **PR #17**: Bump Repo Skills 0.29.28 -> 0.29.29
- **PR #34**: fix: write a carriage return in a pattern name as its octal escape
- **PR #31**: feat: emit self-checking Verilog testbenches for scan replay
- **PR #29**: feat: enumerate and structurally collapse stuck-at faults
- **PR #28**: refactor: reuse the validated flip-flop order in scan insertion
- **Issue #3** (closed): Scan-chain stitching and self-checking Verilog testbench emitter verified against fault-injected simulation
- **Issue #15** (closed): Verify ATPG scan replay with an external Icarus stuck-at oracle
- **Issue #2** (closed): Combinational and full-scan PODEM + CDCL-SAT stuck-at ATPG with dynamic pattern compaction
- **Issue #12** (closed): Integrate fault dropping, X-aware pattern compaction and coverage reports
- **Issue #11** (closed): Encode stuck-at fault miters in CNF and integrate SAT fallback
- **Issue #41** (closed): Read the constants, whole-vector assigns and escaped bit names that Yosys writes in mapped Verilog
- **Issue #43** (closed): Reduce cubic PODEM propagation time on wide gates
- **Issue #9** (closed): Implement bounded five-valued PODEM and SCOAP-guided search
- **Issue #1** (closed): CI clean-room licence gate, structural stuck-at fault collapse, and 64-way bit-parallel fault simulator
- **Issue #8** (closed): Implement 64-pattern bit-parallel stuck-at fault simulation and dropping
- **Issue #36** (closed): Share Boolean gate evaluation between scan and replay tests
- **Issue #6** (closed): Parse a basic Yosys-mapped structural Verilog subset into the primitive graph
- **Issue #32** (closed): Scan testbench reports an altered pattern name containing a carriage return
- **Issue #14** (closed): Emit self-checking Verilog testbenches for scan-pattern replay
- **Issue #7** (closed): Enumerate and structurally collapse the single-stuck-at fault universe
- **Issue #24** (closed): Reuse the validated flip-flop order during scan stitching

### 2026-12-21

- **PR #25**: fix: reject Verilog keywords as module and net names in scan DRC
- **PR #22**: feat: add scan design-rule check and full-scan chain insertion
- **PR #20**: feat: add CI guard for the clean-room MIT licence boundary
- **PR #21**: feat: add levelized primitive gate netlist for fault analysis
- **PR #19**: docs: write the roadmap
- **Issue #23** (closed): Scan DRC accepts Verilog reserved words as net names and emits unparseable Verilog
- **Issue #13** (closed): Validate scan eligibility and stitch balanced full-scan chains
- **Issue #4** (closed): Enforce the clean-room MIT licence boundary in CI
- **Issue #5** (closed): Represent and validate levelized primitive gate netlists

### 2026-12-20

- **PR #16**: feat: add clean-room CDCL SAT solver with CNF interface
- **Issue #10** (closed): Implement clean-room CDCL Boolean satisfiability solver
