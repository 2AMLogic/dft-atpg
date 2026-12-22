//! Replays the patterns of the ATPG flow on fault-injected copies of a
//! stitched design, with Icarus Verilog as the judge of every detection
//! the flow claims.
//!
//! Provenance: original construction. [`sieve`] is wired by hand for this
//! test from the equations in its doc comment. The values asserted as
//! literals (the scan test of one pattern, the lines a fault replaces, the
//! faults that must be detected and the one that has no test) are worked by
//! hand in the comments beside them.
//! Oracle: Icarus Verilog 13.0, run as an external black-box binary, with
//! `iverilog -o replay.vvp design.v bench.v` and `vvp -N replay.vvp`. The
//! replay exits 0 where the bench finished and 1 where it stopped on a
//! mismatch. What Icarus writes is read back and deleted; none of it is
//! committed.
//!
//! # What is checked
//!
//! [`Flow`] generates patterns for the netlist of the design before scan,
//! and the same bench, written by [`Testbench`], is replayed on the good
//! stitched design and on one faulted copy of it for every sampled fault
//! the flow claims to detect. The good design must pass. Every copy must
//! stop the bench on a response mismatch. A copy that does not compile, a
//! binary that cannot be launched and a run that outlives [`BUDGET`] each
//! fail the test.
//!
//! # Which netlist the patterns come from
//!
//! The netlist before scan, [`Design::netlist`]. Scan insertion puts a
//! multiplexer in front of every flip-flop that passes its data input
//! while `scan_en` is 0, which is how the bench captures, so for a design
//! whose flip-flops have no reset that netlist is the capture function of
//! the stitched design. The stitched netlist has `scan_en` and `scan_in`
//! as ordinary inputs, and a pattern generated there may set them to
//! values the bench never applies. [`scan_tests`] refuses a design with a
//! reset, which the netlist before scan does not hold.
//!
//! # From a pattern to a scan test
//!
//! A pattern holds one bit per combinational input: the primary inputs,
//! then the flip-flop outputs by [`ScanCellId`]. [`scan_tests`] gives the
//! bench the primary inputs but the clock, which nothing reads and the
//! bench drives itself, and puts every flip-flop bit at the chain position
//! of the flip-flop of the same name. The stitcher orders the flip-flops
//! by name, so its cell identities are not those of the design. The
//! expected responses are the good values of a [`FaultSimulator`] on the
//! same pattern.
//!
//! # The sample and its mapping
//!
//! The sample is every fault of the netlist before scan: both polarities
//! of every net as a stem and of every sink pin. A sampled fault is
//! claimed detected when the flow reports its representative
//! [`Status::Detected`]. The copy injects the fault itself, at its own
//! site, so a claim made through a representative is checked as well.
//! What scan insertion adds (`scan_en`, `scan_in` and the scan operand of
//! every multiplexer) is no part of that netlist, so no fault there is
//! sampled.
//!
//! [`Stitched::verilog`] writes one `assign` per gate and every net keeps
//! its name, so a fault is a change to the lines that read or drive its
//! site ([`injection`]):
//!
//! | Site | The copy |
//! |---|---|
//! | the stem of a gate output | drives the net with the constant |
//! | the stem of a primary input or of a flip-flop output | reads the constant at every pin of the net |
//! | an input pin of a gate | reads the constant at that operand |
//! | the data input of a flip-flop | reads the constant at the data operand of its scan multiplexer |
//! | a primary output pin, the only read of a gate output | drives the net with the constant |
//!
//! The stem of a flip-flop output is forced where the capture logic reads
//! it. The read the next scan multiplexer makes and the `scan_out` port
//! are not pins of the netlist the patterns come from, and they stay as
//! they are, so the load and the unload are the ones the pattern assumes.
//! A site outside the table stops the test rather than being skipped.
//! Every line replaced is first rebuilt from the stitched netlist and
//! found exactly once in the good Verilog.
//!
//! # When it runs
//!
//! Whenever `iverilog` and `vvp` are both on `PATH`. When either is
//! absent the tests that need them pass without a replay, after one line
//! on standard error that says which binary is missing. That line and the
//! counts of the run are written past the capture of the test harness, so
//! the output of `cargo test` shows whether the oracle ran.

use std::collections::BTreeMap;
use std::fmt;
use std::fs::File;
use std::io::{ErrorKind, Write as _};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitStatus, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

use dft_atpg::atpg::{Flow, Status, TestSet};
use dft_atpg::export::{Expect, Pattern as ScanTest, Testbench};
use dft_atpg::fault::{
    Driver, FaultSite, GateId, GateKind, NetId, Netlist, PinId, ScanCellId, Sink, StuckAtFault,
};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{FaultSimulator, Pattern, Tri};

/// The number of chains [`sieve`] is stitched into: three flip-flops in
/// two chains, so the chains are of unequal length.
const CHAINS: usize = 2;

/// How long one `iverilog` or `vvp` process may run before the test gives
/// up on it. The bound is there to stop a process that hangs, not to time
/// one that works.
const BUDGET: Duration = Duration::from_secs(60);

fn input(builder: &mut DesignBuilder, name: &str) -> NetId {
    let net = builder.net(name);
    builder.add_primary_input(net);
    net
}

fn gate(builder: &mut DesignBuilder, name: &str, kind: GateKind, inputs: &[NetId]) -> NetId {
    let net = builder.net(name);
    builder.add_gate(kind, net, inputs);
    net
}

/// The design under test. Its primary inputs are `clk`, `a` and `b`, its
/// flip-flops `zeta`, `alpha` and `mid`, declared in that order, drive
/// `qz`, `qa` and `qm`, and none has a reset.
///
/// | Net | Function |
/// |---|---|
/// | `na` | `a'` |
/// | `t1`, `t2`, `t3` | `a qa`, `na qm`, `qa qm` |
/// | `sel` | `t1 + t2 + t3`, which is `qa` while `a` is 1 and `qm` while it is 0 |
/// | `x` | `sel XOR b` |
/// | `nm` | `(b + qz)'` |
/// | `dz` | `x` while `b` is 1 and `qz` while it is 0 |
/// | `y` | `(x qz)'` |
/// | `w` | `(qa XOR qz)'` |
///
/// `alpha` captures `x`, `mid` captures `nm` and `zeta` captures `dz`.
/// The primary outputs are `y` and `w`, each the only read of its net.
/// `t3` is the consensus of `t1` and `t2`: with `qa` and `qm` both 1 one
/// of the two is 1 whatever `a` is, so `sel` is the same function without
/// it.
fn sieve() -> Design {
    let mut builder = DesignBuilder::new("sieve");
    let clk = input(&mut builder, "clk");
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let qz = builder.net("qz");
    let qa = builder.net("qa");
    let qm = builder.net("qm");
    let na = gate(&mut builder, "na", GateKind::Not, &[a]);
    let t1 = gate(&mut builder, "t1", GateKind::And, &[a, qa]);
    let t2 = gate(&mut builder, "t2", GateKind::And, &[na, qm]);
    let t3 = gate(&mut builder, "t3", GateKind::And, &[qa, qm]);
    let sel = gate(&mut builder, "sel", GateKind::Or, &[t1, t2, t3]);
    let x = gate(&mut builder, "x", GateKind::Xor, &[sel, b]);
    let nm = gate(&mut builder, "nm", GateKind::Nor, &[b, qz]);
    let dz = gate(&mut builder, "dz", GateKind::Mux, &[qz, x, b]);
    let y = gate(&mut builder, "y", GateKind::Nand, &[x, qz]);
    let w = gate(&mut builder, "w", GateKind::Xnor, &[qa, qz]);
    builder.add_flip_flop("zeta", dz, qz, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("alpha", x, qa, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("mid", nm, qm, Clock::rising(clk), Reset::None);
    builder.add_primary_output(y);
    builder.add_primary_output(w);
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

fn stitch(design: &Design) -> Stitched {
    design
        .stitch(CHAINS)
        .unwrap_or_else(|diagnostics| panic!("a valid design was rejected: {diagnostics:?}"))
}

fn net(design: &Design, name: &str) -> NetId {
    design
        .netlist()
        .net_id(name)
        .unwrap_or_else(|| panic!("no net called {name}"))
}

/// The flip-flop of `design` called `name`.
fn cell(design: &Design, name: &str) -> ScanCellId {
    design
        .netlist()
        .scan_cells()
        .find(|&cell| design.flip_flop(cell).name() == name)
        .unwrap_or_else(|| panic!("no flip-flop called {name}"))
}

/// The stem of the net called `name`.
fn stem(design: &Design, name: &str) -> FaultSite {
    FaultSite::Stem(net(design, name))
}

/// The input pin at `position` of the gate that drives the net `name`.
fn gate_input(design: &Design, name: &str, position: usize) -> FaultSite {
    let netlist = design.netlist();
    let Driver::Gate(gate) = netlist.driver(net(design, name)) else {
        panic!("no gate drives {name}");
    };
    FaultSite::Pin(netlist.gate(gate).input_pin(position))
}

/// The data input pin of the flip-flop called `name`.
fn data_input(design: &Design, name: &str) -> FaultSite {
    FaultSite::Pin(design.netlist().scan_cell(cell(design, name)).d)
}

/// The primary output pin that reads the net called `name`.
fn output_pin(design: &Design, name: &str) -> FaultSite {
    let netlist = design.netlist();
    let net = net(design, name);
    let pin = netlist
        .primary_outputs()
        .iter()
        .find(|&&pin| netlist.pin(pin).net == net)
        .unwrap_or_else(|| panic!("no primary output reads {name}"));
    FaultSite::Pin(*pin)
}

/// Names `fault`, a fault of the netlist of `design`, for a report.
fn describe(design: &Design, fault: StuckAtFault) -> String {
    let netlist = design.netlist();
    let site = match fault.site {
        FaultSite::Stem(net) => format!("the stem of {}", netlist.net_name(net)),
        FaultSite::Pin(pin) => {
            let read = netlist.pin(pin);
            let net = netlist.net_name(read.net);
            match read.sink {
                Sink::GateInput { gate, position } => format!(
                    "input {position} of {}, which reads {net}",
                    netlist.net_name(netlist.gate(gate).output())
                ),
                Sink::PrimaryOutput(_) => format!("the primary output {net}"),
                Sink::PseudoPrimaryOutput(cell) => format!(
                    "the data input of {}, which reads {net}",
                    design.flip_flop(cell).name()
                ),
            }
        }
    };
    format!("{site} stuck at {}", u8::from(fault.stuck_at))
}

/// The sample: both polarities of every stem and of every pin of
/// `netlist`, stems first, in identity order, stuck at 0 before stuck at
/// 1. That is the uncollapsed universe of the fault model.
fn sample(netlist: &Netlist) -> Vec<StuckAtFault> {
    netlist
        .nets()
        .map(FaultSite::Stem)
        .chain(netlist.pins().map(FaultSite::Pin))
        .flat_map(|site| [site.stuck_at(false), site.stuck_at(true)])
        .collect()
}

/// Whether `test_set` claims to detect `fault`: whether the status of the
/// representative `fault` collapses to is [`Status::Detected`].
fn claims(test_set: &TestSet, fault: StuckAtFault) -> bool {
    let faults = test_set.faults();
    let representative = faults.mapping(fault).representative;
    let index = faults
        .representatives()
        .iter()
        .position(|&retained| retained == representative)
        .expect("a representative is one of the retained targets");
    test_set.statuses()[index] == Status::Detected
}

fn expect(value: Tri) -> Expect {
    match value {
        Tri::Zero => Expect::Zero,
        Tri::One => Expect::One,
        Tri::Unknown => panic!("a binary pattern left a response unknown"),
    }
}

/// Maps `patterns`, patterns of the netlist of `design`, to the scan
/// tests that replay them on `stitched`, the same design with scan.
///
/// # Panics
///
/// Panics if a flip-flop has a reset, if a gate or an observation reads
/// the clock, or if a pattern holds an X.
fn scan_tests(design: &Design, stitched: &Stitched, patterns: &[Pattern]) -> Vec<ScanTest> {
    let netlist = design.netlist();
    let clock = design.flip_flops()[0].clock().net;
    for flip_flop in design.flip_flops() {
        assert_eq!(
            (flip_flop.clock().net, flip_flop.reset()),
            (clock, Reset::None),
            "the netlist before scan is the capture function only of flip-flops \
             on one clock and without a reset, and {} is not one",
            flip_flop.name()
        );
    }
    assert!(
        netlist.fanout(clock).is_empty(),
        "the bench drives the clock itself, so no pattern bit can reach a read of it"
    );

    let position = |net: NetId| {
        netlist
            .combinational_inputs()
            .iter()
            .position(|&input| input == net)
            .expect("a pattern holds a bit for every primary input and flip-flop output")
    };
    let outputs = netlist.primary_outputs().len();
    // The flip-flop of the design behind each position of each chain.
    let chains: Vec<Vec<ScanCellId>> = stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| {
            chain
                .flip_flops()
                .iter()
                .map(|&scanned| cell(design, stitched.design().flip_flop(scanned).name()))
                .collect()
        })
        .collect();

    let mut simulator = FaultSimulator::new(netlist);
    let reports = simulator
        .simulate(patterns)
        .unwrap_or_else(|error| panic!("a pattern of the flow was rejected: {error}"));
    let mut tests = Vec::with_capacity(patterns.len());
    for report in &reports {
        for lane in 0..report.patterns {
            let number = report.first_pattern + lane;
            let bit = |net: NetId| match patterns[number].values()[position(net)] {
                Tri::Zero => false,
                Tri::One => true,
                Tri::Unknown => panic!("pattern {number} holds an X"),
            };
            let good = |observation: usize| expect(report.good_outputs[observation].lane(lane));
            tests.push(ScanTest {
                name: format!("atpg {number}"),
                load: chains
                    .iter()
                    .map(|chain| {
                        chain
                            .iter()
                            .map(|&cell| bit(netlist.scan_cell(cell).q))
                            .collect()
                    })
                    .collect(),
                inputs: netlist
                    .primary_inputs()
                    .iter()
                    .filter(|&&net| net != clock)
                    .map(|&net| bit(net))
                    .collect(),
                outputs: (0..outputs).map(good).collect(),
                response: chains
                    .iter()
                    .map(|chain| {
                        chain
                            .iter()
                            .map(|&cell| good(outputs + cell.index()))
                            .collect()
                    })
                    .collect(),
            });
        }
    }
    tests
}

/// The bench that replays `patterns` on `stitched`, as Verilog.
fn bench(design: &Design, stitched: &Stitched, patterns: &[Pattern]) -> String {
    Testbench::new(stitched, scan_tests(design, stitched, patterns))
        .unwrap_or_else(|error| panic!("a scan test does not fit the design: {error}"))
        .verilog()
}

/// What a faulted copy forces at one gate of the stitched design.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Forced {
    /// The value the gate drives, whatever it reads.
    output: Option<bool>,
    /// The value the gate reads at an input position, whatever the net
    /// there holds.
    inputs: BTreeMap<usize, bool>,
}

fn constant(value: bool) -> &'static str {
    if value {
        "1'b1"
    } else {
        "1'b0"
    }
}

/// The expression of one gate over `operands`, in pin order, with the
/// operators of IEEE 1364 for the function documented on [`GateKind`].
fn expression(kind: GateKind, operands: &[&str]) -> String {
    let joined = |operator: &str| operands.join(operator);
    match kind {
        GateKind::Buf => operands[0].to_owned(),
        GateKind::Not => format!("~{}", operands[0]),
        GateKind::And => joined(" & "),
        GateKind::Nand => format!("~({})", joined(" & ")),
        GateKind::Or => joined(" | "),
        GateKind::Nor => format!("~({})", joined(" | ")),
        GateKind::Xor => joined(" ^ "),
        GateKind::Xnor => format!("~({})", joined(" ^ ")),
        GateKind::Mux => format!(
            "{} ? {} : {}",
            operands[GateKind::MUX_SELECT],
            operands[GateKind::MUX_DATA1],
            operands[GateKind::MUX_DATA0]
        ),
        GateKind::Tie0 => constant(false).to_owned(),
        GateKind::Tie1 => constant(true).to_owned(),
    }
}

/// The line that assigns the output of `gate`, with `forced` applied.
fn assignment(netlist: &Netlist, gate: GateId, forced: &Forced) -> String {
    let view = netlist.gate(gate);
    let value = match forced.output {
        Some(value) => constant(value).to_owned(),
        None => {
            let operands: Vec<&str> = view
                .inputs()
                .iter()
                .enumerate()
                .map(|(position, &net)| match forced.inputs.get(&position) {
                    Some(&value) => constant(value),
                    None => netlist.net_name(net),
                })
                .collect();
            expression(view.kind(), &operands)
        }
    };
    format!("  assign {} = {value};\n", netlist.net_name(view.output()))
}

/// The gate of `stitched` that `gate` of `design` became: the one that
/// drives the net of the same name, with the same function of the same
/// nets.
fn twin(design: &Design, stitched: &Stitched, gate: GateId) -> GateId {
    let (before, after) = (design.netlist(), stitched.design().netlist());
    let shape = |netlist: &Netlist, gate: GateId| {
        let view = netlist.gate(gate);
        let inputs: Vec<String> = view
            .inputs()
            .iter()
            .map(|&net| netlist.net_name(net).to_owned())
            .collect();
        (view.kind(), inputs)
    };
    let name = before.net_name(before.gate(gate).output());
    let driven = after
        .net_id(name)
        .unwrap_or_else(|| panic!("the stitched design has no net called {name}"));
    let Driver::Gate(twin) = after.driver(driven) else {
        panic!("no gate drives {name} in the stitched design");
    };
    assert_eq!(
        shape(before, gate),
        shape(after, twin),
        "the gate that drives {name} changed with scan insertion"
    );
    twin
}

/// The multiplexer scan insertion put in front of the flip-flop `cell` of
/// `design`: its input [`GateKind::MUX_DATA0`] is the read the data input
/// of the flip-flop made.
fn scan_multiplexer(design: &Design, stitched: &Stitched, cell: ScanCellId) -> GateId {
    let (before, after) = (design.netlist(), stitched.design().netlist());
    let name = design.flip_flop(cell).name();
    let scanned = after
        .scan_cells()
        .find(|&scanned| stitched.design().flip_flop(scanned).name() == name)
        .unwrap_or_else(|| panic!("the stitched design has no flip-flop called {name}"));
    let Driver::Gate(multiplexer) = after.driver(after.pin(after.scan_cell(scanned).d).net) else {
        panic!("no gate drives the data input of {name} in the stitched design");
    };
    let view = after.gate(multiplexer);
    let data = before.pin(before.scan_cell(cell).d).net;
    assert_eq!(
        (
            view.kind(),
            after.net_name(view.inputs()[GateKind::MUX_DATA0])
        ),
        (GateKind::Mux, before.net_name(data)),
        "the scan multiplexer of {name} does not pass its data input"
    );
    multiplexer
}

/// Returns what injects `fault`, a fault of the netlist of `design`, into
/// `stitched`: what is forced at each gate of the stitched design, by gate
/// index. Nothing is forced when no pin reads the site.
///
/// # Panics
///
/// Panics for a primary output pin that is not the only read of a gate
/// output: the port is the net, so no line of the module separates that
/// read from the others.
fn injection(design: &Design, stitched: &Stitched, fault: StuckAtFault) -> BTreeMap<usize, Forced> {
    let netlist = design.netlist();
    let mut forced: BTreeMap<usize, Forced> = BTreeMap::new();
    let mut drive = |gate: GateId| {
        let twin = twin(design, stitched, gate).index();
        forced.entry(twin).or_default().output = Some(fault.stuck_at);
    };
    let mut pins: Vec<PinId> = Vec::new();
    match fault.site {
        FaultSite::Stem(net) => match netlist.driver(net) {
            Driver::Gate(gate) => drive(gate),
            Driver::PrimaryInput(_) | Driver::PseudoPrimaryInput(_) => {
                pins.extend(netlist.fanout(net));
            }
        },
        FaultSite::Pin(pin) => pins.push(pin),
    }
    for pin in pins {
        let read = netlist.pin(pin);
        match read.sink {
            Sink::GateInput { gate, position } => {
                let twin = twin(design, stitched, gate).index();
                forced
                    .entry(twin)
                    .or_default()
                    .inputs
                    .insert(position as usize, fault.stuck_at);
            }
            Sink::PseudoPrimaryOutput(cell) => {
                let multiplexer = scan_multiplexer(design, stitched, cell).index();
                forced
                    .entry(multiplexer)
                    .or_default()
                    .inputs
                    .insert(GateKind::MUX_DATA0, fault.stuck_at);
            }
            Sink::PrimaryOutput(_) => match netlist.driver(read.net) {
                Driver::Gate(gate) if netlist.fanout(read.net) == [pin] => {
                    let twin = twin(design, stitched, gate).index();
                    forced.entry(twin).or_default().output = Some(fault.stuck_at);
                }
                _ => panic!(
                    "{} cannot be injected: the port is not the only read of a gate output",
                    describe(design, fault)
                ),
            },
        }
    }
    forced
}

/// Returns the Verilog of `stitched` with `fault` injected, or `None`
/// when no pin reads the site, so that no copy differs from the good
/// design.
fn mutant(design: &Design, stitched: &Stitched, fault: StuckAtFault) -> Option<String> {
    let netlist = stitched.design().netlist();
    let forced = injection(design, stitched, fault);
    if forced.is_empty() {
        return None;
    }
    let mut text = stitched.verilog();
    for gate in netlist.gates() {
        let Some(forced) = forced.get(&gate.index()) else {
            continue;
        };
        let good = assignment(netlist, gate, &Forced::default());
        assert_eq!(
            text.matches(&good).count(),
            1,
            "the good design does not hold exactly one `{}`",
            good.trim()
        );
        text = text.replace(&good, &assignment(netlist, gate, forced));
    }
    Some(text)
}

/// The lines of `mutant` that differ from `good`, each after the line it
/// replaces.
fn edits(good: &str, mutant: &str) -> Vec<(String, String)> {
    assert_eq!(good.lines().count(), mutant.lines().count());
    good.lines()
        .zip(mutant.lines())
        .filter(|(before, after)| before != after)
        .map(|(before, after)| (before.trim().to_owned(), after.trim().to_owned()))
        .collect()
}

/// Writes one line to standard error past the capture of the test
/// harness, so that a run of `cargo test` shows it.
fn announce(line: &str) {
    let mut text = line.to_owned();
    text.push('\n');
    // Nothing depends on the line being read.
    let _ = std::io::stderr().write_all(text.as_bytes());
}

/// The compiler and the runtime of a Verilog simulator, by the names they
/// are launched under, and how long one process of each may run.
#[derive(Clone, Copy, Debug)]
struct Simulator<'a> {
    compiler: &'a str,
    runtime: &'a str,
    compile_budget: Duration,
    run_budget: Duration,
}

/// Icarus Verilog.
const ICARUS: Simulator<'static> = Simulator {
    compiler: "iverilog",
    runtime: "vvp",
    compile_budget: BUDGET,
    run_budget: BUDGET,
};

/// How a replay ended, once it was compiled and ran to its end.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Replay {
    /// The exit status of the runtime, or `None` when a signal ended it.
    status: Option<i32>,
    /// What the runtime wrote, standard output and standard error.
    output: String,
}

/// Why a replay has no end to report. Each of these fails the test that
/// asked for the replay.
#[derive(Debug)]
enum ReplayError {
    /// A binary could not be launched, or could not be waited for.
    Launch {
        program: String,
        error: std::io::Error,
    },
    /// The compiler refused the design or the bench.
    Compile { output: String },
    /// A process was still running when its budget ran out. It was killed.
    Timeout { program: String, budget: Duration },
}

impl fmt::Display for ReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ReplayError::Launch { program, error } => {
                write!(f, "cannot run `{program}`: {error}")
            }
            ReplayError::Compile { output } => {
                write!(f, "the design and its bench do not compile:\n{output}")
            }
            ReplayError::Timeout { program, budget } => {
                write!(f, "`{program}` was still running after {budget:?}")
            }
        }
    }
}

/// Counts the directories the process makes for its replays.
static REPLAYS: AtomicUsize = AtomicUsize::new(0);

/// A directory of its own for one replay, under the temporary directory
/// Cargo gives the integration tests.
fn scratch() -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!(
        "icarus-oracle-{}-{}",
        std::process::id(),
        REPLAYS.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("create a directory for the replay");
    dir
}

/// Runs `command`, launched as `program`, until it exits or `budget` runs
/// out, and returns its exit status with what it wrote. The output goes
/// through the file `log`, so a process that writes much never waits for
/// a reader. A process out of budget is killed; a helper it started
/// itself is not tracked and is left to end by its own means.
fn run(
    command: &mut Command,
    program: &str,
    log: &Path,
    budget: Duration,
) -> Result<(ExitStatus, String), ReplayError> {
    let launch = |error: std::io::Error| ReplayError::Launch {
        program: program.to_owned(),
        error,
    };
    let stdout = File::create(log).expect("create the log of the process");
    let stderr = stdout.try_clone().expect("share the log of the process");
    let mut child = command
        .stdin(Stdio::null())
        .stdout(stdout)
        .stderr(stderr)
        .spawn()
        .map_err(launch)?;
    let deadline = Instant::now() + budget;
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break status,
            Ok(None) if Instant::now() < deadline => {
                std::thread::sleep(Duration::from_millis(2));
            }
            ended => {
                // Out of budget, or the process cannot be waited for:
                // either way it must not outlive the test.
                let _ = child.kill();
                let _ = child.wait();
                return Err(match ended {
                    Err(error) => launch(error),
                    Ok(_) => ReplayError::Timeout {
                        program: program.to_owned(),
                        budget,
                    },
                });
            }
        }
    };
    let output = std::fs::read(log).expect("read the log of the process");
    Ok((status, String::from_utf8_lossy(&output).into_owned()))
}

impl Simulator<'_> {
    /// Compiles `design` with `bench` and runs the result to its end.
    fn replay(&self, design: &str, bench: &str) -> Result<Replay, ReplayError> {
        let dir = scratch();
        std::fs::write(dir.join("design.v"), design).expect("write the design");
        std::fs::write(dir.join("bench.v"), bench).expect("write the bench");
        let replay = self.replay_in(&dir);
        let removed = std::fs::remove_dir_all(&dir);
        // A replay that failed is reported as it failed, whatever became
        // of its directory.
        if replay.is_ok() {
            removed.expect("remove the directory of the replay");
        }
        replay
    }

    fn replay_in(&self, dir: &Path) -> Result<Replay, ReplayError> {
        let image = dir.join("replay.vvp");
        let (compiled, output) = run(
            Command::new(self.compiler)
                .arg("-o")
                .arg(&image)
                .arg(dir.join("design.v"))
                .arg(dir.join("bench.v")),
            self.compiler,
            &dir.join("compile.log"),
            self.compile_budget,
        )?;
        if !compiled.success() {
            return Err(ReplayError::Compile { output });
        }
        // `-N` makes `$stop` end the run with status 1. Without it the
        // runtime would wait for a command.
        let (ran, output) = run(
            Command::new(self.runtime).arg("-N").arg(&image),
            self.runtime,
            &dir.join("replay.log"),
            self.run_budget,
        )?;
        Ok(Replay {
            status: ran.code(),
            output,
        })
    }
}

/// Returns whether both binaries of Icarus Verilog are on `PATH`. The
/// first call that finds one absent says so on standard error. A binary
/// that is there and cannot be run is not a reason to skip.
fn have_icarus() -> bool {
    static FOUND: OnceLock<bool> = OnceLock::new();
    *FOUND.get_or_init(|| {
        for binary in [ICARUS.compiler, ICARUS.runtime] {
            match Command::new(binary).arg("-V").stdin(Stdio::null()).output() {
                Ok(_) => {}
                Err(error) if error.kind() == ErrorKind::NotFound => {
                    announce(&format!(
                        "icarus stuck-at oracle: skipped, `{binary}` is not on PATH"
                    ));
                    return false;
                }
                Err(error) => panic!("cannot run `{binary}`: {error}"),
            }
        }
        true
    })
}

/// What the bench concluded about the design it was replayed on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Verdict {
    /// Every response was the expected one and the bench finished.
    Passed,
    /// The bench stopped on a response that differs from the expected
    /// one.
    Mismatch,
}

/// Reads the verdict of the bench from the end of `replay`.
///
/// # Panics
///
/// Panics for an end that is neither: an exit status other than 0 and 1,
/// a death by signal, or a status that what the bench wrote contradicts.
fn verdict(replay: &Replay) -> Verdict {
    let passed = replay.output.contains("pass: ");
    let mismatch = replay.output.contains("mismatch: ");
    match (replay.status, passed, mismatch) {
        (Some(0), true, false) => Verdict::Passed,
        (Some(1), false, true) => Verdict::Mismatch,
        _ => panic!(
            "the replay ended neither in a pass nor in a mismatch: exit status {:?}\n{}",
            replay.status, replay.output
        ),
    }
}

/// Replays `bench` on `design` with Icarus Verilog and returns the
/// verdict. A replay with no end to report fails the test.
fn oracle(design: &str, bench: &str) -> Verdict {
    match ICARUS.replay(design, bench) {
        Ok(replay) => verdict(&replay),
        Err(error) => panic!("{error}"),
    }
}

/// The faults [`sieve`] must be claimed and shown to detect, one of each
/// kind of site, each with a detecting vector worked by hand.
fn fixtures(design: &Design) -> Vec<StuckAtFault> {
    vec![
        // The stem of a gate output. `alpha` captures `x`, so any vector
        // with `x` at 1 shows it: `a = 1`, `qa = 1`, `b = 0`.
        stem(design, "x").stuck_at(false),
        // The stem of a primary input, read by `na` and `t1`. With
        // `a = 0`, `qa = 1`, `qm = 0`, `sel` is `qm = 0`; at 1 it is
        // `qa = 1`, and `x`, which `alpha` captures, follows it.
        stem(design, "a").stuck_at(true),
        // The stem of a flip-flop output, read by `t1`, `t3` and `w`.
        // With `qa = 1` and `qz = 1`, `w` is 1; at 0 it is 0.
        stem(design, "qa").stuck_at(false),
        // One branch of `qz`, at input 1 of `y`. With `x = 1` and
        // `qz = 0`, `y` is 1; with that read at 1 it is 0.
        gate_input(design, "y", 1).stuck_at(true),
        // The data input of a flip-flop. `nm` is 0 whenever `b` is 1, and
        // `mid` then captures 0; with the pin at 1 it captures 1.
        data_input(design, "mid").stuck_at(true),
        // A primary output pin. `w` is 1 whenever `qa` equals `qz`.
        output_pin(design, "w").stuck_at(false),
    ]
}

#[test]
fn the_flip_flops_are_chained_by_name_and_not_by_declaration() {
    let design = sieve();
    let stitched = stitch(&design);
    let declared: Vec<&str> = design
        .flip_flops()
        .iter()
        .map(|flip_flop| flip_flop.name())
        .collect();
    assert_eq!(declared, ["zeta", "alpha", "mid"]);
    let chains: Vec<Vec<&str>> = stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| {
            chain
                .flip_flops()
                .iter()
                .map(|&scanned| stitched.design().flip_flop(scanned).name())
                .collect()
        })
        .collect();
    assert_eq!(chains, [vec!["alpha", "mid"], vec!["zeta"]]);
    assert_eq!(stitched.chain_map().shift_cycles(), 2);
}

#[test]
fn a_pattern_becomes_a_scan_test_placed_by_flip_flop_name() {
    const O: Tri = Tri::Zero;
    const I: Tri = Tri::One;
    let design = sieve();
    let stitched = stitch(&design);
    // The inputs are clk, a, b, qz, qa, qm. With a = 1, b = 1, qz = 0,
    // qa = 0 and qm = 1: sel = qa = 0, x = sel XOR b = 1, nm = (b + qz)' =
    // 0, dz = x = 1 since b is 1, y = (x qz)' = 1 and w = (qa XOR qz)' =
    // 1. The clock bit is 1 here and takes no part.
    let pattern = Pattern::new([I, I, I, O, O, I]);
    assert_eq!(
        scan_tests(&design, &stitched, &[pattern]),
        [ScanTest {
            name: "atpg 0".to_owned(),
            // Chain 0 is alpha, mid and chain 1 is zeta: qa, qm and qz.
            load: vec![vec![false, true], vec![false]],
            // a and b.
            inputs: vec![true, true],
            // y and w.
            outputs: vec![Expect::One, Expect::One],
            // alpha captures x, mid captures nm and zeta captures dz.
            response: vec![vec![Expect::One, Expect::Zero], vec![Expect::One]],
        }]
    );
}

#[test]
fn a_fault_is_injected_on_the_lines_that_read_or_drive_its_site() {
    let design = sieve();
    let stitched = stitch(&design);
    let good = stitched.verilog();
    let changed = |fault: StuckAtFault| {
        let mutant = mutant(&design, &stitched, fault)
            .unwrap_or_else(|| panic!("{} changes nothing", describe(&design, fault)));
        edits(&good, &mutant)
    };
    let pair = |before: &str, after: &str| (before.to_owned(), after.to_owned());

    assert_eq!(
        changed(stem(&design, "x").stuck_at(false)),
        [pair("assign x = sel ^ b;", "assign x = 1'b0;")]
    );
    assert_eq!(
        changed(gate_input(&design, "y", 1).stuck_at(true)),
        [pair("assign y = ~(x & qz);", "assign y = ~(x & 1'b1);")]
    );
    assert_eq!(
        changed(gate_input(&design, "dz", GateKind::MUX_SELECT).stuck_at(false)),
        [pair(
            "assign dz = b ? x : qz;",
            "assign dz = 1'b0 ? x : qz;"
        )]
    );
    // Both branches of a primary input, and nothing else.
    assert_eq!(
        changed(stem(&design, "a").stuck_at(true)),
        [
            pair("assign na = ~a;", "assign na = ~1'b1;"),
            pair("assign t1 = a & qa;", "assign t1 = 1'b1 & qa;"),
        ]
    );
    // Every read the capture logic makes of a flip-flop output. `mid`
    // follows `alpha` in chain 0, and the read its scan multiplexer makes
    // of `qa` stays.
    assert!(good.contains("  assign mid_sd = scan_en ? qa : nm;\n"));
    assert_eq!(
        changed(stem(&design, "qa").stuck_at(false)),
        [
            pair("assign t1 = a & qa;", "assign t1 = a & 1'b0;"),
            pair("assign t3 = qa & qm;", "assign t3 = 1'b0 & qm;"),
            pair("assign w = ~(qa ^ qz);", "assign w = ~(1'b0 ^ qz);"),
        ]
    );
    // The data input of a flip-flop is the data operand of its scan
    // multiplexer, and the other reads of `nm`, of which there are none
    // here, and of `x` below, stay.
    assert_eq!(
        changed(data_input(&design, "mid").stuck_at(true)),
        [pair(
            "assign mid_sd = scan_en ? qa : nm;",
            "assign mid_sd = scan_en ? qa : 1'b1;"
        )]
    );
    assert_eq!(
        changed(data_input(&design, "alpha").stuck_at(false)),
        [pair(
            "assign alpha_sd = scan_en ? scan_in[0] : x;",
            "assign alpha_sd = scan_en ? scan_in[0] : 1'b0;"
        )]
    );
    // A primary output pin that is the only read of its net.
    assert_eq!(
        changed(output_pin(&design, "w").stuck_at(false)),
        [pair("assign w = ~(qa ^ qz);", "assign w = 1'b0;")]
    );
    // Nothing reads the clock in the netlist the patterns come from.
    for stuck_at in [false, true] {
        assert_eq!(
            mutant(&design, &stitched, stem(&design, "clk").stuck_at(stuck_at)),
            None
        );
    }
}

#[test]
fn every_sampled_fault_can_be_injected_and_the_fixtures_are_claimed() {
    let design = sieve();
    let stitched = stitch(&design);
    let good = stitched.verilog();
    let test_set = Flow::new(design.netlist()).run();
    let sample = sample(design.netlist());
    // 16 nets (3 primary inputs, 3 flip-flop outputs, 10 gate outputs)
    // and 26 pins (21 gate inputs, 2 primary outputs, 3 data inputs).
    assert_eq!(sample.len(), 2 * (16 + 26));
    for &fault in &sample {
        match mutant(&design, &stitched, fault) {
            Some(mutant) => assert_ne!(mutant, good, "{}", describe(&design, fault)),
            // Only a fault nothing reads has no copy, and a pattern
            // cannot detect one.
            None => assert!(
                fault.site == stem(&design, "clk") && !claims(&test_set, fault),
                "{}",
                describe(&design, fault)
            ),
        }
    }
    for fault in fixtures(&design) {
        assert!(sample.contains(&fault), "{}", describe(&design, fault));
        assert!(
            claims(&test_set, fault),
            "the flow does not claim {}",
            describe(&design, fault)
        );
    }
    // The consensus term stuck at 0 has no test, so no run may claim it.
    assert!(!claims(&test_set, stem(&design, "t3").stuck_at(false)));
}

#[test]
fn icarus_rejects_every_sampled_mutant_the_flow_claims_to_detect() {
    let design = sieve();
    let stitched = stitch(&design);
    let test_set = Flow::new(design.netlist()).run();
    let bench = bench(&design, &stitched, test_set.patterns());
    let sample = sample(design.netlist());
    let claimed: Vec<StuckAtFault> = sample
        .iter()
        .copied()
        .filter(|&fault| claims(&test_set, fault))
        .collect();
    assert!(!claimed.is_empty(), "the flow claims no sampled fault");
    if !have_icarus() {
        return;
    }

    assert_eq!(
        oracle(&stitched.verilog(), &bench),
        Verdict::Passed,
        "the good design fails the bench of its own patterns"
    );
    let mut rejected = Vec::new();
    let mut survivors = Vec::new();
    for &fault in &claimed {
        let mutant = mutant(&design, &stitched, fault).unwrap_or_else(|| {
            panic!(
                "{} is claimed detected and nothing reads it",
                describe(&design, fault)
            )
        });
        match oracle(&mutant, &bench) {
            Verdict::Mismatch => rejected.push(fault),
            Verdict::Passed => survivors.push(describe(&design, fault)),
        }
    }
    announce(&format!(
        "icarus stuck-at oracle: {} faults sampled, {} claimed detected by {} patterns, \
         {} rejected by the oracle",
        sample.len(),
        claimed.len(),
        test_set.patterns().len(),
        rejected.len()
    ));
    assert!(
        survivors.is_empty(),
        "the bench passes on {} of the {} mutants the flow claims to detect: {survivors:#?}",
        survivors.len(),
        claimed.len()
    );
    for fault in fixtures(&design) {
        assert!(
            rejected.contains(&fault),
            "the oracle did not reject {}",
            describe(&design, fault)
        );
    }
}

#[test]
fn icarus_passes_a_mutant_that_has_no_test() {
    let design = sieve();
    let stitched = stitch(&design);
    let test_set = Flow::new(design.netlist()).run();
    let bench = bench(&design, &stitched, test_set.patterns());
    // `sel` is the same function with `t3` at 0, so this copy differs
    // from the good design in its text and in no response. A harness that
    // rejected every copy it was given would reject this one too.
    let fault = stem(&design, "t3").stuck_at(false);
    let mutant = mutant(&design, &stitched, fault).expect("a gate drives t3");
    assert_eq!(
        edits(&stitched.verilog(), &mutant),
        [(
            "assign t3 = qa & qm;".to_owned(),
            "assign t3 = 1'b0;".to_owned()
        )]
    );
    if !have_icarus() {
        return;
    }
    assert_eq!(oracle(&mutant, &bench), Verdict::Passed);
}

#[test]
fn a_verdict_needs_the_exit_status_and_the_report_to_agree() {
    let replay = |status: Option<i32>, output: &str| Replay {
        status,
        output: output.to_owned(),
    };
    let pass = "atpg 0: pass\npass: 1 pattern, 5 comparisons\n";
    let mismatch = "mismatch: pattern 0 (atpg 0): y expected 1'b1, got 0\n";
    assert_eq!(verdict(&replay(Some(0), pass)), Verdict::Passed);
    assert_eq!(verdict(&replay(Some(1), mismatch)), Verdict::Mismatch);
    for (status, output) in [
        // A stop with no mismatch reported, and a mismatch reported by a
        // run that did not stop.
        (Some(1), pass),
        (Some(0), mismatch),
        // A run that reported nothing.
        (Some(0), ""),
        (Some(1), ""),
        // Any other status, and a death by signal.
        (Some(2), mismatch),
        (None, mismatch),
    ] {
        let ended = std::panic::catch_unwind(|| verdict(&replay(status, output)));
        assert!(ended.is_err(), "{status:?} with {output:?} is a verdict");
    }
}

#[test]
fn a_binary_that_cannot_be_launched_is_an_error() {
    let missing = "dft-atpg-no-such-simulator";
    for simulator in [
        Simulator {
            compiler: missing,
            ..ICARUS
        },
        Simulator {
            runtime: missing,
            ..ICARUS
        },
    ] {
        // The runtime is only launched once the compiler has succeeded.
        if simulator.compiler != missing && !have_icarus() {
            continue;
        }
        let error = simulator
            .replay("module idle;\nendmodule\n", "module idle_tb;\nendmodule\n")
            .expect_err("a binary that does not exist was launched");
        assert!(
            matches!(&error, ReplayError::Launch { program, .. } if program == missing),
            "{error}"
        );
    }
}

#[test]
fn a_design_that_does_not_compile_is_an_error() {
    if !have_icarus() {
        return;
    }
    let design = sieve();
    let stitched = stitch(&design);
    let test_set = Flow::new(design.netlist()).run();
    let bench = bench(&design, &stitched, test_set.patterns());
    // An operand with no operator after it.
    let broken = stitched
        .verilog()
        .replace("  assign x = sel ^ b;\n", "  assign x = sel ^ ;\n");
    assert_ne!(broken, stitched.verilog());
    let error = ICARUS
        .replay(&broken, &bench)
        .expect_err("a design with a syntax error compiled");
    assert!(matches!(error, ReplayError::Compile { .. }), "{error}");
}

#[test]
fn a_replay_that_outlives_its_budget_is_killed_and_is_an_error() {
    if !have_icarus() {
        return;
    }
    // A clock that never stops, and nothing that finishes the run.
    let endless = "module endless_tb;\n  reg tick = 1'b0;\n  always #1 tick = ~tick;\nendmodule\n";
    // The compiler keeps its budget, so a slow host cannot make this a
    // timeout of the wrong process.
    let hasty = Simulator {
        run_budget: Duration::from_millis(300),
        ..ICARUS
    };
    let started = Instant::now();
    let error = hasty
        .replay("module idle;\nendmodule\n", endless)
        .expect_err("a run with no end ended");
    assert!(
        matches!(&error, ReplayError::Timeout { program, .. } if program == "vvp"),
        "{error}"
    );
    assert!(
        started.elapsed() < BUDGET,
        "the run was not stopped at its budget"
    );
}
