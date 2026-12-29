//! Replays launch-on-capture and launch-on-shift tests on copies of a
//! stitched design with a delayed signal, with Icarus Verilog as the judge
//! of the two-frame transition fault simulators.
//!
//! Provenance: original construction. Both circuits are wired by hand from
//! the equations in their doc comments.
//! Oracle: Icarus Verilog 12.0, run as an external black-box binary, with
//! `iverilog -o replay.vvp design.v bench.v` and `vvp -N replay.vvp`.
//!
//! # What is checked
//!
//! For each circuit, [`TransitionSimulator`] runs a list of fully
//! specified patterns over every transition fault of the netlist before
//! scan, [`launch_on_capture`] turns the batch into scan tests, and the
//! bench [`Testbench`] writes is replayed on the good stitched design and
//! on one delayed copy of it for every fault. The good design must pass,
//! and the bench must stop on exactly the copies of the faults the
//! simulator reports detected. [`launch_on_shift`] is checked the same
//! way over every binary launch-on-shift test of the circuit, pushed-out
//! bits included, with [`LaunchOnShiftSimulator`] as the simulator under
//! test.
//!
//! # How a delay is injected
//!
//! The bench clocks the launch and the capture edge 4 time units apart. A
//! load or unload edge comes every 10, and the launch edge comes 10 after
//! the load edge before it, under launch on shift as under launch on
//! capture. A copy replaces what the reads of the fault site see, `now`,
//! with
//!
//! ```text
//! was  = now as it was 7 time units ago (a transport delay)
//! late = now & was      slow to rise
//! late = now | was      slow to fall
//! ```
//!
//! so for a slow-to-rise site a fall arrives at once and a rise 7 units
//! late, and the mirror case for slow to fall.
//!
//! - **Frame 1.** Since the edge before the launch 10 units passed, so
//!   `was` equals `now` and the site holds its good frame 1 value. Under
//!   launch on shift that edge is a shift, which leaves the chain in the
//!   frame-1 state.
//! - **Frame 2.** The bench compares the outputs 3 units after the launch
//!   edge and captures 4 units after it, both before `was` has changed. A
//!   site that had to make the delayed edge therefore still holds the
//!   frame 1 value, and one that had not holds its good value: the stuck-at
//!   fault of [`TransitionFault::stuck_at`] exactly when frame 1 launches
//!   it, which is the fault model.
//! - **Shift.** The scan operand of every scan multiplexer, the chain
//!   reads of the flip-flop outputs and `scan_out` are not sites of the
//!   netlist before scan and are not touched, and while `scan_en` is 1 the
//!   delayed data operand is not selected. The delay cannot disturb a
//!   load or an unload, and `was` has caught up with `now` by every
//!   launch edge: 7 is shorter than the 10 between two shifts.
//!
//! `late` is built without an inertial delay on purpose. A zero-width pulse
//! on `now`, which a simulator may produce while several nets change at one
//! edge, ends at once in `late`. A delayed `assign` would turn it into a
//! 7-unit pulse the fault does not have.
//!
//! # When it runs
//!
//! Whenever `iverilog` and `vvp` are both on `PATH`. A missing binary
//! fails the test with `DFT_ATPG_REQUIRE_ORACLES` set. Otherwise the tests
//! that need it pass without a replay after one line on standard error.

use std::collections::BTreeSet;

use dft_atpg::atpg::{ShiftFlow, ShiftTestSet, TransitionFlow, TransitionStatus};
use dft_atpg::export::{
    launch_on_capture, launch_on_shift, Capture, Expect, LaunchError, Pattern as ScanTest, Stil,
    Testbench,
};
use dft_atpg::fault::{
    transition_faults, Driver, FaultSite, GateKind, NetId, Netlist, Transition, TransitionFault,
};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{
    LaunchOnShiftBatchReport, LaunchOnShiftSimulator, Pattern, ShiftPattern, TransitionSimulator,
    Tri,
};

#[path = "common/icarus.rs"]
mod icarus;
#[path = "common/shift.rs"]
mod shift;

use icarus::*;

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

fn build(builder: DesignBuilder) -> Design {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

/// A two-bit counter with an enable: `d0 = q0 XOR en`, `d1 = q1 XOR
/// (q0 en)` and the only primary output is `carry = q1 q0 en`.
fn counter() -> Design {
    let mut builder = DesignBuilder::new("counter");
    let clk = input(&mut builder, "clk");
    let en = input(&mut builder, "en");
    let q0 = builder.net("q0");
    let q1 = builder.net("q1");
    let t = gate(&mut builder, "t", GateKind::And, &[q0, en]);
    let d0 = gate(&mut builder, "d0", GateKind::Xor, &[q0, en]);
    let d1 = gate(&mut builder, "d1", GateKind::Xor, &[q1, t]);
    let carry = gate(&mut builder, "carry", GateKind::And, &[q1, t]);
    builder.add_flip_flop("low", d0, q0, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("high", d1, q1, Clock::rising(clk), Reset::None);
    builder.add_primary_output(carry);
    build(builder)
}

/// Three flip-flops, declared out of name order, behind reconvergent
/// logic: `sel` is `qa` while `a` is 1 and `qm` while it is 0, `x = sel
/// XOR b`, `nm = (b + qz)'`, `dz = b ? x : qz`, `y = (x qz)'` and `w =
/// (qa XOR qz)'`. `alpha` captures `x`, `mid` captures `nm` and `zeta`
/// captures `dz`.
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
    let sel = gate(&mut builder, "sel", GateKind::Or, &[t1, t2]);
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
    build(builder)
}

fn stitch(design: &Design, chains: usize) -> Stitched {
    design
        .stitch(chains)
        .unwrap_or_else(|diagnostics| panic!("a valid design was rejected: {diagnostics:?}"))
}

/// The pattern written as one of `0`, `1` and `X` per combinational input
/// of the netlist before scan: the primary inputs, `clk` first, then the
/// flip-flop outputs in declaration order.
fn pattern(text: &str) -> Pattern {
    Pattern::new(
        text.chars()
            .map(|character| match character {
                '0' => Tri::Zero,
                '1' => Tri::One,
                'X' => Tri::Unknown,
                other => panic!("`{other}` is not a pattern value"),
            })
            .collect::<Vec<_>>(),
    )
}

/// The inputs are `clk`, `en`, `q0`, `q1`.
fn counter_patterns() -> Vec<Pattern> {
    ["0100", "0110", "0101", "0111", "0010"]
        .map(pattern)
        .to_vec()
}

/// The inputs are `clk`, `a`, `b`, `qz`, `qa`, `qm`.
fn sieve_patterns() -> Vec<Pattern> {
    [
        "000000", "011010", "010101", "001111", "010110", "000011", "011100",
    ]
    .map(pattern)
    .to_vec()
}

/// Each circuit with its chain count and patterns. The sieve has three
/// flip-flops in two chains, so its chains are of unequal length.
fn circuits() -> [(Design, usize, Vec<Pattern>); 2] {
    [
        (counter(), 1, counter_patterns()),
        (sieve(), 2, sieve_patterns()),
    ]
}

/// The scan tests of `patterns` and the faults the simulator reports.
fn simulate(
    design: &Design,
    stitched: &Stitched,
    patterns: &[Pattern],
    fill: bool,
) -> (Vec<ScanTest>, BTreeSet<TransitionFault>) {
    let mut simulator = TransitionSimulator::new(design.netlist());
    let reports = simulator
        .simulate(patterns)
        .expect("the patterns fit the netlist");
    let tests = patterns
        .chunks(64)
        .zip(&reports)
        .flat_map(|(batch, report)| {
            launch_on_capture(design, stitched, batch, report, fill)
                .unwrap_or_else(|error| panic!("{error}"))
        })
        .collect();
    let detected = simulator
        .detections()
        .iter()
        .map(|detection| detection.fault)
        .collect();
    (tests, detected)
}

fn bench(stitched: &Stitched, tests: Vec<ScanTest>) -> String {
    Testbench::new(stitched, tests)
        .unwrap_or_else(|error| panic!("a scan test does not fit the design: {error}"))
        .verilog()
}

/// Returns the Verilog of `stitched` with the delay of `fault` injected as
/// the module documentation describes, or `None` when no pin reads the
/// site.
fn delayed(design: &Design, stitched: &Stitched, fault: TransitionFault) -> Option<String> {
    let before: &Netlist = design.netlist();
    let after = stitched.design().netlist();
    // Where the stuck-at fault at the site is forced is where the delayed
    // signal is read.
    let forced = injection(design, stitched, fault.stuck_at());
    if forced.is_empty() {
        return None;
    }
    let site_net = match fault.site {
        FaultSite::Stem(net) => net,
        FaultSite::Pin(pin) => before.pin(pin).net,
    };
    let mut now = before.net_name(site_net).to_owned();
    let mut text = stitched.verilog();
    for gate in after.gates() {
        let Some(forced) = forced.get(&gate.index()) else {
            continue;
        };
        let view = after.gate(gate);
        let mut operands: Vec<&str> = view
            .inputs()
            .iter()
            .map(|&net| after.net_name(net))
            .collect();
        let output = after.net_name(view.output());
        let good = format!(
            "  assign {output} = {};\n",
            expression(view.kind(), &operands)
        );
        assert_eq!(text.matches(&good).count(), 1, "no line `{}`", good.trim());
        let line = if forced.output.is_some() {
            // The gate drives the site: what it computes is `now` and the
            // net carries the delayed signal.
            now = expression(view.kind(), &operands);
            format!("  assign {output} = tdf_late;\n")
        } else {
            for &position in forced.inputs.keys() {
                operands[position] = "tdf_late";
            }
            format!(
                "  assign {output} = {};\n",
                expression(view.kind(), &operands)
            )
        };
        text = text.replace(&good, &line);
    }
    // A stem that is a gate output is driven by that gate, not read from it.
    assert!(
        !matches!(
            (fault.site, before.driver(site_net)),
            (FaultSite::Stem(_), Driver::Gate(_))
        ) || now != before.net_name(site_net)
    );
    let operator = match fault.transition {
        Transition::SlowToRise => '&',
        Transition::SlowToFall => '|',
    };
    let delay = format!(
        "  wire tdf_now;\n  wire tdf_late;\n  reg tdf_was;\n  \
         assign tdf_now = {now};\n  \
         always begin\n    tdf_was <= #7 tdf_now;\n    @(tdf_now);\n  end\n  \
         assign tdf_late = tdf_now {operator} tdf_was;\n"
    );
    // Before the first assignment, after every declaration.
    let at = text
        .find("  assign ")
        .expect("the design has an assignment");
    text.insert_str(at, &delay);
    Some(text)
}

/// The faults whose delayed copy the bench stops on.
fn rejected(design: &Design, stitched: &Stitched, bench: &str) -> BTreeSet<TransitionFault> {
    transition_faults(design.netlist())
        .filter(|&fault| {
            delayed(design, stitched, fault)
                .is_some_and(|copy| oracle(&copy, bench) == Verdict::Mismatch)
        })
        .collect()
}

// --- Launch on shift --------------------------------------------------------

/// A launch-on-shift test written as `0`, `1` and `X`: one character per
/// combinational input of the loaded state, in the order of [`pattern`],
/// then, if given, one per chain for the pushed-out bits. None given
/// leaves every pushed-out bit unknown.
fn shift_test(loaded: &str, pushed: &str) -> ShiftPattern {
    let parse = |text: &str| -> Vec<Tri> {
        text.chars()
            .map(|character| match character {
                '0' => Tri::Zero,
                '1' => Tri::One,
                'X' => Tri::Unknown,
                other => panic!("`{other}` is not a pattern value"),
            })
            .collect()
    };
    ShiftPattern::new(Pattern::new(parse(loaded))).with_pushed_out(parse(pushed))
}

/// Every binary launch-on-shift test of a netlist with `inputs`
/// combinational inputs stitched into `chains` chains: every loaded state,
/// primary input vector and pushed-out bit vector, word by word.
fn every_binary(inputs: usize, chains: usize) -> Vec<ShiftPattern> {
    (0..1usize << (inputs + chains))
        .map(|word| {
            let bit = |position: usize| {
                if word >> position & 1 == 1 {
                    Tri::One
                } else {
                    Tri::Zero
                }
            };
            ShiftPattern::new(Pattern::new((0..inputs).map(bit).collect::<Vec<_>>()))
                .with_pushed_out((0..chains).map(bit).collect::<Vec<_>>())
        })
        .collect()
}

/// The scan tests of `tests` and the faults the simulator reports.
fn shift_simulate(
    design: &Design,
    stitched: &Stitched,
    tests: &[ShiftPattern],
    fill: bool,
) -> (Vec<ScanTest>, BTreeSet<TransitionFault>) {
    let mut simulator =
        LaunchOnShiftSimulator::new(design, stitched).unwrap_or_else(|error| panic!("{error}"));
    let reports = simulator.simulate(tests).expect("the tests fit the design");
    let scan_tests = tests
        .chunks(64)
        .zip(&reports)
        .flat_map(|(batch, report)| {
            launch_on_shift(design, stitched, batch, report, fill)
                .unwrap_or_else(|error| panic!("{error}"))
        })
        .collect();
    let detected = simulator
        .detections()
        .iter()
        .map(|detection| detection.fault)
        .collect();
    (scan_tests, detected)
}

/// One edge of the clock of a bench, with the time it came and whether
/// `scan_en` was 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Edge {
    time: u32,
    rising: bool,
    scan_enabled: bool,
}

/// Every edge of the clock of the `initial` block of `bench`, in order,
/// with the task that pulses the clock written out where it is called.
/// The bench's names all start with `tb_`, as none of these designs has
/// a port that takes the prefix.
fn clock_edges(bench: &str) -> Vec<Edge> {
    let pulse = "    tb_pulse;\n";
    let body = "    #5;\n    tb_clk = 1'b1;\n    #5;\n    tb_clk = 1'b0;\n";
    let start = bench.find("  initial begin\n").expect("an initial block");
    // The clock is put to 0 before the first edge: that is no edge.
    let start = start + bench[start..].find(";\n").expect("the clock is reset") + 2;
    let mut time: u32 = 0;
    let mut scan_enabled = true;
    let mut edges = Vec::new();
    for line in bench[start..].replace(pulse, body).lines() {
        let line = line.trim();
        if let Some(delay) = line.strip_prefix('#') {
            time += delay
                .strip_suffix(';')
                .expect("a delay statement")
                .parse::<u32>()
                .expect("a delay in time units");
        } else if line == "tb_clk = 1'b1;" || line == "tb_clk = 1'b0;" {
            edges.push(Edge {
                time,
                rising: line == "tb_clk = 1'b1;",
                scan_enabled,
            });
        } else if line == "tb_scan_en = 1'b1;" {
            scan_enabled = true;
        } else if line == "tb_scan_en = 1'b0;" {
            scan_enabled = false;
        }
    }
    edges
}

/// Checks the clocking of `bench`, which replays `patterns` launch-on-shift
/// tests on a design with `shifts` shift cycles: each pattern has `shifts`
/// ordinary load edges and then the launch edge, scan-enabled and two time
/// units long, followed by exactly one scan-disabled edge 4 units after
/// the launch, and the unload follows.
fn launch_timing(bench: &str, patterns: usize, shifts: usize) {
    let edges = clock_edges(bench);
    // A rising and a falling edge for each of the `shifts` ordinary load
    // edges, the launch and the capture, then for the unload up to its
    // last comparison, after which the next pattern's first edge comes.
    let per_pattern = 4 * shifts + 2;
    assert_eq!(edges.len(), patterns * per_pattern, "{bench}");
    for pattern in 0..patterns {
        let edges = &edges[pattern * per_pattern..][..per_pattern];
        let (load, rest) = edges.split_at(2 * shifts);
        assert!(
            load.iter().all(|edge| edge.scan_enabled),
            "pattern {pattern}: {edges:?}"
        );
        let launch = rest[0];
        assert!(launch.rising && launch.scan_enabled, "pattern {pattern}");
        // The launch edge rises where an ordinary one would and lasts two;
        // the capture edge rises 4 units after it, with scan disabled.
        assert_eq!(
            &rest[..4],
            &[
                launch,
                Edge {
                    time: launch.time + 2,
                    rising: false,
                    scan_enabled: true
                },
                Edge {
                    time: launch.time + 4,
                    rising: true,
                    scan_enabled: false
                },
                Edge {
                    time: launch.time + 9,
                    rising: false,
                    scan_enabled: false
                },
            ],
            "pattern {pattern}"
        );
        assert!(
            rest[4..].iter().all(|edge| edge.scan_enabled),
            "pattern {pattern}: {edges:?}"
        );
    }
}

#[test]
fn icarus_passes_every_binary_launch_on_shift_pattern_on_the_good_design() {
    for (design, chains, _) in circuits() {
        let stitched = stitch(&design, chains);
        let inputs = design.netlist().combinational_inputs().len();
        let tests = every_binary(inputs, chains);
        let (scan_tests, _) = shift_simulate(&design, &stitched, &tests, false);
        assert!(scan_tests.iter().all(|test| {
            test.capture == Capture::LaunchOnShift
                && test.pushed_out.len() == chains
                && test
                    .outputs
                    .iter()
                    .chain(test.response.iter().flatten())
                    .all(|&bit| bit != Expect::DontCare)
        }));
        let bench = bench(&stitched, scan_tests);
        launch_timing(&bench, tests.len(), stitched.chain_map().shift_cycles());
        if !have_icarus() {
            continue;
        }
        assert_eq!(
            oracle(&stitched.verilog(), &bench),
            Verdict::Passed,
            "{}",
            design.module()
        );
    }
}

#[test]
fn icarus_detects_exactly_the_transition_faults_launch_on_shift_reports() {
    for (design, chains, _) in circuits() {
        let stitched = stitch(&design, chains);
        let inputs = design.netlist().combinational_inputs().len();
        let tests = every_binary(inputs, chains);
        let (scan_tests, detected) = shift_simulate(&design, &stitched, &tests, false);
        // The comparison says something only if the tests detect faults of
        // both directions and miss some of both.
        let all: Vec<TransitionFault> = transition_faults(design.netlist()).collect();
        for direction in [Transition::SlowToRise, Transition::SlowToFall] {
            for wanted in [true, false] {
                assert!(
                    all.iter()
                        .any(|fault| fault.transition == direction
                            && detected.contains(fault) == wanted),
                    "{}: {direction:?}, detected {wanted}",
                    design.module()
                );
            }
        }
        if !have_icarus() {
            continue;
        }
        let bench = bench(&stitched, scan_tests);
        let rejected = rejected(&design, &stitched, &bench);
        announce(&format!(
            "icarus launch-on-shift oracle: {}: {} faults, {} tests, {} reported, {} rejected",
            design.module(),
            all.len(),
            tests.len(),
            detected.len(),
            rejected.len()
        ));
        assert_eq!(rejected, detected, "{}", design.module());
    }
}

// --- The launch-on-shift flow -----------------------------------------------

fn detected_by(set: &ShiftTestSet) -> BTreeSet<TransitionFault> {
    set.faults()
        .iter()
        .zip(set.statuses())
        .filter(|(_, &status)| status == TransitionStatus::Detected)
        .map(|(&fault, _)| fault)
        .collect()
}

/// The compacted patterns of [`ShiftFlow`] on multi-chain designs with
/// faults launch on capture proves untestable, exported as a bench and as
/// STIL, and replayed on every faulty copy.
#[test]
fn icarus_detects_every_fault_the_launch_on_shift_flow_reports() {
    let designs = [
        (shift::hold(("first", "second")), 2),
        (shift::and_cells(("a", "b")), 2),
        (sieve(), 2),
        (shift::counter(), 3),
    ];
    let mut gained = 0;
    for (design, chains) in designs {
        let stitched = stitch(&design, chains);
        let set = ShiftFlow::new(&design, &stitched).unwrap().run();
        let capture = TransitionFlow::new(design.netlist()).run();
        gained += capture
            .statuses()
            .iter()
            .zip(set.statuses())
            .filter(|&(&capture, &shift)| {
                capture == TransitionStatus::Untestable && shift == TransitionStatus::Detected
            })
            .count();
        let (scan_tests, simulated) = shift_simulate(&design, &stitched, set.patterns(), false);
        let detected = detected_by(&set);
        assert_eq!(simulated, detected, "{}", design.module());
        let stil = Stil::new(&stitched, scan_tests.clone()).unwrap();
        assert_eq!(stil.patterns(), scan_tests);
        assert!(!stil.stil().is_empty());
        if !have_icarus() {
            continue;
        }
        let bench = bench(&stitched, scan_tests);
        assert_eq!(oracle(&stitched.verilog(), &bench), Verdict::Passed);
        let rejected = rejected(&design, &stitched, &bench);
        announce(&format!(
            "icarus launch-on-shift flow: {}: {} patterns, {} reported, {} rejected",
            design.module(),
            set.patterns().len(),
            detected.len(),
            rejected.len()
        ));
        assert_eq!(rejected, detected, "{}", design.module());
    }
    assert!(gained > 0);
}

/// `bits` primary inputs decoded into one output per value, each gated by a
/// flip-flop that holds: every output needs a vector of its own, so a test
/// set is larger than one batch of 64.
fn decoder(bits: usize) -> Design {
    let mut builder = DesignBuilder::new("decoder");
    let clk = input(&mut builder, "clk");
    let selects: Vec<NetId> = (0..bits)
        .map(|bit| input(&mut builder, &format!("s{bit}")))
        .collect();
    let inverted: Vec<NetId> = (0..bits)
        .map(|bit| {
            gate(
                &mut builder,
                &format!("n{bit}"),
                GateKind::Not,
                &[selects[bit]],
            )
        })
        .collect();
    let q: Vec<NetId> = ["qa", "qb"].iter().map(|name| builder.net(name)).collect();
    for value in 0..1usize << bits {
        let mut inputs: Vec<NetId> = (0..bits)
            .map(|bit| {
                if value >> bit & 1 == 1 {
                    selects[bit]
                } else {
                    inverted[bit]
                }
            })
            .collect();
        inputs.push(q[value % 2]);
        let y = gate(&mut builder, &format!("y{value}"), GateKind::And, &inputs);
        builder.add_primary_output(y);
    }
    for (name, &q) in ["first", "second"].iter().zip(&q) {
        builder.add_flip_flop(name, q, q, Clock::rising(clk), Reset::None);
    }
    build(builder)
}

#[test]
fn icarus_passes_a_flow_of_more_than_one_batch() {
    let design = decoder(6);
    let stitched = stitch(&design, 2);
    let set = ShiftFlow::new(&design, &stitched).unwrap().run();
    assert!(set.patterns().len() > 64, "{}", set.patterns().len());
    let (scan_tests, simulated) = shift_simulate(&design, &stitched, set.patterns(), false);
    assert_eq!(scan_tests.len(), set.patterns().len());
    assert_eq!(simulated, detected_by(&set));
    assert!(Stil::new(&stitched, scan_tests.clone()).is_ok());
    if !have_icarus() {
        return;
    }
    let bench = bench(&stitched, scan_tests);
    assert_eq!(oracle(&stitched.verilog(), &bench), Verdict::Passed);
    // Faults only a test of the second batch or later detects are still
    // rejected: a sample of the reported ones.
    let mut first = LaunchOnShiftSimulator::new(&design, &stitched).unwrap();
    first.simulate(&set.patterns()[..64]).unwrap();
    let late: Vec<TransitionFault> = simulated
        .iter()
        .copied()
        .filter(|&fault| !first.detected(fault))
        .filter(|&fault| delayed(&design, &stitched, fault).is_some())
        .take(4)
        .collect();
    assert!(!late.is_empty());
    for fault in late {
        let copy = delayed(&design, &stitched, fault).unwrap();
        assert_eq!(oracle(&copy, &bench), Verdict::Mismatch, "{fault:?}");
    }
}

/// With a functional edge for the launch, the shift ends where a single
/// capture's does and the frame compared is not frame 2.
#[test]
fn icarus_fails_the_launch_on_shift_comparison_with_a_functional_launch() {
    for (design, chains, _) in circuits() {
        let stitched = stitch(&design, chains);
        let inputs = design.netlist().combinational_inputs().len();
        let tests = every_binary(inputs, chains);
        let (mut scan_tests, detected) = shift_simulate(&design, &stitched, &tests, false);
        for test in &mut scan_tests {
            test.capture = Capture::LaunchOnCapture;
            test.pushed_out.clear();
        }
        if !have_icarus() {
            continue;
        }
        let bench = bench(&stitched, scan_tests);
        assert_eq!(oracle(&stitched.verilog(), &bench), Verdict::Mismatch);
        assert_ne!(rejected(&design, &stitched, &bench), detected);
    }
}

/// `z = qb` is slow to rise. The chain is `first` then `second`, so in
/// frame 1 `qb` holds the pushed-out bit: loading `qb` = 1 raises `z` only
/// if that bit was 0. The loaded state and the primary inputs are the
/// same in both replays.
#[test]
fn a_pushed_out_bit_changes_the_verdict_in_the_simulator_and_in_icarus() {
    let design = shift::hold(("first", "second"));
    let stitched = stitch(&design, 1);
    let fault = FaultSite::Stem(design.netlist().net_id("z").unwrap()).slow_to_rise();
    let copy = delayed(&design, &stitched, fault).expect("`z` is read by a port");
    for (pushed, detected_by) in [("0", true), ("1", false)] {
        let tests = [shift_test("0001", pushed)];
        let (scan_tests, detected) = shift_simulate(&design, &stitched, &tests, false);
        assert_eq!(detected.contains(&fault), detected_by, "the simulator");
        assert_eq!(scan_tests[0].pushed_out, [pushed == "1"]);
        if !have_icarus() {
            continue;
        }
        let bench = bench(&stitched, scan_tests);
        assert_eq!(oracle(&stitched.verilog(), &bench), Verdict::Passed);
        assert_eq!(
            oracle(&copy, &bench),
            if detected_by {
                Verdict::Mismatch
            } else {
                Verdict::Passed
            },
            "the pushed-out bit is {pushed}"
        );
    }
}

/// Don't-care responses and pushed-out bits, on chains of unequal length.
/// An unknown or omitted pushed-out bit is driven with the fill, and a
/// filled bench may detect more faults than the simulator reports for the
/// X tests, never less.
///
/// Provenance: original construction. The chains are `alpha mid` and
/// `zeta`, so frame 1 has `qa` = the loaded `qm`, `qm` = the pushed-out bit
/// of chain 0 and `qz` that of chain 1. In the first four tests the
/// unknown is a pushed-out bit or an input no observed value of frame 1
/// reads: `x` falls in the first three and rises in the fourth, which `y`
/// and the capture of `alpha` or `zeta` see. In the last, `b` is unknown
/// and `w` rises.
#[test]
fn icarus_detects_every_fault_reported_on_launch_on_shift_with_x() {
    let design = sieve();
    let stitched = stitch(&design, 2);
    // The inputs are `clk a b qz qa qm`, then the pushed-out bits of
    // chain 0 (`alpha mid`) and chain 1 (`zeta`).
    let tests = [
        shift_test("011010", "X0"),
        shift_test("010101", ""),
        shift_test("001111", "0X"),
        shift_test("010110", "X1"),
        shift_test("01X101", "00"),
    ];
    for fill in [false, true] {
        let (scan_tests, detected) = shift_simulate(&design, &stitched, &tests, fill);
        assert!(scan_tests
            .iter()
            .flat_map(|test| test.outputs.iter().chain(test.response.iter().flatten()))
            .any(|&bit| bit == Expect::DontCare));
        assert_eq!(
            scan_tests
                .iter()
                .map(|test| test.pushed_out.clone())
                .collect::<Vec<_>>(),
            [
                [fill, false],
                [fill, fill],
                [false, fill],
                [fill, true],
                [false, false]
            ]
        );
        assert!(!detected.is_empty());
        if !have_icarus() {
            return;
        }
        let bench = bench(&stitched, scan_tests);
        assert_eq!(oracle(&stitched.verilog(), &bench), Verdict::Passed);
        let rejected = rejected(&design, &stitched, &bench);
        announce(&format!(
            "icarus launch-on-shift oracle: X tests, fill {fill}: {} reported, {} rejected",
            detected.len(),
            rejected.len()
        ));
        assert!(
            detected.is_subset(&rejected),
            "fill {fill}: {:?}",
            detected.difference(&rejected).collect::<Vec<_>>()
        );
    }
}

#[test]
fn a_wrong_launch_on_shift_frame_2_bit_stops_the_bench_and_names_the_pattern() {
    let design = sieve();
    let stitched = stitch(&design, 2);
    let tests = every_binary(6, 2);
    let (tests, _) = shift_simulate(&design, &stitched, &tests, false);
    let flip = |bit: &mut Expect| {
        *bit = match *bit {
            Expect::Zero => Expect::One,
            Expect::One => Expect::Zero,
            Expect::DontCare => panic!("a binary test left a response unknown"),
        }
    };
    let mut wrong_output = tests.clone();
    flip(&mut wrong_output[2].outputs[0]);
    let mut wrong_state = tests;
    flip(&mut wrong_state[3].response[1][0]);
    if !have_icarus() {
        return;
    }
    for (tests, named) in [
        (
            wrong_output,
            "mismatch: pattern 2 (launch on shift 2): primary output `y'",
        ),
        (
            wrong_state,
            "mismatch: pattern 3 (launch on shift 3): scan_out[1]",
        ),
    ] {
        let replay = ICARUS
            .replay(&stitched.verilog(), &bench(&stitched, tests))
            .unwrap_or_else(|error| panic!("{error}"));
        assert_eq!(verdict(&replay), Verdict::Mismatch);
        assert!(replay.output.contains(named), "{}", replay.output);
    }
}

#[test]
fn launch_on_shift_refuses_what_it_cannot_replay() {
    // A synchronous reset: the simulator refuses the design, so the report
    // stands in for one. The design is refused before the report is read.
    let mut builder = DesignBuilder::new("reset");
    let clk = input(&mut builder, "clk");
    let rst = input(&mut builder, "rst");
    let q = builder.net("q");
    let d = gate(&mut builder, "d", GateKind::Not, &[q]);
    let reset = Reset::Synchronous {
        net: rst,
        value: false,
    };
    builder.add_flip_flop("f", d, q, Clock::rising(clk), reset);
    builder.add_primary_output(d);
    let design = build(builder);
    let stitched = stitch(&design, 1);
    let report = LaunchOnShiftBatchReport {
        first_pattern: 0,
        patterns: 1,
        launch_state: Vec::new(),
        good_outputs: Vec::new(),
        detections: Vec::new(),
    };
    assert_eq!(
        launch_on_shift(&design, &stitched, &[shift_test("000", "")], &report, false),
        Err(LaunchError::SynchronousReset {
            flip_flop: "f".to_owned()
        })
    );

    let mut builder = DesignBuilder::new("clocked");
    let clk = input(&mut builder, "clk");
    let q = builder.net("q");
    let d = gate(&mut builder, "d", GateKind::Xor, &[q, clk]);
    builder.add_flip_flop("f", d, q, Clock::rising(clk), Reset::None);
    builder.add_primary_output(d);
    let design = build(builder);
    let stitched = stitch(&design, 1);
    let tests = [shift_test("00", "0")];
    let mut simulator =
        LaunchOnShiftSimulator::new(&design, &stitched).unwrap_or_else(|error| panic!("{error}"));
    let reports = simulator
        .simulate(&tests)
        .expect("the test fits the design");
    assert_eq!(
        launch_on_shift(&design, &stitched, &tests, &reports[0], false),
        Err(LaunchError::ClockRead {
            clock: "clk".to_owned()
        })
    );

    let design = counter();
    let stitched = stitch(&design, 1);
    // The inputs are `clk en q0 q1`, then the pushed-out bit.
    let tests = every_binary(4, 1);
    let mut simulator =
        LaunchOnShiftSimulator::new(&design, &stitched).unwrap_or_else(|error| panic!("{error}"));
    let reports = simulator
        .simulate(&tests)
        .expect("the tests fit the design");
    let build = |design: &Design, stitched: &Stitched, tests: &[ShiftPattern]| {
        launch_on_shift(design, stitched, tests, &reports[0], false)
    };
    assert_eq!(
        build(&design, &stitch(&sieve(), 2), &tests),
        Err(LaunchError::OtherDesign)
    );
    let other = sieve();
    assert_eq!(
        build(&other, &stitch(&other, 2), &tests),
        Err(LaunchError::OtherReport)
    );
    assert_eq!(
        build(&design, &stitched, &tests[1..]),
        Err(LaunchError::PatternCount {
            expected: 32,
            found: 31
        })
    );
    let mut short = tests.clone();
    short[2] = shift_test("010", "");
    assert_eq!(
        build(&design, &stitched, &short),
        Err(LaunchError::PatternLength {
            pattern: 2,
            expected: 4,
            found: 3
        })
    );
    let mut wide = tests;
    wide[3] = shift_test("0100", "01");
    assert_eq!(
        build(&design, &stitched, &wide),
        Err(LaunchError::PushedOutLength {
            pattern: 3,
            expected: 1,
            found: 2
        })
    );
}

#[test]
fn icarus_detects_exactly_the_transition_faults_the_simulator_reports() {
    for (design, chains, patterns) in circuits() {
        let stitched = stitch(&design, chains);
        let (tests, detected) = simulate(&design, &stitched, &patterns, false);
        assert!(tests
            .iter()
            .flat_map(|test| test.outputs.iter().chain(test.response.iter().flatten()))
            .all(|&bit| bit != Expect::DontCare));
        // The comparison says something only if the patterns detect faults
        // of both directions and miss some of both.
        let all: Vec<TransitionFault> = transition_faults(design.netlist()).collect();
        for direction in [Transition::SlowToRise, Transition::SlowToFall] {
            for wanted in [true, false] {
                assert!(all.iter().any(
                    |fault| fault.transition == direction && detected.contains(fault) == wanted
                ));
            }
        }
        if !have_icarus() {
            continue;
        }
        let bench = bench(&stitched, tests);
        assert_eq!(oracle(&stitched.verilog(), &bench), Verdict::Passed);
        let rejected = rejected(&design, &stitched, &bench);
        announce(&format!(
            "icarus transition oracle: {}: {} faults, {} patterns, {} reported, {} rejected",
            design.module(),
            all.len(),
            patterns.len(),
            detected.len(),
            rejected.len()
        ));
        assert_eq!(rejected, detected, "{}", design.module());
    }
}

/// With one functional edge the outputs and the state compared are those
/// of frame 1, not the frame-2 ones expected.
#[test]
fn icarus_fails_the_comparison_with_one_functional_edge() {
    for (design, chains, patterns) in circuits() {
        let stitched = stitch(&design, chains);
        let (mut tests, detected) = simulate(&design, &stitched, &patterns, false);
        for test in &mut tests {
            test.capture = Capture::Single;
        }
        if !have_icarus() {
            continue;
        }
        let bench = bench(&stitched, tests);
        assert_eq!(oracle(&stitched.verilog(), &bench), Verdict::Mismatch);
        assert_ne!(rejected(&design, &stitched, &bench), detected);
    }
}

#[test]
fn a_wrong_frame_2_bit_stops_the_bench_and_names_the_pattern() {
    let design = sieve();
    let stitched = stitch(&design, 2);
    let (tests, _) = simulate(&design, &stitched, &sieve_patterns(), false);
    let flip = |bit: &mut Expect| {
        *bit = match *bit {
            Expect::Zero => Expect::One,
            Expect::One => Expect::Zero,
            Expect::DontCare => panic!("a binary pattern left a response unknown"),
        }
    };
    let mut wrong_output = tests.clone();
    flip(&mut wrong_output[2].outputs[0]);
    let mut wrong_state = tests;
    flip(&mut wrong_state[3].response[0][1]);
    if !have_icarus() {
        return;
    }
    for (tests, named) in [
        (
            wrong_output,
            "mismatch: pattern 2 (launch on capture 2): primary output `y'",
        ),
        (
            wrong_state,
            "mismatch: pattern 3 (launch on capture 3): scan_out[0]",
        ),
    ] {
        let replay = ICARUS
            .replay(&stitched.verilog(), &bench(&stitched, tests))
            .unwrap_or_else(|error| panic!("{error}"));
        assert_eq!(verdict(&replay), Verdict::Mismatch);
        assert!(replay.output.contains(named), "{}", replay.output);
    }
}

/// Don't-care responses, on chains of unequal length. A filled bench may
/// detect more than the simulator reports for the X patterns, never less.
#[test]
fn icarus_detects_every_fault_reported_on_patterns_with_x() {
    let design = sieve();
    let stitched = stitch(&design, 2);
    let patterns = ["01101X", "01010X", "00111X", "01011X", "0111X0"].map(pattern);
    for fill in [false, true] {
        let (tests, detected) = simulate(&design, &stitched, &patterns, fill);
        assert!(tests
            .iter()
            .flat_map(|test| test.outputs.iter().chain(test.response.iter().flatten()))
            .any(|&bit| bit == Expect::DontCare));
        assert!(!detected.is_empty());
        if !have_icarus() {
            return;
        }
        let bench = bench(&stitched, tests);
        assert_eq!(oracle(&stitched.verilog(), &bench), Verdict::Passed);
        let rejected = rejected(&design, &stitched, &bench);
        announce(&format!(
            "icarus transition oracle: X patterns, fill {fill}: {} reported, {} rejected",
            detected.len(),
            rejected.len()
        ));
        assert!(
            detected.is_subset(&rejected),
            "fill {fill}: {:?}",
            detected.difference(&rejected).collect::<Vec<_>>()
        );
    }
}

#[test]
fn a_design_the_two_frame_model_does_not_describe_is_refused() {
    let mut builder = DesignBuilder::new("reset");
    let clk = input(&mut builder, "clk");
    let rst = input(&mut builder, "rst");
    let q = builder.net("q");
    let d = gate(&mut builder, "d", GateKind::Not, &[q]);
    let reset = Reset::Synchronous {
        net: rst,
        value: false,
    };
    builder.add_flip_flop("f", d, q, Clock::rising(clk), reset);
    builder.add_primary_output(d);
    let design = build(builder);
    let stitched = stitch(&design, 1);
    let patterns = [pattern("000")];
    let reports = TransitionSimulator::new(design.netlist())
        .simulate(&patterns)
        .expect("the pattern fits the netlist");
    assert_eq!(
        launch_on_capture(&design, &stitched, &patterns, &reports[0], false),
        Err(LaunchError::SynchronousReset {
            flip_flop: "f".to_owned()
        })
    );

    let mut builder = DesignBuilder::new("clocked");
    let clk = input(&mut builder, "clk");
    let q = builder.net("q");
    let d = gate(&mut builder, "d", GateKind::Xor, &[q, clk]);
    builder.add_flip_flop("f", d, q, Clock::rising(clk), Reset::None);
    builder.add_primary_output(d);
    let design = build(builder);
    let stitched = stitch(&design, 1);
    let patterns = [pattern("00")];
    let reports = TransitionSimulator::new(design.netlist())
        .simulate(&patterns)
        .expect("the pattern fits the netlist");
    assert_eq!(
        launch_on_capture(&design, &stitched, &patterns, &reports[0], false),
        Err(LaunchError::ClockRead {
            clock: "clk".to_owned()
        })
    );
}

#[test]
fn arguments_that_do_not_fit_one_another_are_refused() {
    let design = counter();
    let stitched = stitch(&design, 1);
    let patterns = counter_patterns();
    let reports = TransitionSimulator::new(design.netlist())
        .simulate(&patterns)
        .expect("the patterns fit the netlist");
    let build = |design: &Design, stitched: &Stitched, patterns: &[Pattern]| {
        launch_on_capture(design, stitched, patterns, &reports[0], false)
    };
    assert_eq!(
        build(&design, &stitch(&sieve(), 2), &patterns),
        Err(LaunchError::OtherDesign)
    );
    let other = sieve();
    assert_eq!(
        build(&other, &stitch(&other, 2), &patterns),
        Err(LaunchError::OtherReport)
    );
    assert_eq!(
        build(&design, &stitched, &patterns[1..]),
        Err(LaunchError::PatternCount {
            expected: 5,
            found: 4
        })
    );
    let mut short = patterns.clone();
    short[2] = pattern("0");
    assert_eq!(
        build(&design, &stitched, &short),
        Err(LaunchError::PatternLength {
            pattern: 2,
            expected: 4,
            found: 1
        })
    );
}

// --- Parallel load ----------------------------------------------------------

/// Every copy a transition fault makes of `stitched` with its delay, the
/// good one first, each with what it is.
fn delayed_copies(design: &Design, stitched: &Stitched) -> Vec<(String, String)> {
    std::iter::once((stitched.verilog(), "the good design".to_owned()))
        .chain(transition_faults(design.netlist()).filter_map(|fault| {
            delayed(design, stitched, fault).map(|copy| (copy, describe(design, fault.stuck_at())))
        }))
        .collect()
}

/// Panics unless the serial bench and the parallel bench that keeps
/// `kept` shift cycles judge every test alike on `copy`.
fn agree(copy: &(String, String), stitched: &Stitched, tests: &[ScanTest], kept: usize) {
    forms_agree(&copy.0, stitched, tests, kept)
        .unwrap_or_else(|disagreement| panic!("{}: {disagreement}", copy.1));
}

/// The parallel bench judges every launch-on-capture test as the serial
/// one does, one test at a time, on the good design and on every second
/// delayed copy, keeping one shift cycle; on the good design a count
/// above `shift_cycles` shifts every test in full. The counter has one
/// chain of two cells and the sieve two chains of two and one.
#[test]
fn icarus_judges_every_launch_on_capture_pattern_alike_in_both_forms() {
    for (design, chains, patterns) in circuits() {
        let stitched = stitch(&design, chains);
        let (tests, _) = simulate(&design, &stitched, &patterns, false);
        if !have_icarus() {
            continue;
        }
        let copies = delayed_copies(&design, &stitched);
        for copy in every_other(&copies) {
            agree(copy, &stitched, &tests, 1);
        }
        agree(
            &copies[0],
            &stitched,
            &tests,
            stitched.chain_map().shift_cycles() + 1,
        );
        announce(&format!(
            "icarus parallel-load bench: launch on capture, {}: {} tests judged alike by both \
             forms on {} copies at 1 kept shift cycle",
            design.module(),
            tests.len(),
            every_other(&copies).len()
        ));
    }
}

/// The parallel bench judges every launch-on-shift test as the serial one
/// does: the tests with an X on the sieve, both fills, on every second
/// delayed copy; the pushed-out bit at 0 and at 1 on `hold`; and every
/// binary test of each circuit on the good design.
#[test]
fn icarus_judges_every_launch_on_shift_pattern_alike_in_both_forms() {
    if !have_icarus() {
        return;
    }
    let design = sieve();
    let stitched = stitch(&design, 2);
    let copies = delayed_copies(&design, &stitched);
    let tests = [
        shift_test("011010", "X0"),
        shift_test("010101", ""),
        shift_test("001111", "0X"),
        shift_test("010110", "X1"),
        shift_test("01X101", "00"),
    ];
    for fill in [false, true] {
        let (scan_tests, _) = shift_simulate(&design, &stitched, &tests, fill);
        for copy in every_other(&copies) {
            agree(copy, &stitched, &scan_tests, 1);
        }
    }
    announce(&format!(
        "icarus parallel-load bench: launch on shift, X tests, both fills: {} tests judged \
         alike by both forms on {} copies at 1 kept shift cycle",
        tests.len(),
        every_other(&copies).len()
    ));

    let design = shift::hold(("first", "second"));
    let stitched = stitch(&design, 1);
    let copies = delayed_copies(&design, &stitched);
    for pushed in ["0", "1"] {
        let (scan_tests, _) =
            shift_simulate(&design, &stitched, &[shift_test("0001", pushed)], false);
        assert_eq!(scan_tests[0].pushed_out, [pushed == "1"]);
        for copy in every_other(&copies) {
            agree(copy, &stitched, &scan_tests, 1);
        }
    }
    announce(&format!(
        "icarus parallel-load bench: launch on shift, hold: one test with each pushed-out bit \
         judged alike by both forms on {} copies at 1 kept shift cycle",
        every_other(&copies).len()
    ));

    for (design, chains, _) in circuits() {
        let stitched = stitch(&design, chains);
        let inputs = design.netlist().combinational_inputs().len();
        let tests = every_binary(inputs, chains);
        let (scan_tests, _) = shift_simulate(&design, &stitched, &tests, false);
        let good = (stitched.verilog(), "the good design".to_owned());
        agree(&good, &stitched, &scan_tests, 1);
        announce(&format!(
            "icarus parallel-load bench: launch on shift, {}: every one of {} binary tests \
             judged alike by both forms on the good design at 1 kept shift cycle",
            design.module(),
            tests.len()
        ));
    }
}
