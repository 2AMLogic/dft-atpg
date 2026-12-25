//! Replays launch-on-capture tests on copies of a stitched design with a
//! delayed signal, with Icarus Verilog as the judge of the two-frame
//! transition fault simulator.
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
//! simulator reports detected.
//!
//! # How a delay is injected
//!
//! The bench clocks the launch and the capture edge 4 time units apart. A
//! load or unload edge comes every 10, and the launch edge comes 10 after
//! the last load edge. A copy replaces what the reads of the fault site
//! see, `now`, with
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
//! - **Frame 1.** Since the last load edge 10 units passed, so `was`
//!   equals `now` and the site holds its good frame 1 value.
//! - **Frame 2.** The bench compares the outputs 3 units after the launch
//!   edge and captures 4 units after it, both before `was` has changed. A
//!   site that had to make the delayed edge therefore still holds the
//!   frame 1 value, and one that had not holds its good value: the stuck-at
//!   fault of [`TransitionFault::stuck_at`] exactly when frame 1 launches
//!   it, which is the fault model.
//! - **Shift.** The scan operand of every scan multiplexer, the chain
//!   reads of the flip-flop outputs and `scan_out` are not sites of the
//!   netlist before scan and are not touched, and while `scan_en` is 1 the
//!   delayed data operand is not selected. The delay cannot disturb a load
//!   or an unload.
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

use dft_atpg::export::{
    launch_on_capture, Capture, Expect, LaunchError, Pattern as ScanTest, Testbench,
};
use dft_atpg::fault::{
    transition_faults, Driver, FaultSite, GateKind, NetId, Netlist, Transition, TransitionFault,
};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{Pattern, TransitionSimulator, Tri};

#[path = "common/icarus.rs"]
mod icarus;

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
