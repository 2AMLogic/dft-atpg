//! Diagnoses a two-net short from the failures Icarus Verilog reports on
//! a fault-injected copy of a stitched design.
//!
//! Provenance: original construction. [`probe`] is wired by hand from the
//! equations in its doc comment. The short is injected into the Verilog of
//! the stitched design by rewriting the two `assign` lines that drive its
//! endpoints, each line first rebuilt from the stitched netlist and found
//! exactly once in the good text, so the copy differs from the good
//! design in those two lines alone.
//! Oracle: Icarus Verilog, run as an external black-box binary with
//! `iverilog -o replay.vvp design.v bench.v` and `vvp -N replay.vvp`. What
//! it writes is read back and deleted; none of it is committed.
//!
//! # What is checked
//!
//! The patterns are every binary vector of the capture netlist, exported
//! as a self-checking bench by [`Testbench`] with the good responses the
//! simulator gives. The good design must pass the bench. The shorted copy
//! must stop it, and the pattern it stops at must be the first pattern
//! [`simulate_bridges`] says detects that short.
//!
//! The bench stops at its first mismatch, so a replay of the copy reports
//! one failure and leaves everything after it unobserved. The log
//! therefore names the patterns up to that one, the one failure, and a
//! cut after it: what the bench compared before stopping is exactly the
//! part of the log order the cut covers, because every chain of this
//! design holds one flip-flop, so the bench compares the primary output
//! and then the chains in index order, as the log order numbers them.
//! The injected short must be an exact candidate for that log: it
//! explains the failure and predicts nothing at the points the bench
//! compared and passed.
//!
//! # When it runs
//!
//! Whenever `iverilog` and `vvp` are both on `PATH`, as in the other
//! Icarus oracle tests; otherwise the test passes without a replay after
//! one line on standard error.

use dft_atpg::diagnosis::{BridgeDiagnoser, ChainOrder, Failure, FailureLog, Observation};
use dft_atpg::export::{single_capture, Testbench};
use dft_atpg::fault::{Driver, GateId, GateKind, NetId, Netlist, ScanCellId};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{simulate_bridges, BridgeModel, BridgeOutcome, Pattern, Tri};

#[path = "common/design.rs"]
mod design;
#[path = "common/icarus.rs"]
mod icarus;

use design::{build, gate, input, stitch};
use icarus::{assignment, expression, have_icarus, verdict, Forced, Replay, Verdict, ICARUS};

/// The number of chains [`probe`] is stitched into: one flip-flop each, so
/// that one unload cycle shows the chains in index order and the bench
/// compares the observation points in the order the log numbers them.
const CHAINS: usize = 2;

/// The design under test. Its primary inputs are `clk`, `a` and `b`, its
/// flip-flops `px` and `py` drive `qx` and `qy`, and neither has a reset.
///
/// | Net | Function |
/// |---|---|
/// | `m` | `a qx` |
/// | `n` | `b'` |
/// | `dx` | `m XOR b`, what `px` captures |
/// | `dy` | `n + qy`, what `py` captures |
/// | `z` | `(m qy)'`, the one primary output |
///
/// Neither `m` nor `n` feeds the other, so their short is tried under all
/// four models.
fn probe() -> Design {
    let mut builder = DesignBuilder::new("probe");
    let clk = input(&mut builder, "clk");
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let qx = builder.net("qx");
    let qy = builder.net("qy");
    let m = gate(&mut builder, "m", GateKind::And, &[a, qx]);
    let n = gate(&mut builder, "n", GateKind::Not, &[b]);
    let dx = gate(&mut builder, "dx", GateKind::Xor, &[m, b]);
    let dy = gate(&mut builder, "dy", GateKind::Or, &[n, qy]);
    let z = gate(&mut builder, "z", GateKind::Nand, &[m, qy]);
    builder.add_flip_flop("px", dx, qx, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("py", dy, qy, Clock::rising(clk), Reset::None);
    builder.add_primary_output(z);
    build(builder)
}

/// Every binary vector of the combinational inputs of `netlist`, the
/// input at index `i` carrying bit `i` of the vector.
fn every_vector(netlist: &Netlist) -> Vec<Pattern> {
    let inputs = netlist.combinational_inputs().len();
    assert!(inputs <= 8, "{inputs} inputs is too many to enumerate");
    (0..1usize << inputs)
        .map(|vector| {
            Pattern::new(
                (0..inputs)
                    .map(|index| {
                        if vector >> index & 1 == 1 {
                            Tri::One
                        } else {
                            Tri::Zero
                        }
                    })
                    .collect::<Vec<_>>(),
            )
        })
        .collect()
}

/// The chain order of the capture netlist of `stitched`: its scan cells
/// are numbered chain by chain, from the first flip-flop of chain 0.
fn chain_order(stitched: &Stitched) -> ChainOrder {
    let mut next = 0;
    ChainOrder::new(
        stitched
            .chain_map()
            .chains()
            .iter()
            .map(|chain| {
                (0..chain.length())
                    .map(|_| {
                        next += 1;
                        ScanCellId(next - 1)
                    })
                    .collect()
            })
            .collect(),
    )
}

/// The net of the stitched design called `name`, and the gate that drives
/// it.
fn driven(netlist: &Netlist, name: &str) -> (NetId, GateId) {
    let net = netlist
        .net_id(name)
        .unwrap_or_else(|| panic!("the stitched design has no net called {name}"));
    let Driver::Gate(gate) = netlist.driver(net) else {
        panic!("no gate drives {name} in the stitched design");
    };
    (net, gate)
}

/// The Verilog of `stitched` with the short between the nets called `a`
/// and `b` in place of the two assignments that drive them: both take the
/// value `model` resolves the two drivers to.
fn shorted(stitched: &Stitched, a: &str, b: &str, model: BridgeModel) -> String {
    let netlist = stitched.design().netlist();
    let (_, driver_a) = driven(netlist, a);
    let (_, driver_b) = driven(netlist, b);
    let operands = |gate: GateId| {
        let view = netlist.gate(gate);
        let names: Vec<&str> = view
            .inputs()
            .iter()
            .map(|&net| netlist.net_name(net))
            .collect();
        expression(view.kind(), &names)
    };
    let (left, right) = (operands(driver_a), operands(driver_b));
    let resolved = match model {
        BridgeModel::WiredAnd => format!("({left}) & ({right})"),
        BridgeModel::WiredOr => format!("({left}) | ({right})"),
        BridgeModel::ADominant => left,
        BridgeModel::BDominant => right,
    };
    let mut text = stitched.verilog();
    for (name, gate) in [(a, driver_a), (b, driver_b)] {
        let good = assignment(netlist, gate, &Forced::default());
        assert_eq!(
            text.matches(&good).count(),
            1,
            "the good design does not hold exactly one `{}`",
            good.trim()
        );
        text = text.replace(&good, &format!("  assign {name} = {resolved};\n"));
    }
    text
}

/// The pattern and the observation point of the one failure `replay`
/// reports, read from the line the bench stopped on. `capture` numbers
/// the primary outputs and `lengths` holds the length of every chain.
fn failure(capture: &Netlist, lengths: &[usize], replay: &Replay) -> (usize, Observation) {
    let line = replay
        .output
        .lines()
        .find_map(|line| line.strip_prefix("mismatch: pattern "))
        .unwrap_or_else(|| panic!("no mismatch line:\n{}", replay.output));
    let (number, rest) = line
        .split_once(' ')
        .unwrap_or_else(|| panic!("no pattern number in `{line}`"));
    let pattern = number
        .parse()
        .unwrap_or_else(|error| panic!("`{number}` is no pattern number: {error}"));
    let (_, rest) = rest
        .split_once("): ")
        .unwrap_or_else(|| panic!("no pattern name in `{line}`"));
    let (where_, _) = rest
        .split_once(" expected ")
        .unwrap_or_else(|| panic!("no compared value in `{line}`"));
    if let Some(port) = where_.strip_prefix("primary output ") {
        let name = port.trim_matches(['`', '\'']);
        let index = capture
            .primary_outputs()
            .iter()
            .position(|&pin| capture.net_name(capture.pin(pin).net) == name)
            .unwrap_or_else(|| panic!("`{name}` is no primary output"));
        return (pattern, Observation::Output { index });
    }
    let (chain, rest) = where_
        .strip_prefix("scan_out[")
        .and_then(|rest| rest.split_once(']'))
        .unwrap_or_else(|| panic!("`{where_}` is no observation point"));
    let chain: usize = chain
        .parse()
        .unwrap_or_else(|error| panic!("`{chain}` is no chain: {error}"));
    let cycle: usize = rest
        .strip_prefix(" at unload cycle ")
        .and_then(|rest| rest.split_once(' '))
        .and_then(|(cycle, _)| cycle.parse().ok())
        .unwrap_or_else(|| panic!("`{where_}` names no unload cycle"));
    // Cycle t of a chain of length L shows position L - 1 - t.
    let position = lengths[chain] - 1 - cycle;
    (pattern, Observation::Scan { chain, position })
}

#[test]
fn an_injected_short_is_an_exact_candidate_for_the_failure_icarus_reports() {
    if !have_icarus() {
        return;
    }
    let design = probe();
    let stitched = stitch(&design, CHAINS);
    let lengths: Vec<usize> = stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| chain.length())
        .collect();
    for &length in &lengths {
        assert_eq!(
            length, 1,
            "the bench compares the observation points in the log order only \
             while every chain holds one flip-flop"
        );
    }
    let capture = stitched
        .capture_netlist()
        .expect("the design captures no clock");
    let patterns = every_vector(&capture);
    let bench = Testbench::new(&stitched, single_capture(&stitched, &capture, &patterns))
        .expect("the scan tests fit the design")
        .verilog();

    let good = ICARUS
        .replay(&stitched.verilog(), &bench)
        .unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(verdict(&good), Verdict::Passed, "{}", good.output);

    let (a, b) = ("m", "n");
    let (left, right) = (
        capture.net_id(a).expect("a net of the capture netlist"),
        capture.net_id(b).expect("a net of the capture netlist"),
    );
    for model in BridgeModel::ALL {
        // What the short must show, from the simulator of the short
        // itself: the first pattern at which it differs from the good
        // circuit at an observation point.
        let report = simulate_bridges(&capture, &[(left, right)], &patterns).unwrap();
        let trial = report
            .trials
            .iter()
            .find(|trial| trial.model == model)
            .expect("one trial per model");
        let BridgeOutcome::Detected { first_pattern } = trial.outcome else {
            panic!("{model:?} is not detected by every binary vector");
        };

        let replay = ICARUS
            .replay(&shorted(&stitched, a, b, model), &bench)
            .unwrap_or_else(|error| panic!("{error}"));
        assert_eq!(verdict(&replay), Verdict::Mismatch, "{}", replay.output);
        let (pattern, observation) = failure(&capture, &lengths, &replay);
        assert_eq!(
            pattern, first_pattern,
            "{model:?}: Icarus stops at another pattern\n{}",
            replay.output
        );

        // The bench stopped at that failure, so the patterns before it
        // passed in full and the points of its own pattern before it
        // passed too. A cut after the one failure says exactly that.
        let log = FailureLog {
            applied: (0..=pattern).collect(),
            failures: vec![Failure {
                pattern,
                observation,
            }],
            cut_after: Some(1),
        };
        let mut diagnoser = BridgeDiagnoser::new(
            &capture,
            &[(left, right)],
            &patterns,
            &chain_order(&stitched),
        )
        .unwrap();
        let diagnosis = diagnoser.diagnose(&log, 8).unwrap();
        assert!(diagnosis.log_cut());
        let candidate = diagnosis
            .ranked()
            .iter()
            .find(|candidate| (candidate.a, candidate.b, candidate.model) == (left, right, model))
            .unwrap_or_else(|| panic!("{model:?} is no candidate\n{}", diagnosis.json()));
        assert_eq!(
            (candidate.matched, candidate.missed, candidate.extra),
            (1, 0, 0),
            "{model:?}\n{}",
            diagnosis.json()
        );
    }
}
