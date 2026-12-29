//! Tests of PODEM against exhaustive two-valued truth tables.
//!
//! Provenance: original construction. Every circuit here is wired by hand
//! from the equation in its doc comment, or drawn by [`random_circuit`]
//! from its seed. The expected detectability of a fault is not taken from
//! the engine or from the simulator: [`truth_tables`] evaluates the good
//! and the faulty circuit on every binary input vector at once, one bit
//! of a word per vector, and a fault is detectable exactly when some
//! output word differs. The SCOAP values, patterns and counters asserted
//! as literals are worked by hand in the comments beside them.
//!
//! The oracle and most of the circuits are shared with the integration
//! tests. They are read from `tests/common/mod.rs`, so PODEM, the miter
//! and the flow are checked against one definition of a detectable fault,
//! on the same circuits. Only the helpers that nothing but these tests use
//! are defined here.
//!
//! In this build [`Search::run`] also audits itself: before every step it
//! compares the incrementally implied values with a fresh evaluation of
//! the current assignment, so every test here checks that backtracking
//! restores the implication state. The audit is compiled into the crate's
//! own test build alone, which is why these are unit tests and not a file
//! under `tests/`.

use super::*;
use crate::common::*;
use crate::fault::{Arity, NetlistBuilder};

/// The gate that drives the net called `name`.
fn driver(netlist: &Netlist, name: &str) -> GateId {
    match netlist.driver(net(netlist, name)) {
        Driver::Gate(gate) => gate,
        other => panic!("{name} is driven by {other}"),
    }
}

/// The pin at input `position` of the gate that drives `name`.
fn input_pin(netlist: &Netlist, name: &str, position: usize) -> PinId {
    netlist.gate(driver(netlist, name)).input_pin(position)
}

fn stem(netlist: &Netlist, name: &str) -> FaultSite {
    FaultSite::Stem(net(netlist, name))
}

/// What a run over every raw fault of one netlist found.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Totals {
    detected: usize,
    exhausted: usize,
    backtracks: u64,
}

/// Generates a test for every raw fault of `netlist` without limits and
/// checks each outcome against the truth tables.
fn check_every_fault(name: &str, netlist: &Netlist) -> Totals {
    let mut podem = Podem::new(netlist);
    let mut totals = Totals::default();
    for fault in raw_faults(netlist) {
        let detecting = detecting_vectors(netlist, fault);
        match podem.generate(fault) {
            Outcome::Detected(pattern) => {
                assert_eq!(
                    pattern.values().len(),
                    netlist.combinational_inputs().len(),
                    "{name}: {fault:?}"
                );
                assert!(
                    replay_detects(netlist, fault, &pattern),
                    "{name}: {fault:?} is not detected by {pattern:?}"
                );
                let completions = completions(netlist, &pattern);
                assert_ne!(completions, 0, "{name}: {fault:?}");
                assert_eq!(
                    completions & !detecting,
                    0,
                    "{name}: a completion of {pattern:?} does not detect {fault:?}"
                );
                totals.detected += 1;
            }
            Outcome::Unresolved(reason) => {
                assert_eq!(reason, Unresolved::Exhausted, "{name}: {fault:?}");
                assert_eq!(
                    detecting, 0,
                    "{name}: {fault:?} is detectable but no test was found"
                );
                totals.exhausted += 1;
            }
        }
        totals.backtracks += podem.statistics().backtracks;
    }
    totals
}

fn generate(netlist: &Netlist, fault: StuckAtFault, limits: Limits) -> (Outcome, Statistics) {
    let mut podem = Podem::new(netlist).limits(limits);
    let outcome = podem.generate(fault);
    (outcome, podem.statistics())
}

fn detected(values: &[Tri]) -> Outcome {
    Outcome::Detected(Pattern::new(values))
}

fn statistics(decisions: u64, backtracks: u64) -> Statistics {
    Statistics {
        decisions,
        backtracks,
    }
}

const O: Tri = Tri::Zero;
const I: Tri = Tri::One;
const X: Tri = Tri::Unknown;
const ZERO: Value = Value::pair(O, O);
const ONE: Value = Value::pair(I, I);
const D: Value = Value::pair(I, O);
const DBAR: Value = Value::pair(O, I);

/// `y = (a b) c`.
fn and_chain() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let c = input(&mut builder, "c");
    let n = gate(&mut builder, "n", GateKind::And, &[a, b]);
    let y = gate(&mut builder, "y", GateKind::And, &[n, c]);
    observe(&mut builder, &[y]);
    build(builder)
}

#[test]
fn gate_values_follow_the_d_calculus() {
    use GateKind::{And, Buf, Mux, Nand, Nor, Not, Or, Xnor, Xor};
    let apply = |kind: GateKind, inputs: &[Value]| {
        let words: Vec<Logic> = inputs.iter().map(|value| value.word()).collect();
        evaluate_gate(kind, &words)
    };
    // Each row is read off the pair of circuits: D is (1, 0), D̄ is (0, 1).
    let rows: &[(GateKind, &[Value], Value)] = &[
        (Buf, &[DBAR], DBAR),
        (Not, &[D], DBAR),
        (And, &[D, ONE], D),
        (And, &[D, ZERO], ZERO),
        (And, &[D, D], D),
        (And, &[D, DBAR], ZERO),
        (And, &[D, Value::X], Value::pair(X, O)),
        (And, &[ZERO, Value::X], ZERO),
        (Nand, &[D, ONE], DBAR),
        (Or, &[D, ZERO], D),
        (Or, &[DBAR, ONE], ONE),
        (Or, &[D, DBAR], ONE),
        (Or, &[D, Value::X], Value::pair(I, X)),
        (Nor, &[D, ZERO], DBAR),
        (Xor, &[D, ZERO], D),
        (Xor, &[D, ONE], DBAR),
        (Xor, &[D, D], ZERO),
        (Xor, &[D, DBAR], ONE),
        (Xor, &[D, Value::X], Value::X),
        (Xnor, &[D, ZERO], DBAR),
        (Mux, &[D, ZERO, ZERO], D),
        (Mux, &[D, ZERO, ONE], ZERO),
        (Mux, &[ZERO, ONE, D], D),
        (Mux, &[ONE, ZERO, D], DBAR),
        (Mux, &[D, D, Value::X], D),
        (Mux, &[D, DBAR, Value::X], Value::X),
        (Mux, &[D, Value::X, Value::X], Value::X),
    ];
    for &(kind, inputs, expected) in rows {
        assert_eq!(apply(kind, inputs), expected, "{kind} of {inputs:?}");
    }
    assert_eq!(apply(GateKind::Tie0, &[]), ZERO);
    assert_eq!(apply(GateKind::Tie1, &[]), ONE);
}

#[test]
fn each_half_of_a_gate_matches_single_circuit_simulation() {
    for kind in GateKind::ALL {
        let arity = match kind.arity() {
            Arity::Exactly(count) => count,
            Arity::AtLeast(_) => 3,
        };
        let mut cases = Vec::new();
        for mut index in 0..3usize.pow(arity as u32) {
            let mut inputs = Vec::new();
            let mut words = Vec::new();
            let mut completions = Vec::new();
            for position in 0..arity {
                let input = Tri::ALL[index % 3];
                index /= 3;
                let (word, binary) = match input {
                    O => (Logic::ZERO, 0),
                    I => (Logic::ONE, u64::MAX),
                    X => (Logic::UNKNOWN, input_word(position)),
                };
                inputs.push(input);
                words.push(word);
                completions.push(binary);
            }
            let result = crate::sim::evaluate(kind, &words, 1).lane(0);
            // Each unknown varies independently across the binary vectors.
            let expected = match word_gate(kind, &completions) {
                0 => O,
                u64::MAX => I,
                _ => X,
            };
            assert_eq!(result, expected, "{kind} of {inputs:?}");
            cases.push((inputs, result));
        }
        // The Cartesian product includes all nine pairs at every pin.
        for (good, good_result) in &cases {
            for (faulty, faulty_result) in &cases {
                let words: Vec<_> = good
                    .iter()
                    .zip(faulty)
                    .map(|(&g, &f)| Value::pair(g, f).word())
                    .collect();
                assert_eq!(
                    evaluate_gate(kind, &words),
                    Value::pair(*good_result, *faulty_result),
                    "{kind} of good {good:?}, faulty {faulty:?}"
                );
            }
        }
    }
}

/// `n = b + c`, `y = a n`, `z = a'`, `w = b XOR n`, `m = c ? n : a`,
/// `u = (1 c)'` and an unread `x = c`. Every other gate is observed.
fn scoap_circuit() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let c = input(&mut builder, "c");
    let n = gate(&mut builder, "n", GateKind::Or, &[b, c]);
    let y = gate(&mut builder, "y", GateKind::And, &[a, n]);
    let z = gate(&mut builder, "z", GateKind::Not, &[a]);
    let w = gate(&mut builder, "w", GateKind::Xor, &[b, n]);
    let m = gate(&mut builder, "m", GateKind::Mux, &[a, n, c]);
    let t = gate(&mut builder, "t", GateKind::Tie1, &[]);
    let u = gate(&mut builder, "u", GateKind::Nand, &[t, c]);
    gate(&mut builder, "x", GateKind::Buf, &[c]);
    observe(&mut builder, &[y, z, w, m, u]);
    build(builder)
}

#[test]
fn scoap_measures_match_a_hand_worked_circuit() {
    const NEVER: u64 = Scoap::UNREACHABLE;
    let netlist = scoap_circuit();
    let scoap = Scoap::new(&netlist);
    let controllability = |name: &str| {
        let net = net(&netlist, name);
        [
            scoap.controllability(net, false),
            scoap.controllability(net, true),
        ]
    };
    // Inputs cost 1. Each gate adds 1 to the cheapest input values that
    // fix its output.
    for name in ["a", "b", "c"] {
        assert_eq!(controllability(name), [1, 1], "{name}");
    }
    // n = b + c: 0 needs both at 0 (1 + 1), 1 needs one at 1.
    assert_eq!(controllability("n"), [3, 2]);
    // y = a n: 0 needs the cheaper 0 (a, 1), 1 needs both (1 + 2).
    assert_eq!(controllability("y"), [2, 4]);
    assert_eq!(controllability("z"), [2, 2]);
    // w = b XOR n: even parity is b = 1, n = 1 (1 + 2), odd is b = 0,
    // n = 1 (1 + 2).
    assert_eq!(controllability("w"), [4, 4]);
    // m: the select at 0 and a at the value (1 + 1) is cheapest for both.
    assert_eq!(controllability("m"), [3, 3]);
    assert_eq!(controllability("t"), [NEVER, 1]);
    // u = (t c)': 0 needs both at 1 (1 + 1), 1 needs c at 0.
    assert_eq!(controllability("u"), [3, 2]);
    assert_eq!(controllability("x"), [2, 2]);

    let pin = |name: &str, position: usize| {
        scoap.observability(FaultSite::Pin(input_pin(&netlist, name, position)))
    };
    let whole = |name: &str| scoap.observability(stem(&netlist, name));
    for &output in netlist.combinational_outputs() {
        assert_eq!(scoap.observability(FaultSite::Pin(output)), 0);
    }
    for name in ["y", "z", "w", "m", "u"] {
        assert_eq!(whole(name), 0, "{name}");
    }
    // Through y = a n: the other input at 1, plus 1.
    assert_eq!([pin("y", 0), pin("y", 1)], [3, 2]);
    assert_eq!(pin("z", 0), 1);
    // Through w: the other input at its cheaper value, plus 1.
    assert_eq!([pin("w", 0), pin("w", 1)], [3, 2]);
    // Through m: a data input needs the select (1), the select needs the
    // data inputs to differ (a = 0, n = 1: 1 + 2).
    assert_eq!([pin("m", 0), pin("m", 1), pin("m", 2)], [2, 2, 4]);
    assert_eq!([pin("u", 0), pin("u", 1)], [2, 2]);
    // A stem is as observable as its best branch.
    assert_eq!(whole("n"), 2);
    // Through n = b + c: 2 for n, the other input at 0, plus 1.
    assert_eq!([pin("n", 0), pin("n", 1)], [4, 4]);
    assert_eq!(whole("a"), 1);
    assert_eq!(whole("b"), 3);
    assert_eq!(whole("c"), 2);
    assert_eq!(whole("t"), 2);
    // Nothing reads x, so neither it nor the pin that feeds it is seen.
    assert_eq!(whole("x"), NEVER);
    assert_eq!(pin("x", 0), NEVER);

    assert_eq!(Scoap::new(&netlist), scoap);
    assert_eq!(Podem::new(&netlist).scoap(), &scoap);
}

#[test]
fn both_polarities_of_every_fault_of_an_adder_are_detected() {
    let netlist = ripple_adder(2);
    let totals = check_every_fault("ripple adder", &netlist);
    assert_eq!(totals.detected, raw_faults(&netlist).len());
    assert_eq!(totals.exhausted, 0);
}

#[test]
fn a_wide_adder_is_covered_within_a_budget_of_the_order_of_its_inputs() {
    // 33 inputs are beyond a truth table, so each test is checked by
    // replay alone. Every fault of this adder has a test.
    let netlist = ripple_adder(16);
    let inputs = netlist.combinational_inputs().len() as u64;
    assert_eq!(inputs, 33);
    let mut podem = Podem::new(&netlist).limits(Limits {
        decisions: Some(2 * inputs),
        backtracks: Some(inputs),
    });
    for fault in raw_faults(&netlist) {
        let Outcome::Detected(pattern) = podem.generate(fault) else {
            panic!("{fault:?} was not detected: {:?}", podem.statistics());
        };
        assert!(replay_detects(&netlist, fault, &pattern), "{fault:?}");
    }
}

#[test]
fn both_polarities_of_every_fault_of_the_control_circuits_are_detected() {
    for (name, netlist) in [("arbiter", arbiter()), ("selector", selector())] {
        let totals = check_every_fault(name, &netlist);
        assert_eq!(totals.detected, raw_faults(&netlist).len(), "{name}");
        assert_eq!(totals.exhausted, 0, "{name}");
    }
}

#[test]
fn every_primitive_passes_or_blocks_a_fault_as_its_truth_table_says() {
    let netlist = every_gate();
    let totals = check_every_fault("every gate", &netlist);
    // The stuck value of each constant is the only one that cannot show:
    // its stem and its observation pin, for TIE0 at 0 and for TIE1 at 1.
    assert_eq!(totals.exhausted, 4);
    assert_eq!(totals.detected, raw_faults(&netlist).len() - 4);
}

#[test]
fn a_constant_is_detected_without_assigning_an_input() {
    let netlist = every_gate();
    let tie1 = GateKind::ALL
        .iter()
        .position(|&kind| kind == GateKind::Tie1)
        .unwrap();
    let fault = stem(&netlist, &format!("g{tie1}")).stuck_at(false);
    let limits = Limits {
        decisions: Some(0),
        backtracks: Some(0),
    };
    assert_eq!(
        generate(&netlist, fault, limits),
        (detected(&[X, X, X]), statistics(0, 0))
    );
    assert_eq!(
        generate(
            &netlist,
            stem(&netlist, &format!("g{tie1}")).stuck_at(true),
            limits
        ),
        (Outcome::Unresolved(Unresolved::Exhausted), statistics(0, 0))
    );
}

#[test]
fn scan_cells_are_assigned_and_observed_as_pseudo_primary_endpoints() {
    let netlist = scan_counter();
    let inputs: Vec<&str> = netlist
        .combinational_inputs()
        .iter()
        .map(|&net| netlist.net_name(net))
        .collect();
    assert_eq!(inputs, ["en", "q0", "q1"]);
    let totals = check_every_fault("scan counter", &netlist);
    assert_eq!(totals.detected, raw_faults(&netlist).len());

    let [capture0, _] = netlist.pseudo_primary_outputs() else {
        unreachable!()
    };
    // The cell's own data pin stuck at 1 shows when d0 = q0 XOR en is 0.
    // Both inputs cost the same, so q0 goes first and to 0, and en then
    // completes the parity.
    assert_eq!(
        generate(
            &netlist,
            FaultSite::Pin(*capture0).stuck_at(true),
            Limits::none()
        ),
        (detected(&[O, O, X]), statistics(2, 0))
    );
    // d0 is read by cell 0 alone, so this fault shows nowhere else.
    let fault = stem(&netlist, "d0").stuck_at(false);
    assert_eq!(
        generate(&netlist, fault, Limits::none()),
        (detected(&[I, O, X]), statistics(2, 0))
    );
    let good = truth_tables(&netlist, None);
    let faulty = truth_tables(&netlist, Some(fault));
    let differs: Vec<bool> = good.iter().zip(&faulty).map(|(g, f)| g != f).collect();
    assert_eq!(differs, [false, true, false], "carry, cell 0, cell 1");
    // A scan cell output stuck at 0 is set to 1 through the cell. d1 and
    // carry are equally observable and d1 is the earlier gate, and
    // t = q0 en is cheaper at 0, through q0.
    assert_eq!(
        generate(
            &netlist,
            stem(&netlist, "q1").stuck_at(false),
            Limits::none()
        ),
        (detected(&[X, O, I]), statistics(2, 0))
    );
}

#[test]
fn a_branch_fault_is_injected_at_its_own_pin_alone() {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let y = gate(&mut builder, "y", GateKind::Xor, &[a, a]);
    observe(&mut builder, &[y]);
    let netlist = build(builder);
    // Forcing the stem moves both inputs of y = a XOR a together, and y
    // stays 0. One decision and its reversal close the search.
    for stuck_at in [false, true] {
        assert_eq!(
            generate(
                &netlist,
                stem(&netlist, "a").stuck_at(stuck_at),
                Limits::none()
            ),
            (Outcome::Unresolved(Unresolved::Exhausted), statistics(1, 1))
        );
    }
    // Forcing one pin leaves the other on the net.
    for position in 0..2 {
        let pin = FaultSite::Pin(input_pin(&netlist, "y", position));
        assert_eq!(
            generate(&netlist, pin.stuck_at(false), Limits::none()),
            (detected(&[I]), statistics(1, 0))
        );
        assert_eq!(
            generate(&netlist, pin.stuck_at(true), Limits::none()),
            (detected(&[O]), statistics(1, 0))
        );
    }
    check_every_fault("tied xor", &netlist);
}

#[test]
fn equal_costs_are_settled_by_pin_position() {
    for swapped in [false, true] {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let b = input(&mut builder, "b");
        let inputs = if swapped { [b, a] } else { [a, b] };
        let y = gate(&mut builder, "y", GateKind::And, &inputs);
        observe(&mut builder, &[y]);
        let netlist = build(builder);
        // One 0 sets y to 0. a and b cost the same, so the input at
        // position 0 of the gate is the one assigned.
        let expected = if swapped { [X, O] } else { [O, X] };
        assert_eq!(
            generate(&netlist, stem(&netlist, "y").stuck_at(true), Limits::none()),
            (detected(&expected), statistics(1, 0)),
            "swapped: {swapped}"
        );
    }
}

#[test]
fn a_backtrace_takes_the_easiest_input_when_one_decides_and_the_hardest_when_all_must() {
    let netlist = and_chain();
    let scoap = Scoap::new(&netlist);
    let y = net(&netlist, "y");
    let fault = FaultSite::Stem(y).stuck_at(false);
    let mut search = Search::new(&netlist, &scoap, fault);
    assert_eq!(search.analyse(), Status::Objective(y, true));
    // y = n c at 1 needs both. n = a b costs 3 and c costs 1, so n is
    // followed, and of a and b, which cost the same, the first.
    assert_eq!(search.backtrace(y, true), (0, true));
    // At 0 one input is enough, and c costs 1 where n costs 2.
    assert_eq!(search.backtrace(y, false), (2, false));
    assert_eq!(
        generate(&netlist, FaultSite::Stem(y).stuck_at(true), Limits::none()),
        (detected(&[X, X, O]), statistics(1, 0))
    );
    assert_eq!(
        generate(&netlist, fault, Limits::none()),
        (detected(&[I, I, I]), statistics(3, 0))
    );
}

#[test]
fn a_backtrace_follows_the_documented_input_of_every_gate_family() {
    // g = kind(p, q) with q = r', so that p costs 1 and q costs 2 for
    // either value. The inputs are p, r and, for the multiplexer, s.
    let expected = [
        // One 0 decides an AND: the cheap p. A 1 needs both: the dear q,
        // which is r at 0.
        (GateKind::And, (0, false), (1, false)),
        (GateKind::Nand, (1, false), (0, false)),
        (GateKind::Or, (1, true), (0, true)),
        (GateKind::Nor, (0, true), (1, true)),
        // Both inputs are needed whatever the parity: the dear q first,
        // at its cheaper value, and 0 when both cost the same.
        (GateKind::Xor, (1, true), (1, true)),
        (GateKind::Xnor, (1, true), (1, true)),
    ];
    for (kind, zero, one) in expected {
        let mut builder = NetlistBuilder::new();
        let p = input(&mut builder, "p");
        let r = input(&mut builder, "r");
        let q = gate(&mut builder, "q", GateKind::Not, &[r]);
        let g = gate(&mut builder, "g", kind, &[p, q]);
        observe(&mut builder, &[g]);
        let netlist = build(builder);
        let scoap = Scoap::new(&netlist);
        let search = Search::new(&netlist, &scoap, FaultSite::Stem(g).stuck_at(false));
        assert_eq!(search.backtrace(g, false), zero, "{kind} at 0");
        assert_eq!(search.backtrace(g, true), one, "{kind} at 1");
    }

    let mut builder = NetlistBuilder::new();
    let p = input(&mut builder, "p");
    let r = input(&mut builder, "r");
    let s = input(&mut builder, "s");
    let q = gate(&mut builder, "q", GateKind::Not, &[r]);
    let g = gate(&mut builder, "g", GateKind::Mux, &[p, q, s]);
    observe(&mut builder, &[g]);
    let netlist = build(builder);
    let scoap = Scoap::new(&netlist);
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(g).stuck_at(false));
    // Through p costs 1 + 1 and through q costs 1 + 2: p first, then the
    // select that picks it.
    assert_eq!(search.backtrace(g, true), (0, true));
    search.decide(0, true, false);
    assert_eq!(search.backtrace(g, true), (2, false));
    // p now holds 1, so a 0 can only come through q, which is r at 1.
    assert_eq!(search.backtrace(g, false), (1, true));
    search.decide(2, true, false);
    // With the select at 1 the output is q.
    assert_eq!(search.backtrace(g, false), (1, true));
}

#[test]
fn the_objective_is_the_input_value_that_passes_the_fault_effect() {
    let mut builder = NetlistBuilder::new();
    let d0 = input(&mut builder, "d0");
    let d1 = input(&mut builder, "d1");
    let s = input(&mut builder, "s");
    let y = gate(&mut builder, "y", GateKind::Mux, &[d0, d1, s]);
    observe(&mut builder, &[y]);
    let netlist = build(builder);
    let scoap = Scoap::new(&netlist);
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(d0).stuck_at(false));
    assert_eq!(search.analyse(), Status::Objective(d0, true));
    search.decide(0, true, false);
    assert_eq!(search.values[d0.index()], D);
    assert_eq!(search.values[y.index()], Value::X);
    // Either value of d1 leaves y unresolved. The select at 0 puts D on y.
    assert_eq!(search.analyse(), Status::Objective(s, false));
    assert_eq!(search.frontier, [driver(&netlist, "y")]);
    search.decide(2, false, false);
    assert_eq!(search.values[y.index()], D);
    assert_eq!(search.analyse(), Status::Detected);

    // An AND passes D only with its other inputs at 1.
    let netlist = and_chain();
    let scoap = Scoap::new(&netlist);
    let a = net(&netlist, "a");
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(a).stuck_at(true));
    assert_eq!(search.analyse(), Status::Objective(a, false));
    search.decide(0, false, false);
    assert_eq!(search.values[a.index()], DBAR);
    assert_eq!(
        search.analyse(),
        Status::Objective(net(&netlist, "b"), true)
    );
}

#[test]
fn a_partial_objective_follows_the_faulty_circuit_through_both_muxes() {
    let mut builder = NetlistBuilder::new();
    let t = input(&mut builder, "t");
    let r = input(&mut builder, "r");
    let x = input(&mut builder, "x");
    let y = input(&mut builder, "y");
    let s = gate(&mut builder, "s", GateKind::And, &[t, r]);
    let m = gate(&mut builder, "m", GateKind::Mux, &[x, y, s]);
    let p = gate(&mut builder, "p", GateKind::Mux, &[m, t, s]);
    let z = gate(&mut builder, "z", GateKind::Xor, &[s, p]);
    observe(&mut builder, &[z]);
    let netlist = build(builder);
    let fault = FaultSite::Stem(s).stuck_at(false);

    // Activating s sets t = r = 1. Then m = y/x, p = 1/x and z = 0/x.
    // Resolving p to 1/0 would cancel D in the XOR. Only 1/1 passes it.
    // The faulty select reads 0 at both muxes, even where m is X/X.
    let (outcome, counts) = generate(&netlist, fault, Limits::none());
    assert_eq!(outcome, detected(&[I, I, I, X]));
    assert_eq!(counts, statistics(3, 0));
}

#[test]
fn a_d_frontier_with_no_x_path_is_blocked() {
    let netlist = and_chain();
    let scoap = Scoap::new(&netlist);
    let a = net(&netlist, "a");
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(a).stuck_at(false));
    // c = 0 fixes y = (a b) c at 0 whatever n = a b becomes.
    search.decide(2, false, false);
    assert_eq!(search.values[net(&netlist, "y").index()], ZERO);
    search.decide(0, true, false);
    assert_eq!(search.values[a.index()], D);
    assert_eq!(search.values[net(&netlist, "n").index()], Value::pair(X, O));
    // n's gate is a D-frontier, but nothing X leads from n to an output.
    assert_eq!(search.analyse(), Status::Blocked);
    assert_eq!(search.frontier, [driver(&netlist, "n")]);

    // With c open the same frontier has an X-path through y.
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(a).stuck_at(false));
    search.decide(0, true, false);
    assert_eq!(
        search.analyse(),
        Status::Objective(net(&netlist, "b"), true)
    );
}

#[test]
fn the_x_path_check_prunes_a_path_closed_by_a_constant() {
    // y = (a b) 0: the constant closes the only path from a.
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let zero = gate(&mut builder, "zero", GateKind::Tie0, &[]);
    let n = gate(&mut builder, "n", GateKind::And, &[a, b]);
    let y = gate(&mut builder, "y", GateKind::And, &[n, zero]);
    observe(&mut builder, &[y]);
    let netlist = build(builder);
    // a = 1 activates the fault, the frontier at n has no X-path, and
    // a = 0 does not activate it. b is never tried.
    assert_eq!(
        generate(&netlist, FaultSite::Stem(a).stuck_at(false), Limits::none()),
        (Outcome::Unresolved(Unresolved::Exhausted), statistics(1, 1))
    );
    check_every_fault("closed path", &netlist);
}

#[test]
fn reconvergent_parity_is_exhausted_with_one_backtrack() {
    use crate::atpg::{Atpg, Outcome::Redundant};

    // y = (s AND parity) AND !s. Once s = 1, the first AND is X/0
    // and !s is 0/1. Neither circuit's output depends on the parity.
    let mut builder = NetlistBuilder::new();
    let s = input(&mut builder, "s");
    let bits: Vec<_> = (0..12)
        .map(|i| input(&mut builder, &format!("b{i}")))
        .collect();
    let parity = gate(&mut builder, "parity", GateKind::Xor, &bits);
    let masked = gate(&mut builder, "masked", GateKind::And, &[s, parity]);
    let inverted = gate(&mut builder, "inverted", GateKind::Not, &[s]);
    let y = gate(&mut builder, "y", GateKind::And, &[masked, inverted]);
    observe(&mut builder, &[y]);
    let netlist = build(builder);
    let fault = FaultSite::Stem(s).stuck_at(false);
    let bounded = Limits {
        backtracks: Some(1),
        ..Limits::none()
    };
    for limits in [Limits::none(), bounded] {
        assert_eq!(
            generate(&netlist, fault, limits),
            (Outcome::Unresolved(Unresolved::Exhausted), statistics(1, 1))
        );
    }
    assert_eq!(
        Atpg::new(&netlist).podem_limits(bounded).generate(fault),
        Redundant
    );
}

#[test]
fn reconvergent_dead_output_is_pruned_in_one_and_two_frames() {
    use crate::atpg::TwoFrame;
    use crate::sim::TransitionSimulator;

    // q is a scan cell that captures 1. Its first output cannot show
    // the fault, and its second output shows it whenever b = 0.
    let mut builder = NetlistBuilder::new();
    let b = input(&mut builder, "b");
    let c = input(&mut builder, "c");
    let q = builder.net("q");
    let one = gate(&mut builder, "one", GateKind::Tie1, &[]);
    builder.add_scan_cell(q, one);
    let side = gate(&mut builder, "side", GateKind::Or, &[b, c]);
    let masked = gate(&mut builder, "masked", GateKind::And, &[q, side]);
    let inverted = gate(&mut builder, "inverted", GateKind::Not, &[q]);
    let dead = gate(&mut builder, "dead", GateKind::And, &[masked, inverted]);
    let live = gate(&mut builder, "live", GateKind::Or, &[q, b]);
    observe(&mut builder, &[dead, live]);
    let netlist = build(builder);
    let site = FaultSite::Stem(q);
    let stuck = site.stuck_at(false);
    let slow = site.slow_to_rise();
    let frames = TwoFrame::new(&netlist, slow);
    let check = |circuit: &Netlist, fault, load| {
        let (outcome, counts) = generate(circuit, fault, Limits::none());
        let Outcome::Detected(pattern) = outcome else {
            panic!("expected a detection");
        };
        assert_eq!(counts, statistics(2, 0));
        assert_eq!(pattern.values(), [O, X, load]);
        assert!(replay_detects(circuit, fault, &pattern));
        pattern
    };
    // The stuck-at test sets q = 1 to activate, then b = 0 to propagate.
    check(&netlist, stuck, I);
    // Frame 2 already has q = 1. Set b = 0 and scan in q = 0 for the rise.
    let pattern = check(frames.netlist(), frames.fault(), O);
    let mut simulator = TransitionSimulator::with_faults(&netlist, [slow]);
    simulator.simulate(&[pattern]).unwrap();
    assert!(simulator.detected(slow));
}

#[test]
fn backtracking_restores_the_implied_values() {
    let netlist = ripple_adder(2);
    let scoap = Scoap::new(&netlist);
    let fault = stem(&netlist, "h0").stuck_at(true);
    let mut search = Search::new(&netlist, &scoap, fault);
    assert_eq!(
        search.values[net(&netlist, "h0").index()],
        Value::pair(X, I)
    );
    let start = search.values.clone();
    let mut snapshots = vec![(search.values.clone(), search.assignment.clone())];
    for (input, value) in [(1, true), (2, true), (0, false), (3, true)] {
        search.decide(input, value, false);
        search.audit();
        snapshots.push((search.values.clone(), search.assignment.clone()));
    }
    // a0 = b0 = 1 makes the half sum 0, which the fault turns into D̄.
    assert_eq!(search.values[net(&netlist, "h0").index()], DBAR);
    assert_ne!(search.values, start);
    while let Some(decision) = search.decisions.pop() {
        snapshots.pop();
        search.undo(decision);
        search.audit();
        let (values, assignment) = snapshots.last().unwrap();
        assert_eq!(&search.values, values);
        assert_eq!(&search.assignment, assignment);
    }
    assert_eq!(search.values, start);
    assert!(search.trail.is_empty());
}

#[test]
fn a_wrong_first_choice_is_reversed() {
    let netlist = masked_or();
    let fault = stem(&netlist, "n").stuck_at(false);
    // p is the first cheapest way to n = 1, and p = 1 sets y = n p' to 0.
    // Reversing it leaves q to activate the fault with the path open.
    assert_eq!(
        generate(&netlist, fault, Limits::none()),
        (detected(&[O, I]), statistics(2, 1))
    );
    check_every_fault("masked or", &netlist);
}

#[test]
fn a_spent_budget_leaves_an_unfinished_search_unresolved() {
    let netlist = masked_or();
    let fault = stem(&netlist, "n").stuck_at(false);
    assert_ne!(detecting_vectors(&netlist, fault), 0);
    let limited = |decisions, backtracks| {
        let limits = Limits {
            decisions,
            backtracks,
        };
        generate(&netlist, fault, limits)
    };
    // The search needs two decisions and one backtrack.
    assert_eq!(
        limited(None, Some(0)),
        (
            Outcome::Unresolved(Unresolved::BacktrackLimit),
            statistics(1, 0)
        )
    );
    assert_eq!(
        limited(Some(1), None),
        (
            Outcome::Unresolved(Unresolved::DecisionLimit),
            statistics(1, 1)
        )
    );
    assert_eq!(
        limited(Some(0), None),
        (
            Outcome::Unresolved(Unresolved::DecisionLimit),
            statistics(0, 0)
        )
    );
    assert_eq!(
        limited(Some(2), Some(1)),
        (detected(&[O, I]), statistics(2, 1))
    );
    assert_eq!(Limits::default(), Limits::none());
    assert_eq!(limited(None, None), limited(Some(2), Some(1)));
}

#[test]
fn a_redundant_fault_is_left_unresolved_and_never_called_redundant() {
    let netlist = consensus();
    let fault = stem(&netlist, "t3").stuck_at(false);
    assert_eq!(detecting_vectors(&netlist, fault), 0);
    // b = 1 and c = 1 activate the fault. Either value of a then sets one
    // of the other products, and so y, to 1. Reversing c and then b
    // leaves the fault inactive. Three decisions, each tried both ways.
    assert_eq!(
        generate(&netlist, fault, Limits::none()),
        (Outcome::Unresolved(Unresolved::Exhausted), statistics(3, 3))
    );
    // Short of that the search is unfinished, and says which limit ended
    // it.
    let limits = Limits {
        decisions: None,
        backtracks: Some(2),
    };
    assert_eq!(
        generate(&netlist, fault, limits),
        (
            Outcome::Unresolved(Unresolved::BacktrackLimit),
            statistics(3, 2)
        )
    );
    let totals = check_every_fault("consensus", &netlist);
    assert!(totals.exhausted > 0 && totals.detected > 0);
}

#[test]
fn unresolved_reasons_read_as_what_ended_the_search() {
    let text = |reason: Unresolved| reason.to_string();
    assert_eq!(text(Unresolved::DecisionLimit), "decision limit reached");
    assert_eq!(text(Unresolved::BacktrackLimit), "backtrack limit reached");
    assert_eq!(
        text(Unresolved::Exhausted),
        "search exhausted without a test"
    );
    assert_eq!(
        text(Unresolved::Unverified),
        "test not confirmed by fault simulation"
    );
}

#[test]
fn a_test_the_simulator_does_not_confirm_is_withheld() {
    let netlist = and_chain();
    let fault = stem(&netlist, "y").stuck_at(false);
    // y stuck at 0 shows only with every input at 1.
    assert_eq!(
        confirm(&netlist, fault, Pattern::new([I, I, I])),
        detected(&[I, I, I])
    );
    for values in [[I, I, X], [I, I, O], [X, X, X]] {
        assert_eq!(
            confirm(&netlist, fault, Pattern::new(values)),
            Outcome::Unresolved(Unresolved::Unverified),
            "{values:?}"
        );
    }
    assert_eq!(
        confirm(&netlist, fault, Pattern::new([I, I])),
        Outcome::Unresolved(Unresolved::Unverified),
        "a pattern of the wrong length"
    );
}

#[test]
fn outcomes_and_counters_do_not_depend_on_what_ran_before() {
    for netlist in [ripple_adder(2), arbiter(), scan_counter(), consensus()] {
        let faults = raw_faults(&netlist);
        let mut forward = Podem::new(&netlist);
        let first: Vec<(Outcome, Statistics)> = faults
            .iter()
            .map(|&fault| (forward.generate(fault), forward.statistics()))
            .collect();
        let again: Vec<(Outcome, Statistics)> = faults
            .iter()
            .map(|&fault| (forward.generate(fault), forward.statistics()))
            .collect();
        assert_eq!(first, again);
        let mut backward = Podem::new(&netlist);
        let mut reversed: Vec<(Outcome, Statistics)> = faults
            .iter()
            .rev()
            .map(|&fault| (backward.generate(fault), backward.statistics()))
            .collect();
        reversed.reverse();
        assert_eq!(first, reversed);
        assert_eq!(forward.netlist(), &netlist);
    }
}

#[test]
fn random_circuits_agree_with_their_truth_tables_under_any_budget() {
    let tight = Limits {
        decisions: Some(3),
        backtracks: Some(1),
    };
    let mut totals = Totals::default();
    let (mut kinds, mut cells, mut stopped) = (Vec::new(), 0, 0);
    for seed in 0..80 {
        let netlist = random_circuit(seed);
        let name = format!("seed {seed}");
        let found = check_every_fault(&name, &netlist);
        totals.detected += found.detected;
        totals.exhausted += found.exhausted;
        totals.backtracks += found.backtracks;
        cells += netlist.num_scan_cells();
        kinds.extend(netlist.gates().map(|gate| netlist.gate(gate).kind()));

        // A limited search is the unlimited one cut short: it ends the
        // same way or at the limit the unlimited search went on past.
        let mut free = Podem::new(&netlist);
        let mut bounded = Podem::new(&netlist).limits(tight);
        for fault in raw_faults(&netlist) {
            let full = free.generate(fault);
            match bounded.generate(fault) {
                Outcome::Unresolved(Unresolved::DecisionLimit) => {
                    assert!(free.statistics().decisions > 3, "{name}: {fault:?}");
                    assert_eq!(bounded.statistics().decisions, 3, "{name}: {fault:?}");
                    stopped += 1;
                }
                Outcome::Unresolved(Unresolved::BacktrackLimit) => {
                    assert!(free.statistics().backtracks > 1, "{name}: {fault:?}");
                    assert_eq!(bounded.statistics().backtracks, 1, "{name}: {fault:?}");
                    stopped += 1;
                }
                finished => {
                    assert_eq!(finished, full, "{name}: {fault:?}");
                    assert_eq!(bounded.statistics(), free.statistics(), "{name}: {fault:?}");
                }
            }
        }
    }
    // The circuits reach every primitive, scan cells, undetectable faults,
    // searches that backtrack and searches a tight budget stops.
    kinds.sort_unstable();
    kinds.dedup();
    assert_eq!(kinds, GateKind::ALL);
    assert!(cells > 0);
    assert!(totals.detected > 0 && totals.exhausted > 0);
    assert!(totals.backtracks > 0);
    assert!(stopped > 0);
}

#[test]
#[should_panic(expected = "site outside the fault universe")]
fn a_stem_outside_the_netlist_is_refused() {
    let netlist = masked_or();
    let beyond = NetId(netlist.num_nets() as u32);
    Podem::new(&netlist).generate(FaultSite::Stem(beyond).stuck_at(false));
}

#[test]
#[should_panic(expected = "site outside the fault universe")]
fn a_pin_outside_the_netlist_is_refused() {
    let netlist = masked_or();
    let beyond = PinId(netlist.num_pins() as u32);
    Podem::new(&netlist).generate(FaultSite::Pin(beyond).stuck_at(true));
}
