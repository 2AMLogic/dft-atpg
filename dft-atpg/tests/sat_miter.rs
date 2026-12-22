//! Tests of the CNF fault miter and of the SAT fallback against exhaustive
//! two-valued truth tables.
//!
//! Provenance: original construction. Every circuit here is wired by hand
//! from the equation in its doc comment, or drawn by [`random_circuit`] from
//! its seed. The expected detectability of a fault is taken neither from the
//! engine nor from the simulator: [`truth_tables`] evaluates the good and the
//! faulty circuit on every binary input vector at once, one bit of a word per
//! vector, and a fault is detectable exactly when some output word differs.
//! The detecting-vector masks and the patterns asserted as literals are
//! worked by hand in the comments beside them.

use dft_atpg::atpg::{Aborted, Atpg, Outcome, Statistics};
use dft_atpg::fault::{
    Arity, Driver, FaultSite, GateId, GateKind, NetId, Netlist, NetlistBuilder, PinId, Sink,
    StuckAtFault,
};
use dft_atpg::podem::{Limits, Outcome as PodemOutcome, Podem, Unresolved};
use dft_atpg::sat::{
    Limits as Budget, Lit, Miter, Outcome as SatOutcome, ResourceLimit, Solver, Var,
};
use dft_atpg::sim::{FaultSimulator, Pattern, Tri};

const O: Tri = Tri::Zero;
const I: Tri = Tri::One;
const X: Tri = Tri::Unknown;

mod common;
use common::*;

/// The pin at input `position` of the gate that drives `name`.
fn input_pin(netlist: &Netlist, name: &str, position: usize) -> PinId {
    netlist.gate(driver_gate(netlist, name)).input_pin(position)
}

/// The gate that drives the net called `name`.
fn driver_gate(netlist: &Netlist, name: &str) -> GateId {
    match netlist.driver(net(netlist, name)) {
        Driver::Gate(gate) => gate,
        other => panic!("{name} is driven by {other}"),
    }
}

fn stem(netlist: &Netlist, name: &str) -> FaultSite {
    FaultSite::Stem(net(netlist, name))
}

/// The `N` observation pins that read the net called `name`, in the order
/// of `Netlist::combinational_outputs`.
fn observations<const N: usize>(netlist: &Netlist, name: &str) -> [PinId; N] {
    let net = net(netlist, name);
    let mut pins = netlist
        .combinational_outputs()
        .iter()
        .copied()
        .filter(|&pin| netlist.pin(pin).net == net);
    let found = std::array::from_fn(|_| {
        pins.next()
            .unwrap_or_else(|| panic!("{name} is observed fewer than {N} times"))
    });
    assert!(
        pins.next().is_none(),
        "{name} is observed more than {N} times"
    );
    found
}

/// How many raw faults of `netlist` have no test.
fn redundant_faults(netlist: &Netlist) -> u64 {
    raw_faults(netlist)
        .into_iter()
        .filter(|&fault| detecting_vectors(netlist, fault) == 0)
        .count() as u64
}

/// The binary input vectors that agree with every definite value of
/// `pattern`.
fn completions(netlist: &Netlist, pattern: &Pattern) -> u64 {
    pattern
        .values()
        .iter()
        .enumerate()
        .fold(vectors(netlist), |agreeing, (index, value)| match value {
            Tri::One => agreeing & input_word(index),
            Tri::Zero => agreeing & !input_word(index),
            Tri::Unknown => agreeing,
        })
}

/// The number of the binary input vector `pattern` holds.
fn vector(netlist: &Netlist, pattern: &Pattern) -> u64 {
    assert_eq!(pattern.values().len(), netlist.combinational_inputs().len());
    pattern
        .values()
        .iter()
        .enumerate()
        .fold(0, |vector, (index, value)| match value {
            Tri::One => vector | 1 << index,
            Tri::Zero => vector,
            Tri::Unknown => panic!("{pattern:?} is not a binary pattern"),
        })
}

/// Replays `pattern` alone in a fresh simulator that holds the target
/// alone.
fn replay_detects(netlist: &Netlist, fault: StuckAtFault, pattern: &Pattern) -> bool {
    let mut simulator = FaultSimulator::with_faults(netlist, [fault]);
    simulator
        .simulate(std::slice::from_ref(pattern))
        .unwrap_or_else(|error| panic!("{fault:?}: {error}"));
    simulator.detected(fault)
}

/// Solves the miter of `fault`, with every combinational input the formula
/// mentions fixed to its bit of `assigned` when that is given.
fn solve(miter: &Miter, assigned: Option<u64>) -> SatOutcome {
    let mut cnf = miter.cnf().clone();
    if let Some(assigned) = assigned {
        for (index, var) in miter.input_variables().iter().enumerate() {
            let Some(var) = *var else { continue };
            let value = (assigned >> index) & 1 == 1;
            let lit = if value {
                Lit::positive(var)
            } else {
                Lit::negative(var)
            };
            cnf.add_clause([lit]).unwrap();
        }
    }
    Solver::new(cnf).solve()
}

/// A PODEM budget that lets the search assign nothing, so every target
/// that needs an input goes to the miter.
fn nothing() -> Limits {
    Limits {
        decisions: Some(0),
        backtracks: Some(0),
    }
}

/// A PODEM budget that stops a search before it reverses its first
/// decision.
fn tight() -> Limits {
    Limits {
        decisions: Some(1),
        backtracks: Some(0),
    }
}

/// A SAT budget that lets the solver propagate and decide nothing.
fn no_decisions() -> Budget {
    Budget {
        decisions: Some(0),
        ..Budget::none()
    }
}

/// A SAT budget that decides every miter here.
fn generous() -> Budget {
    Budget {
        conflicts: Some(1_000),
        decisions: Some(10_000),
        propagations: Some(1_000_000),
    }
}

/// `y = BUF(a)`, observed, and beside it, when `beside` is set, an observed
/// `z = NOT(a)` that no fault on `y` can change. The only input is `a`.
fn buffer(beside: bool) -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let y = gate(&mut builder, "y", GateKind::Buf, &[a]);
    observe(&mut builder, &[y]);
    if beside {
        let z = gate(&mut builder, "z", GateKind::Not, &[a]);
        observe(&mut builder, &[z]);
    }
    build(builder)
}

/// Two pieces of logic with nothing in common: `y = BUF(b)` at a primary
/// output, and `d = a q`, captured by the scan cell that drives `q`. The
/// combinational inputs are `a`, `b` and `q`.
fn two_cones() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let q = builder.net("q");
    let y = gate(&mut builder, "y", GateKind::Buf, &[b]);
    let d = gate(&mut builder, "d", GateKind::And, &[a, q]);
    observe(&mut builder, &[y]);
    builder.add_scan_cell(q, d);
    build(builder)
}

/// What a run over every raw fault of one netlist found. In a miter run
/// `sat` and `unsat` count the answers of the solver; in a generator run
/// they count the targets the miter resolved, and `fallbacks` the targets
/// PODEM left unresolved.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Totals {
    sat: usize,
    unsat: usize,
    fallbacks: u64,
}

/// Solves the miter of every raw fault of `netlist`, with the inputs free
/// and then fixed to each binary vector in turn, and checks each answer
/// against the truth tables.
///
/// A formula leaves out the inputs outside the cone of its fault, so only
/// the others are fixed. The truth tables are of whole vectors, so an answer
/// that agrees with them for every vector also shows that the inputs left
/// out change nothing.
fn check_miter(name: &str, netlist: &Netlist) -> Totals {
    let mut totals = Totals::default();
    let inputs = netlist.combinational_inputs().len();
    for fault in raw_faults(netlist) {
        let detecting = detecting_vectors(netlist, fault);
        let miter = Miter::new(netlist, fault);
        assert_eq!(miter.input_variables().len(), inputs, "{name}: {fault:?}");
        // The inputs the formula mentions, one bit each. A pattern read
        // from a model is 0 on every other input.
        let mentioned = miter
            .input_variables()
            .iter()
            .enumerate()
            .filter(|(_, var)| var.is_some())
            .fold(0, |mask, (index, _)| mask | 1u64 << index);
        match solve(&miter, None) {
            SatOutcome::Sat(model) => {
                let pattern = miter.pattern(&model);
                let found = 1 << vector(netlist, &pattern);
                assert_ne!(
                    detecting & found,
                    0,
                    "{name}: {fault:?}: the model {pattern:?} does not detect the fault"
                );
                assert!(replay_detects(netlist, fault, &pattern));
                totals.sat += 1;
            }
            SatOutcome::Unsat => {
                assert_eq!(
                    detecting, 0,
                    "{name}: {fault:?} is detectable but its miter has no model"
                );
                totals.unsat += 1;
            }
            SatOutcome::Unknown(limit) => {
                panic!("{name}: {fault:?}: {limit} reached without a limit")
            }
        }
        for assigned in 0..1u64 << inputs {
            let detects = detecting >> assigned & 1 == 1;
            match solve(&miter, Some(assigned)) {
                SatOutcome::Sat(model) => {
                    let pattern = miter.pattern(&model);
                    assert!(detects, "{name}: {fault:?}: vector {assigned} is a model");
                    assert_eq!(
                        vector(netlist, &pattern),
                        assigned & mentioned,
                        "{name}: {fault:?}"
                    );
                }
                SatOutcome::Unsat => assert!(
                    !detects,
                    "{name}: {fault:?}: vector {assigned} detects the fault"
                ),
                SatOutcome::Unknown(limit) => {
                    panic!("{name}: {fault:?}: {limit} reached without a limit")
                }
            }
        }
    }
    totals
}

/// Generates a test for every raw fault of `netlist` under one PODEM
/// budget, and checks each outcome against the truth tables and against
/// what PODEM alone leaves unresolved.
fn check_atpg(name: &str, netlist: &Netlist, budget: Limits) -> Totals {
    let mut totals = Totals::default();
    let mut podem = Podem::new(netlist).limits(budget);
    let mut atpg = Atpg::new(netlist).podem_limits(budget);
    for fault in raw_faults(netlist) {
        let detecting = detecting_vectors(netlist, fault);
        let fell_back = matches!(podem.generate(fault), PodemOutcome::Unresolved(_));
        totals.fallbacks += u64::from(fell_back);
        match atpg.generate(fault) {
            Outcome::Detected(pattern) => {
                assert_ne!(
                    detecting, 0,
                    "{name}: {budget:?}: {fault:?} has a test but none was found"
                );
                assert_eq!(
                    completions(netlist, &pattern) & !detecting,
                    0,
                    "{name}: {fault:?}: a completion of {pattern:?} does not detect the fault"
                );
                assert!(
                    replay_detects(netlist, fault, &pattern),
                    "{name}: {fault:?} is not detected by {pattern:?}"
                );
                totals.sat += usize::from(fell_back);
            }
            Outcome::Redundant => {
                assert_eq!(
                    detecting, 0,
                    "{name}: {budget:?}: {fault:?} is detectable but called redundant"
                );
                totals.unsat += 1;
            }
            Outcome::Aborted(why) => {
                panic!("{name}: {budget:?}: {fault:?}: {why} without a limit")
            }
        }
    }
    // Every unresolved search went to the miter, and the miter settled
    // each one.
    let statistics = atpg.statistics();
    assert_eq!(
        statistics.sat_fallbacks, totals.fallbacks,
        "{name}: {budget:?}"
    );
    assert_eq!(
        statistics.sat_detected, totals.sat as u64,
        "{name}: {budget:?}"
    );
    assert_eq!(
        statistics.sat_fallbacks,
        totals.sat as u64 + totals.unsat as u64
    );
    assert_eq!(atpg.netlist(), netlist);
    totals
}

/// The pattern the generator found for `fault`, which has a test.
fn detected(netlist: &Netlist, atpg: &mut Atpg, fault: StuckAtFault) -> Pattern {
    let detecting = detecting_vectors(netlist, fault);
    assert_ne!(detecting, 0, "{fault:?} has no test");
    let Outcome::Detected(pattern) = atpg.generate(fault) else {
        panic!("{fault:?} has a test");
    };
    let found = 1 << vector(netlist, &pattern);
    assert_ne!(detecting & found, 0, "{fault:?}: {pattern:?}");
    assert!(replay_detects(netlist, fault, &pattern));
    pattern
}

#[test]
fn every_miter_is_satisfiable_exactly_when_its_fault_has_a_test() {
    let mut totals = Totals::default();
    for (name, netlist) in circuits() {
        let found = check_miter(name, &netlist);
        totals.sat += found.sat;
        totals.unsat += found.unsat;
    }
    // The circuits hold faults with and without a test.
    assert!(totals.sat > 0 && totals.unsat > 0);
    // The stuck value of each constant is the only one that cannot show:
    // its stem and its observation pin, for TIE0 at 0 and for TIE1 at 1.
    assert_eq!(check_miter("every gate", &every_gate()).unsat, 4);
    // A circuit observed nowhere has no test for anything.
    assert_eq!(
        check_miter("unobserved", &unobserved()),
        Totals {
            sat: 0,
            unsat: 10,
            fallbacks: 0
        }
    );
}

#[test]
fn the_fallback_classifies_every_fault_as_its_truth_table_does() {
    for (name, netlist) in circuits() {
        let redundant = redundant_faults(&netlist);
        for budget in [Limits::none(), nothing(), tight()] {
            let totals = check_atpg(name, &netlist, budget);
            assert_eq!(totals.unsat as u64, redundant, "{name}: {budget:?}");
        }
    }
}

#[test]
fn a_tiny_podem_budget_triggers_the_sat_fallback() {
    let netlist = masked_or();
    let fault = stem(&netlist, "n").stuck_at(false);
    // Only p = 0 and q = 1 shows n stuck at 0, since y is p' q: vector 010.
    assert_eq!(detecting_vectors(&netlist, fault), 1 << 2);
    // PODEM alone tries p = 1 first, which closes the path, and must
    // reverse it: the budget stops it there.
    assert_eq!(
        Podem::new(&netlist).limits(tight()).generate(fault),
        PodemOutcome::Unresolved(Unresolved::BacktrackLimit)
    );
    let mut atpg = Atpg::new(&netlist).podem_limits(tight());
    assert_eq!(
        atpg.generate(fault),
        Outcome::Detected(Pattern::new([O, I]))
    );
    assert_eq!(
        atpg.statistics(),
        Statistics {
            sat_fallbacks: 1,
            sat_detected: 1
        }
    );
    // The generator ran the same PODEM search first.
    let mut alone = Podem::new(&netlist).limits(tight());
    alone.generate(fault);
    assert_eq!(atpg.podem().statistics(), alone.statistics());
}

#[test]
fn a_planted_redundant_fault_is_proved_by_the_miter() {
    let netlist = consensus();
    let fault = stem(&netlist, "t3").stuck_at(false);
    assert_eq!(detecting_vectors(&netlist, fault), 0);
    // An unlimited PODEM exhausts its search without a test, and a tight
    // budget stops it earlier. Both end at the miter, which has no model.
    assert_eq!(
        Podem::new(&netlist).generate(fault),
        PodemOutcome::Unresolved(Unresolved::Exhausted)
    );
    for budget in [Limits::none(), tight()] {
        let mut atpg = Atpg::new(&netlist).podem_limits(budget);
        assert_eq!(atpg.generate(fault), Outcome::Redundant, "{budget:?}");
        assert_eq!(
            atpg.statistics(),
            Statistics {
                sat_fallbacks: 1,
                sat_detected: 0
            }
        );
    }
}

#[test]
fn a_spent_sat_budget_aborts_the_target_without_a_verdict() {
    let testable = masked_or();
    let testable_fault = stem(&testable, "n").stuck_at(false);
    let redundant = consensus();
    let redundant_fault = stem(&redundant, "t3").stuck_at(false);
    assert_ne!(detecting_vectors(&testable, testable_fault), 0);
    assert_eq!(detecting_vectors(&redundant, redundant_fault), 0);
    // With no propagation allowed, the fixed literals of either miter are
    // still waiting to be read, so the solver stops before any verdict.
    // An undetermined miter is no proof of redundancy.
    let frozen = Budget {
        propagations: Some(0),
        ..Budget::none()
    };
    for (netlist, fault) in [(&testable, testable_fault), (&redundant, redundant_fault)] {
        let mut atpg = Atpg::new(netlist).podem_limits(tight()).sat_limits(frozen);
        assert_eq!(
            atpg.generate(fault),
            Outcome::Aborted(Aborted::ResourceLimit(ResourceLimit::Propagations))
        );
        assert_eq!(
            atpg.statistics(),
            Statistics {
                sat_fallbacks: 1,
                sat_detected: 0
            }
        );
    }
    // The demand for a difference propagates back to the inputs of the
    // testable target, which needs no conflict. The proof of the redundant
    // one is a conflict at every turn, so with none allowed it is aborted.
    let no_conflicts = Budget {
        conflicts: Some(0),
        ..Budget::none()
    };
    let mut atpg = Atpg::new(&testable)
        .podem_limits(tight())
        .sat_limits(no_conflicts);
    assert_eq!(
        atpg.generate(testable_fault),
        Outcome::Detected(Pattern::new([O, I]))
    );
    let mut atpg = Atpg::new(&redundant)
        .podem_limits(tight())
        .sat_limits(no_conflicts);
    assert_eq!(
        atpg.generate(redundant_fault),
        Outcome::Aborted(Aborted::ResourceLimit(ResourceLimit::Conflicts))
    );
    // A budget that lets the solver finish resolves both targets.
    let mut atpg = Atpg::new(&testable)
        .podem_limits(tight())
        .sat_limits(generous());
    assert_eq!(
        atpg.generate(testable_fault),
        Outcome::Detected(Pattern::new([O, I]))
    );
    let mut atpg = Atpg::new(&redundant)
        .podem_limits(tight())
        .sat_limits(generous());
    assert_eq!(atpg.generate(redundant_fault), Outcome::Redundant);
}

#[test]
fn both_mux_select_values_and_the_constants_are_exercised() {
    let netlist = every_gate();
    assert_eq!(
        netlist.gate(driver_gate(&netlist, "g8")).kind(),
        GateKind::Mux
    );

    // The multiplexer is `c ? b : a`. To detect the select stuck at 0 the
    // good select must be 1 and the data must differ: vectors 101 and 110
    // read as c, b, a. Stuck at 1 needs the good select at 0: 001 and 010.
    let select = FaultSite::Pin(input_pin(&netlist, "g8", GateKind::MUX_SELECT));
    let mut atpg = Atpg::new(&netlist).podem_limits(nothing());
    for (stuck_at, select_value, vectors) in [(false, I, 0x60), (true, O, 0x06)] {
        let fault = select.stuck_at(stuck_at);
        assert_eq!(detecting_vectors(&netlist, fault), vectors);
        let pattern = detected(&netlist, &mut atpg, fault);
        assert_eq!(pattern.values()[2], select_value, "{fault:?}");
    }
    assert_eq!(atpg.statistics().sat_fallbacks, 2);

    // The stuck value of each constant is the only one that cannot show.
    // `shows_at` is the polarity that differs from the constant.
    for (index, shows_at) in [(9, true), (10, false)] {
        let name = format!("g{index}");
        let [output] = observations(&netlist, &name);
        let shown = stem(&netlist, &name).stuck_at(shows_at);
        let hidden = stem(&netlist, &name).stuck_at(!shows_at);
        assert_ne!(detecting_vectors(&netlist, shown), 0);
        assert_eq!(
            detecting_vectors(&netlist, hidden),
            0,
            "{name}: the stuck value of the constant"
        );
        assert_eq!(
            detecting_vectors(&netlist, FaultSite::Pin(output).stuck_at(!shows_at)),
            0
        );
        let miter = Miter::new(&netlist, shown);
        let SatOutcome::Sat(model) = solve(&miter, None) else {
            panic!("{shown:?} has a test");
        };
        let pattern = miter.pattern(&model);
        assert!(replay_detects(&netlist, shown, &pattern));
        assert_eq!(
            solve(&Miter::new(&netlist, hidden), None),
            SatOutcome::Unsat
        );
        // PODEM finds the showing fault with no input assigned, and that
        // pattern keeps its X values. The hidden one goes to the miter.
        let mut atpg = Atpg::new(&netlist).podem_limits(nothing());
        assert_eq!(
            atpg.generate(shown),
            Outcome::Detected(Pattern::new([X, X, X]))
        );
        assert_eq!(atpg.generate(hidden), Outcome::Redundant);
        assert_eq!(
            atpg.statistics(),
            Statistics {
                sat_fallbacks: 1,
                sat_detected: 0
            }
        );
    }
}

#[test]
fn a_branch_fault_differs_from_the_stem_fault_on_two_pins_of_one_gate() {
    let netlist = tied_xor();
    // The stem fault turns both reads to the stuck value, and a XOR of two
    // equal values is still 0: neither polarity can show.
    for stuck_at in [false, true] {
        let fault = stem(&netlist, "a").stuck_at(stuck_at);
        assert_eq!(detecting_vectors(&netlist, fault), 0);
        let mut atpg = Atpg::new(&netlist).podem_limits(nothing());
        assert_eq!(atpg.generate(fault), Outcome::Redundant, "{fault:?}");
    }
    // One branch alone breaks the equality, on either pin. The pin stuck
    // at 1 leaves 1 XOR a, which differs from 0 when a is 0; the pin stuck
    // at 0 leaves a, which differs when a is 1.
    for position in 0..2 {
        let pin = FaultSite::Pin(input_pin(&netlist, "y", position));
        let (high, low) = (pin.stuck_at(true), pin.stuck_at(false));
        assert_eq!(detecting_vectors(&netlist, high), 1 << 0);
        assert_eq!(detecting_vectors(&netlist, low), 1 << 1);
        let mut atpg = Atpg::new(&netlist).podem_limits(nothing());
        assert_eq!(
            atpg.generate(high),
            Outcome::Detected(Pattern::new([O])),
            "{high:?}"
        );
        assert_eq!(
            atpg.generate(low),
            Outcome::Detected(Pattern::new([I])),
            "{low:?}"
        );
    }
}

#[test]
fn a_stem_fault_reaches_every_fanout_branch() {
    let netlist = ripple_adder(1);
    // The half sum h0 = a0 XOR b0 fans out to the sum bit s0 = h0 XOR cin
    // and to the carry, through p0 = h0 cin. Vectors are numbered
    // cin + 2 a0 + 4 b0, and a mask holds bit v for vector v.
    //
    // The stem stuck at 1 differs whenever a0 = b0, because the sum bit
    // flips in every such vector: 000, 011, 100 and 111, bits 0, 1, 6 and 7.
    let stem_fault = stem(&netlist, "h0").stuck_at(true);
    assert_eq!(detecting_vectors(&netlist, stem_fault), 0xC3);
    // The branch into the sum bit sees exactly the same vectors.
    let sum_branch = FaultSite::Pin(input_pin(&netlist, "s0", 0)).stuck_at(true);
    assert_eq!(detecting_vectors(&netlist, sum_branch), 0xC3);
    // The branch into the carry changes c1 = a0 b0 + h0 cin only when
    // cin = 1 and a0 = b0 = 0, so that the forced 1 reaches the output and
    // the sum bit does not move: vector 100 alone, which is bit 1.
    let carry_branch = FaultSite::Pin(input_pin(&netlist, "p0", 0)).stuck_at(true);
    assert_eq!(detecting_vectors(&netlist, carry_branch), 0x02);
    let mut atpg = Atpg::new(&netlist).podem_limits(nothing());
    for fault in [stem_fault, sum_branch, carry_branch] {
        detected(&netlist, &mut atpg, fault);
    }
}

#[test]
fn a_fault_on_an_observation_pin_is_forced_at_that_pin_alone() {
    // s0 of the scan accumulator is read by a primary output and by scan
    // cell 0. It is a0 XOR q0, which is 1 for the vectors 01 and 10, and a
    // stuck-at-0 fault on its stem or on either observation pin shows
    // exactly then.
    let scan = scan_adder(1);
    let [primary, capture] = observations(&scan, "s0");
    assert!(matches!(scan.pin(primary).sink, Sink::PrimaryOutput(_)));
    assert!(matches!(
        scan.pin(capture).sink,
        Sink::PseudoPrimaryOutput(_)
    ));
    let mut atpg = Atpg::new(&scan).podem_limits(nothing());
    for site in [
        FaultSite::Stem(net(&scan, "s0")),
        FaultSite::Pin(primary),
        FaultSite::Pin(capture),
    ] {
        let fault = site.stuck_at(false);
        assert_eq!(detecting_vectors(&scan, fault), 0x06, "{fault:?}");
        detected(&scan, &mut atpg, fault);
    }

    // n of the shared-read circuit is read by a primary output and by the
    // gate y = n + c. n is 1 for a = b = 1, with either c: vectors 011 and
    // 111. It is 0 for the other six.
    let shared = shared_read();
    let [output] = observations(&shared, "n");
    let mut atpg = Atpg::new(&shared).podem_limits(nothing());
    for (stuck_at, vectors) in [(false, 0x88), (true, 0x77)] {
        let fault = FaultSite::Pin(output).stuck_at(stuck_at);
        assert_eq!(detecting_vectors(&shared, fault), vectors);
        detected(&shared, &mut atpg, fault);
    }
}

#[test]
fn a_fault_seen_only_at_a_scan_cell_is_found_by_the_miter() {
    let netlist = scan_counter();
    // d0 = q0 XOR en is read by cell 0 alone, so the fault shows only at
    // that pseudo-primary output. It is 1 when q0 and en differ: vectors
    // 001, 010, 101 and 110 with the inputs en, q0, q1.
    let [capture] = observations(&netlist, "d0");
    assert!(matches!(
        netlist.pin(capture).sink,
        Sink::PseudoPrimaryOutput(_)
    ));
    let fault = stem(&netlist, "d0").stuck_at(false);
    let good = truth_tables(&netlist, None);
    let faulty = truth_tables(&netlist, Some(fault));
    let differs: Vec<bool> = good.iter().zip(&faulty).map(|(g, f)| g != f).collect();
    assert_eq!(differs, [false, true, false], "carry, cell 0, cell 1");
    assert_eq!(detecting_vectors(&netlist, fault), 0x66);
    let mut atpg = Atpg::new(&netlist).podem_limits(nothing());
    detected(&netlist, &mut atpg, fault);
}

#[test]
fn an_output_the_target_cannot_reach_does_not_cost_the_solver_a_decision() {
    let (alone, beside) = (buffer(false), buffer(true));
    for (netlist, differing) in [(&alone, vec![true]), (&beside, vec![true, false])] {
        // y = BUF a stuck at 0 shows with a = 1 alone, and at y alone: the
        // fault cannot change z = NOT a.
        let fault = stem(netlist, "y").stuck_at(false);
        assert_eq!(detecting_vectors(netlist, fault), 1 << 1);
        let good = truth_tables(netlist, None);
        let faulty = truth_tables(netlist, Some(fault));
        let differs: Vec<bool> = good.iter().zip(&faulty).map(|(g, f)| g != f).collect();
        assert_eq!(differs, differing, "y, then z");
        // PODEM may assign nothing, so the target goes to the miter, where
        // the solver may decide nothing. The demand for a difference at y
        // propagates back to a = 1 whether or not z is observed.
        assert_eq!(
            Podem::new(netlist).limits(nothing()).generate(fault),
            PodemOutcome::Unresolved(Unresolved::DecisionLimit)
        );
        let mut atpg = Atpg::new(netlist)
            .podem_limits(nothing())
            .sat_limits(no_decisions());
        assert_eq!(
            atpg.generate(fault),
            Outcome::Detected(Pattern::new([I])),
            "{} observed outputs",
            differing.len()
        );
        assert_eq!(
            atpg.statistics(),
            Statistics {
                sat_fallbacks: 1,
                sat_detected: 1
            }
        );
        // The constant, a, y in each copy and the difference at y.
        let miter = Miter::new(netlist, fault);
        assert_eq!((miter.cnf().num_vars(), miter.cnf().num_clauses()), (5, 9));
    }
    // The observed z adds nothing to the formula of a fault on y.
    assert_eq!(
        Miter::new(&alone, stem(&alone, "y").stuck_at(false)).cnf(),
        Miter::new(&beside, stem(&beside, "y").stuck_at(false)).cnf()
    );
    for budget in [Limits::none(), nothing(), tight()] {
        let totals = check_atpg("buffer beside", &beside, budget);
        assert_eq!(totals.unsat as u64, redundant_faults(&beside), "{budget:?}");
    }
    check_miter("buffer beside", &beside);
}

#[test]
fn an_input_outside_the_cone_of_the_target_keeps_its_place_in_the_pattern() {
    let netlist = two_cones();
    assert_eq!(
        netlist.combinational_inputs(),
        [net(&netlist, "a"), net(&netlist, "b"), net(&netlist, "q")]
    );
    // y = BUF b stuck at 0 shows whenever b = 1: the vectors 010, 011, 110
    // and 111 read as q, b, a. d = a q stuck at 0 shows at the scan cell
    // whenever a = q = 1: 101 and 111. Each formula mentions the inputs of
    // its own piece alone, and each pattern still holds a, b and q in that
    // order, with 0 where the formula has no variable. With nothing to
    // decide about the other piece, propagation alone finds both tests.
    for (name, vectors, variables, pattern) in [
        ("y", 0xCC, [None, Some(Var(1)), None], [O, I, O]),
        ("d", 0xA0, [Some(Var(1)), None, Some(Var(2))], [I, O, I]),
    ] {
        let fault = stem(&netlist, name).stuck_at(false);
        assert_eq!(detecting_vectors(&netlist, fault), vectors, "{name}");
        assert_eq!(
            Miter::new(&netlist, fault).input_variables(),
            variables,
            "{name}"
        );
        assert_eq!(
            Podem::new(&netlist).limits(nothing()).generate(fault),
            PodemOutcome::Unresolved(Unresolved::DecisionLimit)
        );
        let mut atpg = Atpg::new(&netlist)
            .podem_limits(nothing())
            .sat_limits(no_decisions());
        assert_eq!(
            atpg.generate(fault),
            Outcome::Detected(Pattern::new(pattern)),
            "{name}"
        );
        assert!(replay_detects(&netlist, fault, &Pattern::new(pattern)));
    }
    // Every fault of the circuit, with the inputs free and then fixed to
    // each vector: an input the formula leaves out never changes the answer.
    let totals = check_miter("two cones", &netlist);
    assert!(totals.sat > 0);
    for budget in [Limits::none(), nothing(), tight()] {
        let totals = check_atpg("two cones", &netlist, budget);
        assert_eq!(
            totals.unsat as u64,
            redundant_faults(&netlist),
            "{budget:?}"
        );
    }
}

#[test]
fn a_podem_pattern_keeps_its_x_values() {
    for netlist in [ripple_adder(2), scan_counter(), every_gate()] {
        let mut podem = Podem::new(&netlist);
        let mut atpg = Atpg::new(&netlist);
        let (mut partial, mut fell_back) = (0, 0);
        for fault in raw_faults(&netlist) {
            match podem.generate(fault) {
                PodemOutcome::Detected(pattern) => {
                    assert_eq!(
                        atpg.generate(fault),
                        Outcome::Detected(pattern.clone()),
                        "{fault:?}"
                    );
                    partial += pattern.values().contains(&X) as usize;
                }
                PodemOutcome::Unresolved(_) => {
                    assert!(
                        matches!(atpg.generate(fault), Outcome::Redundant),
                        "{fault:?}"
                    );
                    fell_back += 1;
                }
            }
        }
        // Some PODEM patterns leave inputs unassigned, and every search
        // PODEM left unresolved went to the miter.
        assert!(partial > 0);
        assert_eq!(
            atpg.statistics(),
            Statistics {
                sat_fallbacks: fell_back as u64,
                sat_detected: 0
            }
        );
    }
    // A constant that shows needs no input, so the pattern is every X.
    let netlist = every_gate();
    let fault = stem(&netlist, "g10").stuck_at(false);
    assert_eq!(
        Atpg::new(&netlist).generate(fault),
        Outcome::Detected(Pattern::new([X, X, X]))
    );
}

#[test]
fn outcomes_do_not_depend_on_what_ran_before() {
    for netlist in [
        ripple_adder(2),
        scan_counter(),
        consensus(),
        masked_or(),
        tied_xor(),
    ] {
        let faults = raw_faults(&netlist);
        let mut forward = Atpg::new(&netlist).podem_limits(tight());
        let first: Vec<Outcome> = faults.iter().map(|&f| forward.generate(f)).collect();
        let again: Vec<Outcome> = faults.iter().map(|&f| forward.generate(f)).collect();
        assert_eq!(first, again);
        let mut backward = Atpg::new(&netlist).podem_limits(tight());
        let mut reversed: Vec<Outcome> =
            faults.iter().rev().map(|&f| backward.generate(f)).collect();
        reversed.reverse();
        assert_eq!(first, reversed);
    }
}

/// splitmix64: Guy L. Steele Jr., Doug Lea and Christine H. Flood, "Fast
/// splittable pseudorandom number generators", OOPSLA 2014. The mixing
/// step and its constants are public domain.
struct Rng(u64);

impl Rng {
    fn below(&mut self, n: usize) -> usize {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) % n as u64) as usize
    }
}

/// A random circuit of at most six combinational inputs: two to four
/// primary inputs, up to two scan cells, and gates that read nets driven
/// before them, sometimes the same net twice. A constant is drawn once for
/// every three draws of each other kind. Every net nothing else reads is
/// observed, so what has no test is masked by reconvergence, by a constant
/// or by a tied input.
fn random_circuit(seed: u64) -> Netlist {
    let mut rng = Rng(seed);
    let mut builder = NetlistBuilder::new();
    let mut driven: Vec<NetId> = (0..2 + rng.below(3))
        .map(|index| input(&mut builder, &format!("i{index}")))
        .collect();
    let cells: Vec<NetId> = (0..rng.below(3))
        .map(|index| builder.net(&format!("q{index}")))
        .collect();
    driven.extend(&cells);
    let mut read = Vec::new();
    for index in 0..8 + rng.below(12) {
        let kind = match rng.below(29) {
            0 => GateKind::Tie0,
            1 => GateKind::Tie1,
            other => GateKind::ALL[other % 9],
        };
        let arity = match kind.arity() {
            Arity::Exactly(count) => count,
            Arity::AtLeast(count) => count + rng.below(2),
        };
        let inputs: Vec<NetId> = (0..arity)
            .map(|_| driven[rng.below(driven.len())])
            .collect();
        read.extend(&inputs);
        driven.push(gate(&mut builder, &format!("g{index}"), kind, &inputs));
    }
    for &q in &cells {
        let d = driven[rng.below(driven.len())];
        read.push(d);
        builder.add_scan_cell(q, d);
    }
    let unread: Vec<NetId> = driven
        .iter()
        .copied()
        .filter(|net| !read.contains(net))
        .collect();
    observe(&mut builder, &unread);
    build(builder)
}

#[test]
fn random_circuits_agree_with_their_truth_tables() {
    let mut totals = Totals::default();
    let (mut kinds, mut cells, mut shown) = (Vec::new(), 0, 0);
    for seed in 0..60 {
        let netlist = random_circuit(seed);
        let name = format!("seed {seed}");
        for fault in raw_faults(&netlist) {
            let detecting = detecting_vectors(&netlist, fault);
            let miter = Miter::new(&netlist, fault);
            match solve(&miter, None) {
                SatOutcome::Sat(model) => {
                    let pattern = miter.pattern(&model);
                    assert_ne!(
                        detecting & 1 << vector(&netlist, &pattern),
                        0,
                        "{name}: {fault:?}"
                    );
                    assert!(replay_detects(&netlist, fault, &pattern));
                    totals.sat += 1;
                }
                SatOutcome::Unsat => {
                    assert_eq!(detecting, 0, "{name}: {fault:?}");
                    totals.unsat += 1;
                }
                SatOutcome::Unknown(_) => unreachable!("no limit"),
            }
        }
        // A tight PODEM budget sends many of them to the miter.
        let found = check_atpg(&name, &netlist, tight());
        totals.fallbacks += found.fallbacks;
        shown += found.sat + found.unsat;
        cells += netlist.num_scan_cells();
        kinds.extend(netlist.gates().map(|gate| netlist.gate(gate).kind()));
    }
    // The circuits reach every primitive and scan cells, and hold faults
    // with and without a test.
    kinds.sort_unstable();
    kinds.dedup();
    assert_eq!(kinds, GateKind::ALL);
    assert!(cells > 0);
    assert!(totals.sat > 0 && totals.unsat > 0);
    assert!(totals.fallbacks > 0 && shown > 0);
}

#[test]
fn an_aborted_target_reads_as_what_stopped_it() {
    let text = |why: Aborted| why.to_string();
    assert_eq!(
        text(Aborted::ResourceLimit(ResourceLimit::Decisions)),
        "sat decisions limit reached"
    );
    assert_eq!(
        text(Aborted::UnverifiedModel),
        "sat model not confirmed by fault simulation"
    );
}

#[test]
#[should_panic(expected = "site outside the fault universe")]
fn a_stem_outside_the_netlist_is_refused_by_the_miter() {
    let netlist = masked_or();
    let beyond = NetId(netlist.num_nets() as u32);
    Miter::new(&netlist, FaultSite::Stem(beyond).stuck_at(false));
}

#[test]
#[should_panic(expected = "site outside the fault universe")]
fn a_pin_outside_the_netlist_is_refused_by_the_generator() {
    let netlist = masked_or();
    let beyond = PinId(netlist.num_pins() as u32);
    Atpg::new(&netlist).generate(FaultSite::Pin(beyond).stuck_at(true));
}
