//! Launch-on-shift transition test generation against an exhaustive
//! search over every load, primary input vector and pushed-out bit.
//!
//! The search is the shift-register oracle of `common/shift.rs`, over the
//! brute-force two-frame evaluator of `common/two_frame.rs`: scalar,
//! two-valued, and built from the gate definitions alone. It calls no
//! generator and nothing from `dft_atpg::sim`. Provenance: original
//! construction.

mod common;
#[path = "common/shift.rs"]
mod shift;

use common::nothing;
use dft_atpg::atpg::{
    Aborted, ShiftAtpg, ShiftOutcome, ShiftTwoFrame, Statistics, TransitionAtpg, TransitionOutcome,
};
use dft_atpg::fault::{transition_faults, FaultSite, Netlist, TransitionFault};
use dft_atpg::podem::{self, Podem};
use dft_atpg::sat::{self, Miter, Solver};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{LaunchOnShiftError, LaunchOnShiftSimulator, Pattern, ShiftPattern, Tri};
use shift::{
    and_cells, bits, build, chains, counter, detects, hold, input, shifted, sieve, stitch, weave,
};

/// The designs with the chain counts their faults are generated under.
/// Two flip-flops in 1 or 2 chains, three in 1 to 3, four in 1 or 3 and
/// five in 1 to 3 give chains of unequal length.
fn designs() -> Vec<(Design, Vec<usize>)> {
    vec![
        (hold(("first", "second")), vec![1, 2]),
        (and_cells(("a", "b")), vec![1, 2]),
        (sieve(), vec![1, 2, 3]),
        (counter(), vec![1, 3]),
        (weave(), vec![1, 2, 3]),
    ]
}

/// The test a pattern of the two-frame netlist is: the load, `inputs`
/// values, then the pushed-out bits.
fn split(inputs: usize, pattern: &Pattern) -> ShiftPattern {
    let (load, pushed) = pattern.values().split_at(inputs);
    ShiftPattern::new(Pattern::new(load.to_vec())).with_pushed_out(pushed.to_vec())
}

/// Every 0/1 completion of a test: the load with the primary inputs, and
/// the pushed-out bits.
fn completions(test: &ShiftPattern) -> Vec<(Vec<bool>, Vec<bool>)> {
    let inputs = test.pattern().values().len();
    let digits: Vec<Tri> = test
        .pattern()
        .values()
        .iter()
        .chain(test.pushed_out())
        .copied()
        .collect();
    let unknown: Vec<usize> = (0..digits.len())
        .filter(|&digit| digits[digit] == Tri::Unknown)
        .collect();
    (0..1usize << unknown.len())
        .map(|choice| {
            let mut full: Vec<bool> = digits.iter().map(|&digit| digit == Tri::One).collect();
            for (bit, &position) in unknown.iter().enumerate() {
                full[position] = choice >> bit & 1 == 1;
            }
            (full[..inputs].to_vec(), full[inputs..].to_vec())
        })
        .collect()
}

/// Whether every completion of `test` detects `fault` under the chain
/// order `order`, by the oracle.
fn confirms(
    netlist: &Netlist,
    order: &[Vec<usize>],
    fault: TransitionFault,
    test: &ShiftPattern,
) -> bool {
    completions(test).into_iter().all(|(loaded, pushed)| {
        let (first, second) = shifted(netlist, order, &loaded, &pushed);
        detects(netlist, &first, &second, fault)
    })
}

/// Whether any load, primary input vector and pushed-out bits detect
/// `fault` under the chain order `order`.
fn testable(netlist: &Netlist, order: &[Vec<usize>], fault: TransitionFault) -> bool {
    let inputs = netlist.combinational_inputs().len();
    let count = order.len();
    assert!(inputs + count <= 12, "an exhaustive search stays small");
    (0..1usize << (inputs + count)).any(|word| {
        let (first, second) = shifted(
            netlist,
            order,
            &bits(word, inputs),
            &bits(word >> inputs, count),
        );
        detects(netlist, &first, &second, fault)
    })
}

/// Replays `test` alone, X values intact, on a fresh simulator that holds
/// the target alone.
fn simulator_detects(
    design: &Design,
    stitched: &Stitched,
    fault: TransitionFault,
    test: &ShiftPattern,
) -> bool {
    let mut simulator = LaunchOnShiftSimulator::with_faults(design, stitched, [fault]).unwrap();
    simulator.simulate(std::slice::from_ref(test)).unwrap();
    simulator.detected(fault)
}

#[test]
fn every_verdict_matches_the_exhaustive_search_and_every_pattern_is_confirmed() {
    let (mut detected, mut untestable) = (0, 0);
    for (design, counts) in &designs() {
        let netlist = design.netlist();
        for &count in counts {
            let stitched = stitch(design, count);
            let order = chains(design, &stitched);
            // The default generator, and one whose PODEM may assign
            // nothing, so that the miter answers for every target that
            // needs an input.
            for limits in [podem::Limits::none(), nothing()] {
                let mut atpg = ShiftAtpg::new(design, &stitched)
                    .unwrap()
                    .podem_limits(limits);
                assert_eq!(atpg.netlist(), netlist);
                assert_eq!(atpg.chains(), count);
                for fault in transition_faults(netlist) {
                    let expected = testable(netlist, &order, fault);
                    match atpg.generate(fault) {
                        ShiftOutcome::Detected(test) => {
                            assert!(
                                expected,
                                "{} in {count} chains: {fault:?} has no test",
                                design.module()
                            );
                            assert!(
                                simulator_detects(design, &stitched, fault, &test),
                                "{} in {count} chains: {fault:?}",
                                design.module()
                            );
                            assert!(
                                confirms(netlist, &order, fault, &test),
                                "{} in {count} chains: {fault:?}: {test:?}",
                                design.module()
                            );
                            assert_eq!(
                                test.pattern().values().len(),
                                netlist.combinational_inputs().len()
                            );
                            assert_eq!(test.pushed_out().len(), count);
                            detected += 1;
                        }
                        ShiftOutcome::Untestable => {
                            assert!(
                                !expected,
                                "{} in {count} chains: {fault:?} has a test",
                                design.module()
                            );
                            untestable += 1;
                        }
                        ShiftOutcome::Aborted(why) => {
                            panic!("{} in {count} chains: {fault:?}: {why}", design.module())
                        }
                    }
                }
            }
        }
    }
    assert!(detected > 0 && untestable > 0);
}

#[test]
fn podem_and_the_sat_path_never_disagree() {
    let (mut found, mut refuted) = (0, 0);
    for (design, counts) in &designs() {
        let netlist = design.netlist();
        let inputs = netlist.combinational_inputs().len();
        for &count in counts {
            let stitched = stitch(design, count);
            let order = chains(design, &stitched);
            for fault in transition_faults(netlist) {
                let problem = ShiftTwoFrame::new(design, &stitched, fault).unwrap();
                assert_eq!(
                    problem.netlist().combinational_inputs().len(),
                    inputs + count
                );
                let podem = Podem::new(problem.netlist()).generate(problem.fault());
                let miter = Miter::new(problem.netlist(), problem.fault());
                let answer = Solver::new(miter.cnf().clone()).solve();
                match answer {
                    sat::Outcome::Sat(model) => {
                        let test = split(inputs, &miter.pattern(&model));
                        assert!(
                            confirms(netlist, &order, fault, &test),
                            "{} in {count} chains: {fault:?}",
                            design.module()
                        );
                    }
                    sat::Outcome::Unsat => {
                        assert!(
                            matches!(podem, podem::Outcome::Unresolved(_)),
                            "{} in {count} chains: {fault:?}: PODEM tests what SAT refutes",
                            design.module()
                        );
                        refuted += 1;
                    }
                    sat::Outcome::Unknown(limit) => {
                        panic!("{}: {fault:?}: {limit}", design.module())
                    }
                }
                if let podem::Outcome::Detected(pattern) = podem {
                    let test = split(inputs, &pattern);
                    assert!(
                        confirms(netlist, &order, fault, &test),
                        "{} in {count} chains: {fault:?}",
                        design.module()
                    );
                    found += 1;
                }
            }
        }
    }
    assert!(found > 0 && refuted > 0);
}

/// `y = qa en`, slow to rise. Under launch on capture both flip-flops
/// hold, so frame 2 equals frame 1 and `y` cannot change. Under launch on
/// shift the chain is `first` then `second`: loading `qa` = 1, `qb` = 0
/// with `en` = 1 leaves frame 1 with `qa` = 0, the bit now in `second`.
/// So `y` is 0, then 1, and it is observed. The inputs are `clk`, `en`,
/// `qa`, `qb`.
#[test]
fn launch_on_shift_detects_a_fault_no_launch_on_capture_pattern_does() {
    let design = hold(("first", "second"));
    let netlist = design.netlist();
    let stitched = stitch(&design, 1);
    let fault = FaultSite::Stem(netlist.net_id("y").unwrap()).slow_to_rise();

    let mut capture = TransitionAtpg::new(netlist);
    assert_eq!(capture.generate(fault), TransitionOutcome::Untestable);

    let mut shift = ShiftAtpg::new(&design, &stitched).unwrap();
    let ShiftOutcome::Detected(test) = shift.generate(fault) else {
        panic!("a shift launches the rise");
    };
    // `clk` and the bit pushed out of the chain are not assigned.
    assert_eq!(
        test.pattern().values(),
        [Tri::Unknown, Tri::One, Tri::One, Tri::Zero]
    );
    assert_eq!(test.pushed_out(), [Tri::Unknown]);
    assert!(simulator_detects(&design, &stitched, fault, &test));
    assert!(confirms(netlist, &chains(&design, &stitched), fault, &test));
}

/// `y = qa qb`, with the gate alone reading `qa`, and `qa` slow to rise:
/// the test needs `qa` at 0 in frame 1, and `qa` and `qb` at 1 in frame 2.
/// With one chain, `a` then `b`, frame 1 holds at `qa` the bit loaded into
/// `b`, so `qa` at 0 forces `qb` at 0 and `y` never shows `qa` stuck at 0.
/// With two chains, frame 1 holds at `qa` the bit pushed out of its own
/// chain, which is free. The inputs are `clk`, `i`, `qa`, `qb`.
#[test]
fn the_chain_order_changes_a_verdict() {
    let design = and_cells(("a", "b"));
    let netlist = design.netlist();
    let fault = FaultSite::Stem(netlist.net_id("qa").unwrap()).slow_to_rise();

    let one = stitch(&design, 1);
    assert!(!testable(netlist, &chains(&design, &one), fault));
    let mut atpg = ShiftAtpg::new(&design, &one).unwrap();
    assert_eq!(atpg.generate(fault), ShiftOutcome::Untestable);

    let two = stitch(&design, 2);
    let order = chains(&design, &two);
    assert!(testable(netlist, &order, fault));
    let mut atpg = ShiftAtpg::new(&design, &two).unwrap();
    let ShiftOutcome::Detected(test) = atpg.generate(fault) else {
        panic!("two chains free the launch");
    };
    // Chain 0 is `a` alone: its pushed-out bit is `qa` in frame 1.
    assert_eq!(
        test.pattern().values(),
        [Tri::Unknown, Tri::Unknown, Tri::One, Tri::One]
    );
    assert_eq!(test.pushed_out(), [Tri::Zero, Tri::Unknown]);
    assert!(simulator_detects(&design, &two, fault, &test));
    assert!(confirms(netlist, &order, fault, &test));
}

/// The primary inputs are held over both frames, so a site that depends
/// on no scan cell cannot change between them, whatever the chain order.
#[test]
fn a_site_that_depends_only_on_primary_inputs_is_untestable() {
    let design = hold(("first", "second"));
    let netlist = design.netlist();
    let en = netlist.net_id("en").unwrap();
    let mut sites = vec![FaultSite::Stem(en)];
    sites.extend(netlist.fanout(en).iter().map(|&pin| FaultSite::Pin(pin)));
    for count in [1, 2] {
        let stitched = stitch(&design, count);
        let order = chains(&design, &stitched);
        let mut atpg = ShiftAtpg::new(&design, &stitched).unwrap();
        for site in sites.clone() {
            for fault in [site.slow_to_rise(), site.slow_to_fall()] {
                assert!(!testable(netlist, &order, fault));
                assert_eq!(
                    atpg.generate(fault),
                    ShiftOutcome::Untestable,
                    "in {count} chains: {fault:?}"
                );
            }
        }
    }
}

#[test]
fn a_budget_that_runs_out_aborts_and_proves_nothing() {
    let design = sieve();
    let netlist = design.netlist();
    let stitched = stitch(&design, 2);
    let none = sat::Limits {
        conflicts: Some(0),
        decisions: Some(0),
        propagations: Some(0),
    };
    let mut atpg = ShiftAtpg::new(&design, &stitched)
        .unwrap()
        .podem_limits(nothing())
        .sat_limits(none);
    let (mut aborted, mut refuted) = (0, 0);
    for fault in transition_faults(netlist) {
        // A site nothing reads, the clock, reaches no observation pin: its
        // miter is empty, which needs no search to refute.
        let unread = match fault.site {
            FaultSite::Stem(net) => netlist.fanout(net).is_empty(),
            FaultSite::Pin(_) => false,
        };
        let outcome = atpg.generate(fault);
        if unread {
            assert_eq!(outcome, ShiftOutcome::Untestable, "{fault:?}");
            refuted += 1;
        } else {
            assert!(
                matches!(outcome, ShiftOutcome::Aborted(Aborted::ResourceLimit(_))),
                "{fault:?}"
            );
            aborted += 1;
        }
    }
    assert!(aborted > 0 && refuted > 0);
    // Every target went to the miter, which found no test.
    assert_eq!(
        atpg.statistics(),
        Statistics {
            sat_fallbacks: (aborted + refuted) as u64,
            sat_detected: 0,
        }
    );
}

#[test]
fn the_problem_has_one_free_input_per_chain_and_no_scan_cell() {
    for (design, counts) in &designs() {
        let fault = transition_faults(design.netlist()).next().unwrap();
        for &count in counts {
            let problem = ShiftTwoFrame::new(design, &stitch(design, count), fault).unwrap();
            let netlist = problem.netlist();
            assert_eq!(netlist.num_scan_cells(), 0);
            assert_eq!(
                netlist.combinational_inputs().len(),
                design.netlist().combinational_inputs().len() + count
            );
            assert_eq!(
                netlist.combinational_outputs().len(),
                design.netlist().combinational_outputs().len()
            );
        }
    }
}

#[test]
fn the_generator_refuses_what_the_simulator_refuses() {
    let small = hold(("first", "second"));
    let large = sieve();
    let fault = FaultSite::Stem(small.netlist().net_id("y").unwrap()).slow_to_rise();
    let refused = |design: &Design, stitched: &Stitched| {
        let error = LaunchOnShiftSimulator::new(design, stitched)
            .err()
            .expect("the chain map does not fit");
        assert_eq!(ShiftAtpg::new(design, stitched).err(), Some(error.clone()));
        assert_eq!(
            ShiftTwoFrame::new(design, stitched, fault).err(),
            Some(error)
        );
    };

    // The chains hold `alpha`, `mid` and `zeta`; `alpha` comes first.
    refused(&small, &stitch(&large, 1));

    // Chains that cover only one of the two flip-flops.
    let mut builder = DesignBuilder::new("one");
    let clk = input(&mut builder, "clk");
    let q = builder.net("q");
    builder.add_flip_flop("second", q, q, Clock::rising(clk), Reset::None);
    builder.add_primary_output(q);
    refused(&small, &stitch(&build(builder), 1));

    // A flip-flop with a reset.
    let mut builder = DesignBuilder::new("reset");
    let clk = input(&mut builder, "clk");
    let rst = input(&mut builder, "rst");
    let q = builder.net("q");
    let reset = Reset::Synchronous {
        net: rst,
        value: false,
    };
    builder.add_flip_flop("flag", q, q, Clock::rising(clk), reset);
    builder.add_primary_output(q);
    let design = build(builder);
    assert_eq!(
        ShiftAtpg::new(&design, &stitch(&design, 1)).err(),
        Some(LaunchOnShiftError::Reset {
            flip_flop: "flag".into()
        })
    );
}
