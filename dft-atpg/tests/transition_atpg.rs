//! Launch-on-capture transition test generation against an exhaustive
//! search over every scan state and primary input vector.
//!
//! The search is `common/two_frame.rs`: scalar, two-valued, and built from
//! the gate definitions alone. It calls no generator and nothing from
//! `dft_atpg::sim`. Provenance: original construction.

mod common;
#[path = "common/two_frame.rs"]
mod two_frame;

use common::{build, gate, input, observe};
use dft_atpg::atpg::{
    Aborted, Fill, TransitionAtpg, TransitionFlow, TransitionOutcome, TransitionStatus,
    TransitionTestSet, TwoFrame,
};
use dft_atpg::fault::{
    transition_faults, CollapsedTransitionFaults, FaultSite, GateKind, Netlist, TransitionFault,
};
use dft_atpg::podem::{self, Podem};
use dft_atpg::sat::{self, Miter, Solver};
use dft_atpg::sim::{Pattern, TransitionSimulator, Tri};
use two_frame::{detects, frames};

/// A two-cell ring behind a gate: `d0 = a OR q1`, `d1 = NOT q0`,
/// `y = q0 AND b`, and `z = a XOR b`, which depends on no cell.
fn ring() -> Netlist {
    let mut builder = dft_atpg::fault::NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let q0 = builder.net("q0");
    let q1 = builder.net("q1");
    let d0 = gate(&mut builder, "d0", GateKind::Or, &[a, q1]);
    let d1 = gate(&mut builder, "d1", GateKind::Not, &[q0]);
    let y = gate(&mut builder, "y", GateKind::And, &[q0, b]);
    let z = gate(&mut builder, "z", GateKind::Xor, &[a, b]);
    builder.add_scan_cell(q0, d0);
    builder.add_scan_cell(q1, d1);
    // `d0` is read by a cell and by a primary output, so two observation
    // pins read one net.
    observe(&mut builder, &[y, z, d0]);
    build(builder)
}

fn circuits() -> Vec<(String, Netlist)> {
    let mut circuits = vec![
        ("ring".to_owned(), ring()),
        ("scan counter".to_owned(), common::scan_counter()),
        ("scan adder of 2 bits".to_owned(), common::scan_adder(2)),
        ("scan adder of 3 bits".to_owned(), common::scan_adder(3)),
    ];
    circuits.extend((0..40u64).filter_map(|seed| {
        let netlist = common::random_circuit(seed);
        (netlist.num_scan_cells() > 0).then(|| (format!("random circuit {seed}"), netlist))
    }));
    circuits
}

/// Every 0/1 completion of `pattern`.
fn completions(pattern: &Pattern) -> Vec<Vec<bool>> {
    let mut all = vec![Vec::new()];
    for &value in pattern.values() {
        let choices: &[bool] = match value {
            Tri::Zero => &[false],
            Tri::One => &[true],
            Tri::Unknown => &[false, true],
        };
        all = all
            .iter()
            .flat_map(|prefix| {
                choices.iter().map(|&bit| {
                    let mut bits = prefix.clone();
                    bits.push(bit);
                    bits
                })
            })
            .collect();
    }
    all
}

/// Whether every completion of `pattern` detects `fault`, by the oracle.
fn oracle_confirms(netlist: &Netlist, fault: TransitionFault, pattern: &Pattern) -> bool {
    completions(pattern)
        .iter()
        .all(|bits| detects(netlist, &frames(netlist, bits), fault))
}

/// Whether any scan state and input vector detects `fault`.
fn testable(netlist: &Netlist, fault: TransitionFault) -> bool {
    let count = netlist.combinational_inputs().len();
    assert!(count <= 10, "an exhaustive search stays small");
    (0..1usize << count).any(|vector| {
        let bits: Vec<bool> = (0..count).map(|bit| vector >> bit & 1 == 1).collect();
        detects(netlist, &frames(netlist, &bits), fault)
    })
}

fn simulator_detects(netlist: &Netlist, fault: TransitionFault, pattern: &Pattern) -> bool {
    let mut simulator = TransitionSimulator::with_faults(netlist, [fault]);
    simulator.simulate(std::slice::from_ref(pattern)).unwrap();
    simulator.detected(fault)
}

#[test]
fn every_verdict_matches_the_exhaustive_search_and_every_pattern_is_confirmed() {
    let (mut detected, mut untestable) = (0, 0);
    let circuits = circuits();
    assert!(circuits.len() >= 8);
    for (name, netlist) in &circuits {
        // The default generator, and one whose PODEM may assign nothing, so
        // that the miter answers for every target that needs an input.
        for limits in [podem::Limits::none(), common::nothing()] {
            let mut atpg = TransitionAtpg::new(netlist).podem_limits(limits);
            for fault in transition_faults(netlist) {
                let expected = testable(netlist, fault);
                match atpg.generate(fault) {
                    TransitionOutcome::Detected(pattern) => {
                        assert!(expected, "{name}: {fault:?} has no test");
                        assert!(
                            simulator_detects(netlist, fault, &pattern),
                            "{name}: {fault:?}"
                        );
                        assert!(
                            oracle_confirms(netlist, fault, &pattern),
                            "{name}: {fault:?}"
                        );
                        detected += 1;
                    }
                    TransitionOutcome::Untestable => {
                        assert!(!expected, "{name}: {fault:?} has a test");
                        untestable += 1;
                    }
                    TransitionOutcome::Aborted(why) => panic!("{name}: {fault:?}: {why}"),
                }
            }
        }
    }
    assert!(detected > 0 && untestable > 0);
}

#[test]
fn podem_and_the_sat_path_never_disagree() {
    let (mut found, mut refuted) = (0, 0);
    for (name, netlist) in &circuits() {
        for fault in transition_faults(netlist) {
            let problem = TwoFrame::new(netlist, fault);
            let podem = Podem::new(problem.netlist()).generate(problem.fault());
            let miter = Miter::new(problem.netlist(), problem.fault());
            let answer = Solver::new(miter.cnf().clone()).solve();
            match answer {
                sat::Outcome::Sat(model) => {
                    let pattern = miter.pattern(&model);
                    assert!(
                        oracle_confirms(netlist, fault, &pattern),
                        "{name}: {fault:?}"
                    );
                }
                sat::Outcome::Unsat => {
                    assert!(
                        matches!(podem, podem::Outcome::Unresolved(_)),
                        "{name}: {fault:?}: PODEM tests what SAT refutes"
                    );
                    refuted += 1;
                }
                sat::Outcome::Unknown(limit) => panic!("{name}: {fault:?}: {limit}"),
            }
            if let podem::Outcome::Detected(pattern) = podem {
                assert!(
                    oracle_confirms(netlist, fault, &pattern),
                    "{name}: {fault:?}"
                );
                found += 1;
            }
        }
    }
    assert!(found > 0 && refuted > 0);
}

#[test]
fn a_site_that_depends_only_on_primary_inputs_is_untestable() {
    let netlist = ring();
    let z = common::net(&netlist, "z");
    let mut atpg = TransitionAtpg::new(&netlist);
    let mut sites = vec![
        FaultSite::Stem(z),
        FaultSite::Stem(common::net(&netlist, "a")),
    ];
    sites.extend(netlist.fanout(z).iter().map(|&pin| FaultSite::Pin(pin)));
    for site in sites {
        for fault in [site.slow_to_rise(), site.slow_to_fall()] {
            assert_eq!(
                atpg.generate(fault),
                TransitionOutcome::Untestable,
                "{fault:?}"
            );
        }
    }
}

#[test]
fn a_budget_that_runs_out_aborts_and_proves_nothing() {
    let netlist = common::scan_adder(3);
    let none = sat::Limits {
        conflicts: Some(0),
        decisions: Some(0),
        propagations: Some(0),
    };
    let mut atpg = TransitionAtpg::new(&netlist)
        .podem_limits(common::nothing())
        .sat_limits(none);
    for fault in transition_faults(&netlist) {
        assert!(
            matches!(
                atpg.generate(fault),
                TransitionOutcome::Aborted(Aborted::ResourceLimit(_))
            ),
            "{fault:?}"
        );
    }
    let collapsed = TransitionFlow::new(&netlist)
        .podem_limits(common::nothing())
        .sat_limits(none)
        .run();
    let summary = collapsed.summary();
    assert_eq!(summary.aborted, summary.total_faults);
    assert_eq!((summary.detected, summary.untestable), (0, 0));
    // Nothing is ever detected, so every target is asked about: every
    // class once, where the uncollapsed flow asks about every fault.
    assert_eq!(collapsed.counters().targets, summary.collapsed_faults);
    let plain = TransitionFlow::new(&netlist)
        .podem_limits(common::nothing())
        .sat_limits(none)
        .collapse(false)
        .run();
    assert_eq!(plain.summary(), summary);
    assert_eq!(plain.counters().targets, summary.total_faults);
    assert!(collapsed.counters().targets < plain.counters().targets);
}

fn check_test_set(name: &str, netlist: &Netlist, test_set: &TransitionTestSet) {
    let faults: Vec<TransitionFault> = transition_faults(netlist).collect();
    assert_eq!(test_set.faults(), faults);
    let classes = CollapsedTransitionFaults::new(netlist);
    assert_eq!(test_set.classes(), &classes);
    let position = |fault: TransitionFault| {
        faults
            .iter()
            .position(|&other| other == fault)
            .expect("a fault of the universe")
    };
    // An uncollapsed simulation of the same final patterns: the statuses
    // are the coverage of every fault expanded through the classes.
    let mut simulator = TransitionSimulator::new(netlist);
    simulator.simulate(test_set.patterns()).unwrap();
    let mut detected = 0;
    for (&fault, &status) in faults.iter().zip(test_set.statuses()) {
        let expected = if testable(netlist, fault) {
            TransitionStatus::Detected
        } else {
            TransitionStatus::Untestable
        };
        assert_eq!(status, expected, "{name}: {fault:?}");
        assert_eq!(
            simulator.detected(fault),
            status == TransitionStatus::Detected,
            "{name}: {fault:?}"
        );
        // Every member of a class has the status of its representative.
        assert_eq!(
            status,
            test_set.statuses()[position(classes.mapping(fault).representative)],
            "{name}: {fault:?}"
        );
        detected += usize::from(status == TransitionStatus::Detected);
    }
    assert!(test_set
        .patterns()
        .iter()
        .all(|pattern| !pattern.values().contains(&Tri::Unknown)));
    let summary = test_set.summary();
    assert_eq!(
        summary.detected + summary.untestable + summary.aborted,
        summary.total_faults
    );
    assert_eq!(summary.total_faults, faults.len());
    assert_eq!(summary.collapsed_faults, classes.collapsed_count());
    assert_eq!(summary.detected, detected);
    assert_eq!(summary.pattern_count, test_set.patterns().len());
}

#[test]
fn a_collapsed_run_targets_classes_and_reaches_the_uncollapsed_verdicts() {
    let mut fewer = false;
    for (name, netlist) in &circuits() {
        let classes = CollapsedTransitionFaults::new(netlist);
        let collapsed = TransitionFlow::new(netlist).run();
        let plain = TransitionFlow::new(netlist).collapse(false).run();
        check_test_set(name, netlist, &collapsed);
        check_test_set(name, netlist, &plain);
        assert_eq!(collapsed.statuses(), plain.statuses(), "{name}");
        assert_eq!(collapsed.classes(), plain.classes(), "{name}");
        // Same verdict on every fault, then; the patterns that reach it
        // need not be the same, since each run generates the test of a
        // class for another member.
        let (a, b) = (collapsed.summary(), plain.summary());
        assert_eq!(
            (
                a.total_faults,
                a.collapsed_faults,
                a.detected,
                a.untestable,
                a.aborted
            ),
            (
                b.total_faults,
                b.collapsed_faults,
                b.detected,
                b.untestable,
                b.aborted
            ),
            "{name}"
        );
        // One target per class at most, against one per fault at most.
        assert!(
            collapsed.counters().targets <= classes.collapsed_count(),
            "{name}"
        );
        assert!(
            plain.counters().targets <= plain.summary().total_faults
                && collapsed.counters().targets <= plain.counters().targets,
            "{name}"
        );
        fewer |= collapsed.counters().targets < plain.counters().targets;
    }
    assert!(fewer, "collapsing saves a target somewhere");
}

#[test]
fn compaction_loses_no_detected_fault_and_two_runs_are_identical() {
    let mut fewer = false;
    for (name, netlist) in &circuits() {
        for fill in [Fill::Zero, Fill::DEFAULT] {
            let compacted = TransitionFlow::new(netlist).fill(fill).run();
            let plain = TransitionFlow::new(netlist)
                .fill(fill)
                .compaction(false)
                .run();
            check_test_set(name, netlist, &compacted);
            check_test_set(name, netlist, &plain);
            assert_eq!(compacted.statuses(), plain.statuses(), "{name}");
            fewer |= compacted.patterns().len() < plain.patterns().len();

            let again = TransitionFlow::new(netlist).fill(fill).run();
            assert_eq!(compacted, again, "{name}");
            assert_eq!(
                compacted.coverage_json().as_bytes(),
                again.coverage_json().as_bytes(),
                "{name}"
            );
        }
    }
    assert!(fewer, "compaction removes a pattern somewhere");
}

#[test]
fn the_report_says_what_untestable_means() {
    let ring = ring();
    let classes = CollapsedTransitionFaults::new(&ring);
    let test_set = TransitionFlow::new(&ring).run();
    let summary = test_set.summary();
    assert!(summary.untestable > 0);
    assert!(classes.collapsed_count() < classes.raw_count());
    assert_eq!(
        test_set.coverage_json(),
        format!(
            "{{\n  \"schema\": \"dft-atpg/transition-coverage/2\",\n  \
             \"launch_scheme\": \"launch-on-capture\",\n  \
             \"primary_inputs\": \"held\",\n  \
             \"total_faults\": {},\n  \"collapsed_faults\": {},\n  \
             \"detected\": {},\n  \"untestable\": {},\n  \
             \"aborted\": 0,\n  \"fault_coverage_pct\": {:.4},\n  \
             \"test_efficiency_pct\": 100.0000,\n  \"pattern_count\": {}\n}}\n",
            summary.total_faults,
            summary.collapsed_faults,
            summary.detected,
            summary.untestable,
            summary.fault_coverage_pct(),
            summary.pattern_count,
        )
    );
    // The report counts every fault: the percentages are over the full
    // universe, and every member of a class shares its status.
    assert_eq!(summary.total_faults, classes.raw_count());
    assert_eq!(summary.collapsed_faults, classes.collapsed_count());
    assert_eq!(
        summary.fault_coverage_pct(),
        100.0 * summary.detected as f64 / summary.total_faults as f64
    );
}
