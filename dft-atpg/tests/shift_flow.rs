//! The netlist-wide launch-on-shift flow against an exhaustive search over
//! every load, primary input vector and pushed-out bit.
//!
//! The search is the shift-register oracle of `common/shift.rs`, which
//! calls no generator and nothing from `dft_atpg::sim`. Provenance:
//! original construction.

mod common;
#[path = "common/shift.rs"]
mod shift;

use dft_atpg::atpg::{
    compact_shifts, CompactShiftsError, Fill, ShiftFlow, ShiftTestSet, SlackTable, SlackWeighting,
    TransitionFlow, TransitionStatus,
};
use dft_atpg::fault::{transition_faults, CollapsedTransitionFaults, Netlist, TransitionFault};
use dft_atpg::scan::{Design, Stitched};
use dft_atpg::sim::{LaunchOnShiftSimulator, Pattern, ShiftPattern, SimulationError, Tri};
use shift::{and_cells, bits, chains, counter, detects, hold, shifted, sieve, stitch, weave};

fn designs() -> Vec<(Design, Vec<usize>)> {
    vec![
        (hold(("first", "second")), vec![1, 2]),
        (and_cells(("a", "b")), vec![1, 2]),
        (sieve(), vec![1, 2, 3]),
        (counter(), vec![1, 2, 3]),
        (weave(), vec![1, 2, 3]),
    ]
}

fn flow<'a>(design: &'a Design, stitched: &'a Stitched) -> ShiftFlow<'a> {
    ShiftFlow::new(design, stitched).unwrap()
}

/// The faults a fresh simulator reports for `tests`.
fn replay(design: &Design, stitched: &Stitched, tests: &[ShiftPattern]) -> Vec<bool> {
    let mut simulator = LaunchOnShiftSimulator::new(design, stitched).unwrap();
    simulator.simulate(tests).unwrap();
    transition_faults(design.netlist())
        .map(|fault| simulator.detected(fault))
        .collect()
}

fn detected(set: &ShiftTestSet) -> Vec<bool> {
    set.statuses()
        .iter()
        .map(|&status| status == TransitionStatus::Detected)
        .collect()
}

/// Whether any test detects `fault`, by the oracle.
fn testable(netlist: &Netlist, order: &[Vec<usize>], fault: TransitionFault) -> bool {
    let inputs = netlist.combinational_inputs().len();
    (0..1usize << (inputs + order.len())).any(|word| {
        let (first, second) = shifted(
            netlist,
            order,
            &bits(word, inputs),
            &bits(word >> inputs, order.len()),
        );
        detects(netlist, &first, &second, fault)
    })
}

#[test]
fn every_status_matches_the_exhaustive_search_in_every_mode() {
    for (design, counts) in &designs() {
        let netlist = design.netlist();
        for &count in counts {
            let stitched = stitch(design, count);
            let order = chains(design, &stitched);
            let expected: Vec<TransitionStatus> = transition_faults(netlist)
                .map(|fault| {
                    if testable(netlist, &order, fault) {
                        TransitionStatus::Detected
                    } else {
                        TransitionStatus::Untestable
                    }
                })
                .collect();
            let context = format!("{} in {count} chains", design.module());
            for collapse in [true, false] {
                let run = |compaction| {
                    flow(design, &stitched)
                        .collapse(collapse)
                        .compaction(compaction)
                        .run()
                };
                let plain = run(false);
                let compacted = run(true);
                assert_eq!(compacted.statuses(), plain.statuses(), "{context}");
                assert!(
                    compacted.patterns().len() <= plain.patterns().len(),
                    "{context}, collapse={collapse}: compaction grew the set from {} to {} tests",
                    plain.patterns().len(),
                    compacted.patterns().len(),
                );
                for (compaction, set) in [(false, plain), (true, compacted)] {
                    assert_eq!(set.statuses(), expected, "{context}");
                    let rerun = run(compaction);
                    assert_eq!(set, rerun, "{context}: a rerun differs");
                    assert_eq!(set.coverage_json(), rerun.coverage_json());
                    // The reported detections are those of a fresh replay.
                    assert_eq!(
                        replay(design, &stitched, set.patterns()),
                        detected(&set),
                        "{context}"
                    );
                    for test in set.patterns() {
                        assert_eq!(test.pushed_out().len(), count);
                        assert!(test
                            .pattern()
                            .values()
                            .iter()
                            .chain(test.pushed_out())
                            .all(|&value| value != Tri::Unknown));
                    }
                    assert_eq!(set.summary().pattern_count, set.patterns().len());
                    let json = set.coverage_json();
                    assert!(json.contains("\"launch_scheme\": \"launch-on-shift\","));
                    assert!(!json.contains("launch-on-capture"));
                }
            }
        }
    }
}

#[test]
fn merging_shortens_the_set_beyond_reverse_compaction_alone() {
    let design = counter();
    let stitched = stitch(&design, 3);
    let plain = flow(&design, &stitched).compaction(false).run();
    let reverse_only = compact_shifts(&design, &stitched, plain.patterns()).unwrap();
    let compacted = flow(&design, &stitched).run();
    assert!(compacted.patterns().len() < reverse_only.len());
    assert_eq!(compacted.statuses(), plain.statuses());
}

#[test]
fn compact_shifts_keeps_the_last_detector_of_every_fault_in_order() {
    let design = sieve();
    let stitched = stitch(&design, 2);
    let set = flow(&design, &stitched).compaction(false).run();
    let mut tests = set.patterns().to_vec();
    tests.extend_from_slice(set.patterns());
    // A test with X values and no pushed-out bits is taken as it is.
    let inputs = design.netlist().combinational_inputs().len();
    tests.insert(
        0,
        ShiftPattern::new(Pattern::new(vec![Tri::Unknown; inputs])),
    );
    let kept = compact_shifts(&design, &stitched, &tests).unwrap();
    assert_eq!(
        replay(&design, &stitched, &kept),
        replay(&design, &stitched, &tests)
    );
    // Only tests of the second copy are the last of anything.
    let mut rest = set.patterns().iter();
    assert!(kept.iter().all(|test| rest.any(|other| other == test)));

    let mut wrong = set.patterns().to_vec();
    wrong.push(ShiftPattern::new(Pattern::new([Tri::One])));
    assert_eq!(
        compact_shifts(&design, &stitched, &wrong),
        Err(CompactShiftsError::Simulation(
            SimulationError::PatternLength {
                pattern: wrong.len() - 1,
                expected: inputs,
                found: 1,
            }
        ))
    );
}

#[test]
fn a_fill_of_zero_is_honoured() {
    let design = hold(("first", "second"));
    let stitched = stitch(&design, 1);
    let zero = flow(&design, &stitched).fill(Fill::Zero).run();
    assert_eq!(replay(&design, &stitched, zero.patterns()), detected(&zero));
}

#[test]
fn capture_reports_keep_their_scheme() {
    let design = sieve();
    let set = TransitionFlow::new(design.netlist()).run();
    assert!(set
        .coverage_json()
        .contains("\"launch_scheme\": \"launch-on-capture\","));
}

#[test]
fn the_tightest_class_is_targeted_first_and_the_report_says_shift() {
    let design = sieve();
    let netlist = design.netlist();
    let stitched = stitch(&design, 2);
    let classes = CollapsedTransitionFaults::new(netlist);
    let plain = flow(&design, &stitched).compaction(false).run();
    let first_detects = |set: &ShiftTestSet, fault| {
        let mut simulator =
            LaunchOnShiftSimulator::with_faults(&design, &stitched, [fault]).unwrap();
        simulator.simulate(&set.patterns()[..1]).unwrap();
        simulator.detected(fault)
    };
    let tight = classes
        .representatives()
        .iter()
        .rev()
        .copied()
        .find(|&fault| {
            let at = plain.faults().iter().position(|&f| f == fault).unwrap();
            plain.statuses()[at] == TransitionStatus::Detected && !first_detects(&plain, fault)
        })
        .expect("the first pattern does not detect every class");

    let weighting = SlackWeighting::new(0.0, 100.0).unwrap();
    let run = |collapse| {
        let mut table = SlackTable::new(netlist);
        table.set(tight, -5.0).unwrap();
        flow(&design, &stitched)
            .compaction(false)
            .collapse(collapse)
            .slack(table, weighting, 4)
            .run()
    };
    let set = run(true);
    assert!(first_detects(&set, tight));
    let report = set.slack_report().expect("slack was given");
    assert_eq!(
        (report.critical_faults(), report.critical_detected()),
        (1, 1)
    );
    let json = report.json();
    assert!(json.contains("\"schema\": \"dft-atpg/transition-slack-coverage/2\","));
    assert!(json.contains("\"launch_scheme\": \"launch-on-shift\","));
    assert!(!json.contains("launch-on-capture"));
    // The same report collapsed or not, and on a rerun.
    assert_eq!(run(false).slack_report().unwrap().json(), json);
    assert_eq!(run(true).slack_report().unwrap().json(), json);
}

/// Slack read from `chronos` guidance orders the targets, and undetected
/// critical classes are listed in ascending slack, cut at the limit.
#[test]
fn chronos_guidance_gives_a_bounded_report() {
    let design = hold(("first", "second"));
    let netlist = design.netlist();
    let stitched = stitch(&design, 1);
    // `en` is a primary input, held in both frames: its faults have no
    // test. So do those of `clk`.
    let guidance = r#"{"nets": [
        {"net_name": "clk", "worst_setup_slack_ps": -1.0},
        {"net_name": "en", "worst_setup_slack_ps": -2.0}
    ]}"#;
    let table = SlackTable::from_chronos_guidance(netlist, guidance).unwrap();
    let weighting = SlackWeighting::new(0.0, 100.0).unwrap();
    let set = flow(&design, &stitched).slack(table, weighting, 1).run();
    let report = set.slack_report().unwrap();
    let total = report.undetected_critical_classes_total();
    assert!(total > 1);
    assert_eq!(report.undetected_critical_classes().len(), 1);
    assert_eq!(report.undetected_critical_classes_cut(), total - 1);
    assert_eq!(report.undetected_critical_classes()[0].net, "en");
}
