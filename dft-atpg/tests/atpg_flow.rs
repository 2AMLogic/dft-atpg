//! Tests of the test generation flow over a whole fault universe: fault
//! dropping, X-aware compaction and the coverage report.
//!
//! Provenance: original construction. The circuits are those of
//! [`common`], with a few more wired by hand below. Every classification is
//! checked against oracles that share nothing with the generator:
//! [`exhaustive`] feeds every binary input vector to a fresh
//! [`FaultSimulator`], so the representatives it leaves are the ones no
//! pattern detects, and [`detecting_vectors`] is the truth-table oracle.
//! The patterns asserted as literals, the faults each one detects and the
//! report figures are worked by hand in the comments beside them.

mod common;

use std::collections::BTreeSet;

use common::*;
use dft_atpg::atpg::{
    compact, merge, Aborted, Atpg, Counters, Fill, Flow, Outcome as AtpgOutcome, Status, Summary,
    TestSet,
};
use dft_atpg::fault::{
    CollapsedFaults, Driver, FaultSite, GateKind, Netlist, NetlistBuilder, StuckAtFault,
};
use dft_atpg::sat::{Limits as Budget, ResourceLimit};
use dft_atpg::sim::{FaultSimulator, Pattern, SimulationError, Tri};

const O: Tri = Tri::Zero;
const I: Tri = Tri::One;
const X: Tri = Tri::Unknown;

/// A pattern written as one `0`, `1` or `X` per combinational input.
fn pattern(text: &str) -> Pattern {
    Pattern::new(
        text.chars()
            .map(|character| match character {
                '0' => O,
                '1' => I,
                'X' => X,
                other => panic!("{other:?} is not a value"),
            })
            .collect::<Vec<_>>(),
    )
}

/// Every binary input vector of `netlist`, by vector number.
fn exhaustive(netlist: &Netlist) -> Vec<Pattern> {
    let inputs = netlist.combinational_inputs().len();
    assert!(
        inputs <= 7,
        "an exhaustive pattern list here holds at most 128 vectors"
    );
    (0..1usize << inputs)
        .map(|vector| {
            pattern(
                &(0..inputs)
                    .map(|index| if vector >> index & 1 == 1 { '1' } else { '0' })
                    .collect::<String>(),
            )
        })
        .collect()
}

/// The representatives of `netlist` that `patterns` definitely detect,
/// by a fresh simulator that holds them all.
fn detected_by(netlist: &Netlist, patterns: &[Pattern]) -> BTreeSet<StuckAtFault> {
    let mut simulator = FaultSimulator::new(netlist);
    simulator
        .simulate(patterns)
        .unwrap_or_else(|error| panic!("a valid pattern list was rejected: {error}"));
    simulator
        .detections()
        .iter()
        .map(|detection| detection.fault)
        .collect()
}

/// Every representative of `netlist`.
fn representatives(netlist: &Netlist) -> BTreeSet<StuckAtFault> {
    CollapsedFaults::new(netlist)
        .representatives()
        .iter()
        .copied()
        .collect()
}

/// The representative that stands for `fault`.
fn stands_for(netlist: &Netlist, fault: StuckAtFault) -> StuckAtFault {
    CollapsedFaults::new(netlist).mapping(fault).representative
}

/// The representative that stands for the fault at input `position` of
/// the gate that drives the net called `name`.
fn input_of(netlist: &Netlist, name: &str, position: usize, stuck_at: bool) -> StuckAtFault {
    let Driver::Gate(gate) = netlist.driver(net(netlist, name)) else {
        panic!("no gate drives `{name}`");
    };
    stands_for(
        netlist,
        FaultSite::Pin(netlist.gate(gate).input_pin(position)).stuck_at(stuck_at),
    )
}

/// The representatives whose status in `test_set` satisfies `is`.
fn with_status(test_set: &TestSet, is: fn(Status) -> bool) -> BTreeSet<StuckAtFault> {
    test_set
        .faults()
        .representatives()
        .iter()
        .zip(test_set.statuses())
        .filter(|(_, &found)| is(found))
        .map(|(&fault, _)| fault)
        .collect()
}

fn is_redundant(status: Status) -> bool {
    status == Status::Redundant
}

fn is_aborted(status: Status) -> bool {
    matches!(status, Status::Aborted(_))
}

/// The status `test_set` gives the representative that stands for `fault`.
fn status_of(test_set: &TestSet, fault: StuckAtFault) -> Status {
    let representative = test_set.faults().mapping(fault).representative;
    let index = test_set
        .faults()
        .representatives()
        .iter()
        .position(|&found| found == representative)
        .expect("a representative is in the list of representatives");
    test_set.statuses()[index]
}

/// Two primary inputs wired to two primary outputs. `01` detects `a`
/// stuck at 1 and `b` stuck at 0, `10` the other two, and so on: each
/// vector detects one fault per input.
fn wires() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let (a, b) = (input(&mut builder, "a"), input(&mut builder, "b"));
    observe(&mut builder, &[a, b]);
    build(builder)
}

/// `y = a AND b` at one primary output and `a` at another. The inputs
/// are `a` and `b`. Since `a` is read twice, its stem faults and the
/// faults on its observation pin are distinct representatives: 14 raw
/// faults collapse to 7.
fn and_with_input() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let (a, b) = (input(&mut builder, "a"), input(&mut builder, "b"));
    let y = gate(&mut builder, "y", GateKind::And, &[a, b]);
    observe(&mut builder, &[y, a]);
    build(builder)
}

/// `y = NOT a` and `z = NOT b`, both observed. The two cones share no
/// input, and a fault of one cone needs its own input alone. The inputs
/// are `a` and `b`.
fn inverters() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let (a, b) = (input(&mut builder, "a"), input(&mut builder, "b"));
    let y = gate(&mut builder, "y", GateKind::Not, &[a]);
    let z = gate(&mut builder, "z", GateKind::Not, &[b]);
    observe(&mut builder, &[y, z]);
    build(builder)
}

/// One primary input that nothing reads: it has two faults and no test.
fn unread() -> Netlist {
    let mut builder = NetlistBuilder::new();
    input(&mut builder, "a");
    build(builder)
}

#[test]
fn every_circuit_reaches_full_test_efficiency_as_exhaustive_simulation_and_the_truth_tables_say() {
    let wider = [
        ("three-bit ripple adder", ripple_adder(3)),
        ("three-bit scan accumulator", scan_adder(3)),
    ];
    let mut compacted = false;
    for (name, netlist) in circuits().into_iter().chain(wider) {
        let test_set = Flow::new(&netlist).run();
        let summary = test_set.summary();
        assert_eq!(summary.total_faults, raw_faults(&netlist).len(), "{name}");
        assert_eq!(
            summary.collapsed_faults,
            representatives(&netlist).len(),
            "{name}"
        );
        assert_eq!(
            test_set.statuses().len(),
            summary.collapsed_faults,
            "{name}"
        );
        assert_eq!(summary.aborted, 0, "{name}");
        // No testable representative is left without a pattern.
        assert_eq!(summary.test_efficiency_pct(), 100.0, "{name}");
        // Exhaustive simulation finds the same representatives untestable
        // as the generator proved redundant, and no other detected.
        let exhaustive = detected_by(&netlist, &exhaustive(&netlist));
        let untestable = &representatives(&netlist) - &exhaustive;
        assert_eq!(with_status(&test_set, is_redundant), untestable, "{name}");
        assert_eq!(
            with_status(&test_set, |status| status == Status::Detected),
            exhaustive,
            "{name}"
        );
        // The truth tables agree where they fit.
        if netlist.combinational_inputs().len() <= 6 {
            let no_test = representatives(&netlist)
                .into_iter()
                .filter(|&fault| detecting_vectors(&netlist, fault) == 0)
                .collect();
            assert_eq!(untestable, no_test, "{name}");
        }
        compacted |= summary.pattern_count < test_set.counters().cubes;
    }
    assert!(compacted, "no circuit lost a pattern to compaction");
}

#[test]
fn the_planted_redundant_reconvergent_faults_are_proved_redundant() {
    // `y = ab + a'c + bc` is `ab + a'c`: `bc = 1` with `ab = 0` means
    // `a = 0`, and then `a'c = 1`. So `t3` stuck at 0 changes nothing.
    // `y = a XOR a` is 0: a stem fault on `a` turns both of its reads to
    // the stuck value, and a XOR of two equal values is still 0.
    // The stuck value of each constant cannot show.
    for (netlist, name, stuck_at) in [
        (consensus(), "t3", false),
        (tied_xor(), "a", false),
        (tied_xor(), "a", true),
        (every_gate(), "g9", false),
        (every_gate(), "g10", true),
    ] {
        let fault = FaultSite::Stem(net(&netlist, name)).stuck_at(stuck_at);
        assert_eq!(detecting_vectors(&netlist, fault), 0, "{name}");
        let test_set = Flow::new(&netlist).run();
        assert_eq!(
            status_of(&test_set, fault),
            Status::Redundant,
            "{name} stuck at {stuck_at}"
        );
    }
    let consensus = consensus();
    assert_eq!(Flow::new(&consensus).run().summary().redundant, 1);
}

#[test]
fn the_final_patterns_detect_exactly_the_detected_representatives() {
    let mut compacted = false;
    for (name, netlist) in circuits() {
        let test_set = Flow::new(&netlist).run();
        let patterns = test_set.patterns();
        let summary = test_set.summary();
        let inputs = netlist.combinational_inputs().len();
        for pattern in patterns {
            assert_eq!(pattern.values().len(), inputs, "{name}");
            assert!(
                pattern.values().iter().all(|&value| value.is_known()),
                "{name}: {pattern:?} is not a binary pattern"
            );
        }
        // A fresh simulation of the final patterns detects the detected
        // representatives, and nothing else.
        let detected = detected_by(&netlist, patterns);
        assert_eq!(
            detected,
            with_status(&test_set, |status| status == Status::Detected),
            "{name}"
        );
        assert_eq!(detected.len(), summary.detected, "{name}");
        assert_eq!(
            summary.detected + summary.redundant + summary.aborted,
            summary.collapsed_faults,
            "{name}"
        );
        assert_eq!(summary.pattern_count, patterns.len(), "{name}");
        // Compaction preserved the count of cubes or reduced it, and
        // every pattern it kept detects a representative that no later
        // pattern detects.
        assert!(patterns.len() <= test_set.counters().cubes, "{name}");
        for index in 0..patterns.len() {
            assert!(
                detected_by(&netlist, &patterns[index..]).len()
                    > detected_by(&netlist, &patterns[index + 1..]).len(),
                "{name}: pattern {index} is dispensable"
            );
        }
        compacted |= patterns.len() < test_set.counters().cubes;
    }
    assert!(compacted);
}

#[test]
fn reverse_order_compaction_keeps_the_last_detector_of_every_fault() {
    let netlist = and_with_input();
    let stuck_at = |name: &str, stuck_at: bool| {
        stands_for(
            &netlist,
            FaultSite::Stem(net(&netlist, name)).stuck_at(stuck_at),
        )
    };
    let observed = |stuck_at: bool| {
        stands_for(
            &netlist,
            FaultSite::Pin(netlist.primary_outputs()[1]).stuck_at(stuck_at),
        )
    };
    // `a0` and `a1` are the stem faults of `a`, seen by both of its reads;
    // `oa0` and `oa1` its observation pin alone. `z0` is one class with
    // every SA0 fault of the gate, on its output and on its inputs. `b1`
    // is `b` stuck at 1. `y1` is `y` stuck at 1, which the first input pin
    // stuck at 1 represents: the gate then reads `a` as 1, and the output
    // differs exactly when `b` is 1.
    let (a0, a1) = (stuck_at("a", false), stuck_at("a", true));
    let (oa0, oa1) = (observed(false), observed(true));
    let (z0, b1, y1) = (
        stuck_at("y", false),
        stuck_at("b", true),
        stuck_at("y", true),
    );
    // `00` detects `a` stuck at 1, at its stem and on its pin. `01` adds
    // `y` stuck at 1. `10` detects `a` stuck at 0, at both sites, and `b`
    // stuck at 1. `11` adds the SA0 faults of the gate.
    assert_eq!(
        detected_by(&netlist, &[pattern("00")]),
        BTreeSet::from([a1, oa1])
    );
    assert_eq!(
        detected_by(&netlist, &[pattern("01")]),
        BTreeSet::from([a1, oa1, y1])
    );
    assert_eq!(
        detected_by(&netlist, &[pattern("10")]),
        BTreeSet::from([a0, oa0, b1])
    );
    assert_eq!(
        detected_by(&netlist, &[pattern("11")]),
        BTreeSet::from([a0, oa0, z0])
    );

    // A pattern whose faults a later pattern also detects is removable...
    assert_eq!(
        compact(&netlist, &[pattern("00"), pattern("01")]).unwrap(),
        [pattern("01")]
    );
    // ...and the same pattern is indispensable when nothing after it
    // detects what it does: it is then the last detector of two faults.
    assert_eq!(
        compact(&netlist, &[pattern("01"), pattern("00")]).unwrap(),
        [pattern("01"), pattern("00")]
    );
    // The kept patterns keep their order.
    assert_eq!(
        compact(&netlist, &[pattern("11"), pattern("00"), pattern("10")]).unwrap(),
        [pattern("11"), pattern("00"), pattern("10")]
    );
    assert_eq!(
        compact(&netlist, &[pattern("10"), pattern("10")]).unwrap(),
        [pattern("10")]
    );
    assert!(compact(&netlist, &[]).unwrap().is_empty());

    // An irregular list of 130 patterns, across the batch boundary of 64:
    // the retained patterns detect what the whole list does, and each
    // detects something no later one does.
    let list: Vec<Pattern> = (0..130)
        .map(|index| pattern(["00", "01", "10", "11"][(index * 7 + index * index / 3) % 4]))
        .collect();
    let kept = compact(&netlist, &list).unwrap();
    assert_eq!(detected_by(&netlist, &kept), detected_by(&netlist, &list));
    assert!(kept.len() < list.len());
    for index in 0..kept.len() {
        assert!(
            detected_by(&netlist, &kept[index..]).len()
                > detected_by(&netlist, &kept[index + 1..]).len(),
            "pattern {index} is dispensable"
        );
    }

    // A pattern of the wrong length is refused before anything is kept.
    assert_eq!(
        compact(&netlist, &[pattern("0")]),
        Err(SimulationError::PatternLength {
            pattern: 0,
            expected: 2,
            found: 1
        })
    );

    // Two inputs wired to two outputs, so a pattern detects one fault of
    // each: `01` detects `a` stuck at 1 and `b` stuck at 0, and `10` the
    // other two. Put `01` at position 0 and `10` at positions 1 to 64.
    // The replay takes the last 64 patterns first and reads each batch
    // from its end, so its first lane is original position 64. The `01`
    // arrives two batches later and detects what no `10` does. Exactly
    // those two are kept.
    let netlist = wires();
    assert_eq!(
        (
            raw_faults(&netlist).len(),
            CollapsedFaults::new(&netlist).collapsed_count()
        ),
        (8, 4)
    );
    let (a, b) = (net(&netlist, "a"), net(&netlist, "b"));
    let fault =
        |input, stuck_at: bool| stands_for(&netlist, FaultSite::Stem(input).stuck_at(stuck_at));
    let [a0, a1, b0, b1] = [
        fault(a, false),
        fault(a, true),
        fault(b, false),
        fault(b, true),
    ];
    assert_eq!(
        detected_by(&netlist, &[pattern("01")]),
        BTreeSet::from([a1, b0])
    );
    assert_eq!(
        detected_by(&netlist, &[pattern("10")]),
        BTreeSet::from([a0, b1])
    );
    let mut patterns = vec![pattern("01")];
    patterns.extend((0..64).map(|_| pattern("10")));
    assert_eq!(
        compact(&netlist, &patterns).unwrap(),
        [pattern("01"), pattern("10")]
    );
}

#[test]
fn compatible_cubes_merge_and_incompatible_cubes_start_a_new_pattern() {
    // Two cubes are compatible when every input they both assign agrees.
    // Their merge is X exactly where both are X.
    assert_eq!(
        merge(&pattern("1X0"), &pattern("X1X")),
        Some(pattern("110"))
    );
    assert_eq!(
        merge(&pattern("XXX"), &pattern("01X")),
        Some(pattern("01X"))
    );
    assert_eq!(
        merge(&pattern("01X"), &pattern("XXX")),
        Some(pattern("01X"))
    );
    assert_eq!(merge(&pattern("XX"), &pattern("XX")), Some(pattern("XX")));
    // One disagreement, or a different length, makes them incompatible.
    assert_eq!(merge(&pattern("1X0"), &pattern("0XX")), None);
    assert_eq!(merge(&pattern("X1"), &pattern("X0")), None);
    assert_eq!(merge(&pattern("10"), &pattern("1")), None);

    // Two inverters. In representative order the targets are the faults
    // of `y`, then those of `z`, stuck at 0 first, and each cube needs its
    // own input alone: `0X`, then `1X`, which disagrees with the open cube
    // and starts a second one. Then `X0` is compatible with `1X` and
    // fills it as `10`. That cube detects `z` stuck at 0 alone, since `z`
    // stuck at 1 needs `b = 1`, so the fourth target is still generated,
    // as `X1`. Four tests made three cubes. Completed with 0, the first
    // cube detects only what the last one does, so two patterns remain.
    let netlist = inverters();
    assert_eq!(CollapsedFaults::new(&netlist).collapsed_count(), 4);
    let test_set = Flow::new(&netlist).fill(Fill::Zero).run();
    assert_eq!(test_set.patterns(), [pattern("10"), pattern("01")]);
    assert_eq!(
        test_set.counters(),
        Counters {
            targets: 4,
            cubes: 3,
            generator: dft_atpg::atpg::Statistics::default(),
        }
    );
    assert_eq!(test_set.summary().detected, 4);
    assert_eq!(
        detected_by(&netlist, test_set.patterns()),
        representatives(&netlist)
    );

    // Two inputs wired to two outputs: `1X`, then `0X`, which it refuses,
    // which then takes `X1` as `01`; then `X0`. Again three cubes for four
    // tests, and here each completed cube is the last detector of a fault.
    let netlist = wires();
    let test_set = Flow::new(&netlist).fill(Fill::Zero).run();
    assert_eq!(
        test_set.patterns(),
        [pattern("10"), pattern("01"), pattern("00")]
    );
    assert_eq!(
        (test_set.counters().targets, test_set.counters().cubes),
        (4, 3)
    );
    assert_eq!(test_set.summary().detected, 4);
}

#[test]
fn the_x_fill_is_reproducible_and_keeps_the_assigned_values() {
    // Two inputs wired to two outputs leave three cubes, of which the
    // first, `1X`, and the last, `X0`, keep an X. PODEM's own values stay
    // wherever they are: `a = 1` in the first cube and `b = 0` in the
    // last. With every X read as 0 the cubes complete as `10` and `00`.
    let netlist = wires();
    let zero = Flow::new(&netlist).fill(Fill::Zero).run();
    assert_eq!(
        zero.patterns(),
        [pattern("10"), pattern("01"), pattern("00")]
    );
    // SplitMix64 reads 1 from seed 0 and 1 from seed 1 at the first cube,
    // and 0 from seed 2 and 1 from seed 3 at the third.
    let random = |seed| Flow::new(&netlist).fill(Fill::Random(seed)).run();
    assert_eq!(
        random(0).patterns(),
        [pattern("11"), pattern("01"), pattern("00")]
    );
    // With seed 1 the first cube completes as `11`, which detects nothing
    // that `10` and `01` do not: compaction leaves two patterns.
    assert_eq!(random(1).patterns(), [pattern("01"), pattern("10")]);

    for seed in 0..16u64 {
        let test_set = random(seed);
        let patterns = test_set.patterns();
        // Binary patterns, the same ones for the same seed.
        assert!(
            patterns
                .iter()
                .all(|pattern| pattern.values().iter().all(|value| value.is_known())),
            "seed {seed}"
        );
        assert_eq!(test_set.patterns(), random(seed).patterns(), "seed {seed}");
        // Whatever the fill, the four representatives stay detected and
        // every pattern still has a fault no later one detects.
        assert_eq!(
            detected_by(&netlist, patterns),
            representatives(&netlist),
            "seed {seed}"
        );
        for index in 0..patterns.len() {
            assert!(
                detected_by(&netlist, &patterns[index..]).len()
                    > detected_by(&netlist, &patterns[index + 1..]).len(),
                "seed {seed}: pattern {index} is dispensable"
            );
        }
    }
}

#[test]
fn the_report_lists_the_requested_fields_and_its_counts_reconcile() {
    // `y = ab + a'c + bc`: 38 raw faults, 15 representatives, of which
    // the consensus term stuck at 0 is the only one without a test.
    let netlist = consensus();
    assert_eq!(raw_faults(&netlist).len(), 38);
    assert_eq!(CollapsedFaults::new(&netlist).collapsed_count(), 15);
    let test_set = Flow::new(&netlist).fill(Fill::Zero).run();
    let summary = test_set.summary();
    assert_eq!(
        summary,
        Summary {
            total_faults: 38,
            collapsed_faults: 15,
            detected: 14,
            redundant: 1,
            aborted: 0,
            pattern_count: 4,
        }
    );
    // Coverage is 14 of 15, to four decimal places, and every testable
    // representative is detected.
    let expected = r#"{
  "schema": "dft-atpg/atpg-coverage/1",
  "total_faults": 38,
  "collapsed_faults": 15,
  "detected": 14,
  "redundant": 1,
  "aborted": 0,
  "fault_coverage_pct": 93.3333,
  "test_efficiency_pct": 100.0000,
  "pattern_count": 4
}
"#;
    assert_eq!(test_set.coverage_json(), expected);
    assert_eq!(summary.json(), expected);
    assert_eq!(summary.fault_coverage_pct(), 14.0 / 15.0 * 100.0);
    assert_eq!(summary.test_efficiency_pct(), 100.0);
    // The uncollapsed count is a lower bound and never under the
    // representative count: every detected representative is a raw fault.
    let coverage = test_set.coverage();
    assert_eq!(coverage.detected_representatives, 14);
    assert!(coverage.inferred_raw_detections >= 14);
    assert!(coverage.inferred_raw_detections <= raw_faults(&netlist).len());
}

#[test]
fn an_empty_universe_and_an_all_redundant_universe_report_the_documented_percentages() {
    // An empty netlist has no fault. Both denominators are empty, which
    // reads as 100: an empty universe is wholly covered.
    let empty = NetlistBuilder::new()
        .build()
        .unwrap_or_else(|error| panic!("an empty netlist was rejected: {error}"));
    let test_set = Flow::new(&empty).run();
    assert!(test_set.patterns().is_empty());
    assert!(test_set.statuses().is_empty());
    assert_eq!(
        test_set.summary(),
        Summary {
            total_faults: 0,
            collapsed_faults: 0,
            detected: 0,
            redundant: 0,
            aborted: 0,
            pattern_count: 0,
        }
    );
    assert_eq!(
        test_set.coverage_json(),
        r#"{
  "schema": "dft-atpg/atpg-coverage/1",
  "total_faults": 0,
  "collapsed_faults": 0,
  "detected": 0,
  "redundant": 0,
  "aborted": 0,
  "fault_coverage_pct": 100.0000,
  "test_efficiency_pct": 100.0000,
  "pattern_count": 0
}
"#
    );

    // An input that nothing reads has two faults and no test for either.
    // Nothing is detected and nothing is testable.
    let unread = unread();
    assert_eq!(raw_faults(&unread).len(), 2);
    let test_set = Flow::new(&unread).run();
    assert!(test_set.patterns().is_empty());
    assert_eq!(test_set.statuses(), [Status::Redundant, Status::Redundant]);
    assert_eq!(
        test_set.coverage_json(),
        r#"{
  "schema": "dft-atpg/atpg-coverage/1",
  "total_faults": 2,
  "collapsed_faults": 2,
  "detected": 0,
  "redundant": 2,
  "aborted": 0,
  "fault_coverage_pct": 0.0000,
  "test_efficiency_pct": 100.0000,
  "pattern_count": 0
}
"#
    );

    // A gate observed nowhere: every representative is redundant.
    let unobserved = unobserved();
    let test_set = Flow::new(&unobserved).run();
    let summary = test_set.summary();
    assert_eq!(summary.total_faults, 10);
    assert_eq!(
        (
            summary.detected,
            summary.redundant,
            summary.aborted,
            summary.pattern_count
        ),
        (0, summary.collapsed_faults, 0, 0)
    );
    assert_eq!(summary.fault_coverage_pct(), 0.0);
    assert_eq!(summary.test_efficiency_pct(), 100.0);
}

#[test]
fn percentages_follow_their_definitions_and_an_aborted_target_lowers_efficiency() {
    // Coverage is detected over representatives; efficiency is detected
    // over the testable representatives.
    let summary = Summary {
        total_faults: 38,
        collapsed_faults: 15,
        detected: 10,
        redundant: 5,
        aborted: 0,
        pattern_count: 3,
    };
    assert_eq!(summary.fault_coverage_pct(), 10.0 / 15.0 * 100.0);
    assert_eq!(summary.test_efficiency_pct(), 100.0);
    // The same run with one of the five proven targets aborted instead:
    // it is neither detected nor redundant, so efficiency falls below
    // 100 instead of staying there. Counted as redundant it would be
    // 10 of 10.
    let summary = Summary {
        redundant: 4,
        aborted: 1,
        ..summary
    };
    assert_eq!(summary.fault_coverage_pct(), 10.0 / 15.0 * 100.0);
    assert_eq!(summary.test_efficiency_pct(), 10.0 / 11.0 * 100.0);
    assert_eq!(
        summary.json(),
        r#"{
  "schema": "dft-atpg/atpg-coverage/1",
  "total_faults": 38,
  "collapsed_faults": 15,
  "detected": 10,
  "redundant": 4,
  "aborted": 1,
  "fault_coverage_pct": 66.6667,
  "test_efficiency_pct": 90.9091,
  "pattern_count": 3
}
"#
    );
    // Thirds round to four decimal places.
    let third = Summary {
        total_faults: 3,
        collapsed_faults: 3,
        detected: 1,
        redundant: 0,
        aborted: 2,
        pattern_count: 1,
    };
    assert_eq!(
        third.json(),
        r#"{
  "schema": "dft-atpg/atpg-coverage/1",
  "total_faults": 3,
  "collapsed_faults": 3,
  "detected": 1,
  "redundant": 0,
  "aborted": 2,
  "fault_coverage_pct": 33.3333,
  "test_efficiency_pct": 33.3333,
  "pattern_count": 1
}
"#
    );
    let two_thirds = Summary {
        detected: 2,
        aborted: 1,
        ..third
    };
    assert_eq!(
        two_thirds.json(),
        r#"{
  "schema": "dft-atpg/atpg-coverage/1",
  "total_faults": 3,
  "collapsed_faults": 3,
  "detected": 2,
  "redundant": 0,
  "aborted": 1,
  "fault_coverage_pct": 66.6667,
  "test_efficiency_pct": 66.6667,
  "pattern_count": 1
}
"#
    );
    // An empty denominator reads as 100.
    for empty in [
        Summary {
            total_faults: 0,
            collapsed_faults: 0,
            detected: 0,
            redundant: 0,
            aborted: 0,
            pattern_count: 0,
        },
        Summary {
            total_faults: 10,
            collapsed_faults: 5,
            detected: 0,
            redundant: 5,
            aborted: 0,
            pattern_count: 0,
        },
    ] {
        assert_eq!(
            empty.fault_coverage_pct() == 100.0,
            empty.collapsed_faults == 0
        );
        assert_eq!(empty.test_efficiency_pct(), 100.0);
    }
}

#[test]
fn a_spent_budget_aborts_targets_without_counting_them_redundant() {
    let netlist = consensus();
    let complete = Flow::new(&netlist).run().summary();
    assert_eq!(complete.test_efficiency_pct(), 100.0);

    // PODEM without a limit finds the fourteen tests and exhausts its
    // search on the consensus term, which goes to the miter. No conflict
    // is allowed, and the proof is a conflict at every turn, so that one
    // target is aborted: not detected, and not counted as redundant.
    // Efficiency is 14 of 15, below the 100 of the complete run.
    let no_conflicts = Budget {
        conflicts: Some(0),
        ..Budget::none()
    };
    let test_set = Flow::new(&netlist).sat_limits(no_conflicts).run();
    let summary = test_set.summary();
    assert_eq!(
        summary,
        Summary {
            total_faults: 38,
            collapsed_faults: 15,
            detected: 14,
            redundant: 0,
            aborted: 1,
            pattern_count: 4,
        }
    );
    assert_eq!(summary.test_efficiency_pct(), 14.0 / 15.0 * 100.0);
    assert!(summary.test_efficiency_pct() < complete.test_efficiency_pct());
    assert_eq!(summary.fault_coverage_pct(), 14.0 / 15.0 * 100.0);
    let consensus = FaultSite::Stem(net(&netlist, "t3")).stuck_at(false);
    assert_eq!(
        status_of(&test_set, consensus),
        Status::Aborted(Aborted::ResourceLimit(ResourceLimit::Conflicts))
    );
    // What was detected is detected by the final patterns.
    assert_eq!(
        detected_by(&netlist, test_set.patterns()),
        with_status(&test_set, |status| status == Status::Detected)
    );

    // No propagation at all: every target that reaches the solver stops
    // without a verdict, so nothing is detected, nothing is proved and
    // every report figure but the counts is zero.
    let frozen = Budget {
        propagations: Some(0),
        ..Budget::none()
    };
    let test_set = Flow::new(&netlist)
        .podem_limits(nothing())
        .sat_limits(frozen)
        .run();
    assert_eq!(
        test_set.summary(),
        Summary {
            total_faults: 38,
            collapsed_faults: 15,
            detected: 0,
            redundant: 0,
            aborted: 15,
            pattern_count: 0,
        }
    );
    assert!(test_set.patterns().is_empty());
    assert_eq!(test_set.counters().targets, 15);
    assert_eq!(
        with_status(&test_set, is_aborted),
        representatives(&netlist)
    );
    assert_eq!(
        test_set.coverage_json(),
        r#"{
  "schema": "dft-atpg/atpg-coverage/1",
  "total_faults": 38,
  "collapsed_faults": 15,
  "detected": 0,
  "redundant": 0,
  "aborted": 15,
  "fault_coverage_pct": 0.0000,
  "test_efficiency_pct": 0.0000,
  "pattern_count": 0
}
"#
    );

    // One PODEM decision and no conflict, on the scan accumulator. A
    // target has the same outcome alone as in the flow, and twelve of the
    // twenty-eight abort there. A pattern generated for a later target
    // detects some of them anyway, and an observed detection outranks the
    // verdict: exactly the targets the final patterns leave undetected are
    // reported aborted, seven fewer.
    let netlist = scan_adder(1);
    let mut alone = Atpg::new(&netlist)
        .podem_limits(tight())
        .sat_limits(no_conflicts);
    let gave_up: BTreeSet<StuckAtFault> = representatives(&netlist)
        .into_iter()
        .filter(|&fault| matches!(alone.generate(fault), AtpgOutcome::Aborted(_)))
        .collect();
    assert_eq!(gave_up.len(), 12);
    let test_set = Flow::new(&netlist)
        .podem_limits(tight())
        .sat_limits(no_conflicts)
        .run();
    assert_eq!(
        test_set.summary(),
        Summary {
            total_faults: 42,
            collapsed_faults: 28,
            detected: 23,
            redundant: 0,
            aborted: 5,
            pattern_count: 3,
        }
    );
    let detected = detected_by(&netlist, test_set.patterns());
    assert_eq!(with_status(&test_set, is_aborted), &gave_up - &detected);
    assert_eq!((&gave_up & &detected).len(), 7);
    assert_eq!(
        with_status(&test_set, |status| status == Status::Detected),
        detected
    );
}

#[test]
fn identical_inputs_and_configuration_give_identical_patterns_and_reports() {
    for (name, netlist) in circuits() {
        for fill in [Fill::Zero, Fill::Random(7)] {
            let first = Flow::new(&netlist).fill(fill).run();
            let second = Flow::new(&netlist).fill(fill).run();
            assert_eq!(first.patterns(), second.patterns(), "{name}: {fill:?}");
            assert_eq!(first.statuses(), second.statuses(), "{name}: {fill:?}");
            assert_eq!(first.summary(), second.summary(), "{name}: {fill:?}");
            assert_eq!(
                first.coverage_json(),
                second.coverage_json(),
                "{name}: {fill:?}"
            );
        }
    }
}

#[test]
fn faults_an_earlier_pattern_detects_are_not_targeted_again() {
    // With nothing to assign, PODEM leaves every target to the miter, so
    // the generator's own count of fallbacks is the number of targets the
    // flow asked it about.
    let netlist = ripple_adder(2);
    let test_set = Flow::new(&netlist).podem_limits(nothing()).run();
    let counters = test_set.counters();
    assert_eq!(counters.targets as u64, counters.generator.sat_fallbacks);
    // The adder has more testable representatives than targets: the rest
    // were detected by a pattern that came before their turn.
    let testable = &representatives(&netlist) - &with_status(&test_set, is_redundant);
    assert_eq!(with_status(&test_set, is_aborted), BTreeSet::new());
    assert!(counters.targets < testable.len(), "{counters:?}");
    assert_eq!(testable.len(), test_set.summary().detected);
    assert!(counters.cubes <= counters.targets);
    assert!(test_set.summary().pattern_count <= counters.cubes);
    // A target is only dropped by a pattern that definitely detects it,
    // and the final patterns still detect every one of them.
    assert_eq!(
        detected_by(&netlist, test_set.patterns()),
        testable,
        "the final patterns detect exactly the testable representatives"
    );
}

#[test]
fn without_compaction_each_test_is_its_own_pattern_completed_by_the_fill() {
    // Two inverters. In representative order the targets are the faults
    // of `y`, then those of `z`, stuck at 0 first, and each cube needs
    // its own input alone: `0X`, `1X`, `X0` and `X1`. Completed as it
    // comes, `0X` is `00`, which detects `z` stuck at 0 as well, so `z`
    // stuck at 0 is never asked about. Three targets make three patterns.
    // The compacted run keeps `0X` open, is asked for `z` stuck at 0 too,
    // merges that `X0` into `1X` as `10`, and finishes with two.
    let netlist = inverters();
    let stuck_at = |name: &str, stuck_at: bool| {
        stands_for(
            &netlist,
            FaultSite::Stem(net(&netlist, name)).stuck_at(stuck_at),
        )
    };
    let (y0, z0) = (stuck_at("y", false), stuck_at("z", false));
    assert_eq!(
        detected_by(&netlist, &[pattern("00")]),
        BTreeSet::from([y0, z0])
    );
    let test_set = Flow::new(&netlist).fill(Fill::Zero).compaction(false).run();
    assert_eq!(
        test_set.patterns(),
        [pattern("00"), pattern("10"), pattern("01")]
    );
    assert_eq!(
        test_set.counters(),
        Counters {
            targets: 3,
            cubes: 3,
            generator: dft_atpg::atpg::Statistics::default(),
        }
    );
    assert_eq!(test_set.statuses(), [Status::Detected; 4]);
    assert_eq!(
        detected_by(&netlist, test_set.patterns()),
        representatives(&netlist)
    );
    assert_eq!(
        Flow::new(&netlist).fill(Fill::Zero).run().patterns(),
        [pattern("10"), pattern("01")]
    );

    // Two inputs wired to two outputs: `1X`, `0X`, `X1`, `X0`, in that
    // order. Read as 0, `1X` is `10`, which detects `b` stuck at 1 as
    // well, so the last target is detected before its turn; `0X` is `00`
    // and `X1` is `01`. The completed pattern is what gets simulated:
    // SplitMix64 reads 1 from seed 0, 1 from seed 1 and 0 from seed 2, so
    // with `Random(0)` the cubes are `11`, `01` and `00`. The first
    // detects `b` stuck at 0 instead, so `X1` is the target detected
    // before its turn and `X0` the one with a cube of its own.
    let netlist = wires();
    let fault = |name: &str, stuck_at: bool| {
        stands_for(
            &netlist,
            FaultSite::Stem(net(&netlist, name)).stuck_at(stuck_at),
        )
    };
    let (a0, b0, b1) = (fault("a", false), fault("b", false), fault("b", true));
    assert_eq!(
        detected_by(&netlist, &[pattern("10")]),
        BTreeSet::from([a0, b1])
    );
    assert_eq!(
        detected_by(&netlist, &[pattern("11")]),
        BTreeSet::from([a0, b0])
    );
    let test_set = Flow::new(&netlist).fill(Fill::Zero).compaction(false).run();
    assert_eq!(
        test_set.patterns(),
        [pattern("10"), pattern("00"), pattern("01")]
    );
    assert_eq!(
        (test_set.counters().targets, test_set.counters().cubes),
        (3, 3)
    );
    assert_eq!(test_set.statuses(), [Status::Detected; 4]);
    let test_set = Flow::new(&netlist)
        .fill(Fill::Random(0))
        .compaction(false)
        .run();
    assert_eq!(
        test_set.patterns(),
        [pattern("11"), pattern("01"), pattern("00")]
    );
    assert_eq!(
        (test_set.counters().targets, test_set.counters().cubes),
        (3, 3)
    );
    assert_eq!(test_set.statuses(), [Status::Detected; 4]);
}

#[test]
fn without_compaction_no_pattern_is_dropped() {
    // `y = ab + a'c + bc`. In representative order the targets are the
    // stem faults of `a`, `b` and `c`, stuck at 0 first, then the input
    // pins of the three product gates stuck at 1, then the inputs of `y`
    // stuck at 0.
    let netlist = consensus();
    let stuck_at = |name: &str, stuck_at: bool| {
        stands_for(
            &netlist,
            FaultSite::Stem(net(&netlist, name)).stuck_at(stuck_at),
        )
    };
    let (a0, a1) = (stuck_at("a", false), stuck_at("a", true));
    let (b0, b1) = (stuck_at("b", false), stuck_at("b", true));
    let (c0, c1) = (stuck_at("c", false), stuck_at("c", true));
    let (t1a1, t1b1) = (
        input_of(&netlist, "t1", 0, true),
        input_of(&netlist, "t1", 1, true),
    );
    let (t2na1, t2c1) = (
        input_of(&netlist, "t2", 0, true),
        input_of(&netlist, "t2", 1, true),
    );
    let (t3b1, t3c1) = (
        input_of(&netlist, "t3", 0, true),
        input_of(&netlist, "t3", 1, true),
    );
    let (yt1_0, yt2_0, yt3_0) = (
        input_of(&netlist, "y", 0, false),
        input_of(&netlist, "y", 1, false),
        input_of(&netlist, "y", 2, false),
    );
    // `110` detects `a` stuck at 0, `b` stuck at 0 and the `t1` input of
    // `y` stuck at 0. `010` detects `a` stuck at 1, `c` stuck at 1 and,
    // with the gate reading 1 on that input, the `a` input of `t1` and
    // the `c` inputs of `t2` and `t3` stuck at 1. `100` detects `b` stuck
    // at 1 and the `b` input of `t1` stuck at 1. `001` detects `a` stuck
    // at 1, `c` stuck at 0 and the `t2` input of `y` stuck at 0. `101`
    // detects `a` stuck at 0, `b` stuck at 1 and the `na` input of `t2`
    // and the `b` inputs of `t1` and `t3` stuck at 1.
    let patterns = [
        pattern("110"),
        pattern("010"),
        pattern("100"),
        pattern("001"),
        pattern("101"),
    ];
    let detected = [
        BTreeSet::from([a0, b0, yt1_0]),
        BTreeSet::from([a1, c1, t1a1, t2c1, t3c1]),
        BTreeSet::from([b1, t1b1]),
        BTreeSet::from([a1, c0, yt2_0]),
        BTreeSet::from([a0, b1, t1b1, t2na1, t3b1]),
    ];
    for (pattern, detected) in patterns.iter().zip(&detected) {
        assert_eq!(
            &detected_by(&netlist, std::slice::from_ref(pattern)),
            detected
        );
    }

    // So `a` stuck at 0, `a` stuck at 1, `b` stuck at 1, `c` stuck at 0
    // and the `na` input of `t2` stuck at 1 are asked, and every other
    // target has been detected or is the `t3` input of `y` stuck at 0,
    // the consensus term, which has no test. Filling each test at once
    // completes `10X` for b stuck at 1 to `100`, and `0X1` for c stuck
    // at 0 to `001`.
    let counters = Counters {
        targets: 6,
        cubes: 5,
        generator: dft_atpg::atpg::Statistics {
            sat_fallbacks: 1,
            sat_detected: 0,
        },
    };
    // With compaction, `0X1` leaves bc unknown, so the t2 input of y
    // stuck at 0 still needs its own test, `001`. Reverse-order replay
    // keeps that later `001` and drops `100` since `101` covers it.
    let on = Flow::new(&netlist).fill(Fill::Zero).run();
    let off = Flow::new(&netlist).fill(Fill::Zero).compaction(false).run();
    assert_eq!(
        on.counters(),
        Counters {
            targets: 7,
            cubes: 6,
            ..counters
        }
    );
    assert_eq!(off.counters(), counters);
    assert_eq!(
        on.patterns(),
        [
            pattern("110"),
            pattern("010"),
            pattern("101"),
            pattern("001")
        ]
    );
    assert_eq!(off.patterns(), patterns);
    assert_eq!(off.summary().pattern_count, 5);
    // The report is made the same way: the same statuses over the same
    // representatives, and what the final patterns detect.
    assert_eq!(off.statuses(), on.statuses());
    assert_eq!(
        with_status(&off, is_redundant),
        BTreeSet::from([yt3_0]),
        "the consensus term is the one representative without a test"
    );
    assert_eq!(
        detected_by(&netlist, off.patterns()),
        with_status(&off, |status| status == Status::Detected)
    );
}

#[test]
fn without_compaction_the_patterns_are_the_tests_in_target_order() {
    let mut dispensable = false;
    for (name, netlist) in circuits() {
        for fill in [Fill::Zero, Fill::Random(0)] {
            let test_set = Flow::new(&netlist).fill(fill).compaction(false).run();
            let patterns = test_set.patterns();
            // One binary pattern per test, and as many as cubes.
            assert!(
                patterns
                    .iter()
                    .all(|pattern| pattern.values().iter().all(|value| value.is_known())),
                "{name}"
            );
            assert_eq!(test_set.counters().cubes, patterns.len(), "{name}");
            assert_eq!(test_set.summary().pattern_count, patterns.len(), "{name}");
            assert!(patterns.len() <= test_set.counters().targets, "{name}");
            // Every testable representative is still detected, and no
            // other: compaction never found a test.
            let testable = &representatives(&netlist) - &with_status(&test_set, is_redundant);
            assert_eq!(
                with_status(&test_set, is_aborted),
                BTreeSet::new(),
                "{name}"
            );
            assert_eq!(detected_by(&netlist, patterns), testable, "{name}");
        }

        // With every X read as 0, the patterns are what a generator and a
        // simulator make on their own: each test of a target no pattern
        // so far detects, completed and kept when the simulator confirms
        // the target, in target order.
        let test_set = Flow::new(&netlist).fill(Fill::Zero).compaction(false).run();
        let representatives: Vec<StuckAtFault> =
            CollapsedFaults::new(&netlist).representatives().to_vec();
        let mut simulator = FaultSimulator::with_faults(&netlist, representatives.iter().copied());
        let mut atpg = Atpg::new(&netlist);
        let mut expected = Vec::new();
        let mut targets = 0;
        for &fault in &representatives {
            if simulator.detected(fault) {
                continue;
            }
            targets += 1;
            if let AtpgOutcome::Detected(test) = atpg.generate(fault) {
                let completed = Pattern::new(
                    test.values()
                        .iter()
                        .map(|&value| {
                            if value == Tri::Unknown {
                                Tri::Zero
                            } else {
                                value
                            }
                        })
                        .collect::<Vec<_>>(),
                );
                simulator
                    .simulate(std::slice::from_ref(&completed))
                    .expect("a test holds one value per combinational input");
                if simulator.detected(fault) {
                    expected.push(completed);
                }
            }
        }
        assert_eq!(test_set.patterns(), expected, "{name}");
        assert_eq!(
            (test_set.counters().targets, test_set.counters().cubes),
            (targets, expected.len()),
            "{name}"
        );
        assert_eq!(test_set.counters().generator, atpg.statistics(), "{name}");
        dispensable |= compact(&netlist, &expected).unwrap().len() < expected.len();
    }
    assert!(
        dispensable,
        "no circuit has a pattern the reverse-order pass would drop"
    );
}
