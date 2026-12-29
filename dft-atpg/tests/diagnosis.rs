//! Diagnosis of failing responses, checked against a truth-table oracle.
//!
//! Provenance: original construction. Every circuit comes from
//! `tests/common`, and every injected response comes from
//! `injected_tables` there: plain two-valued words over every binary
//! input vector, with the injected faults forced where their site is
//! written or read. It never calls `FaultSimulator`. The identical
//! groups, the expected scores and the known part of a cut log are
//! computed here from those tables, and the expected values of the X test
//! are worked by hand beside them.

mod common;

use std::collections::BTreeSet;

use common::{
    arbiter, circuits, injected_tables, random_patterns, raw_faults, ripple_adder, scan_counter,
    selector,
};
use dft_atpg::atpg::Flow;
use dft_atpg::diagnosis::{
    Candidate, ChainOrder, ChainOrderError, Diagnoser, Diagnosis, Failure, FailureLog, LogError,
    Observation, SetupError,
};
use dft_atpg::fault::{
    CollapsedFaults, FaultSite, GateKind, Netlist, NetlistBuilder, ScanCellId, StuckAtFault,
};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{Pattern, SimulationError, Tri};

/// One failure as the oracle sees it: the pattern, and the observation
/// pin by its index in `Netlist::combinational_outputs`.
type Point = (usize, usize);

/// The three counts of one class: matched, missed and extra.
type Score = (u64, u64, u64);

/// Every binary input vector as a pattern: input `index` is bit `index`
/// of the vector, as `common::input_word` numbers them.
fn every_vector(netlist: &Netlist) -> Vec<Pattern> {
    let inputs = netlist.combinational_inputs().len();
    assert!(inputs <= 6, "a truth table holds at most six inputs");
    (0..1usize << inputs)
        .map(|vector| {
            Pattern::new(
                (0..inputs)
                    .map(|index| bit(vector, index))
                    .collect::<Vec<_>>(),
            )
        })
        .collect()
}

fn bit(vector: usize, index: usize) -> Tri {
    if vector >> index & 1 == 1 {
        Tri::One
    } else {
        Tri::Zero
    }
}

/// The binary input vector a pattern holds.
fn vector(pattern: &Pattern) -> usize {
    pattern
        .values()
        .iter()
        .enumerate()
        .map(|(index, &value)| match value {
            Tri::Zero => 0,
            Tri::One => 1 << index,
            Tri::Unknown => panic!("the oracle takes binary patterns alone"),
        })
        .fold(0, |vector, value| vector | value)
}

/// The response of the netlist with `faults` injected: a word per
/// observation pin, one bit per binary input vector.
fn response(netlist: &Netlist, faults: &[StuckAtFault]) -> Vec<u64> {
    injected_tables(netlist, faults)
}

/// The points where `faults`, injected together, change a good value at
/// an observation pin, in (pattern, pin) order.
fn failures(netlist: &Netlist, faults: &[StuckAtFault], patterns: &[Pattern]) -> BTreeSet<Point> {
    let good = response(netlist, &[]);
    let faulty = response(netlist, faults);
    patterns
        .iter()
        .enumerate()
        .flat_map(|(pattern, _)| (0..good.len()).map(move |pin| (pattern, pin)))
        .filter(|&(pattern, pin)| (good[pin] ^ faulty[pin]) >> vector(&patterns[pattern]) & 1 == 1)
        .collect()
}

/// One equivalence class as the oracle sees it.
struct Class {
    /// The fault that names the class.
    canonical: StuckAtFault,
    /// Every raw fault of the class, in raw order.
    members: Vec<StuckAtFault>,
    /// Where the class changes a good value.
    failures: BTreeSet<Point>,
}

/// The classes of the netlist in class order, each checked to give all
/// its raw faults one response. A class stands where its first raw fault
/// stands.
fn oracle_classes(netlist: &Netlist, patterns: &[Pattern]) -> Vec<Class> {
    let raw = raw_faults(netlist);
    let raw_index = |fault: StuckAtFault| {
        raw.iter()
            .position(|&other| other == fault)
            .expect("a fault of the universe")
    };
    let collapsed = CollapsedFaults::new(netlist);
    let mut grouped: Vec<(usize, StuckAtFault, Vec<StuckAtFault>)> = Vec::new();
    for &fault in &raw {
        let canonical = collapsed.mapping(fault).equivalence_class;
        match grouped.iter_mut().find(|(_, class, _)| *class == canonical) {
            Some((_, _, members)) => members.push(fault),
            None => grouped.push((raw_index(fault), canonical, vec![fault])),
        }
    }
    grouped.sort_by_key(|(first, _, _)| *first);
    grouped
        .into_iter()
        .map(|(first, canonical, members)| {
            assert_eq!(
                first,
                members.iter().map(|&fault| raw_index(fault)).min().unwrap()
            );
            for &member in &members {
                assert_eq!(
                    response(netlist, &[member]),
                    response(netlist, &[canonical]),
                    "{member:?} is not equivalent to {canonical:?}"
                );
            }
            Class {
                canonical,
                members,
                failures: failures(netlist, &[canonical], patterns),
            }
        })
        .collect()
}

/// The score of a class that predicts `predicted`, against the failures
/// `seen`, over the points where `known` holds.
fn score(
    predicted: &BTreeSet<Point>,
    seen: &BTreeSet<Point>,
    known: &dyn Fn(Point) -> bool,
) -> Score {
    let matched = seen
        .iter()
        .filter(|point| predicted.contains(*point))
        .count();
    let extra = predicted
        .iter()
        .filter(|&&point| known(point) && !seen.contains(&point))
        .count();
    (matched as u64, (seen.len() - matched) as u64, extra as u64)
}

/// The candidates the oracle expects for `seen`, best first: the index
/// of each class in `classes` and its score.
fn expected(
    classes: &[Class],
    seen: &BTreeSet<Point>,
    known: &dyn Fn(Point) -> bool,
) -> Vec<(usize, Score)> {
    let mut expected: Vec<(usize, Score)> = classes
        .iter()
        .enumerate()
        .map(|(index, class)| (index, score(&class.failures, seen, known)))
        .filter(|(_, (matched, _, _))| *matched > 0)
        .collect();
    expected.sort_by_key(|&(index, (_, missed, extra))| (missed + extra, missed, index));
    expected
}

/// Checks the whole ranking of `diagnosis` against the oracle.
fn check_ranking(
    diagnosis: &Diagnosis,
    classes: &[Class],
    seen: &BTreeSet<Point>,
    known: &dyn Fn(Point) -> bool,
    limit: usize,
) {
    let expected = expected(classes, seen, known);
    assert_eq!(diagnosis.failures(), seen.len());
    assert_eq!(diagnosis.candidates(), expected.len());
    assert_eq!(
        diagnosis.exact(),
        expected
            .iter()
            .filter(|(_, (_, missed, extra))| missed + extra == 0)
            .count()
    );
    assert_eq!(
        diagnosis.ranked().len(),
        expected.len().min(limit),
        "the ranking is not the first {limit} candidates"
    );
    assert_eq!(
        diagnosis.candidates_cut(),
        expected.len().saturating_sub(limit)
    );
    for (candidate, (index, score)) in diagnosis.ranked().iter().zip(&expected) {
        assert_eq!(candidate.equivalent_faults, classes[*index].members);
        assert_eq!(
            (candidate.matched, candidate.missed, candidate.extra),
            *score,
            "{:?}",
            classes[*index].canonical
        );
    }
}

/// Returns the candidate whose class holds `fault`, if it is ranked.
fn candidate_of<'d>(diagnosis: &'d Diagnosis<'_>, fault: StuckAtFault) -> Option<&'d Candidate> {
    diagnosis
        .ranked()
        .iter()
        .find(|candidate| candidate.equivalent_faults.contains(&fault))
}

/// One chain holding every scan cell of the netlist in cell order, so
/// that a point's pin is also its place in the log order.
fn one_chain(netlist: &Netlist) -> ChainOrder {
    ChainOrder::new(vec![netlist.scan_cells().collect()])
}

/// The failure at `point` of a netlist diagnosed through [`one_chain`].
fn failure(netlist: &Netlist, (pattern, pin): Point) -> Failure {
    let outputs = netlist.primary_outputs().len();
    let observation = if pin < outputs {
        Observation::Output { index: pin }
    } else {
        Observation::Scan {
            chain: 0,
            position: pin - outputs,
        }
    };
    Failure {
        pattern,
        observation,
    }
}

/// A complete log holding the failures `seen` on every pattern, in the
/// order `failures` gives.
fn complete(netlist: &Netlist, patterns: &[Pattern], seen: &BTreeSet<Point>) -> FailureLog {
    FailureLog {
        applied: (0..patterns.len()).collect(),
        failures: seen.iter().map(|&point| failure(netlist, point)).collect(),
        cut_after: None,
    }
}

/// A log cut after the first `cut` of the failures `seen`, which is in
/// (pattern, pin) order.
fn cut(netlist: &Netlist, patterns: &[Pattern], seen: &[Point], cut: usize) -> FailureLog {
    FailureLog {
        applied: (0..patterns.len()).collect(),
        failures: seen[..cut]
            .iter()
            .map(|&point| failure(netlist, point))
            .collect(),
        cut_after: Some(cut),
    }
}

#[test]
fn every_detected_fault_ranks_its_class_first_on_the_log_of_its_own_failures() {
    for (name, netlist) in circuits() {
        let patterns = every_vector(&netlist);
        let mut diagnoser = Diagnoser::new(&netlist, &patterns, &one_chain(&netlist)).unwrap();
        let classes = oracle_classes(&netlist, &patterns);
        for fault in raw_faults(&netlist) {
            let seen = failures(&netlist, &[fault], &patterns);
            let diagnosis = diagnoser
                .diagnose(&complete(&netlist, &patterns, &seen), usize::MAX)
                .unwrap();
            check_ranking(&diagnosis, &classes, &seen, &|_| true, usize::MAX);
            let Some(first) = diagnosis.ranked().first() else {
                assert!(
                    seen.is_empty(),
                    "{name}: {fault:?} is detected and ranks nothing"
                );
                continue;
            };
            // The class of the fault ranks first: it is an exact candidate,
            // and the best candidate is exact too, so the two tie.
            let own = candidate_of(&diagnosis, fault)
                .unwrap_or_else(|| panic!("{name}: {fault:?} does not rank first"));
            assert_eq!(
                (own.matched, own.missed, own.extra),
                (seen.len() as u64, 0, 0),
                "{name}: {fault:?}"
            );
            assert_eq!(first.missed + first.extra, 0, "{name}: {fault:?}");
            for candidate in diagnosis
                .ranked()
                .iter()
                .take_while(|candidate| candidate.missed + candidate.extra == 0)
            {
                for &member in &candidate.equivalent_faults {
                    assert_eq!(
                        response(&netlist, &[member]),
                        response(&netlist, &[fault]),
                        "{name}: {member:?} ties with {fault:?} but responds differently"
                    );
                }
            }
            let identical = classes
                .iter()
                .filter(|class| {
                    response(&netlist, &[class.canonical]) == response(&netlist, &[fault])
                })
                .count();
            assert_eq!(diagnosis.exact(), identical, "{name}: {fault:?}");
            assert_eq!(
                (diagnosis.applied(), diagnosis.failures()),
                (patterns.len(), seen.len())
            );
            assert!(!diagnosis.log_cut());
            assert_eq!(diagnosis.candidates_cut(), 0);
        }
    }
}

#[test]
fn the_circuits_hold_a_dominated_class_with_a_response_of_its_own() {
    let mut dominated = 0;
    for (name, netlist) in circuits() {
        let patterns = every_vector(&netlist);
        let classes = oracle_classes(&netlist, &patterns);
        let mut diagnoser = Diagnoser::new(&netlist, &patterns, &one_chain(&netlist)).unwrap();
        for mapping in CollapsedFaults::new(&netlist).mappings() {
            let (own, representative) = (mapping.fault, mapping.representative);
            if own != mapping.equivalence_class || representative == own {
                continue;
            }
            let seen = failures(&netlist, &[own], &patterns);
            if seen.is_empty()
                || response(&netlist, &[own]) == response(&netlist, &[representative])
            {
                continue;
            }
            dominated += 1;
            let diagnosis = diagnoser
                .diagnose(&complete(&netlist, &patterns, &seen), usize::MAX)
                .unwrap();
            let own_candidate = candidate_of(&diagnosis, own).unwrap();
            assert_eq!(
                (
                    own_candidate.matched,
                    own_candidate.missed,
                    own_candidate.extra
                ),
                (seen.len() as u64, 0, 0),
                "{name}: {own:?}"
            );
            assert_eq!(
                diagnosis.ranked()[0].missed + diagnosis.ranked()[0].extra,
                0
            );
            check_ranking(&diagnosis, &classes, &seen, &|_| true, usize::MAX);
            if let Some(candidate) = candidate_of(&diagnosis, representative) {
                assert!(
                    candidate.missed + candidate.extra > 0,
                    "{name}: {representative:?} dominates {own:?} but is not its response"
                );
            }
        }
    }
    assert!(
        dominated > 0,
        "no circuit holds a dominated class with a response of its own"
    );
}

#[test]
fn a_cut_log_keeps_the_true_fault_and_counting_what_came_after_as_passes_loses_it() {
    for (name, netlist) in circuits() {
        let patterns = every_vector(&netlist);
        let classes = oracle_classes(&netlist, &patterns);
        let mut diagnoser = Diagnoser::new(&netlist, &patterns, &one_chain(&netlist)).unwrap();
        for fault in raw_faults(&netlist) {
            let seen: Vec<Point> = failures(&netlist, &[fault], &patterns)
                .into_iter()
                .collect();
            for kept in 1..seen.len() {
                let cut_log = cut(&netlist, &patterns, &seen, kept);
                let diagnosis = diagnoser.diagnose(&cut_log, usize::MAX).unwrap();
                assert!(
                    diagnosis.log_cut(),
                    "{name}: {fault:?}: a cut log is not reported as cut"
                );
                let last = seen[kept - 1];
                let known: BTreeSet<Point> = seen[..kept].iter().copied().collect();
                check_ranking(
                    &diagnosis,
                    &classes,
                    &known,
                    &|point| point <= last,
                    usize::MAX,
                );
                let candidate = candidate_of(&diagnosis, fault).unwrap_or_else(|| {
                    panic!("{name}: {fault:?}: a log cut after {kept} failures lost the true fault")
                });
                assert_eq!(
                    (candidate.matched, candidate.missed, candidate.extra),
                    (kept as u64, 0, 0),
                    "{name}: {fault:?}: cut after {kept}"
                );

                // The control: the same failures as a complete log, which
                // is the cut log read as if what came after the cut had
                // passed. The true fault then predicts failures nobody
                // saw and is no longer exact.
                let as_passes = FailureLog {
                    cut_after: None,
                    ..cut_log
                };
                let diagnosis = diagnoser.diagnose(&as_passes, usize::MAX).unwrap();
                assert!(!diagnosis.log_cut());
                let candidate = candidate_of(&diagnosis, fault).unwrap();
                assert_eq!(
                    (candidate.matched, candidate.missed, candidate.extra),
                    (kept as u64, 0, (seen.len() - kept) as u64),
                    "{name}: {fault:?}: the failures after the cut are not passes"
                );
            }
        }
    }
}

#[test]
fn unlisted_scan_cells_do_not_affect_the_ranking() {
    let netlist = scan_counter();
    let patterns = every_vector(&netlist);
    let classes = oracle_classes(&netlist, &patterns);
    // Holding en at 0 changes the carry output and both scan cells.
    let fault = FaultSite::Stem(netlist.combinational_inputs()[0]).stuck_at(false);
    let injected = failures(&netlist, &[fault], &patterns);

    for (order, observed_pins) in [
        (ChainOrder::new(vec![vec![ScanCellId(0)]]), 2),
        (ChainOrder::none(), 1),
    ] {
        let seen: BTreeSet<_> = injected
            .iter()
            .copied()
            .filter(|&(_, pin)| pin < observed_pins)
            .collect();
        assert!(!seen.is_empty());
        assert!(seen.len() < injected.len());
        let last = *seen.last().unwrap();
        let mut log = complete(&netlist, &patterns, &seen);
        let mut diagnoser = Diagnoser::new(&netlist, &patterns, &order).unwrap();

        for cut_after in [None, Some(seen.len())] {
            log.cut_after = cut_after;
            let diagnosis = diagnoser.diagnose(&log, usize::MAX).unwrap();
            assert_eq!(diagnosis.log_cut(), cut_after.is_some());
            let own = candidate_of(&diagnosis, fault).unwrap();
            assert_eq!(
                (own.matched, own.missed, own.extra),
                (seen.len() as u64, 0, 0),
                "{order:?}, cut after {cut_after:?}"
            );
            check_ranking(
                &diagnosis,
                &classes,
                &seen,
                &|point| point.1 < observed_pins && (cut_after.is_none() || point <= last),
                usize::MAX,
            );
        }
    }
}

#[test]
fn a_log_no_single_fault_explains_reports_that_no_candidate_matches_exactly() {
    let mut unexplained = 0;
    for (name, netlist) in circuits() {
        let patterns = every_vector(&netlist);
        let classes = oracle_classes(&netlist, &patterns);
        let detected: Vec<StuckAtFault> = classes
            .iter()
            .filter(|class| !class.failures.is_empty())
            .map(|class| class.canonical)
            .collect();
        let mut diagnoser = Diagnoser::new(&netlist, &patterns, &one_chain(&netlist)).unwrap();
        'pairs: for (index, &one) in detected.iter().enumerate() {
            for &two in &detected[index + 1..] {
                let seen = failures(&netlist, &[one, two], &patterns);
                // A pair whose response differs from every single fault's,
                // as the oracle sees it: masking can make a pair look like
                // one fault.
                if classes.iter().any(|class| class.failures == seen) {
                    continue;
                }
                unexplained += 1;
                let diagnosis = diagnoser
                    .diagnose(&complete(&netlist, &patterns, &seen), usize::MAX)
                    .unwrap();
                assert_eq!(diagnosis.exact(), 0, "{name}: {one:?} and {two:?}");
                assert!(diagnosis
                    .ranked()
                    .iter()
                    .all(|candidate| candidate.missed + candidate.extra > 0));
                check_ranking(&diagnosis, &classes, &seen, &|_| true, usize::MAX);
                assert!(diagnosis.json().contains("\"exact_candidates\": 0"));
                break 'pairs;
            }
        }
    }
    assert!(
        unexplained > 0,
        "no circuit holds two faults that no single fault explains"
    );
}

#[test]
fn an_unknown_name_in_the_log_is_a_typed_error() {
    let netlist = ripple_adder(2);
    let patterns = every_vector(&netlist);
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none()).unwrap();
    let output = |pattern: usize, index: usize| Failure {
        pattern,
        observation: Observation::Output { index },
    };
    let log = |applied: &[usize], failures: Vec<Failure>, cut_after: Option<usize>| FailureLog {
        applied: applied.to_vec(),
        failures,
        cut_after,
    };
    let cases = [
        (
            log(&[0, 32], vec![], None),
            LogError::UnknownAppliedPattern {
                index: 1,
                pattern: 32,
            },
        ),
        (
            log(&[3, 1, 3], vec![], None),
            LogError::RepeatedPattern {
                index: 2,
                pattern: 3,
            },
        ),
        (
            log(&[0], vec![output(1, 0)], None),
            LogError::UnappliedPattern {
                failure: 0,
                pattern: 1,
            },
        ),
        (
            log(&[0, 1], vec![output(32, 0)], None),
            LogError::UnknownPattern {
                failure: 0,
                pattern: 32,
            },
        ),
        (
            log(&[0], vec![output(0, 3)], None),
            LogError::UnknownOutput {
                failure: 0,
                output: 3,
            },
        ),
        (
            log(&[0, 1], vec![output(1, 0), output(1, 0)], None),
            LogError::UnorderedFailure { failure: 1 },
        ),
        (
            log(&[0, 1], vec![output(1, 2), output(1, 1)], None),
            LogError::UnorderedFailure { failure: 1 },
        ),
        (
            log(&[0, 1], vec![output(1, 0), output(0, 0)], None),
            LogError::UnorderedFailure { failure: 1 },
        ),
        (
            log(&[0, 1], vec![output(0, 0), output(1, 0)], Some(1)),
            LogError::BeyondCut {
                cut_after: 1,
                failures: 2,
            },
        ),
    ];
    for (log, error) in cases {
        assert_eq!(diagnoser.diagnose(&log, 8), Err(error.clone()), "{log:?}");
    }
    assert_eq!(
        LogError::UnknownOutput {
            failure: 0,
            output: 3
        }
        .to_string(),
        "failure 0 names primary output 3, which the netlist does not have"
    );

    // Two chains of one cell each: the log order is the primary output,
    // then chain 0, then chain 1.
    let netlist = scan_counter();
    let patterns = every_vector(&netlist);
    let chains = ChainOrder::new(vec![vec![ScanCellId(0)], vec![ScanCellId(1)]]);
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &chains).unwrap();
    let scan = |pattern: usize, chain: usize, position: usize| Failure {
        pattern,
        observation: Observation::Scan { chain, position },
    };
    let cases = [
        (
            log(&[0], vec![scan(0, 2, 0)], None),
            LogError::UnknownChain {
                failure: 0,
                chain: 2,
            },
        ),
        (
            log(&[0], vec![scan(0, 0, 1)], None),
            LogError::UnknownPosition {
                failure: 0,
                chain: 0,
                position: 1,
            },
        ),
        (
            log(&[0], vec![scan(0, 1, 0), scan(0, 0, 0)], None),
            LogError::UnorderedFailure { failure: 1 },
        ),
    ];
    for (log, error) in cases {
        assert_eq!(diagnoser.diagnose(&log, 8), Err(error), "{log:?}");
    }
}

#[test]
fn a_diagnoser_refuses_what_does_not_fit_the_netlist() {
    let netlist = scan_counter();
    let patterns = every_vector(&netlist);
    let mut short = patterns.clone();
    short[1] = Pattern::new([Tri::Zero, Tri::Zero]);
    assert_eq!(
        Diagnoser::new(&netlist, &short, &ChainOrder::none()).err(),
        Some(SetupError::Pattern(SimulationError::PatternLength {
            pattern: 1,
            expected: 3,
            found: 2,
        }))
    );
    assert_eq!(
        Diagnoser::new(
            &netlist,
            &patterns,
            &ChainOrder::new(vec![vec![ScanCellId(2)]])
        )
        .err(),
        Some(SetupError::UnknownCell {
            chain: 0,
            position: 0,
            cell: ScanCellId(2),
        })
    );
    assert_eq!(
        Diagnoser::new(
            &netlist,
            &patterns,
            &ChainOrder::new(vec![
                vec![ScanCellId(1)],
                vec![ScanCellId(0), ScanCellId(1)]
            ])
        )
        .err(),
        Some(SetupError::RepeatedCell {
            cell: ScanCellId(1),
            first: (0, 0),
            again: (1, 1),
        })
    );
}

#[test]
fn an_empty_log_or_a_passing_log_returns_no_candidates() {
    let netlist = arbiter();
    let patterns = every_vector(&netlist);
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none()).unwrap();
    let empty = FailureLog {
        applied: vec![],
        failures: vec![],
        cut_after: None,
    };
    let diagnosis = diagnoser.diagnose(&empty, 8).unwrap();
    assert_eq!(
        (
            diagnosis.applied(),
            diagnosis.failures(),
            diagnosis.candidates()
        ),
        (0, 0, 0)
    );
    assert!(diagnosis.ranked().is_empty());
    assert_eq!(
        diagnosis.json(),
        concat!(
            "{\n",
            "  \"schema\": \"dft-atpg/diagnosis/1\",\n",
            "  \"applied\": 0,\n",
            "  \"failures\": 0,\n",
            "  \"log_cut\": false,\n",
            "  \"candidates\": 0,\n",
            "  \"exact_candidates\": 0,\n",
            "  \"candidates_cut\": 0,\n",
            "  \"ranked\": []\n",
            "}\n",
        )
    );
    let passing = FailureLog {
        applied: (0..patterns.len()).collect(),
        failures: vec![],
        cut_after: None,
    };
    assert_eq!(diagnoser.diagnose(&passing, 8).unwrap().candidates(), 0);
    let before_any = FailureLog {
        applied: (0..patterns.len()).collect(),
        failures: vec![],
        cut_after: Some(0),
    };
    let diagnosis = diagnoser.diagnose(&before_any, 8).unwrap();
    assert!(diagnosis.log_cut());
    assert_eq!(diagnosis.candidates(), 0);
}

#[test]
fn two_runs_give_the_same_bytes_and_the_limit_bounds_the_ranking() {
    let netlist = selector();
    let patterns = every_vector(&netlist);
    let classes = oracle_classes(&netlist, &patterns);
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none()).unwrap();
    // A log cut after its first failure: every class that predicts that
    // failure and nothing before it ties for first.
    let fault = raw_faults(&netlist)
        .into_iter()
        .find(|fault| !failures(&netlist, &[*fault], &patterns).is_empty())
        .unwrap();
    let seen: Vec<Point> = failures(&netlist, &[fault], &patterns)
        .into_iter()
        .collect();
    let log = cut(&netlist, &patterns, &seen, 1);
    let limit = 5;
    let once = diagnoser.diagnose(&log, limit).unwrap();
    let twice = diagnoser.diagnose(&log, limit).unwrap();
    assert_eq!(once, twice);
    assert_eq!(once.json(), twice.json());
    assert!(
        once.candidates() > limit,
        "the log ties too few classes to cut"
    );
    assert!(once.log_cut());
    assert_eq!(once.ranked().len(), limit);
    assert_eq!(once.candidates_cut(), once.candidates() - limit);
    assert_eq!(once.json().matches("\"matched\":").count(), limit);
    let first = seen[0];
    let known = BTreeSet::from([first]);
    check_ranking(&once, &classes, &known, &|point| point <= first, limit);
    let whole = diagnoser.diagnose(&log, usize::MAX).unwrap();
    assert_eq!(whole.candidates_cut(), 0);
    assert_eq!(
        whole.json().matches("\"matched\":").count(),
        whole.candidates()
    );
    assert!(whole.json().len() > once.json().len());
    assert_eq!(
        diagnoser.diagnose(&log, 0).unwrap().candidates_cut(),
        whole.candidates()
    );
}

#[test]
fn the_json_has_a_fixed_shape() {
    let mut builder = NetlistBuilder::new();
    let (a, b, y) = (builder.net("a"), builder.net("b"), builder.net("y"));
    builder.add_primary_input(a);
    builder.add_primary_input(b);
    builder.add_gate(GateKind::And, y, &[a, b]);
    builder.add_primary_output(y);
    let netlist = builder.build().unwrap();
    let patterns = every_vector(&netlist);
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none()).unwrap();
    // `a` stuck at 1 fails `10` alone, which is pattern 2: the stem and
    // the gate input are one class and rank first. `y` stuck at 1 matches
    // that failure and predicts two more nobody saw, so it ranks second.
    // Nothing else matches.
    let log = FailureLog {
        applied: vec![0, 1, 2, 3],
        failures: vec![Failure {
            pattern: 2,
            observation: Observation::Output { index: 0 },
        }],
        cut_after: None,
    };
    let diagnosis = diagnoser.diagnose(&log, 8).unwrap();
    assert_eq!(
        diagnosis.json(),
        concat!(
            "{\n",
            "  \"schema\": \"dft-atpg/diagnosis/1\",\n",
            "  \"applied\": 4,\n",
            "  \"failures\": 1,\n",
            "  \"log_cut\": false,\n",
            "  \"candidates\": 2,\n",
            "  \"exact_candidates\": 1,\n",
            "  \"candidates_cut\": 0,\n",
            "  \"ranked\": [\n",
            "    {\n",
            "      \"matched\": 1,\n",
            "      \"missed\": 0,\n",
            "      \"extra\": 0,\n",
            "      \"equivalent_faults\": [\n",
            "        {\"stuck_at\": 1, \"site\": \"stem\", \"net\": \"a\"},\n",
            "        {\"stuck_at\": 1, \"site\": \"pin\", \"net\": \"a\", \"pin\": 0, \"reader\": \"input 0 of gate 0\"}\n",
            "      ]\n",
            "    },\n",
            "    {\n",
            "      \"matched\": 1,\n",
            "      \"missed\": 0,\n",
            "      \"extra\": 2,\n",
            "      \"equivalent_faults\": [\n",
            "        {\"stuck_at\": 1, \"site\": \"stem\", \"net\": \"y\"},\n",
            "        {\"stuck_at\": 1, \"site\": \"pin\", \"net\": \"y\", \"pin\": 2, \"reader\": \"primary output 0\"}\n",
            "      ]\n",
            "    }\n",
            "  ]\n",
            "}\n",
        )
    );
}

#[test]
fn a_net_name_is_escaped_in_the_json() {
    let mut builder = NetlistBuilder::new();
    let (a, y) = (builder.net("a\"b\\c"), builder.net("y"));
    builder.add_primary_input(a);
    builder.add_gate(GateKind::Buf, y, &[a]);
    builder.add_primary_output(y);
    let netlist = builder.build().unwrap();
    let patterns = every_vector(&netlist);
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none()).unwrap();
    // The buffer carries the fault of its input across: `a` stuck at 0
    // fails the pattern `1` at `y`, and the stem and the pin are one class
    // with the output's.
    let log = FailureLog {
        applied: vec![0, 1],
        failures: vec![Failure {
            pattern: 1,
            observation: Observation::Output { index: 0 },
        }],
        cut_after: None,
    };
    let json = diagnoser.diagnose(&log, 8).unwrap().json();
    assert!(json.contains("{\"stuck_at\": 0, \"site\": \"stem\", \"net\": \"a\\\"b\\\\c\"}"));
}

#[test]
fn a_point_predicted_as_x_is_neither_a_failure_nor_a_pass() {
    // `y = a AND b`, observed. Its classes are every stuck-at-0 fault of
    // the gate, which the controlling input holds together, and three
    // pairs of a stuck-at-1 stem with its single pin: `a`, `b` and `y`.
    let mut builder = NetlistBuilder::new();
    let (a, b, y) = (builder.net("a"), builder.net("b"), builder.net("y"));
    builder.add_primary_input(a);
    builder.add_primary_input(b);
    builder.add_gate(GateKind::And, y, &[a, b]);
    builder.add_primary_output(y);
    let netlist = builder.build().unwrap();
    let known = |a: bool, b: bool| {
        Pattern::new([
            if a { Tri::One } else { Tri::Zero },
            if b { Tri::One } else { Tri::Zero },
        ])
    };
    // The good `y` on the patterns: 0, 0, 0, X and 1.
    let patterns = [
        Pattern::new([Tri::Unknown, Tri::Zero]),
        known(true, false),
        known(false, false),
        Pattern::new([Tri::Unknown, Tri::One]),
        known(true, true),
    ];
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none()).unwrap();
    let log = |failures: &[usize]| FailureLog {
        applied: vec![0, 1, 2, 3, 4],
        failures: failures
            .iter()
            .map(|&pattern| Failure {
                pattern,
                observation: Observation::Output { index: 0 },
            })
            .collect(),
        cut_after: None,
    };
    let counts = |diagnosis: &Diagnosis, fault: StuckAtFault| {
        let candidate = candidate_of(diagnosis, fault).unwrap();
        (candidate.matched, candidate.missed, candidate.extra)
    };
    let (a1, b1, y1) = (
        FaultSite::Stem(a).stuck_at(true),
        FaultSite::Stem(b).stuck_at(true),
        FaultSite::Stem(y).stuck_at(true),
    );

    // `y` stuck at 1 fails every pattern whose good `y` is 0: patterns 0,
    // 1 and 2. `b` stuck at 1 predicts pattern 1, where its `y` is 1, and
    // pattern 0, where the good `y` is 0 and its own is X: that failure is
    // seen but not predicted. So it matches one failure and misses two.
    let diagnosis = diagnoser.diagnose(&log(&[0, 1, 2]), 8).unwrap();
    assert_eq!(counts(&diagnosis, y1), (3, 0, 0));
    assert_eq!(counts(&diagnosis, b1), (1, 2, 0));
    assert_eq!(candidate_of(&diagnosis, a1), None);
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (2, 1));

    // `b` stuck at 1 fails pattern 1 alone: on pattern 0 its `y` is X, and
    // the pass there is neither predicted nor extra. `y` stuck at 1 matches
    // that failure too and predicts patterns 0 and 2 besides.
    let diagnosis = diagnoser.diagnose(&log(&[1]), 8).unwrap();
    assert_eq!(counts(&diagnosis, b1), (1, 0, 0));
    assert_eq!(counts(&diagnosis, y1), (1, 0, 2));
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (2, 1));

    // A failure on pattern 3, where the good `y` is X, is predicted by no
    // fault: no candidate matches exactly.
    let diagnosis = diagnoser.diagnose(&log(&[1, 3]), 8).unwrap();
    assert_eq!(counts(&diagnosis, b1), (1, 1, 0));
    assert_eq!(counts(&diagnosis, y1), (1, 1, 2));
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (2, 0));
}

#[test]
fn every_detected_fault_ranks_first_across_several_batches() {
    let netlist = selector();
    let mut patterns = every_vector(&netlist);
    patterns.extend(random_patterns(&netlist, 11, 40, false));
    assert_eq!(patterns.len(), 104);
    let classes = oracle_classes(&netlist, &patterns);
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none()).unwrap();
    for fault in raw_faults(&netlist) {
        let seen: Vec<Point> = failures(&netlist, &[fault], &patterns)
            .into_iter()
            .collect();
        let whole: BTreeSet<Point> = seen.iter().copied().collect();
        let diagnosis = diagnoser
            .diagnose(&complete(&netlist, &patterns, &whole), usize::MAX)
            .unwrap();
        check_ranking(&diagnosis, &classes, &whole, &|_| true, usize::MAX);
        if !seen.is_empty() {
            let own = candidate_of(&diagnosis, fault).unwrap();
            assert_eq!(
                (own.matched, own.missed, own.extra),
                (seen.len() as u64, 0, 0),
                "{fault:?}"
            );
            assert_eq!(
                diagnosis.ranked()[0].missed + diagnosis.ranked()[0].extra,
                0
            );
        }
        // Cut so that the last kept failure is the last of the first batch
        // and then the first of the second: the known part ends on either
        // side of the batch boundary.
        let in_first = seen.iter().filter(|&&(pattern, _)| pattern < 64).count();
        for kept in [in_first, in_first + 1] {
            if kept == 0 || kept >= seen.len() {
                continue;
            }
            let diagnosis = diagnoser
                .diagnose(&cut(&netlist, &patterns, &seen, kept), usize::MAX)
                .unwrap();
            let last = seen[kept - 1];
            let known: BTreeSet<Point> = seen[..kept].iter().copied().collect();
            check_ranking(
                &diagnosis,
                &classes,
                &known,
                &|point| point <= last,
                usize::MAX,
            );
            assert!(
                candidate_of(&diagnosis, fault).is_some(),
                "{fault:?}: cut after {kept}"
            );
        }
    }
}

/// The design before scan. Its primary inputs are `clk`, `a` and `b`, and
/// its flip-flops `zeta`, `alpha` and `mid` were declared in that order,
/// so the design numbers the cells 0, 1 and 2 while the stitcher, which
/// orders them by name, numbers `alpha`, `mid` and `zeta`.
///
/// | Net | Function |
/// |---|---|
/// | `x` | `a XOR qz` |
/// | `da` | `qa` while `b` is 0 and `x` while it is 1 |
/// | `dm` | `qa AND qm` |
/// | `dz` | `x OR b` |
/// | `y` | `qm OR x` |
fn design() -> Design {
    let mut builder = DesignBuilder::new("unit");
    let clk = builder.net("clk");
    builder.add_primary_input(clk);
    let (a, b) = (builder.net("a"), builder.net("b"));
    builder.add_primary_input(a);
    builder.add_primary_input(b);
    let (qz, qa, qm) = (builder.net("qz"), builder.net("qa"), builder.net("qm"));
    let (x, da, dm, dz, y) = (
        builder.net("x"),
        builder.net("da"),
        builder.net("dm"),
        builder.net("dz"),
        builder.net("y"),
    );
    builder.add_gate(GateKind::Xor, x, &[a, qz]);
    builder.add_gate(GateKind::Mux, da, &[qa, x, b]);
    builder.add_gate(GateKind::And, dm, &[qa, qm]);
    builder.add_gate(GateKind::Or, dz, &[x, b]);
    builder.add_gate(GateKind::Or, y, &[qm, x]);
    builder.add_flip_flop("zeta", dz, qz, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("alpha", da, qa, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("mid", dm, qm, Clock::rising(clk), Reset::None);
    builder.add_primary_output(y);
    builder.build().unwrap()
}

/// The log of the failures `seen` on every pattern, as a tester writes
/// them for `design` stitched into `stitched`: a scan cell by the chain
/// and position its flip-flop holds in the chain map.
fn scanned_log(
    design: &Design,
    stitched: &Stitched,
    patterns: &[Pattern],
    seen: &BTreeSet<Point>,
) -> FailureLog {
    let netlist = design.netlist();
    let outputs = netlist.primary_outputs().len();
    // Where every cell of the design before scan stands in the log order,
    // and the chain and position a tester names it by.
    let mut places: Vec<Option<(usize, usize, usize)>> = vec![None; netlist.num_scan_cells()];
    let mut before = outputs;
    for (chain, map) in stitched.chain_map().chains().iter().enumerate() {
        for (position, &scanned) in map.flip_flops().iter().enumerate() {
            let name = stitched.design().flip_flop(scanned).name();
            let cell = netlist
                .scan_cells()
                .find(|&cell| design.flip_flop(cell).name() == name)
                .expect("the flip-flop of the design before scan");
            places[cell.index()] = Some((before + position, chain, position));
        }
        before += map.length();
    }
    let mut failures: Vec<(usize, usize, Failure)> = seen
        .iter()
        .map(|&(pattern, pin)| {
            if pin < outputs {
                return (
                    pattern,
                    pin,
                    Failure {
                        pattern,
                        observation: Observation::Output { index: pin },
                    },
                );
            }
            let (place, chain, position) = places[pin - outputs].expect("a cell of a chain");
            (
                pattern,
                place,
                Failure {
                    pattern,
                    observation: Observation::Scan { chain, position },
                },
            )
        })
        .collect();
    failures.sort_by_key(|&(pattern, place, _)| (pattern, place));
    FailureLog {
        applied: (0..patterns.len()).collect(),
        failures: failures
            .into_iter()
            .map(|(_, _, failure)| failure)
            .collect(),
        cut_after: None,
    }
}

#[test]
fn a_stitched_design_is_diagnosed_by_chain_and_position() {
    let design = design();
    let stitched = design.stitch(2).unwrap();
    let order = ChainOrder::from_stitched(&design, &stitched).unwrap();
    assert_eq!(
        order.chains(),
        &[vec![ScanCellId(1), ScanCellId(2)], vec![ScanCellId(0)]]
    );
    let patterns: Vec<Pattern> = Flow::new(design.netlist()).run().patterns().to_vec();
    assert!(
        patterns
            .iter()
            .all(|pattern| pattern.values().iter().all(|value| value.is_known())),
        "a tester drives a binary value on every input"
    );
    let netlist = design.netlist();
    let classes = oracle_classes(netlist, &patterns);
    let mut diagnoser = Diagnoser::new(netlist, &patterns, &order).unwrap();
    let mut diagnosed = 0;
    for fault in raw_faults(netlist) {
        let seen = failures(netlist, &[fault], &patterns);
        let log = scanned_log(&design, &stitched, &patterns, &seen);
        let diagnosis = diagnoser.diagnose(&log, usize::MAX).unwrap();
        check_ranking(&diagnosis, &classes, &seen, &|_| true, usize::MAX);
        if !seen.is_empty() {
            let own = candidate_of(&diagnosis, fault).unwrap();
            assert_eq!(
                (own.matched, own.missed, own.extra),
                (seen.len() as u64, 0, 0),
                "{fault:?}"
            );
            assert_eq!(
                diagnosis.ranked()[0].missed + diagnosis.ranked()[0].extra,
                0
            );
            diagnosed += 1;
        }
    }
    assert!(diagnosed > 0);

    // The data input of a cell is a pin too, and the JSON names its reader.
    let data_pin = netlist.pseudo_primary_outputs()[0];
    let data_fault = FaultSite::Pin(data_pin).stuck_at(false);
    let seen = failures(netlist, &[data_fault], &patterns);
    assert!(
        !seen.is_empty(),
        "the patterns detect the data input of cell 0 stuck at 0"
    );
    let log = scanned_log(&design, &stitched, &patterns, &seen);
    let json = diagnoser.diagnose(&log, usize::MAX).unwrap().json();
    assert!(
        json.contains(&format!(
            "\"site\": \"pin\", \"net\": \"dz\", \"pin\": {}, \"reader\": \"the data input of scan cell 0\"",
            data_pin.0
        )),
        "{json}"
    );

    // A design whose flip-flops have other names does not fit the chains.
    let mut builder = DesignBuilder::new("other");
    let clk = builder.net("clk");
    builder.add_primary_input(clk);
    let (d, q) = (builder.net("d"), builder.net("q"));
    builder.add_primary_input(d);
    builder.add_flip_flop("solo", d, q, Clock::rising(clk), Reset::None);
    let other = builder.build().unwrap();
    assert_eq!(
        ChainOrder::from_stitched(&other, &stitched),
        Err(ChainOrderError {
            chain: 0,
            position: 0,
            flip_flop: "alpha".to_owned(),
        })
    );
}
