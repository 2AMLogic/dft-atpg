//! Fault dictionaries, checked differentially against live diagnosis.
//!
//! Provenance: original construction. The reference is the live
//! `Diagnoser` and `TransitionDiagnoser`, which `diagnosis.rs` and
//! `transition_diagnosis.rs` check against truth-table oracles. Here every
//! log is diagnosed both ways and the two reports must be equal, byte for
//! byte as JSON. The logs come from the simulators' predictions of one or
//! two faults and from pseudo-random noise.

mod common;

#[path = "common/shift.rs"]
mod shift;

use common::{circuits, random_patterns};
use dft_atpg::diagnosis::{
    ChainOrder, Diagnoser, DictionaryError, Failure, FailureLog, LogError, Observation, SetupError,
    StuckAtDictionary, TransitionDiagnoser, TransitionDictionary, MAX_DICTIONARY_PATTERNS,
};
use dft_atpg::fault::{transition_faults, Netlist, ScanCellId, StuckAtFault};
use dft_atpg::sim::{
    FaultSimulator, LaunchOnShiftSimulator, LaunchScheme, Pattern, ShiftPattern,
    TransitionSimulator, Tri,
};
use shift::{counter, sieve, stitch, weave};

/// A small linear congruential generator, so that every run draws the
/// same logs.
struct Draw(u64);

impl Draw {
    fn below(&mut self, bound: usize) -> usize {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((self.0 >> 33) as usize) % bound
    }
}

/// Two chains over all but the last scan cell, the second in reverse, so
/// that log order differs from pin order and one cell is unobserved.
fn partial_order(netlist: &Netlist) -> ChainOrder {
    let cells: Vec<ScanCellId> = netlist.scan_cells().collect();
    let kept = &cells[..cells.len().saturating_sub(usize::from(cells.len() > 1))];
    let (first, second) = kept.split_at(kept.len() / 2);
    ChainOrder::new(vec![second.iter().rev().copied().collect(), first.to_vec()])
}

/// Every observed point in log order, as the log names it and as the
/// observation pin it is.
fn points(netlist: &Netlist, order: &ChainOrder) -> Vec<(Observation, usize)> {
    let outputs = netlist.primary_outputs().len();
    let mut points: Vec<_> = (0..outputs)
        .map(|index| (Observation::Output { index }, index))
        .collect();
    for (chain, cells) in order.chains().iter().enumerate() {
        for (position, cell) in cells.iter().enumerate() {
            points.push((
                Observation::Scan { chain, position },
                outputs + cell.index(),
            ));
        }
    }
    points
}

/// Per batch, per observation pin, the lanes at which a fault fails.
type Predicted = Vec<Vec<u64>>;

/// Logs of one fault, of two faults, of a fault with noise and of noise
/// alone, each whole or cut, over all or a shuffled part of the tests.
fn logs(
    tests: usize,
    points: &[(Observation, usize)],
    faults: &[Predicted],
    seed: u64,
) -> Vec<FailureLog> {
    let mut draw = Draw(seed);
    let fails =
        |fault: &Predicted, test: usize, pin: usize| fault[test / 64][pin] >> (test % 64) & 1 == 1;
    let mut logs = Vec::new();
    // A log of every fault alone over every test, then logs of all kinds.
    for round in 0..faults.len() + 120 {
        let single = faults.get(round);
        let kind = draw.below(4);
        let chosen: Vec<&Predicted> = match single {
            Some(fault) => vec![fault],
            None if faults.is_empty() || kind == 3 => vec![],
            None => (0..1 + usize::from(kind == 1))
                .map(|_| &faults[draw.below(faults.len())])
                .collect(),
        };
        let noisy = single.is_none() && kind >= 2;
        let mut applied: Vec<usize> = (0..tests).collect();
        if single.is_none() && draw.below(2) == 0 {
            applied.retain(|_| draw.below(3) != 0);
            for index in (1..applied.len()).rev() {
                applied.swap(index, draw.below(index + 1));
            }
        }
        let mut ran = applied.clone();
        ran.sort_unstable();
        let mut failures = Vec::new();
        for &test in &ran {
            for &(observation, pin) in points {
                let faulty = chosen.iter().any(|fault| fails(fault, test, pin));
                if faulty != (noisy && draw.below(23) == 0) {
                    failures.push(Failure {
                        pattern: test,
                        observation,
                    });
                }
            }
        }
        let cut_after = match draw.below(4) {
            0 => {
                let cut = draw.below(failures.len() + 1);
                failures.truncate(cut);
                Some(cut)
            }
            1 => Some(failures.len() + draw.below(3)),
            _ => None,
        };
        logs.push(FailureLog {
            applied,
            failures,
            cut_after,
        });
    }
    logs
}

/// What the differential runs covered.
#[derive(Default)]
struct Seen {
    logs: usize,
    exact: usize,
    unexplained: usize,
    candidates_cut: usize,
    log_cut: usize,
}

impl Seen {
    fn insist(&self) {
        assert!(self.exact > 0 && self.unexplained > 0);
        assert!(self.candidates_cut > 0 && self.log_cut > 0);
        assert!(self.logs > 1000, "{}", self.logs);
    }
}

const LIMITS: [usize; 4] = [0, 1, 5, usize::MAX];

fn check_stuck_at(netlist: &Netlist, patterns: &[Pattern], order: &ChainOrder, seen: &mut Seen) {
    let mut simulator = FaultSimulator::with_faults(netlist, []);
    let mut faults: Vec<Predicted> = Vec::new();
    let raw = common::raw_faults(netlist);
    let batches: Vec<Vec<Vec<u64>>> = patterns
        .chunks(64)
        .map(|chunk| {
            simulator.simulate(chunk).unwrap();
            raw.iter()
                .map(|&fault: &StuckAtFault| simulator.detection_points(fault))
                .collect()
        })
        .collect();
    for fault in 0..raw.len() {
        faults.push(batches.iter().map(|batch| batch[fault].clone()).collect());
    }

    let mut live = Diagnoser::new(netlist, patterns, order).unwrap();
    let built = live.dictionary().unwrap();
    let text = built.json();
    assert_eq!(text, live.dictionary().unwrap().json());
    let loaded = StuckAtDictionary::from_json(&text, netlist).unwrap();
    assert_eq!(loaded.json(), text);
    assert_eq!(loaded.patterns(), patterns.len());

    let points = points(netlist, order);
    for (index, log) in logs(patterns.len(), &points, &faults, 11)
        .iter()
        .enumerate()
    {
        let limit = LIMITS[index % LIMITS.len()];
        let expected = live.diagnose(log, limit).unwrap();
        for dictionary in [&built, &loaded] {
            let found = dictionary.diagnose(log, limit).unwrap();
            assert_eq!(found, expected, "log {index}: {log:?}");
            assert_eq!(found.json(), expected.json());
        }
        seen.logs += 1;
        seen.exact += usize::from(expected.exact() > 0);
        seen.unexplained += usize::from(expected.exact() == 0);
        seen.candidates_cut += usize::from(expected.candidates_cut() > 0);
        seen.log_cut += usize::from(expected.log_cut());
    }
}

/// Checks one launch scheme: `batches` holds, for every batch of tests,
/// the points of every raw transition fault.
fn check_transition(
    netlist: &Netlist,
    tests: usize,
    order: &ChainOrder,
    live: &mut TransitionDiagnoser<'_>,
    batches: Vec<Vec<Vec<u64>>>,
    seen: &mut Seen,
) {
    let count = transition_faults(netlist).count();
    let faults: Vec<Predicted> = (0..count)
        .map(|fault| batches.iter().map(|batch| batch[fault].clone()).collect())
        .collect();
    let scheme = live.scheme();
    let text = live.dictionary().unwrap().json();
    assert_eq!(text, live.dictionary().unwrap().json());
    let built = live.dictionary().unwrap();
    let netlist_of_live = live.netlist();
    let loaded = TransitionDictionary::from_json(&text, netlist_of_live, scheme).unwrap();
    assert_eq!(loaded.json(), text);
    assert_eq!((loaded.patterns(), loaded.scheme()), (tests, scheme));

    let points = points(netlist, order);
    for (index, log) in logs(tests, &points, &faults, 29).iter().enumerate() {
        let limit = LIMITS[index % LIMITS.len()];
        let expected = live.diagnose(log, limit).unwrap();
        for dictionary in [&built, &loaded] {
            let found = dictionary.diagnose(log, limit).unwrap();
            assert_eq!(found, expected, "log {index}: {log:?}");
            assert_eq!(found.json(), expected.json());
        }
        seen.logs += 1;
        seen.exact += usize::from(expected.exact() > 0);
        seen.unexplained += usize::from(expected.exact() == 0);
        seen.candidates_cut += usize::from(expected.candidates_cut() > 0);
        seen.log_cut += usize::from(expected.log_cut());
    }
}

#[test]
fn a_stuck_at_dictionary_diagnoses_as_the_live_diagnoser_does() {
    let mut seen = Seen::default();
    for (_, netlist) in circuits() {
        // Binary patterns, then patterns with X, both over several batches.
        for unknowns in [false, true] {
            let patterns = random_patterns(&netlist, 7, 130, unknowns);
            check_stuck_at(&netlist, &patterns, &partial_order(&netlist), &mut seen);
        }
        let patterns = random_patterns(&netlist, 3, 5, true);
        check_stuck_at(&netlist, &patterns, &ChainOrder::none(), &mut seen);
        check_stuck_at(&netlist, &[], &ChainOrder::none(), &mut seen);
    }
    seen.insist();
}

#[test]
fn a_capture_dictionary_diagnoses_as_the_live_diagnoser_does() {
    let mut seen = Seen::default();
    for (_, netlist) in circuits() {
        for unknowns in [false, true] {
            let patterns = random_patterns(&netlist, 13, 130, unknowns);
            let order = partial_order(&netlist);
            let mut simulator = TransitionSimulator::with_faults(&netlist, []);
            let batches = patterns
                .chunks(64)
                .map(|chunk| {
                    simulator.simulate(chunk).unwrap();
                    transition_faults(&netlist)
                        .map(|fault| simulator.detection_points(fault))
                        .collect()
                })
                .collect();
            let mut live = TransitionDiagnoser::on_capture(&netlist, &patterns, &order).unwrap();
            check_transition(&netlist, 130, &order, &mut live, batches, &mut seen);
        }
    }
    seen.insist();
}

#[test]
fn a_shift_dictionary_diagnoses_as_the_live_diagnoser_does() {
    let mut seen = Seen::default();
    for design in [sieve(), counter(), weave()] {
        for chains in [1, 2] {
            for unknowns in [false, true] {
                let netlist = design.netlist();
                let stitched = stitch(&design, chains);
                let order = ChainOrder::from_stitched(&design, &stitched).unwrap();
                // Pushed-out bits drawn as the values of further patterns.
                let pushed = random_patterns(netlist, 41, 130, unknowns);
                let tests: Vec<ShiftPattern> = random_patterns(netlist, 17, 130, unknowns)
                    .into_iter()
                    .zip(&pushed)
                    .map(|(loaded, pushed)| {
                        let bits: Vec<Tri> = pushed.values()[..chains].to_vec();
                        ShiftPattern::new(loaded).with_pushed_out(bits)
                    })
                    .collect();
                let mut simulator = LaunchOnShiftSimulator::new(&design, &stitched).unwrap();
                let batches = tests
                    .chunks(64)
                    .map(|chunk| {
                        simulator.simulate(chunk).unwrap();
                        transition_faults(netlist)
                            .map(|fault| simulator.detection_points(fault))
                            .collect()
                    })
                    .collect();
                let mut live =
                    TransitionDiagnoser::on_shift(&design, &stitched, &tests, &order).unwrap();
                check_transition(netlist, 130, &order, &mut live, batches, &mut seen);
            }
        }
    }
    seen.insist();
}

#[test]
fn a_query_refuses_the_logs_the_live_diagnoser_refuses() {
    let netlist = common::scan_adder(2);
    let patterns = random_patterns(&netlist, 5, 70, false);
    let order = partial_order(&netlist);
    let mut live = Diagnoser::new(&netlist, &patterns, &order).unwrap();
    let dictionary = live.dictionary().unwrap();
    let mut transition = TransitionDiagnoser::on_capture(&netlist, &patterns, &order).unwrap();
    let transition_dictionary = transition.dictionary().unwrap();

    let at = |pattern, observation| Failure {
        pattern,
        observation,
    };
    let output = |index| Observation::Output { index };
    let scan = |chain, position| Observation::Scan { chain, position };
    let log = |applied: &[usize], failures: &[Failure], cut_after| FailureLog {
        applied: applied.to_vec(),
        failures: failures.to_vec(),
        cut_after,
    };
    let refused = [
        log(&[0, 70], &[], None),
        log(&[0, 0], &[], None),
        log(&[0], &[at(70, output(0))], None),
        log(&[0], &[at(1, output(0))], None),
        log(&[0], &[at(0, output(99))], None),
        log(&[0], &[at(0, scan(9, 0))], None),
        log(&[0], &[at(0, scan(0, 99))], None),
        log(&[0], &[at(0, output(1)), at(0, output(0))], None),
        log(&[0], &[at(0, output(0)), at(0, output(0))], None),
        log(&[0], &[at(0, output(0))], Some(0)),
    ];
    for bad in &refused {
        let expected = live.diagnose(bad, 4).unwrap_err();
        assert_eq!(dictionary.diagnose(bad, 4).unwrap_err(), expected);
        assert_eq!(
            transition_dictionary.diagnose(bad, 4).unwrap_err(),
            expected
        );
    }
    assert_eq!(
        dictionary.diagnose(&refused[0], 4).unwrap_err(),
        LogError::UnknownAppliedPattern {
            index: 1,
            pattern: 70
        }
    );
}

/// The v1 dictionary of [`inverter`], as first written.
const SAVED_V1: &str = r#"{
  "schema": "dft-atpg/dictionary/1",
  "fault_model": "stuck_at",
  "netlist": "4011cbdc599def43907de5bf061f248e",
  "patterns": 2,
  "chains": [],
  "classes": [
    [[0, "2"]],
    [[0, "1"]]
  ]
}
"#;

/// The members of a dictionary of `y = NOT a` on the patterns 0 and 1.
fn inverter() -> (Netlist, String) {
    let mut builder = dft_atpg::fault::NetlistBuilder::new();
    let a = common::input(&mut builder, "a");
    let y = common::gate(&mut builder, "y", dft_atpg::fault::GateKind::Not, &[a]);
    common::observe(&mut builder, &[y]);
    let netlist = common::build(builder);
    let patterns = [Pattern::new([Tri::Zero]), Pattern::new([Tri::One])];
    let text = Diagnoser::new(&netlist, &patterns, &ChainOrder::none())
        .unwrap()
        .dictionary()
        .unwrap()
        .json();
    (netlist, text)
}

#[test]
fn the_format_is_fixed() {
    let (netlist, text) = inverter();
    // `y` stuck at 0 fails pattern 0 and `y` stuck at 1 fails pattern 1.
    // Raw order starts with `a` stuck at 0, the class of `y` stuck at 1.
    // A saved v1 dictionary, digest included: a change that alters these
    // bytes strands existing files and needs a new schema.
    assert_eq!(text, SAVED_V1);
    StuckAtDictionary::from_json(SAVED_V1, &netlist).unwrap();
    // White space between tokens is free.
    let dense: String = text.split_whitespace().collect();
    let loaded = StuckAtDictionary::from_json(&dense, &netlist).unwrap();
    assert_eq!(loaded.json(), text);
}

#[test]
fn a_dictionary_that_does_not_fit_is_a_typed_error() {
    let (netlist, text) = inverter();
    let load = |text: &str| StuckAtDictionary::from_json(text, &netlist).map(|_| ());
    let with = |from: &str, to: &str| {
        assert!(text.contains(from), "{from}");
        load(&text.replacen(from, to, 1)).unwrap_err()
    };

    assert!(matches!(
        with("dictionary/1", "dictionary/2"),
        DictionaryError::Schema { .. }
    ));
    let long = with("dft-atpg/dictionary/1", &"x".repeat(10_000));
    assert!(long.to_string().len() < 200);
    assert!(matches!(
        with("stuck_at", "transition"),
        DictionaryError::FaultModel { .. }
    ));
    assert!(matches!(
        TransitionDictionary::from_json(&text, &netlist, LaunchScheme::OnCapture),
        Err(DictionaryError::FaultModel { .. })
    ));
    assert_eq!(
        with(
            "\"patterns\": 2",
            &format!("\"patterns\": {}", MAX_DICTIONARY_PATTERNS + 1)
        ),
        DictionaryError::TooManyPatterns {
            patterns: MAX_DICTIONARY_PATTERNS + 1
        }
    );
    assert!(matches!(
        with("\"chains\": []", "\"chains\": [[0]]"),
        DictionaryError::Chains(SetupError::UnknownCell { .. })
    ));
    assert_eq!(
        with(",\n    [[0, \"1\"]]", ""),
        DictionaryError::ClassCount { expected: 2 }
    );
    assert_eq!(
        with("[[0, \"1\"]]", "[[0, \"1\"]], []"),
        DictionaryError::ClassCount { expected: 2 }
    );
    assert_eq!(
        with("[[0, \"1\"]]", "[[0, \"1\"], [0, \"2\"]]"),
        DictionaryError::UnorderedEntry { class: 1, entry: 1 }
    );
    // A word past the pins, and a pattern past the two there are.
    for outside in ["[[1, \"1\"]]", "[[0, \"4\"]]"] {
        assert_eq!(
            with("[[0, \"1\"]]", outside),
            DictionaryError::EntryOutOfRange { class: 1, entry: 0 }
        );
    }
    for malformed in [
        "[[0, \"0\"]]",
        "[[0, \"01\"]]",
        "[[0, \"A\"]]",
        "[[0, \"+1\"]]",
        "[[0, \"\"]]",
        "[[0, \"10000000000000000\"]]",
        "[[0, 1]]",
        "[[-1, \"1\"]]",
        "[[00, \"1\"]]",
        "[[99999999999999999999999, \"1\"]]",
        "[[0, \"1\"],]",
        "[[[[[[[[",
    ] {
        let error = with("[[0, \"1\"]]", malformed);
        assert!(
            matches!(error, DictionaryError::Syntax { .. }),
            "{malformed}: {error:?}"
        );
    }
    // Every truncation and any trailing text is refused, without a panic.
    for end in 0..text.trim_end().len() {
        assert!(load(&text[..end]).is_err(), "{end}");
    }
    assert!(load(&format!("{text}{{}}")).is_err());
    assert!(load("é").is_err());
}

#[test]
fn a_dictionary_is_bound_to_its_netlist_and_launch_scheme() {
    let (netlist, text) = inverter();
    // The same shape with one name changed, and another netlist.
    let mut builder = dft_atpg::fault::NetlistBuilder::new();
    let a = common::input(&mut builder, "b");
    let y = common::gate(&mut builder, "y", dft_atpg::fault::GateKind::Not, &[a]);
    common::observe(&mut builder, &[y]);
    for other in [common::build(builder), common::selector()] {
        assert_eq!(
            StuckAtDictionary::from_json(&text, &other).unwrap_err(),
            DictionaryError::NetlistMismatch
        );
    }

    let patterns = [Pattern::new([Tri::Zero]), Pattern::new([Tri::One])];
    let transition = TransitionDiagnoser::on_capture(&netlist, &patterns, &ChainOrder::none())
        .unwrap()
        .dictionary()
        .unwrap()
        .json();
    assert!(matches!(
        TransitionDictionary::from_json(&transition, &netlist, LaunchScheme::OnShift),
        Err(DictionaryError::Scheme { .. })
    ));
    assert!(matches!(
        StuckAtDictionary::from_json(&transition, &netlist),
        Err(DictionaryError::FaultModel { .. })
    ));
    let loaded =
        TransitionDictionary::from_json(&transition, &netlist, LaunchScheme::OnCapture).unwrap();
    assert!(std::ptr::eq(loaded.netlist(), &netlist));
}

/// A netlist of `width` wires, each from a primary input to an output.
fn wires(width: usize) -> Netlist {
    let mut builder = dft_atpg::fault::NetlistBuilder::new();
    let nets: Vec<_> = (0..width)
        .map(|index| common::input(&mut builder, &format!("w{index}")))
        .collect();
    common::observe(&mut builder, &nets);
    common::build(builder)
}

#[test]
fn a_query_of_a_wide_dictionary_allocates_by_the_log_not_by_batch_and_pin() {
    // A dense query would take gigabytes. Also exercise the last legal
    // word at and beyond the largest u32 index.
    for (pins, pin) in [(1024, 0), (16_384, 16_383), (16_385, 16_384)] {
        check_sparse_query(pins, pin);
    }
}

fn check_sparse_query(pins: usize, pin: usize) {
    let netlist = wires(pins);
    let word = (MAX_DICTIONARY_PATTERNS as u64 / 64 - 1) * pins as u64 + pin as u64;
    let widen = |text: String| {
        text.replacen(
            "\"patterns\": 0",
            &format!("\"patterns\": {MAX_DICTIONARY_PATTERNS}"),
            1,
        )
        .replacen(
            "[]\n  ]",
            &format!("[[{word}, \"8000000000000000\"]]\n  ]"),
            1,
        )
    };
    let last = MAX_DICTIONARY_PATTERNS - 1;
    let log = |cut_after| FailureLog {
        applied: vec![last, 0],
        failures: vec![Failure {
            pattern: last,
            observation: Observation::Output { index: pin },
        }],
        cut_after,
    };

    let order = ChainOrder::none();
    let stuck_at = widen(
        Diagnoser::new(&netlist, &[], &order)
            .unwrap()
            .dictionary()
            .unwrap()
            .json(),
    );
    let loaded = StuckAtDictionary::from_json(&stuck_at, &netlist).unwrap();
    assert_eq!(loaded.json(), stuck_at);
    let first_invalid = MAX_DICTIONARY_PATTERNS as u64 / 64 * pins as u64;
    let outside = stuck_at.replacen(&format!("[{word},"), &format!("[{first_invalid},"), 1);
    assert!(matches!(
        StuckAtDictionary::from_json(&outside, &netlist),
        Err(DictionaryError::EntryOutOfRange { .. })
    ));
    let transition = widen(
        TransitionDiagnoser::on_capture(&netlist, &[], &order)
            .unwrap()
            .dictionary()
            .unwrap()
            .json(),
    );
    let transition =
        TransitionDictionary::from_json(&transition, &netlist, LaunchScheme::OnCapture).unwrap();

    for (cut_after, known) in [(None, 2 * pins), (Some(1), pins + pin + 1)] {
        let found = loaded.diagnose(&log(cut_after), 4).unwrap();
        assert_eq!(
            (found.candidates(), found.exact(), found.log_cut()),
            (1, 1, cut_after.is_some())
        );
        let found = transition.diagnose(&log(cut_after), 4).unwrap();
        assert_eq!((found.exact(), found.known_points()), (1, known as u64));
    }
}

#[test]
fn a_passing_log_can_cover_more_than_u32_max_points() {
    // With a constant output there are no transition detections to store.
    // The passing log alone covers 2^32 pattern/output pairs.
    const PINS: usize = 1024;
    const PATTERNS: usize = 1 << 22;
    let mut builder = dft_atpg::fault::NetlistBuilder::new();
    for pin in 0..PINS {
        let y = common::gate(
            &mut builder,
            &format!("y{pin}"),
            dft_atpg::fault::GateKind::Tie0,
            &[],
        );
        builder.add_primary_output(y);
    }
    let netlist = common::build(builder);
    let text = TransitionDiagnoser::on_capture(&netlist, &[], &ChainOrder::none())
        .unwrap()
        .dictionary()
        .unwrap()
        .json()
        .replacen("\"patterns\": 0", &format!("\"patterns\": {PATTERNS}"), 1);
    let dictionary =
        TransitionDictionary::from_json(&text, &netlist, LaunchScheme::OnCapture).unwrap();
    let log = FailureLog {
        applied: (0..PATTERNS).collect(),
        failures: vec![],
        cut_after: None,
    };
    let diagnosis = dictionary.diagnose(&log, 1).unwrap();
    assert_eq!(diagnosis.candidates(), 0);
    assert_eq!(diagnosis.known_points(), 1u64 << 32);
    assert!(diagnosis.json().contains("\"known_points\": 4294967296,"));
}
