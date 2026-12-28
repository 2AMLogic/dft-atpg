//! Diagnosis of transition faults from the failing responses of at-speed
//! tests, checked against the brute-force two-frame oracles.
//!
//! Provenance: original construction. Every circuit comes from
//! `tests/common`, and every injected response comes from the two-valued,
//! scalar evaluators `common/two_frame.rs` and `common/shift.rs`: frame 1
//! is evaluated fault-free, and frame 2 with the delayed edge missed, its
//! site held at the value the edge starts from. An observation point fails
//! when the site holds that value in frame 1 and the two responses of
//! frame 2 differ at the point. Nothing here calls `TransitionSimulator`
//! or `LaunchOnShiftSimulator`. The identical groups, the expected scores,
//! the known part of a cut log and the stuck-at logs fed to a transition
//! diagnoser are computed from those responses.

mod common;
#[path = "common/shift.rs"]
mod shift;

use std::collections::BTreeSet;

use common::{circuits, injected_tables, observe};
use dft_atpg::diagnosis::{
    ChainOrder, Failure, FailureLog, LogError, Observation, SetupError, TransitionCandidate,
    TransitionDiagnoser, TransitionDiagnosis,
};
use dft_atpg::fault::{
    transition_faults, CollapsedTransitionFaults, FaultSite, GateKind, Netlist, NetlistBuilder,
    ScanCellId, StuckAtFault, TransitionFault,
};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{
    LaunchOnShiftError, LaunchScheme, Pattern, ShiftPattern, SimulationError, Tri,
};
use shift::two_frame::{self, held, site_value, values};
use shift::{bits, build, chains, counter, hold, input, sieve, stitch, tri, weave};

/// One failure as the oracle sees it: the test, and the observation pin
/// by its index in `Netlist::combinational_outputs`.
type Point = (usize, usize);

/// The three counts of one class: matched, missed and extra.
type Score = (u64, u64, u64);

/// The two frames of one test: the net values of frame 1, and the
/// combinational inputs of frame 2.
type Frames = Vec<(Vec<bool>, Vec<bool>)>;

/// Every binary input vector as a pattern: input `index` is bit `index`
/// of the vector.
fn every_vector(netlist: &Netlist) -> Vec<Pattern> {
    let inputs = netlist.combinational_inputs().len();
    assert!(inputs <= 7, "an exhaustive set holds at most 128 patterns");
    (0..1usize << inputs)
        .map(|vector| {
            Pattern::new(
                bits(vector, inputs)
                    .iter()
                    .map(|&b| tri(b))
                    .collect::<Vec<Tri>>(),
            )
        })
        .collect()
}

/// The launch-on-capture frames of the fully specified `patterns`: each
/// is frame 1, and the state it captures drives frame 2.
fn capture_frames(netlist: &Netlist, patterns: &[Pattern]) -> Frames {
    patterns
        .iter()
        .map(|pattern| {
            let input: Vec<bool> = pattern
                .values()
                .iter()
                .map(|&value| value == Tri::One)
                .collect();
            let frames = two_frame::frames(netlist, &input);
            (frames.first, frames.second)
        })
        .collect()
}

/// The launch-on-shift frames of the fully specified `tests`, on the
/// `chains` of the design in shift order, as cells of the netlist.
fn shift_frames(netlist: &Netlist, chains: &[Vec<usize>], tests: &[ShiftPattern]) -> Frames {
    tests
        .iter()
        .map(|test| {
            let loaded: Vec<bool> = test
                .pattern()
                .values()
                .iter()
                .map(|&v| v == Tri::One)
                .collect();
            let pushed: Vec<bool> = test.pushed_out().iter().map(|&v| v == Tri::One).collect();
            let (first, second) = shift::shifted(netlist, chains, &loaded, &pushed);
            (values(netlist, &first, None), second)
        })
        .collect()
}

/// The observation pins where frame 2 detects `fault`: the good response
/// and the response with the site held at the value the delayed edge
/// starts from differ there.
fn capture_pins(netlist: &Netlist, second: &[bool], fault: TransitionFault) -> Vec<bool> {
    two_frame::capture_differences(netlist, second, fault)
}

/// The points where `fault` fails over `frames`, in (test, pin) order.
fn failures(netlist: &Netlist, frames: &Frames, fault: TransitionFault) -> BTreeSet<Point> {
    frames
        .iter()
        .enumerate()
        .filter(|(_, (first, _))| site_value(netlist, fault.site, first) == held(fault))
        .flat_map(|(test, (_, second))| {
            capture_pins(netlist, second, fault)
                .into_iter()
                .enumerate()
                .filter(|(_, differs)| *differs)
                .map(move |(pin, _)| (test, pin))
        })
        .collect()
}

/// The points where the stuck-at `faults`, injected together, fail over
/// `patterns`, which index the binary input vectors of `netlist`.
fn stuck_at_failures(
    netlist: &Netlist,
    faults: &[StuckAtFault],
    patterns: &[Pattern],
) -> BTreeSet<Point> {
    let good = injected_tables(netlist, &[]);
    let faulty = injected_tables(netlist, faults);
    patterns
        .iter()
        .enumerate()
        .flat_map(|(pattern, _)| (0..good.len()).map(move |pin| (pattern, pin)))
        .filter(|&(pattern, pin)| {
            let vector: usize =
                patterns[pattern]
                    .values()
                    .iter()
                    .enumerate()
                    .fold(0, |vector, (index, &value)| {
                        assert!(value.is_known(), "the oracle takes binary patterns alone");
                        vector | usize::from(value == Tri::One) << index
                    });
            (good[pin] ^ faulty[pin]) >> vector & 1 == 1
        })
        .collect()
}

/// One equivalence class as the oracle sees it.
struct Class {
    /// The fault that names the class.
    canonical: TransitionFault,
    /// Every raw fault of the class, in raw order.
    members: Vec<TransitionFault>,
    /// Where the class changes a good response.
    failures: BTreeSet<Point>,
}

/// The classes of the netlist in class order, each checked to give all
/// its raw faults one response over `frames`. A class stands where its
/// first raw fault stands.
fn oracle_classes(netlist: &Netlist, frames: &Frames) -> Vec<Class> {
    let raw: Vec<TransitionFault> = transition_faults(netlist).collect();
    let raw_index = |fault: TransitionFault| {
        raw.iter()
            .position(|&other| other == fault)
            .expect("a fault of the universe")
    };
    let collapsed = CollapsedTransitionFaults::new(netlist);
    let mut grouped: Vec<(usize, TransitionFault, Vec<TransitionFault>)> = Vec::new();
    for &fault in &raw {
        let canonical = collapsed.mapping(fault).representative;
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
            let response = failures(netlist, frames, canonical);
            for &member in &members {
                assert_eq!(
                    failures(netlist, frames, member),
                    response,
                    "{member:?} is not equivalent to {canonical:?}"
                );
            }
            Class {
                canonical,
                members,
                failures: response,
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
    diagnosis: &TransitionDiagnosis,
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
fn candidate_of<'d>(
    diagnosis: &'d TransitionDiagnosis<'_>,
    fault: TransitionFault,
) -> Option<&'d TransitionCandidate> {
    diagnosis
        .ranked()
        .iter()
        .find(|candidate| candidate.equivalent_faults.contains(&fault))
}

/// A tester that observes the primary outputs and the cells of one chain
/// order, and writes its logs in that order.
struct Tester<'a> {
    netlist: &'a Netlist,
    /// Where every observation pin stands in the log order, or `None` for
    /// a scan cell the chain order does not list.
    places: Vec<Option<usize>>,
    /// The chain and position each listed scan cell is named by.
    scan_at: Vec<Option<(usize, usize)>>,
    /// How many points the tester observes on one test.
    observed: usize,
}

impl<'a> Tester<'a> {
    fn new(netlist: &'a Netlist, order: &ChainOrder) -> Self {
        let outputs = netlist.primary_outputs().len();
        let mut places: Vec<Option<usize>> = (0..outputs).map(Some).collect();
        places.resize(netlist.combinational_outputs().len(), None);
        let mut scan_at = vec![None; netlist.combinational_outputs().len()];
        let mut next = outputs;
        for (chain, cells) in order.chains().iter().enumerate() {
            for (position, &cell) in cells.iter().enumerate() {
                let pin = outputs + cell.index();
                places[pin] = Some(next);
                scan_at[pin] = Some((chain, position));
                next += 1;
            }
        }
        Self {
            netlist,
            places,
            scan_at,
            observed: next,
        }
    }

    /// Where the observation point of `point` stands in the log order.
    fn place(&self, point: Point) -> Option<(usize, usize)> {
        self.places[point.1].map(|place| (point.0, place))
    }

    /// The failure the tester writes for `point`.
    fn failure(&self, point: Point) -> Failure {
        let outputs = self.netlist.primary_outputs().len();
        let observation = if point.1 < outputs {
            Observation::Output { index: point.1 }
        } else {
            let (chain, position) = self.scan_at[point.1].expect("a listed scan cell");
            Observation::Scan { chain, position }
        };
        Failure {
            pattern: point.0,
            observation,
        }
    }

    /// A log over `applied` holding the listed failures of `seen`, in the
    /// log order, cut after the first `cut_after` of them if that is
    /// given.
    fn log(
        &self,
        applied: &[usize],
        seen: &BTreeSet<Point>,
        cut_after: Option<usize>,
    ) -> FailureLog {
        let mut listed: Vec<(usize, usize, Point)> = seen
            .iter()
            .copied()
            .filter(|&point| applied.contains(&point.0))
            .filter_map(|point| self.place(point).map(|rank| (rank.0, rank.1, point)))
            .collect();
        listed.sort();
        if let Some(cut) = cut_after {
            listed.truncate(cut);
        }
        FailureLog {
            applied: applied.to_vec(),
            failures: listed
                .iter()
                .map(|&(_, _, point)| self.failure(point))
                .collect(),
            cut_after,
        }
    }

    /// How many points the tester covers: those of the applied tests,
    /// through the last failure of a log cut at its end and no further.
    fn known_points(&self, log: &FailureLog) -> u64 {
        let cut = log.cut_after.filter(|&cut| cut == log.failures.len());
        let Some(last) = cut.map(|cut| &log.failures[cut - 1]) else {
            return log.applied.len() as u64 * self.observed as u64;
        };
        let pin = match last.observation {
            Observation::Output { index } => index,
            Observation::Scan { chain, position } => self
                .scan_at
                .iter()
                .position(|&at| at == Some((chain, position)))
                .expect("the tester lists the cell"),
        };
        let Some(last_place) = self.places[pin] else {
            panic!("the tester lists the cell");
        };
        let before = log
            .applied
            .iter()
            .filter(|&&pattern| pattern < last.pattern)
            .count() as u64
            * self.observed as u64;
        let through = self
            .places
            .iter()
            .flatten()
            .filter(|&&place| place <= last_place)
            .count();
        before + through as u64
    }
}

/// One chain holding every scan cell of the netlist in cell order, so
/// that a point's pin is also its place in the log order.
fn one_chain(netlist: &Netlist) -> ChainOrder {
    ChainOrder::new(vec![netlist.scan_cells().collect()])
}

/// Seven combinational inputs, `a`, `b`, `c`, `d` and the cells `q0`,
/// `q1` and `q2`, so 128 patterns in two batches. `n = q2'` is read by
/// `t = n c` alone, which feeds cell 0; `h = b XOR q0` feeds `y` and
/// cell 1; `m` is `d` when `a` is 0 and `q1` when it is 1, and feeds a
/// buffer `w` alone; `y = w + h` feeds a primary output and cell 2; and
/// `v = XNOR(d, d)` is a constant at a primary output. The inverter and
/// the buffer read scan cells, so a launch can change their outputs.
fn wide_scan_path() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = common::input(&mut builder, "a");
    let b = common::input(&mut builder, "b");
    let c = common::input(&mut builder, "c");
    let d = common::input(&mut builder, "d");
    let (q0, q1, q2) = (builder.net("q0"), builder.net("q1"), builder.net("q2"));
    let n = common::gate(&mut builder, "n", GateKind::Not, &[q2]);
    let t = common::gate(&mut builder, "t", GateKind::And, &[n, c]);
    let h = common::gate(&mut builder, "h", GateKind::Xor, &[b, q0]);
    let m = common::gate(&mut builder, "m", GateKind::Mux, &[d, q1, a]);
    let w = common::gate(&mut builder, "w", GateKind::Buf, &[m]);
    let y = common::gate(&mut builder, "y", GateKind::Or, &[w, h]);
    let v = common::gate(&mut builder, "v", GateKind::Xnor, &[d, d]);
    builder.add_scan_cell(q0, t);
    builder.add_scan_cell(q1, h);
    builder.add_scan_cell(q2, y);
    observe(&mut builder, &[y, v]);
    common::build(builder)
}

/// What the exhaustive runs have covered, so that the test can insist on
/// every kind of case.
#[derive(Default)]
struct Tally {
    /// Faults that fail a primary output.
    at_output: usize,
    /// Faults that fail a scan cell data input.
    at_scan: usize,
    /// Faults in a class of three or more members.
    nontrivial: usize,
    /// Faults that fail a test of the first batch and of a later one.
    across_batches: usize,
}

impl Tally {
    fn insist(&self, what: &str) {
        assert!(self.at_output > 0, "no {what} fails a primary output");
        assert!(self.at_scan > 0, "no {what} fails a scan cell");
        assert!(
            self.nontrivial > 0,
            "no {what} is in a class of three or more"
        );
        assert!(
            self.across_batches > 0,
            "no {what} fails a first and a later batch"
        );
    }
}

/// Checks, for every raw fault over `frames`, that a whole log of its own
/// failures ranks its class once among the exact leaders, and that a log
/// cut at the first failure keeps it exact over the points through that
/// failure. Returns what the run covered.
fn check_every_fault(
    name: &str,
    netlist: &Netlist,
    frames: &Frames,
    order: &ChainOrder,
    diagnoser: &mut TransitionDiagnoser<'_>,
) -> Tally {
    let tests = frames.len();
    let classes = oracle_classes(netlist, frames);
    let tester = Tester::new(netlist, order);
    let outputs = netlist.primary_outputs().len();
    let every: Vec<usize> = (0..tests).collect();
    let mut tally = Tally::default();
    for fault in transition_faults(netlist) {
        let seen = failures(netlist, frames, fault);
        if seen.is_empty() {
            let diagnosis = diagnoser
                .diagnose(&tester.log(&every, &seen, None), usize::MAX)
                .unwrap();
            assert!(
                diagnosis.ranked().is_empty(),
                "{name}: {fault:?} is detected and ranks nothing"
            );
            continue;
        }
        tally.at_output += usize::from(seen.iter().any(|&(_, pin)| pin < outputs));
        tally.at_scan += usize::from(seen.iter().any(|&(_, pin)| pin >= outputs));
        tally.across_batches += usize::from(
            seen.iter().any(|&(test, _)| test < 64) && seen.iter().any(|&(test, _)| test >= 64),
        );
        if let Some(class) = classes.iter().find(|class| class.members.contains(&fault)) {
            tally.nontrivial += usize::from(class.members.len() >= 3);
        }

        // The whole log.
        let diagnosis = diagnoser
            .diagnose(&tester.log(&every, &seen, None), usize::MAX)
            .unwrap();
        check_ranking(&diagnosis, &classes, &seen, &|_| true, usize::MAX);
        let own = candidate_of(&diagnosis, fault)
            .unwrap_or_else(|| panic!("{name}: {fault:?} does not rank first"));
        assert_eq!(
            (own.matched, own.missed, own.extra),
            (seen.len() as u64, 0, 0),
            "{name}: {fault:?}"
        );
        assert_eq!(
            diagnosis.ranked()[0].missed + diagnosis.ranked()[0].extra,
            0,
            "{name}: {fault:?}"
        );
        // Once, and every class that ties for first has its response.
        assert_eq!(
            diagnosis
                .ranked()
                .iter()
                .filter(|candidate| candidate.equivalent_faults.contains(&fault))
                .count(),
            1,
            "{name}: {fault:?} is ranked twice"
        );
        for candidate in diagnosis
            .ranked()
            .iter()
            .take_while(|candidate| candidate.missed + candidate.extra == 0)
        {
            for &member in &candidate.equivalent_faults {
                assert_eq!(
                    failures(netlist, frames, member),
                    seen,
                    "{name}: {member:?} ties with {fault:?} but responds differently"
                );
            }
        }
        let identical = classes
            .iter()
            .filter(|class| class.failures == seen)
            .count();
        assert_eq!(diagnosis.exact(), identical, "{name}: {fault:?}");
        assert_eq!(
            (
                diagnosis.applied(),
                diagnosis.failures(),
                diagnosis.known_points()
            ),
            (tests, seen.len(), tests as u64 * tester.observed as u64),
            "{name}: {fault:?}"
        );
        assert!(!diagnosis.log_cut());
        assert_eq!(diagnosis.candidates_cut(), 0);

        // Cut at the first failure: what came after is unknown.
        let cut = tester.log(&every, &seen, Some(1));
        let diagnosis = diagnoser.diagnose(&cut, usize::MAX).unwrap();
        assert!(
            diagnosis.log_cut(),
            "{name}: {fault:?}: a cut log is not reported as cut"
        );
        assert_eq!(
            diagnosis.known_points(),
            tester.known_points(&cut),
            "{name}: {fault:?}: known points of a log cut at the first failure"
        );
        let (first_point, first_rank) = seen
            .iter()
            .filter_map(|&point| tester.place(point).map(|rank| (point, rank)))
            .min_by_key(|&(_, rank)| rank)
            .expect("the tester lists the first failure");
        check_ranking(
            &diagnosis,
            &classes,
            &BTreeSet::from([first_point]),
            &|point| tester.place(point).is_some_and(|rank| rank <= first_rank),
            usize::MAX,
        );
        let own = candidate_of(&diagnosis, fault)
            .unwrap_or_else(|| panic!("{name}: {fault:?}: a cut log lost the true fault"));
        assert_eq!(
            (own.matched, own.missed, own.extra),
            (1, 0, 0),
            "{name}: {fault:?}: cut at the first failure"
        );
    }
    tally
}

#[test]
fn launch_on_capture_ranks_every_detected_fault_first_on_its_own_failures() {
    let mut tally = Tally::default();
    let extra = [("wide scan path", wide_scan_path())];
    for (name, netlist) in circuits().into_iter().chain(extra) {
        let patterns = every_vector(&netlist);
        let frames = capture_frames(&netlist, &patterns);
        let order = one_chain(&netlist);
        let mut diagnoser = TransitionDiagnoser::on_capture(&netlist, &patterns, &order).unwrap();
        assert_eq!(diagnoser.scheme(), LaunchScheme::OnCapture);
        assert!(std::ptr::eq(diagnoser.netlist(), &netlist));
        let found = check_every_fault(name, &netlist, &frames, &order, &mut diagnoser);
        tally.at_output += found.at_output;
        tally.at_scan += found.at_scan;
        tally.nontrivial += found.nontrivial;
        tally.across_batches += found.across_batches;
    }
    tally.insist("launch-on-capture fault");
}

/// The launch-on-shift designs and the chain counts they are stitched
/// into: three flip-flops in one or two chains, four in one or two, and
/// five in one or two.
fn shift_designs() -> Vec<(&'static str, Design, usize)> {
    let mut designs = Vec::new();
    for (name, design, counts) in [
        ("sieve", sieve(), vec![1, 2]),
        ("counter", counter(), vec![1, 2]),
        ("weave", weave(), vec![1, 2]),
    ] {
        for count in counts {
            designs.push((name, design.clone(), count));
        }
    }
    designs
}

#[test]
fn launch_on_shift_ranks_every_detected_fault_first_on_its_own_failures() {
    let mut tally = Tally::default();
    for (name, design, count) in shift_designs() {
        let netlist = design.netlist();
        let stitched = stitch(&design, count);
        let order = ChainOrder::from_stitched(&design, &stitched).unwrap();
        let chains = chains(&design, &stitched);
        let inputs = netlist.combinational_inputs().len();
        // Every loaded state with every pushed-out bits.
        let mut tests = Vec::new();
        let mut frames = Vec::new();
        for word in 0..1usize << (inputs + count) {
            let loaded = bits(word, inputs);
            let pushed = bits(word >> inputs, count);
            frames.push(shift::shifted(netlist, &chains, &loaded, &pushed));
            tests.push(
                ShiftPattern::new(Pattern::new(
                    loaded.iter().map(|&b| tri(b)).collect::<Vec<Tri>>(),
                ))
                .with_pushed_out(pushed.iter().map(|&b| tri(b)).collect::<Vec<_>>()),
            );
        }
        let frames: Frames = frames
            .into_iter()
            .map(|(first, second)| (values(netlist, &first, None), second))
            .collect();
        assert!(
            tests.len() > 64,
            "{name} in {count} chains: one batch alone"
        );
        let mut diagnoser =
            TransitionDiagnoser::on_shift(&design, &stitched, &tests, &order).unwrap();
        assert_eq!(diagnoser.scheme(), LaunchScheme::OnShift);
        let found = check_every_fault(
            &format!("{name} in {count} chains"),
            netlist,
            &frames,
            &order,
            &mut diagnoser,
        );
        tally.at_output += found.at_output;
        tally.at_scan += found.at_scan;
        tally.nontrivial += found.nontrivial;
        tally.across_batches += found.across_batches;
    }
    tally.insist("launch-on-shift fault");
}

/// The failures of `seen` in the log order of `tester`, listed points
/// alone.
fn ordered(tester: &Tester<'_>, seen: &BTreeSet<Point>) -> Vec<Point> {
    let mut listed: Vec<((usize, usize), Point)> = seen
        .iter()
        .copied()
        .filter_map(|point| tester.place(point).map(|rank| (rank, point)))
        .collect();
    listed.sort();
    listed.into_iter().map(|(_, point)| point).collect()
}

/// The counts of the candidate whose class holds `fault`.
fn counts(diagnosis: &TransitionDiagnosis<'_>, fault: TransitionFault) -> Score {
    let candidate = candidate_of(diagnosis, fault).expect("the fault is ranked");
    (candidate.matched, candidate.missed, candidate.extra)
}

/// Checks every kind of cut log of one fault whose failures cross a batch
/// boundary: the known points, the cut status and the ranking, with
/// unapplied tests and with unlisted cells.
fn check_cuts<'a>(
    name: &str,
    netlist: &'a Netlist,
    frames: &Frames,
    diagnoser_for: impl Fn(&ChainOrder) -> TransitionDiagnoser<'a>,
) {
    let classes = oracle_classes(netlist, frames);
    let fault = transition_faults(netlist)
        .find(|fault| {
            let seen = failures(netlist, frames, *fault);
            seen.len() >= 3 && seen.iter().any(|&(test, _)| test >= 64)
        })
        .unwrap_or_else(|| panic!("{name}: no fault fails a first and a later batch"));
    let seen = failures(netlist, frames, fault);
    let order = one_chain(netlist);
    let tester = Tester::new(netlist, &order);
    let every: Vec<usize> = (0..frames.len()).collect();
    let mut diagnoser = diagnoser_for(&order);

    // A cut at the last failure and a cut never reached: the first ends
    // the log at its end and the second leaves it whole.
    for cut_after in [None, Some(seen.len()), Some(seen.len() + 1)] {
        let log = tester.log(&every, &seen, cut_after);
        let diagnosis = diagnoser.diagnose(&log, usize::MAX).unwrap();
        assert_eq!(
            diagnosis.log_cut(),
            cut_after == Some(seen.len()),
            "{name}: {cut_after:?}"
        );
        assert_eq!(
            diagnosis.known_points(),
            tester.known_points(&log),
            "{name}: {cut_after:?}"
        );
        check_ranking(
            &diagnosis,
            &classes,
            &seen,
            &|p| known(&tester, &every, None, p),
            usize::MAX,
        );
        assert_eq!(counts(&diagnosis, fault), (seen.len() as u64, 0, 0));
    }

    // A cut before any failure covers no point.
    let log = tester.log(&every, &seen, Some(0));
    let diagnosis = diagnoser.diagnose(&log, usize::MAX).unwrap();
    assert!(diagnosis.log_cut(), "{name}: a cut at zero");
    assert_eq!(
        (diagnosis.known_points(), diagnosis.candidates()),
        (0, 0),
        "{name}: a cut at zero"
    );
    assert!(diagnosis.ranked().is_empty());

    // A cut at every failure in turn: the known part ends there, and the
    // true class is exact on it alone.
    let listed = ordered(&tester, &seen);
    for (kept, &last) in listed.iter().enumerate() {
        let log = tester.log(&every, &seen, Some(kept + 1));
        let diagnosis = diagnoser.diagnose(&log, usize::MAX).unwrap();
        assert!(diagnosis.log_cut(), "{name}: cut after {kept}");
        assert_eq!(
            diagnosis.known_points(),
            tester.known_points(&log),
            "{name}: known points, cut after {kept}"
        );
        let kept_set: BTreeSet<Point> = listed[..=kept].iter().copied().collect();
        let through = tester.place(last);
        check_ranking(
            &diagnosis,
            &classes,
            &kept_set,
            &|p| known(&tester, &every, through, p),
            usize::MAX,
        );
        assert_eq!(
            counts(&diagnosis, fault),
            (kept as u64 + 1, 0, 0),
            "{name}: cut after {kept}"
        );
    }
    // The cut that ends in the second batch covers a first batch and part
    // of the second, never the whole set.
    let later = listed.iter().position(|&(test, _)| test >= 64).unwrap();
    let log = tester.log(&every, &seen, Some(later + 1));
    let diagnosis = diagnoser.diagnose(&log, usize::MAX).unwrap();
    assert_eq!(diagnosis.known_points(), tester.known_points(&log));
    let covered = diagnosis.known_points();
    assert!(
        covered > tester.observed as u64 * 64
            && covered < every.len() as u64 * tester.observed as u64,
        "{name}: {covered}"
    );

    // Unapplied tests: their points are unknown, their failures cannot
    // be listed, and what follows the cut on an applied test is unknown.
    let applied: Vec<usize> = every
        .iter()
        .copied()
        .filter(|&test| test % 2 == 1)
        .collect();
    let on_applied = ordered(&tester, &seen)
        .into_iter()
        .filter(|&(test, _)| applied.contains(&test))
        .collect::<Vec<_>>();
    assert!(
        on_applied.len() >= 2,
        "{name}: too few failures on odd tests"
    );
    let log = tester.log(&applied, &seen, Some(1));
    let diagnosis = diagnoser.diagnose(&log, usize::MAX).unwrap();
    assert!(diagnosis.log_cut());
    assert_eq!(
        (diagnosis.applied(), diagnosis.failures()),
        (applied.len(), 1)
    );
    assert_eq!(
        diagnosis.known_points(),
        tester.known_points(&log),
        "{name}: unapplied tests"
    );
    let through = tester.place(on_applied[0]);
    check_ranking(
        &diagnosis,
        &classes,
        &BTreeSet::from([on_applied[0]]),
        &|p| known(&tester, &applied, through, p),
        usize::MAX,
    );
    assert_eq!(counts(&diagnosis, fault), (1, 0, 0));

    // Unlisted cells: the scan cells contribute nothing, whole or cut.
    let none = ChainOrder::none();
    let outputs = netlist.primary_outputs().len();
    let tester = Tester::new(netlist, &none);
    let mut diagnoser = diagnoser_for(&none);
    let at_outputs: Vec<Point> = listed
        .iter()
        .copied()
        .filter(|&(_, pin)| pin < outputs)
        .collect();
    assert!(
        at_outputs.len() >= 2,
        "{name}: too few failures at primary outputs"
    );
    let log = tester.log(&every, &seen, None);
    let diagnosis = diagnoser.diagnose(&log, usize::MAX).unwrap();
    assert!(!diagnosis.log_cut());
    assert_eq!(
        diagnosis.known_points(),
        every.len() as u64 * outputs as u64,
        "{name}: unlisted cells"
    );
    let seen_outputs: BTreeSet<Point> = at_outputs.iter().copied().collect();
    check_ranking(
        &diagnosis,
        &classes,
        &seen_outputs,
        &|p| known(&tester, &every, None, p),
        usize::MAX,
    );
    assert_eq!(counts(&diagnosis, fault), (at_outputs.len() as u64, 0, 0));
    let log = tester.log(&every, &seen, Some(1));
    let diagnosis = diagnoser.diagnose(&log, usize::MAX).unwrap();
    assert!(diagnosis.log_cut());
    assert_eq!(
        diagnosis.known_points(),
        tester.known_points(&log),
        "{name}: unlisted cells, cut"
    );
    let through = tester.place(at_outputs[0]);
    check_ranking(
        &diagnosis,
        &classes,
        &BTreeSet::from([at_outputs[0]]),
        &|p| known(&tester, &every, through, p),
        usize::MAX,
    );
    assert_eq!(counts(&diagnosis, fault), (1, 0, 0));
}

/// Whether the tester knows `point`: its test is applied, the point is
/// listed, and it comes no later than `through` in the log order.
fn known(
    tester: &Tester<'_>,
    applied: &[usize],
    through: Option<(usize, usize)>,
    point: Point,
) -> bool {
    applied.contains(&point.0)
        && tester
            .place(point)
            .is_some_and(|rank| through.is_none_or(|last| rank <= last))
}

#[test]
fn launch_on_capture_cuts_cover_the_points_through_them_alone() {
    let netlist = wide_scan_path();
    let patterns = every_vector(&netlist);
    let frames = capture_frames(&netlist, &patterns);
    check_cuts("launch on capture", &netlist, &frames, |order| {
        TransitionDiagnoser::on_capture(&netlist, &patterns, order).unwrap()
    });
}

#[test]
fn launch_on_shift_cuts_cover_the_points_through_them_alone() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let tests = every_shift_test(&design, &stitched);
    let frames = shift_frames(design.netlist(), &chains(&design, &stitched), &tests);
    check_cuts("launch on shift", design.netlist(), &frames, |order| {
        TransitionDiagnoser::on_shift(&design, &stitched, &tests, order).unwrap()
    });
}

/// Every launch-on-shift test of `design` stitched into `stitched`: every
/// loaded state with every pushed-out bit.
fn every_shift_test(design: &Design, stitched: &Stitched) -> Vec<ShiftPattern> {
    let netlist = design.netlist();
    let inputs = netlist.combinational_inputs().len();
    let count = stitched.chain_map().num_chains();
    (0..1usize << (inputs + count))
        .map(|word| {
            let loaded = bits(word, inputs);
            let pushed = bits(word >> inputs, count);
            ShiftPattern::new(Pattern::new(
                loaded.iter().map(|&b| tri(b)).collect::<Vec<Tri>>(),
            ))
            .with_pushed_out(pushed.iter().map(|&b| tri(b)).collect::<Vec<_>>())
        })
        .collect()
}

/// Checks that the classes tied on a log cut at its first failure come in
/// first raw member order, and that a limit cuts the tie while the totals
/// stay.
fn check_ties<'a>(
    name: &str,
    netlist: &'a Netlist,
    frames: &Frames,
    diagnoser_for: impl Fn(&ChainOrder) -> TransitionDiagnoser<'a>,
) {
    let classes = oracle_classes(netlist, frames);
    let raw: Vec<TransitionFault> = transition_faults(netlist).collect();
    let raw_index = |fault: TransitionFault| {
        raw.iter()
            .position(|&other| other == fault)
            .expect("a fault of the universe")
    };
    let order = one_chain(netlist);
    let tester = Tester::new(netlist, &order);
    let every: Vec<usize> = (0..frames.len()).collect();
    let limit = 5;
    // A fault whose first failure, on a log cut there, ties six classes
    // or more with the tie running past the limit: the candidates at the
    // limit and just after it share a score.
    let (fault, first) = raw
        .iter()
        .copied()
        .filter_map(|fault| {
            let seen = failures(netlist, frames, fault);
            let first = *ordered(&tester, &seen).first()?;
            let through = tester.place(first);
            let known = |point: Point| known(&tester, &every, through, point);
            let leaders = expected(&classes, &BTreeSet::from([first]), &known);
            (leaders.len() > limit && {
                let (_, a) = leaders[limit - 1];
                let (_, b) = leaders[limit];
                (a.1 + a.2, a.1) == (b.1 + b.2, b.1)
            })
            .then_some((fault, first))
        })
        .next()
        .unwrap_or_else(|| panic!("{name}: no failure ties six classes across the limit"));
    let seen = failures(netlist, frames, fault);
    let log = tester.log(&every, &seen, Some(1));
    // The log knows every point through the first failure.
    let through = tester.place(first);
    let known = |point: Point| known(&tester, &every, through, point);
    let mut diagnoser = diagnoser_for(&order);

    let whole = diagnoser.diagnose(&log, usize::MAX).unwrap();
    let once = diagnoser.diagnose(&log, limit).unwrap();
    let twice = diagnoser.diagnose(&log, limit).unwrap();
    assert_eq!(once, twice, "{name}: two runs differ");
    assert_eq!(
        once.json(),
        twice.json(),
        "{name}: two runs give different bytes"
    );
    assert!(once.log_cut());
    assert!(
        once.candidates() > limit,
        "{name}: the log ties too few classes to cut"
    );
    assert_eq!(once.ranked().len(), limit);
    assert_eq!(once.candidates_cut(), once.candidates() - limit);
    assert_eq!(
        once.exact(),
        whole.exact(),
        "{name}: the limit lost the exact count"
    );
    assert_eq!(
        once.candidates(),
        whole.candidates(),
        "{name}: the limit lost the total"
    );
    assert_eq!(once.json().matches("\"matched\":").count(), limit);
    assert!(once
        .json()
        .contains(&format!("\"candidates\": {},", whole.candidates())));
    assert!(once.json().contains(&format!(
        "\"candidates_cut\": {},",
        whole.candidates() - limit
    )));
    check_ranking(&once, &classes, &BTreeSet::from([first]), &known, limit);
    check_ranking(
        &whole,
        &classes,
        &BTreeSet::from([first]),
        &known,
        usize::MAX,
    );
    // The tie runs past the limit, and every tie that is ranked comes in
    // first raw member order.
    let leaders = expected(&classes, &BTreeSet::from([first]), &known);
    let (_, before) = leaders[limit - 1];
    let (_, after) = leaders[limit];
    assert_eq!(
        (before.1 + before.2, before.1),
        (after.1 + after.2, after.1),
        "{name}: the tie ends at the limit"
    );
    for pair in once.ranked().windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        if (a.missed + a.extra, a.missed) == (b.missed + b.extra, b.missed) {
            assert!(
                raw_index(a.equivalent_faults[0]) < raw_index(b.equivalent_faults[0]),
                "{name}: {:?} ties {:?} out of raw order",
                a.equivalent_faults[0],
                b.equivalent_faults[0]
            );
        }
    }
    assert!(whole.candidates_cut() == 0);
    assert_eq!(
        whole.json().matches("\"matched\":").count(),
        whole.candidates()
    );
    assert!(whole.json().len() > once.json().len());
    let none = diagnoser.diagnose(&log, 0).unwrap();
    assert!(none.ranked().is_empty());
    assert_eq!(none.candidates_cut(), whole.candidates());
    assert!(none.json().contains("\"ranked\": []"));
}

#[test]
fn launch_on_capture_ties_come_in_raw_order_and_a_limit_cuts_them() {
    // A cut at the first failure of an input's slow-to-rise fault on the
    // accumulators ties six classes: the first failure comes so early
    // that every class predicting it predicts nothing else before.
    for (name, netlist) in [
        ("scan accumulator", common::scan_adder(1)),
        ("wide scan accumulator", common::scan_adder(2)),
    ] {
        let patterns = every_vector(&netlist);
        let frames = capture_frames(&netlist, &patterns);
        check_ties(name, &netlist, &frames, |order| {
            TransitionDiagnoser::on_capture(&netlist, &patterns, order).unwrap()
        });
    }
}

#[test]
fn launch_on_shift_ties_come_in_raw_order_and_a_limit_cuts_them() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let tests = every_shift_test(&design, &stitched);
    let frames = shift_frames(design.netlist(), &chains(&design, &stitched), &tests);
    check_ties("launch on shift", design.netlist(), &frames, |order| {
        TransitionDiagnoser::on_shift(&design, &stitched, &tests, order).unwrap()
    });
}

#[test]
fn a_stuck_at_log_ranks_under_launch_on_capture_with_no_exact_candidate() {
    let mut empty = 0;
    let mut ranked = 0;
    let mut unexplained = 0;
    // The stuck-at oracle is a 64-vector truth table, so the circuits
    // are those of `circuits()`, of at most six inputs.
    for (name, netlist) in circuits() {
        let patterns = every_vector(&netlist);
        let frames = capture_frames(&netlist, &patterns);
        let classes = oracle_classes(&netlist, &frames);
        let order = one_chain(&netlist);
        let tester = Tester::new(&netlist, &order);
        let every: Vec<usize> = (0..patterns.len()).collect();
        let mut diagnoser = TransitionDiagnoser::on_capture(&netlist, &patterns, &order).unwrap();
        let detected: Vec<StuckAtFault> = common::raw_faults(&netlist)
            .into_iter()
            .filter(|fault| !stuck_at_failures(&netlist, &[*fault], &patterns).is_empty())
            .collect();
        for fault in &detected {
            let seen = stuck_at_failures(&netlist, &[*fault], &patterns);
            let diagnosis = diagnoser
                .diagnose(&tester.log(&every, &seen, None), usize::MAX)
                .unwrap();
            check_ranking(&diagnosis, &classes, &seen, &|_| true, usize::MAX);
            assert_eq!(
                (
                    diagnosis.applied(),
                    diagnosis.failures(),
                    diagnosis.known_points(),
                    diagnosis.log_cut(),
                ),
                (
                    patterns.len(),
                    seen.len(),
                    patterns.len() as u64 * tester.observed as u64,
                    false
                ),
                "{name}: {fault:?}"
            );
            // A log no transition class shares a failure with ranks
            // nothing: without a scan cell no launch changes anything, and
            // even with one a stuck-at input may fail points no transition
            // fault reaches.
            if diagnosis.ranked().is_empty() {
                empty += 1;
            } else {
                ranked += 1;
                unexplained += usize::from(diagnosis.exact() == 0);
            }
        }
        // Two stuck-at faults whose response is that of no transition
        // class: no candidate explains the log exactly.
        let mut pairs = 0;
        'pairs: for (index, &one) in detected.iter().enumerate() {
            for &two in &detected[index + 1..] {
                if one.site == two.site {
                    continue;
                }
                let seen = stuck_at_failures(&netlist, &[one, two], &patterns);
                if classes.iter().any(|class| class.failures == seen) {
                    continue;
                }
                let diagnosis = diagnoser
                    .diagnose(&tester.log(&every, &seen, None), usize::MAX)
                    .unwrap();
                check_ranking(&diagnosis, &classes, &seen, &|_| true, usize::MAX);
                assert_eq!(diagnosis.exact(), 0, "{name}: {one:?} and {two:?}");
                assert!(diagnosis
                    .ranked()
                    .iter()
                    .all(|candidate| candidate.missed + candidate.extra > 0));
                assert!(diagnosis.json().contains("\"exact_candidates\": 0"));
                pairs += 1;
                break 'pairs;
            }
        }
        assert!(
            pairs > 0 || detected.len() < 2,
            "{name}: no pair of stuck-at faults lacks an exact explanation"
        );
        unexplained += pairs;
    }
    assert!(
        empty > 0,
        "no stuck-at log ranked nothing under launch on capture"
    );
    assert!(
        ranked > 0,
        "no stuck-at log ranked a candidate under launch on capture"
    );
    assert!(
        unexplained > 0,
        "no stuck-at log under launch on capture lacked an exact candidate"
    );
}

#[test]
fn a_stuck_at_log_ranks_under_launch_on_shift_with_no_exact_candidate() {
    let mut ranked = 0;
    let mut unexplained = 0;
    for (name, design) in [
        ("hold", hold(("first", "second"))),
        ("and cells", shift::and_cells(("first", "second"))),
    ] {
        let stitched = stitch(&design, 1);
        let order = ChainOrder::from_stitched(&design, &stitched).unwrap();
        let netlist = design.netlist();
        // Every loaded state, with the pushed-out bit 0.
        let patterns = every_vector(netlist);
        let tests: Vec<ShiftPattern> = patterns
            .iter()
            .map(|pattern| ShiftPattern::new(pattern.clone()).with_pushed_out([Tri::Zero]))
            .collect();
        let frames = shift_frames(netlist, &chains(&design, &stitched), &tests);
        let classes = oracle_classes(netlist, &frames);
        let tester = Tester::new(netlist, &order);
        let every: Vec<usize> = (0..tests.len()).collect();
        let mut diagnoser =
            TransitionDiagnoser::on_shift(&design, &stitched, &tests, &order).unwrap();
        for fault in common::raw_faults(netlist) {
            let seen = stuck_at_failures(netlist, &[fault], &patterns);
            if seen.is_empty() {
                continue;
            }
            let diagnosis = diagnoser
                .diagnose(&tester.log(&every, &seen, None), usize::MAX)
                .unwrap();
            check_ranking(&diagnosis, &classes, &seen, &|_| true, usize::MAX);
            assert_eq!(
                diagnosis.known_points(),
                tests.len() as u64 * tester.observed as u64,
                "{name}: {fault:?}"
            );
            ranked += usize::from(!diagnosis.ranked().is_empty());
            unexplained += usize::from(!diagnosis.ranked().is_empty() || diagnosis.exact() == 0);
        }
    }
    assert!(
        ranked > 0,
        "no stuck-at log ranked a candidate under launch on shift"
    );
    assert!(
        unexplained > 0,
        "no stuck-at log under launch on shift lacked an exact candidate"
    );
}

/// The circuit of the module documentation: a cell capturing `d = NOT q`
/// behind `s = a + q`, with `s` and `d` observed.
fn toggle() -> (Netlist, Vec<Pattern>) {
    let mut builder = NetlistBuilder::new();
    let (a, q, d, s) = (
        builder.net("a"),
        builder.net("q"),
        builder.net("d"),
        builder.net("s"),
    );
    builder.add_primary_input(a);
    builder.add_gate(GateKind::Not, d, &[q]);
    builder.add_scan_cell(q, d);
    builder.add_gate(GateKind::Or, s, &[a, q]);
    builder.add_primary_output(s);
    let netlist = common::build(builder);
    let patterns = [[0, 0], [1, 0], [0, 1], [1, 1]].map(|values| {
        Pattern::new(values.map(|value| if value == 1 { Tri::One } else { Tri::Zero }))
    });
    (netlist, patterns.to_vec())
}

#[test]
fn the_json_has_a_fixed_shape() {
    let (netlist, patterns) = toggle();
    let chains = ChainOrder::new(vec![vec![ScanCellId(0)]]);
    let mut diagnoser = TransitionDiagnoser::on_capture(&netlist, &patterns, &chains).unwrap();
    // The failures of `q` slow to rise: `s` and `d` on `00`, then `d` on
    // `10`. Four classes match one of them: `q` slow to rise alone, which
    // is exact; the class of `d` slow to fall, which crosses the inverter
    // and so holds `q` at 0 too; `s` slow to rise, and its output pin; and
    // the pin of `q` at the OR gate, slow to rise.
    let at = |pattern, observation| Failure {
        pattern,
        observation,
    };
    let log = FailureLog {
        applied: vec![0, 1, 2, 3],
        failures: vec![
            at(0, Observation::Output { index: 0 }),
            at(
                0,
                Observation::Scan {
                    chain: 0,
                    position: 0,
                },
            ),
            at(
                1,
                Observation::Scan {
                    chain: 0,
                    position: 0,
                },
            ),
        ],
        cut_after: None,
    };
    let diagnosis = diagnoser.diagnose(&log, 8).unwrap();
    assert_eq!(
        diagnosis.json(),
        concat!(
            "{\n",
            "  \"schema\": \"dft-atpg/diagnosis/transition/1\",\n",
            "  \"fault_model\": \"transition\",\n",
            "  \"launch\": \"capture\",\n",
            "  \"applied\": 4,\n",
            "  \"failures\": 3,\n",
            "  \"log_cut\": false,\n",
            "  \"known_points\": 8,\n",
            "  \"candidates\": 4,\n",
            "  \"exact_candidates\": 1,\n",
            "  \"candidates_cut\": 0,\n",
            "  \"ranked\": [\n",
            "    {\n",
            "      \"matched\": 3,\n",
            "      \"missed\": 0,\n",
            "      \"extra\": 0,\n",
            "      \"equivalent_faults\": [\n",
            "        {\"transition\": \"slow_to_rise\", \"site\": \"stem\", \"net\": \"q\"}\n",
            "      ]\n",
            "    },\n",
            "    {\n",
            "      \"matched\": 2,\n",
            "      \"missed\": 1,\n",
            "      \"extra\": 0,\n",
            "      \"equivalent_faults\": [\n",
            "        {\"transition\": \"slow_to_fall\", \"site\": \"stem\", \"net\": \"d\"},\n",
            "        {\"transition\": \"slow_to_rise\", \"site\": \"pin\", \"net\": \"q\", \"pin\": 0, \"reader\": \"input 0 of gate 0\"},\n",
            "        {\"transition\": \"slow_to_fall\", \"site\": \"pin\", \"net\": \"d\", \"pin\": 4, \"reader\": \"the data input of scan cell 0\"}\n",
            "      ]\n",
            "    },\n",
            "    {\n",
            "      \"matched\": 1,\n",
            "      \"missed\": 2,\n",
            "      \"extra\": 0,\n",
            "      \"equivalent_faults\": [\n",
            "        {\"transition\": \"slow_to_rise\", \"site\": \"stem\", \"net\": \"s\"},\n",
            "        {\"transition\": \"slow_to_rise\", \"site\": \"pin\", \"net\": \"s\", \"pin\": 3, \"reader\": \"primary output 0\"}\n",
            "      ]\n",
            "    },\n",
            "    {\n",
            "      \"matched\": 1,\n",
            "      \"missed\": 2,\n",
            "      \"extra\": 0,\n",
            "      \"equivalent_faults\": [\n",
            "        {\"transition\": \"slow_to_rise\", \"site\": \"pin\", \"net\": \"q\", \"pin\": 2, \"reader\": \"input 1 of gate 1\"}\n",
            "      ]\n",
            "    }\n",
            "  ]\n",
            "}\n",
        )
    );
    assert_eq!(
        diagnoser.diagnose(&log, 8).unwrap().json(),
        diagnosis.json()
    );

    // The limit bounds the ranked list alone.
    let cut = diagnoser.diagnose(&log, 2).unwrap();
    assert_eq!(cut.json().matches("\"matched\":").count(), 2);
    assert!(cut.json().contains("\"candidates\": 4,"));
    assert!(cut.json().contains("\"exact_candidates\": 1,"));
    assert!(cut.json().contains("\"candidates_cut\": 2,"));
    assert!(!cut.json().contains("\"net\": \"s\""));

    // An empty log.
    let empty = FailureLog {
        applied: vec![],
        failures: vec![],
        cut_after: None,
    };
    assert_eq!(
        diagnoser.diagnose(&empty, 8).unwrap().json(),
        concat!(
            "{\n",
            "  \"schema\": \"dft-atpg/diagnosis/transition/1\",\n",
            "  \"fault_model\": \"transition\",\n",
            "  \"launch\": \"capture\",\n",
            "  \"applied\": 0,\n",
            "  \"failures\": 0,\n",
            "  \"log_cut\": false,\n",
            "  \"known_points\": 0,\n",
            "  \"candidates\": 0,\n",
            "  \"exact_candidates\": 0,\n",
            "  \"candidates_cut\": 0,\n",
            "  \"ranked\": []\n",
            "}\n",
        )
    );
}

#[test]
fn the_launch_on_shift_json_names_the_scheme_and_the_buffer_class() {
    // `hold`: `y = qa en`, `z = BUF qb`, with the chain `first` then
    // `second`. Loading `qa` = 1 and `qb` = 0 with `en` = 1 leaves frame 1
    // with `qa` = 0, the bit now in `second`, so `y` rises at the last
    // shift and fails. `y` slow to rise matches that failure exactly, as
    // does the pin of `qa` at the AND gate; `qa` slow to rise matches it
    // too but also predicts the data input of its own cell. Each of the
    // three is a class of its own.
    let design = hold(("first", "second"));
    let netlist = design.netlist();
    let stitched = stitch(&design, 1);
    let order = ChainOrder::from_stitched(&design, &stitched).unwrap();
    let test = |loaded: &str, pushed: &str| {
        let parse = |text: &str| -> Vec<Tri> {
            text.chars()
                .map(|character| match character {
                    '0' => Tri::Zero,
                    '1' => Tri::One,
                    'X' => Tri::Unknown,
                    other => panic!("`{other}` is not a pattern value"),
                })
                .collect()
        };
        ShiftPattern::new(Pattern::new(parse(loaded))).with_pushed_out(parse(pushed))
    };
    let tests = [test("0110", "")];
    let mut diagnoser = TransitionDiagnoser::on_shift(&design, &stitched, &tests, &order).unwrap();
    assert_eq!(diagnoser.scheme(), LaunchScheme::OnShift);
    let y = netlist.net_id("y").unwrap();
    let log = FailureLog {
        applied: vec![0],
        failures: vec![Failure {
            pattern: 0,
            observation: Observation::Output { index: 0 },
        }],
        cut_after: None,
    };
    let diagnosis = diagnoser.diagnose(&log, 8).unwrap();
    // The cell of `qa` captures its own output, so `qa` slow to rise also
    // fails the cell's data input, which passed: that class is not exact.
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (3, 2));
    assert_eq!(
        candidate_of(&diagnosis, FaultSite::Stem(y).slow_to_rise())
            .unwrap()
            .extra,
        0
    );
    let json = diagnosis.json();
    assert!(json.starts_with(concat!(
        "{\n",
        "  \"schema\": \"dft-atpg/diagnosis/transition/1\",\n",
        "  \"fault_model\": \"transition\",\n",
        "  \"launch\": \"shift\",\n",
        "  \"applied\": 1,\n",
    )));
    assert!(json.contains(&format!(
        "{{\"transition\": \"slow_to_rise\", \"site\": \"stem\", \"net\": \"{}\"}}",
        netlist.net_name(y)
    )));

    // The buffer's class lists its three members, both sides of the
    // buffer, in raw order: the stem of `z`, the pin of `qb` at the buffer
    // and the pin of `z` at the primary output. Loading `qa` = 0 and
    // `qb` = 1 with the pushed-out bit 0 raises `z` at the last shift, and
    // only that class fails `z` and nothing else. The stem of `qb` is read
    // by its cell as well, so it is a class of its own: slow to rise, it
    // fails `z` and the data input of its cell, which passed.
    let tests = [test("0001", "0")];
    let mut diagnoser = TransitionDiagnoser::on_shift(&design, &stitched, &tests, &order).unwrap();
    let log = FailureLog {
        applied: vec![0],
        failures: vec![Failure {
            pattern: 0,
            observation: Observation::Output { index: 1 },
        }],
        cut_after: None,
    };
    let diagnosis = diagnoser.diagnose(&log, 8).unwrap();
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (2, 1));
    let (z, qb) = (netlist.net_id("z").unwrap(), netlist.net_id("qb").unwrap());
    let buffer = &diagnosis.ranked()[0].equivalent_faults;
    let of_site = |site: FaultSite| buffer.iter().filter(|fault| fault.site == site).count();
    assert_eq!(
        (
            buffer.len(),
            of_site(FaultSite::Stem(z)),
            of_site(FaultSite::Stem(qb)),
            buffer
                .iter()
                .filter(|fault| matches!(fault.site, FaultSite::Pin(_)))
                .count(),
        ),
        (3, 1, 0, 2)
    );
    assert!(buffer
        .iter()
        .all(|fault| fault.transition == dft_atpg::fault::Transition::SlowToRise));
    let stem = &diagnosis.ranked()[1];
    assert_eq!(
        (
            stem.equivalent_faults.clone(),
            (stem.matched, stem.missed, stem.extra)
        ),
        (vec![FaultSite::Stem(qb).slow_to_rise()], (1, 0, 1))
    );
    let json = diagnosis.json();
    assert_eq!(json.matches("\"transition\": \"slow_to_rise\"").count(), 4);
    assert!(!json.contains("slow_to_fall"));
}

/// A launch-on-capture test of `toggle` with (a, q) = (`a`, 0), where
/// `a` is one of `0`, `1` or `X`.
fn toggle_test(a: Tri) -> Pattern {
    Pattern::new([a, Tri::Zero])
}

#[test]
fn an_unknown_point_is_neither_a_failure_nor_a_pass_under_launch_on_capture() {
    let (netlist, _) = toggle();
    let chains = ChainOrder::new(vec![vec![ScanCellId(0)]]);
    let (q, d, s) = (
        netlist.net_id("q").unwrap(),
        netlist.net_id("d").unwrap(),
        netlist.net_id("s").unwrap(),
    );
    let (slow_rise, slow_fall) = (
        FaultSite::Stem(q).slow_to_rise(),
        FaultSite::Stem(d).slow_to_fall(),
    );
    let log = |pins: &[usize]| FailureLog {
        applied: vec![0],
        failures: pins
            .iter()
            .map(|&pin| Failure {
                pattern: 0,
                observation: if pin == 0 {
                    Observation::Output { index: 0 }
                } else {
                    Observation::Scan {
                        chain: 0,
                        position: 0,
                    }
                },
            })
            .collect(),
        cut_after: None,
    };

    // With a = 0, frame 1 holds `s` = 0 and `d` = 1, and frame 2, with
    // q = 1, holds `s` = 1 and `d` = 0. `q` slow to rise fails both points;
    // `d` slow to fall fails `d` alone, and `s` slow to rise `s` alone.
    let known = [toggle_test(Tri::Zero)];
    let mut diagnoser = TransitionDiagnoser::on_capture(&netlist, &known, &chains).unwrap();
    let diagnosis = diagnoser.diagnose(&log(&[1]), 8).unwrap();
    assert_eq!(
        counts(&diagnosis, slow_rise),
        (1, 0, 1),
        "`s` passed and is extra"
    );
    assert_eq!(counts(&diagnosis, slow_fall), (1, 0, 0));
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (2, 1));
    let diagnosis = diagnoser.diagnose(&log(&[0]), 8).unwrap();
    assert_eq!(
        counts(&diagnosis, slow_rise),
        (1, 0, 1),
        "`d` passed and is extra"
    );
    assert_eq!(
        counts(&diagnosis, FaultSite::Stem(s).slow_to_rise()),
        (1, 0, 0)
    );
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (3, 2));

    // With a = X, frame 2 holds `s` = X on either side of every fault. A
    // failure at `s` is predicted by nothing, so one seen there is
    // missed; and a pass there is predicted by nothing, so it is not extra.
    let unknown = [toggle_test(Tri::Unknown)];
    let mut diagnoser = TransitionDiagnoser::on_capture(&netlist, &unknown, &chains).unwrap();
    assert_eq!(diagnoser.diagnose(&log(&[1]), 8).unwrap().known_points(), 2);
    let diagnosis = diagnoser.diagnose(&log(&[1]), 8).unwrap();
    assert_eq!(
        counts(&diagnosis, slow_rise),
        (1, 0, 0),
        "the pass at `s` is not extra"
    );
    assert_eq!(counts(&diagnosis, slow_fall), (1, 0, 0));
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (2, 2));
    let diagnosis = diagnoser.diagnose(&log(&[0]), 8).unwrap();
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (0, 0));
    assert!(diagnosis.ranked().is_empty());
    assert_eq!((diagnosis.failures(), diagnosis.known_points()), (1, 2));
    let diagnosis = diagnoser.diagnose(&log(&[0, 1]), 8).unwrap();
    assert_eq!(
        counts(&diagnosis, slow_rise),
        (1, 1, 0),
        "the failure at `s` is missed"
    );
    assert_eq!(counts(&diagnosis, slow_fall), (1, 1, 0));
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (2, 0));
}

#[test]
fn an_unknown_pushed_out_bit_launches_nothing_under_launch_on_shift() {
    // `hold` loads `qa` = 0 and `qb` = 1 with `en` = 0. Frame 1 holds
    // `qa` = 1, the bit now in `second`, and `z` at the pushed-out bit;
    // frame 2 holds `z` = 1. `z` rises only when that bit was 0, and then
    // the buffer's class alone fails `z`: the stem of `qb` fails its
    // cell's data input too.
    let design = hold(("first", "second"));
    let stitched = stitch(&design, 1);
    let order = ChainOrder::from_stitched(&design, &stitched).unwrap();
    let bit = |character: char| match character {
        '0' => Tri::Zero,
        '1' => Tri::One,
        'X' => Tri::Unknown,
        other => panic!("`{other}` is not a pattern value"),
    };
    let test = |pushed: &str| {
        ShiftPattern::new(Pattern::new([Tri::Zero, Tri::Zero, Tri::Zero, Tri::One]))
            .with_pushed_out(pushed.chars().map(bit).collect::<Vec<Tri>>())
    };
    let log = FailureLog {
        applied: vec![0],
        failures: vec![Failure {
            pattern: 0,
            observation: Observation::Output { index: 1 },
        }],
        cut_after: None,
    };

    let tests = [test("0")];
    let mut diagnoser = TransitionDiagnoser::on_shift(&design, &stitched, &tests, &order).unwrap();
    let diagnosis = diagnoser.diagnose(&log, 8).unwrap();
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (2, 1));

    // Unknown, or not given: nothing launches `z`, and no class predicts
    // a failure at it.
    for pushed in ["X", ""] {
        let tests = [test(pushed)];
        let mut diagnoser =
            TransitionDiagnoser::on_shift(&design, &stitched, &tests, &order).unwrap();
        let diagnosis = diagnoser.diagnose(&log, 8).unwrap();
        assert_eq!(
            (
                diagnosis.candidates(),
                diagnosis.ranked().len(),
                diagnosis.known_points()
            ),
            (0, 0, 4),
            "pushed-out bit `{pushed}`"
        );
    }

    // One: `z` is 1 in both frames, so the rise is never launched and the
    // fall changes nothing.
    let tests = [test("1")];
    let mut diagnoser = TransitionDiagnoser::on_shift(&design, &stitched, &tests, &order).unwrap();
    let diagnosis = diagnoser.diagnose(&log, 8).unwrap();
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (0, 0));
}

#[test]
fn the_log_and_setup_errors_are_typed_under_both_schemes() {
    let (netlist, patterns) = toggle();
    let chains = ChainOrder::new(vec![vec![ScanCellId(0)]]);
    let log = |applied: &[usize], failures: Vec<Failure>, cut_after: Option<usize>| FailureLog {
        applied: applied.to_vec(),
        failures,
        cut_after,
    };
    let output = |pattern: usize, index: usize| Failure {
        pattern,
        observation: Observation::Output { index },
    };
    let scan = |pattern: usize, chain: usize, position: usize| Failure {
        pattern,
        observation: Observation::Scan { chain, position },
    };
    let cases = [
        (
            log(&[0, 4], vec![], None),
            LogError::UnknownAppliedPattern {
                index: 1,
                pattern: 4,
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
            log(&[0, 1], vec![scan(1, 1, 0)], None),
            LogError::UnknownChain {
                failure: 0,
                chain: 1,
            },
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

    // Launch on capture.
    let mut short = patterns.clone();
    short[1] = Pattern::new([Tri::Zero]);
    assert_eq!(
        TransitionDiagnoser::on_capture(&netlist, &short, &ChainOrder::none()).err(),
        Some(SetupError::Pattern(SimulationError::PatternLength {
            pattern: 1,
            expected: 2,
            found: 1,
        }))
    );
    assert_eq!(
        TransitionDiagnoser::on_capture(
            &netlist,
            &patterns,
            &ChainOrder::new(vec![vec![ScanCellId(1)]])
        )
        .err(),
        Some(SetupError::UnknownCell {
            chain: 0,
            position: 0,
            cell: ScanCellId(1),
        })
    );
    let mut diagnoser = TransitionDiagnoser::on_capture(&netlist, &patterns, &chains).unwrap();
    for (log, error) in &cases {
        assert_eq!(diagnoser.diagnose(log, 8), Err(error.clone()), "{log:?}");
    }
    // `toggle` has one primary output and one cell on its chain; `hold`,
    // below, has two of each.
    assert_eq!(
        diagnoser.diagnose(&log(&[0], vec![output(0, 1)], None), 8),
        Err(LogError::UnknownOutput {
            failure: 0,
            output: 1,
        })
    );
    assert_eq!(
        diagnoser.diagnose(&log(&[0, 1], vec![scan(1, 0, 1)], None), 8),
        Err(LogError::UnknownPosition {
            failure: 0,
            chain: 0,
            position: 1,
        })
    );

    // Launch on shift, with a log over the same four tests.
    let design = hold(("first", "second"));
    let stitched = stitch(&design, 1);
    let order = ChainOrder::from_stitched(&design, &stitched).unwrap();
    let tests = vec![ShiftPattern::new(Pattern::new([Tri::Zero; 4])); 4];
    let mut diagnoser = TransitionDiagnoser::on_shift(&design, &stitched, &tests, &order).unwrap();
    for (log, error) in &cases {
        assert_eq!(diagnoser.diagnose(log, 8), Err(error.clone()), "{log:?}");
    }
    // The tests and the chain order are checked against the design.
    let too_many = [
        tests[0].clone(),
        tests[0].clone().with_pushed_out([Tri::Zero, Tri::Zero]),
    ];
    assert_eq!(
        TransitionDiagnoser::on_shift(&design, &stitched, &too_many, &order).err(),
        Some(SetupError::Pattern(SimulationError::PushedOutLength {
            pattern: 1,
            expected: 1,
            found: 2,
        }))
    );
    let short = [ShiftPattern::new(Pattern::new([Tri::Zero; 3]))];
    assert_eq!(
        TransitionDiagnoser::on_shift(&design, &stitched, &short, &order).err(),
        Some(SetupError::Pattern(SimulationError::PatternLength {
            pattern: 0,
            expected: 4,
            found: 3,
        }))
    );
    assert_eq!(
        TransitionDiagnoser::on_shift(
            &design,
            &stitched,
            &tests,
            &ChainOrder::new(vec![vec![ScanCellId(2)]])
        )
        .err(),
        Some(SetupError::UnknownCell {
            chain: 0,
            position: 0,
            cell: ScanCellId(2),
        })
    );
    // A flip-flop with a reset is refused before the tests are read.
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
    let stitched = stitch(&design, 1);
    let error = SetupError::Shift(LaunchOnShiftError::Reset {
        flip_flop: "flag".to_owned(),
    });
    assert_eq!(
        TransitionDiagnoser::on_shift(&design, &stitched, &short, &ChainOrder::none()).err(),
        Some(error.clone())
    );
    assert_eq!(
        error.to_string(),
        "flip-flop `flag` has a reset, which launch-on-shift simulation does not model"
    );
}
