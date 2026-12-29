//! Diagnosis from the failing responses of an at-speed test: which
//! transition faults explain the observation points that failed when a
//! launch-on-capture or a launch-on-shift test set was applied.
//!
//! # Sources
//!
//! Provenance: original construction. A transition fault is slow to
//! change, so a test detects it in two frames, as
//! [`sim`](crate::sim) defines it: frame 1 leaves the site at a definite
//! value, the one the delayed edge starts from, and frame 2 detects the
//! site stuck at that value. A class therefore *predicts* a failure at an
//! observation point of a test exactly when both hold there, and the
//! class is diagnosed by comparing the failures it predicts with the
//! failures a tester saw. The rule is the simulator's own,
//! [`detection_points`](crate::sim::TransitionSimulator::detection_points),
//! so the diagnoser and a fault simulation never disagree on what a test
//! detects; the log, its validation, what is known, the three counts and
//! the ranking are those of the [module](super) and are shared with
//! stuck-at diagnosis. Nothing is stored between two diagnoses; a
//! [`TransitionDictionary`](super::TransitionDictionary) stores the
//! predictions for that.
//!
//! # The two launch schemes
//!
//! [`on_capture`](TransitionDiagnoser::on_capture) takes the
//! [`Pattern`]s of a launch-on-capture set: each is its own frame 1, and
//! the state it captures drives frame 2.
//! [`on_shift`](TransitionDiagnoser::on_shift) takes the
//! [`ShiftPattern`]s of a launch-on-shift set with the stitched design
//! whose chain map orders them: frame 1 is the scan state one shift
//! before the load is complete, its last bit coming from the
//! pushed-out bits the pattern gives, and frame 2 the loaded state. An
//! unknown bit launches nothing, so a failure there is predicted by no
//! class, and a pass there is never extra.
//!
//! # The report
//!
//! [`TransitionDiagnosis`] carries what a [`Diagnosis`](super::Diagnosis)
//! does, the [`scheme`](TransitionDiagnosis::scheme) the tests launched
//! under and how many points the log covers, since a cut log ties every
//! class that predicts its failures. Its JSON names the fault model and
//! the scheme, and lists every raw fault of a class with its site and the
//! edge it delays, `slow_to_rise` or `slow_to_fall`; a class that crosses
//! an inverter lists both.
//!
//! The schema is `dft-atpg/diagnosis/transition/1`. For a netlist with
//! library cells it is `dft-atpg/diagnosis/transition/2`, under which a
//! stem fault on a net that a cell output drives also has `driver`, that
//! pin as `instance/pin`, and the `reader` of a cell input pin is
//! `instance/pin` too.
//!
//! ```
//! use dft_atpg::diagnosis::{ChainOrder, Failure, FailureLog, Observation, TransitionDiagnoser};
//! use dft_atpg::fault::{FaultSite, GateKind, NetlistBuilder, ScanCellId, Transition};
//! use dft_atpg::sim::{LaunchScheme, Pattern, Tri};
//!
//! let mut builder = NetlistBuilder::new();
//! let (a, q, d, s) = (builder.net("a"), builder.net("q"), builder.net("d"), builder.net("s"));
//! builder.add_primary_input(a);
//! builder.add_gate(GateKind::Not, d, &[q]);
//! builder.add_scan_cell(q, d);
//! builder.add_gate(GateKind::Or, s, &[a, q]);
//! builder.add_primary_output(s);
//! let netlist = builder.build()?;
//!
//! // The cell captures `d = NOT q`. With (a, q) = (0, 0), frame 2 holds
//! // q = 1 and raises `s` from 0 to 1 and lowers `d` from 1 to 0.
//! let patterns = [[0, 0], [1, 0], [0, 1], [1, 1]].map(|values| {
//!     Pattern::new(values.map(|value| if value == 1 { Tri::One } else { Tri::Zero }))
//! });
//! // The chain names the cell, so its data input is observed too.
//! let chains = ChainOrder::new(vec![vec![ScanCellId(0)]]);
//! let mut diagnoser = TransitionDiagnoser::on_capture(&netlist, &patterns, &chains)?;
//!
//! // `q` slow to rise keeps q at 0 in frame 2 of the patterns that launch
//! // it at 0: `00`, where it fails `s` and `d`, and `10`, where it fails
//! // `d` alone. Nothing else predicts exactly those three failures: `d`
//! // slow to fall fails `d` on the same two patterns but never `s`.
//! let at = |pattern, observation| Failure { pattern, observation };
//! let log = FailureLog {
//!     applied: vec![0, 1, 2, 3],
//!     failures: vec![
//!         at(0, Observation::Output { index: 0 }),
//!         at(0, Observation::Scan { chain: 0, position: 0 }),
//!         at(1, Observation::Scan { chain: 0, position: 0 }),
//!     ],
//!     cut_after: None,
//! };
//! let diagnosis = diagnoser.diagnose(&log, 8)?;
//!
//! assert_eq!(diagnosis.scheme(), LaunchScheme::OnCapture);
//! assert_eq!((diagnosis.candidates(), diagnosis.exact()), (4, 1));
//! assert_eq!((diagnosis.applied(), diagnosis.known_points()), (4, 8));
//! let first = &diagnosis.ranked()[0];
//! assert_eq!((first.matched, first.missed, first.extra), (3, 0, 0));
//! assert_eq!(first.equivalent_faults, [FaultSite::Stem(q).slow_to_rise()]);
//! assert_eq!(diagnosis.ranked()[1].equivalent_faults.len(), 3);
//! assert!(diagnosis.json().contains("\"launch\": \"capture\","));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use crate::fault::{CollapsedTransitionFaults, Netlist, TransitionFault};
use crate::scan::{Design, Stitched};
use crate::sim::{
    check_patterns, LaunchOnShiftSimulator, LaunchScheme, Pattern, ShiftPattern,
    TransitionSimulator,
};

use super::{
    chunk_of, classes, rank, score, ChainOrder, FailureLog, Knowledge, Layout, LogError, Score,
    SetupError,
};

/// The `schema` value of every transition diagnosis. It names the members
/// of the JSON; a change to them is a change to this value.
pub(super) const SCHEMA: &str = "dft-atpg/diagnosis/transition/1";

/// The `schema` value for a netlist with library cells, whose stem faults
/// can have a `driver` member and whose `reader` can name a cell pin.
pub(super) const LIBRARY_SCHEMA: &str = "dft-atpg/diagnosis/transition/2";

/// One ranked equivalence class of transition faults.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TransitionCandidate {
    /// Every raw fault of the class, in raw order.
    pub equivalent_faults: Vec<TransitionFault>,
    /// Known points that failed and the class predicts.
    pub matched: u64,
    /// Known points that failed and the class does not predict.
    pub missed: u64,
    /// Known points that passed and the class predicts a failure at.
    pub extra: u64,
}

/// What a [`FailureLog`] says about the transition faults of a netlist on
/// an at-speed test set.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TransitionDiagnosis<'a> {
    pub(super) netlist: &'a Netlist,
    pub(super) scheme: LaunchScheme,
    pub(super) applied: usize,
    pub(super) failures: usize,
    pub(super) known_points: u64,
    pub(super) log_cut: bool,
    pub(super) candidates: usize,
    pub(super) exact: usize,
    pub(super) ranked: Vec<TransitionCandidate>,
}

impl<'a> TransitionDiagnosis<'a> {
    /// Returns how the tests the log names launched their faults.
    pub fn scheme(&self) -> LaunchScheme {
        self.scheme
    }

    /// Returns how many tests the log says were applied.
    pub fn applied(&self) -> usize {
        self.applied
    }

    /// Returns how many failures the log holds.
    pub fn failures(&self) -> usize {
        self.failures
    }

    /// Returns how many observation points the log covers: those of the
    /// applied tests the chain order lists, through the cut if there is
    /// one. Every known point either failed or passed.
    pub fn known_points(&self) -> u64 {
        self.known_points
    }

    /// Returns whether the log was cut, so that what came after the cut
    /// is unknown and every tie is a tie on the known part alone.
    pub fn log_cut(&self) -> bool {
        self.log_cut
    }

    /// Returns how many classes matched at least one failure, before the
    /// limit.
    pub fn candidates(&self) -> usize {
        self.candidates
    }

    /// Returns how many candidates explain every known failure and
    /// nothing else, before the limit.
    pub fn exact(&self) -> usize {
        self.exact
    }

    /// Returns how many candidates the limit left out of
    /// [`ranked`](Self::ranked).
    pub fn candidates_cut(&self) -> usize {
        self.candidates - self.ranked.len()
    }

    /// Returns the ranked candidates, the best first and at most `limit`
    /// of them.
    pub fn ranked(&self) -> &[TransitionCandidate] {
        &self.ranked
    }

    /// Returns the diagnosis as JSON, in the format the module
    /// documentation describes.
    pub fn json(&self) -> String {
        super::json::write_transition(self)
    }
}

/// The simulator of one launch scheme, and the tests it takes.
pub(super) enum Frames<'a> {
    /// Launch on capture: every test is a [`Pattern`], its own frame 1.
    Capture {
        simulator: TransitionSimulator<'a>,
        tests: &'a [Pattern],
    },
    /// Launch on shift: every test is a [`ShiftPattern`], the loaded
    /// state of frame 2 and the pushed-out bits of frame 1.
    Shift {
        simulator: LaunchOnShiftSimulator<'a>,
        tests: &'a [ShiftPattern],
    },
}

impl<'a> Frames<'a> {
    /// Returns the netlist the tests apply to.
    fn netlist(&self) -> &'a Netlist {
        match self {
            Frames::Capture { simulator, .. } => simulator.netlist(),
            Frames::Shift { simulator, .. } => simulator.netlist(),
        }
    }

    /// Returns the scheme that makes the frames.
    fn scheme(&self) -> LaunchScheme {
        match self {
            Frames::Capture { .. } => LaunchScheme::OnCapture,
            Frames::Shift { .. } => LaunchScheme::OnShift,
        }
    }

    /// Returns how many tests there are.
    pub(super) fn len(&self) -> usize {
        match self {
            Frames::Capture { tests, .. } => tests.len(),
            Frames::Shift { tests, .. } => tests.len(),
        }
    }

    /// Runs both frames of the tests of batch `batch` and gives `take`,
    /// for every fault of `faults` in order, its index and the lanes at
    /// which each observation pin definitely detects it.
    pub(super) fn points(
        &mut self,
        batch: usize,
        faults: impl Iterator<Item = TransitionFault>,
        take: &mut dyn FnMut(usize, Vec<u64>),
    ) {
        match self {
            Frames::Capture { simulator, tests } => {
                simulator
                    .simulate(chunk_of(tests, batch))
                    .expect("the patterns were checked when the diagnoser was built");
                for (class, fault) in faults.enumerate() {
                    take(class, simulator.detection_points(fault));
                }
            }
            Frames::Shift { simulator, tests } => {
                simulator
                    .simulate(chunk_of(tests, batch))
                    .expect("the tests were checked when the diagnoser was built");
                for (class, fault) in faults.enumerate() {
                    take(class, simulator.detection_points(fault));
                }
            }
        }
    }
}

/// Diagnosis of the transition faults of one netlist on one at-speed test
/// set, launched on capture or on shift.
///
/// Built by [`on_capture`](Self::on_capture) or
/// [`on_shift`](Self::on_shift) for a test set and the chain order its
/// scan positions follow. Every transition fault equivalence class of the
/// netlist is scored on each log.
pub struct TransitionDiagnoser<'a> {
    pub(super) frames: Frames<'a>,
    /// One entry per equivalence class, in class order: the fault that
    /// names it and its raw faults.
    pub(super) classes: Vec<(TransitionFault, Vec<TransitionFault>)>,
    pub(super) layout: Layout,
}

impl<'a> TransitionDiagnoser<'a> {
    /// Creates a diagnoser for the transition faults of `netlist` on the
    /// launch-on-capture `patterns`, whose scan cells a log names through
    /// `chains`.
    ///
    /// # Errors
    ///
    /// Returns the first problem found: a pattern of the wrong length,
    /// then, chain by chain and position by position, a scan cell the
    /// netlist does not have or one that an earlier position names too.
    pub fn on_capture(
        netlist: &'a Netlist,
        patterns: &'a [Pattern],
        chains: &ChainOrder,
    ) -> Result<Self, SetupError> {
        check_patterns(netlist, patterns).map_err(SetupError::Pattern)?;
        // An empty worklist: the diagnoser walks each class itself.
        let simulator = TransitionSimulator::with_faults(netlist, []);
        Self::assemble(
            Frames::Capture {
                simulator,
                tests: patterns,
            },
            chains,
        )
    }

    /// Creates a diagnoser for the transition faults of the netlist of
    /// `design` on the launch-on-shift `tests`, which the chain map of
    /// `stitched` orders and whose scan cells a log names through
    /// `chains`. [`ChainOrder::from_stitched`] gives that order for a
    /// tester that observes every cell.
    ///
    /// # Errors
    ///
    /// Returns the first problem found: a flip-flop of the design with a
    /// reset or a chain map that does not fit the design; then a test of
    /// the wrong length or with pushed-out bits that are not one per
    /// chain; then, chain by chain and position by position, a scan cell
    /// the netlist does not have or one that an earlier position names
    /// too.
    pub fn on_shift(
        design: &'a Design,
        stitched: &Stitched,
        tests: &'a [ShiftPattern],
        chains: &ChainOrder,
    ) -> Result<Self, SetupError> {
        // An empty worklist: the diagnoser walks each class itself.
        let simulator =
            LaunchOnShiftSimulator::with_faults(design, stitched, []).map_err(SetupError::Shift)?;
        simulator.check(tests).map_err(SetupError::Pattern)?;
        Self::assemble(Frames::Shift { simulator, tests }, chains)
    }

    /// Returns the netlist being diagnosed.
    pub fn netlist(&self) -> &'a Netlist {
        self.frames.netlist()
    }

    /// Returns how the tests launch their faults.
    pub fn scheme(&self) -> LaunchScheme {
        self.frames.scheme()
    }

    /// Scores every transition fault equivalence class on `log` and ranks
    /// the candidates, as [`Diagnoser::diagnose`](super::Diagnoser::diagnose)
    /// does for stuck-at faults.
    ///
    /// # Errors
    ///
    /// Returns the first [`LogError`] found: in
    /// [`applied`](FailureLog::applied), then in
    /// [`failures`](FailureLog::failures), then in
    /// [`cut_after`](FailureLog::cut_after).
    pub fn diagnose(
        &mut self,
        log: &FailureLog,
        limit: usize,
    ) -> Result<TransitionDiagnosis<'a>, LogError> {
        let knowledge = self.layout.knowledge(self.frames.len(), log)?;
        let Self {
            frames,
            classes,
            layout: _,
        } = self;
        let scores = score(
            classes.len(),
            log.failures.len(),
            &knowledge,
            |batch, take| frames.points(batch, classes.iter().map(|&(fault, _)| fault), take),
        );
        Ok(report(
            frames.netlist(),
            frames.scheme(),
            classes,
            log,
            &knowledge,
            &scores,
            limit,
        ))
    }

    /// Places `chains` over the netlist of `frames` and groups its
    /// transition faults into classes.
    fn assemble(frames: Frames<'a>, chains: &ChainOrder) -> Result<Self, SetupError> {
        let netlist = frames.netlist();
        let layout = Layout::new(netlist, chains)?;
        let classes = transition_classes(netlist);
        Ok(Self {
            frames,
            classes,
            layout,
        })
    }
}

/// Ranks `scores`, one per class of `classes`, into the diagnosis of
/// `log`.
pub(super) fn report<'a>(
    netlist: &'a Netlist,
    scheme: LaunchScheme,
    classes: &[(TransitionFault, Vec<TransitionFault>)],
    log: &FailureLog,
    knowledge: &Knowledge<'_>,
    scores: &[Score],
    limit: usize,
) -> TransitionDiagnosis<'a> {
    let (order, exact) = rank(scores);
    let ranked = order
        .iter()
        .take(limit)
        .map(|&class| {
            let score = scores[class];
            TransitionCandidate {
                equivalent_faults: classes[class].1.clone(),
                matched: score.matched,
                missed: score.missed,
                extra: score.extra,
            }
        })
        .collect();
    TransitionDiagnosis {
        netlist,
        scheme,
        applied: log.applied.len(),
        failures: log.failures.len(),
        known_points: knowledge.points,
        log_cut: knowledge.log_cut,
        candidates: order.len(),
        exact,
        ranked,
    }
}

/// The transition fault classes of `netlist`, as [`classes`] groups them.
pub(super) fn transition_classes(
    netlist: &Netlist,
) -> Vec<(TransitionFault, Vec<TransitionFault>)> {
    classes(
        CollapsedTransitionFaults::new(netlist)
            .mappings()
            .iter()
            .map(|mapping| (mapping.representative, mapping.fault)),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnosis::{Failure, Observation};
    use crate::scan::{Clock, DesignBuilder, Reset};
    use crate::sim::Tri;

    #[test]
    fn shift_dictionary_predicts_without_a_raw_fault_worklist() {
        // Provenance: original construction. A one-cell chain shifts Q
        // from zero to one. A slow rise leaves zero on its capture input.
        let mut builder = DesignBuilder::new("hold");
        let clk = builder.net("clk");
        builder.add_primary_input(clk);
        let q = builder.net("q");
        builder.add_flip_flop("bit", q, q, Clock::rising(clk), Reset::None);
        let design = builder.build().unwrap();
        let stitched = design.stitch(1).unwrap();
        let order = ChainOrder::from_stitched(&design, &stitched).unwrap();
        let patterns =
            [ShiftPattern::new(Pattern::new([Tri::Zero, Tri::One])).with_pushed_out([Tri::Zero])];
        let mut diagnoser =
            TransitionDiagnoser::on_shift(&design, &stitched, &patterns, &order).unwrap();
        let dictionary = diagnoser.dictionary().unwrap();
        let Frames::Shift { simulator, .. } = &diagnoser.frames else {
            unreachable!();
        };
        assert!(simulator.undetected().is_empty());
        assert!(simulator.detections().is_empty());

        let log = FailureLog {
            applied: vec![0],
            failures: vec![Failure {
                pattern: 0,
                observation: Observation::Scan {
                    chain: 0,
                    position: 0,
                },
            }],
            cut_after: None,
        };
        assert!(dictionary.diagnose(&log, 1).unwrap().exact() > 0);
    }
}
