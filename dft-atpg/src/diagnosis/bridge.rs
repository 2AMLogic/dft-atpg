//! Diagnosis from failing responses: which two-net shorts explain the
//! observation points that failed when a pattern set was applied.
//!
//! # Sources
//!
//! Provenance: original construction. A short between two nets is
//! described, like a stuck-at fault, by its *failures*: the pairs of an
//! applied pattern and an observation pin at which the shorted circuit
//! and the good one hold two known, different values. That is the rule
//! [`simulate_bridges`](crate::sim::simulate_bridges) reports a detection
//! under, so a trial is diagnosed by comparing the failures it predicts
//! with the failures a tester saw. The log, its order, what is known, the
//! three counts and the ranking are those of the [module](super) and are
//! shared with stuck-at and transition diagnosis; only the predicted
//! failures differ. Nothing is stored between two diagnoses: every trial
//! is simulated again for each log.
//!
//! # The trials
//!
//! The caller supplies the pairs. Which two nets can short is a question
//! about the layout, not about the graph, so this module answers a
//! failure log for the pairs it is given and proposes none of its own.
//!
//! Each unordered pair counts once, as
//! [`simulate_bridges`](crate::sim::simulate_bridges) counts it: a pair
//! supplied twice, in either orientation, is one pair, and its first
//! occurrence fixes its place among the trials and which of its nets is
//! A. Every pair is tried under each of [`BridgeModel::ALL`], and a model
//! that would close a combinational loop is no trial at all: it is left
//! out of the scoring and counted in
//! [`skipped_feedback`](BridgeDiagnosis::skipped_feedback). A path from A
//! to B, in either direction, skips both wired models, since resolving
//! them reads both drivers; a path from the overwritten stem to the
//! dominant one skips that dominant model. So a pair whose A feeds B
//! leaves [`ADominant`](BridgeModel::ADominant) alone.
//!
//! # The counts
//!
//! A trial predicts a failure at a known point when the good value and
//! the shorted one are both known there and differ. At a known point
//! where either is X it predicts nothing: a failure the tester logged
//! there is [`missed`](BridgeCandidate::missed), and a pass there is
//! never [`extra`](BridgeCandidate::extra). A trial with a match is a
//! *candidate*, and an exact candidate when it missed nothing and
//! predicted nothing extra.
//!
//! # The ranking
//!
//! Candidates are ranked by their mismatches, `missed + extra`, then by
//! `missed`, both ascending, as in the [module](super). Equal counts tie
//! and come in trial order: by the first occurrence of the pair, then by
//! [`BridgeModel::ALL`].
//!
//! # The report
//!
//! [`BridgeDiagnosis::json`] writes one object by hand with a fixed key
//! order: `schema`, `fault_model`, then `applied`, `failures`,
//! `log_cut`, `skipped_feedback`, `candidates`, `exact_candidates` and
//! `candidates_cut` in the order of this sentence, then `ranked`. Each
//! ranked candidate is one object with `matched`, `missed`, `extra`,
//! `model` (`wired-and`, `wired-or`, `a-dominant` or `b-dominant`) and
//! the endpoints `a` and `b`, each an object naming its `net`. The same
//! log gives the same text, and the text holds at most `limit`
//! candidates.
//!
//! The schema is `dft-atpg/diagnosis/bridge/1`. For a netlist with
//! library cells it is `dft-atpg/diagnosis/bridge/2`, under which an
//! endpoint that a cell output drives also has `driver`, that pin as
//! `instance/pin`.
//!
//! ```
//! use dft_atpg::diagnosis::{BridgeDiagnoser, ChainOrder, Failure, FailureLog, Observation};
//! use dft_atpg::fault::{GateKind, NetlistBuilder};
//! use dft_atpg::sim::{BridgeModel, Pattern, Tri};
//!
//! let mut builder = NetlistBuilder::new();
//! let (p, q) = (builder.net("p"), builder.net("q"));
//! builder.add_primary_input(p);
//! builder.add_primary_input(q);
//! let (a, b) = (builder.net("a"), builder.net("b"));
//! builder.add_gate(GateKind::Buf, a, &[p]);
//! builder.add_gate(GateKind::Buf, b, &[q]);
//! builder.add_primary_output(a);
//! builder.add_primary_output(b);
//! let netlist = builder.build()?;
//!
//! let patterns = [[0, 0], [0, 1], [1, 0], [1, 1]].map(|values| {
//!     Pattern::new(values.map(|value| if value == 1 { Tri::One } else { Tri::Zero }))
//! });
//! let mut diagnoser = BridgeDiagnoser::new(&netlist, &[(a, b)], &patterns, &ChainOrder::none())?;
//!
//! // A wired-AND short pulls the stem the other holds at 0 down with it:
//! // `b` on the pattern `01` and `a` on `10`. Nothing else fails exactly
//! // those two points, so it is the one exact candidate.
//! let at = |pattern, index| Failure {
//!     pattern,
//!     observation: Observation::Output { index },
//! };
//! let log = FailureLog {
//!     applied: vec![0, 1, 2, 3],
//!     failures: vec![at(1, 1), at(2, 0)],
//!     cut_after: None,
//! };
//! let diagnosis = diagnoser.diagnose(&log, 8)?;
//!
//! assert_eq!((diagnosis.candidates(), diagnosis.exact()), (3, 1));
//! let best = &diagnosis.ranked()[0];
//! assert_eq!((best.a, best.b, best.model), (a, b, BridgeModel::WiredAnd));
//! assert_eq!((best.matched, best.missed, best.extra), (2, 0, 0));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use crate::fault::{NetId, Netlist};
use crate::sim::{
    bridge_trials, check_patterns, BridgeModel, BridgeOutcome, BridgeSimulator, Pattern,
};

use super::{chunk_of, rank, score, ChainOrder, FailureLog, Layout, LogError, SetupError};

/// The `schema` value of every bridge diagnosis. It names the members of
/// the JSON; a change to them is a change to this value.
pub(super) const SCHEMA: &str = "dft-atpg/diagnosis/bridge/1";

/// The `schema` value for a netlist with library cells, whose endpoints
/// can have a `driver` member.
pub(super) const LIBRARY_SCHEMA: &str = "dft-atpg/diagnosis/bridge/2";

/// One trial of the diagnoser: an unordered pair in the orientation its
/// first occurrence fixed, and one resolution rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Trial {
    a: NetId,
    b: NetId,
    model: BridgeModel,
}

/// One ranked short: a pair of nets and the rule that resolves them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BridgeCandidate {
    /// The first stem of the pair, as its first occurrence supplied it.
    pub a: NetId,
    /// The second stem of the pair.
    pub b: NetId,
    /// The rule that resolves the two drivers.
    pub model: BridgeModel,
    /// Known points that failed and the trial predicts.
    pub matched: u64,
    /// Known points that failed and the trial does not predict.
    pub missed: u64,
    /// Known points that passed and the trial predicts a failure at.
    pub extra: u64,
}

/// What a [`FailureLog`] says about the supplied shorts of a netlist.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BridgeDiagnosis<'a> {
    pub(super) netlist: &'a Netlist,
    pub(super) applied: usize,
    pub(super) failures: usize,
    pub(super) log_cut: bool,
    pub(super) skipped_feedback: usize,
    pub(super) candidates: usize,
    pub(super) exact: usize,
    pub(super) ranked: Vec<BridgeCandidate>,
}

impl BridgeDiagnosis<'_> {
    /// Returns how many patterns the log says were applied.
    pub fn applied(&self) -> usize {
        self.applied
    }

    /// Returns how many failures the log holds.
    pub fn failures(&self) -> usize {
        self.failures
    }

    /// Returns whether the log was cut, so that what came after the cut
    /// is unknown and every tie is a tie on the known part alone.
    pub fn log_cut(&self) -> bool {
        self.log_cut
    }

    /// Returns how many trials were left out because resolving them
    /// would close a combinational loop.
    pub fn skipped_feedback(&self) -> usize {
        self.skipped_feedback
    }

    /// Returns how many trials matched at least one failure, before the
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
    pub fn ranked(&self) -> &[BridgeCandidate] {
        &self.ranked
    }

    /// Returns the diagnosis as JSON, in the format the module
    /// documentation describes.
    pub fn json(&self) -> String {
        super::json::write_bridge(self)
    }
}

/// Diagnosis of the supplied shorts of one netlist on one pattern set.
///
/// Built by [`new`](BridgeDiagnoser::new) for a netlist, the pairs that
/// can short, the patterns a log names by index and the chain order its
/// scan positions follow. Every trial of every pair is scored on each
/// log.
pub struct BridgeDiagnoser<'a> {
    simulator: BridgeSimulator<'a>,
    patterns: &'a [Pattern],
    /// The trials that are scored, in trial order.
    trials: Vec<Trial>,
    /// How many trials the feedback check left out.
    skipped_feedback: usize,
    layout: Layout,
}

impl<'a> BridgeDiagnoser<'a> {
    /// Creates a diagnoser for the shorts of `pairs` in `netlist` on
    /// `patterns`, whose scan cells a log names through `chains`.
    ///
    /// # Errors
    ///
    /// Returns the first problem found: a pattern of the wrong length,
    /// then, chain by chain and position by position, a scan cell the
    /// netlist does not have or one that an earlier position names too,
    /// then, pair by pair, a repeated endpoint within a pair, an
    /// out-of-range endpoint or one that is inside a library cell
    /// expansion, as
    /// [`SetupError::Bridge`]`(`[`SimulationError::InvalidBridgePair`](crate::sim::SimulationError::InvalidBridgePair)`)`.
    pub fn new(
        netlist: &'a Netlist,
        pairs: &[(NetId, NetId)],
        patterns: &'a [Pattern],
        chains: &ChainOrder,
    ) -> Result<Self, SetupError> {
        check_patterns(netlist, patterns).map_err(SetupError::Pattern)?;
        let layout = Layout::new(netlist, chains)?;
        let all = bridge_trials(netlist, pairs).map_err(SetupError::Bridge)?;
        let skipped_feedback = all
            .iter()
            .filter(|trial| trial.outcome == BridgeOutcome::SkippedFeedback)
            .count();
        let trials = all
            .iter()
            .filter(|trial| trial.outcome != BridgeOutcome::SkippedFeedback)
            .map(|trial| Trial {
                a: trial.a,
                b: trial.b,
                model: trial.model,
            })
            .collect();
        Ok(Self {
            simulator: BridgeSimulator::new(netlist),
            patterns,
            trials,
            skipped_feedback,
            layout,
        })
    }

    /// Returns the netlist being diagnosed.
    pub fn netlist(&self) -> &'a Netlist {
        self.simulator.netlist()
    }

    /// Returns how many trials are scored on every log: the distinct
    /// pairs under the models the feedback check left.
    pub fn trials(&self) -> usize {
        self.trials.len()
    }

    /// Returns how many trials the feedback check left out.
    pub fn skipped_feedback(&self) -> usize {
        self.skipped_feedback
    }

    /// Scores every trial on `log` and ranks the candidates, as
    /// [`Diagnoser::diagnose`](super::Diagnoser::diagnose) does for
    /// stuck-at classes.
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
    ) -> Result<BridgeDiagnosis<'a>, LogError> {
        let knowledge = self.layout.knowledge(self.patterns.len(), log)?;
        let skipped_feedback = self.skipped_feedback;
        let Self {
            simulator,
            patterns,
            trials,
            skipped_feedback: _,
            layout: _,
        } = self;
        let scores = score(
            trials.len(),
            log.failures.len(),
            &knowledge,
            |batch, take| {
                simulator.simulate(chunk_of(patterns, batch));
                for (index, &Trial { a, b, model }) in trials.iter().enumerate() {
                    take(index, simulator.detection_points(a, b, model));
                }
            },
        );
        let (order, exact) = rank(&scores);
        let ranked = order
            .iter()
            .take(limit)
            .map(|&trial| {
                let Trial { a, b, model } = trials[trial];
                let score = scores[trial];
                BridgeCandidate {
                    a,
                    b,
                    model,
                    matched: score.matched,
                    missed: score.missed,
                    extra: score.extra,
                }
            })
            .collect();
        Ok(BridgeDiagnosis {
            netlist: simulator.netlist(),
            applied: log.applied.len(),
            failures: log.failures.len(),
            log_cut: knowledge.log_cut,
            skipped_feedback,
            candidates: order.len(),
            exact,
            ranked,
        })
    }
}
