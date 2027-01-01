//! Diagnosis from failing responses: which stuck-at faults, which
//! transition faults and which two-net shorts explain the observation
//! points that failed when a pattern set was applied.
//!
//! # Sources
//!
//! Provenance: original construction from first principles. A stuck-at
//! fault is described by its *failures*: the pairs of an applied pattern
//! and an observation pin at which the faulty circuit and the good one
//! hold two known, different values. That is the rule a pattern detects
//! a fault under in [`sim`](crate::sim), so a class is diagnosed by
//! comparing the failures
//! [`detection_points`](crate::sim::FaultSimulator::detection_points)
//! predicts for it with the failures a tester saw. Nothing is stored
//! between two diagnoses: every class is simulated again for each log.
//! A [`StuckAtDictionary`] or [`TransitionDictionary`] stores the
//! predictions instead, for many logs against one pattern set.
//! Transition faults, scored over the two frames of an at-speed test by
//! [`TransitionDiagnoser`], and two-net shorts, scored by
//! [`BridgeDiagnoser`] over the pairs a caller supplies, follow below.
//!
//! # The log
//!
//! A [`FailureLog`] is what a tester saw on the pattern set a
//! [`Diagnoser`] holds:
//!
//! - [`applied`](FailureLog::applied) lists the patterns that ran, each
//!   at most once. A pattern not listed was not applied, and nothing is
//!   known about any of its observation pins.
//! - [`failures`](FailureLog::failures) lists the failures, each at most
//!   once, naming the pattern and the observation point: a primary output
//!   by [`index`](Observation::Output), or a scan cell by
//!   [`chain` and `position`](Observation::Scan), as the chain map
//!   numbers them.
//! - [`cut_after`](FailureLog::cut_after) gives the failure count where
//!   the log stops. A positive cut reached by the log ends coverage at
//!   its last failure. A cut at zero covers no points. A log that holds
//!   fewer failures than its cut, or names no cut, is whole.
//!
//! # The log order
//!
//! "The first failures" needs an order. A failure comes before another
//! when its pattern has the lower index, or when both name one pattern
//! and its observation point comes first. Within a pattern the points are
//! the primary outputs in declaration order, then the chains in index
//! order, each with its positions from the first shifted in. The
//! failures must be listed in this order; one out of order, or listed
//! twice, is a [`LogError::UnorderedFailure`].
//!
//! # What is known
//!
//! The tester observes the primary outputs and the scan cells listed in
//! the chain order. An observed point of an applied pattern is *known*
//! when the log is whole or covers the point through its last failure.
//! Every other point is *unknown* and counts for nothing. A known point
//! either failed, as the log says, or passed.
//!
//! # The candidates and their scores
//!
//! Every equivalence class of [`CollapsedFaults`] is scored, by
//! simulating the fault that names the class, over the known points:
//!
//! | Count | A known point that |
//! |---|---|
//! | [`matched`](Candidate::matched) | failed, and the class predicts the failure |
//! | [`missed`](Candidate::missed) | failed, and the class does not predict it |
//! | [`extra`](Candidate::extra) | passed, and the class predicts a failure |
//!
//! A class predicts a failure at a point when its faulty value and the
//! good value there are both known and differ. A point where either is X
//! is in none of the three counts: it is never a predicted failure, so a
//! failure seen there is missed, and a pass there is never extra.
//!
//! A class is a *candidate* when it matched at least one failure, and an
//! *exact* candidate when it missed none and predicted nothing extra: it
//! explains every known failure and nothing else.
//!
//! # The ranking
//!
//! Candidates are ranked by their mismatches, `missed + extra`, then by
//! `missed`, both ascending. Equal counts tie and come in raw fault
//! order, each class where its first raw fault stands, so every exact
//! candidate ties for first.
//!
//! [`diagnose`](Diagnoser::diagnose) returns the first `limit`
//! candidates and counts the rest in
//! [`candidates_cut`](Diagnosis::candidates_cut). A cut log ties many
//! classes, so the report gives [`log_cut`](Diagnosis::log_cut) beside
//! the counts and a tie is never taken for a complete one.
//!
//! # The JSON
//!
//! [`Diagnosis::json`] writes one object by hand with a fixed key order:
//! `schema`, then `applied`, `failures`, `log_cut`, `candidates`,
//! `exact_candidates` and `candidates_cut` in the order of this
//! sentence, then `ranked`. Each ranked candidate is one object with
//! `matched`, `missed`, `extra` and `equivalent_faults`: every raw fault
//! of the class, in raw order, as `stuck_at` (0 or 1), `site` (`stem` or
//! `pin`), `net` (the name of the faulted net) and, for a pin, `pin` and
//! `reader`. The same log gives the same text, and the text holds at most
//! `limit` candidates.
//!
//! The schema is `dft-atpg/diagnosis/1`. For a netlist with library cells
//! it is `dft-atpg/diagnosis/2`, under which a stem fault on a net that a
//! cell output drives also has `driver`, that pin as `instance/pin`, and
//! the `reader` of a cell input pin is `instance/pin` too.
//!
//! ```
//! use dft_atpg::diagnosis::{ChainOrder, Diagnoser, Failure, FailureLog, Observation};
//! use dft_atpg::fault::{FaultSite, GateKind, NetlistBuilder};
//! use dft_atpg::sim::{Pattern, Tri};
//!
//! let mut builder = NetlistBuilder::new();
//! let (a, b, y) = (builder.net("a"), builder.net("b"), builder.net("y"));
//! builder.add_primary_input(a);
//! builder.add_primary_input(b);
//! builder.add_gate(GateKind::And, y, &[a, b]);
//! builder.add_primary_output(y);
//! let netlist = builder.build()?;
//!
//! let patterns = [[0, 0], [0, 1], [1, 0], [1, 1]].map(|values| {
//!     Pattern::new(values.map(|value| if value == 1 { Tri::One } else { Tri::Zero }))
//! });
//! let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none())?;
//!
//! // `y` stuck at 0 fails `11` alone, and so does every stuck-at-0 fault
//! // of the gate: all one class. `a` stuck at 1 fails `01` and `b` stuck
//! // at 1 fails `10`, so neither matches this log.
//! let log = FailureLog {
//!     applied: vec![0, 1, 2, 3],
//!     failures: vec![Failure { pattern: 3, observation: Observation::Output { index: 0 } }],
//!     cut_after: None,
//! };
//! let diagnosis = diagnoser.diagnose(&log, 8)?;
//! assert_eq!((diagnosis.candidates(), diagnosis.exact(), diagnosis.candidates_cut()), (1, 1, 0));
//! let candidate = &diagnosis.ranked()[0];
//! assert_eq!((candidate.matched, candidate.missed, candidate.extra), (1, 0, 0));
//! assert_eq!(candidate.equivalent_faults.len(), 6);
//! assert!(candidate.equivalent_faults.contains(&FaultSite::Stem(y).stuck_at(false)));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

//! # Transition faults
//!
//! A chip that passes every stuck-at pattern can still fail at speed, so
//! [`TransitionDiagnoser`] scores the classes of
//! [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults)
//! the same way over the two frames of an at-speed test. A class predicts
//! a failure at a point when frame 1 launches its fault, leaving the site
//! at a definite value, and frame 2 holds two known, different values at
//! the point, the good one and the faulty one. The log, its order, what is
//! known, the counts and the ranking are those of this module; only the
//! predicted failures differ. Launch on capture takes [`Pattern`]s and
//! launch on shift [`ShiftPattern`](crate::sim::ShiftPattern)s, each
//! through the simulator that runs its frames. Its JSON names the fault
//! model and the launch scheme, and its candidates list their raw faults
//! with the edge each delays.

//! # Bridging faults
//!
//! A short between two nets is no fault of a single site, and which two
//! nets can short is a question about the layout. [`BridgeDiagnoser`]
//! therefore takes the pairs from its caller and scores each of them
//! under each resolution rule of
//! [`BridgeModel::ALL`](crate::sim::BridgeModel::ALL): a trial predicts a
//! failure at a point when the shorted circuit and the good one hold two
//! known, different values there, which is the rule
//! [`simulate_bridges`](crate::sim::simulate_bridges) reports a detection
//! under. A model that would close a combinational loop is no trial and
//! is counted apart. The log, what is known, the counts and the ranking
//! are those of this module: at a covered point where either value is X
//! the trial predicts no failure, so a failure the tester logged there is
//! missed and a tester pass there is never extra, and ties come in trial
//! order, by the first occurrence of the pair and then by the model. Its
//! JSON, `dft-atpg/diagnosis/bridge/1` or, for a netlist with library
//! cells, `dft-atpg/diagnosis/bridge/2`, names the model and the two
//! endpoints by net name, each with the cell output that drives it where
//! one does.

use std::{collections::HashMap, fmt};

use crate::fault::{CollapsedFaults, Netlist, ScanCellId, StuckAtFault};
use crate::scan::{Design, Stitched};
use crate::sim::{check_patterns, FaultSimulator, LaunchOnShiftError, Pattern, SimulationError};

mod bridge;
mod dictionary;
mod json;
mod transition;

pub use bridge::{BridgeCandidate, BridgeDiagnoser, BridgeDiagnosis};
pub use dictionary::{
    DictionaryError, StuckAtDictionary, TransitionDictionary, MAX_DICTIONARY_PATTERNS,
};
pub use transition::{TransitionCandidate, TransitionDiagnoser, TransitionDiagnosis};

/// The `schema` value of every diagnosis. It names the members of the
/// JSON; a change to them is a change to this value.
const SCHEMA: &str = "dft-atpg/diagnosis/1";

/// The `schema` value for a netlist with library cells, whose stem faults
/// can have a `driver` member and whose `reader` can name a cell pin.
const LIBRARY_SCHEMA: &str = "dft-atpg/diagnosis/2";

/// The rank of a scan cell outside the tester's chain order.
const UNOBSERVED_RANK: usize = usize::MAX;

/// One observation point a failure names, as the chain map numbers it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Observation {
    /// The primary output at `index`, in declaration order.
    Output {
        /// The primary output.
        index: usize,
    },
    /// The scan cell at `position` of `chain`. Position 0 is the first
    /// flip-flop shifted in and the last shifted out.
    Scan {
        /// The chain, by index.
        chain: usize,
        /// The position on the chain, from the first shifted in.
        position: usize,
    },
}

/// One observation point that failed on one applied pattern.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Failure {
    /// The pattern, by its index among the patterns diagnosed.
    pub pattern: usize,
    /// The observation point that failed.
    pub observation: Observation,
}

/// What a tester saw on a pattern set.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FailureLog {
    /// The patterns that were applied, each at most once.
    pub applied: Vec<usize>,
    /// The failures, each at most once, in the log order.
    pub failures: Vec<Failure>,
    /// The failure count where the log stops, if a cut is set. A positive
    /// cut reached by the log ends coverage at its last failure. A cut
    /// at zero covers no points. A log with fewer failures than its cut
    /// ran to its end.
    pub cut_after: Option<usize>,
}

/// Why a [`FailureLog`] does not describe the pattern set, the netlist
/// or the chain order.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum LogError {
    /// [`applied`](FailureLog::applied) names a pattern the pattern set
    /// does not have.
    UnknownAppliedPattern {
        /// Where `applied` names it.
        index: usize,
        /// The pattern.
        pattern: usize,
    },
    /// [`applied`](FailureLog::applied) names a pattern twice.
    RepeatedPattern {
        /// Where `applied` names it again.
        index: usize,
        /// The pattern.
        pattern: usize,
    },
    /// A failure names a pattern the pattern set does not have.
    UnknownPattern {
        /// The failure, by its index in the log.
        failure: usize,
        /// The pattern it names.
        pattern: usize,
    },
    /// A failure names a pattern that [`applied`](FailureLog::applied)
    /// does not list.
    UnappliedPattern {
        /// The failure, by its index in the log.
        failure: usize,
        /// The pattern it names.
        pattern: usize,
    },
    /// A failure names a primary output the netlist does not have.
    UnknownOutput {
        /// The failure, by its index in the log.
        failure: usize,
        /// The primary output it names.
        output: usize,
    },
    /// A failure names a chain the chain order does not have.
    UnknownChain {
        /// The failure, by its index in the log.
        failure: usize,
        /// The chain it names.
        chain: usize,
    },
    /// A failure names a position its chain does not have.
    UnknownPosition {
        /// The failure, by its index in the log.
        failure: usize,
        /// The chain it names.
        chain: usize,
        /// The position it names.
        position: usize,
    },
    /// A failure does not come after the one before it in the log order.
    UnorderedFailure {
        /// The failure, by its index in the log.
        failure: usize,
    },
    /// The log holds more failures than its cut allows.
    BeyondCut {
        /// The cut.
        cut_after: usize,
        /// How many failures the log holds.
        failures: usize,
    },
    /// The log covers more than `u64::MAX` observation points.
    TooManyKnownPoints,
}

impl fmt::Display for LogError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LogError::UnknownAppliedPattern { index, pattern } => write!(
                f,
                "applied pattern {index} is pattern {pattern}, which the pattern set does not have"
            ),
            LogError::RepeatedPattern { index, pattern } => {
                write!(f, "applied pattern {index} names pattern {pattern} twice")
            }
            LogError::UnknownPattern { failure, pattern } => write!(
                f,
                "failure {failure} is on pattern {pattern}, which the pattern set does not have"
            ),
            LogError::UnappliedPattern { failure, pattern } => {
                write!(f, "failure {failure} is on pattern {pattern}, which was not applied")
            }
            LogError::UnknownOutput {
                failure,
                output,
            } => write!(
                f,
                "failure {failure} names primary output {output}, which the netlist does not have"
            ),
            LogError::UnknownChain { failure, chain } => write!(
                f,
                "failure {failure} names chain {chain}, which the chain order does not have"
            ),
            LogError::UnknownPosition {
                failure,
                chain,
                position,
            } => write!(
                f,
                "failure {failure} names position {position} of chain {chain}, which the chain does not have"
            ),
            LogError::UnorderedFailure { failure } => write!(
                f,
                "failure {failure} does not come after the one before it in the log order"
            ),
            LogError::BeyondCut { cut_after, failures } => write!(
                f,
                "the log holds {failures} failures, but was cut after {cut_after}"
            ),
            LogError::TooManyKnownPoints => {
                write!(f, "the log covers more than {} observation points", u64::MAX)
            }
        }
    }
}

impl std::error::Error for LogError {}

/// The scan cell of the netlist at every position of every chain.
///
/// A log names a scan cell by chain and position, as the chain map
/// numbers them, and the chain order says which cell of the netlist that
/// is. [`ChainOrder::from_stitched`] takes it from a stitched design.
/// A scan cell absent from the chain order is unknown on every pattern.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChainOrder {
    chains: Vec<Vec<ScanCellId>>,
}

impl ChainOrder {
    /// No chain: a log can name the primary outputs alone.
    pub fn none() -> Self {
        Self { chains: Vec::new() }
    }

    /// A chain order whose chain `k` holds [`chains()[k]`](Self::chains)
    /// at its positions, from the first shifted in.
    pub fn new(chains: Vec<Vec<ScanCellId>>) -> Self {
        Self { chains }
    }

    /// The chains of `stitched`: the cell of `design` that each flip-flop
    /// of the chain map cut. The stitcher numbers its cells by flip-flop
    /// name and `design` by declaration, so the two are matched by name.
    ///
    /// # Errors
    ///
    /// Returns [`ChainOrderError`] for the first flip-flop of a chain
    /// that `design` does not have, in chain and position order.
    ///
    /// ```
    /// use dft_atpg::diagnosis::ChainOrder;
    /// use dft_atpg::fault::{GateKind, ScanCellId};
    /// use dft_atpg::scan::{Clock, DesignBuilder, Reset};
    ///
    /// let mut builder = DesignBuilder::new("shift");
    /// let clk = builder.net("clk");
    /// builder.add_primary_input(clk);
    /// let (d, q) = (builder.net("d"), builder.net("q"));
    /// builder.add_gate(GateKind::Not, d, &[q]);
    /// builder.add_flip_flop("bit", d, q, Clock::rising(clk), Reset::None);
    /// let design = builder.build()?;
    /// let stitched = design.stitch(1)?;
    ///
    /// // The one chain holds the one flip-flop, cell 0 of the design
    /// // before scan.
    /// let order = ChainOrder::from_stitched(&design, &stitched)?;
    /// assert_eq!(order.chains(), &[vec![ScanCellId(0)]]);
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    pub fn from_stitched(design: &Design, stitched: &Stitched) -> Result<Self, ChainOrderError> {
        let scanned = stitched.design();
        let mut chains = Vec::with_capacity(stitched.chain_map().num_chains());
        for (chain, map) in stitched.chain_map().chains().iter().enumerate() {
            let mut cells = Vec::with_capacity(map.length());
            for (position, &cell) in map.flip_flops().iter().enumerate() {
                let name = scanned.flip_flop(cell).name();
                let Some(cell) = cell_named(design, name) else {
                    return Err(ChainOrderError {
                        chain,
                        position,
                        flip_flop: name.to_owned(),
                    });
                };
                cells.push(cell);
            }
            chains.push(cells);
        }
        Ok(Self { chains })
    }

    /// Returns the chains: `chains()[k][p]` is the scan cell at position
    /// `p` of chain `k`.
    pub fn chains(&self) -> &[Vec<ScanCellId>] {
        &self.chains
    }
}

/// Returns the cell of the flip-flop of `design` called `name`.
fn cell_named(design: &Design, name: &str) -> Option<ScanCellId> {
    design
        .flip_flops()
        .iter()
        .position(|flip_flop| flip_flop.name() == name)
        .map(|index| {
            ScanCellId(u32::try_from(index).expect("a design holds at most u32::MAX flip-flops"))
        })
}

/// Why a [`ChainOrder`] could not follow a stitched design.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChainOrderError {
    /// The chain of the flip-flop, by index.
    pub chain: usize,
    /// Its position on that chain.
    pub position: usize,
    /// The name that no flip-flop of the design before scan has.
    pub flip_flop: String,
}

impl fmt::Display for ChainOrderError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            chain,
            position,
            flip_flop,
        } = self;
        write!(
            f,
            "chain {chain} position {position} holds flip-flop `{flip_flop}`, which the design before scan does not have"
        )
    }
}

impl std::error::Error for ChainOrderError {}

/// Why a [`Diagnoser`], a [`TransitionDiagnoser`] or a
/// [`BridgeDiagnoser`] could not be built.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SetupError {
    /// A chain names a scan cell the netlist does not have.
    UnknownCell {
        /// The chain, by index.
        chain: usize,
        /// The position on that chain.
        position: usize,
        /// The cell it names.
        cell: ScanCellId,
    },
    /// A chain names a scan cell that an earlier position names too.
    RepeatedCell {
        /// The cell.
        cell: ScanCellId,
        /// The chain and position that named it first.
        first: (usize, usize),
        /// The chain and position that named it again.
        again: (usize, usize),
    },
    /// A pattern does not have one value per combinational input, or a
    /// launch-on-shift test gives pushed-out bits that are not one per
    /// chain.
    Pattern(SimulationError),
    /// The chain map of a launch-on-shift diagnoser does not fit its
    /// design, or the design has a flip-flop with a reset.
    Shift(LaunchOnShiftError),
    /// A supplied bridge pair is not two distinct nets of the netlist,
    /// neither of them inside a library cell expansion.
    Bridge(SimulationError),
}

impl fmt::Display for SetupError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SetupError::UnknownCell {
                chain,
                position,
                cell,
            } => write!(
                f,
                "chain {chain} position {position} names scan cell {}, which the netlist does not have",
                cell.0
            ),
            SetupError::RepeatedCell {
                cell,
                first,
                again,
            } => write!(
                f,
                "scan cell {} is at chain {} position {} and again at chain {} position {}",
                cell.0, first.0, first.1, again.0, again.1
            ),
            SetupError::Pattern(error) => write!(f, "{error}"),
            SetupError::Shift(error) => write!(f, "{error}"),
            SetupError::Bridge(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for SetupError {}

/// One ranked equivalence class.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Candidate {
    /// Every raw fault of the class, in raw order.
    pub equivalent_faults: Vec<StuckAtFault>,
    /// Known points that failed and the class predicts.
    pub matched: u64,
    /// Known points that failed and the class does not predict.
    pub missed: u64,
    /// Known points that passed and the class predicts a failure at.
    pub extra: u64,
}

/// What a [`FailureLog`] says about the stuck-at faults of a netlist.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnosis<'a> {
    netlist: &'a Netlist,
    applied: usize,
    failures: usize,
    log_cut: bool,
    candidates: usize,
    exact: usize,
    ranked: Vec<Candidate>,
}

impl<'a> Diagnosis<'a> {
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
    pub fn ranked(&self) -> &[Candidate] {
        &self.ranked
    }

    /// Returns the diagnosis as JSON, in the format the module
    /// documentation describes.
    pub fn json(&self) -> String {
        json::write(self)
    }
}

/// Where every observation pin of a netlist stands in the log order under
/// one chain order.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Layout {
    /// The primary outputs, which come first in the log order.
    outputs: usize,
    /// The number of pins named in the log order.
    observed: usize,
    /// The observation pin of every position of every chain.
    chains: Vec<Vec<usize>>,
    /// Where each observation pin stands in the log order, or
    /// [`UNOBSERVED_RANK`] for a scan cell absent from the chains.
    ranks: Vec<usize>,
}

impl Layout {
    /// Places the chains of `chains` over `netlist`, after the primary
    /// outputs.
    fn new(netlist: &Netlist, chains: &ChainOrder) -> Result<Self, SetupError> {
        let cells = netlist.num_scan_cells();
        let outputs = netlist.primary_outputs().len();
        let mut placed = vec![None; cells];
        let mut ranks: Vec<usize> = (0..outputs).collect();
        ranks.resize(netlist.combinational_outputs().len(), UNOBSERVED_RANK);
        let mut order = Vec::with_capacity(chains.chains.len());
        let mut observed = outputs;
        for (chain, positions) in chains.chains.iter().enumerate() {
            let mut observations = Vec::with_capacity(positions.len());
            for (position, &cell) in positions.iter().enumerate() {
                if cell.index() >= cells {
                    return Err(SetupError::UnknownCell {
                        chain,
                        position,
                        cell,
                    });
                }
                if let Some(first) = placed[cell.index()].replace((chain, position)) {
                    return Err(SetupError::RepeatedCell {
                        cell,
                        first,
                        again: (chain, position),
                    });
                }
                observations.push(outputs + cell.index());
                ranks[outputs + cell.index()] = observed;
                observed += 1;
            }
            order.push(observations);
        }
        Ok(Self {
            outputs,
            observed,
            chains: order,
            ranks,
        })
    }

    /// Checks `log` against `patterns` tests and returns which points
    /// are known and which failed. What it allocates is one word per
    /// batch and one per failure, never one per batch and pin.
    fn knowledge(&self, patterns: usize, log: &FailureLog) -> Result<Knowledge<'_>, LogError> {
        let mut lanes = vec![0u64; patterns.div_ceil(64)];
        for (index, &pattern) in log.applied.iter().enumerate() {
            if pattern >= patterns {
                return Err(LogError::UnknownAppliedPattern { index, pattern });
            }
            let lane = 1 << (pattern % 64);
            if lanes[pattern / 64] & lane != 0 {
                return Err(LogError::RepeatedPattern { index, pattern });
            }
            lanes[pattern / 64] |= lane;
        }
        let mut seen = HashMap::new();
        let mut last = None;
        for (
            failure,
            Failure {
                pattern,
                observation,
            },
        ) in log.failures.iter().copied().enumerate()
        {
            if pattern >= patterns {
                return Err(LogError::UnknownPattern { failure, pattern });
            }
            if lanes[pattern / 64] & (1 << (pattern % 64)) == 0 {
                return Err(LogError::UnappliedPattern { failure, pattern });
            }
            let (rank, pin) = self.locate(failure, observation)?;
            if last.is_some_and(|before| before >= (pattern, rank)) {
                return Err(LogError::UnorderedFailure { failure });
            }
            last = Some((pattern, rank));
            *seen.entry((pattern / 64, pin)).or_insert(0) |= 1 << (pattern % 64);
        }
        if let Some(cut_after) = log.cut_after {
            if log.failures.len() > cut_after {
                return Err(LogError::BeyondCut {
                    cut_after,
                    failures: log.failures.len(),
                });
            }
        }
        let log_cut = log.cut_after == Some(log.failures.len());
        let cut = last.filter(|_| log_cut);
        // A cut log covers every observed pin of earlier applied patterns,
        // then the observed pins through the last failure of the cut pattern.
        let (whole_patterns, partial_points) = match cut {
            Some((pattern, rank)) => {
                let batch = pattern / 64;
                lanes.truncate(batch + 1);
                let earlier_batches = lanes[..batch]
                    .iter()
                    .map(|lanes| u64::from(lanes.count_ones()))
                    .sum::<u64>();
                let before_cut = lanes[batch] & ((1u64 << (pattern % 64)) - 1);
                (
                    earlier_batches + u64::from(before_cut.count_ones()),
                    rank as u64 + 1,
                )
            }
            None if log_cut => {
                lanes.clear();
                (0, 0)
            }
            None => (log.applied.len() as u64, 0),
        };
        let points = whole_patterns
            .checked_mul(self.observed as u64)
            .and_then(|points| points.checked_add(partial_points))
            .ok_or(LogError::TooManyKnownPoints)?;
        Ok(Knowledge {
            ranks: &self.ranks,
            lanes,
            cut,
            seen,
            points,
            log_cut,
        })
    }

    /// Returns where the observation point of failure `failure` stands in
    /// the log order, and the observation pin it is.
    fn locate(&self, failure: usize, observation: Observation) -> Result<(usize, usize), LogError> {
        match observation {
            Observation::Output { index } => {
                if index < self.outputs {
                    Ok((index, index))
                } else {
                    Err(LogError::UnknownOutput {
                        failure,
                        output: index,
                    })
                }
            }
            Observation::Scan { chain, position } => {
                let Some(cells) = self.chains.get(chain) else {
                    return Err(LogError::UnknownChain { failure, chain });
                };
                let Some(&pin) = cells.get(position) else {
                    return Err(LogError::UnknownPosition {
                        failure,
                        chain,
                        position,
                    });
                };
                Ok((self.ranks[pin], pin))
            }
        }
    }
}

/// Which points of a test set a log covers, and which of them failed.
/// Known points are computed from the applied lanes of each batch and the
/// cut, and only the failed words are held.
struct Knowledge<'l> {
    /// The [`ranks`](Layout::ranks) of the layout.
    ranks: &'l [usize],
    /// The applied lanes of every batch, through the batch of a cut.
    lanes: Vec<u64>,
    /// The pattern and the log rank of the point a cut log ends at.
    cut: Option<(usize, usize)>,
    /// The lanes that failed, by batch and observation pin.
    seen: HashMap<(usize, usize), u64>,
    /// How many points the log covers.
    points: u64,
    log_cut: bool,
}

impl Knowledge<'_> {
    /// Returns the lanes of `batch` that are known at observation pin
    /// `pin`.
    fn known(&self, batch: usize, pin: usize) -> u64 {
        let rank = self.ranks[pin];
        let Some(&lanes) = self.lanes.get(batch) else {
            return 0;
        };
        if rank == UNOBSERVED_RANK {
            return 0;
        }
        match self.cut {
            Some((pattern, last)) if pattern / 64 == batch => {
                let edge = 1u64 << (pattern % 64);
                lanes & ((edge - 1) | (u64::from(rank <= last) * edge))
            }
            _ => lanes,
        }
    }

    /// Returns the lanes of `batch` that failed at observation pin `pin`.
    fn seen(&self, batch: usize, pin: usize) -> u64 {
        self.seen.get(&(batch, pin)).copied().unwrap_or(0)
    }
}

#[derive(Clone, Copy, Default)]
struct Score {
    matched: u64,
    missed: u64,
    extra: u64,
}

impl Score {
    /// Counts the lanes of one word of known points at which the class
    /// predicts a failure, `seen` holding the lanes that failed there.
    fn tally(&mut self, predicted: u64, seen: u64) {
        self.matched += u64::from((predicted & seen).count_ones());
        self.extra += u64::from((predicted & !seen).count_ones());
    }
}

/// Counts the failures of a log that each class did not predict.
fn settle(scores: &mut [Score], failures: usize) {
    let failures = failures as u64;
    for score in scores {
        score.missed = failures - score.matched;
    }
}

/// Groups raw faults into their classes, in class order: a class stands
/// where its first raw fault does and holds its raw faults in raw order.
/// `mappings` gives every raw fault, in raw order, with the fault that
/// names its class.
fn classes<F: Copy + Eq + std::hash::Hash>(
    mappings: impl IntoIterator<Item = (F, F)>,
) -> Vec<(F, Vec<F>)> {
    let mut classes: Vec<(F, Vec<F>)> = Vec::new();
    let mut seen: HashMap<F, usize> = HashMap::new();
    for (class, fault) in mappings {
        let index = match seen.get(&class) {
            Some(&index) => index,
            None => {
                let index = classes.len();
                seen.insert(class, index);
                classes.push((class, Vec::new()));
                index
            }
        };
        classes[index].1.push(fault);
    }
    classes
}

/// Scores every class over the known points of `knowledge`: `predict`
/// runs the tests of one batch and gives, class by class in order, the
/// lanes at which each observation pin definitely detects the fault that
/// names it. A batch with no known point is not run.
fn score(
    classes: usize,
    failures: usize,
    knowledge: &Knowledge<'_>,
    mut predict: impl FnMut(usize, &mut dyn FnMut(usize, Vec<u64>)),
) -> Vec<Score> {
    let mut scores = vec![Score::default(); classes];
    if knowledge.points == 0 {
        return scores;
    }
    for (batch, &applied) in knowledge.lanes.iter().enumerate() {
        if applied == 0 {
            continue;
        }
        predict(batch, &mut |class, points| {
            for (pin, lanes) in points.into_iter().enumerate() {
                let predicted = lanes & knowledge.known(batch, pin);
                if predicted != 0 {
                    scores[class].tally(predicted, knowledge.seen(batch, pin));
                }
            }
        });
    }
    settle(&mut scores, failures);
    scores
}

/// Ranks the classes by `scores`: the candidates, those with a match,
/// best first, and how many of them are exact.
fn rank(scores: &[Score]) -> (Vec<usize>, usize) {
    // Missed and extra count disjoint sets of known points.
    let mismatches = |class: usize| scores[class].missed + scores[class].extra;
    let mut order: Vec<usize> = (0..scores.len())
        .filter(|&class| scores[class].matched > 0)
        .collect();
    order.sort_unstable_by_key(|&class| (mismatches(class), scores[class].missed, class));
    let exact = order
        .iter()
        .filter(|&&class| mismatches(class) == 0)
        .count();
    (order, exact)
}

/// The tests of batch `batch` of `tests`, 64 at a time.
fn chunk_of<T>(tests: &[T], batch: usize) -> &[T] {
    tests
        .chunks(64)
        .nth(batch)
        .expect("a batch of the test set")
}

/// Diagnosis of one netlist on one pattern set.
///
/// Built by [`new`](Diagnoser::new) for a netlist, the patterns a log
/// names by index and the chain order its scan positions follow. Every
/// fault equivalence class of the netlist is scored on each log.
pub struct Diagnoser<'a> {
    simulator: FaultSimulator<'a>,
    patterns: &'a [Pattern],
    /// One entry per equivalence class, in class order: the fault that
    /// names it and its raw faults.
    classes: Vec<(StuckAtFault, Vec<StuckAtFault>)>,
    layout: Layout,
}

impl<'a> Diagnoser<'a> {
    /// Creates a diagnoser for `netlist` on `patterns`, whose scan cells
    /// a log names through `chains`.
    ///
    /// # Errors
    ///
    /// Returns the first problem found: a pattern of the wrong length,
    /// then, chain by chain and position by position, a scan cell the
    /// netlist does not have or one that an earlier position names too.
    pub fn new(
        netlist: &'a Netlist,
        patterns: &'a [Pattern],
        chains: &ChainOrder,
    ) -> Result<Self, SetupError> {
        check_patterns(netlist, patterns).map_err(SetupError::Pattern)?;
        let layout = Layout::new(netlist, chains)?;
        let classes = stuck_at_classes(netlist);
        Ok(Self {
            // An empty worklist: the diagnoser walks each class itself.
            simulator: FaultSimulator::with_faults(netlist, []),
            patterns,
            classes,
            layout,
        })
    }

    /// Returns the netlist being diagnosed.
    pub fn netlist(&self) -> &'a Netlist {
        self.simulator.netlist()
    }

    /// Scores every equivalence class on `log` and ranks the candidates.
    ///
    /// # Errors
    ///
    /// Returns the first [`LogError`] found: in
    /// [`applied`](FailureLog::applied), then in
    /// [`failures`](FailureLog::failures), then in
    /// [`cut_after`](FailureLog::cut_after).
    pub fn diagnose(&mut self, log: &FailureLog, limit: usize) -> Result<Diagnosis<'a>, LogError> {
        let knowledge = self.layout.knowledge(self.patterns.len(), log)?;
        let Self {
            simulator,
            patterns,
            classes,
            layout: _,
        } = self;
        let scores = score(
            classes.len(),
            log.failures.len(),
            &knowledge,
            |batch, take| {
                simulator
                    .simulate(chunk_of(patterns, batch))
                    .expect("the patterns were checked when the diagnoser was built");
                for (class, &(fault, _)) in classes.iter().enumerate() {
                    take(class, simulator.detection_points(fault));
                }
            },
        );
        Ok(report(
            simulator.netlist(),
            classes,
            log,
            &knowledge,
            &scores,
            limit,
        ))
    }
}

/// Ranks `scores`, one per class of `classes`, into the diagnosis of
/// `log`.
fn report<'a>(
    netlist: &'a Netlist,
    classes: &[(StuckAtFault, Vec<StuckAtFault>)],
    log: &FailureLog,
    knowledge: &Knowledge<'_>,
    scores: &[Score],
    limit: usize,
) -> Diagnosis<'a> {
    let (order, exact) = rank(scores);
    let ranked = order
        .iter()
        .take(limit)
        .map(|&class| {
            let score = scores[class];
            Candidate {
                equivalent_faults: classes[class].1.clone(),
                matched: score.matched,
                missed: score.missed,
                extra: score.extra,
            }
        })
        .collect();
    Diagnosis {
        netlist,
        applied: log.applied.len(),
        failures: log.failures.len(),
        log_cut: knowledge.log_cut,
        candidates: order.len(),
        exact,
        ranked,
    }
}

/// The stuck-at fault classes of `netlist`, as [`classes`] groups them.
fn stuck_at_classes(netlist: &Netlist) -> Vec<(StuckAtFault, Vec<StuckAtFault>)> {
    classes(
        CollapsedFaults::new(netlist)
            .mappings()
            .iter()
            .map(|mapping| (mapping.equivalence_class, mapping.fault)),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fault::NetlistBuilder;
    use crate::sim::Tri;

    #[test]
    fn tally_and_rank_keep_counts_above_u32_max() {
        let max = u64::from(u32::MAX);
        let mut scores = [
            Score {
                extra: max,
                ..Score::default()
            },
            Score {
                matched: 1,
                extra: 2,
                ..Score::default()
            },
            Score {
                matched: 1,
                extra: max,
                ..Score::default()
            },
        ];
        scores[0].tally(0b11, 0b01);
        settle(&mut scores, 2);

        assert_eq!(
            (scores[0].matched, scores[0].missed, scores[0].extra),
            (1, 1, max + 1)
        );
        assert_eq!(rank(&scores), (vec![1, 2, 0], 0));
    }

    #[test]
    fn applied_patterns_without_observable_pins_skip_prediction() {
        let mut builder = NetlistBuilder::new();
        let q = builder.net("q");
        builder.add_scan_cell(q, q);
        let netlist = builder.build().unwrap();
        let layout = Layout::new(&netlist, &ChainOrder::none()).unwrap();
        let log = FailureLog {
            applied: vec![0, 64],
            failures: vec![],
            cut_after: None,
        };
        let knowledge = layout.knowledge(65, &log).unwrap();
        assert_eq!(knowledge.points, 0);

        let mut calls = 0;
        let scores = score(2, log.failures.len(), &knowledge, |_, _| calls += 1);
        assert_eq!(calls, 0);
        assert_eq!(rank(&scores), (vec![], 0));
    }

    #[test]
    fn a_cut_before_any_failure_has_no_known_points() {
        // Provenance: original construction. A wire with one applied
        // pattern per batch, both outside a log cut at zero.
        let mut builder = NetlistBuilder::new();
        let wire = builder.net("wire");
        builder.add_primary_input(wire);
        builder.add_primary_output(wire);
        let netlist = builder.build().unwrap();
        let patterns = vec![Pattern::new([Tri::One]); 65];
        let diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::none()).unwrap();
        let log = FailureLog {
            applied: vec![0, 64],
            failures: vec![],
            cut_after: Some(0),
        };

        let knowledge = diagnoser.layout.knowledge(65, &log).unwrap();
        assert!(knowledge.log_cut);
        assert_eq!([knowledge.known(0, 0), knowledge.known(1, 0)], [0, 0]);
        assert_eq!(knowledge.points, 0);
    }
}
