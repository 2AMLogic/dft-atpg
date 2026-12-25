//! Diagnosis from failing responses: which stuck-at faults explain the
//! observation points that failed when a pattern set was applied.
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

use std::{collections::HashMap, fmt};

use crate::fault::{CollapsedFaults, Netlist, ScanCellId, StuckAtFault};
use crate::scan::{Design, Stitched};
use crate::sim::{check_patterns, FaultSimulator, Pattern, SimulationError};

mod json;

/// The `schema` value of every diagnosis. It names the members of the
/// JSON; a change to them is a change to this value.
const SCHEMA: &str = "dft-atpg/diagnosis/1";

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

/// Why a [`Diagnoser`] could not be built.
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
    /// A pattern does not have one value per combinational input.
    Pattern(SimulationError),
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
    pub matched: usize,
    /// Known points that failed and the class does not predict.
    pub missed: usize,
    /// Known points that passed and the class predicts a failure at.
    pub extra: usize,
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

/// The lanes of every batch that are known at every observation pin, and
/// those that failed.
struct Knowledge {
    known: Vec<Vec<u64>>,
    seen: Vec<Vec<u64>>,
    log_cut: bool,
}

#[derive(Clone, Copy, Default)]
struct Score {
    matched: usize,
    missed: usize,
    extra: usize,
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
    /// The observation index of every position of every chain.
    chains: Vec<Vec<usize>>,
    /// Where each observation pin stands in the log order, or
    /// [`UNOBSERVED_RANK`] for a scan cell absent from the chains.
    ranks: Vec<usize>,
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
        let cells = netlist.num_scan_cells();
        let outputs = netlist.primary_outputs().len();
        let mut placed = vec![None; cells];
        let mut ranks: Vec<usize> = (0..outputs).collect();
        ranks.resize(netlist.combinational_outputs().len(), UNOBSERVED_RANK);
        let mut order = Vec::with_capacity(chains.chains.len());
        let mut named = outputs;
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
                ranks[outputs + cell.index()] = named;
                named += 1;
            }
            order.push(observations);
        }
        let collapsed = CollapsedFaults::new(netlist);
        let mut classes: Vec<(StuckAtFault, Vec<StuckAtFault>)> = Vec::new();
        let mut seen: HashMap<StuckAtFault, usize> = HashMap::new();
        for mapping in collapsed.mappings() {
            let index = match seen.get(&mapping.equivalence_class) {
                Some(&index) => index,
                None => {
                    let index = classes.len();
                    seen.insert(mapping.equivalence_class, index);
                    classes.push((mapping.equivalence_class, Vec::new()));
                    index
                }
            };
            classes[index].1.push(mapping.fault);
        }
        Ok(Self {
            // An empty worklist: the diagnoser walks each class itself.
            simulator: FaultSimulator::with_faults(netlist, []),
            patterns,
            classes,
            chains: order,
            ranks,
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
        let knowledge = self.knowledge(log)?;
        let pins = self.ranks.len();
        let mut scores = vec![Score::default(); self.classes.len()];
        for (batch, chunk) in self.patterns.chunks(64).enumerate() {
            if knowledge.known[batch].iter().all(|&word| word == 0) {
                continue;
            }
            self.simulator
                .simulate(chunk)
                .expect("the patterns were checked when the diagnoser was built");
            for (class, (fault, _)) in self.classes.iter().enumerate() {
                let points = self.simulator.detection_points(*fault);
                for pin in 0..pins {
                    let predicted = points[pin] & knowledge.known[batch][pin];
                    if predicted == 0 {
                        continue;
                    }
                    let seen = knowledge.seen[batch][pin];
                    scores[class].matched += (predicted & seen).count_ones() as usize;
                    scores[class].extra += (predicted & !seen).count_ones() as usize;
                }
            }
        }
        let failures = log.failures.len();
        for score in &mut scores {
            score.missed = failures - score.matched;
        }
        let mismatches = |class: usize| scores[class].missed + scores[class].extra;
        let mut order: Vec<usize> = (0..scores.len())
            .filter(|&class| scores[class].matched > 0)
            .collect();
        order.sort_unstable_by_key(|&class| (mismatches(class), scores[class].missed, class));
        let exact = order
            .iter()
            .filter(|&&class| mismatches(class) == 0)
            .count();
        let ranked = order
            .iter()
            .take(limit)
            .map(|&class| {
                let score = scores[class];
                Candidate {
                    equivalent_faults: self.classes[class].1.clone(),
                    matched: score.matched,
                    missed: score.missed,
                    extra: score.extra,
                }
            })
            .collect();
        Ok(Diagnosis {
            netlist: self.simulator.netlist(),
            applied: log.applied.len(),
            failures: log.failures.len(),
            log_cut: knowledge.log_cut,
            candidates: order.len(),
            exact,
            ranked,
        })
    }

    /// Checks `log` and returns which lanes of every batch are known and
    /// which failed, at every observation pin.
    fn knowledge(&self, log: &FailureLog) -> Result<Knowledge, LogError> {
        let patterns = self.patterns.len();
        let mut applied = vec![false; patterns];
        for (index, &pattern) in log.applied.iter().enumerate() {
            if pattern >= patterns {
                return Err(LogError::UnknownAppliedPattern { index, pattern });
            }
            if std::mem::replace(&mut applied[pattern], true) {
                return Err(LogError::RepeatedPattern { index, pattern });
            }
        }
        let pins = self.ranks.len();
        let batches = patterns.div_ceil(64);
        let mut seen = vec![vec![0; pins]; batches];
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
            if !applied[pattern] {
                return Err(LogError::UnappliedPattern { failure, pattern });
            }
            let (rank, pin) = self.locate(failure, observation)?;
            if last.is_some_and(|before| before >= (pattern, rank)) {
                return Err(LogError::UnorderedFailure { failure });
            }
            last = Some((pattern, rank));
            seen[pattern / 64][pin] |= 1 << (pattern % 64);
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
        let covered_batches = match cut {
            Some((pattern, _)) => pattern / 64 + 1,
            None if log_cut => 0,
            None => batches,
        };
        let mut known = vec![vec![0; pins]; batches];
        for (known, applied) in known
            .iter_mut()
            .take(covered_batches)
            .zip(applied.chunks(64))
        {
            let lanes = applied
                .iter()
                .enumerate()
                .fold(0, |lanes, (lane, &applied)| {
                    lanes | u64::from(applied) << lane
                });
            for (known, &rank) in known.iter_mut().zip(&self.ranks) {
                if rank != UNOBSERVED_RANK {
                    *known = lanes;
                }
            }
        }
        if let Some((pattern, last_rank)) = cut {
            let edge = 1u64 << (pattern % 64);
            let before = edge - 1;
            for (known, &rank) in known[pattern / 64].iter_mut().zip(&self.ranks) {
                let through_cut = before | (u64::from(rank <= last_rank) * edge);
                *known &= through_cut;
            }
        }
        Ok(Knowledge {
            known,
            seen,
            log_cut,
        })
    }

    /// Returns where the observation point of failure `failure` stands in
    /// the log order, and the observation pin it is.
    fn locate(&self, failure: usize, observation: Observation) -> Result<(usize, usize), LogError> {
        match observation {
            Observation::Output { index } => {
                if index < self.netlist().primary_outputs().len() {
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fault::NetlistBuilder;
    use crate::sim::Tri;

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

        let knowledge = diagnoser.knowledge(&log).unwrap();
        assert!(knowledge.log_cut);
        assert_eq!(knowledge.known, [vec![0], vec![0]]);
    }
}
