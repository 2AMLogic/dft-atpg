//! Launch-on-capture test generation for transition faults: one target at
//! a time, and a flow over every transition fault of a netlist.
//!
//! # Sources
//!
//! Provenance: original construction from first principles, over the
//! two-frame problem of [`TwoFrame`], the stuck-at generator [`Atpg`], the
//! [`TransitionSimulator`] and the fault-model independent compaction of
//! [`compaction`](super). No second generator is written: PODEM and the
//! SAT miter work on the two-frame netlist as on any other.
//!
//! # What "untestable" means
//!
//! [`TransitionOutcome::Untestable`] says that no scan state and primary
//! input vector detects the fault under **launch on capture with the
//! primary inputs held** in both frames. Another scheme, such as launch on
//! shift or a change of the primary inputs between the frames, may still
//! test it. A fault at a site that depends only on primary inputs is
//! untestable here, since the site cannot change between the frames.
//!
//! As for stuck-at faults, only the unsatisfiable miter proves it. A
//! search that runs out of budget is [`Aborted`](TransitionOutcome::Aborted).
//!
//! # The flow
//!
//! [`TransitionFlow::run`] takes the uncollapsed [`transition_faults`] in
//! their order and generates a test for each one that no pattern so far
//! detects, with the fault dropping, cube merging, X fill and reverse-order
//! compaction of [`Flow`](super::Flow). Every pattern is binary and holds
//! one value per [`combinational_input`](Netlist::combinational_inputs):
//! the primary inputs, then the state to scan in. The final statuses come
//! from a fresh simulation of the final patterns.
//!
//! ```
//! use dft_atpg::atpg::TransitionFlow;
//! use dft_atpg::fault::{GateKind, NetlistBuilder};
//!
//! let mut builder = NetlistBuilder::new();
//! let (q, d) = (builder.net("q"), builder.net("d"));
//! builder.add_gate(GateKind::Not, d, &[q]);
//! builder.add_scan_cell(q, d);
//! let netlist = builder.build()?;
//!
//! // A cell that toggles: q = 1 launches a rise on d and q = 0 a fall.
//! let test_set = TransitionFlow::new(&netlist).run();
//! let summary = test_set.summary();
//! assert_eq!(summary.aborted, 0);
//! assert_eq!(summary.detected + summary.untestable, summary.total_faults);
//! assert_eq!(summary.pattern_count, 2);
//! # Ok::<(), dft_atpg::fault::NetlistError>(())
//! ```

use std::slice;

use super::compaction::{compact_transitions, Cubes, Fill};
use super::report::{line, percentage};
use super::{Aborted, Atpg, Outcome, Statistics, TwoFrame};
use crate::fault::{transition_faults, Netlist, TransitionFault};
use crate::podem;
use crate::sat;
use crate::sim::{Pattern, TransitionSimulator};

/// The `schema` value of the transition coverage report.
const SCHEMA: &str = "dft-atpg/transition-coverage/1";

/// The result of one [`TransitionAtpg::generate`] call.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TransitionOutcome {
    /// A pattern, in the order of [`Netlist::combinational_inputs`], that
    /// the [`TransitionSimulator`] confirms detects the fault. It may hold
    /// X values.
    Detected(Pattern),
    /// No pattern detects the fault under launch on capture with held
    /// primary inputs. Another launch scheme may.
    Untestable,
    /// No verdict was reached.
    Aborted(Aborted),
}

/// A launch-on-capture test generator for the transition faults of one
/// [`Netlist`].
pub struct TransitionAtpg<'a> {
    netlist: &'a Netlist,
    podem_limits: podem::Limits,
    sat_limits: sat::Limits,
    statistics: Statistics,
}

impl<'a> TransitionAtpg<'a> {
    /// Creates a generator for `netlist`, with neither method limited.
    pub fn new(netlist: &'a Netlist) -> Self {
        Self {
            netlist,
            podem_limits: podem::Limits::none(),
            sat_limits: sat::Limits::none(),
            statistics: Statistics::default(),
        }
    }

    /// Sets the PODEM budget of each later target.
    pub fn podem_limits(mut self, limits: podem::Limits) -> Self {
        self.podem_limits = limits;
        self
    }

    /// Sets the solver budget of each later target.
    pub fn sat_limits(mut self, limits: sat::Limits) -> Self {
        self.sat_limits = limits;
        self
    }

    /// Returns the netlist tests are generated for.
    pub fn netlist(&self) -> &'a Netlist {
        self.netlist
    }

    /// Returns the SAT fallback counters accumulated so far.
    pub fn statistics(&self) -> Statistics {
        self.statistics
    }

    /// Generates a test for `fault`, or proves it untestable under launch
    /// on capture, or reports why neither was reached.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the netlist.
    pub fn generate(&mut self, fault: TransitionFault) -> TransitionOutcome {
        let problem = TwoFrame::new(self.netlist, fault);
        let mut atpg = Atpg::new(problem.netlist())
            .podem_limits(self.podem_limits)
            .sat_limits(self.sat_limits);
        let outcome = atpg.generate(problem.fault());
        self.statistics.sat_fallbacks += atpg.statistics().sat_fallbacks;
        self.statistics.sat_detected += atpg.statistics().sat_detected;
        match outcome {
            Outcome::Detected(pattern) => {
                let mut simulator = TransitionSimulator::with_faults(self.netlist, [fault]);
                match simulator.simulate(slice::from_ref(&pattern)) {
                    Ok(_) if simulator.detected(fault) => TransitionOutcome::Detected(pattern),
                    _ => TransitionOutcome::Aborted(Aborted::UnverifiedModel),
                }
            }
            Outcome::Redundant => TransitionOutcome::Untestable,
            Outcome::Aborted(why) => TransitionOutcome::Aborted(why),
        }
    }
}

/// What a run concluded about one transition fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransitionStatus {
    /// A final binary pattern detects it.
    Detected,
    /// No pattern detects it under launch on capture with held primary
    /// inputs.
    Untestable,
    /// No verdict was reached, and no final pattern detects it.
    Aborted(Aborted),
}

/// Test generation for every transition fault of one [`Netlist`].
pub struct TransitionFlow<'a> {
    atpg: TransitionAtpg<'a>,
    fill: Fill,
    compaction: bool,
}

impl<'a> TransitionFlow<'a> {
    /// Creates a flow for `netlist`, without limits, with
    /// [`Fill::DEFAULT`] and with compaction on.
    pub fn new(netlist: &'a Netlist) -> Self {
        Self {
            atpg: TransitionAtpg::new(netlist),
            fill: Fill::DEFAULT,
            compaction: true,
        }
    }

    /// Sets the PODEM budget of every target.
    pub fn podem_limits(mut self, limits: podem::Limits) -> Self {
        self.atpg = self.atpg.podem_limits(limits);
        self
    }

    /// Sets the solver budget of every target that goes to the miter.
    pub fn sat_limits(mut self, limits: sat::Limits) -> Self {
        self.atpg = self.atpg.sat_limits(limits);
        self
    }

    /// Sets how a finished cube that still holds X values is completed.
    pub fn fill(mut self, fill: Fill) -> Self {
        self.fill = fill;
        self
    }

    /// Sets whether tests are compacted, as
    /// [`Flow::compaction`](super::Flow::compaction) does. On by default.
    pub fn compaction(mut self, on: bool) -> Self {
        self.compaction = on;
        self
    }

    /// Generates, drops, compacts and reports.
    pub fn run(mut self) -> TransitionTestSet {
        let netlist = self.atpg.netlist();
        let faults: Vec<TransitionFault> = transition_faults(netlist).collect();
        let mut simulator = TransitionSimulator::new(netlist);
        let mut verdicts: Vec<Option<TransitionStatus>> = vec![None; faults.len()];
        let mut cubes = Cubes::default();
        let mut targets = 0;
        for (index, &fault) in faults.iter().enumerate() {
            if simulator.detected(fault) {
                continue;
            }
            targets += 1;
            match self.atpg.generate(fault) {
                TransitionOutcome::Detected(test) => {
                    let cube = if self.compaction {
                        cubes.add(test)
                    } else {
                        cubes.add_complete(test, self.fill)
                    };
                    // A merged or filled cube is a completion of the
                    // confirmed test, so it detects the target too.
                    simulator
                        .simulate(slice::from_ref(cubes.get(cube)))
                        .expect("a test cube holds one value per combinational input");
                    if !simulator.detected(fault) {
                        if !self.compaction {
                            cubes.pop();
                        }
                        verdicts[index] = Some(TransitionStatus::Aborted(Aborted::UnverifiedModel));
                    }
                }
                TransitionOutcome::Untestable => {
                    verdicts[index] = Some(TransitionStatus::Untestable);
                }
                TransitionOutcome::Aborted(why) => {
                    verdicts[index] = Some(TransitionStatus::Aborted(why));
                }
            }
        }
        let filled = cubes.finish(self.fill);
        let cube_count = filled.len();
        let patterns = if self.compaction {
            compact_transitions(netlist, &filled)
                .expect("a test cube holds one value per combinational input")
        } else {
            filled
        };
        let mut replay = TransitionSimulator::new(netlist);
        replay
            .simulate(&patterns)
            .expect("a final pattern holds one value per combinational input");
        let statuses: Vec<TransitionStatus> = faults
            .iter()
            .zip(verdicts)
            .map(|(&fault, verdict)| {
                if replay.detected(fault) {
                    TransitionStatus::Detected
                } else {
                    // A dropped target the final patterns do not detect
                    // is an error of this integration, reported as such.
                    verdict.unwrap_or(TransitionStatus::Aborted(Aborted::UnverifiedModel))
                }
            })
            .collect();
        let summary = TransitionSummary::new(&statuses, patterns.len());
        TransitionTestSet {
            faults,
            patterns,
            statuses,
            summary,
            targets,
            cubes: cube_count,
            generator: self.atpg.statistics(),
        }
    }
}

/// What one [`TransitionFlow::run`] produced.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TransitionTestSet {
    faults: Vec<TransitionFault>,
    patterns: Vec<Pattern>,
    statuses: Vec<TransitionStatus>,
    summary: TransitionSummary,
    targets: usize,
    cubes: usize,
    generator: Statistics,
}

impl TransitionTestSet {
    /// Returns every transition fault, in the order of
    /// [`transition_faults`].
    pub fn faults(&self) -> &[TransitionFault] {
        &self.faults
    }

    /// Returns the final binary patterns, in the order of
    /// [`Netlist::combinational_inputs`].
    pub fn patterns(&self) -> &[Pattern] {
        &self.patterns
    }

    /// Returns the status of every fault, in the order of
    /// [`faults`](TransitionTestSet::faults).
    pub fn statuses(&self) -> &[TransitionStatus] {
        &self.statuses
    }

    /// Returns the counts of the report.
    pub fn summary(&self) -> TransitionSummary {
        self.summary
    }

    /// Returns how many faults the generator was asked about.
    pub fn targets(&self) -> usize {
        self.targets
    }

    /// Returns the number of test cubes before compaction.
    pub fn cubes(&self) -> usize {
        self.cubes
    }

    /// Returns the SAT fallback counters over the targets.
    pub fn generator_statistics(&self) -> Statistics {
        self.generator
    }

    /// Returns the report as JSON, as [`TransitionSummary::json`] writes
    /// it.
    pub fn coverage_json(&self) -> String {
        self.summary.json()
    }
}

/// The counts of a transition test set, over the uncollapsed transition
/// faults. `detected + untestable + aborted = total_faults`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TransitionSummary {
    /// Transition faults: two per net stem and per sink pin.
    pub total_faults: usize,
    /// Faults the final patterns detect.
    pub detected: usize,
    /// Faults proved to have no test under launch on capture with held
    /// primary inputs.
    pub untestable: usize,
    /// Faults left without a verdict and undetected.
    pub aborted: usize,
    /// Final binary patterns.
    pub pattern_count: usize,
}

impl TransitionSummary {
    fn new(statuses: &[TransitionStatus], pattern_count: usize) -> Self {
        let count = |wanted: fn(&TransitionStatus) -> bool| {
            statuses.iter().filter(|status| wanted(status)).count()
        };
        Self {
            total_faults: statuses.len(),
            detected: count(|status| *status == TransitionStatus::Detected),
            untestable: count(|status| *status == TransitionStatus::Untestable),
            aborted: count(|status| matches!(status, TransitionStatus::Aborted(_))),
            pattern_count,
        }
    }

    /// Returns `100 × detected / total_faults`, or 100 without a fault.
    pub fn fault_coverage_pct(&self) -> f64 {
        percentage(self.detected, self.total_faults)
    }

    /// Returns `100 × detected / (total_faults - untestable)`, or 100 when
    /// no fault is testable under this scheme.
    pub fn test_efficiency_pct(&self) -> f64 {
        percentage(
            self.detected,
            self.total_faults.saturating_sub(self.untestable),
        )
    }

    /// Returns the report as one JSON object with a fixed key order, one
    /// member per line. `launch_scheme` and `primary_inputs` say what
    /// `untestable` is relative to: a fault counted there has no test under
    /// launch on capture with held primary inputs, and another launch
    /// scheme may still test it.
    pub fn json(&self) -> String {
        let mut json = String::from("{\n");
        line(&mut json, format_args!("\"schema\": \"{SCHEMA}\","));
        line(
            &mut json,
            format_args!("\"launch_scheme\": \"launch-on-capture\","),
        );
        line(&mut json, format_args!("\"primary_inputs\": \"held\","));
        line(
            &mut json,
            format_args!("\"total_faults\": {},", self.total_faults),
        );
        line(&mut json, format_args!("\"detected\": {},", self.detected));
        line(
            &mut json,
            format_args!("\"untestable\": {},", self.untestable),
        );
        line(&mut json, format_args!("\"aborted\": {},", self.aborted));
        line(
            &mut json,
            format_args!("\"fault_coverage_pct\": {:.4},", self.fault_coverage_pct()),
        );
        line(
            &mut json,
            format_args!(
                "\"test_efficiency_pct\": {:.4},",
                self.test_efficiency_pct()
            ),
        );
        line(
            &mut json,
            format_args!("\"pattern_count\": {}", self.pattern_count),
        );
        json.push_str("}\n");
        json
    }
}
