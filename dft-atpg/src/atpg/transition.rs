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
//! Every fault of an equivalence class of
//! [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults)
//! has the tests of its representative, so that verdict, and that abort,
//! holds for the whole class.
//!
//! # The flow
//!
//! [`TransitionFlow::run`] takes the representatives of
//! [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults),
//! one per equivalence class of [`transition_faults`], in their order and
//! generates a test for each one that no pattern so far detects, with the
//! fault dropping, cube merging, X fill and reverse-order compaction of
//! [`Flow`](super::Flow). Every pattern is binary and holds one value per
//! [`combinational_input`](Netlist::combinational_inputs): the primary
//! inputs, then the state to scan in. The final statuses come from a fresh
//! simulation of the final patterns over **every** fault: a fault a final
//! pattern detects is detected, and every other fault has what the
//! generator concluded about the representative of its class. The
//! statuses and the counts of the report are over every fault, then, and
//! the report also says how many classes they form.
//!
//! [`TransitionFlow::collapse`] switches collapsing off. The flow then
//! targets every fault in the order of [`transition_faults`], as it did
//! before the classes existed. Without a budget both runs reach the same
//! verdict on every fault. Their patterns need not be the same, since a
//! collapsed run generates the test of a class for its representative, and
//! the uncollapsed run for whichever member comes first. With a budget, an
//! aborted representative leaves its whole class aborted, where the
//! uncollapsed run might still have found a test for another member.
//!
//! # Slack
//!
//! [`TransitionFlow::slack`] supplies setup slack for the fault sites. The
//! targets are then taken by ascending class slack, ties by raw fault
//! order and unannotated classes last, and the run also produces a
//! [`SlackReport`]; [`SlackTable`] says what a slack is and how it is
//! weighed. Budgets are per target, so the order changes which fault is
//! asked first, and with it fault dropping, cube merging and the patterns,
//! but gives no fault more budget. Reverse-order compaction may reorder
//! what the targets produced. Without slack the flow is as described above.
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
//! // Every site is on the wire from q to the cell, so the eight faults
//! // form two classes, one per edge.
//! let test_set = TransitionFlow::new(&netlist).run();
//! let summary = test_set.summary();
//! assert_eq!(summary.aborted, 0);
//! assert_eq!(summary.detected + summary.untestable, summary.total_faults);
//! assert_eq!((summary.total_faults, summary.collapsed_faults), (8, 2));
//! assert_eq!(summary.pattern_count, 2);
//! assert_eq!(test_set.counters().targets, 2);
//! # Ok::<(), dft_atpg::fault::NetlistError>(())
//! ```

use std::slice;

use super::compaction::{compact_transitions, Cube, Cubes, Fill};
use super::report::{line, percentage};
use super::{
    Aborted, Atpg, Counters, Outcome, SlackReport, SlackTable, SlackWeighting, Statistics, TwoFrame,
};
use crate::fault::{transition_faults, CollapsedTransitionFaults, Netlist, TransitionFault};
use crate::podem;
use crate::sat;
use crate::sim::{LaunchScheme, Pattern, TransitionSimulator};

/// The `schema` value of the transition coverage report.
const SCHEMA: &str = "dft-atpg/transition-coverage/2";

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
    /// Panics if `fault` is not at a fault site of the netlist: outside it,
    /// or inside a library cell expansion.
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
    /// No test detects it under the launch scheme of the run with held
    /// primary inputs: launch on capture for a [`TransitionFlow`], and
    /// launch on shift with the chains of the stitched design for a
    /// [`ShiftFlow`](super::ShiftFlow).
    Untestable,
    /// No verdict was reached, and no final pattern detects it.
    Aborted(Aborted),
}

/// Test generation for the transition faults of one [`Netlist`]: one
/// target per equivalence class, or every fault.
pub struct TransitionFlow<'a> {
    atpg: TransitionAtpg<'a>,
    fill: Fill,
    compaction: bool,
    collapse: bool,
    slack: Option<(SlackTable<'a>, SlackWeighting, usize)>,
}

impl<'a> TransitionFlow<'a> {
    /// Creates a flow for `netlist`, without limits, with
    /// [`Fill::DEFAULT`], with compaction on and with collapsing on.
    pub fn new(netlist: &'a Netlist) -> Self {
        Self {
            atpg: TransitionAtpg::new(netlist),
            fill: Fill::DEFAULT,
            compaction: true,
            collapse: true,
            slack: None,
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

    /// Sets whether the targets are collapsed to one representative per
    /// equivalence class of
    /// [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults),
    /// as [`Flow`](super::Flow) targets the representatives of
    /// [`CollapsedFaults`](crate::fault::CollapsedFaults). On by default.
    /// Off, every fault is a target of its own. The report counts every
    /// fault either way.
    pub fn collapse(mut self, on: bool) -> Self {
        self.collapse = on;
        self
    }

    /// Orders the targets by class slack from `table`. The
    /// [`slack report`](TransitionTestSet::slack_report) lists at most
    /// `report_limit` undetected critical classes and computes coverage
    /// using `weighting` and each fault's own annotation. A zero limit
    /// keeps the metrics and omits the entries.
    ///
    /// # Panics
    ///
    /// Panics if `table` was made for a different netlist.
    pub fn slack(
        mut self,
        table: SlackTable<'a>,
        weighting: SlackWeighting,
        report_limit: usize,
    ) -> Self {
        assert!(
            table.netlist() == self.atpg.netlist(),
            "the slack table is for another netlist"
        );
        self.slack = Some((table, weighting, report_limit));
        self
    }

    /// Generates, drops, compacts and reports.
    pub fn run(self) -> TransitionTestSet {
        let mut scheme = OnCapture(self.atpg);
        run_flow(
            &mut scheme,
            Settings {
                fill: self.fill,
                compaction: self.compaction,
                collapse: self.collapse,
                slack: self.slack,
            },
        )
    }
}

/// What a transition flow needs of its launch scheme.
pub(super) trait Scheme<'a> {
    /// A test of the scheme.
    type Test: Cube + Clone;
    /// The fault simulator of the scheme.
    type Simulator;
    /// The launch scheme the report names.
    const SCHEME: LaunchScheme;

    fn netlist(&self) -> &'a Netlist;
    /// A test for `fault`, or the status that says why there is none.
    fn generate(&mut self, fault: TransitionFault) -> Result<Self::Test, TransitionStatus>;
    /// A fresh simulator that holds `faults`.
    fn simulator(&self, faults: &[TransitionFault]) -> Self::Simulator;
    /// Simulates `tests`, which this flow made and so fit the netlist.
    fn simulate(simulator: &mut Self::Simulator, tests: &[Self::Test]);
    fn detected(simulator: &Self::Simulator, fault: TransitionFault) -> bool;
    /// Reverse-order compaction over every transition fault.
    fn compact(&self, tests: &[Self::Test]) -> Vec<Self::Test>;
    fn statistics(&self) -> Statistics;
}

struct OnCapture<'a>(TransitionAtpg<'a>);

impl<'a> Scheme<'a> for OnCapture<'a> {
    type Test = Pattern;
    type Simulator = TransitionSimulator<'a>;
    const SCHEME: LaunchScheme = LaunchScheme::OnCapture;

    fn netlist(&self) -> &'a Netlist {
        self.0.netlist()
    }

    fn generate(&mut self, fault: TransitionFault) -> Result<Pattern, TransitionStatus> {
        match self.0.generate(fault) {
            TransitionOutcome::Detected(test) => Ok(test),
            TransitionOutcome::Untestable => Err(TransitionStatus::Untestable),
            TransitionOutcome::Aborted(why) => Err(TransitionStatus::Aborted(why)),
        }
    }

    fn simulator(&self, faults: &[TransitionFault]) -> Self::Simulator {
        TransitionSimulator::with_faults(self.netlist(), faults.iter().copied())
    }

    fn simulate(simulator: &mut Self::Simulator, tests: &[Pattern]) {
        simulator
            .simulate(tests)
            .expect("a test cube holds one value per combinational input");
    }

    fn detected(simulator: &Self::Simulator, fault: TransitionFault) -> bool {
        simulator.detected(fault)
    }

    fn compact(&self, tests: &[Pattern]) -> Vec<Pattern> {
        compact_transitions(self.netlist(), tests)
            .expect("a test cube holds one value per combinational input")
    }

    fn statistics(&self) -> Statistics {
        self.0.statistics()
    }
}

/// The settings every transition flow has.
pub(super) struct Settings<'a> {
    pub(super) fill: Fill,
    pub(super) compaction: bool,
    pub(super) collapse: bool,
    pub(super) slack: Option<(SlackTable<'a>, SlackWeighting, usize)>,
}

/// Generates, drops, compacts and reports under the launch scheme of
/// `scheme`.
pub(super) fn run_flow<'a, S: Scheme<'a>>(
    scheme: &mut S,
    settings: Settings<'a>,
) -> TransitionTestSet<S::Test> {
    let netlist = scheme.netlist();
    let faults: Vec<TransitionFault> = transition_faults(netlist).collect();
    let classes = CollapsedTransitionFaults::new(netlist);
    let collapse = settings.collapse;
    // The target that stands for `fault`: the representative of its
    // class, or the fault itself.
    let target = |fault: TransitionFault| {
        if collapse {
            classes.mapping(fault).representative
        } else {
            fault
        }
    };
    let mut targets: Vec<TransitionFault> = if collapse {
        classes.representatives().to_vec()
    } else {
        faults.clone()
    };
    let slack = settings.slack.map(|(table, weighting, limit)| {
        let class_slacks = table.order_targets(&classes, &mut targets);
        (table, weighting, limit, class_slacks)
    });
    let mut simulator = scheme.simulator(&targets);
    // What the generator concluded, for a target it was asked about,
    // at the target's position among `faults`.
    let mut verdicts: Vec<Option<TransitionStatus>> = vec![None; faults.len()];
    let mut cubes = Cubes::<S::Test>::default();
    // Shift drops faults using filled tests in both modes. Changing what
    // the simulator sees during generation can change how many new tests
    // are needed. Keep the merged cubes as a candidate for compaction.
    let merge_while_dropping = settings.compaction && S::SCHEME == LaunchScheme::OnCapture;
    let mut merged_cubes = (settings.compaction && !merge_while_dropping).then(Cubes::default);
    let mut asked = 0;
    for &fault in &targets {
        if S::detected(&simulator, fault) {
            continue;
        }
        asked += 1;
        let verdict = &mut verdicts[classes.row(fault)];
        match scheme.generate(fault) {
            Ok(test) => {
                let (cube, unmerged) = if merge_while_dropping {
                    (cubes.add(test), None)
                } else {
                    (cubes.add_complete(&test, settings.fill), Some(test))
                };
                // A merged or filled cube is a completion of the
                // confirmed test, so it detects the target too.
                S::simulate(&mut simulator, slice::from_ref(cubes.get(cube)));
                if !S::detected(&simulator, fault) {
                    if !merge_while_dropping {
                        cubes.pop();
                    }
                    *verdict = Some(TransitionStatus::Aborted(Aborted::UnverifiedModel));
                } else if let (Some(merged), Some(test)) = (&mut merged_cubes, unmerged) {
                    merged.add(test);
                }
            }
            Err(status) => *verdict = Some(status),
        }
    }
    let filled = cubes.finish(settings.fill);
    let mut cube_count = filled.len();
    let mut patterns = if settings.compaction {
        scheme.compact(&filled)
    } else {
        filled
    };
    if let Some(merged) = merged_cubes {
        let alternatives = merged.finish(settings.fill);
        if alternatives.len() < cube_count {
            // Keep the original detectors available. Reverse replay tries
            // the merged alternatives first, and the originals can still
            // catch faults that a different fill missed.
            let mut combined = patterns.clone();
            combined.extend(alternatives);
            let candidate = scheme.compact(&combined);
            if candidate.len() < patterns.len() {
                cube_count = combined.len();
                patterns = candidate;
            }
        }
    }
    // Over every fault: a class is detected exactly when a final
    // pattern detects any of its members.
    let mut replay = scheme.simulator(&faults);
    S::simulate(&mut replay, &patterns);
    let statuses: Vec<TransitionStatus> = faults
        .iter()
        .map(|&fault| {
            if S::detected(&replay, fault) {
                TransitionStatus::Detected
            } else {
                // A dropped target the final patterns do not detect
                // is an error of this integration, reported as such.
                verdicts[classes.row(target(fault))]
                    .unwrap_or(TransitionStatus::Aborted(Aborted::UnverifiedModel))
            }
        })
        .collect();
    let summary = TransitionSummary::new(S::SCHEME, &classes, &statuses, patterns.len());
    let slack_report = slack.map(|(table, weighting, limit, class_slacks)| {
        SlackReport::new(
            S::SCHEME,
            &table,
            weighting,
            limit,
            &statuses,
            &class_slacks,
            &targets,
        )
    });
    TransitionTestSet {
        slack_report,
        faults,
        classes,
        patterns,
        statuses,
        summary,
        counters: Counters {
            targets: asked,
            cubes: cube_count,
            generator: scheme.statistics(),
        },
    }
}

/// What one [`TransitionFlow::run`] produced. With [`ShiftPattern`] tests
/// it is what one [`ShiftFlow::run`](super::ShiftFlow::run) produced, a
/// [`ShiftTestSet`](super::ShiftTestSet).
///
/// [`ShiftPattern`]: crate::sim::ShiftPattern
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TransitionTestSet<T = Pattern> {
    faults: Vec<TransitionFault>,
    classes: CollapsedTransitionFaults,
    patterns: Vec<T>,
    statuses: Vec<TransitionStatus>,
    summary: TransitionSummary,
    counters: Counters,
    slack_report: Option<SlackReport>,
}

impl<T> TransitionTestSet<T> {
    /// Returns every transition fault, in the order of
    /// [`transition_faults`].
    pub fn faults(&self) -> &[TransitionFault] {
        &self.faults
    }

    /// Returns the equivalence classes of
    /// [`faults`](TransitionTestSet::faults), whether or not the run was
    /// collapsed.
    pub fn classes(&self) -> &CollapsedTransitionFaults {
        &self.classes
    }

    /// Returns the final binary patterns. A launch-on-capture pattern is in
    /// the order of [`Netlist::combinational_inputs`]; a launch-on-shift
    /// test holds such a pattern and one pushed-out bit per chain.
    pub fn patterns(&self) -> &[T] {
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

    /// Returns the slack-aware report, if the run was given slack with
    /// [`TransitionFlow::slack`] or
    /// [`ShiftFlow::slack`](super::ShiftFlow::slack).
    pub fn slack_report(&self) -> Option<&SlackReport> {
        self.slack_report.as_ref()
    }

    /// Returns the counters of the run.
    pub fn counters(&self) -> Counters {
        self.counters
    }

    /// Returns the report as JSON, as [`TransitionSummary::json`] writes
    /// it.
    pub fn coverage_json(&self) -> String {
        self.summary.json()
    }
}

/// The counts of a transition test set, over every transition fault of
/// the uncollapsed universe. `detected + untestable + aborted =
/// total_faults`, and every fault of an equivalence class shares the
/// status of the class's representative.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TransitionSummary {
    /// Transition faults: two per net stem and per sink pin.
    pub total_faults: usize,
    /// Equivalence classes the universe collapses to, the
    /// `collapsed_count` of
    /// [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults):
    /// the targets of a collapsed run.
    pub collapsed_faults: usize,
    /// Faults the final patterns detect, every member of a class counted.
    pub detected: usize,
    /// Faults proved to have no test under the launch scheme of the run
    /// with held primary inputs: launch on capture, or launch on shift with
    /// the chains of the stitched design.
    pub untestable: usize,
    /// Faults left without a verdict and undetected.
    pub aborted: usize,
    /// Final binary patterns.
    pub pattern_count: usize,
    /// The launch scheme of the run.
    scheme: LaunchScheme,
}

impl TransitionSummary {
    fn new(
        scheme: LaunchScheme,
        classes: &CollapsedTransitionFaults,
        statuses: &[TransitionStatus],
        pattern_count: usize,
    ) -> Self {
        let count = |wanted: fn(&TransitionStatus) -> bool| {
            statuses.iter().filter(|status| wanted(status)).count()
        };
        Self {
            total_faults: statuses.len(),
            collapsed_faults: classes.collapsed_count(),
            detected: count(|status| *status == TransitionStatus::Detected),
            untestable: count(|status| *status == TransitionStatus::Untestable),
            aborted: count(|status| matches!(status, TransitionStatus::Aborted(_))),
            pattern_count,
            scheme,
        }
    }

    /// Returns the launch scheme of the run, which
    /// [`untestable`](Self::untestable) is relative to.
    pub fn scheme(&self) -> LaunchScheme {
        self.scheme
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
    /// that launch scheme, `launch-on-capture` or `launch-on-shift`, with
    /// held primary inputs (and, on shift, the chains of the stitched
    /// design), and the other scheme may still test it. `total_faults` is
    /// the full universe and `collapsed_faults` the classes it forms; every
    /// other count is over the full universe.
    pub fn json(&self) -> String {
        let mut json = String::from("{\n");
        line(&mut json, format_args!("\"schema\": \"{SCHEMA}\","));
        line(
            &mut json,
            format_args!("\"launch_scheme\": \"launch-on-{}\",", self.scheme.name()),
        );
        line(&mut json, format_args!("\"primary_inputs\": \"held\","));
        line(
            &mut json,
            format_args!("\"total_faults\": {},", self.total_faults),
        );
        line(
            &mut json,
            format_args!("\"collapsed_faults\": {},", self.collapsed_faults),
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
