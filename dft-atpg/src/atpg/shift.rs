//! Launch-on-shift test generation for transition faults: one target at a
//! time, and a flow over every transition fault of a design.
//!
//! # Sources
//!
//! Provenance: original construction from first principles, over the
//! two-frame problem of [`ShiftTwoFrame`], the stuck-at generator
//! [`Atpg`] and the [`LaunchOnShiftSimulator`]. The launch-on-shift scheme
//! is that of J. Savir, "Skewed-load transition test: part I, calculus",
//! Proceedings of the International Test Conference, 1992. No second
//! generator is written: PODEM and the SAT miter work on the two-frame
//! netlist as on any other.
//!
//! # What "untestable" means
//!
//! [`ShiftOutcome::Untestable`] says that no loaded state, primary input
//! vector or pushed-out bits detect the fault under **launch on shift with
//! the chains of the stitched design and the primary inputs held** in both
//! frames. It is relative to that chain order: another chain map may test
//! the fault, and so may launch on capture, of which it says nothing.
//!
//! As for stuck-at faults, only the unsatisfiable miter proves it. A
//! search that runs out of budget is [`Aborted`](ShiftOutcome::Aborted).
//! The faults of an equivalence class of
//! [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults)
//! have the tests of their representative under launch on shift too, so its
//! verdict holds for the class.
//!
//! # The flow
//!
//! [`ShiftFlow`] is [`TransitionFlow`](super::TransitionFlow) under launch
//! on shift: the same targets in the same order, fault dropping by the
//! [`LaunchOnShiftSimulator`], cube merging, X fill and reverse-order
//! compaction over the load and the pushed-out bits together, a replay of
//! the final tests over every fault, and the same slack ordering and
//! [`SlackReport`](super::SlackReport). Its reports say
//! `"launch_scheme": "launch-on-shift"`.
//!
//! ```
//! use dft_atpg::atpg::ShiftFlow;
//! use dft_atpg::fault::GateKind;
//! use dft_atpg::scan::{Clock, DesignBuilder, Reset};
//!
//! let mut builder = DesignBuilder::new("hold");
//! let clk = builder.net("clk");
//! builder.add_primary_input(clk);
//! let (qa, qb, y) = (builder.net("qa"), builder.net("qb"), builder.net("y"));
//! builder.add_gate(GateKind::And, y, &[qa, qb]);
//! builder.add_flip_flop("first", qa, qa, Clock::rising(clk), Reset::None);
//! builder.add_flip_flop("second", qb, qb, Clock::rising(clk), Reset::None);
//! builder.add_primary_output(y);
//! let design = builder.build()?;
//! let stitched = design.stitch(2)?;
//!
//! let test_set = ShiftFlow::new(&design, &stitched)?.run();
//! let summary = test_set.summary();
//! assert_eq!(summary.aborted, 0);
//! assert!(summary.detected > 0);
//! assert!(test_set.coverage_json().contains("launch-on-shift"));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! # The pattern
//!
//! A [`ShiftAtpg`] takes the [`Design`] before scan and its [`Stitched`]
//! copy for the chain order, and refuses what
//! [`LaunchOnShiftSimulator::new`] refuses. A test it returns is a
//! [`ShiftPattern`]: the
//! [`combinational_inputs`](Netlist::combinational_inputs) of the design's
//! netlist, the primary inputs then the loaded state, as the pattern, and
//! the bit the last shift pushes out of each chain, chain 0 first, as the
//! pushed-out bits. It may hold X values, and the simulator confirmed that
//! every completion of it detects the fault.
//!
//! ```
//! use dft_atpg::atpg::{ShiftAtpg, ShiftOutcome};
//! use dft_atpg::fault::{FaultSite, GateKind};
//! use dft_atpg::scan::{Clock, DesignBuilder, Reset};
//! use dft_atpg::sim::{LaunchOnShiftSimulator, Tri};
//!
//! // `y = qa en` behind two flip-flops that hold, in one chain.
//! let mut builder = DesignBuilder::new("hold");
//! let clk = builder.net("clk");
//! builder.add_primary_input(clk);
//! let en = builder.net("en");
//! builder.add_primary_input(en);
//! let (qa, qb, y) = (builder.net("qa"), builder.net("qb"), builder.net("y"));
//! builder.add_gate(GateKind::And, y, &[qa, en]);
//! builder.add_flip_flop("first", qa, qa, Clock::rising(clk), Reset::None);
//! builder.add_flip_flop("second", qb, qb, Clock::rising(clk), Reset::None);
//! builder.add_primary_output(y);
//! let design = builder.build()?;
//! let stitched = design.stitch(1)?;
//! let slow = FaultSite::Stem(y).slow_to_rise();
//!
//! let mut atpg = ShiftAtpg::new(&design, &stitched)?;
//! let ShiftOutcome::Detected(test) = atpg.generate(slow) else {
//!     unreachable!("a shift launches the rise");
//! };
//!
//! // The inputs are `clk`, `en`, `qa`, `qb`: `en` is held at 1, `first`
//! // is loaded with 1 and `second` with the 0 that `first` holds in
//! // frame 1. The clock and the pushed-out bit are not assigned.
//! assert_eq!(test.pattern().values(), [Tri::Unknown, Tri::One, Tri::One, Tri::Zero]);
//! assert_eq!(test.pushed_out(), [Tri::Unknown]);
//!
//! let mut simulator = LaunchOnShiftSimulator::with_faults(&design, &stitched, [slow])?;
//! simulator.simulate(std::slice::from_ref(&test))?;
//! assert!(simulator.detected(slow));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::slice;

use super::compaction::{keep_last_shifts, Fill};
use super::launch::ShiftTwoFrame;
use super::transition::{run_flow, Scheme, Settings};
use super::{
    Aborted, Atpg, Outcome, SlackTable, SlackWeighting, Statistics, TransitionStatus,
    TransitionTestSet,
};
use crate::fault::{transition_faults, Netlist, TransitionFault};
use crate::podem;
use crate::sat;
use crate::scan::{Design, Stitched};
use crate::sim::{
    sources, LaunchOnShiftError, LaunchOnShiftSimulator, LaunchScheme, Pattern, ShiftPattern,
    Source,
};

/// The result of one [`ShiftAtpg::generate`] call.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ShiftOutcome {
    /// A test, the load and the pushed-out bits, that the
    /// [`LaunchOnShiftSimulator`] confirms detects the fault. It may hold
    /// X values.
    Detected(ShiftPattern),
    /// No load, primary input vector or pushed-out bits detect the fault
    /// under launch on shift with the chains of the stitched design.
    /// Another chain map, or launch on capture, may.
    Untestable,
    /// No verdict was reached.
    Aborted(Aborted),
}

/// A launch-on-shift test generator for the transition faults of one
/// [`Design`], with the chain order of its [`Stitched`] copy.
pub struct ShiftAtpg<'a> {
    design: &'a Design,
    sources: Vec<Source>,
    chains: usize,
    podem_limits: podem::Limits,
    sat_limits: sat::Limits,
    statistics: Statistics,
}

impl<'a> ShiftAtpg<'a> {
    /// Creates a generator for the faults of the netlist of `design`,
    /// launched on shift with the chains of `stitched`, with neither
    /// method limited.
    ///
    /// # Errors
    ///
    /// Returns what
    /// [`LaunchOnShiftSimulator::new`](crate::sim::LaunchOnShiftSimulator::new)
    /// returns: a flip-flop with a reset, or a chain map that does not fit
    /// the design.
    pub fn new(design: &'a Design, stitched: &Stitched) -> Result<Self, LaunchOnShiftError> {
        Ok(Self {
            design,
            sources: sources(design, stitched)?,
            chains: stitched.chain_map().num_chains(),
            podem_limits: podem::Limits::none(),
            sat_limits: sat::Limits::none(),
            statistics: Statistics::default(),
        })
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

    /// Returns the netlist tests are generated for, the one before scan.
    pub fn netlist(&self) -> &'a Netlist {
        self.design.netlist()
    }

    /// Returns how many chains the tests are launched on shift with.
    pub fn chains(&self) -> usize {
        self.chains
    }

    /// Returns the SAT fallback counters accumulated so far.
    pub fn statistics(&self) -> Statistics {
        self.statistics
    }

    /// Generates a test for `fault`, or proves it untestable under launch
    /// on shift with the chains of the stitched design, or reports why
    /// neither was reached.
    ///
    /// # Panics
    ///
    /// Panics if `fault` is not at a fault site of the netlist: outside it,
    /// or inside a library cell expansion.
    pub fn generate(&mut self, fault: TransitionFault) -> ShiftOutcome {
        let problem =
            ShiftTwoFrame::with_sources(self.netlist(), &self.sources, self.chains, fault);
        let mut atpg = Atpg::new(problem.netlist())
            .podem_limits(self.podem_limits)
            .sat_limits(self.sat_limits);
        let outcome = atpg.generate(problem.fault());
        self.statistics.sat_fallbacks += atpg.statistics().sat_fallbacks;
        self.statistics.sat_detected += atpg.statistics().sat_detected;
        match outcome {
            Outcome::Detected(pattern) => {
                let test = test(self.netlist(), &pattern);
                let mut simulator = LaunchOnShiftSimulator::with_sources(
                    self.netlist(),
                    self.sources.clone(),
                    self.chains,
                    [fault],
                );
                match simulator.simulate(slice::from_ref(&test)) {
                    Ok(_) if simulator.detected(fault) => ShiftOutcome::Detected(test),
                    _ => ShiftOutcome::Aborted(Aborted::UnverifiedModel),
                }
            }
            Outcome::Redundant => ShiftOutcome::Untestable,
            Outcome::Aborted(why) => ShiftOutcome::Aborted(why),
        }
    }
}

/// What one [`ShiftFlow::run`] produced: the accessors and the reports of a
/// [`TransitionTestSet`], with [`ShiftPattern`] tests.
/// [`export::launch_on_shift`](crate::export::launch_on_shift) takes them in
/// batches of 64 with the report of each batch.
pub type ShiftTestSet = TransitionTestSet<ShiftPattern>;

/// Launch-on-shift test generation for the transition faults of one
/// [`Design`], with the chain order of its [`Stitched`] copy: one target per
/// equivalence class, or every fault.
pub struct ShiftFlow<'a> {
    atpg: ShiftAtpg<'a>,
    fill: Fill,
    compaction: bool,
    collapse: bool,
    slack: Option<(SlackTable<'a>, SlackWeighting, usize)>,
}

impl<'a> ShiftFlow<'a> {
    /// Creates a flow, without limits, with [`Fill::DEFAULT`], with
    /// compaction on and with collapsing on.
    ///
    /// # Errors
    ///
    /// Returns what [`ShiftAtpg::new`] returns.
    pub fn new(design: &'a Design, stitched: &'a Stitched) -> Result<Self, LaunchOnShiftError> {
        Ok(Self {
            atpg: ShiftAtpg::new(design, stitched)?,
            fill: Fill::DEFAULT,
            compaction: true,
            collapse: true,
            slack: None,
        })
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

    /// Sets how a finished cube that still holds X values is completed: the
    /// load and then the pushed-out bits.
    pub fn fill(mut self, fill: Fill) -> Self {
        self.fill = fill;
        self
    }

    /// Sets whether tests are merged and compacted. On by default.
    /// Both modes drop faults using the same filled tests. With compaction
    /// on, the flow reverse-compacts those tests, then tries adding merged
    /// cubes as alternatives in a second reverse pass. It keeps the shorter
    /// result with all the original detections.
    pub fn compaction(mut self, on: bool) -> Self {
        self.compaction = on;
        self
    }

    /// Sets whether the targets are collapsed to one representative per
    /// equivalence class, as
    /// [`TransitionFlow::collapse`](super::TransitionFlow::collapse) does.
    /// On by default.
    pub fn collapse(mut self, on: bool) -> Self {
        self.collapse = on;
        self
    }

    /// Orders the targets by class slack from `table` and asks for a slack
    /// report, as [`TransitionFlow::slack`](super::TransitionFlow::slack)
    /// does. The table is one of the netlist of the design before scan.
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
    pub fn run(self) -> ShiftTestSet {
        let mut scheme = OnShift(self.atpg);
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

struct OnShift<'a>(ShiftAtpg<'a>);

impl<'a> Scheme<'a> for OnShift<'a> {
    type Test = ShiftPattern;
    type Simulator = LaunchOnShiftSimulator<'a>;
    const SCHEME: LaunchScheme = LaunchScheme::OnShift;

    fn netlist(&self) -> &'a Netlist {
        self.0.netlist()
    }

    fn generate(&mut self, fault: TransitionFault) -> Result<ShiftPattern, TransitionStatus> {
        match self.0.generate(fault) {
            ShiftOutcome::Detected(test) => Ok(test),
            ShiftOutcome::Untestable => Err(TransitionStatus::Untestable),
            ShiftOutcome::Aborted(why) => Err(TransitionStatus::Aborted(why)),
        }
    }

    fn simulator(&self, faults: &[TransitionFault]) -> Self::Simulator {
        LaunchOnShiftSimulator::with_sources(
            self.netlist(),
            self.0.sources.clone(),
            self.0.chains,
            faults.iter().copied(),
        )
    }

    fn simulate(simulator: &mut Self::Simulator, tests: &[ShiftPattern]) {
        simulator
            .simulate(tests)
            .expect("a generated test fits the design");
    }

    fn detected(simulator: &Self::Simulator, fault: TransitionFault) -> bool {
        simulator.detected(fault)
    }

    fn compact(&self, tests: &[ShiftPattern]) -> Vec<ShiftPattern> {
        let every: Vec<TransitionFault> = transition_faults(self.netlist()).collect();
        keep_last_shifts(&mut self.simulator(&every), tests)
            .expect("a generated test fits the design")
    }

    fn statistics(&self) -> Statistics {
        self.0.statistics()
    }
}

/// Splits a pattern of the two-frame netlist into the test it is: the load
/// with the primary inputs as the pattern, then the pushed-out bits. A
/// pattern of the wrong length gives a test the simulator refuses.
fn test(netlist: &Netlist, pattern: &Pattern) -> ShiftPattern {
    let inputs = netlist.combinational_inputs().len();
    let split = inputs.min(pattern.values().len());
    let (load, pushed) = pattern.values().split_at(split);
    ShiftPattern::new(Pattern::new(load.to_vec())).with_pushed_out(pushed.to_vec())
}
