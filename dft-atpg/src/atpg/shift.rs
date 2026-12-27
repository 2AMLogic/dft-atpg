//! Launch-on-shift test generation for transition faults: one target at a
//! time.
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

use super::launch::ShiftTwoFrame;
use super::{Aborted, Atpg, Outcome, Statistics};
use crate::fault::{Netlist, TransitionFault};
use crate::podem;
use crate::sat;
use crate::scan::{Design, Stitched};
use crate::sim::{
    sources, LaunchOnShiftError, LaunchOnShiftSimulator, Pattern, ShiftPattern, Source,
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
    stitched: &'a Stitched,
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
    pub fn new(design: &'a Design, stitched: &'a Stitched) -> Result<Self, LaunchOnShiftError> {
        Ok(Self {
            design,
            stitched,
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
    /// Panics if `fault` names a site outside the netlist.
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
                let mut simulator =
                    LaunchOnShiftSimulator::with_faults(self.design, self.stitched, [fault])
                        .expect(
                            "the chains fit the design, as checked when the generator was created",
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

/// Splits a pattern of the two-frame netlist into the test it is: the load
/// with the primary inputs as the pattern, then the pushed-out bits. A
/// pattern of the wrong length gives a test the simulator refuses.
fn test(netlist: &Netlist, pattern: &Pattern) -> ShiftPattern {
    let inputs = netlist.combinational_inputs().len();
    let split = inputs.min(pattern.values().len());
    let (load, pushed) = pattern.values().split_at(split);
    ShiftPattern::new(Pattern::new(load.to_vec())).with_pushed_out(pushed.to_vec())
}
