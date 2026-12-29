//! Test generation: for one stuck-at target, bounded PODEM with a SAT
//! fallback; for a whole netlist, a flow with fault dropping and
//! compaction. Transition faults go through the same two methods on a
//! two-frame netlist: launch on capture ([`TwoFrame`], [`TransitionAtpg`],
//! [`TransitionFlow`]) and launch on shift ([`ShiftTwoFrame`],
//! [`ShiftAtpg`]).
//!
//! An [`Atpg`] takes one [`StuckAtFault`] of a [`Netlist`] at a time and
//! answers with an [`Outcome`]: the detecting [`Pattern`], a proof that the
//! fault is [`Redundant`](Outcome::Redundant), or
//! [`Aborted`](Outcome::Aborted) with the reason no verdict was reached.
//!
//! [`Flow`] runs the generator over every representative of a netlist,
//! drops the faults each pattern detects and compacts the patterns; a
//! [`TestSet`] holds what one run produces and its [`Summary`] the
//! coverage report.
//!
//! # Sources
//!
//! Written from scratch from the published algorithms. The first method is
//! the [`Podem`] of [`crate::podem`], after P. Goel, "An implicit
//! enumeration algorithm to generate tests for combinational logic
//! circuits", IEEE Transactions on Computers C-30(3), 1981. The second is
//! the satisfiability formulation of T. Larrabee, "Test pattern generation
//! using Boolean satisfiability", IEEE Transactions on Computer-Aided
//! Design 11(1), 1992: the good circuit and the faulty one are constrained
//! to differ at an output, so a model is a test and an unsatisfiable
//! formula is a proof that none exists. [`Miter`] encodes it, over the cone
//! of the target alone, and [`Solver`] decides it.
//!
//! # The order of the two methods
//!
//! PODEM runs first and returns its tests as partial patterns with X
//! values. Every search it leaves [`Unresolved`](podem::Outcome::Unresolved)
//! goes to the miter, including a search it exhausted: PODEM does not
//! claim redundancy. So the miter is solved for exactly the targets PODEM
//! left unresolved.
//!
//! # What each answer means
//!
//! - [`Detected`](Outcome::Detected) from PODEM is its confirmed pattern,
//!   X values included. [`Detected`](Outcome::Detected) from the miter is a
//!   binary pattern, the model on the inputs in the cone of the target and
//!   0 on the others, returned only after a fresh [`FaultSimulator`]
//!   holding the target alone has simulated it and reported the fault
//!   definitely detected.
//! - [`Redundant`](Outcome::Redundant) means the miter is unsatisfiable: no
//!   binary input vector detects the fault. A pattern with X values detects
//!   a fault only when every binary completion of it does, so no pattern
//!   at all does.
//! - [`Aborted::ResourceLimit`] means the solver stopped at a limit of
//!   [`sat::Limits`]. An undetermined formula proves nothing, so the target
//!   is neither detected nor redundant.
//! - [`Aborted::UnverifiedModel`] means the solver returned a model whose
//!   pattern the simulator did not confirm. That is an encoding or
//!   integration error, and it is reported as such: never as a detection
//!   and never as a proof.
//!
//! Each target is decided from the netlist, the fault and the two budgets
//! alone, so the same target always yields the same [`Outcome`], whatever
//! was generated before it. [`Statistics`] counts the targets that went to
//! the miter.
//!
//! ```
//! use dft_atpg::atpg::{Atpg, Outcome};
//! use dft_atpg::fault::{FaultSite, GateKind, NetlistBuilder};
//! use dft_atpg::podem::Limits;
//! use dft_atpg::sim::{Pattern, Tri};
//!
//! let mut builder = NetlistBuilder::new();
//! let (p, q) = (builder.net("p"), builder.net("q"));
//! let (n, np, y) = (builder.net("n"), builder.net("np"), builder.net("y"));
//! builder.add_primary_input(p);
//! builder.add_primary_input(q);
//! builder.add_gate(GateKind::Or, n, &[p, q]);
//! builder.add_gate(GateKind::Not, np, &[p]);
//! builder.add_gate(GateKind::And, y, &[n, np]);
//! builder.add_primary_output(y);
//! let netlist = builder.build()?;
//!
//! // n stuck at 0 shows only with p = 0 and q = 1. PODEM tries p = 1 first
//! // and must reverse it, so a budget that forbids that leaves the search
//! // unresolved, and the miter finds the test.
//! let fault = FaultSite::Stem(n).stuck_at(false);
//! let limits = Limits { decisions: Some(1), backtracks: Some(0) };
//! let mut atpg = Atpg::new(&netlist).podem_limits(limits);
//! assert_eq!(
//!     atpg.generate(fault),
//!     Outcome::Detected(Pattern::new([Tri::Zero, Tri::One]))
//! );
//! assert_eq!(atpg.statistics().sat_detected, 1);
//! # Ok::<(), dft_atpg::fault::NetlistError>(())
//! ```

use std::fmt;

use crate::fault::{Netlist, StuckAtFault};
use crate::podem::{self, Podem};
use crate::sat::{self, Miter, ResourceLimit, Solver};
use crate::sim::{FaultSimulator, Pattern};

mod compaction;
mod flow;
mod launch;
mod report;
mod shift;
mod slack;
mod transition;

pub use compaction::{compact, compact_shifts, merge, CompactShiftsError, Fill};
pub use flow::{Counters, Flow, TestSet};
pub use launch::{ShiftTwoFrame, TwoFrame};
pub use report::{Status, Summary};
pub use shift::{ShiftAtpg, ShiftFlow, ShiftOutcome, ShiftTestSet};
pub use slack::{CriticalClass, SlackError, SlackReport, SlackTable, SlackWeighting};
pub use transition::{
    TransitionAtpg, TransitionFlow, TransitionOutcome, TransitionStatus, TransitionSummary,
    TransitionTestSet,
};

/// The result of one [`Atpg::generate`] call.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// A pattern, in the order of [`Netlist::combinational_inputs`], that
    /// definitely detects the fault: the partial assignment PODEM
    /// confirmed, with X on the inputs it never assigned, or the binary
    /// pattern of a model of the miter, with 0 on the inputs outside the
    /// cone of the fault.
    Detected(Pattern),
    /// No input assignment detects the fault.
    Redundant,
    /// No verdict was reached.
    Aborted(Aborted),
}

/// Why a target ended without a verdict.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Aborted {
    /// The solver stopped at this limit before it could decide the miter.
    /// Nothing is claimed about the fault.
    ResourceLimit(ResourceLimit),
    /// The solver returned a model whose pattern the fault simulator did
    /// not confirm: an encoding or integration error.
    UnverifiedModel,
}

impl fmt::Display for Aborted {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Aborted::ResourceLimit(limit) => write!(f, "sat {limit} limit reached"),
            Aborted::UnverifiedModel => f.write_str("sat model not confirmed by fault simulation"),
        }
    }
}

/// Counters accumulated over every target an [`Atpg`] has been given.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Statistics {
    /// Targets PODEM left unresolved, which went to the SAT miter.
    pub sat_fallbacks: u64,
    /// Targets the SAT miter found a test for.
    pub sat_detected: u64,
}

/// A stuck-at test generator for one [`Netlist`]: bounded PODEM, and the
/// SAT miter for what PODEM leaves unresolved.
pub struct Atpg<'a> {
    podem: Podem<'a>,
    sat_limits: sat::Limits,
    statistics: Statistics,
}

impl<'a> Atpg<'a> {
    /// Creates a generator for `netlist`, with neither method limited.
    pub fn new(netlist: &'a Netlist) -> Self {
        Self {
            podem: Podem::new(netlist),
            sat_limits: sat::Limits::none(),
            statistics: Statistics::default(),
        }
    }

    /// Sets the PODEM budget of each later [`generate`](Atpg::generate)
    /// call, in the units of [`podem::Limits`].
    pub fn podem_limits(mut self, limits: podem::Limits) -> Self {
        self.podem = self.podem.limits(limits);
        self
    }

    /// Sets the solver budget of each later [`generate`](Atpg::generate)
    /// call, in the units of [`sat::Limits`].
    pub fn sat_limits(mut self, limits: sat::Limits) -> Self {
        self.sat_limits = limits;
        self
    }

    /// Returns the netlist tests are generated for.
    pub fn netlist(&self) -> &'a Netlist {
        self.podem.netlist()
    }

    /// Returns the PODEM generator, whose counters are those of the most
    /// recent target.
    pub fn podem(&self) -> &Podem<'a> {
        &self.podem
    }

    /// Returns the counters accumulated so far.
    pub fn statistics(&self) -> Statistics {
        self.statistics
    }

    /// Generates a test for `fault`, or proves it redundant, or reports
    /// why neither was reached.
    ///
    /// Each call depends on nothing but the netlist, the fault and the two
    /// budgets.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the netlist's fault
    /// universe.
    pub fn generate(&mut self, fault: StuckAtFault) -> Outcome {
        match self.podem.generate(fault) {
            podem::Outcome::Detected(pattern) => Outcome::Detected(pattern),
            podem::Outcome::Unresolved(_) => {
                self.statistics.sat_fallbacks += 1;
                let outcome = self.decide(fault);
                if matches!(outcome, Outcome::Detected(_)) {
                    self.statistics.sat_detected += 1;
                }
                outcome
            }
        }
    }

    /// Decides `fault` with its miter under the solver budget.
    fn decide(&self, fault: StuckAtFault) -> Outcome {
        let miter = Miter::new(self.netlist(), fault);
        let mut solver = Solver::new(miter.cnf().clone()).limits(self.sat_limits);
        settle(self.netlist(), fault, &miter, solver.solve())
    }
}

/// Turns the solver's `answer` about the miter of `fault` into an outcome.
fn settle(netlist: &Netlist, fault: StuckAtFault, miter: &Miter, answer: sat::Outcome) -> Outcome {
    match answer {
        sat::Outcome::Sat(model) => confirm(netlist, fault, &miter.pattern(&model)),
        sat::Outcome::Unsat => Outcome::Redundant,
        sat::Outcome::Unknown(limit) => Outcome::Aborted(Aborted::ResourceLimit(limit)),
    }
}

/// Returns `pattern` as a detection of `fault` if a fresh simulator that
/// holds `fault` alone definitely detects it with that pattern. Any other
/// end withholds the verdict: a model that is not a test is an error, and
/// is never a detection or a proof.
fn confirm(netlist: &Netlist, fault: StuckAtFault, pattern: &Pattern) -> Outcome {
    let mut simulator = FaultSimulator::with_faults(netlist, [fault]);
    match simulator.simulate(std::slice::from_ref(pattern)) {
        Ok(_) if simulator.detected(fault) => Outcome::Detected(pattern.clone()),
        _ => Outcome::Aborted(Aborted::UnverifiedModel),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fault::{FaultSite, GateKind, NetlistBuilder};
    use crate::sat::Model;
    use crate::sim::Tri;

    const O: Tri = Tri::Zero;
    const I: Tri = Tri::One;
    const X: Tri = Tri::Unknown;

    /// `y = (a b) c`, observed. The inputs are `a`, `b` and `c`.
    fn and_chain() -> Netlist {
        let mut builder = NetlistBuilder::new();
        let a = builder.net("a");
        let b = builder.net("b");
        let c = builder.net("c");
        builder.add_primary_input(a);
        builder.add_primary_input(b);
        builder.add_primary_input(c);
        let n = builder.net("n");
        builder.add_gate(GateKind::And, n, &[a, b]);
        let y = builder.net("y");
        builder.add_gate(GateKind::And, y, &[n, c]);
        builder.add_primary_output(y);
        builder.build().expect("a valid netlist")
    }

    /// y of the and-chain stuck at 0, which shows only with a = b = c = 1.
    fn target(netlist: &Netlist) -> StuckAtFault {
        FaultSite::Stem(netlist.net_id("y").unwrap()).stuck_at(false)
    }

    #[test]
    fn a_model_the_simulator_does_not_confirm_is_withheld() {
        let netlist = and_chain();
        let fault = target(&netlist);
        let shows = Pattern::new([I, I, I]);
        assert_eq!(
            confirm(&netlist, fault, &shows),
            Outcome::Detected(shows.clone())
        );
        for values in [[I, I, X], [I, I, O], [X, X, X]] {
            assert_eq!(
                confirm(&netlist, fault, &Pattern::new(values)),
                Outcome::Aborted(Aborted::UnverifiedModel),
                "{values:?}"
            );
        }
        // A pattern of the wrong length is not confirmed either.
        assert_eq!(
            confirm(&netlist, fault, &Pattern::new([I, I])),
            Outcome::Aborted(Aborted::UnverifiedModel)
        );
    }

    #[test]
    fn each_solver_answer_becomes_the_outcome_it_proves() {
        let netlist = and_chain();
        let fault = target(&netlist);
        let miter = Miter::new(&netlist, fault);
        // A model that is not a test is never a detection or a proof,
        // whichever way it fails: every variable at 0 here.
        let zeros = Model::from_values(vec![false; miter.cnf().num_vars() as usize]);
        assert_eq!(
            settle(&netlist, fault, &miter, sat::Outcome::Sat(zeros)),
            Outcome::Aborted(Aborted::UnverifiedModel)
        );
        // The only test is a = b = c = 1.
        let ones = Model::from_values(vec![true; miter.cnf().num_vars() as usize]);
        assert_eq!(
            settle(&netlist, fault, &miter, sat::Outcome::Sat(ones)),
            Outcome::Detected(Pattern::new([I, I, I]))
        );
        assert_eq!(
            settle(&netlist, fault, &miter, sat::Outcome::Unsat),
            Outcome::Redundant
        );
        for limit in [
            ResourceLimit::Conflicts,
            ResourceLimit::Decisions,
            ResourceLimit::Propagations,
        ] {
            assert_eq!(
                settle(&netlist, fault, &miter, sat::Outcome::Unknown(limit)),
                Outcome::Aborted(Aborted::ResourceLimit(limit))
            );
        }
    }

    #[test]
    fn a_new_generator_has_counted_nothing() {
        let netlist = and_chain();
        let atpg = Atpg::new(&netlist);
        assert_eq!(atpg.statistics(), Statistics::default());
        assert_eq!(atpg.netlist(), &netlist);
        assert_eq!(atpg.podem().statistics(), podem::Statistics::default());
    }
}
