//! The transition fault: a site that is slow to change.
//!
//! A transition fault delays one edge of a signal. *Slow to rise* holds
//! the site at 0 for one capture after it should have gone to 1, and
//! *slow to fall* holds it at 1 for one capture after it should have gone
//! to 0. The model is due to E. P. Hsieh, R. A. Rasmussen and L. J.
//! Rosenthal, "Delay test generation", Proceedings of the 14th Design
//! Automation Conference, 1977. Provenance: original construction from
//! first principles.
//!
//! A transition fault sits where a [`StuckAtFault`] does: a
//! [`Stem`](FaultSite::Stem) is seen by every reader of its net and a
//! [`Pin`](FaultSite::Pin) by the one read made there. It differs in that
//! nothing is forced until the site should change, so one frame of the
//! logic cannot see it. While the delayed edge is being missed the site
//! behaves as a stuck-at fault at the value the edge starts from, and
//! [`TransitionFault::stuck_at`] names that fault. Launch-on-capture
//! simulation of the two frames is
//! [`TransitionSimulator`](crate::sim::TransitionSimulator).
//!
//! No structural collapsing is applied. The rules of
//! [`CollapsedFaults`](super::CollapsedFaults) are equalities and
//! dominances between the detection sets of faults that
//! hold a site at a value in every frame, and a transition fault's
//! detection set also depends on the value its site held one frame
//! earlier. Take a two-input AND gate `y = a b`. Its input `a` stuck at 0
//! is detected exactly when `y` stuck at 0 is, by `a = b = 1`. The input
//! `a` slow to fall needs `a` at 1 in frame 1 and at 0 in frame 2 with
//! `b` at 1; `y` slow to fall needs only `y` at 1 in frame 1 and at 0 in
//! frame 2, which `b` falling brings about as well. That equality does
//! not carry over, so the uncollapsed [`transition_faults`] is the
//! universe.

use super::{FaultSite, Netlist, StuckAtFault};

/// Which edge a [`TransitionFault`] delays.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Transition {
    /// The site is slow to rise: a change from 0 to 1 arrives one capture
    /// late.
    SlowToRise,
    /// The site is slow to fall: a change from 1 to 0 arrives one capture
    /// late.
    SlowToFall,
}

/// A signal that is slow to change at one site of the combinational graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TransitionFault {
    /// The stem or sink pin whose edge is delayed.
    pub site: FaultSite,
    /// The edge that is delayed.
    pub transition: Transition,
}

impl TransitionFault {
    /// Returns the stuck-at fault the transition amounts to while the
    /// delayed edge is being missed: the site held at 0 when it is slow to
    /// rise and at 1 when it is slow to fall.
    pub const fn stuck_at(self) -> StuckAtFault {
        StuckAtFault {
            site: self.site,
            stuck_at: matches!(self.transition, Transition::SlowToFall),
        }
    }
}

impl FaultSite {
    /// Returns the transition fault that delays a rise at this site.
    pub const fn slow_to_rise(self) -> TransitionFault {
        TransitionFault {
            site: self,
            transition: Transition::SlowToRise,
        }
    }

    /// Returns the transition fault that delays a fall at this site.
    pub const fn slow_to_fall(self) -> TransitionFault {
        TransitionFault {
            site: self,
            transition: Transition::SlowToFall,
        }
    }
}

/// Returns every transition fault of `netlist`, uncollapsed: slow to rise
/// then slow to fall on every net stem, then on every sink pin, by
/// increasing identity. A fault and the stuck-at fault at the same
/// position of
/// [`CollapsedFaults::mappings`](super::CollapsedFaults::mappings) share a
/// site, and the transition holds the value that fault is stuck at.
pub fn transition_faults(netlist: &Netlist) -> impl Iterator<Item = TransitionFault> + '_ {
    netlist
        .nets()
        .map(FaultSite::Stem)
        .chain(netlist.pins().map(FaultSite::Pin))
        .flat_map(|site| [site.slow_to_rise(), site.slow_to_fall()])
}

#[cfg(test)]
mod tests {
    use super::super::NetId;
    use super::*;

    #[test]
    fn a_transition_holds_the_value_its_stuck_at_fault_forces() {
        let site = FaultSite::Stem(NetId(3));
        assert_eq!(
            site.slow_to_rise().stuck_at(),
            StuckAtFault {
                site,
                stuck_at: false
            }
        );
        assert_eq!(
            site.slow_to_fall().stuck_at(),
            StuckAtFault {
                site,
                stuck_at: true
            }
        );
    }
}
