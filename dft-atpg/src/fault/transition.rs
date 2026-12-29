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
//! # Equivalence classes
//!
//! A test detects a transition fault when frame 1 leaves its site at a
//! definite value, the value the delayed edge starts from, and frame 2
//! detects the site stuck at that value. Two faults therefore have the
//! same tests when they ask frame 1 for the same value and give frame 2
//! the same faulty response. Three structural rules make two faults do
//! exactly that:
//!
//! * A stem with exactly one sink and the pin of that sink, at the same
//!   edge: everything that reads the one reads the other.
//! * The input pin and the output of BUF, at the same edge: the input
//!   held at a value holds the output at it.
//! * The input pin and the output of NOT, at opposite edges: the input
//!   held at 0 holds the output at 1, so the input slow to rise is the
//!   output slow to fall, and the other way round.
//!
//! None of the three looks at how frame 1 is made, so a class holds under
//! launch on capture and under launch on shift alike.
//! [`CollapsedTransitionFaults`] applies them, and only them, to
//! [`transition_faults`].
//!
//! Nothing else carries over from [`CollapsedFaults`], whose rules are
//! about faults that hold a site at a value in every frame. Its AND rule
//! is the tempting one. Take `y = a b`. The input `a` stuck at 0 is
//! detected exactly when `y` stuck at 0 is, by `a = b = 1`; the transition
//! fault to compare with is the one that holds `a` at 0, `a` slow to
//! *rise*. That fault needs `a` at 0 in frame 1 and at 1 in frame 2 with
//! `b` at 1 in frame 2, while `y` slow to rise needs only `y` at 0 in
//! frame 1 and at 1 in frame 2, which `b` rising with `a` constant at 1
//! brings about as well. Every test of the input fault is a test of the
//! output fault and not the other way round: its detection set is a
//! proper part of the output's, not equal to it. The dominance that the
//! stuck-at collapse builds on that inclusion is left out here too. A
//! class is an equality, so a test, a proof or an abort for the
//! representative of a class is one for every member, and no verdict is
//! ever inferred for a fault whose tests differ.
//!
//! ```
//! use dft_atpg::fault::{
//!     CollapsedTransitionFaults, FaultSite, GateKind, NetlistBuilder, Transition, TransitionFault,
//! };
//!
//! // q -> n = NOT q -> d = NOT n, captured by the cell that drives q.
//! let mut builder = NetlistBuilder::new();
//! let (q, n, d) = (builder.net("q"), builder.net("n"), builder.net("d"));
//! builder.add_gate(GateKind::Not, n, &[q]);
//! builder.add_gate(GateKind::Not, d, &[n]);
//! builder.add_scan_cell(q, d);
//! let netlist = builder.build()?;
//!
//! // Six sites, twelve faults, and every site on the chain: two classes.
//! let faults = CollapsedTransitionFaults::new(&netlist);
//! assert_eq!((faults.raw_count(), faults.collapsed_count()), (12, 2));
//!
//! // Two inverters: a rise held back at q is a fall held back at n and a
//! // rise held back at d. Each class has six members and takes as its
//! // representative the member farthest downstream, the cell's data input.
//! let slow = |name, transition| TransitionFault {
//!     site: FaultSite::Stem(netlist.net_id(name).unwrap()),
//!     transition,
//! };
//! let data = |transition| TransitionFault {
//!     site: FaultSite::Pin(netlist.pseudo_primary_outputs()[0]),
//!     transition,
//! };
//! for member in [
//!     slow("q", Transition::SlowToRise),
//!     slow("n", Transition::SlowToFall),
//!     slow("d", Transition::SlowToRise),
//! ] {
//!     assert_eq!(faults.mapping(member).representative, data(Transition::SlowToRise));
//! }
//! assert_eq!(
//!     faults.mapping(slow("q", Transition::SlowToFall)).representative,
//!     data(Transition::SlowToFall)
//! );
//! assert_eq!(
//!     faults.representatives(),
//!     [data(Transition::SlowToRise), data(Transition::SlowToFall)]
//! );
//! # Ok::<(), dft_atpg::fault::NetlistError>(())
//! ```

use super::collapse::FaultSites;
use super::{FaultSite, GateKind, Netlist, StuckAtFault};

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

impl Transition {
    /// Returns the other edge.
    pub const fn opposite(self) -> Self {
        match self {
            Transition::SlowToRise => Transition::SlowToFall,
            Transition::SlowToFall => Transition::SlowToRise,
        }
    }

    /// Returns `"slow_to_rise"` or `"slow_to_fall"`.
    pub const fn name(self) -> &'static str {
        match self {
            Transition::SlowToRise => "slow_to_rise",
            Transition::SlowToFall => "slow_to_fall",
        }
    }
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

    /// Returns the fault's position among the
    /// [`mappings`](CollapsedTransitionFaults::mappings) of a netlist
    /// with `num_nets` nets: stems before pins, by increasing site, slow
    /// to rise before slow to fall.
    pub(crate) fn index(self, num_nets: usize) -> usize {
        let site = match self.site {
            FaultSite::Stem(net) => net.index(),
            FaultSite::Pin(pin) => num_nets + pin.index(),
        };
        site * 2 + usize::from(self.transition == Transition::SlowToFall)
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
/// then slow to fall on every net stem, then on every sink pin, that is
/// not inside a library cell expansion, by increasing identity. A fault
/// and the stuck-at fault at the same position of
/// [`CollapsedFaults::mappings`](super::CollapsedFaults::mappings) share a
/// site, and the transition holds the value that fault is stuck at.
/// [`CollapsedTransitionFaults`] groups these faults into classes.
pub fn transition_faults(netlist: &Netlist) -> impl Iterator<Item = TransitionFault> + '_ {
    netlist
        .fault_sites()
        .flat_map(|site| [site.slow_to_rise(), site.slow_to_fall()])
}

/// What a structural rule says about one raw transition fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TransitionFaultMapping {
    /// The fault.
    pub fault: TransitionFault,
    /// The member of its equivalence class that stands for every member
    /// and is the class's target: the one farthest downstream. It maps to
    /// itself.
    pub representative: TransitionFault,
}

/// A deterministic raw transition fault universe and its structural
/// equivalence classes.
///
/// The three structural rules behind it are equalities, so every fault of
/// a class has the tests of its representative: a detected representative
/// is a detected class, and so is a proved or aborted one. Each class
/// takes as its representative the member a wire or gate rule points to
/// last, the site farthest downstream.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CollapsedTransitionFaults {
    sites: FaultSites,
    mappings: Vec<TransitionFaultMapping>,
    representatives: Vec<TransitionFault>,
}

impl CollapsedTransitionFaults {
    /// Groups both edges on every driven net (including constants, scan
    /// outputs and dangling nets) and every sink pin of `graph` into
    /// classes, except the nets and pins inside a library cell expansion.
    /// Tied gate input positions, primary outputs, scan data inputs and
    /// library cell input pins each have their own pin. The rules run over
    /// the whole graph, so a class reaches through a cell; it is then kept
    /// for the fault sites of the design, and the member farthest
    /// downstream that is a fault site represents it.
    pub fn new(graph: &Netlist) -> Self {
        let sites = FaultSites::of(graph);
        let num_nets = graph.num_nets();
        let mut full: Vec<_> = graph
            .nets()
            .map(FaultSite::Stem)
            .chain(graph.pins().map(FaultSite::Pin))
            .flat_map(|site| [site.slow_to_rise(), site.slow_to_fall()])
            .map(|fault| TransitionFaultMapping {
                fault,
                representative: fault,
            })
            .collect();
        collapse_equivalences(graph, num_nets, &mut full);
        // Rows exist for every net and pin; drop those that are not sites.
        let mappings = if graph.has_expansion() {
            project(graph, &sites, num_nets, &full)
        } else {
            full
        };
        let representatives = mappings
            .iter()
            .filter(|m| m.fault == m.representative)
            .map(|m| m.fault)
            .collect();
        Self {
            sites,
            mappings,
            representatives,
        }
    }

    /// One row per raw fault, in the order of [`transition_faults`].
    pub fn mappings(&self) -> &[TransitionFaultMapping] {
        &self.mappings
    }

    /// Looks up a fault of the same graph. As with the netlist's own ID
    /// lookups, an out-of-range identity panics, and so does a site
    /// inside a library cell expansion.
    pub fn mapping(&self, fault: TransitionFault) -> &TransitionFaultMapping {
        &self.mappings[self.sites.transition_row(fault)]
    }

    /// The position of `fault` among [`mappings`](Self::mappings).
    pub(crate) fn row(&self, fault: TransitionFault) -> usize {
        self.sites.transition_row(fault)
    }

    /// Retained targets in raw fault order.
    pub fn representatives(&self) -> &[TransitionFault] {
        &self.representatives
    }

    /// Total number of faults before structural collapse.
    pub fn raw_count(&self) -> usize {
        self.mappings.len()
    }

    /// Number of equivalence classes, which is the number of retained
    /// representatives.
    pub fn collapsed_count(&self) -> usize {
        self.representatives.len()
    }

    /// Fraction of raw faults retained (collapsed / raw), or 0.0 if empty.
    pub fn retention_ratio(&self) -> f64 {
        if self.raw_count() == 0 {
            0.0
        } else {
            self.collapsed_count() as f64 / self.raw_count() as f64
        }
    }
}

/// Keeps of the full collapse `full` what the fault sites of `graph`
/// hold, over `num_nets` nets.
///
/// The three rules give equalities only, so every member of a class has
/// the tests of its representative. A fault site whose representative is
/// internal takes instead, of the fault sites whose representative is the
/// same, which are in that class, the one farthest downstream by the
/// level of its net, and the last in raw order among those at the same
/// level, or itself when there is none.
fn project(
    graph: &Netlist,
    sites: &FaultSites,
    num_nets: usize,
    full: &[TransitionFaultMapping],
) -> Vec<TransitionFaultMapping> {
    let level = |site: FaultSite| {
        graph.net_level(match site {
            FaultSite::Stem(net) => net,
            FaultSite::Pin(pin) => graph.pin(pin).net,
        })
    };
    let mut stands = vec![(usize::MAX, 0u32); full.len()];
    for (index, mapping) in full.iter().enumerate() {
        if sites.slot(mapping.fault.site).is_some() {
            let representative = mapping.representative.index(num_nets);
            let at = level(mapping.fault.site);
            if at >= stands[representative].1 {
                stands[representative] = (index, at);
            }
        }
    }
    full.iter()
        .enumerate()
        .filter(|(_, mapping)| sites.slot(mapping.fault.site).is_some())
        .map(|(index, mapping)| {
            let representative = mapping.representative.index(num_nets);
            let representative = if sites.slot(full[representative].fault.site).is_some() {
                representative
            } else {
                let through = stands[representative].0;
                if through == usize::MAX {
                    index
                } else {
                    through
                }
            };
            TransitionFaultMapping {
                fault: mapping.fault,
                representative: full[representative].fault,
            }
        })
        .collect()
}

/// Returns the fault that delays `transition` at `site`.
fn fault_at(site: FaultSite, transition: Transition) -> TransitionFault {
    TransitionFault { site, transition }
}

/// Joins the faults the three rules make equivalent, in place.
fn collapse_equivalences(
    graph: &Netlist,
    num_nets: usize,
    mappings: &mut [TransitionFaultMapping],
) {
    let edges = [Transition::SlowToRise, Transition::SlowToFall];
    // The output of a gate is seen at its only sink pin, when it has
    // exactly one, and otherwise at its stem. In reverse gate order the
    // representative of that site is already final, so a chain of buffers
    // and inverters takes the member farthest downstream in one pass.
    for &id in graph.topological_order().iter().rev() {
        let gate = graph.gate(id);
        let inverted = match gate.kind() {
            GateKind::Buf => false,
            GateKind::Not => true,
            _ => continue,
        };
        let output = match graph.fanout(gate.output()) {
            &[pin] => FaultSite::Pin(pin),
            _ => FaultSite::Stem(gate.output()),
        };
        for transition in edges {
            let at_output = fault_at(
                output,
                if inverted {
                    transition.opposite()
                } else {
                    transition
                },
            );
            let class = mappings[at_output.index(num_nets)].representative;
            for pin in gate.input_pins() {
                mappings[fault_at(FaultSite::Pin(pin), transition).index(num_nets)]
                    .representative = class;
            }
        }
    }
    for net in graph.nets() {
        if let &[pin] = graph.fanout(net) {
            for transition in edges {
                let stem = fault_at(FaultSite::Stem(net), transition);
                let branch = fault_at(FaultSite::Pin(pin), transition);
                mappings[stem.index(num_nets)].representative =
                    mappings[branch.index(num_nets)].representative;
            }
        }
    }
}

#[cfg(test)]
mod tests;
