//! Structural collapse derived from the binary single-stuck-at definition.
//! A pattern detects a fault when forcing its site to a constant changes an
//! observed output. Write D(f) for the set of such patterns. Two faults with
//! identical faulty responses have equal detection sets. A representative r
//! can cover a fault f when D(r) is a subset of D(f).
//!
//! * A stem with exactly one sink and that sink pin affect the same reads.
//! * For BUF and NOT, forcing the input forces the output to the buffered
//!   or complemented value, respectively.
//! * For AND and OR, forcing any pin to the controlling value forces the
//!   output to that value. NAND and NOR complement the forced output.
//!   Forcing a pin to the other value can change the output only if every
//!   other input is noncontrolling. Whenever that pin fault is detected,
//!   forcing the output to the resulting value gives the same response.
//!   Thus a noncontrolling input-pin fault can represent the output fault.
//! * All gate rules act on individual pins. They hold even with tied inputs
//!   or reconvergent fanout because the pin changes only its own read.
//!   XOR, XNOR, MUX and constant gates use only the single-sink wire rule.
//!
//! A library cell instance is expanded into gates
//! ([`NetlistBuilder::add_cell_input`](super::NetlistBuilder::add_cell_input))
//! whose nets and pins are internal. The rules above run over the whole
//! graph, so an equality or a dominance reaches *through* a cell: the
//! input pin `u1/A` of an inverter equals the stem of its output at the
//! other value, as the pins of a primitive inverter do. What the rules
//! find is then kept for the fault sites of the design alone: an internal
//! site is never a class member or a representative, and the member that
//! stands for a class is the fault site of the class farthest downstream,
//! by the level of its net, and the last in raw order among those at the
//! same level.

use super::{GateKind, NetId, Netlist, PinId, Transition, TransitionFault};

/// A single injection point in the netlist that issued the ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FaultSite {
    /// All reads of a driven net, including primary and scan observations.
    Stem(NetId),
    /// One gate input, primary output, scan data input or input pin of a
    /// library cell instance.
    Pin(PinId),
}

impl FaultSite {
    /// Forces this site to zero (`false`) or one (`true`).
    pub fn stuck_at(self, stuck_at: bool) -> StuckAtFault {
        StuckAtFault {
            site: self,
            stuck_at,
        }
    }
}

/// A persistent binary value at one site of the combinational graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct StuckAtFault {
    /// The stem or sink pin being forced.
    pub site: FaultSite,
    /// The forced value, zero for SA0 and one for SA1.
    pub stuck_at: bool,
}

impl StuckAtFault {
    fn index(self, num_nets: usize) -> usize {
        let site = match self.site {
            FaultSite::Stem(net) => net.index(),
            FaultSite::Pin(pin) => num_nets + pin.index(),
        };
        site * 2 + usize::from(self.stuck_at)
    }
}

/// Structural conclusions for one raw fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaultMapping {
    /// The injected fault.
    pub fault: StuckAtFault,
    /// Canonical member of its structural equivalence class. An established
    /// redundancy proof applies to every member of this class.
    pub equivalence_class: StuckAtFault,
    /// Final retained target. When it differs from `equivalence_class`,
    /// only an *observed detection* of this target establishes coverage of
    /// this row. An undetected or proven redundant target gives no evidence
    /// of redundancy for a directionally covered class.
    pub representative: StuckAtFault,
}

/// Counts for a set of observed representative detections.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaultCoverage {
    /// Measured detections out of [`CollapsedFaults::collapsed_count`].
    pub detected_representatives: usize,
    /// Lower bound on raw detections out of [`CollapsedFaults::raw_count`],
    /// including the detected representatives themselves.
    pub inferred_raw_detections: usize,
}

/// A deterministic raw universe and its structurally retained targets.
///
/// Wire and gate equalities choose the farthest downstream equivalent site.
/// BUF and NOT carry both polarities across the gate. AND, OR, NAND and
/// NOR carry the controlling polarity and can represent the opposite output
/// fault by the first noncontrolling input-pin fault (pin at position zero
/// stuck at the noncontrolling value). When several gates cover one class,
/// the first in topological order supplies its representative. XOR, XNOR,
/// MUX and constants participate only in single-sink wire equivalences.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CollapsedFaults {
    sites: FaultSites,
    mappings: Vec<FaultMapping>,
    representatives: Vec<StuckAtFault>,
}

impl CollapsedFaults {
    /// Enumerates both polarities on every driven net (including constants,
    /// scan outputs and dangling nets) and every sink pin, except the nets
    /// and pins inside a library cell expansion, which are not faults of
    /// the design. Tied gate input positions, primary outputs, scan data
    /// inputs and library cell input pins each have their own pin.
    pub fn new(graph: &Netlist) -> Self {
        let sites = FaultSites::of(graph);
        let num_nets = graph.num_nets();
        let every = graph
            .nets()
            .map(FaultSite::Stem)
            .chain(graph.pins().map(FaultSite::Pin));
        let mut full: Vec<_> = every
            .flat_map(|site| {
                [false, true].map(|value| {
                    let fault = site.stuck_at(value);
                    FaultMapping {
                        fault,
                        equivalence_class: fault,
                        representative: fault,
                    }
                })
            })
            .collect();

        collapse_equivalences(graph, &mut full);
        collapse_dominance(graph, &mut full);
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

    /// One row per raw fault, stems before pins, by increasing site
    /// identity among the fault sites, SA0 before SA1. The length is
    /// twice the sum of the fault net and fault pin counts.
    pub fn mappings(&self) -> &[FaultMapping] {
        &self.mappings
    }

    /// Looks up a fault of the same graph. As with the netlist's own ID
    /// lookups, an out-of-range identity panics, and so does a site
    /// inside a library cell expansion.
    pub fn mapping(&self, fault: StuckAtFault) -> &FaultMapping {
        &self.mappings[self.sites.row(fault)]
    }

    /// Retained targets in raw fault order.
    pub fn representatives(&self) -> &[StuckAtFault] {
        &self.representatives
    }

    /// Total number of faults before structural collapse.
    pub fn raw_count(&self) -> usize {
        self.mappings.len()
    }

    /// Number of selected representatives.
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

    /// Summarizes a fixed set of measured detections. Supply a membership
    /// test over the detected representatives. Each covered raw fault is
    /// counted once, including through transitive dominance.
    pub fn coverage(&self, detected: impl Fn(StuckAtFault) -> bool) -> FaultCoverage {
        FaultCoverage {
            detected_representatives: self
                .representatives
                .iter()
                .filter(|&&f| detected(f))
                .count(),
            inferred_raw_detections: self
                .mappings
                .iter()
                .filter(|m| detected(m.representative))
                .count(),
        }
    }
}

fn collapse_equivalences(graph: &Netlist, mappings: &mut [FaultMapping]) {
    let num_nets = graph.num_nets();
    // Each wire or gate equality points downstream to at most one fault.
    // In reverse gate order the farthest downstream member is already
    // known, even if independent branches converge into the same class.
    for &id in graph.topological_order().iter().rev() {
        let gate = graph.gate(id);
        let output = match graph.fanout(gate.output()) {
            &[pin] => FaultSite::Pin(pin),
            _ => FaultSite::Stem(gate.output()),
        };
        let mut equate_inputs = |input_value, output_value| {
            let class = mappings[output.stuck_at(output_value).index(num_nets)].equivalence_class;
            for pin in gate.input_pins() {
                mappings[FaultSite::Pin(pin).stuck_at(input_value).index(num_nets)]
                    .equivalence_class = class;
            }
        };
        match gate.kind() {
            GateKind::Buf | GateKind::Not => {
                let inverted = gate.kind() == GateKind::Not;
                equate_inputs(false, inverted);
                equate_inputs(true, !inverted);
            }
            kind => {
                if let Some((input, output)) = controlling_values(kind) {
                    equate_inputs(input, output);
                }
            }
        }
    }
    for net in graph.nets() {
        if let &[pin] = graph.fanout(net) {
            for value in [false, true] {
                let stem = FaultSite::Stem(net).stuck_at(value);
                let branch = FaultSite::Pin(pin).stuck_at(value);
                mappings[stem.index(num_nets)].equivalence_class =
                    mappings[branch.index(num_nets)].equivalence_class;
            }
        }
    }
}

fn collapse_dominance(graph: &Netlist, mappings: &mut [FaultMapping]) {
    let num_nets = graph.num_nets();
    // A noncontrolling pin is the downstream end of its equality class.
    // Every gate whose output belongs to that class precedes this pin's
    // gate. In forward order its representative is therefore final. If
    // several rules cover one class, keep the first gate and input pin.
    for &id in graph.topological_order() {
        let gate = graph.gate(id);
        if let Some((input, output)) = controlling_values(gate.kind()) {
            let fault = FaultSite::Stem(gate.output()).stuck_at(!output);
            let class = mappings[fault.index(num_nets)].equivalence_class;
            let row = class.index(num_nets);
            if mappings[row].representative == class {
                let first = FaultSite::Pin(gate.input_pin(0)).stuck_at(!input);
                mappings[row].representative = mappings[first.index(num_nets)].representative;
            }
        }
    }
    for i in 0..mappings.len() {
        let class = mappings[i].equivalence_class;
        mappings[i].representative = mappings[class.index(num_nets)].representative;
    }
}

/// (Controlling input value, forced output value) for each unate reduction.
fn controlling_values(kind: GateKind) -> Option<(bool, bool)> {
    match kind {
        GateKind::And => Some((false, false)),
        GateKind::Nand => Some((false, true)),
        GateKind::Or => Some((true, true)),
        GateKind::Nor => Some((true, false)),
        _ => None,
    }
}

/// Where the fault sites of one netlist sit in its raw fault universe.
///
/// The universe holds the sites that are not inside a library cell
/// expansion, stems before pins and in identity order, and each has a
/// slot. The slot of a stem is below [`num_nets`](Self::num_nets); the
/// slot of a pin is `num_nets` or above. An internal site has none.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct FaultSites {
    nets: Vec<u32>,
    pins: Vec<u32>,
    num_nets: usize,
    num_pins: usize,
}

impl FaultSites {
    /// The sites of `graph`.
    pub(crate) fn of(graph: &Netlist) -> Self {
        let (mut nets, mut pins) = (
            vec![u32::MAX; graph.num_nets()],
            vec![u32::MAX; graph.num_pins()],
        );
        let num_nets = Self::slots(
            &mut nets,
            graph.nets().map(|net| graph.is_internal_net(net)),
        );
        let num_pins = Self::slots(
            &mut pins,
            graph.pins().map(|pin| graph.is_internal_pin(pin)),
        );
        Self {
            nets,
            pins,
            num_nets,
            num_pins,
        }
    }

    /// Numbers the entries of `slots` whose flag in `internal` is clear,
    /// in order, and returns how many there are.
    fn slots(slots: &mut [u32], internal: impl ExactSizeIterator<Item = bool>) -> usize {
        let mut count = 0usize;
        for (slot, internal) in slots.iter_mut().zip(internal) {
            if !internal {
                *slot = count as u32;
                count += 1;
            }
        }
        count
    }

    /// The slot of `site`, or `None` for an identity out of range or a
    /// site inside a library cell expansion: neither is in the universe.
    pub(crate) fn slot(&self, site: FaultSite) -> Option<usize> {
        let (slots, index, offset) = match site {
            FaultSite::Stem(net) => (&self.nets, net.index(), 0),
            FaultSite::Pin(pin) => (&self.pins, pin.index(), self.num_nets),
        };
        let slot = *slots.get(index)?;
        (slot != u32::MAX).then(|| slot as usize + offset)
    }

    /// The position of `fault` among the rows of the universe.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the universe.
    pub(crate) fn row(&self, fault: StuckAtFault) -> usize {
        self.slot(fault.site)
            .expect("site outside the fault universe")
            * 2
            + usize::from(fault.stuck_at)
    }

    /// [`row`](Self::row) of a transition fault.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the universe.
    pub(crate) fn transition_row(&self, fault: TransitionFault) -> usize {
        self.slot(fault.site)
            .expect("site outside the fault universe")
            * 2
            + usize::from(fault.transition == Transition::SlowToFall)
    }

    /// The number of rows: two per site.
    pub(crate) fn len(&self) -> usize {
        2 * (self.num_nets + self.num_pins)
    }
}

/// Keeps of the full collapse `full` what the fault sites of `graph`
/// hold, over `num_nets` nets.
///
/// A class keeps as the member its sites are equal to the fault site
/// of the class farthest downstream, by the level of its net, and the
/// last in raw order among those at the same level. A fault site keeps
/// the representative the rules gave it when that is a fault site;
/// otherwise it takes the fault site that stands for the representative's
/// class, which has the same tests. When that class has none, it takes the
/// fault site that stands for its own class, so that equivalent sites still
/// share one target.
fn project(
    graph: &Netlist,
    sites: &FaultSites,
    num_nets: usize,
    full: &[FaultMapping],
) -> Vec<FaultMapping> {
    let is_site = |index: usize| sites.slot(full[index].fault.site).is_some();
    let level = |site: FaultSite| {
        graph.net_level(match site {
            FaultSite::Stem(net) => net,
            FaultSite::Pin(pin) => graph.pin(pin).net,
        })
    };
    let mut stands = vec![(usize::MAX, 0u32); full.len()];
    for (index, mapping) in full.iter().enumerate() {
        if sites.slot(mapping.fault.site).is_some() {
            let class = mapping.equivalence_class.index(num_nets);
            let at = level(mapping.fault.site);
            if at >= stands[class].1 {
                stands[class] = (index, at);
            }
        }
    }
    let mut mappings = Vec::with_capacity(sites.len());
    for mapping in full {
        if sites.slot(mapping.fault.site).is_none() {
            continue;
        }
        let class = mapping.equivalence_class.index(num_nets);
        let mut representative = mapping.representative.index(num_nets);
        if !is_site(representative) {
            let through = stands[full[representative].equivalence_class.index(num_nets)].0;
            representative = if through == usize::MAX {
                stands[class].0
            } else {
                through
            };
        }
        mappings.push(FaultMapping {
            fault: mapping.fault,
            equivalence_class: full[stands[class].0].fault,
            representative: full[representative].fault,
        });
    }
    mappings
}

#[cfg(test)]
mod tests;
