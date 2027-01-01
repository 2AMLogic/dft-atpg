//! Bit-parallel three-valued fault simulation of a [`Netlist`].
//!
//! A [`FaultSimulator`] holds a netlist and a worklist of faults, by
//! default the representatives [`CollapsedFaults`] retains. Each call to
//! [`simulate`](FaultSimulator::simulate) takes any number of
//! [`Pattern`]s, in input order, and runs them 64 at a time: one
//! [`Logic`] word per net carries that net's value on all 64 patterns of a
//! batch at once. The lanes beyond a partial batch stay X from the inputs
//! to the outputs, so they never detect a fault.
//!
//! A batch is simulated fault by fault. The good circuit is evaluated once
//! in the netlist's topological order. For each fault the good values are
//! copied, the fault is injected, and the gates after the fault are walked
//! in topological order, re-evaluating only the gates whose inputs differ
//! from the good circuit: the downstream cone. A
//! [`Stem`](FaultSite::Stem) fault overwrites the value read by every pin
//! of its net. A [`Pin`](FaultSite::Pin) fault overwrites the single read
//! made at that gate input or observation pin.
//!
//! A pattern *definitely detects* a fault when some primary or
//! pseudo-primary output holds opposite known values in the good and the
//! faulty circuit. A comparison against X is never a detection. After each
//! batch the simulator records the first detecting pattern of every fault
//! the batch detected, in pattern order, and drops those faults from its
//! worklist, so a later pattern cannot count the same fault again.
//!
//! A batch report says which patterns detect a fault, folding every
//! observation pin into one lane mask.
//! [`detection_points`](FaultSimulator::detection_points) says which pins
//! do: one lane word per observation pin, for the batch simulated last
//! and for any fault of the netlist, whether or not it is in the worklist.
//!
//! A transition fault is slow to change, so one frame cannot see it.
//! [`TransitionSimulator`] runs two frames of the same simulator on a
//! netlist with scan cells, launch on capture: each pattern is the first
//! frame, the state it captures drives the second, and a transition fault
//! is detected when the first frame leaves its site at the value the
//! delayed edge starts from and the second frame detects the stuck-at
//! fault of that value there. [`LaunchOnShiftSimulator`] applies the same
//! rule to the two frames of launch on shift: the scan state one shift
//! before the load is complete, then the loaded state. Both tell where a
//! fault shows, at every observation pin and for any fault of the netlist:
//! [`detection_points`](TransitionSimulator::detection_points).
//!
//! [`simulate_bridges`] finds the first supplied pattern that detects
//! each two-net short under wired-AND, wired-OR and both dominant models.
//!
//! ```
//! use dft_atpg::fault::{FaultSite, GateKind, NetlistBuilder};
//! use dft_atpg::sim::{FaultSimulator, Pattern, Tri};
//!
//! let mut builder = NetlistBuilder::new();
//! let (a, y) = (builder.net("a"), builder.net("y"));
//! builder.add_primary_input(a);
//! builder.add_gate(GateKind::Not, y, &[a]);
//! builder.add_primary_output(y);
//! let netlist = builder.build()?;
//!
//! // Every fault of the inverter collapses onto its output pin.
//! let sa0 = FaultSite::Pin(netlist.primary_outputs()[0]).stuck_at(false);
//! let sa1 = FaultSite::Pin(netlist.primary_outputs()[0]).stuck_at(true);
//!
//! let mut simulator = FaultSimulator::new(&netlist);
//! let reports = simulator.simulate(&[Pattern::new([Tri::Zero]), Pattern::new([Tri::One])])?;
//!
//! assert_eq!(reports.len(), 1);
//! assert_eq!(reports[0].good_outputs[0].lane(0), Tri::One);
//! assert_eq!(reports[0].good_outputs[0].lane(1), Tri::Zero);
//! assert_eq!(reports[0].detections[0].lanes, 1 << 0);
//! assert_eq!(reports[0].detections[1].lanes, 1 << 1);
//! let detected: Vec<_> = simulator.detections().iter().map(|d| (d.fault, d.pattern)).collect();
//! assert_eq!(detected, [(sa0, 0), (sa1, 1)]);
//! assert!(simulator.undetected().is_empty());
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

mod bridge;
mod logic;
mod shift;
#[cfg(test)]
mod tests;
mod transition;

use std::collections::HashSet;
use std::fmt;

use crate::fault::{CollapsedFaults, FaultSite, GateId, NetId, Netlist, PinId, StuckAtFault};
pub(crate) use bridge::{bridge_trials, BridgeSimulator};
pub use bridge::{simulate_bridges, BridgeModel, BridgeOutcome, BridgeReport, BridgeTrial};
pub(crate) use logic::evaluate;
pub use logic::{Logic, Tri};
pub(crate) use shift::{check_tests, sources, Source};
pub use shift::{
    LaunchOnShiftBatchReport, LaunchOnShiftError, LaunchOnShiftSimulator, ShiftPattern,
};
pub use transition::{
    LaunchScheme, TransitionBatchReport, TransitionDetection, TransitionFaultLanes,
    TransitionSimulator,
};

/// One test pattern: the value of every combinational input of a
/// [`Netlist`], in the order of [`Netlist::combinational_inputs`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pattern(Vec<Tri>);

impl Pattern {
    /// Creates a pattern from its input values, in input order. The
    /// simulator checks the count when the pattern is simulated.
    pub fn new(values: impl Into<Vec<Tri>>) -> Self {
        Self(values.into())
    }

    /// Returns the input values, in input order.
    pub fn values(&self) -> &[Tri] {
        &self.0
    }
}

/// Why a simulator could not simulate a call's patterns or faults.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SimulationError {
    /// A bridge needs two distinct nets of the supplied netlist, neither
    /// of them inside a library cell expansion.
    InvalidBridgePair {
        /// Index in the caller's pair list.
        pair: usize,
        /// First endpoint as supplied.
        a: NetId,
        /// Second endpoint as supplied.
        b: NetId,
    },
    /// A pattern does not have one value per combinational input. Nothing
    /// of the call was simulated.
    PatternLength {
        /// The offending pattern's index in the call.
        pattern: usize,
        /// The number of combinational inputs of the netlist.
        expected: usize,
        /// The number of input values the pattern holds.
        found: usize,
    },
    /// A [`ShiftPattern`] gives pushed-out bits, but not one per scan
    /// chain. Nothing of the call was simulated.
    PushedOutLength {
        /// The offending pattern's index in the call.
        pattern: usize,
        /// The number of scan chains.
        expected: usize,
        /// The number of pushed-out bits the pattern holds.
        found: usize,
    },
}

impl fmt::Display for SimulationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SimulationError::InvalidBridgePair { pair, a, b } => write!(
                f,
                "bridge pair {pair} ({}, {}) needs two distinct nets in the netlist",
                a.index(),
                b.index()
            ),
            SimulationError::PatternLength {
                pattern,
                expected,
                found,
            } => write!(
                f,
                "pattern {pattern} has {found} input values, but the netlist has {expected} combinational inputs"
            ),
            SimulationError::PushedOutLength {
                pattern,
                expected,
                found,
            } => write!(
                f,
                "pattern {pattern} has {found} pushed-out bits, but the number of scan chains is {expected}"
            ),
        }
    }
}

impl std::error::Error for SimulationError {}

/// The good outputs of one batch of up to 64 patterns and, for every fault
/// in the worklist when the batch began, the patterns that detected it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BatchReport {
    /// The index of the batch's first pattern among all the patterns the
    /// simulator has been given, in input order.
    pub first_pattern: usize,
    /// How many patterns the batch holds, from 1 to 64.
    pub patterns: usize,
    /// The good circuit's value at every observation pin, in the order of
    /// [`Netlist::combinational_outputs`]. The lanes at `patterns` and
    /// above are X.
    pub good_outputs: Vec<Logic>,
    /// Every fault of the worklist when the batch began, in raw order.
    pub detections: Vec<FaultLanes>,
}

/// The patterns of one batch that definitely detect one fault.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FaultLanes {
    /// The fault.
    pub fault: StuckAtFault,
    /// Bit `i` is set when the pattern at lane `i` of the batch definitely
    /// detects the fault. The lanes beyond the batch are clear.
    pub lanes: u64,
}

/// The first pattern that definitely detected a fault.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Detection {
    /// The fault, which has left the worklist.
    pub fault: StuckAtFault,
    /// The index of the pattern among all the patterns the simulator has
    /// been given, in input order.
    pub pattern: usize,
}

/// Simulates a netlist's faults on batches of patterns.
///
/// Built by [`new`](FaultSimulator::new) for the collapsed representatives
/// or by [`with_faults`](FaultSimulator::with_faults) for a chosen list.
/// The faults a batch detects leave the worklist when the batch ends.
pub struct FaultSimulator<'a> {
    netlist: &'a Netlist,
    faults: CollapsedFaults,
    /// The gates of the topological order that drive a level `l` output
    /// start at `level_start[l]`.
    level_start: Vec<usize>,
    active: Vec<StuckAtFault>,
    seen: HashSet<StuckAtFault>,
    detections: Vec<Detection>,
    patterns_simulated: usize,
    /// The lanes of the batch simulated last that hold a pattern.
    used: u64,
    good: Vec<Logic>,
    faulty: Vec<Logic>,
    inputs: Vec<Logic>,
    /// The detecting lanes at every observation pin of the fault walked
    /// last, in the order of [`Netlist::combinational_outputs`].
    points: Vec<u64>,
}

impl<'a> FaultSimulator<'a> {
    /// Creates a simulator for every representative [`CollapsedFaults`]
    /// retains for `netlist`.
    pub fn new(netlist: &'a Netlist) -> Self {
        let faults = CollapsedFaults::new(netlist);
        let representatives: Vec<StuckAtFault> = faults.representatives().to_vec();
        Self::with_worklist(netlist, faults, representatives)
    }

    /// Creates a simulator for `faults` of `netlist`, in raw fault order
    /// and without repeats.
    ///
    /// # Panics
    ///
    /// Panics if a fault names a site outside the netlist's fault
    /// universe, as [`CollapsedFaults::mapping`] does.
    pub fn with_faults(
        netlist: &'a Netlist,
        faults: impl IntoIterator<Item = StuckAtFault>,
    ) -> Self {
        let collapsed = CollapsedFaults::new(netlist);
        let wanted: HashSet<StuckAtFault> = faults
            .into_iter()
            .inspect(|fault| {
                collapsed.mapping(*fault);
            })
            .collect();
        let worklist = collapsed
            .mappings()
            .iter()
            .map(|mapping| mapping.fault)
            .filter(|fault| wanted.contains(fault))
            .collect();
        Self::with_worklist(netlist, collapsed, worklist)
    }

    fn with_worklist(
        netlist: &'a Netlist,
        faults: CollapsedFaults,
        worklist: Vec<StuckAtFault>,
    ) -> Self {
        let nets = netlist.num_nets();
        let mut level_start = vec![0; netlist.depth() as usize + 2];
        for &gate in netlist.topological_order() {
            let level = netlist.net_level(netlist.gate(gate).output());
            level_start[level as usize + 1] += 1;
        }
        for level in 0..=netlist.depth() as usize {
            level_start[level + 1] += level_start[level];
        }
        Self {
            netlist,
            faults,
            level_start,
            active: worklist,
            seen: HashSet::new(),
            detections: Vec::new(),
            patterns_simulated: 0,
            used: 0,
            good: vec![Logic::UNKNOWN; nets],
            faulty: vec![Logic::UNKNOWN; nets],
            inputs: Vec::new(),
            points: vec![0; netlist.combinational_outputs().len()],
        }
    }

    /// Returns the netlist being simulated.
    pub fn netlist(&self) -> &'a Netlist {
        self.netlist
    }

    /// Returns the fault universe of the netlist.
    pub fn faults(&self) -> &CollapsedFaults {
        &self.faults
    }

    /// Returns how many patterns the simulator has been given.
    pub fn patterns_simulated(&self) -> usize {
        self.patterns_simulated
    }

    /// Returns every detection so far, in pattern order and, for one
    /// pattern, in raw fault order.
    pub fn detections(&self) -> &[Detection] {
        &self.detections
    }

    /// Returns the faults still in the worklist, in raw order.
    pub fn undetected(&self) -> &[StuckAtFault] {
        &self.active
    }

    /// Returns whether `fault` was in the worklist and has been detected.
    pub fn detected(&self, fault: StuckAtFault) -> bool {
        self.seen.contains(&fault)
    }

    /// Returns the good circuit's value of every net on the batch
    /// simulated last, in net index order. Every net is X before the first
    /// batch. The lanes beyond a partial batch are X, and injecting a
    /// fault does not change these values.
    pub fn good_values(&self) -> &[Logic] {
        &self.good
    }

    /// Simulates `patterns` in batches of 64 and returns one report per
    /// batch.
    ///
    /// An empty slice returns no report. After each batch the faults it
    /// detected are recorded and dropped.
    ///
    /// # Errors
    ///
    /// Returns [`SimulationError::PatternLength`] for the first pattern
    /// whose count of input values differs from the netlist's count of
    /// combinational inputs, before simulating any of them.
    pub fn simulate(&mut self, patterns: &[Pattern]) -> Result<Vec<BatchReport>, SimulationError> {
        check_patterns(self.netlist, patterns)?;
        let mut reports = Vec::with_capacity(patterns.len().div_ceil(64));
        let mut first_pattern = self.patterns_simulated;
        for chunk in patterns.chunks(64) {
            reports.push(self.simulate_batch(first_pattern, chunk));
            first_pattern += chunk.len();
        }
        self.patterns_simulated = first_pattern;
        Ok(reports)
    }

    /// Simulates the good circuit and every fault of the worklist on one
    /// batch, then records and drops what the batch detected.
    fn simulate_batch(&mut self, first_pattern: usize, chunk: &[Pattern]) -> BatchReport {
        let netlist = self.netlist;
        self.used = simulate_good(netlist, chunk, &mut self.good, &mut self.inputs);

        let worklist = self.active.clone();
        let mut detections = Vec::with_capacity(worklist.len());
        for fault in worklist {
            let lanes = self.propagate(fault);
            detections.push(FaultLanes { fault, lanes });
        }

        let mut firsts: Vec<(usize, usize)> = detections
            .iter()
            .enumerate()
            .filter(|(_, detection)| detection.lanes != 0)
            .map(|(index, detection)| (detection.lanes.trailing_zeros() as usize, index))
            .collect();
        firsts.sort_unstable();
        for (lane, index) in firsts {
            let fault = detections[index].fault;
            self.detections.push(Detection {
                fault,
                pattern: first_pattern + lane,
            });
            self.seen.insert(fault);
        }
        self.active.retain(|fault| !self.seen.contains(fault));

        let good_outputs = netlist
            .combinational_outputs()
            .iter()
            .map(|&pin| self.good[netlist.pin(pin).net.index()])
            .collect();
        BatchReport {
            first_pattern,
            patterns: chunk.len(),
            good_outputs,
            detections,
        }
    }

    /// Returns the lanes of the batch simulated last at which each
    /// observation pin definitely detects `fault`: one word per pin, in
    /// the order of [`Netlist::combinational_outputs`]. A lane is set
    /// when the good and the faulty circuit hold two known, different
    /// values at the pin, so a lane that holds X on either side is never
    /// set.
    ///
    /// `fault` may be any fault of the netlist, in the worklist or not.
    /// Nothing is recorded and nothing is dropped: the worklist and the
    /// detections stay those of the last [`simulate`](Self::simulate)
    /// call. Every lane is clear before the first batch, and so are the
    /// lanes beyond a partial batch.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the netlist's fault
    /// universe, as [`CollapsedFaults::mapping`] does.
    pub fn detection_points(&mut self, fault: StuckAtFault) -> Vec<u64> {
        self.faults.mapping(fault);
        self.differences(fault);
        self.points.clone()
    }

    /// Returns the lanes of the batch simulated last that definitely
    /// detect `fault` at any observation pin: the words
    /// [`detection_points`](Self::detection_points) gives, folded into
    /// one. As there, nothing is recorded and nothing is dropped.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the netlist's fault
    /// universe.
    pub(crate) fn detection_lanes(&mut self, fault: StuckAtFault) -> u64 {
        self.faults.mapping(fault);
        self.propagate(fault)
    }

    /// Injects `fault` into a copy of the good values, walks the gates
    /// after it, and returns the lanes that definitely detect it.
    fn propagate(&mut self, fault: StuckAtFault) -> u64 {
        self.differences(fault);
        self.points.iter().fold(0, |lanes, &point| lanes | point)
    }

    /// Fills `points` with the lanes that definitely detect `fault` at
    /// every observation pin of the batch simulated last.
    fn differences(&mut self, fault: StuckAtFault) {
        let used = self.used;
        let netlist = self.netlist;
        let forced = Logic {
            value: if fault.stuck_at { used } else { 0 },
            known: used,
        };
        self.faulty.copy_from_slice(&self.good);
        let (site, pin) = match fault.site {
            FaultSite::Stem(net) => {
                self.faulty[net.index()] = forced;
                (net, None)
            }
            FaultSite::Pin(pin) => (netlist.pin(pin).net, Some(pin)),
        };
        let start = self.level_start[netlist.net_level(site) as usize + 1];
        for &id in &netlist.topological_order()[start..] {
            let gate = netlist.gate(id);
            gate_inputs(netlist, id, &self.faulty, pin, forced, &mut self.inputs);
            let changed = self
                .inputs
                .iter()
                .zip(gate.inputs())
                .any(|(value, &net)| *value != self.good[net.index()]);
            if changed {
                self.faulty[gate.output().index()] = evaluate(gate.kind(), &self.inputs, used);
            }
        }
        for (slot, &pin_id) in netlist.combinational_outputs().iter().enumerate() {
            let observed = netlist.pin(pin_id);
            let good = self.good[observed.net.index()];
            let faulty = if Some(pin_id) == pin {
                forced
            } else {
                self.faulty[observed.net.index()]
            };
            self.points[slot] = good.differences(faulty);
        }
    }
}

/// Writes every net of the fault-free circuit for one nonempty batch of
/// up to 64 patterns and returns the mask of occupied lanes.
fn simulate_good(
    netlist: &Netlist,
    chunk: &[Pattern],
    values: &mut [Logic],
    inputs: &mut Vec<Logic>,
) -> u64 {
    let used = u64::MAX >> (64 - chunk.len());
    for (position, &net) in netlist.combinational_inputs().iter().enumerate() {
        let mut word = Logic::UNKNOWN;
        for (lane, pattern) in chunk.iter().enumerate() {
            word.known |= u64::from(pattern.0[position].is_known()) << lane;
            word.value |= u64::from(pattern.0[position] == Tri::One) << lane;
        }
        values[net.index()] = word;
    }
    propagate_gates(netlist, values, &[], used, inputs);
    used
}

/// Evaluates the gates in driver-before-reader order, leaving each held
/// stem at the value that every reader of the stem must see.
fn propagate_gates(
    netlist: &Netlist,
    values: &mut [Logic],
    held: &[NetId],
    used: u64,
    inputs: &mut Vec<Logic>,
) {
    for &id in netlist.topological_order() {
        let gate = netlist.gate(id);
        if !held.contains(&gate.output()) {
            inputs.clear();
            inputs.extend(gate.inputs().iter().map(|net| values[net.index()]));
            values[gate.output().index()] = evaluate(gate.kind(), inputs, used);
        }
    }
}

/// Checks that every pattern has one value per combinational input of
/// `netlist`, before anything is simulated.
pub(crate) fn check_patterns(
    netlist: &Netlist,
    patterns: &[Pattern],
) -> Result<(), SimulationError> {
    let expected = netlist.combinational_inputs().len();
    for (pattern, values) in patterns.iter().enumerate() {
        if values.0.len() != expected {
            return Err(SimulationError::PatternLength {
                pattern,
                expected,
                found: values.0.len(),
            });
        }
    }
    Ok(())
}

/// Replaces `inputs` with the effective input words of gate `id`, read
/// from `values` and taking `pin` as `forced`.
fn gate_inputs(
    netlist: &Netlist,
    id: GateId,
    values: &[Logic],
    pin: Option<PinId>,
    forced: Logic,
    inputs: &mut Vec<Logic>,
) {
    let gate = netlist.gate(id);
    inputs.clear();
    inputs.extend(
        gate.input_pins()
            .zip(gate.inputs())
            .map(|(input_pin, &net)| {
                if Some(input_pin) == pin {
                    forced
                } else {
                    values[net.index()]
                }
            }),
    );
}
