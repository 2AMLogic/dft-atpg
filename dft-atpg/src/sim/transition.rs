//! Two-frame simulation of transition faults: the launch-on-capture
//! scheme, and the frame-2 and fault-dropping code it shares with launch on
//! shift.
//!
//! A transition fault delays one edge of a signal, so no single frame of
//! the combinational logic shows it: the test must *launch* the change
//! and then *capture* its effect. A [`TransitionSimulator`] reads each
//! [`Pattern`] as the launch frame and derives the capture frame from it,
//! in the launch-on-capture scheme of J. Savir and S. Patil, "Broad-side
//! delay test", IEEE Transactions on Computer-Aided Design 13(8), 1994.
//! Provenance: original construction from first principles.
//!
//! - **Frame 1** applies the pattern: its primary inputs on the primary
//!   input nets and its scanned-in state on the scan cell outputs. Nothing
//!   is observed in frame 1. The value the good circuit holds at a scan
//!   cell's data input is the state that cell captures.
//! - **Frame 2** holds the primary inputs of frame 1 and drives each scan
//!   cell output with the state its cell captured. Its values at the
//!   primary outputs and at the scan cell data inputs, the pins of
//!   [`combinational_outputs`](Netlist::combinational_outputs), are the
//!   response of the test.
//!
//! A slow-to-rise fault at a site is definitely detected by a pattern when
//! the site is a definite 0 in frame 1 and frame 2 definitely detects the
//! site stuck at 0; slow-to-fall is the mirror case with 1. The value the
//! site must hold in frame 1 is the one it is kept at when the edge is
//! missed. An X in frame 1 launches nothing, and an X compared in frame 2
//! is never a detection, as in the stuck-at simulator. A reported
//! detection therefore holds under every 0/1 completion of the pattern.
//!
//! Both frames run through the ordinary [`FaultSimulator`]: frame 1
//! fault-free, for its good value at every net, and frame 2 with the
//! [`stuck-at`](TransitionFault::stuck_at) fault each active transition
//! fault amounts to. A transition fault a batch detects is recorded at its
//! first detecting pattern and leaves the worklist, as a stuck-at fault
//! does. [`detection_points`](TransitionSimulator::detection_points)
//! gives that verdict observation pin by observation pin, for any fault,
//! and drops nothing.
//!
//! [`LaunchOnShiftSimulator`](super::LaunchOnShiftSimulator) makes the two
//! frames from the scan chains instead. Everything after frame 1 is the
//! same code.
//!
//! The faults of a class of
//! [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults)
//! ask for the same launch and give frame 2 the same response, so a batch
//! detects every member of a class on the same patterns, here and under
//! launch on shift. [`with_faults`](TransitionSimulator::with_faults)
//! therefore takes the representatives alone for a collapsed run, and
//! every detection of a representative is a detection of its class.
//!
//! ```
//! use dft_atpg::fault::{FaultSite, GateKind, NetlistBuilder};
//! use dft_atpg::sim::{Pattern, TransitionSimulator, Tri};
//!
//! let mut builder = NetlistBuilder::new();
//! let (a, q, d, s) = (builder.net("a"), builder.net("q"), builder.net("d"), builder.net("s"));
//! builder.add_primary_input(a);
//! builder.add_gate(GateKind::Not, d, &[q]);
//! builder.add_scan_cell(q, d);
//! builder.add_gate(GateKind::Or, s, &[a, q]);
//! builder.add_primary_output(s);
//! let netlist = builder.build()?;
//! let slow = FaultSite::Stem(netlist.net_id("s").unwrap()).slow_to_rise();
//!
//! // The cell captures `d = NOT q`. With (a, q) = (0, 0), frame 1 leaves
//! // `s` at 0 and frame 2, with q = 1, raises it to 1: the rise is
//! // detected. With (1, 0), `s` is already 1 in frame 1: nothing rises.
//! let mut simulator = TransitionSimulator::with_faults(&netlist, [slow]);
//! let reports = simulator.simulate(&[
//!     Pattern::new([Tri::Zero, Tri::Zero]),
//!     Pattern::new([Tri::One, Tri::Zero]),
//! ])?;
//!
//! assert_eq!(reports[0].captured[0].lane(0), Tri::One);
//! assert_eq!(reports[0].good_outputs[0].lane(1), Tri::One);
//! assert_eq!(reports[0].detections[0].lanes, 1 << 0);
//! assert_eq!(simulator.detections().len(), 1);
//! assert!(simulator.undetected().is_empty());
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::collections::HashSet;

use super::{check_patterns, FaultSimulator, Logic, Pattern, SimulationError};
use crate::fault::{transition_faults, FaultSite, Netlist, TransitionFault};

/// How the two frames of a transition test are made.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LaunchScheme {
    /// Frame 2 holds the state the circuit captured in frame 1.
    OnCapture,
    /// Frame 1 holds the scan state one shift before the fully loaded
    /// state, which frame 2 holds.
    OnShift,
}

impl LaunchScheme {
    /// Returns `"capture"` for launch on capture and `"shift"` for launch
    /// on shift.
    pub const fn name(self) -> &'static str {
        match self {
            LaunchScheme::OnCapture => "capture",
            LaunchScheme::OnShift => "shift",
        }
    }
}

/// The patterns of one batch that definitely detect one transition fault.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TransitionFaultLanes {
    /// The fault.
    pub fault: TransitionFault,
    /// Bit `i` is set when the pattern at lane `i` of the batch definitely
    /// detects the fault. The lanes beyond the batch are clear.
    pub lanes: u64,
}

/// The first pattern that definitely detected a transition fault.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TransitionDetection {
    /// The fault, which has left the worklist.
    pub fault: TransitionFault,
    /// The index of the pattern among all the patterns the simulator has
    /// been given, in input order.
    pub pattern: usize,
}

/// The two frames of one batch of up to 64 patterns and, for every fault
/// in the worklist when the batch began, the patterns that detected it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TransitionBatchReport {
    /// The index of the batch's first pattern among all the patterns the
    /// simulator has been given, in input order.
    pub first_pattern: usize,
    /// How many patterns the batch holds, from 1 to 64.
    pub patterns: usize,
    /// The state the good circuit captures in frame 1: its value at every
    /// scan cell data input, in cell order. The lanes at `patterns` and
    /// above are X.
    pub captured: Vec<Logic>,
    /// The good circuit's value at every observation pin in frame 2, in the
    /// order of [`Netlist::combinational_outputs`]. The lanes at `patterns`
    /// and above are X.
    pub good_outputs: Vec<Logic>,
    /// Every fault of the worklist when the batch began, in raw order.
    pub detections: Vec<TransitionFaultLanes>,
}

impl TransitionBatchReport {
    /// Returns [`LaunchScheme::OnCapture`], the scheme of this report.
    pub const fn scheme(&self) -> LaunchScheme {
        LaunchScheme::OnCapture
    }
}

/// Simulates a netlist's transition faults over two frames per pattern,
/// launched on capture.
///
/// Built by [`new`](TransitionSimulator::new) for the uncollapsed
/// [`transition_faults`] or by [`with_faults`](TransitionSimulator::with_faults)
/// for a chosen list, such as the representatives of
/// [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults).
/// The faults a batch detects leave the worklist when the batch ends. A
/// netlist without scan cells never detects one: with the primary inputs
/// held, no site changes between the frames.
pub struct TransitionSimulator<'a> {
    /// Evaluates frame 1, fault-free, and keeps its good value of every
    /// net.
    launch: FaultSimulator<'a>,
    worklist: Worklist<'a>,
}

impl<'a> TransitionSimulator<'a> {
    /// Creates a simulator for every transition fault of `netlist`, uncollapsed.
    pub fn new(netlist: &'a Netlist) -> Self {
        Self::with_worklist(Worklist::all(netlist))
    }

    /// Creates a simulator for `faults` of `netlist`, in raw fault order
    /// and without repeats. The representatives of
    /// [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults)
    /// give a collapsed run: a class is detected exactly when its
    /// representative is.
    ///
    /// # Panics
    ///
    /// Panics if a fault names a site outside the netlist.
    pub fn with_faults(
        netlist: &'a Netlist,
        faults: impl IntoIterator<Item = TransitionFault>,
    ) -> Self {
        Self::with_worklist(Worklist::chosen(netlist, faults))
    }

    fn with_worklist(worklist: Worklist<'a>) -> Self {
        Self {
            launch: FaultSimulator::with_faults(worklist.netlist, []),
            worklist,
        }
    }

    /// Returns the netlist being simulated.
    pub fn netlist(&self) -> &'a Netlist {
        self.worklist.netlist
    }

    /// Returns [`LaunchScheme::OnCapture`].
    pub const fn scheme(&self) -> LaunchScheme {
        LaunchScheme::OnCapture
    }

    /// Returns how many patterns the simulator has been given.
    pub fn patterns_simulated(&self) -> usize {
        self.worklist.patterns_simulated
    }

    /// Returns every detection so far, in pattern order and, for one
    /// pattern, in raw fault order.
    pub fn detections(&self) -> &[TransitionDetection] {
        &self.worklist.detections
    }

    /// Returns the faults still in the worklist, in raw order.
    pub fn undetected(&self) -> &[TransitionFault] {
        &self.worklist.active
    }

    /// Returns whether `fault` was in the worklist and has been detected.
    pub fn detected(&self, fault: TransitionFault) -> bool {
        self.worklist.seen.contains(&fault)
    }

    /// Returns the lanes of the batch simulated last at which each
    /// observation pin definitely detects `fault`: one word per pin, in
    /// the order of [`Netlist::combinational_outputs`]. A lane is set when
    /// frame 1 leaves the site at a definite value, the one the delayed
    /// edge starts from, and frame 2 holds two known, different values at
    /// the pin, the good one and the faulty one. A lane that holds X at
    /// the site in frame 1, or at the pin on either side in frame 2, is
    /// never set.
    ///
    /// `fault` may be any transition fault of the netlist, in the worklist
    /// or not. Nothing is recorded and nothing is dropped: the worklist
    /// and the detections stay those of the last
    /// [`simulate`](Self::simulate) call. Every lane is clear before the
    /// first batch, and so are the lanes beyond a partial batch.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the netlist.
    pub fn detection_points(&mut self, fault: TransitionFault) -> Vec<u64> {
        self.worklist.detection_points(fault)
    }

    /// Simulates `patterns` in batches of 64, two frames each, and returns
    /// one report per batch.
    ///
    /// An empty slice returns no report. After each batch the faults it
    /// detected are recorded and dropped.
    ///
    /// # Errors
    ///
    /// Returns [`SimulationError::PatternLength`] for the first pattern
    /// whose count of input values differs from the netlist's count of
    /// combinational inputs, before simulating any of them.
    pub fn simulate(
        &mut self,
        patterns: &[Pattern],
    ) -> Result<Vec<TransitionBatchReport>, SimulationError> {
        check_patterns(self.netlist(), patterns)?;
        let mut reports = Vec::with_capacity(patterns.len().div_ceil(64));
        for chunk in patterns.chunks(64) {
            reports.push(self.simulate_batch(chunk));
        }
        Ok(reports)
    }

    /// Runs the two frames of one batch, then records and drops what the
    /// batch detected.
    fn simulate_batch(&mut self, chunk: &[Pattern]) -> TransitionBatchReport {
        let netlist = self.worklist.netlist;
        self.launch
            .simulate(chunk)
            .expect("the pattern lengths were checked");
        let launched = self.launch.good_values();

        let captured: Vec<Logic> = netlist
            .pseudo_primary_outputs()
            .iter()
            .map(|&pin| launched[netlist.pin(pin).net.index()])
            .collect();
        let held = netlist.primary_inputs().len();
        let frame: Vec<Pattern> = (0..chunk.len())
            .map(|lane| {
                // The primary inputs of the pattern, then the captured state.
                let mut values = Vec::with_capacity(netlist.combinational_inputs().len());
                values.extend_from_slice(&chunk[lane].values()[..held]);
                values.extend(captured.iter().map(|word| word.lane(lane)));
                Pattern::new(values)
            })
            .collect();
        let batch = self.worklist.capture(launched, &frame);

        TransitionBatchReport {
            first_pattern: batch.first_pattern,
            patterns: chunk.len(),
            captured,
            good_outputs: batch.good_outputs,
            detections: batch.detections,
        }
    }
}

/// The transition faults a simulator still looks for and what it has
/// detected: everything of a two-frame simulation that does not depend on
/// how the frames were made.
pub(super) struct Worklist<'a> {
    pub(super) netlist: &'a Netlist,
    pub(super) active: Vec<TransitionFault>,
    pub(super) seen: HashSet<TransitionFault>,
    pub(super) detections: Vec<TransitionDetection>,
    pub(super) patterns_simulated: usize,
    /// Evaluates frame 2, and tells where a fault shows in it.
    capture: FaultSimulator<'a>,
    /// The good value of every net in frame 1 of the batch simulated last.
    launched: Vec<Logic>,
}

/// What frame 2 of one batch gave.
pub(super) struct CaptureBatch {
    pub(super) first_pattern: usize,
    pub(super) good_outputs: Vec<Logic>,
    pub(super) detections: Vec<TransitionFaultLanes>,
}

impl<'a> Worklist<'a> {
    /// Every transition fault of `netlist`.
    pub(super) fn all(netlist: &'a Netlist) -> Self {
        Self::new(netlist, transition_faults(netlist).collect())
    }

    /// The faults of `faults`, in raw fault order and without repeats.
    /// Panics if one names a site outside the netlist.
    pub(super) fn chosen(
        netlist: &'a Netlist,
        faults: impl IntoIterator<Item = TransitionFault>,
    ) -> Self {
        let wanted: HashSet<TransitionFault> = faults
            .into_iter()
            .inspect(|fault| check_site(netlist, *fault))
            .collect();
        let active = transition_faults(netlist)
            .filter(|fault| wanted.contains(fault))
            .collect();
        Self::new(netlist, active)
    }

    fn new(netlist: &'a Netlist, active: Vec<TransitionFault>) -> Self {
        // The frame-2 simulator holds an empty worklist: the transition
        // faults are walked one by one in `lanes`, so that one which
        // frame 2 detects but frame 1 never launched stays active.
        Self {
            netlist,
            active,
            seen: HashSet::new(),
            detections: Vec::new(),
            patterns_simulated: 0,
            capture: FaultSimulator::with_faults(netlist, []),
            launched: vec![Logic::UNKNOWN; netlist.num_nets()],
        }
    }

    /// Runs frame 2 of the next batch, `frame`, after the frame 1 whose
    /// good value of every net is `launched`, then records and drops what
    /// the batch detected. `frame` holds from 1 to 64 patterns of one value
    /// per combinational input.
    pub(super) fn capture(&mut self, launched: &[Logic], frame: &[Pattern]) -> CaptureBatch {
        let first_pattern = self.patterns_simulated;
        self.patterns_simulated += frame.len();
        self.launched.copy_from_slice(launched);

        let report = self
            .capture
            .simulate(frame)
            .expect("a frame has one value per combinational input")
            .remove(0);
        let mut detections = Vec::with_capacity(self.active.len());
        for index in 0..self.active.len() {
            let fault = self.active[index];
            detections.push(TransitionFaultLanes {
                fault,
                lanes: self.lanes(fault),
            });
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
            self.detections.push(TransitionDetection {
                fault,
                pattern: first_pattern + lane,
            });
            self.seen.insert(fault);
        }
        self.active.retain(|fault| !self.seen.contains(fault));

        CaptureBatch {
            first_pattern,
            good_outputs: report.good_outputs,
            detections,
        }
    }

    /// Returns the lanes of the batch simulated last that definitely
    /// detect `fault` at any observation pin.
    fn lanes(&mut self, fault: TransitionFault) -> u64 {
        check_site(self.netlist, fault);
        let launch = launch_lanes(self.netlist, &self.launched, fault);
        self.capture.detection_lanes(fault.stuck_at()) & launch
    }

    /// Returns the lanes of the batch simulated last at which each
    /// observation pin definitely detects `fault`: frame 1 launches it,
    /// and frame 2 detects the stuck-at fault it amounts to at the pin.
    /// Nothing is recorded and nothing is dropped.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the netlist.
    pub(super) fn detection_points(&mut self, fault: TransitionFault) -> Vec<u64> {
        check_site(self.netlist, fault);
        let launch = launch_lanes(self.netlist, &self.launched, fault);
        let mut points = self.capture.detection_points(fault.stuck_at());
        for point in &mut points {
            *point &= launch;
        }
        points
    }
}

/// Returns the lanes on which frame 1, whose good values are `launched`,
/// launches `fault`: its site is definite and holds the value the delayed
/// edge starts from. A pin reads the value of its net.
fn launch_lanes(netlist: &Netlist, launched: &[Logic], fault: TransitionFault) -> u64 {
    let net = match fault.site {
        FaultSite::Stem(net) => net,
        FaultSite::Pin(pin) => netlist.pin(pin).net,
    };
    let value = launched[net.index()];
    let holds_one = fault.stuck_at().stuck_at;
    value.known & if holds_one { value.value } else { !value.value }
}

/// Panics unless `fault` names a site of `netlist`.
fn check_site(netlist: &Netlist, fault: TransitionFault) {
    let in_range = match fault.site {
        FaultSite::Stem(net) => net.index() < netlist.num_nets(),
        FaultSite::Pin(pin) => pin.index() < netlist.num_pins(),
    };
    assert!(
        in_range && netlist.is_fault_site(fault.site),
        "site outside the netlist"
    );
}
