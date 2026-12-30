//! The test of one transition fault as a stuck-at problem on a two-frame
//! netlist: [`TwoFrame`] for launch on capture and [`ShiftTwoFrame`] for
//! launch on shift.
//!
//! # Sources
//!
//! The launch-on-capture scheme is that of J. Savir and S. Patil,
//! "Broad-side delay test", IEEE Transactions on Computer-Aided Design
//! 13(8), 1994; launch on shift is the skewed-load scheme of J. Savir,
//! "Skewed-load transition test: part I, calculus", Proceedings of the
//! International Test Conference, 1992. Provenance: the constructions are
//! original, from first principles.
//!
//! # The construction
//!
//! Both hold two copies of the combinational logic, frame 1 and frame 2,
//! and no scan cell. What the frames read at their inputs is the launch
//! scheme; everything else is the same:
//!
//! - **Frame 2 has its own nets.** Every input of the original, a primary
//!   input or a scan cell output, enters frame 2 through a buffer, so a
//!   stuck-at fault on a frame-2 net never reaches frame 1.
//! - **Observation.** Each observation pin of the original has one primary
//!   output of its own, the frame-2 value of the pin ANDed with the launch
//!   condition: the frame-1 value of the fault site is the value the
//!   delayed edge starts from. Frame 1 is never observed.
//!
//! The fault is the [`stuck-at`](TransitionFault::stuck_at) fault at the
//! frame-2 copy of the site. The condition reads frame 1 alone, which the
//! fault cannot change, so an output differs between the good and the
//! faulty circuit exactly when the condition holds *and* frame 2 shows the
//! stuck-at fault at that pin. That is a detection, so the ordinary
//! stuck-at engines decide the transition fault.
//!
//! # Launch on capture
//!
//! The primary inputs of a [`TwoFrame`] are the
//! [`combinational_inputs`](Netlist::combinational_inputs) of the original
//! netlist, in the same order: the primary inputs, then the scanned-in
//! state. So a pattern of one is a pattern of the other.
//!
//! - **Frame 1** reads those inputs: the primary inputs directly, and the
//!   scanned-in state at the scan cell outputs.
//! - **Frame 2** reads the same primary inputs and, for each scan cell,
//!   the value frame 1 computes at the cell's data input.
//!
//! # Launch on shift
//!
//! A [`ShiftTwoFrame`] takes the design before scan and the chain map of
//! its stitched copy. Its primary inputs are the load, the
//! [`combinational_inputs`](Netlist::combinational_inputs) of the design's
//! netlist in their order, followed by one free bit per chain, chain 0
//! first: the bit the last shift pushes out of it. A pattern of it is a
//! [`ShiftPattern`](crate::sim::ShiftPattern): the pattern, then the
//! pushed-out bits.
//!
//! - **Frame 1** reads the primary inputs and, at each scan cell output,
//!   the bit loaded into the next flip-flop of its chain, or the pushed-out
//!   bit at the last one. Frame 1 is therefore set up through the chain
//!   and is not tied to what the logic can compute.
//! - **Frame 2** reads the primary inputs and the loaded state.

use crate::fault::{
    Driver, FaultSite, GateId, GateKind, NetId, Netlist, NetlistBuilder, PinId, Sink, StuckAtFault,
    TransitionFault,
};
use crate::scan::{Design, Stitched};
use crate::sim::{sources, LaunchOnShiftError, Source};

/// The stuck-at problem whose tests are the launch-on-capture tests of one
/// transition fault; see the module documentation.
///
/// ```
/// use dft_atpg::atpg::TwoFrame;
/// use dft_atpg::fault::{FaultSite, GateKind, NetlistBuilder};
/// use dft_atpg::sat::{Miter, Outcome, Solver};
///
/// let mut builder = NetlistBuilder::new();
/// let (q, d) = (builder.net("q"), builder.net("d"));
/// builder.add_gate(GateKind::Not, d, &[q]);
/// builder.add_scan_cell(q, d);
/// let netlist = builder.build()?;
///
/// // The cell toggles, so d rises when q starts at 1.
/// let problem = TwoFrame::new(&netlist, FaultSite::Stem(d).slow_to_rise());
/// let miter = Miter::new(problem.netlist(), problem.fault());
/// let Outcome::Sat(model) = Solver::new(miter.cnf().clone()).solve() else {
///     unreachable!("the fault has a test");
/// };
/// assert_eq!(miter.pattern(&model).values().len(), 1);
/// # Ok::<(), dft_atpg::fault::NetlistError>(())
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TwoFrame {
    netlist: Netlist,
    fault: StuckAtFault,
}

impl TwoFrame {
    /// Builds the problem of `fault` in `netlist`.
    ///
    /// # Panics
    ///
    /// Panics if `fault` is not at a fault site of `netlist`: outside it, or
    /// inside a library cell expansion.
    pub fn new(netlist: &Netlist, fault: TransitionFault) -> Self {
        Self::build(netlist, fault, true)
    }

    /// Returns the two-frame netlist, which has no scan cell.
    pub fn netlist(&self) -> &Netlist {
        &self.netlist
    }

    /// Returns the stuck-at fault of [`netlist`](TwoFrame::netlist) that
    /// stands for the transition fault.
    pub fn fault(&self) -> StuckAtFault {
        self.fault
    }

    /// Builds the problem, with the launch condition only if `condition`.
    /// Without it the result is wrong: the tests leave it out to show that
    /// the simulator rejects the pattern that follows.
    fn build(netlist: &Netlist, fault: TransitionFault, condition: bool) -> Self {
        let mut builder = NetlistBuilder::new();
        let mut first = Vec::with_capacity(netlist.num_nets());
        let mut second = Vec::with_capacity(netlist.num_nets());
        for net in netlist.nets() {
            first.push(builder.net(&format!("1.{}", net.0)));
            second.push(builder.net(&format!("2.{}", net.0)));
        }

        for &net in netlist.combinational_inputs() {
            builder.add_primary_input(first[net.index()]);
        }
        for &net in netlist.primary_inputs() {
            builder.add_gate(GateKind::Buf, second[net.index()], &[first[net.index()]]);
        }
        for cell in netlist.scan_cells() {
            let cell = netlist.scan_cell(cell);
            let data = netlist.pin(cell.d).net;
            builder.add_gate(
                GateKind::Buf,
                second[cell.q.index()],
                &[first[data.index()]],
            );
        }

        let (netlist, fault) = assemble(netlist, fault, builder, &first, &second, condition);
        Self { netlist, fault }
    }
}

/// The stuck-at problem whose tests are the launch-on-shift tests of one
/// transition fault; see the module documentation.
///
/// ```
/// use dft_atpg::atpg::ShiftTwoFrame;
/// use dft_atpg::fault::{FaultSite, GateKind};
/// use dft_atpg::scan::{Clock, DesignBuilder, Reset};
/// use dft_atpg::sat::{Miter, Outcome, Solver};
///
/// // `y = qa en` behind two flip-flops that hold, in one chain.
/// let mut builder = DesignBuilder::new("hold");
/// let clk = builder.net("clk");
/// builder.add_primary_input(clk);
/// let en = builder.net("en");
/// builder.add_primary_input(en);
/// let (qa, qb, y) = (builder.net("qa"), builder.net("qb"), builder.net("y"));
/// builder.add_gate(GateKind::And, y, &[qa, en]);
/// builder.add_flip_flop("first", qa, qa, Clock::rising(clk), Reset::None);
/// builder.add_flip_flop("second", qb, qb, Clock::rising(clk), Reset::None);
/// builder.add_primary_output(y);
/// let design = builder.build()?;
/// let stitched = design.stitch(1)?;
///
/// // `y` is slow to rise. Loading `first` with 1 and `second` with 0
/// // leaves frame 1 with `qa` at 0, so with `en` at 1 the rise is launched.
/// let slow = FaultSite::Stem(y).slow_to_rise();
/// let problem = ShiftTwoFrame::new(&design, &stitched, slow)?;
/// let miter = Miter::new(problem.netlist(), problem.fault());
/// let Outcome::Sat(model) = Solver::new(miter.cnf().clone()).solve() else {
///     unreachable!("the fault has a test");
/// };
/// // The primary inputs and the load, four values, then the bit pushed
/// // out of the one chain.
/// assert_eq!(miter.pattern(&model).values().len(), 5);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShiftTwoFrame {
    netlist: Netlist,
    fault: StuckAtFault,
}

impl ShiftTwoFrame {
    /// Builds the problem of `fault` in the netlist of `design` before
    /// scan, launched on shift with the chains of `stitched`.
    ///
    /// # Errors
    ///
    /// Returns what
    /// [`LaunchOnShiftSimulator::new`](crate::sim::LaunchOnShiftSimulator::new)
    /// returns.
    ///
    /// # Panics
    ///
    /// Panics if `fault` is not at a fault site of the netlist of `design`.
    pub fn new(
        design: &Design,
        stitched: &Stitched,
        fault: TransitionFault,
    ) -> Result<Self, LaunchOnShiftError> {
        Ok(Self::with_sources(
            design.netlist(),
            &sources(design, stitched)?,
            stitched.chain_map().num_chains(),
            fault,
        ))
    }

    /// Returns the two-frame netlist, which has no scan cell.
    pub fn netlist(&self) -> &Netlist {
        &self.netlist
    }

    /// Returns the stuck-at fault of [`netlist`](ShiftTwoFrame::netlist)
    /// that stands for the transition fault.
    pub fn fault(&self) -> StuckAtFault {
        self.fault
    }

    /// Builds the problem in `netlist` from the frame-1 `sources` of its
    /// scan cells, as [`sources`] lists them for a chain map that fits,
    /// and the number of chains.
    pub(super) fn with_sources(
        netlist: &Netlist,
        sources: &[Source],
        chains: usize,
        fault: TransitionFault,
    ) -> Self {
        let mut builder = NetlistBuilder::new();
        // The pattern: the load, then the bit pushed out of each chain.
        let mut loaded = Vec::with_capacity(netlist.combinational_inputs().len());
        for &net in netlist.combinational_inputs() {
            let input = builder.net(&format!("load.{}", net.0));
            builder.add_primary_input(input);
            loaded.push(input);
        }
        let mut pushed = Vec::with_capacity(chains);
        for chain in 0..chains {
            let input = builder.net(&format!("pushed.{chain}"));
            builder.add_primary_input(input);
            pushed.push(input);
        }

        // Only a gate output has a net of its own in frame 1. A primary
        // input is read there as the load holds it, and a scan cell output
        // reads the source of its position in the chain.
        let mut first: Vec<Option<NetId>> = vec![None; netlist.num_nets()];
        let mut second = Vec::with_capacity(netlist.num_nets());
        for net in netlist.nets() {
            if matches!(netlist.driver(net), Driver::Gate(_)) {
                first[net.index()] = Some(builder.net(&format!("1.{}", net.0)));
            }
            second.push(builder.net(&format!("2.{}", net.0)));
        }
        let held = netlist.primary_inputs().len();
        for (position, &net) in netlist.primary_inputs().iter().enumerate() {
            first[net.index()] = Some(loaded[position]);
            builder.add_gate(GateKind::Buf, second[net.index()], &[loaded[position]]);
        }
        for cell in netlist.scan_cells() {
            let q = netlist.scan_cell(cell).q;
            first[q.index()] = Some(match sources[cell.index()] {
                Source::Loaded(position) => loaded[position],
                Source::PushedOut(chain) => pushed[chain],
            });
            builder.add_gate(
                GateKind::Buf,
                second[q.index()],
                &[loaded[held + cell.index()]],
            );
        }
        let first: Vec<NetId> = first
            .into_iter()
            .collect::<Option<_>>()
            .expect("every net is a primary input, a scan cell output or a gate output");

        let (netlist, fault) = assemble(netlist, fault, builder, &first, &second, true);
        Self { netlist, fault }
    }
}

/// Completes a two-frame netlist: copies the gates of `netlist` into both
/// frames, observes frame 2 at every observation pin, with the launch
/// condition only if `condition`, and places `fault` at its frame-2 site.
/// `first` and `second` give the net of every net of `netlist` in frame 1
/// and in frame 2; `builder` drives each of them that its frame's gates do
/// not drive.
fn assemble(
    netlist: &Netlist,
    fault: TransitionFault,
    mut builder: NetlistBuilder,
    first: &[NetId],
    second: &[NetId],
    condition: bool,
) -> (Netlist, StuckAtFault) {
    // Checked on the design: in the two-frame graph the copy of a site
    // inside a cell expansion is an ordinary site.
    assert!(
        netlist.is_fault_site(fault.site),
        "{:?} is not a fault site of the netlist",
        fault.site
    );
    let copy = |frame: &[NetId], net: NetId| frame[net.index()];
    let stuck = fault.stuck_at();

    let mut frame_two: Vec<GateId> = Vec::with_capacity(netlist.num_gates());
    for frame in [first, second] {
        frame_two.clear();
        for id in netlist.gates() {
            let gate = netlist.gate(id);
            let inputs: Vec<NetId> = gate.inputs().iter().map(|&net| copy(frame, net)).collect();
            frame_two.push(builder.add_gate(gate.kind(), copy(frame, gate.output()), &inputs));
        }
    }

    // The launch condition: the site, in frame 1, holds the value the
    // fault is stuck at in frame 2.
    let site = match fault.site {
        FaultSite::Stem(net) => net,
        FaultSite::Pin(pin) => netlist.pin(pin).net,
    };
    let launched = copy(first, site);
    let launched = if stuck.stuck_at {
        launched
    } else {
        let inverted = builder.net("launch");
        builder.add_gate(GateKind::Not, inverted, &[launched]);
        inverted
    };
    let observers: Vec<GateId> = netlist
        .combinational_outputs()
        .iter()
        .enumerate()
        .map(|(index, &pin)| {
            let read = copy(second, netlist.pin(pin).net);
            let output = builder.net(&format!("o.{index}"));
            builder.add_primary_output(output);
            if condition {
                builder.add_gate(GateKind::And, output, &[read, launched])
            } else {
                builder.add_gate(GateKind::Buf, output, &[read])
            }
        })
        .collect();

    let two_frames = builder
        .build()
        .expect("two copies of a valid netlist, joined forwards, are valid");
    let site = match fault.site {
        FaultSite::Stem(net) => FaultSite::Stem(copy(second, net)),
        FaultSite::Pin(pin) => FaultSite::Pin(frame_two_pin(
            netlist,
            &two_frames,
            pin,
            &frame_two,
            &observers,
        )),
    };
    (two_frames, site.stuck_at(stuck.stuck_at))
}

/// Returns the pin of `two_frames` that stands for `pin` of `netlist` in
/// frame 2: the same input of the frame-2 copy of its gate, or the read of
/// the gate that observes it.
fn frame_two_pin(
    netlist: &Netlist,
    two_frames: &Netlist,
    pin: PinId,
    gates: &[GateId],
    observers: &[GateId],
) -> PinId {
    match netlist.pin(pin).sink {
        Sink::GateInput { gate, position } => two_frames
            .gate(gates[gate.index()])
            .input_pin(position as usize),
        Sink::PrimaryOutput(_) | Sink::PseudoPrimaryOutput(_) => {
            let index = netlist
                .combinational_outputs()
                .iter()
                .position(|&output| output == pin)
                .expect("a boundary sink is an observation pin");
            two_frames.gate(observers[index]).input_pin(0)
        }
    }
}
