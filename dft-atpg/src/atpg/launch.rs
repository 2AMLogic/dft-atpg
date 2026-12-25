//! The launch-on-capture test of one transition fault as a stuck-at
//! problem on a two-frame netlist.
//!
//! # Sources
//!
//! The launch-on-capture scheme is that of J. Savir and S. Patil,
//! "Broad-side delay test", IEEE Transactions on Computer-Aided Design
//! 13(8), 1994. Provenance: the construction is original, from first
//! principles.
//!
//! # The construction
//!
//! A [`TwoFrame`] holds two copies of the combinational logic.
//!
//! - **Inputs.** Its primary inputs are the
//!   [`combinational_inputs`](Netlist::combinational_inputs) of the
//!   original netlist, in the same order: the primary inputs, then the
//!   scanned-in state. So a pattern of one is a pattern of the other. It
//!   has no scan cell.
//! - **Frame 1** reads those inputs.
//! - **Frame 2** reads the same primary inputs and, for each scan cell,
//!   the value frame 1 computes at the cell's data input. Each of these
//!   enters frame 2 through a buffer, so every net of frame 2 is its own
//!   and a stuck-at fault there never reaches frame 1.
//! - **Observation.** Each observation pin of the original has one primary
//!   output of its own, the frame-2 value of the pin ANDed with the launch
//!   condition: the frame-1 value of the fault site is the value the
//!   delayed edge starts from. Frame 1 is never observed.
//!
//! The fault is the [`stuck-at`](TransitionFault::stuck_at) fault at the
//! frame-2 copy of the site. The condition reads frame 1 alone, which the
//! fault cannot change, so an output differs between the good and the
//! faulty circuit exactly when the condition holds *and* frame 2 shows the
//! stuck-at fault at that pin. That is a detection under launch on
//! capture, so the ordinary stuck-at engines decide the transition fault.

use crate::fault::{
    FaultSite, GateId, GateKind, NetId, Netlist, NetlistBuilder, PinId, Sink, StuckAtFault,
    TransitionFault,
};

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
    /// Panics if `fault` names a site outside `netlist`.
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
        let stuck = fault.stuck_at();
        let mut builder = NetlistBuilder::new();
        let mut first = Vec::with_capacity(netlist.num_nets());
        let mut second = Vec::with_capacity(netlist.num_nets());
        for net in netlist.nets() {
            first.push(builder.net(&format!("1.{}", net.0)));
            second.push(builder.net(&format!("2.{}", net.0)));
        }
        let copy = |frame: &[NetId], net: NetId| frame[net.index()];

        for &net in netlist.combinational_inputs() {
            builder.add_primary_input(copy(&first, net));
        }
        for &net in netlist.primary_inputs() {
            builder.add_gate(GateKind::Buf, copy(&second, net), &[copy(&first, net)]);
        }
        for cell in netlist.scan_cells() {
            let cell = netlist.scan_cell(cell);
            let data = netlist.pin(cell.d).net;
            builder.add_gate(GateKind::Buf, copy(&second, cell.q), &[copy(&first, data)]);
        }
        let mut frame_two: Vec<GateId> = Vec::with_capacity(netlist.num_gates());
        for frame in [&first, &second] {
            frame_two.clear();
            for id in netlist.gates() {
                let gate = netlist.gate(id);
                let inputs: Vec<NetId> =
                    gate.inputs().iter().map(|&net| copy(frame, net)).collect();
                frame_two.push(builder.add_gate(gate.kind(), copy(frame, gate.output()), &inputs));
            }
        }

        // The launch condition: the site, in frame 1, holds the value the
        // fault is stuck at in frame 2.
        let site = match fault.site {
            FaultSite::Stem(net) => net,
            FaultSite::Pin(pin) => netlist.pin(pin).net,
        };
        let launched = copy(&first, site);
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
                let read = copy(&second, netlist.pin(pin).net);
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
            FaultSite::Stem(net) => FaultSite::Stem(copy(&second, net)),
            FaultSite::Pin(pin) => FaultSite::Pin(frame_two_pin(
                netlist,
                &two_frames,
                pin,
                &frame_two,
                &observers,
            )),
        };
        Self {
            netlist: two_frames,
            fault: site.stuck_at(stuck.stuck_at),
        }
    }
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atpg::{Atpg, Outcome};
    use crate::common::{build, gate, input, observe};
    use crate::sim::TransitionSimulator;

    /// `y = a b`, observed, beside a cell that toggles. The site `y`
    /// depends on the held primary inputs alone.
    #[test]
    fn without_the_launch_condition_the_generator_returns_a_pattern_the_simulator_rejects() {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let b = input(&mut builder, "b");
        let y = gate(&mut builder, "y", GateKind::And, &[a, b]);
        observe(&mut builder, &[y]);
        let q = builder.net("q");
        let d = gate(&mut builder, "d", GateKind::Not, &[q]);
        builder.add_scan_cell(q, d);
        let netlist = build(builder);

        for fault in [
            FaultSite::Stem(y).slow_to_rise(),
            FaultSite::Stem(y).slow_to_fall(),
        ] {
            let problem = TwoFrame::build(&netlist, fault, false);
            let Outcome::Detected(pattern) = Atpg::new(problem.netlist()).generate(problem.fault())
            else {
                panic!("frame 2 alone has a stuck-at test");
            };
            let mut simulator = TransitionSimulator::with_faults(&netlist, [fault]);
            simulator.simulate(&[pattern]).unwrap();
            assert!(!simulator.detected(fault), "{fault:?}");

            let problem = TwoFrame::new(&netlist, fault);
            assert_eq!(
                Atpg::new(problem.netlist()).generate(problem.fault()),
                Outcome::Redundant
            );
        }
    }
}
