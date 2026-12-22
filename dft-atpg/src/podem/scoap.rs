//! SCOAP combinational controllability and observability.
//!
//! L. H. Goldstein, "Controllability/observability analysis of digital
//! circuits", IEEE Transactions on Circuits and Systems CAS-26(9), 1979,
//! gives every signal three integer measures of the combinational effort
//! a test needs: the 0-controllability CC0 and the 1-controllability CC1,
//! which count the signals that must be set to bring it to 0 or to 1, and
//! the observability CO, which counts those that must be set to make its
//! value visible at an output. M. L. Bushnell and V. D. Agrawal,
//! *Essentials of Electronic Testing for Digital, Memory and Mixed-Signal
//! VLSI Circuits*, Kluwer, 2000, chapter 6, restates them. Written from
//! scratch for this crate from those definitions.
//!
//! # Controllability
//!
//! A primary or pseudo-primary input has CC0 = CC1 = 1. The output of a
//! gate costs one more than the cheapest set of input values that fixes
//! it. Write Σ for a sum over the inputs and min for the least of them:
//!
//! | Gate | CC0 of the output | CC1 of the output |
//! |---|---|---|
//! | `BUF` | CC0(a) + 1 | CC1(a) + 1 |
//! | `NOT` | CC1(a) + 1 | CC0(a) + 1 |
//! | `AND` | min CC0 + 1 | Σ CC1 + 1 |
//! | `NAND` | Σ CC1 + 1 | min CC0 + 1 |
//! | `OR` | Σ CC0 + 1 | min CC1 + 1 |
//! | `NOR` | min CC1 + 1 | Σ CC0 + 1 |
//! | `XOR` | cheapest even-parity input values + 1 | cheapest odd-parity input values + 1 |
//! | `XNOR` | cheapest odd-parity input values + 1 | cheapest even-parity input values + 1 |
//! | `MUX` | min(CC0(sel) + CC0(d0), CC1(sel) + CC0(d1), CC0(d0) + CC0(d1)) + 1 | the same with CC1 of the data inputs |
//! | `TIE0` | 1 | [`UNREACHABLE`](Scoap::UNREACHABLE) |
//! | `TIE1` | [`UNREACHABLE`](Scoap::UNREACHABLE) | 1 |
//!
//! The cited paper states the rule for a two-input exclusive OR. The rows
//! for a wider `XOR` and for `MUX` apply the same principle to this
//! crate's primitives: the cost of a parity is the least sum of one
//! controllability per input over the input values with that parity, and
//! a multiplexer is fixed either by its select and the selected data input
//! or by both data inputs agreeing, as in the simulator.
//!
//! # Observability
//!
//! An observation pin, which is a primary output or a scan cell data
//! input, has CO = 0. The CO of a gate input is one more than the CO of
//! the gate's output plus the cost of the side input values that let the
//! input through:
//!
//! | Gate | Side cost of observing one input |
//! |---|---|
//! | `BUF`, `NOT` | 0 |
//! | `AND`, `NAND` | Σ CC1 of the other inputs |
//! | `OR`, `NOR` | Σ CC0 of the other inputs |
//! | `XOR`, `XNOR` | Σ min(CC0, CC1) of the other inputs |
//! | `MUX` data input `i` | CC`i`(sel) |
//! | `MUX` select | min(CC0(d0) + CC1(d1), CC1(d0) + CC0(d1)) |
//!
//! The CO of a net, which is a fanout stem, is the least CO among its
//! sink pins, the fanout branches. A net nothing reads is
//! [`UNREACHABLE`](Scoap::UNREACHABLE).
//!
//! # What the numbers are not
//!
//! Each measure treats the inputs of a gate as independent, so it is an
//! estimate wherever fanout reconverges, and the sums saturate at
//! [`UNREACHABLE`](Scoap::UNREACHABLE). They order choices. They never
//! show that a value cannot be set or seen.

use crate::fault::{FaultSite, GateKind, NetId, Netlist};

/// The SCOAP measures of every net and sink pin of one [`Netlist`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Scoap {
    /// `[CC0, CC1]` of every net.
    controllability: Vec<[u64; 2]>,
    stem_observability: Vec<u64>,
    pin_observability: Vec<u64>,
}

impl Scoap {
    /// The measure of a value no input assignment is known to reach, and
    /// the value at which every sum saturates.
    pub const UNREACHABLE: u64 = u64::MAX;

    /// Computes the measures of `netlist`: the controllabilities in
    /// topological order, then the observabilities in the reverse order.
    pub fn new(netlist: &Netlist) -> Self {
        let mut controllability = vec![[1, 1]; netlist.num_nets()];
        let mut inputs = Vec::new();
        for &id in netlist.topological_order() {
            let gate = netlist.gate(id);
            inputs.clear();
            inputs.extend(gate.inputs().iter().map(|net| controllability[net.index()]));
            controllability[gate.output().index()] = output_controllability(gate.kind(), &inputs);
        }

        let mut pin_observability = vec![Self::UNREACHABLE; netlist.num_pins()];
        for &pin in netlist.combinational_outputs() {
            pin_observability[pin.index()] = 0;
        }
        let stem = |net: NetId, pins: &[u64]| {
            let branches = netlist.fanout(net).iter().map(|pin| pins[pin.index()]);
            branches.min().unwrap_or(Self::UNREACHABLE)
        };
        let mut stem_observability = vec![Self::UNREACHABLE; netlist.num_nets()];
        // Every reader of a gate's output is a later gate or an observation
        // pin, so in reverse order its pins are final.
        for &id in netlist.topological_order().iter().rev() {
            let gate = netlist.gate(id);
            let output = stem(gate.output(), &pin_observability);
            stem_observability[gate.output().index()] = output;
            inputs.clear();
            inputs.extend(gate.inputs().iter().map(|net| controllability[net.index()]));
            for (position, pin) in gate.input_pins().enumerate() {
                pin_observability[pin.index()] = output
                    .saturating_add(side_cost(gate.kind(), &inputs, position))
                    .saturating_add(1);
            }
        }
        for &net in netlist.combinational_inputs() {
            stem_observability[net.index()] = stem(net, &pin_observability);
        }
        Self {
            controllability,
            stem_observability,
            pin_observability,
        }
    }

    /// Returns CC1 of `net` if `value` is `true` and CC0 otherwise.
    ///
    /// # Panics
    ///
    /// Panics if `net` is out of range for the netlist measured.
    pub fn controllability(&self, net: NetId, value: bool) -> u64 {
        self.controllability[net.index()][usize::from(value)]
    }

    /// Returns CO of `site`: of the net for a stem, of the pin for a
    /// fanout branch.
    ///
    /// # Panics
    ///
    /// Panics if `site` is out of range for the netlist measured.
    pub fn observability(&self, site: FaultSite) -> u64 {
        match site {
            FaultSite::Stem(net) => self.stem_observability[net.index()],
            FaultSite::Pin(pin) => self.pin_observability[pin.index()],
        }
    }
}

/// Returns `[CC0, CC1]` of the output of a `kind` gate from the `[CC0,
/// CC1]` of its inputs, in position order.
fn output_controllability(kind: GateKind, inputs: &[[u64; 2]]) -> [u64; 2] {
    let all = |value: usize| {
        inputs
            .iter()
            .fold(0u64, |sum, input| sum.saturating_add(input[value]))
    };
    let any = |value: usize| {
        let costs = inputs.iter().map(|input| input[value]);
        costs.min().unwrap_or(Scoap::UNREACHABLE)
    };
    let [zero, one] = match kind {
        GateKind::Buf => inputs[0],
        GateKind::Not => [inputs[0][1], inputs[0][0]],
        GateKind::And => [any(0), all(1)],
        GateKind::Nand => [all(1), any(0)],
        GateKind::Or => [all(0), any(1)],
        GateKind::Nor => [any(1), all(0)],
        GateKind::Xor | GateKind::Xnor => {
            // The cheapest input values of each parity, one input at a time.
            let start = [0, Scoap::UNREACHABLE];
            let [even, odd] = inputs.iter().fold(start, |[even, odd], input| {
                [
                    even.saturating_add(input[0])
                        .min(odd.saturating_add(input[1])),
                    even.saturating_add(input[1])
                        .min(odd.saturating_add(input[0])),
                ]
            });
            if kind == GateKind::Xor {
                [even, odd]
            } else {
                [odd, even]
            }
        }
        GateKind::Mux => {
            let data0 = inputs[GateKind::MUX_DATA0];
            let data1 = inputs[GateKind::MUX_DATA1];
            let select = inputs[GateKind::MUX_SELECT];
            let fixed_at = |value: usize| {
                let through0 = select[0].saturating_add(data0[value]);
                let through1 = select[1].saturating_add(data1[value]);
                let agreeing = data0[value].saturating_add(data1[value]);
                through0.min(through1).min(agreeing)
            };
            [fixed_at(0), fixed_at(1)]
        }
        GateKind::Tie0 => [0, Scoap::UNREACHABLE],
        GateKind::Tie1 => [Scoap::UNREACHABLE, 0],
    };
    [zero.saturating_add(1), one.saturating_add(1)]
}

/// Returns the cost of the side input values that let the input at
/// `position` of a `kind` gate reach its output, from the `[CC0, CC1]` of
/// every input.
fn side_cost(kind: GateKind, inputs: &[[u64; 2]], position: usize) -> u64 {
    let others = |cost: fn(&[u64; 2]) -> u64| {
        let sides = inputs.iter().enumerate();
        sides
            .filter(|&(side, _)| side != position)
            .fold(0u64, |sum, (_, input)| sum.saturating_add(cost(input)))
    };
    match kind {
        GateKind::Buf | GateKind::Not | GateKind::Tie0 | GateKind::Tie1 => 0,
        GateKind::And | GateKind::Nand => others(|input| input[1]),
        GateKind::Or | GateKind::Nor => others(|input| input[0]),
        GateKind::Xor | GateKind::Xnor => others(|input| input[0].min(input[1])),
        GateKind::Mux => {
            let data0 = inputs[GateKind::MUX_DATA0];
            let data1 = inputs[GateKind::MUX_DATA1];
            let select = inputs[GateKind::MUX_SELECT];
            match position {
                GateKind::MUX_DATA0 => select[0],
                GateKind::MUX_DATA1 => select[1],
                _ => data0[0]
                    .saturating_add(data1[1])
                    .min(data0[1].saturating_add(data1[0])),
            }
        }
    }
}
