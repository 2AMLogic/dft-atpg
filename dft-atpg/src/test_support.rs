//! Helpers shared by the unit tests of more than one module.
//!
//! [`evaluate_combinational`] is the combinational walk the scan simulator
//! and the replay model share: a two-valued evaluation of every gate, by
//! the definition documented on [`GateKind`], in topological order.
//! Provenance: original construction from first principles.

use crate::fault::{GateKind, Netlist};

/// Evaluates every gate of `netlist` in topological order and writes each
/// gate's output into `values`, which holds one entry per net in net
/// index order. A gate's output is the value the definition documented on
/// [`GateKind`] gives from its inputs. Every other entry of `values` is
/// read as it stands and left alone, so the primary inputs, the scan cell
/// outputs and the caller's own state reach the gates.
pub(crate) fn evaluate_combinational(netlist: &Netlist, values: &mut [bool]) {
    for &id in netlist.topological_order() {
        let gate = netlist.gate(id);
        let inputs: Vec<bool> = gate
            .inputs()
            .iter()
            .map(|&net| values[net.index()])
            .collect();
        values[gate.output().index()] = match gate.kind() {
            GateKind::Buf => inputs[0],
            GateKind::Not => !inputs[0],
            GateKind::And => inputs.iter().all(|&value| value),
            GateKind::Nand => !inputs.iter().all(|&value| value),
            GateKind::Or => inputs.iter().any(|&value| value),
            GateKind::Nor => !inputs.iter().any(|&value| value),
            GateKind::Xor => inputs.iter().filter(|&&value| value).count() % 2 == 1,
            GateKind::Xnor => inputs.iter().filter(|&&value| value).count() % 2 == 0,
            GateKind::Mux => {
                if inputs[GateKind::MUX_SELECT] {
                    inputs[GateKind::MUX_DATA1]
                } else {
                    inputs[GateKind::MUX_DATA0]
                }
            }
            GateKind::Tie0 => false,
            GateKind::Tie1 => true,
        };
    }
}
