//! Helpers shared by the unit tests of more than one module.
//!
//! [`evaluate_combinational`] is the combinational walk the scan simulator
//! and the replay model share: a two-valued evaluation of every gate, by
//! the definition documented on [`GateKind`], in topological order. The
//! scan and export tests also share the helpers that build and stitch their
//! fixtures and the [`Bits`] generator that draws their stimulus.
//! Provenance: original construction from first principles.

use crate::fault::{GateKind, NetId, Netlist};
use crate::scan::{Design, DesignBuilder, Stitched};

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

/// A deterministic bit generator: the xorshift triple
/// `x ^= x << 13; x ^= x >> 7; x ^= x << 17` of G. Marsaglia, *Xorshift
/// RNGs*, Journal of Statistical Software 8(14), 2003.
pub(crate) struct Bits(pub(crate) u64);

impl Bits {
    pub(crate) fn next(&mut self) -> bool {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0 >> 63 == 1
    }
}

/// A net of `builder` for each of `names`.
pub(crate) fn nets<const N: usize>(builder: &mut DesignBuilder, names: [&str; N]) -> [NetId; N] {
    names.map(|name| builder.net(name))
}

/// A primary input of `builder` for each of `names`.
pub(crate) fn inputs<const N: usize>(builder: &mut DesignBuilder, names: [&str; N]) -> [NetId; N] {
    names.map(|name| {
        let net = builder.net(name);
        builder.add_primary_input(net);
        net
    })
}

/// Builds a design that must be valid.
pub(crate) fn build(builder: DesignBuilder) -> Design {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

/// Stitches a design that must be stitchable into `chains` chains.
pub(crate) fn stitch(design: &Design, chains: usize) -> Stitched {
    design
        .stitch(chains)
        .unwrap_or_else(|error| panic!("a stitchable design was rejected: {error}"))
}

/// The flip-flops of every chain, by name and in shift order.
pub(crate) fn chain_names(stitched: &Stitched) -> Vec<Vec<&str>> {
    stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| {
            chain
                .flip_flops()
                .iter()
                .map(|&cell| stitched.design().flip_flop(cell).name())
                .collect()
        })
        .collect()
}
