//! The stitched design as IEEE 1364 Verilog.
//!
//! One continuous assignment per primitive gate and one clocked `always`
//! block per flip-flop, whose output net is declared `reg`. Written from
//! scratch for this crate.

use std::fmt::{self, Write};

use crate::fault::{Driver, GateKind, NetId};

use super::{Stitched, SCAN_EN, SCAN_IN, SCAN_OUT};

/// Appends one formatted line to `out`, which cannot fail on a `String`.
fn line(out: &mut String, args: fmt::Arguments<'_>) {
    out.write_fmt(args)
        .expect("writing to a `String` cannot fail");
}

/// Returns the Verilog expression of one gate over the net expressions
/// `inputs`, in pin order.
fn expression(kind: GateKind, inputs: &[&str]) -> String {
    let joined = |operator: &str| inputs.join(operator);
    match kind {
        GateKind::Buf => inputs[0].to_owned(),
        GateKind::Not => format!("~{}", inputs[0]),
        GateKind::And => joined(" & "),
        GateKind::Nand => format!("~({})", joined(" & ")),
        GateKind::Or => joined(" | "),
        GateKind::Nor => format!("~({})", joined(" | ")),
        GateKind::Xor => joined(" ^ "),
        GateKind::Xnor => format!("~({})", joined(" ^ ")),
        GateKind::Mux => format!(
            "{} ? {} : {}",
            inputs[GateKind::MUX_SELECT],
            inputs[GateKind::MUX_DATA1],
            inputs[GateKind::MUX_DATA0]
        ),
        GateKind::Tie0 => "1'b0".to_owned(),
        GateKind::Tie1 => "1'b1".to_owned(),
    }
}

/// Returns `reg` for a net a flip-flop drives and `wire` for any other.
fn kind(stitched: &Stitched, net: NetId) -> &'static str {
    match stitched.design().netlist().driver(net) {
        Driver::PseudoPrimaryInput(_) => "reg",
        _ => "wire",
    }
}

/// Appends the port declarations: the ports the design had before scan,
/// then the scan ports, each on its own line.
fn ports(stitched: &Stitched, out: &mut String) {
    let netlist = stitched.design().netlist();
    let chains = stitched.chain_map().num_chains();
    let inputs = stitched.original_inputs();
    let outputs = stitched.original_outputs();
    for &net in inputs {
        let direction = if outputs.contains(&net) {
            "inout"
        } else {
            "input"
        };
        line(
            out,
            format_args!("  {direction} wire {},\n", netlist.net_name(net)),
        );
    }
    for &net in &outputs {
        if !inputs.contains(&net) {
            line(
                out,
                format_args!(
                    "  output {} {},\n",
                    kind(stitched, net),
                    netlist.net_name(net)
                ),
            );
        }
    }
    let last = chains - 1;
    line(out, format_args!("  input wire [{last}:0] {SCAN_IN},\n"));
    line(out, format_args!("  output wire [{last}:0] {SCAN_OUT},\n"));
    line(out, format_args!("  input wire {SCAN_EN}\n"));
}

/// Returns the body of the module: its declarations, assignments and
/// flip-flops.
fn body(stitched: &Stitched) -> String {
    let netlist = stitched.design().netlist();
    let name = |net: NetId| netlist.net_name(net);
    // The scan ports are primary inputs too, so every net a port covers
    // is left to the port declarations.
    let is_port = |net: NetId| {
        netlist.primary_inputs().contains(&net)
            || netlist
                .primary_outputs()
                .iter()
                .any(|&pin| netlist.pin(pin).net == net)
    };

    let mut declarations = String::new();
    for net in netlist.nets() {
        if !is_port(net) {
            line(
                &mut declarations,
                format_args!("  {} {};\n", kind(stitched, net), name(net)),
            );
        }
    }

    let mut assigns = String::new();
    for gate in netlist.gates() {
        let view = netlist.gate(gate);
        let inputs: Vec<&str> = view.inputs().iter().map(|&net| name(net)).collect();
        line(
            &mut assigns,
            format_args!(
                "  assign {} = {};\n",
                name(view.output()),
                expression(view.kind(), &inputs)
            ),
        );
    }

    let mut flip_flops = String::new();
    for cell in netlist.scan_cells() {
        let q = netlist.scan_cell(cell).q;
        let clock = stitched.design().flip_flop(cell).clock().net;
        line(
            &mut flip_flops,
            format_args!(
                "  always @(posedge {}) begin\n    {} <= {};\n  end\n",
                name(clock),
                name(q),
                name(netlist.pin(netlist.scan_cell(cell).d).net)
            ),
        );
    }

    let mut outputs = String::new();
    for chain in stitched.chain_map().chains() {
        let last = *chain.flip_flops().last().expect("a chain has a flip-flop");
        let q = netlist.scan_cell(last).q;
        line(
            &mut outputs,
            format_args!("  assign {SCAN_OUT}[{}] = {};\n", chain.index(), name(q)),
        );
    }

    let mut body = String::new();
    for section in [declarations, assigns, flip_flops, outputs] {
        if !section.is_empty() {
            body.push_str(&section);
            body.push('\n');
        }
    }
    body
}

/// Returns `stitched` as Verilog.
pub(super) fn write(stitched: &Stitched) -> String {
    let mut out = String::new();
    line(
        &mut out,
        format_args!("module {} (\n", stitched.design().module()),
    );
    ports(stitched, &mut out);
    line(&mut out, format_args!(");\n"));
    out.push_str(&body(stitched));
    line(&mut out, format_args!("endmodule\n"));
    out
}
