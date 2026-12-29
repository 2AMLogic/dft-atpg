//! The capture-mode view of a stitched design. Written from scratch for this
//! crate.

use std::collections::{HashMap, HashSet};

use crate::fault::{Driver, GateKind, NetId, Netlist, NetlistBuilder, NetlistError};

use super::Stitched;

impl Stitched {
    /// Returns the combinational netlist a stuck-at test of this design is
    /// generated on: the stitched design with `scan_en` at 0 and the clock
    /// held, so the scan multiplexers are gone and synchronous resets remain
    /// as functional data gates.
    ///
    /// Its primary inputs are those of the design before scan other than the
    /// clock, in order. Its scan cells are those of the stitched design in
    /// identity order, which is chain 0 from its first flip-flop, then
    /// chain 1 and so on. A clock that the logic or a primary output reads
    /// is tied to 0.
    ///
    /// # Errors
    ///
    /// Returns what [`NetlistBuilder::build`] does.
    pub fn capture_netlist(&self) -> Result<Netlist, NetlistError> {
        let netlist = self.design().netlist();
        let first = netlist
            .scan_cells()
            .next()
            .expect("a chain has a flip-flop");
        let clock = self.design().flip_flop(first).clock().net;

        let mut scan_muxes = HashSet::with_capacity(netlist.num_scan_cells());
        let mut data = Vec::with_capacity(netlist.num_scan_cells());
        for cell in netlist.scan_cells() {
            let scanned = netlist.pin(netlist.scan_cell(cell).d).net;
            let Driver::Gate(mux) = netlist.driver(scanned) else {
                unreachable!("a stitched flip-flop reads its scan multiplexer");
            };
            scan_muxes.insert(mux);
            data.push(netlist.gate(mux).inputs()[GateKind::MUX_DATA0]);
        }

        let outputs = self.original_outputs();
        let clock_is_read = netlist
            .gates()
            .filter(|gate| !scan_muxes.contains(gate))
            .any(|gate| netlist.gate(gate).inputs().contains(&clock))
            || outputs.contains(&clock);

        let mut builder = NetlistBuilder::new();
        let mut mapped: HashMap<NetId, NetId> = HashMap::new();
        let mut map = |builder: &mut NetlistBuilder, net: NetId| {
            *mapped
                .entry(net)
                .or_insert_with(|| builder.net(netlist.net_name(net)))
        };

        for &input in self.original_inputs() {
            if input != clock {
                let net = map(&mut builder, input);
                builder.add_primary_input(net);
            }
        }
        if clock_is_read {
            let net = map(&mut builder, clock);
            builder.add_gate(GateKind::Tie0, net, &[]);
        }
        for cell in netlist.scan_cells() {
            let q = map(&mut builder, netlist.scan_cell(cell).q);
            let d = map(&mut builder, data[cell.index()]);
            builder.add_scan_cell(q, d);
        }
        for gate in netlist.gates() {
            if scan_muxes.contains(&gate) {
                continue;
            }
            let view = netlist.gate(gate);
            let output = map(&mut builder, view.output());
            let inputs: Vec<NetId> = view
                .inputs()
                .iter()
                .map(|&net| map(&mut builder, net))
                .collect();
            builder.add_gate(view.kind(), output, &inputs);
        }
        for net in outputs {
            let net = map(&mut builder, net);
            builder.add_primary_output(net);
        }
        builder.build()
    }
}
