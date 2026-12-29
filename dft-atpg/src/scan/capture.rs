//! The capture-mode view of a stitched design. Written from scratch for this
//! crate.

use std::collections::{HashMap, HashSet};
use std::fmt;

use crate::fault::{Driver, GateKind, NetId, Netlist, NetlistBuilder, NetlistError};

use super::Stitched;

/// Why a stitched design has no capture netlist.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum CaptureError {
    /// The clock reaches the data input or the reset of a flip-flop,
    /// directly or through logic. What such a flip-flop takes at the clock
    /// edge depends on the order in which a simulator or the circuit sees
    /// the two change, so a model with the clock held does not describe it.
    ClockData {
        /// The clock net.
        clock: String,
        /// The first flip-flop, in scan cell order, that the clock reaches.
        flip_flop: String,
    },
    /// The netlist could not be built.
    Netlist(NetlistError),
}

impl fmt::Display for CaptureError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ClockData { clock, flip_flop } => write!(
                f,
                "the clock `{clock}` reaches the data or reset of flip-flop `{flip_flop}`, which the capture model does not describe"
            ),
            Self::Netlist(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for CaptureError {}

impl Stitched {
    /// Returns the combinational netlist a stuck-at test of this design is
    /// generated on: the stitched design with `scan_en` at 0 and the clock
    /// held, so the scan multiplexers are gone and synchronous resets remain
    /// as functional data gates.
    ///
    /// Its primary inputs are those of the design before scan other than the
    /// clock, in order. Its scan cells are those of the stitched design in
    /// identity order, which is chain 0 from its first flip-flop, then
    /// chain 1 and so on. A clock that a primary output reads, or logic
    /// that feeds no flip-flop, is tied to 0.
    ///
    /// # Errors
    ///
    /// Returns [`CaptureError::ClockData`] if the clock reaches what a
    /// flip-flop captures, and otherwise what [`NetlistBuilder::build`]
    /// does, as [`CaptureError::Netlist`].
    pub fn capture_netlist(&self) -> Result<Netlist, CaptureError> {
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

        // Walks the fan-in of each captured net. A net seen for an earlier
        // flip-flop did not lead to the clock, so it is not walked again.
        let mut seen = HashSet::new();
        for (cell, &net) in netlist.scan_cells().zip(&data) {
            let mut pending = vec![net];
            while let Some(net) = pending.pop() {
                if net == clock {
                    return Err(CaptureError::ClockData {
                        clock: netlist.net_name(clock).to_owned(),
                        flip_flop: self.design().flip_flop(cell).name().to_owned(),
                    });
                }
                if seen.insert(net) {
                    if let Driver::Gate(gate) = netlist.driver(net) {
                        pending.extend_from_slice(netlist.gate(gate).inputs());
                    }
                }
            }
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
        builder.build().map_err(CaptureError::Netlist)
    }
}
