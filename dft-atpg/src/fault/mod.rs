//! The structural netlist that the stuck-at and transition fault analyses
//! and simulations share.
//!
//! A [`Netlist`] is a directed acyclic graph of primitive gates
//! ([`GateKind`]) joined by nets:
//!
//! - A **net** ([`NetId`]) has exactly one [`Driver`]: a primary input, a
//!   scan cell output or a gate output. As a fault site the net is the
//!   *stem*: a fault there is seen by everything that reads the net.
//! - A **sink pin** ([`PinId`]) is one place where one net is read: an input
//!   position of a gate, a primary output or a scan cell data input
//!   ([`Sink`]). Each is a *fanout branch* of its net: a fault there is seen
//!   by that reader alone. Two inputs of one gate tied to the same net are
//!   two pins. [`Netlist::fanout`] lists the pins of a net, and a net with
//!   one pin still has a stem and a pin. [`CollapsedFaults`] enumerates
//!   both and records their same-polarity equivalence.
//! - A **scan cell** ([`ScanCellId`]) cuts the graph at a state element. The
//!   net it drives is a *pseudo-primary input* and the pin it captures is a
//!   *pseudo-primary output*, with no edge from one to the other.
//!
//! [`Netlist::combinational_inputs`] and [`Netlist::combinational_outputs`]
//! are the whole controllable and observable boundary of the combinational
//! logic, and [`Netlist::topological_order`] evaluates it driver before
//! sink. A [`NetlistBuilder`] accepts declarations in any order and reports
//! invalid connectivity as a [`NetlistError`].
//!
//! The same sites also carry [`TransitionFault`]s, slow to rise or to
//! fall, which two-frame simulation detects; see [`transition_faults`] for
//! that universe and [`CollapsedTransitionFaults`] for its equivalence
//! classes.
//!
//! A netlist read with a Liberty [`Library`](liberty::Library) holds
//! library cell instances, expanded into internal gates. The input pin
//! `u1/A` of an instance is a sink pin of the net it reads, and a fault
//! there reaches every use of the pin inside the cell and nothing else;
//! nothing else inside the expansion is a fault site, and
//! [`Netlist::fault_sites`] lists exactly the sites of the design.
//!
//! ```
//! use dft_atpg::fault::{CollapsedFaults, Driver, GateKind, NetlistBuilder};
//!
//! let mut builder = NetlistBuilder::new();
//! let (a, b, y) = (builder.net("a"), builder.net("b"), builder.net("y"));
//! builder.add_primary_input(a);
//! builder.add_primary_input(b);
//! let nand = builder.add_gate(GateKind::Nand, y, &[a, b]);
//! builder.add_primary_output(y);
//! let netlist = builder.build()?;
//!
//! assert_eq!(netlist.driver(y), Driver::Gate(nand));
//! assert_eq!(netlist.fanout(a), [netlist.gate(nand).input_pin(0)]);
//! assert_eq!(netlist.topological_order(), [nand]);
//!
//! let faults = CollapsedFaults::new(&netlist);
//! assert_eq!((faults.raw_count(), faults.collapsed_count()), (12, 3));
//! # Ok::<(), dft_atpg::fault::NetlistError>(())
//! ```

mod canonical;
mod collapse;
pub mod liberty;
mod netlist;
mod primitive;
mod transition;
pub mod verilog;

pub(crate) use collapse::FaultSites;
pub use collapse::{CollapsedFaults, FaultCoverage, FaultMapping, FaultSite, StuckAtFault};
pub use netlist::{
    CellPin, Driver, Gate, GateId, NetId, Netlist, NetlistBuilder, NetlistError, Pin, PinId,
    ScanCell, ScanCellId, Sink, MAX_REPORTED_CYCLE_NETS,
};
pub use primitive::{Arity, GateKind};
pub use transition::{
    transition_faults, CollapsedTransitionFaults, Transition, TransitionFault,
    TransitionFaultMapping,
};
pub use verilog::{
    parse_verilog, parse_verilog_with_library, tokenize_verilog, VerilogError, VerilogToken,
};
