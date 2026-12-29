//! Scan design-rule check and full-scan insertion.
//!
//! A [`Design`] is a gate-level netlist of the [`fault`] primitives whose
//! scan cells are flip-flops. A [`DesignBuilder`] declares nets, gates,
//! primary inputs and outputs exactly as [`fault::NetlistBuilder`] does,
//! and [`add_flip_flop`](DesignBuilder::add_flip_flop) adds a flip-flop
//! as a scan cell with its [`Clock`] and [`Reset`]. The cell drives a
//! pseudo-primary input and its data input is a pseudo-primary output, so
//! the logic between the flip-flops is combinational and levelized.
//!
//! # What a design must be
//!
//! - Every flip-flop samples on the **rising** edge of **one** clock net,
//!   and a **primary input drives that net directly**: not through a gate,
//!   and not from a flip-flop.
//! - A flip-flop has no reset, or one **synchronous** reset
//!   ([`Reset::Synchronous`]): while its net is 1, the next state is its
//!   `value` whatever the data input is. [`Reset::Asynchronous`] is not
//!   supported.
//! - Every name is a plain Verilog identifier, neither the module nor a
//!   net is named after a Verilog keyword of IEEE 1364, and no net is
//!   called `scan_in`, `scan_out` or `scan_en`.
//! - At least one flip-flop, and a chain count from 1 up to the number of
//!   flip-flops.
//!
//! [`Design::drc`] reports everything else as a bounded list of
//! [`Diagnostic`]s, and [`Design::stitch`] creates nothing for a design
//! that fails: the Verilog and the JSON map exist only for one that
//! passes.
//!
//! # Insertion
//!
//! [`Design::stitch`] turns every flip-flop `u`, whose data input reads
//! `d`, into a muxed-D scan cell, the scan flip-flop of classical scan
//! design (M. J. Y. Williams and J. B. Angell, *Enhancing testability of
//! large-scale integrated circuits via test points and additional test
//! logic*, IEEE Transactions on Computers C-21(1), 1973):
//!
//! | New net | Driven by |
//! |---|---|
//! | `u_fd` | the data with the reset applied: `d AND NOT rst` when the reset value is 0, `d OR rst` when it is 1. Only for a flip-flop with a synchronous reset. |
//! | `u_sd` | `scan_en ? si : u_fd`, where `si` is `scan_in[k]` for the first flip-flop of chain `k` and the output of the flip-flop before it in the chain for any other |
//!
//! `u` itself samples `u_sd` and loses its reset, so in the stitched
//! design the reset keeps its priority over the data while `scan_en` is 0
//! and the multiplexer overrides it while `scan_en` is 1. `scan_in[k]` and
//! `scan_en` are new primary inputs after the original ones. A generated
//! net takes its name, or the first of `<name>_1`, `<name>_2`, ... that no
//! net has yet, so it never replaces one. The flip-flops reset to 0 by one
//! net share one inverter on it, named `<rst>_n`.
//!
//! # Chains
//!
//! The flip-flops are ordered by name. With `n` of them and `N` chains,
//! chain `k` takes the next `n / N + 1` while `k < n % N` and `n / N`
//! afterwards, so every chain has `⌈n / N⌉` or `⌊n / N⌋` flip-flops and
//! each flip-flop is in exactly one. [`ChainMap`] holds them and
//! [`Stitched::chain_map_json`] writes them.
//!
//! # Shift order
//!
//! With `scan_en` at 1, a rising clock edge moves the state one step
//! along every chain: the first flip-flop takes `scan_in[k]`, each one
//! after it takes the output of the one before it, and the last drives
//! `scan_out[k]`. Number the edges of a shift from 0 and let `M` be
//! `shift_cycles`, the length of the longest chain.
//!
//! - **Load.** After `M` edges, the flip-flop at position `p` of a chain
//!   of length `L` (position 0 is the first in `flops`) holds the bit
//!   `scan_in[k]` carried at edge `M - 1 - p`. To load `b` into position
//!   `p`, present `b` at edge `M - 1 - p`. The first bit shifted in
//!   enters `first_shift_in` and ends in `first_shift_out`; the last bit
//!   ends in `first_shift_in`.
//! - **Unload.** After a capture with `scan_en` at 0, a shift shows at
//!   `scan_out[k]`, between edge `t` and edge `t + 1`, the state the
//!   flip-flop at position `L - 1 - t` had at the capture. So
//!   `first_shift_out` is observed first and `first_shift_in` last, which
//!   reproduces the order the bits were loaded in.
//! - **Unequal lengths.** A chain shorter than `M` takes its `L` load
//!   bits on the last `L` edges; the `M - L` edges before them carry
//!   don't-cares for it. Its `L` response bits come out on the first `L`
//!   cycles of the unload and the cycles after them carry don't-cares.
//!
//! # The JSON map
//!
//! [`Stitched::chain_map_json`] writes one object whose members come in
//! this order: `schema` (always `"dft-atpg/scan-chain-map/1"`), `module`,
//! `clock` (the common clock net), `scan_en`, `num_flops`, `num_chains`,
//! `shift_cycles` and `chains`. Each chain is one object, in index order,
//! with `index`, `scan_in` and `scan_out` (the port bit of that chain,
//! such as `scan_in[0]`), `length`, `flops` (the flip-flops by name, in
//! shift order), `first_shift_in` and `first_shift_out`. The same design
//! gives the same text whatever order it was declared in, and the map
//! alone is enough to derive both orders for every chain.
//!
//! [`Stitched::verilog`] declares `scan_in` and `scan_out` as `[N - 1:0]`
//! vectors, one bit per chain, and `scan_en` as a single wire, after the
//! ports the design had.
//!
//! ```
//! use dft_atpg::fault::GateKind;
//! use dft_atpg::scan::{Clock, DesignBuilder, Reset};
//!
//! let mut builder = DesignBuilder::new("counter");
//! let clk = builder.net("clk");
//! builder.add_primary_input(clk);
//! let rst = builder.net("rst");
//! builder.add_primary_input(rst);
//! let (d, q) = (builder.net("d"), builder.net("q"));
//! builder.add_gate(GateKind::Not, d, &[q]);
//! builder.add_flip_flop(
//!     "bit",
//!     d,
//!     q,
//!     Clock::rising(clk),
//!     Reset::Synchronous { net: rst, value: false },
//! );
//! let design = builder.build()?;
//!
//! design.drc(1)?;
//! let stitched = design.stitch(1)?;
//! assert_eq!(stitched.chain_map().shift_cycles(), 1);
//! assert_eq!(stitched.chain_map().chains()[0].index(), 0);
//! assert!(stitched.verilog().contains("assign bit_sd = scan_en ? scan_in[0] : bit_fd;"));
//! assert!(stitched.chain_map_json().contains("\"first_shift_in\": \"bit\""));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! [`fault`]: crate::fault

mod capture;
mod design;
mod drc;
mod json;
mod reader;
mod stitch;
#[cfg(test)]
mod tests;
mod verilog;

pub use capture::CaptureError;
pub use design::{Clock, ClockEdge, Design, DesignBuilder, FlipFlop, Reset};
pub use drc::{Diagnostic, Diagnostics, MAX_REPORTED_DIAGNOSTICS};
pub use reader::{parse_structural_module, ParsedModule};
pub use stitch::{Chain, ChainMap, Stitched};

/// The name of the scan input port of a stitched design, a vector of one
/// bit per chain.
pub const SCAN_IN: &str = "scan_in";

/// The name of the scan output port of a stitched design, a vector of one
/// bit per chain.
pub const SCAN_OUT: &str = "scan_out";

/// The name of the scan enable port of a stitched design.
pub const SCAN_EN: &str = "scan_en";
