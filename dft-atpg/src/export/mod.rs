//! Testbenches exported from a stitched design.
//!
//! [`Testbench`] is a self-checking IEEE 1364 Verilog testbench that
//! replays a list of [`Pattern`]s on a [`Stitched`] design, stops on the
//! first response that differs from the one expected and finishes when
//! every pattern passed. The patterns come from the caller: the emitter
//! runs none of them itself. Every pattern is shifted in and out in full,
//! or, under [`Load::Parallel`], set and read directly but for a chosen
//! number of shift cycles.
//!
//! [`Stil`] writes the same list of [`Pattern`]s as one IEEE 1450 STIL
//! document, for a tester or another tool. Its module documentation holds
//! the subset it writes, its timing and the errors it returns.
//!
//! # The pattern input contract
//!
//! A [`Pattern`] is one scan test. Every position below is a position in
//! the chain map: `flops[0]` of a chain is its `first_shift_in`.
//!
//! | Member | Length | An entry is |
//! |---|---|---|
//! | [`capture`](Pattern::capture) | one [`Capture`] | the functional edges between the load and the unload: one that captures ([`Capture::Single`]), two with the primary inputs held, launch then capture ([`Capture::LaunchOnCapture`]), or one that captures after the load itself launches ([`Capture::LaunchOnShift`]) |
//! | [`load`](Pattern::load) | one vector per chain, each as long as the chain | the bit the flip-flop at position `p` of chain `k` holds once the load is over |
//! | [`pushed_out`](Pattern::pushed_out) | one bit per chain under [`Capture::LaunchOnShift`], none otherwise | the bit the launch edge pushes out of chain `k`: what its last flip-flop holds one edge before the load is over |
//! | [`inputs`](Pattern::inputs) | one bit per primary input other than the clock, in declaration order | the value on that input from the start of the load until the capture edge, over both frames of a launch-on-capture or launch-on-shift test |
//! | [`outputs`](Pattern::outputs) | one bit per primary output, in declaration order | what that output shows once the capture inputs have settled, before the capture edge; under launch on capture or launch on shift, in frame 2, before the last edge |
//! | [`response`](Pattern::response) | one vector per chain, each as long as the chain | the state the flip-flop at position `p` of chain `k` holds after the capture edge, the second one under launch on capture |
//!
//! - The clock is a primary input of the design and the bench drives it,
//!   so it takes no bit in [`inputs`](Pattern::inputs).
//! - A synchronous reset net is an ordinary input: the pattern supplies it
//!   in [`inputs`](Pattern::inputs). It is driven from the start of the
//!   load, where `scan_en` at 1 overrides it, and takes effect at the
//!   capture edge alone.
//! - A net that is both a primary input and a primary output is an `inout`
//!   port. It takes a bit in [`inputs`](Pattern::inputs) and one in
//!   [`outputs`](Pattern::outputs), and the bench drives it through a net
//!   so that it can read it back.
//! - [`load`](Pattern::load), [`pushed_out`](Pattern::pushed_out) and
//!   [`inputs`](Pattern::inputs) are always 0 or 1. An `x` on any would
//!   reach the logic, and each simulator resolves it its own way, so a
//!   don't-care there is filled before the pattern is built.
//! - Every identifier the bench declares begins with `tb_`, or with the
//!   first of `tb1_`, `tb2_`, ... that neither the module nor a port of the
//!   design begins with, and its module is `<module>_tb` unless a port has
//!   that name. Nothing the bench names is the design or a port of it.
//!
//! [`Testbench::new`] checks every pattern against the design and returns
//! the first [`PatternError`]: an empty list, a [`load`](Pattern::load) or
//! [`response`](Pattern::response) without one vector per chain or with a
//! vector longer or shorter than its chain, a
//! [`pushed_out`](Pattern::pushed_out) that is not empty outside launch on
//! shift or not one bit per chain under it, an
//! [`inputs`](Pattern::inputs) or [`outputs`](Pattern::outputs) of the
//! wrong length, or a pattern whose every expected bit is a don't care,
//! which the bench could pass without comparing anything.
//! [`Testbench::with_load`] makes the same checks for either form of
//! bench and returns [`PatternError::NoKeptShifts`] for a
//! [`Load::Parallel`] that keeps no shift cycle.
//!
//! # Stuck-at
//!
//! [`single_capture`] builds the patterns of one capture edge from patterns of
//! [`Stitched::capture_netlist`](crate::scan::Stitched::capture_netlist).
//!
//! # Launch on capture
//!
//! A transition test loads a state, clocks the design once to launch
//! the change and once more to capture its effect.
//! [`launch_on_capture`] builds such patterns from a batch of the
//! [`TransitionSimulator`](crate::sim::TransitionSimulator). The bench
//! puts the two edges 4 time steps apart, while the load and unload edges
//! are 10 apart, as is the last load edge from the launch edge. A delay on
//! one signal that is longer than 4 and shorter than 10 is thus missed at
//! speed and by no edge of the shift: the bench shows the transition fault
//! there. It is for the design or its fault injection to bring the delay;
//! a design without delays passes as it does under one edge.
//!
//! # Launch on shift
//!
//! A skewed-load transition test launches the change with the last edge
//! of the load, while `scan_en` is still 1, and clocks the design once
//! more to capture its effect. [`launch_on_shift`] builds such patterns
//! from a batch of the
//! [`LaunchOnShiftSimulator`](crate::sim::LaunchOnShiftSimulator).
//!
//! The load has `M + 1` edges, one more than [`Capture::Single`] needs.
//! The bit for position `p` goes on `scan_in[k]` at edge `M - p`, and at
//! edge `M - L` the chain of length `L` takes
//! [`pushed_out`](Pattern::pushed_out) in place of the position it does
//! not have; the edges before that carry 0. One edge before the last,
//! every chain then holds the state of frame 1 whatever it held before
//! the load: at position `p` the loaded bit of position `p + 1`, and in
//! its last flip-flop the pushed-out bit, for a chain as long as `M` as
//! for one of a single flip-flop. The last edge is the launch edge: it
//! rises 10 steps after the edge before it and lasts two, `scan_en` falls
//! with the clock, the [`outputs`](Pattern::outputs) are compared one step
//! later, and the capture edge rises 4 steps after the launch edge with
//! `scan_en` at 0, the interval of launch on capture. So a delay longer
//! than 4 and shorter than 10 is missed at speed, and has settled by the
//! launch edge and by every edge of the shift, where the scan path alone
//! is read.
//!
//! [`Stil`] writes the same test: the load ends in the launch edge and
//! the capture follows 4ns later, as its module documentation times.
//!
//! # Unequal chain lengths
//!
//! Let `M` be the `shift_cycles` of the chain map and `L` the length of
//! chain `k`. The bench follows the shift order of the [`scan`] module.
//!
//! - **Load.** `M` rising edges with `scan_en` at 1. The bit for position
//!   `p` goes on `scan_in[k]` at edge `M - 1 - p`, so a chain shorter than
//!   `M` takes its `L` bits on the last `L` edges. On the `M - L` edges
//!   before them the bench drives `scan_in[k]` with 0, which the chain
//!   does not keep. Under [`Capture::LaunchOnShift`] one edge comes first,
//!   [as its section says](#launch-on-shift).
//! - **Unload.** `scan_out[k]` is compared on cycles `0` to `L - 1`. Cycle
//!   `t` is after `t` rising edges with `scan_en` at 1 have followed the
//!   capture edge, and `scan_out[k]` shows there the state position
//!   `L - 1 - t` held at the capture, so `first_shift_out` comes first.
//!   The `M - L` later cycles of a short chain are not compared.
//!
//! # Parallel load
//!
//! Shifting is most of a serial replay: a chain of 1,000 cells takes 1,000
//! edges to load and 1,000 cycles to unload, for every pattern.
//! [`Testbench::with_load`] with [`Load::Parallel { kept_shifts }`] keeps
//! the last `kept_shifts` shift cycles of the load and of the unload and
//! does the rest directly: it sets the scan cells before the first kept
//! load edge and reads the cells the kept unload cycles do not reach
//! after the capture. The bench names a cell `<instance>.<Q net>`, where
//! `instance` is its own instance of the design and the net is the one
//! the chain map orders: the Verilog of [`Stitched::verilog`] declares
//! every scan cell a `reg` named after its Q net and clocked in an
//! `always` block, so the design file must be that Verilog. A flip-flop
//! whose name differs from its Q net is set and read by the net.
//!
//! - **Chain check.** A parallel-load bench replays a pattern of its own
//!   before the first one given, reported as `chain check` and numbered
//!   as none. It shifts `0 1 0 1 ...`, position `p` holding `p` modulo 2,
//!   up every chain in full, shifts it out while its complement
//!   `1 0 1 0 ...` shifts in, and shifts that out in turn: `3M - 1`
//!   edges. Whatever values the patterns hold, a link of a chain stuck at
//!   0 or at 1, from `scan_in` to the first cell, from a cell to the next
//!   or from the last cell to `scan_out`, changes one of the two states
//!   on its way and stops the bench in the check. Without it a broken
//!   chain would pass every pattern, as the direct set and read bypass
//!   it.
//! - **Kept count.** A count is kept between 1 and `M`. At 0 it is
//!   refused ([`PatternError::NoKeptShifts`]): the kept cycles are what
//!   exercise the scan path in every pattern. At `M` or above every
//!   pattern is shifted in and out in full, as under [`Load::Serial`],
//!   and only the chain check tells the two forms apart. Under
//!   [`Capture::LaunchOnShift`] the count is of ordinary load edges
//!   before the launch edge, which is always a real edge: a pattern keeps
//!   `kept_shifts` edges and then the launch, so a count of 1 keeps one
//!   ordinary edge, which leaves the frame-1 state, and the launch.
//! - **Direct set.** Before its first kept load edge the bench sets every
//!   cell of a chain of length `L` to the bit the serial load would have
//!   shifted into it by then: the bit the serial load gives position
//!   `p + kept_shifts`, or `p + kept_shifts + 1` under launch on shift.
//!   That is the loaded bit of that position, under launch on shift the
//!   [`pushed_out`](Pattern::pushed_out) bit where that position is the
//!   one the chain does not have, and 0 beyond. The kept edges then move
//!   each bit up to where the loaded state wants it, the last cell of a
//!   short chain included: one edge before the launch every chain holds
//!   its frame-1 state, [as the serial load leaves it](#launch-on-shift),
//!   and the launch edge is the launch.
//! - **Direct read.** After the capture edge the bench compares the cells
//!   of positions `0` to `L - kept_shifts - 1` directly, each with the
//!   [`response`](Pattern::response) bit of its position; then `scan_en`
//!   rises and the kept cycles compare `scan_out` as the serial bench
//!   does, with [unequal chain lengths](#unequal-chain-lengths) as
//!   before. A chain of `L` cells thus takes its `L - kept_shifts`
//!   positions nearest `scan_in` from the cells and the others from
//!   `scan_out`.
//! - **Timing.** Every edge and every comparison the two forms share
//!   falls at the same point of the pattern: the kept load edges come 10
//!   steps apart, [the capture is the serial one](#sampling-points), and
//!   the kept unload cycles follow. The direct set and the direct reads
//!   take no simulation time.
//! - **Report.** The bench writes `chain check: pass` once the check is
//!   over, then one line per pattern as the serial bench does, then
//!   `pass: chain check and 3 patterns, 30 comparisons`, the comparisons
//!   counting those of the check, two per cell. A mismatch in the check
//!   reads `mismatch: chain check: scan_out[0] at chain check cycle 2
//!   (c0) expected 1'b0, got 1`, and one in a direct read `mismatch:
//!   pattern 1 (reset): scan cell `c0' after the capture expected 1'b0,
//!   got 1`.
//!
//! [`Stitched::verilog`]: crate::scan::Stitched::verilog
//!
//! # Expected don't-care bits
//!
//! An expected bit is [`Expect::Zero`], [`Expect::One`] or
//! [`Expect::DontCare`]. The bench compares the first two with `!==`, so a
//! response of `x` or `z` fails as well, and writes no comparison for a
//! don't care. A don't care is for a response the pattern does not
//! observe; it is not a tolerance for a wrong value.
//!
//! # Sampling points
//!
//! The clock rests at 0. Every rising edge lasts five time steps but a
//! launch edge, which lasts two:
//!
//! 1. **Load.** [`inputs`](Pattern::inputs) are driven, `scan_en` rises to
//!    1, and `M` edges shift [`load`](Pattern::load) in. Under
//!    [`Capture::LaunchOnShift`] one edge comes before them and the last
//!    is the launch edge.
//! 2. **Capture.** `scan_en` falls to 0. Five time steps later
//!    [`outputs`](Pattern::outputs) are compared; then one rising edge
//!    captures. Under [`Capture::LaunchOnCapture`] the launch edge
//!    rises five time steps after `scan_en` fell and lasts two; the
//!    [`outputs`](Pattern::outputs) are compared one step after it fell,
//!    and the capture edge rises one step later, 4 after the launch edge.
//!    Under [`Capture::LaunchOnShift`] the launch edge lasts two as well,
//!    `scan_en` falls as the clock does, and the outputs are compared one
//!    step later, 3 after the launch edge rose; the capture edge follows
//!    as under launch on capture.
//! 3. **Unload.** `scan_en` rises to 1 and [`response`](Pattern::response)
//!    is compared cycle by cycle, with a rising edge between two cycles.
//!
//! A mismatch stops the bench at the comparison that found it, after a
//! report naming the pattern, the response and the two values, such as
//! `mismatch: pattern 1 (reset): scan_out[0] at unload cycle 2 (c0)
//! expected 1'b0, got 1`.
//!
//! # Exit status
//!
//! IEEE 1364 has no task that sets the exit status, and `$fatal` is
//! SystemVerilog, so the bench is content with `$stop` on a mismatch and
//! `$finish` once every pattern passed. What `$stop` does to the status is
//! the simulator's choice, and so is the run command.
//! Oracle: Icarus Verilog 12.0, run as an external black-box binary, with
//! `iverilog -o replay design.v bench.v` and `vvp -N replay`: the replay
//! exits 1 where the bench stopped and 0 where it finished, while `vvp
//! replay` exits 0 either way.
//!
//! ```
//! use dft_atpg::export::{Capture, Expect, Load, Pattern, Testbench};
//! use dft_atpg::fault::GateKind;
//! use dft_atpg::scan::{Clock, DesignBuilder, Reset};
//!
//! let mut builder = DesignBuilder::new("unit");
//! let clk = builder.net("clk");
//! builder.add_primary_input(clk);
//! let d = builder.net("d");
//! builder.add_primary_input(d);
//! let (f, x, y) = (builder.net("f"), builder.net("x"), builder.net("y"));
//! builder.add_gate(GateKind::Not, x, &[f]);
//! builder.add_gate(GateKind::And, y, &[f, d]);
//! builder.add_flip_flop("f", x, f, Clock::rising(clk), Reset::None);
//! builder.add_primary_output(y);
//! let design = builder.build()?;
//!
//! let stitched = design.stitch(1)?;
//! let pattern = Pattern {
//!     name: "set".to_owned(),
//!     capture: Capture::Single,
//!     load: vec![vec![true]],
//!     pushed_out: Vec::new(),
//!     inputs: vec![true],
//!     outputs: vec![Expect::One],
//!     response: vec![vec![Expect::Zero]],
//! };
//! let bench = Testbench::new(&stitched, vec![pattern.clone()])?;
//! assert_eq!(bench.module(), "unit_tb");
//! assert!(bench.verilog().contains("if (tb_y !== 1'b1) begin"));
//!
//! // The chain of `unit` holds one cell, so one kept shift cycle shifts
//! // the pattern in full: only the chain check tells the forms apart.
//! let parallel = Testbench::with_load(
//!     &stitched,
//!     vec![pattern],
//!     Load::Parallel { kept_shifts: 1 },
//! )?;
//! assert!(parallel.verilog().contains("$display(\"chain check: pass\");\n"));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! [`Stitched`]: crate::scan::Stitched
//! [`scan`]: crate::scan

mod launch;
mod single;
mod stil;
mod testbench;
#[cfg(test)]
mod tests;

pub use launch::{launch_on_capture, launch_on_shift, validate_transition_design, LaunchError};
pub use single::single_capture;
pub use stil::{Stil, StilError};
pub use testbench::{Capture, Expect, Load, Pattern, PatternError, Testbench};
