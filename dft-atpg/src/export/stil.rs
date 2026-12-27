//! Scan patterns as an IEEE 1450 STIL document.
//!
//! [`Stil`] writes the patterns a caller replays with the Verilog
//! [`Testbench`](super::Testbench) as one self-contained STIL document,
//! so that a tester or another tool runs the same tests. The patterns
//! follow the [input contract](super#the-pattern-input-contract) of the
//! export module and [`Stil::new`] checks them against the design as
//! [`Testbench::new`](super::Testbench::new) does.
//!
//! # The subset written
//!
//! The document follows IEEE 1450-1999 (STIL 1.0), written from the
//! published standard: the lexical conventions of clause 5 and the core
//! constructs of clause 6, in this order: the `STIL` statement, `Header`,
//! `Signals`, `SignalGroups`, `ScanStructures`, `Timing`, `PatternBurst`,
//! `PatternExec`, `Procedures` and one `Pattern` block per scan test. The
//! `ScanStructures` block and its `ScanChain` statements are the scan
//! extension of the family, IEEE 1450.1. The pattern statements are `W`
//! (select a `WaveformTable`), `V` (one vector) and `C` (call a
//! procedure). Nothing else is written: no `History`, `Includes`,
//! `MacroDefs`, `PatternBlock`, `Loop` or `Shift` statement, and no
//! inheritance.
//!
//! | Block | What it holds |
//! |---|---|
//! | `Signals` | every port of the stitched design, in the order of its Verilog module: the primary inputs as `In`, with a net that is both a primary input and a primary output as `InOut`; the remaining primary outputs as `Out`; then `scan_in[0:N-1]` `In`, `scan_out[0:N-1]` `Out` and `scan_en` `In`, for `N` chains |
//! | `SignalGroups` | `pi` (the capture inputs), `io` (the inouts), `po` (the outputs that are not inputs), `obs` (every primary output, in declaration order), `si` and `so` (the scan ports, chain 0 first). An empty group is not declared |
//! | `ScanStructures` | one `ScanChain` per chain, with its `ScanLength`, `ScanIn`, `ScanOut` and `ScanEnable` |
//! | `Timing` | the `WaveformTable`s `shift` and `at_speed` |
//! | `PatternBurst` | the `PatList` of the patterns, in the order given |
//! | `PatternExec` | the `Timing` in force at the start and the `PatternBurstCall` |
//! | `Procedures` | `load_unload`, `capture` and `launch_capture` |
//! | `Pattern` | the vectors of one scan test |
//!
//! A group, a table and the burst are named with the prefix `dft_`, or
//! with the first of `dft1_`, `dft2_`, ... that no signal begins with.
//! Blocks, tables, procedures, the burst and the patterns are named with
//! double-quoted strings. A procedure takes parameters: a `$name` in its
//! body stands for the actual argument of its call.
//!
//! # Names
//!
//! A signal is written bare when it is an identifier, a letter or an
//! underscore followed by letters, digits and underscores, that spells no
//! keyword of the language, compared without regard to case; any other
//! signal is written in double quotes, so a net called `x$1` or `in` is
//! written `"x$1"` or `"in"`. A name that holds a double quote, a
//! backslash or a control character cannot be written at all, quoted or
//! not: [`Stil::new`] returns [`StilError::Name`] for it.
//!
//! # Timing
//!
//! Every event is written `time event`, and the event characters are `0`
//! and `1` (drive), `01` and `10` (a rise and a fall), `L` and `H`
//! (compare low and high) and `X` (compare nothing). A compare window
//! opens at its `L` or `H` event and closes at the next event on the
//! signal. Signals hold their last waveform character from one vector to
//! the next, so every vector states what it changes and the procedures
//! mask what a shift must not observe.
//!
//! | `WaveformTable` | `Period` | Clock `P` | Compare window |
//! |---|---|---|---|
//! | `shift` | `10ns` | rises at `5ns`, falls at `7ns` | `1ns` to `4ns`, before the edge |
//! | `at_speed` | `4ns` | rises at `0ns`, falls at `1ns` | `2ns` to `3ns`, between two edges |
//!
//! The clock rests at 0. The assumptions are those of the Verilog bench,
//! counted in nanoseconds where the bench counts time steps:
//!
//! 1. **Load and unload.** Every shift edge comes from one call of
//!    `load_unload`, which sets `scan_en` to 1 and pulses the clock in
//!    the `shift` table. `scan_in` is driven at `0ns` and `scan_out` is
//!    compared in the window before the edge, so cycle `t` of an unload
//!    shows the state position `L - 1 - t` held at the capture. The
//!    primary outputs are masked throughout.
//! 2. **Capture.** `capture` sets `scan_en` to 0, compares the primary
//!    outputs from `1ns` to `4ns` and clocks at `5ns`. No primary output
//!    reads `scan_en`, so the window may open one nanosecond after it
//!    falls.
//! 3. **Launch on capture.** `launch_capture` first spends one `shift`
//!    period with `scan_en` at 0 and no edge, so that the scan enable
//!    settles before the launch, then selects `at_speed`: one pulse
//!    launches at `0ns`, the primary outputs are compared from `2ns` to
//!    `3ns` of the same period, and the pulse of the next period rises
//!    `4ns` after the launch and captures. The launch-to-capture interval
//!    is thus `4ns`, shorter than the shift period, as in the bench. The
//!    primary inputs, driven since the start of the load, are held over
//!    both edges. The vector of the capture edge masks the primary
//!    outputs again, and the procedure selects `shift` before it returns.
//!
//! # Shifts
//!
//! `P` patterns take `P + 1` shifts of `M` cycles, where `M` is the
//! `shift_cycles` of the chain map, because a shift that unloads one
//! response loads the next state:
//!
//! - Shift 0 loads pattern 0 and compares nothing on `scan_out`.
//! - Shift `j` compares the response of pattern `j - 1` and loads pattern
//!   `j`.
//! - Shift `P` compares the response of pattern `P - 1` and drives 0 on
//!   every `scan_in`.
//!
//! Each shift is `M` calls of `load_unload`, cycle 0 first. On a chain of
//! length `L`, the `M - L` leading cycles drive 0 on its `scan_in`, which
//! the chain does not keep, and compare nothing on its `scan_out`; the
//! last `L` load cycles carry positions `L - 1` down to 0 and the first
//! `L` unload cycles compare those positions in that same order. A
//! `Pattern` block holds the vectors of its load, which unload the
//! pattern before it, and of its capture; the block of the last pattern
//! also holds the final unload. Every `Pattern` block begins with a
//! vector that drives the capture inputs with `scan_en` at 1 and the
//! clock at 0, so the inputs are in place from the start of the load and
//! a synchronous reset is overridden by the shift, as in the bench.
//!
//! # Expected values, inouts and masks
//!
//! An expected bit is `L` for [`Expect::Zero`], `H` for [`Expect::One`]
//! and `X` for [`Expect::DontCare`], on the primary outputs and on
//! `scan_out` alike; `X` compares nothing and is defined in `Timing` as
//! an event that opens no window. A don't care is for a response the
//! pattern does not observe, not a tolerance for a wrong value.
//!
//! The load and the primary-input drives are always `0` or `1`. A net
//! that is both a primary input and a primary output is an `InOut`, and
//! its drive and its compare share one waveform, chosen by one character:
//! `0` and `1` drive alone, `L` and `H` drive 0 or 1 and compare 0 or 1,
//! `l` and `h` drive 1 or 0 and compare 0 or 1. The driver stays on
//! while the window is open. The capture procedures take the characters
//! of `obs` as their `expected` argument, so the drive and the comparison
//! of an inout are both read off the waveform the character selects.
//!
//! # Errors
//!
//! [`Stil::new`] returns the first [`StilError`] it finds: a signal name
//! that cannot be written, a clock that is also a primary output, which
//! the document could not clock and compare with one character, or a
//! pattern that does not fit the design, as the [`PatternError`] the
//! Verilog bench would return, under [`StilError::Pattern`]. A pattern
//! name is checked before its dimensions.
//!
//! ```
//! use dft_atpg::export::{Capture, Expect, Pattern, Stil};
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
//!     inputs: vec![true],
//!     outputs: vec![Expect::One],
//!     response: vec![vec![Expect::Zero]],
//! };
//! let stil = Stil::new(&stitched, vec![pattern])?;
//! assert_eq!(stil.patterns().len(), 1);
//! assert!(stil.stil().contains("    C \"load_unload\" (1, X);\n"));
//! assert!(stil.stil().contains("    C \"capture\" (H);\n"));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::fmt::{self, Write};

use super::testbench::{capture_inputs, check_vectors, clock, expected_bits};
use super::{Capture, Expect, Pattern, PatternError};
use crate::scan::{Stitched, SCAN_EN, SCAN_IN, SCAN_OUT};

/// The keywords of IEEE 1450-1999 and of its scan extension that this
/// exporter knows, in lowercase and in ascending order so that
/// [`is_keyword`] can search them.
const KEYWORDS: [&str; 84] = [
    "ac",
    "basebin",
    "basedec",
    "basehex",
    "breakpoint",
    "breakpoints",
    "bypass",
    "c",
    "call",
    "category",
    "catgory",
    "combinational",
    "condition",
    "date",
    "dcset",
    "environment",
    "flopchanged",
    "ground",
    "header",
    "history",
    "iddq",
    "in",
    "include",
    "includes",
    "index",
    "inherit",
    "inout",
    "length",
    "load",
    "loop",
    "m",
    "macro",
    "macrodefs",
    "marker",
    "matchloop",
    "out",
    "parallelload",
    "patlist",
    "pattern",
    "patternblock",
    "patternburst",
    "patternburstcall",
    "patternexec",
    "period",
    "procedure",
    "procedures",
    "proctime",
    "revision",
    "scanchain",
    "scanclock",
    "scanclocks",
    "scanenable",
    "scanin",
    "scanlength",
    "scanmasterin",
    "scanmasterout",
    "scanout",
    "scanset",
    "scanstate",
    "scanstructures",
    "shift",
    "signalgroups",
    "signals",
    "source",
    "startupproc",
    "stil",
    "stop",
    "subchains",
    "subwaveforms",
    "supply",
    "termination",
    "terminationproc",
    "timeunit",
    "timing",
    "title",
    "unload",
    "user",
    "userfields",
    "v",
    "virtual",
    "w",
    "waveforms",
    "waveformtable",
    "weight",
];

/// Why a list of [`Pattern`]s cannot be written as STIL for a stitched
/// design.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum StilError {
    /// A pattern does not fit the design: the problem the Verilog bench
    /// reports for it.
    Pattern(PatternError),
    /// A signal or pattern name holds a double quote, a backslash or a
    /// control character.
    Name {
        /// `signal` or `pattern`.
        what: &'static str,
        /// The name.
        name: String,
    },
    /// The clock is also a primary output, so one character would have
    /// to pulse the clock and to compare it in the same vector.
    ClockOutput {
        /// The clock net.
        clock: String,
    },
}

impl fmt::Display for StilError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StilError::Pattern(error) => error.fmt(f),
            StilError::Name { what, name } => write!(
                f,
                "the {what} name {name:?} cannot be written in STIL: it holds a double quote, a backslash or a control character"
            ),
            StilError::ClockOutput { clock } => write!(
                f,
                "the clock `{clock}` is also a primary output, which STIL cannot pulse and compare in one vector"
            ),
        }
    }
}

impl std::error::Error for StilError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            StilError::Pattern(error) => Some(error),
            _ => None,
        }
    }
}

impl From<PatternError> for StilError {
    fn from(error: PatternError) -> Self {
        StilError::Pattern(error)
    }
}

/// One primary output of the stitched design, written as the document
/// writes it: either an output alone or an inout, with its position among
/// the primary inputs.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Output {
    /// An output that is not an input.
    Pure(String),
    /// An output that is also a primary input, at `position` among them.
    Inout(usize),
}

/// The ports of a stitched design as the document names them.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Layout {
    /// The clock, written as the document writes it.
    clock: String,
    /// Every primary input in declaration order, written as the document
    /// writes it, and whether it is also a primary output.
    inputs: Vec<(String, bool)>,
    /// The position of the clock among the primary inputs.
    clock_position: usize,
    /// Every primary output in declaration order.
    outputs: Vec<Output>,
    /// The number of chains, which is the width of the scan ports.
    chains: usize,
    /// The prefix of every name the document gives itself.
    prefix: String,
}

impl Layout {
    /// Returns the ports of `stitched`, or the first name among them
    /// that cannot be written.
    fn new(stitched: &Stitched) -> Result<Self, StilError> {
        let netlist = stitched.design().netlist();
        let outputs = stitched.original_outputs();
        let clock = clock(stitched);
        if outputs.contains(&clock) {
            return Err(StilError::ClockOutput {
                clock: netlist.net_name(clock).to_owned(),
            });
        }
        let inputs = stitched
            .original_inputs()
            .iter()
            .map(|&net| Ok((signal_name(netlist.net_name(net))?, outputs.contains(&net))))
            .collect::<Result<Vec<_>, StilError>>()?;
        let clock_position = stitched
            .original_inputs()
            .iter()
            .position(|&net| net == clock)
            .expect("the clock is a primary input");
        let outputs = outputs
            .iter()
            .map(|&net| {
                match stitched
                    .original_inputs()
                    .iter()
                    .position(|&input| input == net)
                {
                    Some(position) => Ok(Output::Inout(position)),
                    None => Ok(Output::Pure(signal_name(netlist.net_name(net))?)),
                }
            })
            .collect::<Result<Vec<_>, StilError>>()?;
        Ok(Self {
            clock: inputs[clock_position].0.clone(),
            inputs,
            clock_position,
            outputs,
            chains: stitched.chain_map().num_chains(),
            prefix: prefix(stitched),
        })
    }

    /// Returns the name of the group, table or burst called `what`.
    fn name(&self, what: &str) -> String {
        format!("{}{what}", self.prefix)
    }

    /// Returns the position of the primary input at `position` among the
    /// capture inputs, the primary inputs other than the clock.
    fn capture_position(&self, position: usize) -> usize {
        position - usize::from(self.clock_position < position)
    }

    /// Returns the positions of the primary inputs that are capture
    /// inputs and not outputs, in declaration order.
    fn pure_inputs(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.inputs.len())
            .filter(|&position| position != self.clock_position && !self.inputs[position].1)
    }

    /// Returns the positions of the inouts among the primary inputs, in
    /// declaration order.
    fn inouts(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.inputs.len()).filter(|&position| self.inputs[position].1)
    }

    /// Returns how many primary outputs are not inouts.
    fn pure_output_count(&self) -> usize {
        self.outputs
            .iter()
            .filter(|output| matches!(output, Output::Pure(_)))
            .count()
    }

    /// Returns the written names of the members of the group `what`, in
    /// the order of its characters.
    fn members(&self, what: &str) -> Vec<String> {
        match what {
            "pi" => self
                .pure_inputs()
                .map(|position| self.inputs[position].0.clone())
                .collect(),
            "io" => self
                .inouts()
                .map(|position| self.inputs[position].0.clone())
                .collect(),
            "po" => self
                .outputs
                .iter()
                .filter_map(|output| match output {
                    Output::Pure(name) => Some(name.clone()),
                    Output::Inout(_) => None,
                })
                .collect(),
            "obs" => self
                .outputs
                .iter()
                .map(|output| match output {
                    Output::Pure(name) => name.clone(),
                    Output::Inout(position) => self.inputs[*position].0.clone(),
                })
                .collect(),
            "si" => (0..self.chains)
                .map(|k| format!("{SCAN_IN}[{k}]"))
                .collect(),
            "so" => (0..self.chains)
                .map(|k| format!("{SCAN_OUT}[{k}]"))
                .collect(),
            other => panic!("no group called {other}"),
        }
    }

    /// Returns the name of the group `what`, or `None` while the group
    /// would be empty.
    fn group(&self, what: &str) -> Option<String> {
        (!self.members(what).is_empty()).then(|| self.name(what))
    }
}

/// Scan patterns written as an IEEE 1450 STIL document. Created by
/// [`Stil::new`], which checks every pattern against the design, so the
/// document exists only for a list that fits it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Stil<'a> {
    stitched: &'a Stitched,
    patterns: Vec<Pattern>,
    layout: Layout,
}

impl<'a> Stil<'a> {
    /// Checks that every pattern of `patterns` fits `stitched` and can be
    /// named, and returns the document that replays them in the order
    /// given.
    ///
    /// # Errors
    ///
    /// Returns the first problem found: a signal name that cannot be
    /// written or a clock that is also a primary output, then
    /// [`PatternError::NoPatterns`] for an empty list, and then, in
    /// `patterns` from the first, [`StilError::Name`] for a pattern name
    /// and the [`PatternError`] the Verilog bench returns, under
    /// [`StilError::Pattern`]: [`PatternError::ChainCount`] or
    /// [`PatternError::ChainLength`] for the `load` and then the
    /// `response`, then [`PatternError::InputCount`],
    /// [`PatternError::OutputCount`] and [`PatternError::NothingExpected`].
    pub fn new(stitched: &'a Stitched, patterns: Vec<Pattern>) -> Result<Self, StilError> {
        let layout = Layout::new(stitched)?;
        if patterns.is_empty() {
            return Err(PatternError::NoPatterns.into());
        }
        let map = stitched.chain_map();
        let inputs = capture_inputs(stitched).len();
        let outputs = stitched.original_outputs().len();
        for (pattern, details) in patterns.iter().enumerate() {
            let name = details.name.as_str();
            quoted(name, "pattern")?;
            check_vectors("load", &details.load, map, pattern, name)?;
            check_vectors("response", &details.response, map, pattern, name)?;
            if details.inputs.len() != inputs {
                return Err(PatternError::InputCount {
                    pattern,
                    name: name.to_owned(),
                    expected: inputs,
                    found: details.inputs.len(),
                }
                .into());
            }
            if details.outputs.len() != outputs {
                return Err(PatternError::OutputCount {
                    pattern,
                    name: name.to_owned(),
                    expected: outputs,
                    found: details.outputs.len(),
                }
                .into());
            }
            if expected_bits(details).all(|bit| bit.known().is_none()) {
                return Err(PatternError::NothingExpected {
                    pattern,
                    name: name.to_owned(),
                }
                .into());
            }
        }
        Ok(Self {
            stitched,
            patterns,
            layout,
        })
    }

    /// Returns the patterns the document replays, in order.
    pub fn patterns(&self) -> &[Pattern] {
        &self.patterns
    }

    /// Returns the patterns as one IEEE 1450 STIL document.
    pub fn stil(&self) -> String {
        let mut out = String::new();
        self.write_header(&mut out);
        self.write_signals(&mut out);
        self.write_groups(&mut out);
        self.write_scan_structures(&mut out);
        self.write_timing(&mut out);
        self.write_burst(&mut out);
        self.write_procedures(&mut out);
        self.write_patterns(&mut out);
        out
    }

    /// Appends the `STIL` statement, a comment and the `Header` block.
    fn write_header(&self, out: &mut String) {
        let module = self.stitched.design().module();
        line(
            out,
            format_args!(
                "STIL 1.0;\n\
                 // Scan patterns written by dft-atpg: IEEE 1450-1999 with the ScanStructures of IEEE 1450.1.\n\
                 // The shift period is 10ns and the launch-to-capture interval 4ns. Shift j unloads the\n\
                 // response of pattern j - 1 while it loads pattern j.\n\
                 Header {{\n  Title \"Scan patterns for {module}\";\n  Source \"dft-atpg\";\n}}\n"
            ),
        );
    }

    /// Appends the `Signals` block.
    fn write_signals(&self, out: &mut String) {
        let layout = &self.layout;
        let last = layout.chains - 1;
        out.push_str("Signals {\n");
        for (name, is_output) in &layout.inputs {
            let kind = if *is_output { "InOut" } else { "In" };
            line(out, format_args!("  {name} {kind};\n"));
        }
        for name in layout.members("po") {
            line(out, format_args!("  {name} Out;\n"));
        }
        line(
            out,
            format_args!(
                "  {SCAN_IN}[0:{last}] In;\n  {SCAN_OUT}[0:{last}] Out;\n  {SCAN_EN} In;\n"
            ),
        );
        out.push_str("}\n");
    }

    /// Appends the `SignalGroups` block, without an empty group.
    fn write_groups(&self, out: &mut String) {
        out.push_str("SignalGroups {\n");
        for what in ["pi", "io", "po", "si", "so", "obs"] {
            if let Some(name) = self.layout.group(what) {
                line(
                    out,
                    format_args!("  {name} = '{}';\n", self.layout.members(what).join(" ")),
                );
            }
        }
        out.push_str("}\n");
    }

    /// Appends the `ScanStructures` block: one chain per chain of the
    /// map, with its length and its ports.
    fn write_scan_structures(&self, out: &mut String) {
        out.push_str("ScanStructures {\n");
        for chain in self.stitched.chain_map().chains() {
            let index = chain.index();
            line(
                out,
                format_args!(
                    "  ScanChain \"chain_{index}\" {{\n    ScanLength {};\n    ScanIn {SCAN_IN}[{index}];\n    ScanOut {SCAN_OUT}[{index}];\n    ScanEnable {SCAN_EN};\n  }}\n",
                    chain.length()
                ),
            );
        }
        out.push_str("}\n");
    }

    /// Appends the `Timing` block with its two `WaveformTable`s.
    fn write_timing(&self, out: &mut String) {
        out.push_str("Timing {\n");
        self.write_table(out, "shift", "10ns", ("5ns", "7ns"), ("1ns", "4ns"));
        self.write_table(out, "at_speed", "4ns", ("0ns", "1ns"), ("2ns", "3ns"));
        out.push_str("}\n");
    }

    /// Appends the `WaveformTable` called `what`, whose period is
    /// `period`, whose clock `P` rises at `rise` and falls at `fall`, and
    /// whose compare windows run from `open` to `close`.
    fn write_table(
        &self,
        out: &mut String,
        what: &str,
        period: &str,
        (rise, fall): (&str, &str),
        (open, close): (&str, &str),
    ) {
        let layout = &self.layout;
        line(
            out,
            format_args!(
                "  WaveformTable \"{}\" {{\n    Period '{period}';\n    Waveforms {{\n",
                layout.name(what)
            ),
        );
        waveforms(
            out,
            &layout.clock,
            &[
                ("0", vec![("0ns", "0")]),
                ("P", vec![(rise, "01"), (fall, "10")]),
            ],
        );
        let driven = [("0", vec![("0ns", "0")]), ("1", vec![("0ns", "1")])];
        waveforms(out, SCAN_EN, &driven);
        waveforms(out, &layout.name("si"), &driven);
        waveforms(out, &layout.name("so"), &compared(open, close));
        if let Some(pi) = layout.group("pi") {
            waveforms(out, &pi, &driven);
        }
        if let Some(io) = layout.group("io") {
            let mut all: Vec<(&str, Vec<(&str, &str)>)> = driven.to_vec();
            all.extend(composites(open, close));
            waveforms(out, &io, &all);
        }
        if let Some(po) = layout.group("po") {
            waveforms(out, &po, &compared(open, close));
        }
        out.push_str("    }\n  }\n");
    }

    /// Appends the `PatternBurst` block with the patterns in order, and
    /// the `PatternExec` block that starts on the `shift` table.
    fn write_burst(&self, out: &mut String) {
        let layout = &self.layout;
        let burst = layout.name("burst");
        let shift = layout.name("shift");
        let names: Vec<String> = self
            .patterns
            .iter()
            .map(|pattern| format!("\"{}\"", pattern.name))
            .collect();
        line(
            out,
            format_args!(
                "PatternBurst \"{burst}\" {{\n  PatList {{ {} }}\n}}\n",
                names.join(" ")
            ),
        );
        line(
            out,
            format_args!(
                "PatternExec {{\n  Timing \"{shift}\";\n  PatternBurstCall \"{burst}\";\n}}\n"
            ),
        );
    }

    /// Appends the `Procedures` block.
    fn write_procedures(&self, out: &mut String) {
        let layout = &self.layout;
        let clock = layout.clock.as_str();
        let (si, so) = (layout.name("si"), layout.name("so"));
        let (io, po, obs) = (layout.group("io"), layout.group("po"), layout.group("obs"));
        let scan_masks = "X".repeat(layout.chains);
        let output_masks = "X".repeat(layout.pure_output_count());

        out.push_str("Procedures {\n");
        let mut items = vec![
            format!("{clock} = P"),
            format!("{SCAN_EN} = 1"),
            format!("{si} = $driven"),
            format!("{so} = $expected"),
        ];
        if let Some(po) = &po {
            items.push(format!("{po} = {output_masks}"));
        }
        line(
            out,
            format_args!("  \"load_unload\" (driven, expected) {{\n"),
        );
        vector(out, "    ", &items);
        out.push_str("  }\n");

        let mut items = vec![
            format!("{SCAN_EN} = 0"),
            format!("{so} = {scan_masks}"),
            format!("{clock} = P"),
        ];
        if let Some(obs) = &obs {
            items.push(format!("{obs} = $expected"));
        }
        let parameters = obs.as_ref().map(|_| " (expected)").unwrap_or("");
        line(out, format_args!("  \"capture\"{parameters} {{\n"));
        vector(out, "    ", &items);
        out.push_str("  }\n");

        let mut parameters = Vec::new();
        if obs.is_some() {
            parameters.push("expected");
        }
        if io.is_some() {
            parameters.push("held");
        }
        let parameters = if parameters.is_empty() {
            String::new()
        } else {
            format!(" ({})", parameters.join(", "))
        };
        let settle = vec![
            format!("{SCAN_EN} = 0"),
            format!("{so} = {scan_masks}"),
            format!("{clock} = 0"),
        ];
        let mut launch = vec![format!("{clock} = P")];
        if let Some(obs) = &obs {
            launch.push(format!("{obs} = $expected"));
        }
        let mut capture = vec![format!("{clock} = P")];
        if let Some(po) = &po {
            capture.push(format!("{po} = {output_masks}"));
        }
        if let Some(io) = &io {
            capture.push(format!("{io} = $held"));
        }
        line(out, format_args!("  \"launch_capture\"{parameters} {{\n"));
        vector(out, "    ", &settle);
        line(
            out,
            format_args!("    W \"{}\";\n", layout.name("at_speed")),
        );
        vector(out, "    ", &launch);
        vector(out, "    ", &capture);
        line(
            out,
            format_args!("    W \"{}\";\n  }}\n", layout.name("shift")),
        );
        out.push_str("}\n");
    }

    /// Appends one `Pattern` block per pattern, the last with the final
    /// unload.
    fn write_patterns(&self, out: &mut String) {
        let layout = &self.layout;
        let clock = layout.clock.as_str();
        let output_masks = "X".repeat(layout.pure_output_count());
        let scan_masks = "X".repeat(layout.chains);
        for (index, pattern) in self.patterns.iter().enumerate() {
            line(out, format_args!("Pattern \"{}\" {{\n", pattern.name));
            line(out, format_args!("  W \"{}\";\n", layout.name("shift")));
            let mut items = vec![format!("{clock} = 0"), format!("{SCAN_EN} = 1")];
            if let Some(pi) = layout.group("pi") {
                items.push(format!("{pi} = {}", self.driven(pattern, "pi")));
            }
            if let Some(io) = layout.group("io") {
                items.push(format!("{io} = {}", self.driven(pattern, "io")));
            }
            if let Some(po) = layout.group("po") {
                items.push(format!("{po} = {output_masks}"));
            }
            items.push(format!("{} = {scan_masks}", layout.name("so")));
            vector(out, "  ", &items);

            self.write_shift(out, index, Some(pattern), index.checked_sub(1));
            match pattern.capture {
                Capture::Single => {
                    let expected = layout
                        .group("obs")
                        .map(|_| format!(" ({})", self.expected(pattern)))
                        .unwrap_or_default();
                    line(out, format_args!("    C \"capture\"{expected};\n"));
                }
                Capture::LaunchOnCapture => {
                    let mut arguments = Vec::new();
                    if layout.group("obs").is_some() {
                        arguments.push(self.expected(pattern));
                    }
                    if layout.group("io").is_some() {
                        arguments.push(self.driven(pattern, "io"));
                    }
                    let arguments = if arguments.is_empty() {
                        String::new()
                    } else {
                        format!(" ({})", arguments.join(", "))
                    };
                    line(out, format_args!("    C \"launch_capture\"{arguments};\n"));
                }
            }
            if index + 1 == self.patterns.len() {
                self.write_shift(out, index + 1, None, Some(index));
            }
            out.push_str("}\n");
        }
    }

    /// Appends the `load_unload` calls of shift `index`: `load` is the
    /// pattern it loads and `unload` the pattern whose response it
    /// compares, either of which may be absent.
    fn write_shift(
        &self,
        out: &mut String,
        index: usize,
        load: Option<&Pattern>,
        unload: Option<usize>,
    ) {
        let map = self.stitched.chain_map();
        let shifts = map.shift_cycles();
        let unload = unload.map(|pattern| &self.patterns[pattern]);
        let comment = match (load, unload) {
            (Some(load), Some(unload)) => format!(
                "the response of \"{}\" and the load of \"{}\"",
                unload.name, load.name
            ),
            (Some(load), None) => format!("the load of \"{}\"", load.name),
            (None, Some(unload)) => format!("the response of \"{}\"", unload.name),
            (None, None) => unreachable!("a shift loads or unloads a pattern"),
        };
        line(out, format_args!("  // Shift {index}: {comment}.\n"));
        for cycle in 0..shifts {
            let mut driven = String::with_capacity(map.num_chains());
            let mut expected = String::with_capacity(map.num_chains());
            for (chain_index, chain) in map.chains().iter().enumerate() {
                let load_position = shifts - 1 - cycle;
                driven.push(match load {
                    Some(pattern) if load_position < chain.length() => {
                        bit(pattern.load[chain_index][load_position])
                    }
                    _ => '0',
                });
                expected.push(match (unload, chain.length().checked_sub(cycle + 1)) {
                    (Some(pattern), Some(position)) => {
                        compare(pattern.response[chain_index][position])
                    }
                    _ => 'X',
                });
            }
            line(
                out,
                format_args!("    C \"load_unload\" ({driven}, {expected});\n"),
            );
        }
    }

    /// Returns the characters the setup vector of `pattern` drives on the
    /// group `what`, `pi` or `io`.
    fn driven(&self, pattern: &Pattern, what: &str) -> String {
        let layout = &self.layout;
        let positions: Vec<usize> = match what {
            "pi" => layout.pure_inputs().collect(),
            "io" => layout.inouts().collect(),
            other => panic!("no driven group called {other}"),
        };
        positions
            .iter()
            .map(|&position| bit(pattern.inputs[layout.capture_position(position)]))
            .collect()
    }

    /// Returns the characters of `obs` for `pattern`: an `L`, `H` or `X`
    /// per output that is not an inout, and the composite character of
    /// each inout, from its input bit and its expected bit.
    fn expected(&self, pattern: &Pattern) -> String {
        let layout = &self.layout;
        layout
            .outputs
            .iter()
            .enumerate()
            .map(|(output, port)| match port {
                Output::Pure(_) => compare(pattern.outputs[output]),
                Output::Inout(position) => composite(
                    pattern.inputs[layout.capture_position(*position)],
                    pattern.outputs[output],
                ),
            })
            .collect()
    }
}

/// Appends one `V` block of `items` at `indent`.
fn vector(out: &mut String, indent: &str, items: &[String]) {
    line(out, format_args!("{indent}V {{\n"));
    for item in items {
        line(out, format_args!("{indent}  {item};\n"));
    }
    line(out, format_args!("{indent}}}\n"));
}

/// Returns the waveform entries of a compared signal in a table whose
/// compare windows run from `open` to `close`.
fn compared<'a>(open: &'a str, close: &'a str) -> Vec<(&'static str, Vec<(&'a str, &'a str)>)> {
    vec![
        ("L", vec![(open, "L"), (close, "X")]),
        ("H", vec![(open, "H"), (close, "X")]),
        ("X", vec![("0ns", "X")]),
    ]
}

/// Returns the composite waveform entries of an inout in a table whose
/// compare windows run from `open` to `close`.
fn composites<'a>(open: &'a str, close: &'a str) -> Vec<(&'static str, Vec<(&'a str, &'a str)>)> {
    vec![
        ("L", vec![("0ns", "0"), (open, "L"), (close, "X")]),
        ("H", vec![("0ns", "1"), (open, "H"), (close, "X")]),
        ("l", vec![("0ns", "1"), (open, "L"), (close, "X")]),
        ("h", vec![("0ns", "0"), (open, "H"), (close, "X")]),
    ]
}

/// Appends the waveforms of `owner`: each selector, then its events, a
/// later event of the same waveform on its own line.
fn waveforms(out: &mut String, owner: &str, entries: &[(&str, Vec<(&str, &str)>)]) {
    let mut body = String::new();
    for (selector, events) in entries {
        for (index, (time, event)) in events.iter().enumerate() {
            match index {
                0 => line(
                    &mut body,
                    format_args!("        {selector} '{time}' {event};\n"),
                ),
                _ => line(&mut body, format_args!("        '{time}' {event};\n")),
            }
        }
    }
    line(out, format_args!("      {owner} {{\n{body}      }}\n"));
}

/// Returns the composite character of an inout driven with `bit` and
/// expected to show `expected`: its drive alone for a don't care.
fn composite(bit: bool, expected: Expect) -> char {
    match (bit, expected) {
        (_, Expect::DontCare) => drive(bit),
        (false, Expect::Zero) => 'L',
        (true, Expect::One) => 'H',
        (true, Expect::Zero) => 'l',
        (false, Expect::One) => 'h',
    }
}

/// Returns `1` or `0` for `bit`.
fn bit(value: bool) -> char {
    if value {
        '1'
    } else {
        '0'
    }
}

/// Returns the character of an expected bit on a compared signal.
fn compare(expected: Expect) -> char {
    match expected {
        Expect::Zero => 'L',
        Expect::One => 'H',
        Expect::DontCare => 'X',
    }
}

/// Returns `1` or `0` for `bit`.
fn drive(value: bool) -> char {
    if value {
        '1'
    } else {
        '0'
    }
}

/// Returns the prefix of every name the document gives itself: `dft_`,
/// or else the first of `dft1_`, `dft2_`, ... that no signal begins with.
fn prefix(stitched: &Stitched) -> String {
    let netlist = stitched.design().netlist();
    let names: Vec<&str> = stitched
        .original_inputs()
        .iter()
        .chain(stitched.original_outputs().iter())
        .map(|&net| netlist.net_name(net))
        .chain([SCAN_IN, SCAN_OUT, SCAN_EN])
        .collect();
    std::iter::once("dft_".to_owned())
        .chain((1..).map(|number| format!("dft{number}_")))
        .find(|candidate| {
            names
                .iter()
                .all(|name| !name.starts_with(candidate.as_str()))
        })
        .expect("the candidates never run out")
}

/// Returns `name` as the document writes a signal: bare when it is an
/// identifier that spells no keyword, and in double quotes otherwise.
fn signal_name(name: &str) -> Result<String, StilError> {
    writable(name)
        .then(|| {
            if is_plain(name) {
                name.to_owned()
            } else {
                format!("\"{name}\"")
            }
        })
        .ok_or(StilError::Name {
            what: "signal",
            name: name.to_owned(),
        })
}

/// Returns `name` in double quotes.
fn quoted(name: &str, what: &'static str) -> Result<String, StilError> {
    writable(name)
        .then(|| format!("\"{name}\""))
        .ok_or(StilError::Name {
            what,
            name: name.to_owned(),
        })
}

/// Returns `true` if `name` holds no double quote, backslash or control
/// character.
fn writable(name: &str) -> bool {
    !name
        .chars()
        .any(|character| character == '"' || character == '\\' || character.is_control())
}

/// Returns `true` if `name` is a plain signal name: an identifier that
/// spells no keyword of the language.
fn is_plain(name: &str) -> bool {
    is_identifier(name) && !is_keyword(name)
}

/// Returns `true` if `name` is an identifier as IEEE 1450-1999 defines
/// one: a letter or an underscore, then letters, digits and underscores.
fn is_identifier(name: &str) -> bool {
    let mut chars = name.chars();
    chars
        .next()
        .is_some_and(|first| first.is_ascii_alphabetic() || first == '_')
        && chars.all(|rest| rest.is_ascii_alphanumeric() || rest == '_')
}

/// Returns `true` if `name` spells a keyword of [`KEYWORDS`], compared
/// without regard to case.
fn is_keyword(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    KEYWORDS.binary_search(&lower.as_str()).is_ok()
}

/// Appends one formatted line to `out`, which cannot fail on a `String`.
fn line(out: &mut String, args: fmt::Arguments<'_>) {
    out.write_fmt(args)
        .expect("writing to a `String` cannot fail");
}
