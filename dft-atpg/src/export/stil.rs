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
//! The document uses IEEE 1450-1999 (STIL 1.0). The IEEE working group's
//! [introductory grammar][bnf] and [clarifications][clarifications] describe
//! the syntax and execution rules used here.
//!
//! | Construct | IEEE 1450-1999 clause | What is written |
//! |---|---|---|
//! | `STIL`, `Header` | 8, 9 | Version 1.0 and a deterministic title and source |
//! | `Signals` | 6.8, 14 | Primary ports as `In`, `Out` or `InOut`, plus individual quoted `"scan_in[k]"` and `"scan_out[k]"` pins and `scan_en` |
//! | `SignalGroups` | 6.14, 15 | Ordered signal expressions joined by `+`. The groups are `pi` (input only), `io` (inout), `po` (output only), `obs` (all primary outputs), `si` and `so`. Empty groups are omitted |
//! | `ScanStructures` | 20 | One chain per scan chain with its length, serial ports and master clock. Vectors drive the active-high scan enable |
//! | `Timing` | 18 | A timing domain with the `shift` and `at_speed` waveform tables |
//! | `PatternExec`, `PatternBurst` | 16, 17 | The timing domain, the referenced burst, and its ordered `PatList` |
//! | `W`, `V`, `Call` | 21–23 | Select a waveform table, apply a vector, or invoke a procedure |
//! | `Procedures` | 24 | `load_unload`, `capture` and `launch_capture`. A call supplies waveform characters by signal or group, one character for each `#` in the body |
//!
//! [bnf]: https://grouper.ieee.org/groups/1450/dot0/bnf.pdf
//! [clarifications]: https://grouper.ieee.org/groups/1450/dot0/1450_clarifications.pdf
//!
//! A group, table, timing or scan domain, and the burst use the prefix
//! `dft_`, or the first of `dft1_`, `dft2_`, ... that no signal begins with.
//!
//! # Names
//!
//! User signal names and pattern names are double-quoted at every use.
//! This also covers names reserved by STIL or containing punctuation such
//! as `x$1`. Names must be nonempty printable ASCII, with no double
//! quotes or backslashes. The quoted token must fit in 1024 characters.
//! An unsupported name returns [`StilError::Name`].
//!
//! # Timing
//!
//! Waveform characters select blocks of timed events. `D` and `U` drive
//! low and high. `l` and `h` start low and high compare windows, which
//! end at an `X` (CompareUnknown) event. Compare events preserve the
//! previously driven value, as described in the clarification to clause
//! 18.4. Waveform selections inside a procedure are local to the call.
//!
//! | `WaveformTable` | `Period` | Clock `P` | Compare window |
//! |---|---|---|---|
//! | `shift` | `10ns` | rises at `5ns`, falls at `7ns` | `1ns` to `4ns`, before the edge |
//! | `at_speed` | `4ns` | rises at `0ns`, falls at `1ns` | `2ns` to `3ns`, between two edges |
//!
//! The clock rests at 0. The assumptions follow the Verilog bench, with
//! nanoseconds as its time steps:
//!
//! 1. **Load and unload.** A call to `load_unload` sets `scan_en`
//!    to 1 and pulses the clock in the `shift` table. It drives `scan_in`
//!    at `0ns` and compares `scan_out` before the edge. Primary
//!    inputs, including inouts, receive their drive-only waveforms.
//! 2. **Capture.** `capture` sets `scan_en` to 0, compares primary
//!    outputs from `1ns` to `4ns` and clocks at `5ns`. A clock-low
//!    vector then restores the compare masks.
//! 3. **Launch on capture.** `launch_capture` gives `scan_en` one
//!    `shift` period to settle at 0 before switching to `at_speed`.
//!    The first clock pulse launches at `0ns`. The primary outputs
//!    are compared from `2ns` to `3ns`, and the second pulse captures
//!    at `4ns` with compares masked. The primary inputs hold their
//!    drive across both edges.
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
//! also holds the final unload. Each quoted scan pin is a scalar named
//! for its bit on the stitched design. Every `Pattern` block begins with a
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
//! The load and the primary-input drives use `0` and `1`. A port
//! that is both a primary input and a primary output is an `InOut`.
//! During capture it uses the same `L`, `H` and `X` compare waveforms as
//! other outputs. Its driver holds the binary value set before capture,
//! including when its comparison is masked.
//!
//! # Errors
//!
//! [`Stil::new`] returns the first [`StilError`] it finds: a signal name
//! that cannot be written, a clock that is also a primary output, or a
//! malformed pattern. Invalid or repeated names are checked before the
//! pattern dimensions, and so is a launch on shift, which is refused as
//! [`StilError::LaunchOnShift`]: this subset writes none, as its load
//! would end in a launch edge with `scan_en` still at 1. Dimension and
//! expectation errors wrap the same PatternError the Verilog bench
//! returns.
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
//!     pushed_out: Vec::new(),
//!     inputs: vec![true],
//!     outputs: vec![Expect::One],
//!     response: vec![vec![Expect::Zero]],
//! };
//! let stil = Stil::new(&stitched, vec![pattern])?;
//! assert_eq!(stil.patterns().len(), 1);
//! assert!(stil.stil().contains("  Call \"load_unload\" {\n    dft_si = 1;"));
//! assert!(stil.stil().contains("  Call \"capture\" {\n"));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::collections::HashSet;
use std::fmt::{self, Write};

use super::testbench::{capture_inputs, check_pushed_out, check_vectors, clock, expected_bits};
use super::{Capture, Expect, Pattern, PatternError};
use crate::scan::{Stitched, SCAN_EN, SCAN_IN, SCAN_OUT};

/// Why a list of [`Pattern`]s cannot be written as STIL for a stitched
/// design.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum StilError {
    /// A pattern does not fit the design: the problem the Verilog bench
    /// reports for it.
    Pattern(PatternError),
    /// A signal or pattern name is outside the supported STIL spelling.
    Name {
        /// `signal` or `pattern`.
        what: &'static str,
        /// The name.
        name: String,
    },
    /// Two patterns have the same name in the burst.
    DuplicatePatternName {
        /// The shared name.
        name: String,
    },
    /// The clock is also a primary output. This subset reserves the
    /// clock waveform for driving the clock.
    ClockOutput {
        /// The clock net.
        clock: String,
    },
    /// A pattern is a launch-on-shift test, which this subset does not
    /// write: its load would end in a scan-enabled launch edge, which
    /// `load_unload` and `launch_capture` cannot give.
    LaunchOnShift {
        /// The pattern, numbered from 0 in the order given.
        pattern: usize,
        /// Its name.
        name: String,
    },
}

impl fmt::Display for StilError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StilError::Pattern(error) => error.fmt(f),
            StilError::Name { what, name } => write!(
                f,
                "the {what} name {name:?} cannot be written in STIL: expected 1 to 1022 printable ASCII characters without a double quote or backslash"
            ),
            StilError::DuplicatePatternName { name } => {
                write!(f, "the STIL pattern name {name:?} occurs more than once")
            }
            StilError::ClockOutput { clock } => write!(
                f,
                "the clock `{clock}` is also a primary output; this STIL subset reserves its waveform for the clock drive"
            ),
            StilError::LaunchOnShift { pattern, name } => write!(
                f,
                "pattern {pattern} ({name}) is a launch on shift, which this STIL subset does not write"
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
    /// Every primary output in declaration order, and whether it is also an input.
    outputs: Vec<(String, bool)>,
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
                Ok((
                    signal_name(netlist.net_name(net))?,
                    stitched.original_inputs().contains(&net),
                ))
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
                .filter(|(_, is_input)| !is_input)
                .map(|(name, _)| name.clone())
                .collect(),
            "obs" => self.outputs.iter().map(|(name, _)| name.clone()).collect(),
            "si" => (0..self.chains)
                .map(|chain| scan_pin(SCAN_IN, chain))
                .collect(),
            "so" => (0..self.chains)
                .map(|chain| scan_pin(SCAN_OUT, chain))
                .collect(),
            other => panic!("no group called {other}"),
        }
    }

    /// Returns the name of the group `what`, or `None` while the group
    /// would be empty.
    fn group(&self, what: &str) -> Option<String> {
        (self.group_width(what) != 0).then(|| self.name(what))
    }

    fn group_width(&self, what: &str) -> usize {
        match what {
            "pi" => self.pure_inputs().count(),
            "io" => self.inouts().count(),
            "po" => self
                .outputs
                .iter()
                .filter(|(_, is_input)| !is_input)
                .count(),
            "obs" => self.outputs.len(),
            "si" | "so" => self.chains,
            other => panic!("no group called {other}"),
        }
    }

    /// Fills every signal of a nonempty group with one waveform character.
    fn fill(&self, what: &str, character: char) -> Option<Assignment> {
        let width = self.group_width(what);
        (width != 0).then(|| Assignment::new(self.name(what), character.to_string().repeat(width)))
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
    /// `patterns` from the first, [`StilError::Name`] for a pattern name,
    /// [`StilError::DuplicatePatternName`] and [`StilError::LaunchOnShift`].
    /// Dimension and expectation errors wrap the [`PatternError`] the
    /// Verilog bench returns, under [`StilError::Pattern`]:
    /// [`PatternError::ChainCount`] or [`PatternError::ChainLength`] for
    /// the `load` and then the `response`, then
    /// [`PatternError::PushedOutCount`], [`PatternError::InputCount`],
    /// [`PatternError::OutputCount`] and [`PatternError::NothingExpected`].
    pub fn new(stitched: &'a Stitched, patterns: Vec<Pattern>) -> Result<Self, StilError> {
        let layout = Layout::new(stitched)?;
        if patterns.is_empty() {
            return Err(PatternError::NoPatterns.into());
        }
        let map = stitched.chain_map();
        let inputs = capture_inputs(stitched).len();
        let outputs = stitched.original_outputs().len();
        let mut names = HashSet::new();
        for (pattern, details) in patterns.iter().enumerate() {
            let name = details.name.as_str();
            check_name(name, "pattern")?;
            if !names.insert(name) {
                return Err(StilError::DuplicatePatternName {
                    name: name.to_owned(),
                });
            }
            if details.capture == Capture::LaunchOnShift {
                return Err(StilError::LaunchOnShift {
                    pattern,
                    name: name.to_owned(),
                });
            }
            check_vectors("load", &details.load, map, pattern, name)?;
            check_vectors("response", &details.response, map, pattern, name)?;
            check_pushed_out(details, map, pattern)?;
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
        out.push_str(
            "STIL 1.0;\n\
             // Shift j unloads the response of pattern j - 1 while it loads pattern j.\n\
             Header {\n  Title \"Scan patterns\";\n  Source \"dft-atpg\";\n}\n",
        );
    }

    /// Appends the `Signals` block.
    fn write_signals(&self, out: &mut String) {
        let layout = &self.layout;
        out.push_str("Signals {\n");
        for (name, is_output) in &layout.inputs {
            let kind = if *is_output { "InOut" } else { "In" };
            line(out, format_args!("  {name} {kind};\n"));
        }
        for name in layout.members("po") {
            line(out, format_args!("  {name} Out;\n"));
        }
        for chain in 0..layout.chains {
            line(out, format_args!("  {} In;\n", scan_pin(SCAN_IN, chain)));
        }
        for chain in 0..layout.chains {
            line(out, format_args!("  {} Out;\n", scan_pin(SCAN_OUT, chain)));
        }
        line(out, format_args!("  {SCAN_EN} In;\n}}\n"));
    }

    /// Appends the `SignalGroups` block, without an empty group.
    fn write_groups(&self, out: &mut String) {
        out.push_str("SignalGroups {\n");
        for what in ["pi", "io", "po", "si", "so", "obs"] {
            let members = self.layout.members(what);
            if !members.is_empty() {
                let name = self.layout.name(what);
                line(out, format_args!("  {name} = '{}';\n", members.join(" + ")));
            }
        }
        out.push_str("}\n");
    }

    /// Appends the `ScanStructures` block: one chain per chain of the
    /// map, with its length and its ports.
    fn write_scan_structures(&self, out: &mut String) {
        line(
            out,
            format_args!("ScanStructures \"{}\" {{\n", self.layout.name("scan")),
        );
        for chain in self.stitched.chain_map().chains() {
            let index = chain.index();
            line(
                out,
                format_args!(
                    "  ScanChain \"chain_{index}\" {{\n    ScanLength {};\n    ScanIn {};\n    ScanOut {};\n    ScanMasterClock {};\n  }}\n",
                    chain.length(), scan_pin(SCAN_IN, index), scan_pin(SCAN_OUT, index), self.layout.clock
                ),
            );
        }
        out.push_str("}\n");
    }

    /// Appends the `Timing` block with its two `WaveformTable`s.
    fn write_timing(&self, out: &mut String) {
        line(
            out,
            format_args!("Timing \"{}\" {{\n", self.layout.name("timing")),
        );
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
        let mut pulse = vec![(rise, "U"), (fall, "D")];
        if rise != "0ns" {
            pulse.insert(0, ("0ns", "D"));
        }
        waveforms(
            out,
            &layout.clock,
            &[("0", vec![("0ns", "D")]), ("P", pulse)],
        );
        let driven = [("0", vec![("0ns", "D")]), ("1", vec![("0ns", "U")])];
        waveforms(out, SCAN_EN, &driven);
        waveforms(out, &layout.name("si"), &driven);
        waveforms(out, &layout.name("so"), &compared(open, close));
        if let Some(pi) = layout.group("pi") {
            waveforms(out, &pi, &driven);
        }
        if let Some(io) = layout.group("io") {
            let mut all: Vec<(&str, Vec<(&str, &str)>)> = driven.to_vec();
            all.extend(compared(open, close));
            waveforms(out, &io, &all);
        }
        if let Some(po) = layout.group("po") {
            waveforms(out, &po, &compared(open, close));
        }
        out.push_str("    }\n  }\n");
    }

    /// Appends the burst and its binding to the scan and timing domains.
    fn write_burst(&self, out: &mut String) {
        let burst = self.layout.name("burst");
        let scan = self.layout.name("scan");
        let timing = self.layout.name("timing");
        line(
            out,
            format_args!(
                "PatternBurst \"{burst}\" {{\n  ScanStructures \"{scan}\";\n  PatList {{\n"
            ),
        );
        for pattern in &self.patterns {
            line(out, format_args!("    \"{}\";\n", pattern.name));
        }
        line(
            out,
            format_args!(
                "  }}\n}}\nPatternExec {{\n  Timing \"{timing}\";\n  PatternBurst \"{burst}\";\n}}\n"
            ),
        );
    }

    /// Appends the shift and capture procedures. Each first vector
    /// specifies every port, including those substituted by its call.
    fn write_procedures(&self, out: &mut String) {
        let layout = &self.layout;
        let clock = &layout.clock;
        let shift = layout.name("shift");
        let at_speed = layout.name("at_speed");

        out.push_str("Procedures {\n");
        line(
            out,
            format_args!("  \"load_unload\" {{\n    W \"{shift}\";\n"),
        );
        let mut shift_cycle = vec![Assignment::new(clock, "P"), Assignment::new(SCAN_EN, "1")];
        shift_cycle.extend(
            ["si", "so", "pi", "io"]
                .into_iter()
                .filter_map(|group| layout.fill(group, '#')),
        );
        shift_cycle.extend(layout.fill("po", 'X'));
        assignments(out, "    ", "V", &shift_cycle);
        out.push_str("  }\n");

        let mut functional = vec![Assignment::new(SCAN_EN, "0")];
        functional.extend(layout.fill("si", '0'));
        functional.extend(layout.fill("so", 'X'));
        functional.extend(layout.fill("pi", '#'));
        let mut sample = vec![Assignment::new(clock, "P")];
        sample.extend(layout.fill("obs", '#'));
        let mut masked = vec![Assignment::new(clock, "0")];
        masked.extend(layout.fill("obs", 'X'));

        line(out, format_args!("  \"capture\" {{\n    W \"{shift}\";\n"));
        let single = functional
            .iter()
            .chain(&sample)
            .cloned()
            .collect::<Vec<_>>();
        assignments(out, "    ", "V", &single);
        assignments(out, "    ", "V", &masked);
        out.push_str("  }\n");

        line(
            out,
            format_args!("  \"launch_capture\" {{\n    W \"{shift}\";\n"),
        );
        functional.extend(masked);
        assignments(out, "    ", "V", &functional);
        line(out, format_args!("    W \"{at_speed}\";\n"));
        assignments(out, "    ", "V", &sample);
        let mut latch = vec![Assignment::new(clock, "P")];
        latch.extend(layout.fill("obs", 'X'));
        assignments(out, "    ", "V", &latch);
        out.push_str("  }\n}\n");
    }

    /// Appends one Pattern block per pattern, the last with the final
    /// unload.
    fn write_patterns(&self, out: &mut String) {
        let layout = &self.layout;
        let clock = &layout.clock;
        let shift = layout.name("shift");
        let mut previous = None;
        for (index, pattern) in self.patterns.iter().enumerate() {
            line(
                out,
                format_args!("Pattern \"{}\" {{\n  W \"{shift}\";\n", pattern.name),
            );
            let pi = self.input_assignment(pattern, "pi");
            let io = self.input_assignment(pattern, "io");
            let inputs: Vec<_> = pi.iter().chain(&io).cloned().collect();
            let mut setup = vec![Assignment::new(clock, "0"), Assignment::new(SCAN_EN, "1")];
            setup.extend(inputs.iter().cloned());
            setup.extend(layout.fill("si", '0'));
            setup.extend(layout.fill("so", 'X'));
            setup.extend(layout.fill("po", 'X'));
            assignments(out, "  ", "V", &setup);

            self.write_shift(out, index, Some(pattern), previous, &inputs);
            let procedure = match pattern.capture {
                Capture::Single => "capture",
                Capture::LaunchOnCapture => "launch_capture",
                // `new` refuses a launch on shift.
                Capture::LaunchOnShift => unreachable!("a launch on shift reached the writer"),
            };
            let mut arguments: Vec<_> = pi.into_iter().collect();
            if let Some(obs) = layout.group("obs") {
                let expected: String = pattern.outputs.iter().copied().map(compare).collect();
                arguments.push(Assignment::new(obs, expected));
            }
            assignments(out, "  ", &format!("Call \"{procedure}\""), &arguments);
            if index + 1 == self.patterns.len() {
                self.write_shift(out, index + 1, None, Some(pattern), &inputs);
            }
            previous = Some(pattern);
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
        unload: Option<&Pattern>,
        inputs: &[Assignment],
    ) {
        let map = self.stitched.chain_map();
        let shifts = map.shift_cycles();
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
            let mut arguments = vec![
                Assignment::new(self.layout.name("si"), driven),
                Assignment::new(self.layout.name("so"), expected),
            ];
            arguments.extend(inputs.iter().cloned());
            assignments(out, "  ", "Call \"load_unload\"", &arguments);
        }
    }

    /// Returns a binary drive assignment for the chosen input group.
    fn input_assignment(&self, pattern: &Pattern, what: &str) -> Option<Assignment> {
        let layout = &self.layout;
        let positions: Vec<_> = match what {
            "pi" => layout.pure_inputs().collect(),
            "io" => layout.inouts().collect(),
            other => panic!("no driven group called {other}"),
        };
        let bits: String = positions
            .iter()
            .map(|&position| bit(pattern.inputs[layout.capture_position(position)]))
            .collect();
        (!bits.is_empty()).then(|| Assignment::new(layout.name(what), bits))
    }
}

#[derive(Clone)]
struct Assignment {
    reference: String,
    data: String,
}

impl Assignment {
    fn new(reference: impl Into<String>, data: impl Into<String>) -> Self {
        Self {
            reference: reference.into(),
            data: data.into(),
        }
    }
}

/// Appends a vector or procedure call with its signal assignments.
fn assignments(out: &mut String, indent: &str, statement: &str, items: &[Assignment]) {
    if items.is_empty() {
        line(out, format_args!("{indent}{statement};\n"));
        return;
    }
    line(out, format_args!("{indent}{statement} {{\n"));
    for item in items {
        let Assignment { reference, data } = item;
        line(out, format_args!("{indent}  {reference} ="));
        // STIL limits a single token to 1024 characters.
        for chunk in data.as_bytes().chunks(1024) {
            line(
                out,
                format_args!(
                    " {}",
                    std::str::from_utf8(chunk).expect("waveform characters are ASCII")
                ),
            );
        }
        out.push_str(";\n");
    }
    line(out, format_args!("{indent}}}\n"));
}

/// Returns the waveform entries of a compared signal in a table whose
/// compare windows run from `open` to `close`.
fn compared<'a>(open: &'a str, close: &'a str) -> Vec<(&'static str, Vec<(&'a str, &'a str)>)> {
    vec![
        ("L", vec![(open, "l"), (close, "X")]),
        ("H", vec![(open, "h"), (close, "X")]),
        ("X", vec![("0ns", "X")]),
    ]
}

/// Appends each waveform character and its timed event block.
fn waveforms(out: &mut String, owner: &str, entries: &[(&str, Vec<(&str, &str)>)]) {
    line(out, format_args!("      {owner} {{\n"));
    for (selector, events) in entries {
        line(out, format_args!("        {selector} {{"));
        for (time, event) in events {
            line(out, format_args!(" '{time}' {event};"));
        }
        out.push_str(" }\n");
    }
    out.push_str("      }\n");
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

/// Returns the scalar STIL name of one bit of a Verilog scan port.
fn scan_pin(port: &str, chain: usize) -> String {
    format!("\"{port}[{chain}]\"")
}

/// Quotes a user-supplied port name at both declaration and use.
fn signal_name(name: &str) -> Result<String, StilError> {
    check_name(name, "signal")?;
    Ok(format!("\"{name}\""))
}

fn check_name(name: &str, what: &'static str) -> Result<(), StilError> {
    if name.is_empty()
        || name.len() > 1022
        || !name
            .bytes()
            .all(|byte| (b' '..=b'~').contains(&byte) && !matches!(byte, b'"' | b'\\'))
    {
        return Err(StilError::Name {
            what,
            name: name.to_owned(),
        });
    }
    Ok(())
}

/// Appends one formatted line to `out`, which cannot fail on a `String`.
fn line(out: &mut String, args: fmt::Arguments<'_>) {
    out.write_fmt(args)
        .expect("writing to a `String` cannot fail");
}
