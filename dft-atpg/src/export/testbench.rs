//! A self-checking IEEE 1364 testbench that replays scan patterns on a
//! stitched design.
//!
//! The sampling points are those of the shift order the scan module
//! documents ([`crate::scan`] § Shift order). The language is that of IEEE
//! 1364-2001: named port connections, a task and the system tasks
//! `$display`, `$stop` and `$finish`. Written from scratch for this crate.

use std::cmp::Ordering;
use std::fmt::{self, Write};

use crate::fault::{NetId, ScanCellId};
use crate::scan::{ChainMap, Stitched, SCAN_EN, SCAN_IN, SCAN_OUT};

/// What a primary output or a scan cell must show for a pattern to pass.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Expect {
    /// The response must be 0.
    Zero,
    /// The response must be 1.
    One,
    /// The response is not compared.
    DontCare,
}

impl Expect {
    /// Returns the value compared against, or `None` for a don't care.
    pub const fn known(self) -> Option<bool> {
        match self {
            Self::Zero => Some(false),
            Self::One => Some(true),
            Self::DontCare => None,
        }
    }
}

/// The functional clock edges a [`Pattern`] has between its load and its
/// unload.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Capture {
    /// One edge, which captures: the form of a stuck-at test.
    #[default]
    Single,
    /// Two edges, the first of which launches a transition and the second
    /// captures its effect, with the primary inputs held over both: the
    /// form of a launch-on-capture transition test.
    LaunchOnCapture,
    /// One functional edge, which captures: the last edge of the load
    /// launches the transition while `scan_en` is still 1, and the primary
    /// inputs are held over both frames: the form of a launch-on-shift
    /// transition test.
    LaunchOnShift,
}

/// How a [`Testbench`] loads every [`Pattern`] into the chains and reads
/// its response back.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Load {
    /// Every pattern is shifted in and out in full: `M` load edges and
    /// `M` unload cycles, for `M` the `shift_cycles` of the chain map.
    Serial,
    /// The scan cells are set directly before the last `kept_shifts` shift
    /// cycles of the load and the ones the last `kept_shifts` unload
    /// cycles do not reach are read directly after the capture. The bench
    /// checks every chain in full before the first pattern. A count of
    /// `M` or more shifts every pattern in full; 0 is refused.
    Parallel { kept_shifts: usize },
}

/// One scan test: a state to load, the primary inputs to capture with and
/// the responses expected of the design. The lengths are those of the
/// [input contract](super#the-pattern-input-contract).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pattern {
    /// The name the bench reports the pattern by.
    pub name: String,
    /// How many functional edges follow the load.
    pub capture: Capture,
    /// The state loaded, one vector per chain in the order of the chain
    /// map: `load[k][p]` is the bit the flip-flop at position `p` of chain
    /// `k` holds once the load is over.
    pub load: Vec<Vec<bool>>,
    /// Under [`Capture::LaunchOnShift`], the bit the launch edge pushes
    /// out of each chain, one per chain in the order of the chain map:
    /// `pushed_out[k]` is what the last flip-flop of chain `k` holds one
    /// edge before the load is over. Empty under the other captures.
    pub pushed_out: Vec<bool>,
    /// The capture inputs, one bit per primary input other than the clock,
    /// in the order the design declares them.
    pub inputs: Vec<bool>,
    /// What every primary output shows before the capture edge, the last
    /// functional edge, in the order the design declares them.
    pub outputs: Vec<Expect>,
    /// The state captured, one vector per chain in the order of the chain
    /// map: `response[k][p]` is what the flip-flop at position `p` of chain
    /// `k` must hold after the capture edge.
    pub response: Vec<Vec<Expect>>,
}

/// What a load edge puts on one chain, as [`Pattern::load_bit`] finds it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum LoadBit {
    /// The bit the position holds once the load is over.
    Loaded(bool),
    /// The [`pushed_out`](Pattern::pushed_out) bit of the chain.
    PushedOut(bool),
    /// A position the chain does not have, driven with 0.
    Padding,
}

impl LoadBit {
    /// The value driven on `scan_in`.
    pub(super) const fn value(self) -> bool {
        match self {
            Self::Loaded(bit) | Self::PushedOut(bit) => bit,
            Self::Padding => false,
        }
    }
}

impl Pattern {
    /// The number of rising edges of a load of `shifts` shift cycles: one
    /// more under launch on shift, for the launch edge. A full load has
    /// the `shift_cycles` of the chain map, and a parallel load the cycles
    /// it keeps.
    pub(super) fn load_edges(&self, shifts: usize) -> usize {
        shifts + usize::from(self.capture == Capture::LaunchOnShift)
    }

    /// The bit the load shifts into chain `chain` for `position`: the edge
    /// `load_edges - 1 - position` drives it. The pattern must have passed
    /// [`check_vectors`] and [`check_pushed_out`].
    pub(super) fn load_bit(&self, chain: usize, position: usize) -> LoadBit {
        let load = &self.load[chain];
        match position.cmp(&load.len()) {
            Ordering::Less => LoadBit::Loaded(load[position]),
            Ordering::Equal if self.capture == Capture::LaunchOnShift => {
                LoadBit::PushedOut(self.pushed_out[chain])
            }
            _ => LoadBit::Padding,
        }
    }
}

/// Why a list of [`Pattern`]s cannot be replayed on a stitched design.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum PatternError {
    /// There is no pattern to replay.
    NoPatterns,
    /// The `load` or the `response` of a pattern does not have one vector
    /// per chain.
    ChainCount {
        /// The pattern, numbered from 0 in the order given.
        pattern: usize,
        /// Its name.
        name: String,
        /// `load` or `response`.
        field: &'static str,
        /// The number of chains of the design.
        expected: usize,
        /// The number of vectors found.
        found: usize,
    },
    /// One vector of the `load` or the `response` of a pattern is not as
    /// long as its chain.
    ChainLength {
        /// The pattern, numbered from 0 in the order given.
        pattern: usize,
        /// Its name.
        name: String,
        /// `load` or `response`.
        field: &'static str,
        /// The chain the vector belongs to.
        chain: usize,
        /// The number of flip-flops of that chain.
        expected: usize,
        /// The number of bits found.
        found: usize,
    },
    /// The `inputs` of a pattern do not have one bit per primary input
    /// other than the clock.
    InputCount {
        /// The pattern, numbered from 0 in the order given.
        pattern: usize,
        /// Its name.
        name: String,
        /// The number of primary inputs other than the clock.
        expected: usize,
        /// The number of bits found.
        found: usize,
    },
    /// The `outputs` of a pattern do not have one bit per primary output.
    OutputCount {
        /// The pattern, numbered from 0 in the order given.
        pattern: usize,
        /// Its name.
        name: String,
        /// The number of primary outputs.
        expected: usize,
        /// The number of bits found.
        found: usize,
    },
    /// The `pushed_out` of a pattern is not empty outside launch on
    /// shift, or has not one bit per chain under it.
    PushedOutCount {
        /// The pattern, numbered from 0 in the order given.
        pattern: usize,
        /// Its name.
        name: String,
        /// The number of bits the pattern takes: the number of chains of
        /// the design under launch on shift, 0 otherwise.
        expected: usize,
        /// The number of bits found.
        found: usize,
    },
    /// Every expected bit of a pattern is a don't care.
    NothingExpected {
        /// The pattern, numbered from 0 in the order given.
        pattern: usize,
        /// Its name.
        name: String,
    },
    /// A [`Load::Parallel`] bench was asked to keep no shift cycle.
    NoKeptShifts,
}

impl fmt::Display for PatternError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            PatternError::NoPatterns => f.write_str("no pattern to replay"),
            PatternError::ChainCount {
                pattern,
                name,
                field,
                expected,
                found,
            } => {
                let noun = if *found == 1 { "vector" } else { "vectors" };
                write!(
                    f,
                    "pattern {pattern} ({name}): `{field}` has {found} {noun}, but the design has {expected} chains"
                )
            }
            PatternError::ChainLength {
                pattern,
                name,
                field,
                chain,
                expected,
                found,
            } => {
                let noun = if *found == 1 { "bit" } else { "bits" };
                let flip_flops = if *expected == 1 {
                    "flip-flop"
                } else {
                    "flip-flops"
                };
                write!(
                    f,
                    "pattern {pattern} ({name}): `{field}` of chain {chain} has {found} {noun}, but the chain holds {expected} {flip_flops}"
                )
            }
            PatternError::InputCount {
                pattern,
                name,
                expected,
                found,
            } => {
                let noun = if *found == 1 { "bit" } else { "bits" };
                write!(
                    f,
                    "pattern {pattern} ({name}): `inputs` has {found} {noun}, but the design has {expected} primary inputs other than the clock"
                )
            }
            PatternError::OutputCount {
                pattern,
                name,
                expected,
                found,
            } => {
                let noun = if *found == 1 { "bit" } else { "bits" };
                write!(
                    f,
                    "pattern {pattern} ({name}): `outputs` has {found} {noun}, but the design has {expected} primary outputs"
                )
            }
            PatternError::PushedOutCount {
                pattern,
                name,
                expected,
                found,
            } => {
                let noun = if *found == 1 { "bit" } else { "bits" };
                if *expected == 0 {
                    write!(
                        f,
                        "pattern {pattern} ({name}): `pushed_out` has {found} {noun}, but only launch on shift pushes a bit out of a chain"
                    )
                } else {
                    write!(
                        f,
                        "pattern {pattern} ({name}): `pushed_out` has {found} {noun}, but the design has {expected} chains"
                    )
                }
            }
            PatternError::NothingExpected { pattern, name } => write!(
                f,
                "pattern {pattern} ({name}): every expected response is a don't care, so the bench would compare nothing"
            ),
            PatternError::NoKeptShifts => f.write_str(
                "the parallel load keeps no shift cycle: every pattern keeps at least one, and M or more shifts it in full"
            ),
        }
    }
}

impl std::error::Error for PatternError {}

/// A self-checking testbench for a stitched design, with the patterns it
/// replays. Created by [`Testbench::new`] or [`Testbench::with_load`],
/// which check every pattern against the design, so the bench exists only
/// for a list that fits it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Testbench<'a> {
    stitched: &'a Stitched,
    patterns: Vec<Pattern>,
    module: String,
    prefix: String,
    load: Load,
}

impl<'a> Testbench<'a> {
    /// Checks that every pattern of `patterns` fits `stitched` and returns
    /// the bench that replays them in the order given, shifting each one
    /// in and out in full ([`Load::Serial`]).
    ///
    /// # Errors
    ///
    /// Returns the first problem found, in `patterns` from the first, and
    /// within a pattern: [`PatternError::NoPatterns`] for an empty list,
    /// then [`PatternError::ChainCount`] or [`PatternError::ChainLength`]
    /// for the `load` and then the `response`, then
    /// [`PatternError::PushedOutCount`], [`PatternError::InputCount`],
    /// [`PatternError::OutputCount`] and [`PatternError::NothingExpected`].
    pub fn new(stitched: &'a Stitched, patterns: Vec<Pattern>) -> Result<Self, PatternError> {
        Self::with_load(stitched, patterns, Load::Serial)
    }

    /// Checks that every pattern of `patterns` fits `stitched` and returns
    /// the bench that replays them in the order given, with `load` as the
    /// form of every pattern.
    ///
    /// # Errors
    ///
    /// Returns what [`new`](Self::new) returns, then
    /// [`PatternError::NoKeptShifts`] for a [`Load::Parallel`] that keeps
    /// no shift cycle.
    pub fn with_load(
        stitched: &'a Stitched,
        patterns: Vec<Pattern>,
        load: Load,
    ) -> Result<Self, PatternError> {
        if patterns.is_empty() {
            return Err(PatternError::NoPatterns);
        }
        let map = stitched.chain_map();
        let inputs = capture_inputs(stitched).len();
        let outputs = stitched.original_outputs().len();
        for (pattern, details) in patterns.iter().enumerate() {
            let name = details.name.as_str();
            check_vectors("load", &details.load, map, pattern, name)?;
            check_vectors("response", &details.response, map, pattern, name)?;
            check_pushed_out(details, map, pattern)?;
            if details.inputs.len() != inputs {
                return Err(PatternError::InputCount {
                    pattern,
                    name: name.to_owned(),
                    expected: inputs,
                    found: details.inputs.len(),
                });
            }
            if details.outputs.len() != outputs {
                return Err(PatternError::OutputCount {
                    pattern,
                    name: name.to_owned(),
                    expected: outputs,
                    found: details.outputs.len(),
                });
            }
            if expected_bits(details).all(|bit| bit.known().is_none()) {
                return Err(PatternError::NothingExpected {
                    pattern,
                    name: name.to_owned(),
                });
            }
        }
        if load == (Load::Parallel { kept_shifts: 0 }) {
            return Err(PatternError::NoKeptShifts);
        }
        Ok(Self {
            stitched,
            patterns,
            module: module_name(stitched),
            prefix: prefix(stitched),
            load,
        })
    }

    /// Returns the bench of a run that generated no test: it replays
    /// nothing and passes with 0 comparisons. [`new`](Self::new) refuses an
    /// empty list, so that a lost one is not taken for this.
    pub fn without_patterns(stitched: &'a Stitched) -> Self {
        Self {
            stitched,
            patterns: Vec::new(),
            module: module_name(stitched),
            prefix: prefix(stitched),
            load: Load::Serial,
        }
    }

    /// Returns the name of the module the bench declares, which is never
    /// the name of the design or of one of its ports.
    pub fn module(&self) -> &str {
        &self.module
    }

    /// Returns the patterns the bench replays, in order.
    pub fn patterns(&self) -> &[Pattern] {
        &self.patterns
    }

    /// Returns how the bench loads every pattern and reads its response
    /// back: what it was given, so the count of a [`Load::Parallel`] above
    /// the `shift_cycles` of the chain map is returned as it was given.
    pub fn load(&self) -> Load {
        self.load
    }

    /// Returns the bench as IEEE 1364 Verilog: one module that instantiates
    /// the stitched design by the name of its module, so the design is the
    /// only other file to compile with it. Under [`Load::Parallel`] the
    /// bench sets and reads the scan cells of its instance of the design
    /// by name, so the design must be the Verilog of [`Stitched::verilog`],
    /// where a scan cell is a `reg` named after its Q net.
    ///
    /// [`Stitched::verilog`]: crate::scan::Stitched::verilog
    pub fn verilog(&self) -> String {
        let stitched = self.stitched;
        let netlist = stitched.design().netlist();
        let inputs = stitched.original_inputs();
        let outputs = stitched.original_outputs();
        let name = |net: NetId| netlist.net_name(net);
        let is_output = |net: NetId| outputs.contains(&net);
        let wire = |net: NetId| self.port_net(name(net));
        let clocked = self.source(stitched, clock(stitched));
        let pulse = self.internal("pulse");
        let (scan_in, scan_out, scan_en) = (
            self.port_net(SCAN_IN),
            self.port_net(SCAN_OUT),
            self.port_net(SCAN_EN),
        );
        let chains = stitched.chain_map().num_chains();
        let last = chains - 1;
        let design = stitched.design().module();

        let mut out = String::new();
        line(
            &mut out,
            format_args!(
                "// Self-checking {}scan replay bench for `{design}`, written by dft-atpg.\n\
                 //\n\
                 // Compile with the design and replay:\n\
                 //   iverilog -o replay design.v {}.v\n\
                 //   vvp -N replay\n\
                 // With `vvp -N` the replay exits 1 where the bench stops on a mismatch and\n\
                 // 0 where it finishes. Delays count simulator time units: the design\n\
                 // declares no timescale, so neither does the bench. Patterns are numbered\n\
                 // from 0 in the order they were given.\n",
                if self.load == Load::Serial {
                    ""
                } else {
                    "parallel-load "
                },
                self.module
            ),
        );
        if let Load::Parallel { kept_shifts } = self.load {
            let shifts = stitched.chain_map().shift_cycles();
            line(
                &mut out,
                format_args!(
                    "// The bench sets and reads the scan cells through `{}.<net>`, so the design\n\
                     // must be the Verilog dft-atpg writes for it, where a scan cell is a `reg`\n\
                     // named after its Q net. A chain check shifts every chain in full first;\n\
                     // each pattern then keeps the last {} of {shifts} shift cycles of its load\n\
                     // and of its unload, and sets or reads the other cells directly.\n",
                    self.internal("dut"),
                    kept_shifts.min(shifts)
                ),
            );
        }
        if self.patterns.is_empty() {
            out.push_str(
                "// No test was generated: the bench replays 0 patterns and compares nothing.\n",
            );
        }
        line(&mut out, format_args!("module {};\n", self.module));
        for &net in inputs {
            if is_output(net) {
                line(&mut out, format_args!("  wire {};\n", wire(net)));
                line(&mut out, format_args!("  reg {};\n", self.drive(name(net))));
            } else {
                line(&mut out, format_args!("  reg {};\n", wire(net)));
            }
        }
        for &net in &outputs {
            if !inputs.contains(&net) {
                line(&mut out, format_args!("  wire {};\n", wire(net)));
            }
        }
        line(
            &mut out,
            format_args!(
                "  reg [{last}:0] {scan_in};\n  wire [{last}:0] {scan_out};\n  reg {scan_en};\n"
            ),
        );
        let inouts: Vec<NetId> = inputs
            .iter()
            .copied()
            .filter(|&net| is_output(net))
            .collect();
        if !inouts.is_empty() {
            out.push('\n');
            for net in inouts {
                line(
                    &mut out,
                    format_args!("  assign {} = {};\n", wire(net), self.drive(name(net))),
                );
            }
        }
        out.push('\n');

        line(
            &mut out,
            format_args!("  {design} {} (\n", self.internal("dut")),
        );
        for &net in inputs {
            line(
                &mut out,
                format_args!("    .{}({}),\n", name(net), wire(net)),
            );
        }
        for &net in &outputs {
            if !inputs.contains(&net) {
                line(
                    &mut out,
                    format_args!("    .{}({}),\n", name(net), wire(net)),
                );
            }
        }
        line(
            &mut out,
            format_args!(
                "    .{SCAN_IN}({scan_in}),\n    .{SCAN_OUT}({scan_out}),\n    .{SCAN_EN}({scan_en})\n  );\n\n"
            ),
        );
        line(
            &mut out,
            format_args!(
                "  task {pulse};\n    begin\n      #5;\n      {clocked} = 1'b1;\n      #5;\n      {clocked} = 1'b0;\n    end\n  endtask\n\n"
            ),
        );
        line(
            &mut out,
            format_args!(
                "  initial begin\n    {clocked} = 1'b0;\n    {scan_en} = 1'b1;\n    {scan_in} = {chains}'b{};\n\n",
                "0".repeat(chains)
            ),
        );
        let comparisons: usize = self
            .patterns
            .iter()
            .map(|pattern| {
                expected_bits(pattern)
                    .filter(|bit| bit.known().is_some())
                    .count()
            })
            .sum();
        let chain_check = (self.load != Load::Serial).then(|| {
            self.write_chain_check(&mut out, &pulse);
            // Two cycles per cell: the state shifted in and its complement.
            2 * stitched
                .chain_map()
                .chains()
                .iter()
                .map(|chain| chain.length())
                .sum::<usize>()
        });
        for (index, pattern) in self.patterns.iter().enumerate() {
            self.write_pattern(&mut out, index, pattern, &pulse);
        }
        let noun = if self.patterns.len() == 1 {
            "pattern"
        } else {
            "patterns"
        };
        let comparisons = comparisons + chain_check.unwrap_or(0);
        let measure = if comparisons == 1 {
            "comparison"
        } else {
            "comparisons"
        };
        let before = if chain_check.is_some() {
            "chain check and "
        } else {
            ""
        };
        line(
            &mut out,
            format_args!(
                "    $display(\"pass: {before}{} {noun}, {comparisons} {measure}\");\n    $finish;\n  end\nendmodule\n",
                self.patterns.len()
            ),
        );
        out
    }

    /// Appends the replay of `pattern`, which the bench knows as number
    /// `index`. `pulse` is the task that clocks the design.
    fn write_pattern(&self, out: &mut String, index: usize, pattern: &Pattern, pulse: &str) {
        let stitched = self.stitched;
        let shifts = stitched.chain_map().shift_cycles();
        let chains = stitched.chain_map().num_chains();
        let (scan_in, scan_en) = (self.port_net(SCAN_IN), self.port_net(SCAN_EN));
        let who = format!("pattern {index} ({})", quoted(&pattern.name));

        line(
            out,
            format_args!(
                "    // Pattern {index} ({}): load {}.\n",
                on_one_line(&pattern.name),
                described(stitched, &pattern.load)
            ),
        );

        // The capture inputs are driven from the start of the load, so a
        // synchronous reset is overridden by the shift and takes effect at
        // the capture edge alone.
        for (net, &bit) in capture_inputs(stitched).iter().zip(&pattern.inputs) {
            line(
                out,
                format_args!(
                    "    {} = 1'b{};\n",
                    self.source(stitched, *net),
                    u8::from(bit)
                ),
            );
        }
        line(out, format_args!("    {scan_en} = 1'b1;\n"));
        // Under a parallel load the first `shifts - kept` load edges give
        // way to a direct set, and so do the unload cycles after the first
        // `kept`: a count of `shifts` or more shifts in full.
        let kept = match self.load {
            Load::Serial => shifts,
            Load::Parallel { kept_shifts } => {
                let kept = kept_shifts.min(shifts);
                self.write_direct_set(out, pattern, kept);
                kept
            }
        };
        self.write_load(out, pattern, pulse, shifts - kept);
        self.write_capture(out, pattern, pulse, &who);
        self.write_direct_reads(out, pattern, &who, kept);
        line(
            out,
            format_args!(
                "    {scan_en} = 1'b1;\n    {scan_in} = {chains}'b{};\n",
                "0".repeat(chains)
            ),
        );
        for cycle in 0..kept {
            self.write_unload_cycle(out, pattern, &who, cycle, kept);
            if cycle + 1 < kept {
                line(out, format_args!("    {pulse};\n"));
            }
        }
        line(out, format_args!("    $display(\"{who}: pass\");\n\n"));
    }

    /// Appends the load edges of `pattern`, from edge `first`.
    fn write_load(&self, out: &mut String, pattern: &Pattern, pulse: &str, first: usize) {
        let stitched = self.stitched;
        let map = stitched.chain_map();
        let shifts = map.shift_cycles();
        let chains = map.num_chains();
        let scan_in = self.port_net(SCAN_IN);
        // The load of a launch-on-shift test has one edge more than the
        // chain map has shift cycles: its last edge is the launch, and the
        // one before the last leaves the chains in their frame-1 state.
        let on_shift = pattern.capture == Capture::LaunchOnShift;
        let edges = pattern.load_edges(shifts);
        for edge in first..edges {
            let launch = on_shift && edge + 1 == edges;
            let position = edges - 1 - edge;
            let mut takes = Vec::new();
            // The bits of the literal, from chain 0 up: a design may have
            // more chains than any host integer has bits.
            let mut bits = Vec::with_capacity(chains);
            for chain_index in 0..map.chains().len() {
                let bit = pattern.load_bit(chain_index, position);
                takes.push(match bit {
                    LoadBit::Loaded(_) => {
                        format!("chain {chain_index} takes position {position}")
                    }
                    LoadBit::PushedOut(_) => {
                        format!("chain {chain_index} takes the bit it pushes out")
                    }
                    LoadBit::Padding => format!("padding on chain {chain_index}"),
                });
                bits.push(bit.value());
            }
            line(
                out,
                format_args!(
                    "    // Load edge {edge} of {edges}{}: {}.\n",
                    if launch { ", the launch edge" } else { "" },
                    takes.join("; ")
                ),
            );
            let bits: String = bits
                .iter()
                .rev()
                .map(|&bit| if bit { '1' } else { '0' })
                .collect();
            line(out, format_args!("    {scan_in} = {chains}'b{bits};\n"));
            if launch {
                // The launch edge rises where an ordinary one would and
                // lasts two.
                let clocked = self.source(stitched, clock(stitched));
                line(
                    out,
                    format_args!(
                        "    #5;\n    {clocked} = 1'b1;\n    #2;\n    {clocked} = 1'b0;\n"
                    ),
                );
            } else {
                line(out, format_args!("    {pulse};\n"));
            }
        }
    }

    /// Appends the capture of `pattern`: the fall of `scan_en`, the
    /// comparisons of the primary outputs and the capture edge.
    fn write_capture(&self, out: &mut String, pattern: &Pattern, pulse: &str, who: &str) {
        let stitched = self.stitched;
        let scan_en = self.port_net(SCAN_EN);
        let clocked = self.source(stitched, clock(stitched));
        match pattern.capture {
            Capture::Single => {
                line(
                    out,
                    format_args!("    // Capture with scan disabled.\n    {scan_en} = 1'b0;\n"),
                );
                if !pattern.outputs.is_empty() {
                    out.push_str("    #5;\n");
                }
            }
            Capture::LaunchOnCapture => {
                line(
                    out,
                    format_args!(
                        "    // Launch with scan disabled.\n    {scan_en} = 1'b0;\n    #5;\n    {clocked} = 1'b1;\n    #2;\n    {clocked} = 1'b0;\n    // Frame 2, compared before the capture edge.\n    #1;\n"
                    ),
                );
            }
            Capture::LaunchOnShift => {
                line(
                    out,
                    format_args!(
                        "    // Capture with scan disabled. Frame 2, compared before the capture edge.\n    {scan_en} = 1'b0;\n    #1;\n"
                    ),
                );
            }
        }
        let outputs = stitched.original_outputs();
        for (net, &expected) in outputs.iter().zip(&pattern.outputs) {
            let port = stitched.design().netlist().net_name(*net);
            self.write_check(
                out,
                who,
                &format!("primary output `{port}'"),
                &self.port_net(port),
                expected,
            );
        }
        match pattern.capture {
            Capture::Single => line(out, format_args!("    {pulse};\n")),
            Capture::LaunchOnCapture | Capture::LaunchOnShift => {
                // At speed: this edge is 4 time units after the launch.
                line(
                    out,
                    format_args!(
                        "    #1;\n    {clocked} = 1'b1;\n    #5;\n    {clocked} = 1'b0;\n"
                    ),
                );
            }
        }
    }

    /// Appends the direct set of a parallel load that keeps `kept` shift
    /// cycles: the state of [`direct_set`], one line of assignments per
    /// chain.
    fn write_direct_set(&self, out: &mut String, pattern: &Pattern, kept: usize) {
        let stitched = self.stitched;
        let shifts = stitched.chain_map().shift_cycles();
        if kept == shifts {
            return;
        }
        let netlist = stitched.design().netlist();
        let dut = self.internal("dut");
        let set = direct_set(stitched, pattern, kept);
        line(
            out,
            format_args!(
                "    // Keep the last {kept} of {shifts} shift cycles: set {} directly first.\n",
                described(stitched, &set)
            ),
        );
        for (chain, bits) in stitched.chain_map().chains().iter().zip(&set) {
            let assignments = chain
                .flip_flops()
                .iter()
                .zip(bits)
                .map(|(&cell, &bit)| {
                    format!(
                        "{dut}.{} = 1'b{};",
                        netlist.net_name(netlist.scan_cell(cell).q),
                        u8::from(bit)
                    )
                })
                .collect::<Vec<_>>()
                .join(" ");
            line(out, format_args!("    {assignments}\n"));
        }
    }

    /// Appends the direct reads of a parallel load that keeps `kept` shift
    /// cycles: the response of the positions the kept unload cycles do not
    /// reach, each read from the cell that holds it after the capture.
    fn write_direct_reads(&self, out: &mut String, pattern: &Pattern, who: &str, kept: usize) {
        let stitched = self.stitched;
        let netlist = stitched.design().netlist();
        let dut = self.internal("dut");
        if stitched
            .chain_map()
            .chains()
            .iter()
            .any(|chain| chain.length() > kept)
        {
            line(
                out,
                format_args!(
                    "    // Read the positions the kept unload cycles do not reach directly.\n"
                ),
            );
        }
        for (chain_index, chain) in stitched.chain_map().chains().iter().enumerate() {
            // Cycle t shows position L - 1 - t, so the kept cycles show
            // positions L - 1 down to L - kept and leave the ones below.
            for position in (0..chain.length().saturating_sub(kept)).rev() {
                let cell = chain.flip_flops()[position];
                self.write_check(
                    out,
                    who,
                    &format!(
                        "scan cell `{}' after the capture",
                        stitched.design().flip_flop(cell).name()
                    ),
                    &format!("{dut}.{}", netlist.net_name(netlist.scan_cell(cell).q)),
                    pattern.response[chain_index][position],
                );
            }
        }
    }

    /// Appends the unload cycle `cycle` of the `cycles` the bench compares.
    fn write_unload_cycle(
        &self,
        out: &mut String,
        pattern: &Pattern,
        who: &str,
        cycle: usize,
        cycles: usize,
    ) {
        let stitched = self.stitched;
        let scan_out = self.port_net(SCAN_OUT);
        line(
            out,
            format_args!("    // Unload cycle {cycle} of {cycles}.\n"),
        );
        for (chain_index, chain) in stitched.chain_map().chains().iter().enumerate() {
            // Cycle t shows position L - 1 - t of a chain of length L.
            if let Some(position) = chain.length().checked_sub(cycle + 1) {
                self.write_check(
                    out,
                    who,
                    &format!(
                        "{SCAN_OUT}[{chain_index}] at unload cycle {cycle} ({})",
                        stitched
                            .design()
                            .flip_flop(chain.flip_flops()[position])
                            .name()
                    ),
                    &format!("{scan_out}[{chain_index}]"),
                    pattern.response[chain_index][position],
                );
            }
        }
    }

    /// Appends the chain check a parallel-load bench replays before its
    /// first pattern: every chain is shifted in full with
    /// [`chain_check_state`], whatever the patterns hold, shifted out
    /// while its complement shifts in, and that is shifted out in turn.
    /// A link of a chain stuck at 0 or at 1, from `scan_in` to
    /// `scan_out`, changes one of the two states on its way, so the check
    /// stops the bench before any pattern is loaded.
    fn write_chain_check(&self, out: &mut String, pulse: &str) {
        let map = self.stitched.chain_map();
        let cycles = map.shift_cycles();
        let chains = map.num_chains();
        let (scan_in, scan_en) = (self.port_net(SCAN_IN), self.port_net(SCAN_EN));
        let who = "chain check";
        // The bits on `scan_in` at an edge that carries position
        // `cycles - edge - 1`: the state, or its complement.
        let literal = |complement: bool, edge: usize| {
            let bits: String = map
                .chains()
                .iter()
                .rev()
                .map(|chain| {
                    let position = cycles - edge - 1;
                    if position < chain.length() && chain_check_state(position) != complement {
                        '1'
                    } else {
                        '0'
                    }
                })
                .collect();
            format!("{chains}'b{bits}")
        };
        out.push_str(concat!(
            "    // Chain check: 0 1 0 1 ... shifts up every chain and out again while\n",
            "    // 1 0 1 0 ... shifts in, then that shifts out. Whatever the patterns\n",
            "    // hold, a link stuck at 0 or at 1 changes one of the two and stops the\n",
            "    // bench here.\n"
        ));
        line(out, format_args!("    {scan_en} = 1'b1;\n"));
        for edge in 0..cycles {
            let takes: Vec<String> = map
                .chains()
                .iter()
                .enumerate()
                .map(
                    |(chain_index, chain)| match (cycles - edge - 1).cmp(&chain.length()) {
                        Ordering::Less => {
                            format!("chain {chain_index} takes position {}", cycles - edge - 1)
                        }
                        _ => format!("padding on chain {chain_index}"),
                    },
                )
                .collect();
            line(
                out,
                format_args!(
                    "    // Chain check load edge {edge} of {cycles}: {}.\n    {scan_in} = {};\n    {pulse};\n",
                    takes.join("; "),
                    literal(false, edge)
                ),
            );
        }
        for cycle in 0..cycles {
            line(
                out,
                format_args!(
                    "    // Chain check cycle {cycle} of {total}: {shows}; the complement shifts in.\n",
                    total = 2 * cycles,
                    shows = self.chain_check_shows(cycle)
                ),
            );
            self.write_chain_check_cycle(out, who, cycle, cycle, false);
            line(
                out,
                format_args!("    {scan_in} = {};\n    {pulse};\n", literal(true, cycle)),
            );
        }
        line(
            out,
            format_args!("    {scan_in} = {chains}'b{};\n", "0".repeat(chains)),
        );
        for cycle in 0..cycles {
            line(
                out,
                format_args!(
                    "    // Chain check cycle {at} of {total}: {shows}.\n",
                    at = cycles + cycle,
                    total = 2 * cycles,
                    shows = self.chain_check_shows(cycle)
                ),
            );
            self.write_chain_check_cycle(out, who, cycles + cycle, cycle, true);
            if cycle + 1 < cycles {
                line(out, format_args!("    {pulse};\n"));
            }
        }
        line(out, format_args!("    $display(\"{who}: pass\");\n\n"));
    }

    /// Returns what chain check cycle `cycle` of a chain check shows on
    /// `scan_out`, cycle by cycle over the chains.
    fn chain_check_shows(&self, cycle: usize) -> String {
        self.stitched
            .chain_map()
            .chains()
            .iter()
            .enumerate()
            .map(
                |(chain_index, chain)| match chain.length().checked_sub(cycle + 1) {
                    Some(position) => format!("chain {chain_index} shows position {position}"),
                    None => format!("nothing on chain {chain_index}"),
                },
            )
            .collect::<Vec<_>>()
            .join("; ")
    }

    /// Appends the comparisons of the chain check cycle `cycle` of one
    /// half, numbered `at` over both: the state, or its complement under
    /// `complement`, at the position the cycle shows.
    fn write_chain_check_cycle(
        &self,
        out: &mut String,
        who: &str,
        at: usize,
        cycle: usize,
        complement: bool,
    ) {
        let stitched = self.stitched;
        let scan_out = self.port_net(SCAN_OUT);
        for (chain_index, chain) in stitched.chain_map().chains().iter().enumerate() {
            if let Some(position) = chain.length().checked_sub(cycle + 1) {
                self.write_check(
                    out,
                    who,
                    &format!(
                        "{SCAN_OUT}[{chain_index}] at chain check cycle {at} ({})",
                        stitched
                            .design()
                            .flip_flop(chain.flip_flops()[position])
                            .name()
                    ),
                    &format!("{scan_out}[{chain_index}]"),
                    if chain_check_state(position) != complement {
                        Expect::One
                    } else {
                        Expect::Zero
                    },
                );
            }
        }
    }

    /// Appends the comparison of `expression` with `expected`, the response
    /// at `where_` of the pattern `who`, unless `expected` is a don't care.
    fn write_check(
        &self,
        out: &mut String,
        who: &str,
        where_: &str,
        expression: &str,
        expected: Expect,
    ) {
        let Some(bit) = expected.known() else {
            return;
        };
        line(
            out,
            format_args!(
                "    if ({expression} !== 1'b{bit}) begin\n      $display(\"mismatch: {who}: {where_} expected 1'b{bit}, got %b\", {expression});\n      $stop;\n    end\n",
                bit = u8::from(bit)
            ),
        );
    }

    /// Returns the name of the bench net connected to the port of the
    /// design that carries `net`.
    fn port_net(&self, port: &str) -> String {
        format!("{}{port}", self.prefix)
    }

    /// Returns the name of the bench register that drives the `inout` port
    /// `port` through its net.
    fn drive(&self, port: &str) -> String {
        self.fresh(&format!("{}{port}_drive", self.prefix))
    }

    /// Returns a name for something the bench declares for itself, such as
    /// its instance or its task.
    fn internal(&self, what: &str) -> String {
        self.fresh(&format!("{}{what}", self.prefix))
    }

    /// Returns the first of `base`, `base_1`, `base_2`, ... that is not the
    /// bench net of a port of the design.
    fn fresh(&self, base: &str) -> String {
        std::iter::once(base.to_owned())
            .chain((1..).map(|suffix| format!("{base}_{suffix}")))
            .find(|name| !self.is_net(name))
            .expect("the candidates never run out")
    }

    /// Returns the name of the bench value the design reads at `net` from
    /// outside: the register behind an `inout` port, or the net of an
    /// `input` port.
    fn source(&self, stitched: &Stitched, net: NetId) -> String {
        let port = stitched.design().netlist().net_name(net);
        if stitched.original_outputs().contains(&net) {
            self.drive(port)
        } else {
            self.port_net(port)
        }
    }

    /// Returns `true` if `name` is the bench net connected to a port of the
    /// design.
    fn is_net(&self, name: &str) -> bool {
        ports(self.stitched)
            .iter()
            .any(|port| self.port_net(port) == name)
    }
}

/// Returns the state a parallel load that keeps `kept` shift cycles sets
/// the chains to before its load edges: what the load of the serial bench
/// leaves in a chain before its edge `shifts - kept`, with 0 where that
/// bench still holds what it held before the load. The kept edges move
/// the bit of position `p` to `p + kept`, and under launch on shift the
/// launch edge, always a real edge, moves it once more; a cell therefore
/// takes the bit the serial load shifts in for the position that far
/// ahead: its loaded bit, the pushed-out bit of the chain where that
/// position is the one the chain does not have, and 0 beyond.
fn direct_set(stitched: &Stitched, pattern: &Pattern, kept: usize) -> Vec<Vec<bool>> {
    // The edges a full load has left after the kept ones move the state
    // set here: `kept`, and the launch edge under launch on shift.
    let remaining_edges = pattern.load_edges(kept);
    stitched
        .chain_map()
        .chains()
        .iter()
        .enumerate()
        .map(|(chain_index, chain)| {
            (0..chain.length())
                .map(|position| {
                    pattern
                        .load_bit(chain_index, position + remaining_edges)
                        .value()
                })
                .collect()
        })
        .collect()
}

/// The state the chain check of a parallel-load bench shifts up every
/// chain: position `p` holds 1 where `p` is odd. Every chain of two or
/// more cells holds both values, and the last cell of every chain differs
/// between the state and its complement.
const fn chain_check_state(position: usize) -> bool {
    position % 2 == 1
}

/// Returns `names = bits` for every chain, in the order of the chain map
/// and separated by commas: `f = 1`, or `c0 c1 r0 = 0 1 1, r1 r2 = 0 1`.
fn described(stitched: &Stitched, bits: &[Vec<bool>]) -> String {
    stitched
        .chain_map()
        .chains()
        .iter()
        .zip(bits)
        .map(|(chain, bits)| {
            let flip_flops = chain
                .flip_flops()
                .iter()
                .map(|&cell| stitched.design().flip_flop(cell).name())
                .collect::<Vec<_>>()
                .join(" ");
            let bits = bits
                .iter()
                .map(|bit| u8::from(*bit).to_string())
                .collect::<Vec<_>>()
                .join(" ");
            format!("{flip_flops} = {bits}")
        })
        .collect::<Vec<_>>()
        .join(", ")
}

/// Returns every bit expected of `pattern`, in the order the bench
/// compares them: its outputs, then its scan response, chain by chain and
/// position by position.
pub(super) fn expected_bits(pattern: &Pattern) -> impl Iterator<Item = Expect> + '_ {
    pattern
        .outputs
        .iter()
        .chain(pattern.response.iter().flatten())
        .copied()
}

/// Appends one formatted line to `out`, which cannot fail on a `String`.
fn line(out: &mut String, args: fmt::Arguments<'_>) {
    out.write_fmt(args)
        .expect("writing to a `String` cannot fail");
}

/// Returns `text` escaped to sit inside the string literal of a `$display`
/// format, where a percent sign starts a conversion.
fn quoted(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for character in text.chars() {
        match character {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '%' => out.push_str("%%"),
            '\n' => out.push_str("\\n"),
            '\t' => out.push_str("\\t"),
            control if control.is_control() => write!(out, "\\{:03o}", u32::from(character as u8))
                .expect("writing to a `String` cannot fail"),
            other => out.push(other),
        }
    }
    out
}

/// Returns `text` with every control character replaced by a space, so that
/// it stays on one line of a comment.
fn on_one_line(text: &str) -> String {
    text.split(char::is_control).collect::<Vec<_>>().join(" ")
}

/// Returns the net every flip-flop of the stitched design is clocked by.
///
/// # Panics
///
/// Panics if the design has no flip-flop, which the scan design-rule check
/// does not let a stitched design have.
pub(super) fn clock(stitched: &Stitched) -> NetId {
    stitched.design().flip_flop(ScanCellId(0)).clock().net
}

/// Returns the primary inputs other than the clock, in declaration order.
pub(super) fn capture_inputs(stitched: &Stitched) -> Vec<NetId> {
    let clock = clock(stitched);
    stitched
        .original_inputs()
        .iter()
        .copied()
        .filter(|&net| net != clock)
        .collect()
}

/// Returns the prefix of every identifier the bench declares: `tb_`, or
/// else the first of `tb1_`, `tb2_`, ... that neither the module nor a
/// port of the design begins with.
fn prefix(stitched: &Stitched) -> String {
    let ports = ports(stitched);
    let design = stitched.design().module();
    std::iter::once("tb_".to_owned())
        .chain((1..).map(|number| format!("tb{number}_")))
        .find(|candidate| {
            !design.starts_with(candidate.as_str())
                && ports
                    .iter()
                    .all(|port| !port.starts_with(candidate.as_str()))
        })
        .expect("the candidates never run out")
}

/// Returns the name of the module of the bench: `<module>_tb`, or else the
/// first of `<module>_tb_1`, `<module>_tb_2`, ... that is neither the
/// module nor a port of the design.
fn module_name(stitched: &Stitched) -> String {
    let ports = ports(stitched);
    let design = stitched.design().module();
    std::iter::once(format!("{design}_tb"))
        .chain((1..).map(|suffix| format!("{design}_tb_{suffix}")))
        .find(|candidate| candidate != design && !ports.contains(&candidate.as_str()))
        .expect("the candidates never run out")
}

/// Returns every port of the design by name: its primary inputs, its
/// primary outputs and the scan ports.
fn ports(stitched: &Stitched) -> Vec<&str> {
    let netlist = stitched.design().netlist();
    stitched
        .original_inputs()
        .iter()
        .chain(stitched.original_outputs().iter())
        .map(|&net| netlist.net_name(net))
        .chain([SCAN_IN, SCAN_OUT, SCAN_EN])
        .collect()
}

/// Checks that `vectors`, the `field` of the pattern `pattern` called
/// `name`, has one vector per chain, each as long as its chain.
pub(super) fn check_vectors<E>(
    field: &'static str,
    vectors: &[Vec<E>],
    map: &ChainMap,
    pattern: usize,
    name: &str,
) -> Result<(), PatternError> {
    if vectors.len() != map.num_chains() {
        return Err(PatternError::ChainCount {
            pattern,
            name: name.to_owned(),
            field,
            expected: map.num_chains(),
            found: vectors.len(),
        });
    }
    for (chain, (vector, described)) in vectors.iter().zip(map.chains()).enumerate() {
        if vector.len() != described.length() {
            return Err(PatternError::ChainLength {
                pattern,
                name: name.to_owned(),
                field,
                chain,
                expected: described.length(),
                found: vector.len(),
            });
        }
    }
    Ok(())
}

/// Checks that the `pushed_out` of `pattern`, numbered `index`, has one
/// bit per chain of `map` under launch on shift and none otherwise.
pub(super) fn check_pushed_out(
    pattern: &Pattern,
    map: &ChainMap,
    index: usize,
) -> Result<(), PatternError> {
    let expected = if pattern.capture == Capture::LaunchOnShift {
        map.num_chains()
    } else {
        0
    };
    if pattern.pushed_out.len() != expected {
        return Err(PatternError::PushedOutCount {
            pattern: index,
            name: pattern.name.to_owned(),
            expected,
            found: pattern.pushed_out.len(),
        });
    }
    Ok(())
}
