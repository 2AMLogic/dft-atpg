//! Parse one mapped structural module into the fault graph.
//!
//! This subset uses IEEE 1364-2005 clauses 3 (tokens, with integer
//! constants in 3.5.1 and escaped identifiers in 3.7.1), 4 (nets), 5
//! (concatenations in 5.1.14, bit-selects and part-selects in 5.2.1), 6
//! (continuous assignments) and 12 (modules and named port connections).
//! The gate names and pin functions follow the Yosys manual, *Internal cell
//! library*, combinational gate-level cells.
//!
//! # Declarations
//!
//! Use a non-ANSI header `module name(port, ...);` (an empty list is valid),
//! then `input`, `output` and `wire` declarations, assignments, instances,
//! and `endmodule`. A declaration takes an optional packed range
//! `[left:right]` followed by comma-separated names. Indices are unsigned
//! decimal integers fitting in a `u32`. Each port needs one direction and
//! can have one matching separate wire declaration, as emitted by Yosys.
//! Declare nets before using them. Primary endpoints follow header order,
//! expanding each range left to right.
//!
//! Names are case-sensitive. A simple identifier is as IEEE 1364 defines
//! it. An escaped name runs from a backslash to the next white space and
//! may hold any printable ASCII character other than a blank. Neither the
//! backslash nor the white space is part of the name, so `\x ` and `x` are
//! one net. Line and block comments are accepted. The source limit is
//! 16 MiB, with 256 bytes per name, 262,144 declared scalar net bits per
//! module and as many operands per concatenation.
//!
//! In the graph a scalar net keeps its name and bit `i` of a vector `v` is
//! called `v[i]`. An escaped scalar `\v[1] `, as Yosys writes after
//! `splitnets -ports`, is a net of its own and never bit 1 of a vector
//! `v`. A module that declares both is rejected, because the two would
//! share the name `v[1]`. Such names are not plain identifiers: the scan
//! design-rule check ([`crate::scan::Design::drc`]) refuses them, so they
//! do not reach the netlist and testbench writers, which print net names
//! unescaped.
//!
//! # Signals
//!
//! A signal is one of:
//!
//! - a declared net: a scalar, or every bit of a vector from its left
//!   index to its right;
//! - a bit-select `bus[3]`, or a part-select `bus[5:2]` whose two constant
//!   indices run the way the range was declared;
//! - a sized constant, where a value is read;
//! - a concatenation `{a, bus[1:0], 2'h1}` of the forms above, leftmost
//!   bit first. A concatenation holds no other concatenation.
//!
//! A constant is one token such as `1'h1`, `4'ha` or `32'd5`: a nonzero
//! decimal size, an apostrophe, the base `b`, `o`, `d` or `h` in either
//! case, and the digits, which may hold underscores. Digits that fill
//! fewer bits than the size are padded on the left with zeros. A value
//! with a 1 beyond its size is rejected, where IEEE 1364 would drop that
//! bit. So is a decimal value above 128 bits, a signed or unsized
//! constant, and any `x`, `z` or `?` digit. Each bit of a constant reads
//! one of two shared tie gates, one per value, on nets named `1'b0` and
//! `1'b1` whatever the spelling. A declared net with one of those names is
//! rejected in a module where that tie gate exists.
//!
//! # Assignments and cells
//!
//! `assign target = value;` adds one BUF per bit, in the order the target
//! is written. The target is a signal without constants. The two sides
//! must have the same width: nothing is extended or truncated.
//!
//! Use `CELL instance (.pin(signal), ...);` with each pin exactly once, in
//! any order. The cell type must differ from the enclosing module name.
//! Every pin takes a signal one bit wide, and an output pin one without
//! constants.
//!
//! | Cell | Escaped Yosys cell | Input pins in graph order | Output |
//! |---|---|---|---|
//! | BUF, NOT | `\$_BUF_`, `\$_NOT_` | A | Y |
//! | AND, NAND | `\$_AND_`, `\$_NAND_` | A, B | Y |
//! | OR, NOR | `\$_OR_`, `\$_NOR_` | A, B | Y |
//! | XOR, XNOR | `\$_XOR_`, `\$_XNOR_` | A, B | Y |
//! | MUX | `\$_MUX_` | A (select 0), B (select 1), S (select) | Y |
//! | TIE0, TIE1 | | | Y |
//! | DFT_SCAN (explicit cut) | | D (capture) | Q (state) |
//!
//! The `DFT_SCAN` marker identifies the two sides of an already cut state
//! element. Each such instance calls [`NetlistBuilder::add_scan_cell`] in
//! source order. Callers find Q in [`Netlist::pseudo_primary_inputs`] and
//! the pin reading D in [`Netlist::pseudo_primary_outputs`], at the same
//! index. Clocked instances require an explicit cut before import.
//!
//! Each bit takes one driver: an input port, an assignment, a cell output
//! or the Q of a scan cell. A second driver is rejected where it is
//! written. Operators, replications, implicit nets, parameters, attributes
//! and behavioral statements are outside the subset.
//!
//! An error about a signal gives the line and column of the first
//! character of the operand at fault: the net or constant inside a
//! concatenation, not the brace. A width mismatch points to the start of
//! the value assigned or of the pin connection.
//!
//! # Writing a netlist with Yosys
//!
//! Map the design to the cells above and write it without attributes and
//! without expressions:
//!
//! ```text
//! synth -flatten
//! abc -g AND,NAND,OR,NOR,XOR,XNOR,MUX
//! clean
//! write_verilog -noattr -noexpr mapped.v
//! ```
//!
//! `-noattr` leaves out the `(* ... *)` attributes and `-noexpr` writes
//! each gate as an instance rather than as an operator in an `assign`;
//! the subset reads neither. Vector ports and the scalar ports of
//! `splitnets -ports` are both read, so that pass is optional. Flip-flops
//! are not imported: replace each with a `DFT_SCAN` cut first.
//!
//! ```
//! use dft_atpg::fault::parse_verilog;
//!
//! let graph = parse_verilog(r"module toggle(y);
//!   output y; wire d;
//!   \$_NOT_ invert (.Y(d), .A(y));
//!   DFT_SCAN state (.D(d), .Q(y));
//! endmodule")?;
//! let state = graph.scan_cell(graph.scan_cells().next().unwrap());
//! assert_eq!(graph.net_name(state.q), "y");
//! assert_eq!(graph.net_name(graph.pin(state.d).net), "d");
//! # Ok::<(), dft_atpg::fault::VerilogError>(())
//! ```

mod lexer;

use super::{GateKind, NetId, Netlist, NetlistBuilder, NetlistError};
use lexer::{Constant, Tokens};
use std::collections::{HashMap, HashSet};
use std::fmt;

/// The first unsupported construct, invalid declaration or graph error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum VerilogError {
    /// Source position (one-based line and byte column) and reason for rejection.
    Syntax {
        line: usize,
        column: usize,
        message: String,
    },
    /// The completed graph failed connectivity or levelization checks.
    Netlist(NetlistError),
}

impl fmt::Display for VerilogError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Syntax {
                line,
                column,
                message,
            } => write!(f, "{line}:{column}: {message}"),
            Self::Netlist(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for VerilogError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Netlist(error) => Some(error),
            Self::Syntax { .. } => None,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Direction {
    Input,
    Output,
}

struct Declaration {
    range: Option<(u32, u32)>,
    bits: Vec<NetId>,
    direction: Option<Direction>,
    wire: bool,
}

/// Adjacent bits of one declared net, leftmost first.
#[derive(Clone, Copy)]
struct Slice<'a> {
    /// The byte offset of the name, for errors.
    at: usize,
    name: &'a str,
    /// How many places from the left end of the declaration the bits start.
    first: u32,
    width: u32,
}

/// One operand that is read: bits of a net or a constant.
///
/// Neither is expanded until a width check has passed, because a vector
/// repeated in a concatenation and the size of a constant can both name
/// far more bits than the source has bytes.
enum Source<'a> {
    Net(Slice<'a>),
    Constant {
        /// The byte offset of the constant, for errors.
        at: usize,
        value: Constant,
    },
}

impl Source<'_> {
    fn width(&self) -> u32 {
        match self {
            Self::Net(slice) => slice.width,
            Self::Constant { value, .. } => value.size,
        }
    }
}

/// The most scalar net bits a module may declare. No valid concatenation
/// has more operands: each holds a bit, an assignment drives each declared
/// bit at most once, and it reads as many bits as it drives.
const MAX_BITS: usize = 262_144;

/// Names the bit `place` places from the left end of a declaration.
fn bit_name(name: &str, range: Option<(u32, u32)>, place: u32) -> String {
    match range {
        None => name.to_owned(),
        Some((left, right)) if left < right => format!("{name}[{}]", left + place),
        Some((left, _)) => format!("{name}[{}]", left - place),
    }
}

struct Parser<'a> {
    tokens: Tokens<'a>,
    builder: NetlistBuilder,
    nets: HashMap<&'a str, Declaration>,
    instances: HashSet<&'a str>,
    num_bits: usize,
    /// How many nets the builder holds, which is the index of its next one.
    num_nets: usize,
    /// Every bit an input port, an assignment, a cell output or the Q of a
    /// scan cell drives.
    driven: HashSet<NetId>,
    constants: [Option<NetId>; 2],
}

/// Parse and validate the [documented mapped Verilog subset](self).
pub fn parse_verilog(source: &str) -> Result<Netlist, VerilogError> {
    if source.len() > 16 * 1024 * 1024 {
        return Err(VerilogError::Syntax {
            line: 1,
            column: 1,
            message: "module source exceeds 16 MiB".into(),
        });
    }
    Parser {
        tokens: Tokens::new(source)?,
        builder: NetlistBuilder::new(),
        nets: HashMap::new(),
        instances: HashSet::new(),
        num_bits: 0,
        num_nets: 0,
        driven: HashSet::new(),
        constants: [None; 2],
    }
    .module()
}

impl<'a> Parser<'a> {
    fn module(mut self) -> Result<Netlist, VerilogError> {
        self.tokens.expect("module")?;
        let module_name = self.tokens.name()?;
        self.tokens.expect("(")?;
        let mut ports = Vec::new();
        let mut header = HashSet::new();
        if self.tokens.current != ")" {
            loop {
                let name = self.tokens.name()?;
                if !header.insert(name) {
                    return Err(self.tokens.error(format!("repeated port `{name}`")));
                }
                ports.push(name);
                if !self.tokens.eat(",")? {
                    break;
                }
            }
        }
        self.tokens.expect(")")?;
        self.tokens.expect(";")?;
        while !self.tokens.eat("endmodule")? {
            match self.tokens.current {
                "input" | "output" | "wire" => self.declaration(&header)?,
                "assign" => self.assignment()?,
                "" => return Err(self.tokens.error("expected endmodule")),
                _ => self.instance(module_name)?,
            }
        }
        if !self.tokens.current.is_empty() {
            return Err(self.tokens.error("unexpected text after endmodule"));
        }
        for port in ports {
            let Some(Declaration {
                bits,
                direction: Some(direction),
                ..
            }) = self.nets.get(port)
            else {
                return Err(self
                    .tokens
                    .error(format!("port `{port}` has no direction declaration")));
            };
            for &bit in bits {
                match direction {
                    Direction::Input => self.builder.add_primary_input(bit),
                    Direction::Output => self.builder.add_primary_output(bit),
                }
            }
        }
        self.builder.build().map_err(VerilogError::Netlist)
    }

    fn declaration(&mut self, header: &HashSet<&str>) -> Result<(), VerilogError> {
        let keyword = self.tokens.current;
        self.tokens.advance()?;
        let direction = match keyword {
            "input" => Some(Direction::Input),
            "output" => Some(Direction::Output),
            _ => None,
        };
        let range = if self.tokens.eat("[")? {
            let left = self.tokens.index()?;
            self.tokens.expect(":")?;
            let right = self.tokens.index()?;
            self.tokens.expect("]")?;
            Some((left, right))
        } else {
            None
        };
        loop {
            let at = self.tokens.offset();
            let name = self.tokens.name()?;
            if direction.is_some() && !header.contains(name) {
                return Err(self
                    .tokens
                    .error(format!("port `{name}` missing from module header")));
            }
            if self.instances.contains(name) {
                return Err(self
                    .tokens
                    .error(format!("instance already named `{name}`")));
            }
            if let Some(decl) = self.nets.get_mut(name) {
                if decl.range != range
                    || (direction.is_some() && decl.direction.is_some())
                    || (direction.is_none() && decl.wire)
                {
                    return Err(self
                        .tokens
                        .error(format!("conflicting declaration of `{name}`")));
                }
                decl.direction = decl.direction.or(direction);
                decl.wire |= direction.is_none();
            } else {
                let bits = self.declare_bits(name, range, at)?;
                self.nets.insert(
                    name,
                    Declaration {
                        range,
                        bits,
                        direction,
                        wire: direction.is_none(),
                    },
                );
            }
            if direction == Some(Direction::Input) {
                let bits = &self.nets[name].bits;
                if let Some(place) = bits.iter().position(|&bit| !self.driven.insert(bit)) {
                    let bit = bit_name(name, range, place as u32);
                    return Err(self
                        .tokens
                        .error_at(at, format!("`{bit}` already has a driver")));
                }
            }
            if !self.tokens.eat(",")? {
                break;
            }
        }
        self.tokens.expect(";")
    }

    /// Creates the graph net called `name`, or returns `None` if a net
    /// already has that name.
    fn new_net(&mut self, name: &str) -> Option<NetId> {
        // The builder numbers nets in order of first mention, so one it
        // already holds comes back with an earlier index.
        let net = self.builder.net(name);
        (net.index() == self.num_nets).then(|| {
            self.num_nets += 1;
            net
        })
    }

    /// Creates the nets of the declaration of `name`, which begins at byte
    /// `at`, leftmost bit first.
    fn declare_bits(
        &mut self,
        name: &str,
        range: Option<(u32, u32)>,
        at: usize,
    ) -> Result<Vec<NetId>, VerilogError> {
        let span = range.map_or(0, |(l, r)| l.abs_diff(r));
        if u64::from(span) + 1 + self.num_bits as u64 > MAX_BITS as u64 {
            return Err(self
                .tokens
                .error(format!("module exceeds {MAX_BITS} declared net bits")));
        }
        self.num_bits += span as usize + 1;
        let mut bits = Vec::with_capacity(span as usize + 1);
        for place in 0..=span {
            let bit = bit_name(name, range, place);
            let Some(net) = self.new_net(&bit) else {
                return Err(self
                    .tokens
                    .error_at(at, format!("net name `{bit}` is already in use")));
            };
            bits.push(net);
        }
        Ok(bits)
    }

    /// Parses a declared net, a bit-select or a part-select.
    fn slice(&mut self) -> Result<Slice<'a>, VerilogError> {
        let at = self.tokens.offset();
        let name = self.tokens.name()?;
        let Some(decl) = self.nets.get(name) else {
            return Err(self.tokens.error_at(at, format!("undeclared net `{name}`")));
        };
        let Some((left, right)) = decl.range else {
            if self.tokens.current == "[" {
                return Err(self
                    .tokens
                    .error_at(at, format!("bit select on scalar `{name}`")));
            }
            return Ok(Slice {
                at,
                name,
                first: 0,
                width: 1,
            });
        };
        let (mut high, mut low) = (left, right);
        if self.tokens.eat("[")? {
            high = self.tokens.index()?;
            low = if self.tokens.eat(":")? {
                self.tokens.index()?
            } else {
                high
            };
            self.tokens.expect("]")?;
        }
        for index in [high, low] {
            if !(left.min(right)..=left.max(right)).contains(&index) {
                return Err(self
                    .tokens
                    .error_at(at, format!("bit {index} outside `{name}[{left}:{right}]`")));
            }
        }
        // 5.2.1: the first index of a part-select addresses the more
        // significant bit, which is the one nearer the left of the range.
        if left.abs_diff(low) < left.abs_diff(high) {
            return Err(self.tokens.error_at(
                at,
                format!("part select `[{high}:{low}]` runs against `{name}[{left}:{right}]`"),
            ));
        }
        Ok(Slice {
            at,
            name,
            first: left.abs_diff(high),
            width: high.abs_diff(low) + 1,
        })
    }

    /// Parses an operand that is read: a constant or a [`slice`](Self::slice).
    fn source(&mut self) -> Result<Source<'a>, VerilogError> {
        let numeric = |first: char| first.is_ascii_digit() || first == '\'';
        if self.tokens.current.starts_with(numeric) {
            let at = self.tokens.offset();
            let value = self.tokens.constant()?;
            Ok(Source::Constant { at, value })
        } else {
            self.slice().map(Source::Net)
        }
    }

    /// Parses one operand, or the operands of one concatenation.
    fn operands<T>(
        &mut self,
        operand: fn(&mut Self) -> Result<T, VerilogError>,
    ) -> Result<Vec<T>, VerilogError> {
        if !self.tokens.eat("{")? {
            return Ok(vec![operand(self)?]);
        }
        let mut operands = vec![operand(self)?];
        while self.tokens.eat(",")? {
            if operands.len() == MAX_BITS {
                return Err(self
                    .tokens
                    .error(format!("concatenation exceeds {MAX_BITS} operands")));
            }
            operands.push(operand(self)?);
        }
        self.tokens.expect("}")?;
        Ok(operands)
    }

    /// Records a driver of the bit `place` places into `slice` and returns
    /// the bit.
    fn drive(&mut self, slice: Slice<'a>, place: u32) -> Result<NetId, VerilogError> {
        let decl = &self.nets[slice.name];
        let net = decl.bits[(slice.first + place) as usize];
        if !self.driven.insert(net) {
            let bit = bit_name(slice.name, decl.range, slice.first + place);
            return Err(self
                .tokens
                .error_at(slice.at, format!("`{bit}` already has a driver")));
        }
        Ok(net)
    }

    /// Returns the net carrying the bit `place` places into `source`: a
    /// declared bit, or the shared tie gate of a constant bit.
    fn read(&mut self, source: &Source<'a>, place: u32) -> Result<NetId, VerilogError> {
        let (at, value) = match source {
            Source::Net(slice) => {
                return Ok(self.nets[slice.name].bits[(slice.first + place) as usize]);
            }
            Source::Constant { at, value } => (*at, value),
        };
        let one = value.bit(value.size - 1 - place);
        if let Some(net) = self.constants[usize::from(one)] {
            return Ok(net);
        }
        let (name, kind) = if one {
            ("1'b1", GateKind::Tie1)
        } else {
            ("1'b0", GateKind::Tie0)
        };
        let Some(net) = self.new_net(name) else {
            return Err(self.tokens.error_at(
                at,
                format!(
                    "constant {} needs the net name `{name}`, which is already in use",
                    u8::from(one)
                ),
            ));
        };
        self.builder.add_gate(kind, net, &[]);
        self.constants[usize::from(one)] = Some(net);
        Ok(net)
    }

    fn assignment(&mut self) -> Result<(), VerilogError> {
        self.tokens.expect("assign")?;
        let targets = self.operands(Self::slice)?;
        self.tokens.expect("=")?;
        let at = self.tokens.offset();
        let sources = self.operands(Self::source)?;
        self.tokens.expect(";")?;
        let wide: u64 = targets.iter().map(|slice| u64::from(slice.width)).sum();
        let read: u64 = sources.iter().map(|source| u64::from(source.width())).sum();
        if wide != read {
            return Err(self.tokens.error_at(
                at,
                format!("width mismatch: {wide}-bit left-hand side, {read}-bit right-hand side"),
            ));
        }
        // Every pass drives a bit no statement drove before, so the walk
        // ends within the declared bits however wide the two sides are.
        let outputs = targets
            .iter()
            .flat_map(|&slice| (0..slice.width).map(move |place| (slice, place)));
        let inputs = sources
            .iter()
            .flat_map(|source| (0..source.width()).map(move |place| (source, place)));
        for ((target, to), (source, from)) in outputs.zip(inputs) {
            let output = self.drive(target, to)?;
            let input = self.read(source, from)?;
            self.builder.add_gate(GateKind::Buf, output, &[input]);
        }
        Ok(())
    }

    /// Checks that the connection of `pin`, which begins at byte `at` and
    /// holds `width` bits, is one bit wide. Every operand has at least one
    /// bit, so such a connection is a single operand.
    fn one_bit(&self, pin: &str, at: usize, width: u64) -> Result<(), VerilogError> {
        if width == 1 {
            return Ok(());
        }
        Err(self.tokens.error_at(
            at,
            format!("pin `{pin}` needs a 1-bit connection, found {width} bits"),
        ))
    }

    fn instance(&mut self, module_name: &str) -> Result<(), VerilogError> {
        let cell_name = self.tokens.peek_name()?;
        if cell_name == module_name {
            return Err(self
                .tokens
                .error(format!("module `{module_name}` cannot instantiate itself")));
        }
        let cell = Cell::named(cell_name)
            .ok_or_else(|| self.tokens.error(format!("unsupported cell `{cell_name}`")))?;
        self.tokens.advance()?;
        let name = self.tokens.name()?;
        if self.nets.contains_key(name) || !self.instances.insert(name) {
            return Err(self
                .tokens
                .error(format!("instance name `{name}` already in use")));
        }
        self.tokens.expect("(")?;
        let (input_pins, output_pin) = cell.pins();
        let mut inputs = vec![None; input_pins.len()];
        let mut output = None;
        if self.tokens.current != ")" {
            loop {
                self.tokens.expect(".")?;
                let pin = self.tokens.name()?;
                self.tokens.expect("(")?;
                let at = self.tokens.offset();
                let repeated = if pin == output_pin {
                    let targets = self.operands(Self::slice)?;
                    let width = targets.iter().map(|slice| u64::from(slice.width)).sum();
                    self.one_bit(pin, at, width)?;
                    output.replace(targets[0]).is_some()
                } else {
                    let pos = input_pins.iter().position(|&p| p == pin).ok_or_else(|| {
                        self.tokens
                            .error(format!("unknown pin `{pin}` on `{cell_name}`"))
                    })?;
                    let sources = self.operands(Self::source)?;
                    let width = sources.iter().map(|source| u64::from(source.width())).sum();
                    self.one_bit(pin, at, width)?;
                    inputs[pos].replace(self.read(&sources[0], 0)?).is_some()
                };
                if repeated {
                    return Err(self
                        .tokens
                        .error(format!("repeated pin `{pin}` on `{name}`")));
                }
                self.tokens.expect(")")?;
                if !self.tokens.eat(",")? {
                    break;
                }
            }
        }
        self.tokens.expect(")")?;
        self.tokens.expect(";")?;
        let missing = |pin: &str| {
            self.tokens
                .error(format!("missing pin `{pin}` on `{name}`"))
        };
        let output = output.ok_or_else(|| missing(output_pin))?;
        let inputs: Vec<_> = inputs
            .into_iter()
            .zip(input_pins)
            .map(|(net, pin)| net.ok_or_else(|| missing(pin)))
            .collect::<Result<_, _>>()?;
        let output = self.drive(output, 0)?;
        match cell {
            Cell::Gate(kind) => {
                self.builder.add_gate(kind, output, &inputs);
            }
            Cell::Scan => {
                self.builder.add_scan_cell(output, inputs[0]);
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
enum Cell {
    Gate(GateKind),
    Scan,
}

impl Cell {
    fn named(name: &str) -> Option<Self> {
        if name == "DFT_SCAN" {
            return Some(Self::Scan);
        }
        let yosys = name.strip_prefix("$_").and_then(|s| s.strip_suffix('_'));
        let kind = GateKind::ALL
            .into_iter()
            .find(|kind| kind.name() == yosys.unwrap_or(name))?;
        if yosys.is_some() && matches!(kind, GateKind::Tie0 | GateKind::Tie1) {
            return None;
        }
        Some(Self::Gate(kind))
    }

    fn pins(self) -> (&'static [&'static str], &'static str) {
        const MUX: [&str; 3] = {
            let mut pins = [""; 3];
            pins[GateKind::MUX_DATA0] = "A";
            pins[GateKind::MUX_DATA1] = "B";
            pins[GateKind::MUX_SELECT] = "S";
            pins
        };
        match self {
            Self::Scan => (&["D"], "Q"),
            Self::Gate(GateKind::Tie0 | GateKind::Tie1) => (&[], "Y"),
            Self::Gate(GateKind::Buf | GateKind::Not) => (&["A"], "Y"),
            Self::Gate(GateKind::Mux) => (&MUX, "Y"),
            Self::Gate(
                GateKind::And
                | GateKind::Nand
                | GateKind::Or
                | GateKind::Nor
                | GateKind::Xor
                | GateKind::Xnor,
            ) => (&["A", "B"], "Y"),
        }
    }
}
