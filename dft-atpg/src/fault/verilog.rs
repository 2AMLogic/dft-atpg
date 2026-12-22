//! Parse one mapped structural module into the fault graph.
//!
//! This subset uses IEEE 1364-2005 clauses 3 (tokens), 4 (nets), 6
//! (continuous assignments) and 12 (modules and named port connections).
//! The gate names and pin functions follow the Yosys manual, *Internal cell
//! library*, combinational gate-level cells.
//!
//! # Declarations and connections
//!
//! Use a non-ANSI header `module name(port, ...);` (an empty list is valid),
//! then `input`, `output` and `wire` declarations, instances, and `endmodule`.
//! A declaration takes an optional packed range `[left:right]` followed by
//! comma-separated names. Indices are unsigned decimal integers fitting in a
//! `u32`. Each port needs one direction and can have one matching separate
//! wire declaration, as emitted by Yosys. Declare nets before using them.
//! Primary endpoints follow header order, expanding each range left to right.
//!
//! Names are case-sensitive IEEE simple identifiers. A whitespace-terminated
//! escaped name may contain ASCII letters, digits, underscores and dollar
//! signs. Line and block comments are accepted. The source limit is 16 MiB,
//! with 256 bytes per name and 262,144 declared scalar net bits per module.
//!
//! Use `CELL instance (.pin(signal), ...);` with each pin exactly once, in
//! any order. The cell type must differ from the enclosing module name.
//! A signal is a declared scalar or a single bit such as `bus[3]`.
//! Inputs also accept `1'b0` and `1'b1`, each backed by one shared tie gate
//! whose net is named after the literal. A scalar `assign lhs = rhs;` adds a
//! BUF, including when its input is a literal. Operators, whole vectors,
//! concatenations, implicit nets, parameters, attributes and behavioral
//! statements are outside the subset.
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
use lexer::Tokens;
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

struct Parser<'a> {
    tokens: Tokens<'a>,
    builder: NetlistBuilder,
    nets: HashMap<&'a str, Declaration>,
    instances: HashSet<&'a str>,
    num_bits: usize,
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
                let bits = self.declare_bits(name, range)?;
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
            if !self.tokens.eat(",")? {
                break;
            }
        }
        self.tokens.expect(";")
    }

    fn declare_bits(
        &mut self,
        name: &str,
        range: Option<(u32, u32)>,
    ) -> Result<Vec<NetId>, VerilogError> {
        let span = range.map_or(0, |(l, r)| l.abs_diff(r));
        if u64::from(span) + 1 + self.num_bits as u64 > 262_144 {
            return Err(self.tokens.error("module exceeds 262144 declared net bits"));
        }
        self.num_bits += span as usize + 1;
        let Some((left, right)) = range else {
            return Ok(vec![self.builder.net(name)]);
        };
        Ok((0..=span)
            .map(|offset| {
                let index = if left < right {
                    left + offset
                } else {
                    left - offset
                };
                self.builder.net(&format!("{name}[{index}]"))
            })
            .collect())
    }

    fn net(&mut self) -> Result<NetId, VerilogError> {
        let name = self.tokens.name()?;
        let Some(decl) = self.nets.get(name) else {
            return Err(self.tokens.error(format!("undeclared net `{name}`")));
        };
        if let Some((left, right)) = decl.range {
            if !self.tokens.eat("[")? {
                return Err(self
                    .tokens
                    .error(format!("vector `{name}` requires a bit select")));
            }
            let index = self.tokens.index()?;
            self.tokens.expect("]")?;
            if !(left.min(right)..=left.max(right)).contains(&index) {
                return Err(self
                    .tokens
                    .error(format!("bit {index} outside `{name}[{left}:{right}]`")));
            }
            Ok(decl.bits[left.abs_diff(index) as usize])
        } else if self.tokens.current == "[" {
            Err(self.tokens.error(format!("bit select on scalar `{name}`")))
        } else {
            Ok(decl.bits[0])
        }
    }

    fn input(&mut self) -> Result<NetId, VerilogError> {
        let literal = self.tokens.current;
        let (slot, kind) = match literal {
            "1'b0" => (0, GateKind::Tie0),
            "1'b1" => (1, GateKind::Tie1),
            _ => return self.net(),
        };
        self.tokens.advance()?;
        Ok(*self.constants[slot].get_or_insert_with(|| {
            let net = self.builder.net(literal);
            self.builder.add_gate(kind, net, &[]);
            net
        }))
    }

    fn assignment(&mut self) -> Result<(), VerilogError> {
        self.tokens.expect("assign")?;
        let output = self.net()?;
        self.tokens.expect("=")?;
        let input = self.input()?;
        self.tokens.expect(";")?;
        self.builder.add_gate(GateKind::Buf, output, &[input]);
        Ok(())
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
                let previous = if pin == output_pin {
                    output.replace(self.net()?)
                } else {
                    let pos = input_pins.iter().position(|&p| p == pin).ok_or_else(|| {
                        self.tokens
                            .error(format!("unknown pin `{pin}` on `{cell_name}`"))
                    })?;
                    inputs[pos].replace(self.input()?)
                };
                if previous.is_some() {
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
