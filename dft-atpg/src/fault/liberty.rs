//! A Liberty library read for the logic of its cells.
//!
//! The file syntax is the published one (Liberty User Guide and Liberty
//! Reference Manual, file-syntax chapter): comments, `\` line
//! continuations, `"..."` strings, and the three statement forms, a
//! group, a simple attribute and a complex attribute. The text is parsed
//! by [`chronos::liberty::parse`], a pinned dependency
//! (2AMLogic/chronos at the revision in `Cargo.toml`, MIT), into a
//! lossless tree; this module reads that tree. The `function` of an
//! output pin is parsed by [`chronos::liberty::Expr::parse`], the grammar
//! of the manual's `function` attribute: the constants `0` and `1`, the
//! inversions `!` and `'`, the AND operators `&`, `*` and white space, the
//! OR operators `|` and `+`, `^`, parentheses, and a pin name in escaped
//! quotes. Written for this crate; no other tool's source was read.
//!
//! [`Library::parse`] checks the syntax of the file and nothing else.
//! Every cell of a well-formed library loads, whatever it holds. A cell
//! is examined when a netlist instantiates it
//! ([`Cell::refusal`](Cell::refusal), then [`Cell::logic`](Cell::logic)):
//! one with a sequential group, a three-state output, a bus or a bundle,
//! or an output without a function is refused then, by name and with the
//! reason, and the ordinary combinational cells beside it are accepted.
//!
//! ```
//! use dft_atpg::fault::liberty::Library;
//!
//! let library = Library::parse(r#"
//!   library (demo) {
//!     cell (inv) {
//!       pin (A) { direction : input; }
//!       pin (Y) { direction : output; function : "A'"; }
//!     }
//!     cell (dlxtp) {
//!       ff (IQ, IQN) { clocked_on : "G"; next_state : "D"; }
//!       pin (D) { direction : input; }
//!       pin (G) { direction : input; clock : true; }
//!       pin (Q) { direction : output; function : "IQ"; }
//!     }
//!   }
//! "#)?;
//!
//! use dft_atpg::fault::liberty::Expr;
//!
//! let inv = library.cell("inv").unwrap();
//! assert_eq!(inv.refusal(), None);
//! let logic = inv.logic()?;
//! assert_eq!(logic.inputs[0].pin, "A");
//! assert_eq!(logic.outputs[0].pin, "Y");
//! // Y = NOT A.
//! assert!(!logic.outputs[0].function.eval(&|name| (name == "A").then_some(true)));
//!
//! // The latch loads with the library; it is refused when instantiated.
//! assert!(library.cell("dlxtp").unwrap().refusal().unwrap().contains("`ff`"));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::collections::HashMap;
use std::fmt;

use chronos::liberty::{self, Group, Item};

use super::verilog::parse_verilog_with_library;
use super::{Netlist, VerilogError};

pub use chronos::liberty::Expr;

/// The direction of a pin as the library states it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// `direction : input`.
    Input,
    /// `direction : output`.
    Output,
}

impl Direction {
    /// Returns `direction` as written in the file.
    pub const fn name(self) -> &'static str {
        match self {
            Direction::Input => "input",
            Direction::Output => "output",
        }
    }
}

impl fmt::Display for Direction {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// A pin of a [`Cell`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pin {
    name: String,
    direction: Direction,
    /// The text of the `function` attribute, as written.
    function: Option<String>,
}

impl Pin {
    /// The name in `pin ( name )`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The direction the pin states.
    pub fn direction(&self) -> Direction {
        self.direction
    }

    /// The text of the pin's `function` attribute, without the quotes of
    /// the string, or `None` when it states none.
    pub fn function(&self) -> Option<&str> {
        self.function.as_deref()
    }

    fn is_output(&self) -> bool {
        self.direction == Direction::Output
    }
}

/// An input pin of a cell's [`Logic`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Input {
    /// The position of the pin among [`Cell::pins`](Cell::pins).
    pub position: usize,
    /// The name of the pin.
    pub pin: String,
}

/// An output pin of a cell's [`Logic`] with its function.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Output {
    /// The position of the pin among [`Cell::pins`](Cell::pins).
    pub position: usize,
    /// The name of the pin.
    pub pin: String,
    /// The pin's `function`, parsed.
    pub function: Expr,
}

/// The combinational logic of one cell: what an instance of it is
/// expanded into.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Logic {
    /// The input pins, in file order.
    pub inputs: Vec<Input>,
    /// The output pins, in file order, each with its function.
    pub outputs: Vec<Output>,
}

/// Why a cell cannot be expanded, in terms of the cell.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CellError {
    /// The name of the cell.
    pub cell: String,
    /// What is wrong with it.
    pub message: String,
}

impl fmt::Display for CellError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "cell `{}` {}", self.cell, self.message)
    }
}

impl std::error::Error for CellError {}

/// The sequential groups and attributes the reader does not model.
const REFUSED_GROUPS: [&str; 5] = ["ff", "ff_bank", "latch", "latch_bank", "statetable"];

/// The groups whose pins are not scalars.
const BUS_GROUPS: [&str; 2] = ["bus", "bundle"];

/// A `cell` group of a Liberty library.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Cell {
    name: String,
    pins: Vec<Pin>,
    /// Why the reader refuses the cell, as [`CellError::message`] words
    /// it, when it does.
    refusal: Option<String>,
}

impl Cell {
    /// The name in `cell ( name )`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The `pin` groups of the cell, in file order.
    pub fn pins(&self) -> &[Pin] {
        &self.pins
    }

    /// Why the reader refuses to expand the cell: it has a sequential
    /// group (`ff`, `ff_bank`, `latch`, `latch_bank` or `statetable`), a
    /// `bus` or `bundle` group, a three-state pin, a pin that is neither
    /// an input nor an output, an output without a `function`, a pin
    /// declared twice or a `pin` group with several names, or the
    /// library defines its name more than once. `None` for a cell that
    /// can be expanded.
    pub fn refusal(&self) -> Option<&str> {
        self.refusal.as_deref()
    }

    /// Returns the logic of the cell: its inputs, and its outputs with
    /// their functions, every name of which is an input pin.
    ///
    /// # Errors
    ///
    /// Returns a [`CellError`] naming the cell when a function is not an
    /// expression of the `function` grammar, with the position inside the
    /// function, or when one names something that is not an input pin of
    /// the cell, a bus member included.
    pub fn logic(&self) -> Result<Logic, CellError> {
        let error = |message: String| CellError {
            cell: self.name.clone(),
            message,
        };
        let inputs: Vec<_> = self
            .pins
            .iter()
            .enumerate()
            .filter(|(_, pin)| pin.direction == Direction::Input)
            .map(|(position, pin)| Input {
                position,
                pin: pin.name.clone(),
            })
            .collect();
        let mut outputs = Vec::new();
        for (position, pin) in self.pins.iter().enumerate() {
            if pin.direction != Direction::Output {
                continue;
            }
            let function = pin.function.as_deref().unwrap_or_default();
            let parsed = Expr::parse(function).map_err(|error_at| {
                error(format!(
                    "output `{}` has a function that is not an expression: {}:{}: {}",
                    pin.name, error_at.span.start.line, error_at.span.start.col, error_at.message
                ))
            })?;
            if let Some(name) = unknown_name(&parsed, &inputs) {
                return Err(error(format!(
                    "output `{}` has a function that names `{name}`, which is not an input pin",
                    pin.name
                )));
            }
            outputs.push(Output {
                position,
                pin: pin.name.clone(),
                function: parsed,
            });
        }
        Ok(Logic { inputs, outputs })
    }
}

/// The first name `expr` uses that is not among `inputs`, or `None`.
fn unknown_name<'a>(expr: &'a Expr, inputs: &[Input]) -> Option<&'a str> {
    let known = |name: &str| inputs.iter().any(|input| input.pin == name);
    match expr {
        Expr::Const(_) => None,
        Expr::Var(name) if known(name) => None,
        Expr::Var(name) => Some(name),
        Expr::Not(inner) => unknown_name(inner, inputs),
        Expr::And(terms) | Expr::Or(terms) | Expr::Xor(terms) => {
            terms.iter().find_map(|term| unknown_name(term, inputs))
        }
    }
}

/// A Liberty library: the cells of the first `library` group of a
/// Liberty file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Library {
    cells: Vec<Cell>,
    /// The position of the first cell of each name.
    index: HashMap<String, usize>,
}

impl Library {
    /// Reads the cells of a Liberty file.
    ///
    /// # Errors
    ///
    /// Returns a [`LibraryError::Syntax`] at the position of the token at
    /// fault when the text is not well-formed Liberty: an unterminated
    /// string, comment or group, a missing `;`, a stray `}`, an empty
    /// file, or nesting deeper than the parser allows, and a
    /// [`LibraryError::NoLibrary`] for a file without a `library` group.
    /// The cells come from the first `library` group.
    pub fn parse(source: &str) -> Result<Self, LibraryError> {
        let file = liberty::parse(source).map_err(LibraryError::from)?;
        let mut library = Self {
            cells: Vec::new(),
            index: HashMap::new(),
        };
        let group = file
            .items
            .iter()
            .filter_map(|item| match item {
                Item::Group(group) if group.name == "library" => Some(group),
                _ => None,
            })
            .next()
            .ok_or(LibraryError::NoLibrary {
                line: file.span.start.line,
                column: file.span.start.col,
            })?;
        for item in &group.items {
            let Item::Group(cell) = item else {
                continue;
            };
            if cell.name != "cell" {
                continue;
            }
            let cell = Cell::read(cell);
            match library.index.get(&cell.name) {
                Some(&first) => library.cells[first].refuse("is defined more than once"),
                None => {
                    library.index.insert(cell.name.clone(), library.cells.len());
                    library.cells.push(cell);
                }
            }
        }
        Ok(library)
    }

    /// Returns the cell called `name`, if the library defines it.
    pub fn cell(&self, name: &str) -> Option<&Cell> {
        self.index.get(name).map(|&index| &self.cells[index])
    }

    /// Returns every cell, in file order, once per name.
    pub fn cells(&self) -> &[Cell] {
        &self.cells
    }

    /// Parses and validates the [mapped Verilog subset](super::verilog) of
    /// `source` with the cells of this library, so that its combinational
    /// cells can be instantiated beside the internal cells and the scan
    /// cut.
    ///
    /// # Errors
    ///
    /// Returns the first [`VerilogError`] of the source: the ones
    /// [`parse_verilog`](super::parse_verilog) gives, and a refusal at
    /// the type of an instance of a cell this reader cannot expand.
    pub fn parse_verilog(&self, source: &str) -> Result<Netlist, VerilogError> {
        parse_verilog_with_library(source, self)
    }
}

impl Cell {
    /// Reads a `cell` group, recording the first reason to refuse it.
    fn read(group: &Group<'_>) -> Self {
        let mut cell = Self {
            name: argument(group).unwrap_or_default().to_owned(),
            pins: Vec::new(),
            refusal: None,
        };
        for item in &group.items {
            let Item::Group(inner) = item else {
                continue;
            };
            match inner.name {
                "pin" => cell.read_pin(inner),
                name if BUS_GROUPS.contains(&name) => cell.refuse(&format!(
                    "has a `{name}` group, which the reader does not model"
                )),
                name if REFUSED_GROUPS.contains(&name) => cell.refuse(&format!(
                    "has a `{name}` group, which the reader does not model"
                )),
                _ => {}
            }
        }
        if cell.refusal.is_none() && !cell.pins.iter().any(|pin| pin.is_output()) {
            cell.refuse("has no output pin");
        }
        cell
    }

    fn read_pin(&mut self, group: &Group<'_>) {
        let Some(name) = argument(group) else {
            return self.refuse("has a `pin` group without a name");
        };
        if group.args.len() > 1 {
            return self.refuse("has a `pin` group with more than one name");
        }
        if self.pins.iter().any(|pin| pin.name == name) {
            self.refuse(&format!("declares pin `{name}` more than once"));
        }
        let mut direction = None;
        let mut function = None;
        for item in &group.items {
            match item {
                Item::Attr(attr) if attr.name == "direction" => {
                    direction = Some(attr.value.unquoted().to_owned());
                }
                Item::Attr(attr) if attr.name == "function" => {
                    function = Some(attr.value.unquoted().to_owned());
                }
                Item::Attr(attr) if attr.name == "three_state" => {
                    self.refuse(&format!("pin `{name}` has a `three_state` attribute"))
                }
                Item::ComplexAttr(attr) if attr.name == "three_state" => {
                    self.refuse(&format!("pin `{name}` has a `three_state` attribute"))
                }
                _ => {}
            }
        }
        let direction = match direction.as_deref() {
            Some("input") => Direction::Input,
            Some("output") => Direction::Output,
            Some(other) => {
                return self.refuse(&format!(
                    "pin `{name}` has direction `{other}`, which the reader does not model"
                ))
            }
            None => return self.refuse(&format!("pin `{name}` has no direction")),
        };
        if direction == Direction::Output && function.is_none() {
            self.refuse(&format!("output `{name}` has no function"));
        }
        self.pins.push(Pin {
            name: name.to_owned(),
            direction,
            function,
        });
    }

    /// Records `reason` unless an earlier one is recorded.
    fn refuse(&mut self, reason: &str) {
        if self.refusal.is_none() {
            self.refusal = Some(reason.to_owned());
        }
    }
}

/// The first argument of `group`, without quotes.
fn argument<'a>(group: &Group<'a>) -> Option<&'a str> {
    group.args.first().map(|value| value.unquoted())
}

/// Why a Liberty file could not be read.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum LibraryError {
    /// The file is not well-formed Liberty: the one-based line and
    /// character column of the token at fault, and what was expected.
    Syntax {
        /// The line of the token at fault.
        line: usize,
        /// The column of the token at fault.
        column: usize,
        /// What was expected and what was found.
        message: String,
    },
    /// The file has no `library` group: the line and column of its first
    /// token.
    NoLibrary {
        /// The line of the first token of the file.
        line: usize,
        /// The column of the first token of the file.
        column: usize,
    },
}

impl From<liberty::ParseError> for LibraryError {
    fn from(error: liberty::ParseError) -> Self {
        Self::Syntax {
            line: error.span.start.line,
            column: error.span.start.col,
            message: error.message,
        }
    }
}

impl fmt::Display for LibraryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Syntax {
                line,
                column,
                message,
            } => {
                write!(f, "liberty {line}:{column}: {message}")
            }
            Self::NoLibrary { line, column } => {
                write!(f, "liberty {line}:{column}: no library group")
            }
        }
    }
}

impl std::error::Error for LibraryError {}
