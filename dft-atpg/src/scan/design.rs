//! The sequential design that scan insertion works on.

use crate::fault::{GateId, GateKind, NetId, Netlist, NetlistBuilder, NetlistError, ScanCellId};

/// The edge of its clock on which a flip-flop samples.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ClockEdge {
    /// Samples when the clock rises.
    Rising,
    /// Samples when the clock falls.
    Falling,
}

/// The clock of a flip-flop: a net and the edge it is sampled on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Clock {
    /// The clock net.
    pub net: NetId,
    /// The edge on which the flip-flop samples.
    pub edge: ClockEdge,
}

impl Clock {
    /// A clock on `net` that samples when it rises.
    pub const fn rising(net: NetId) -> Self {
        Self {
            net,
            edge: ClockEdge::Rising,
        }
    }
}

/// What else drives the state of a flip-flop besides its data input.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Reset {
    /// Nothing: on every clock edge the state becomes the data input.
    None,
    /// A synchronous reset. On a clock edge while `net` is 1 the state
    /// becomes `value`, whatever the data input is; while `net` is 0 the
    /// data input is sampled.
    Synchronous {
        /// The net that asserts the reset.
        net: NetId,
        /// The state the flip-flop takes while the reset is asserted.
        value: bool,
    },
    /// An asynchronous reset. The state is `value` whenever `net` is 1,
    /// with no clock edge. Scan insertion does not support it.
    Asynchronous {
        /// The net that asserts the reset.
        net: NetId,
        /// The state the flip-flop takes while the reset is asserted.
        value: bool,
    },
}

/// One flip-flop of a [`Design`]: a scan cell of its netlist, with the
/// controls of the flip-flop that was cut there.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FlipFlop {
    name: String,
    clock: Clock,
    reset: Reset,
}

impl FlipFlop {
    /// Returns the name of the flip-flop, which is unique within its
    /// design.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Returns the clock of the flip-flop.
    pub fn clock(&self) -> Clock {
        self.clock
    }

    /// Returns what resets the flip-flop.
    pub fn reset(&self) -> Reset {
        self.reset
    }
}

/// A validated sequential design: a [`Netlist`] of primitive gates whose
/// scan cells are flip-flops.
///
/// Built by [`DesignBuilder`]. The netlist holds the combinational logic
/// between the flip-flops: the net a cell drives is a pseudo-primary
/// input, the net its data input reads is a pseudo-primary output, and
/// no combinational path runs from one to the other. [`flip_flop`](Design::flip_flop)
/// names the flip-flop behind each cell.
///
/// # Panics
///
/// [`flip_flop`](Design::flip_flop) panics if the cell is out of range
/// for this design, as every method taking an identity on the netlist
/// does.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Design {
    module: String,
    netlist: Netlist,
    flip_flops: Vec<FlipFlop>,
}

impl Design {
    /// Returns the name of the module the design was declared as.
    pub fn module(&self) -> &str {
        &self.module
    }

    /// Returns the gates, nets and scan cells of the design.
    pub fn netlist(&self) -> &Netlist {
        &self.netlist
    }

    /// Returns every flip-flop, indexed by [`ScanCellId`].
    pub fn flip_flops(&self) -> &[FlipFlop] {
        &self.flip_flops
    }

    /// Returns the flip-flop cut at `cell`.
    pub fn flip_flop(&self, cell: ScanCellId) -> &FlipFlop {
        &self.flip_flops[cell.index()]
    }
}

/// Returns `true` if `name` is a plain Verilog identifier, as the lexical
/// conventions of IEEE 1364 define a simple identifier: a letter or an
/// underscore, then any number of letters, digits, underscores and dollar
/// signs. A keyword has that form too; [`is_keyword`] tells those apart.
pub(super) fn is_identifier(name: &str) -> bool {
    let mut chars = name.chars();
    chars
        .next()
        .is_some_and(|first| first.is_ascii_alphabetic() || first == '_')
        && chars.all(|rest| rest.is_ascii_alphanumeric() || rest == '_' || rest == '$')
}

/// The keywords of IEEE 1364-2005: the 124 identifiers that clause 3.7.2
/// reserves for the language constructs and Annex B lists, in ascending
/// order so that [`is_keyword`] can search them.
pub(super) const KEYWORDS: [&str; 124] = [
    "always",
    "and",
    "assign",
    "automatic",
    "begin",
    "buf",
    "bufif0",
    "bufif1",
    "case",
    "casex",
    "casez",
    "cell",
    "cmos",
    "config",
    "deassign",
    "default",
    "defparam",
    "design",
    "disable",
    "edge",
    "else",
    "end",
    "endcase",
    "endconfig",
    "endfunction",
    "endgenerate",
    "endmodule",
    "endprimitive",
    "endspecify",
    "endtable",
    "endtask",
    "event",
    "for",
    "force",
    "forever",
    "fork",
    "function",
    "generate",
    "genvar",
    "highz0",
    "highz1",
    "if",
    "ifnone",
    "incdir",
    "include",
    "initial",
    "inout",
    "input",
    "instance",
    "integer",
    "join",
    "large",
    "liblist",
    "library",
    "localparam",
    "macromodule",
    "medium",
    "module",
    "nand",
    "negedge",
    "nmos",
    "nor",
    "noshowcancelled",
    "not",
    "notif0",
    "notif1",
    "or",
    "output",
    "parameter",
    "pmos",
    "posedge",
    "primitive",
    "pull0",
    "pull1",
    "pulldown",
    "pullup",
    "pulsestyle_ondetect",
    "pulsestyle_onevent",
    "rcmos",
    "real",
    "realtime",
    "reg",
    "release",
    "repeat",
    "rnmos",
    "rpmos",
    "rtran",
    "rtranif0",
    "rtranif1",
    "scalared",
    "showcancelled",
    "signed",
    "small",
    "specify",
    "specparam",
    "strong0",
    "strong1",
    "supply0",
    "supply1",
    "table",
    "task",
    "time",
    "tran",
    "tranif0",
    "tranif1",
    "tri",
    "tri0",
    "tri1",
    "triand",
    "trior",
    "trireg",
    "unsigned",
    "use",
    "uwire",
    "vectored",
    "wait",
    "wand",
    "weak0",
    "weak1",
    "while",
    "wire",
    "wor",
    "xnor",
    "xor",
];

/// Returns `true` if `name` is a keyword of IEEE 1364-2005, one of
/// [`KEYWORDS`]. The comparison is of the whole name and is
/// case-sensitive, since clause 3.7.2 defines every keyword in lowercase:
/// `Wire` and `wire_1` are not keywords.
pub(super) fn is_keyword(name: &str) -> bool {
    KEYWORDS.binary_search(&name).is_ok()
}

/// Collects nets, gates, boundaries and flip-flops, then validates them
/// into a [`Design`].
///
/// Every method of [`NetlistBuilder`] that declares something is here
/// too and behaves the same; [`add_flip_flop`](DesignBuilder::add_flip_flop)
/// adds a scan cell and records the controls of the flip-flop it cuts.
/// Declarations may come in any order and nothing is checked until
/// [`build`](DesignBuilder::build).
///
/// # Panics
///
/// [`add_flip_flop`](DesignBuilder::add_flip_flop) panics if its data or
/// output net is out of range, as the netlist builder does for every net
/// it takes. [`build`](DesignBuilder::build) panics if the clock or reset
/// net of a flip-flop is out of range: the netlist builder checks the
/// nets it is given itself, and these two it never sees.
#[derive(Clone, Debug)]
pub struct DesignBuilder {
    module: String,
    netlist: NetlistBuilder,
    flip_flops: Vec<FlipFlop>,
}

impl DesignBuilder {
    /// Creates an empty builder for a module called `module`.
    pub fn new(module: &str) -> Self {
        Self {
            module: module.to_owned(),
            netlist: NetlistBuilder::new(),
            flip_flops: Vec::new(),
        }
    }

    /// Returns the net called `name`, creating it on first mention.
    pub fn net(&mut self, name: &str) -> NetId {
        self.netlist.net(name)
    }

    /// Declares `net` a primary input, which drives it.
    pub fn add_primary_input(&mut self, net: NetId) {
        self.netlist.add_primary_input(net);
    }

    /// Declares `net` a primary output, which reads it at a new sink pin.
    pub fn add_primary_output(&mut self, net: NetId) {
        self.netlist.add_primary_output(net);
    }

    /// Adds a `kind` gate that drives `output` and reads `inputs`, in the
    /// pin positions documented on [`GateKind`].
    pub fn add_gate(&mut self, kind: GateKind, output: NetId, inputs: &[NetId]) -> GateId {
        self.netlist.add_gate(kind, output, inputs)
    }

    /// Adds a flip-flop called `name` that samples `d` into `q` on `clock`
    /// and is reset by `reset`.
    pub fn add_flip_flop(
        &mut self,
        name: &str,
        d: NetId,
        q: NetId,
        clock: Clock,
        reset: Reset,
    ) -> ScanCellId {
        let cell = self.netlist.add_scan_cell(q, d);
        self.flip_flops.push(FlipFlop {
            name: name.to_owned(),
            clock,
            reset,
        });
        cell
    }

    /// Validates the declarations and levelizes the combinational logic.
    ///
    /// # Errors
    ///
    /// Returns the first problem found in the netlist, as
    /// [`NetlistBuilder::build`] does.
    pub fn build(self) -> Result<Design, NetlistError> {
        let netlist = self.netlist.build()?;
        let num_nets = netlist.num_nets();
        for flip_flop in &self.flip_flops {
            let reset_net = match flip_flop.reset {
                Reset::None => None,
                Reset::Synchronous { net, .. } | Reset::Asynchronous { net, .. } => Some(net),
            };
            for net in Some(flip_flop.clock.net).into_iter().chain(reset_net) {
                assert!(
                    net.index() < num_nets,
                    "a net of flip-flop {} is out of range: the design has {num_nets} nets",
                    flip_flop.name
                );
            }
        }
        Ok(Design {
            module: self.module,
            netlist,
            flip_flops: self.flip_flops,
        })
    }
}
