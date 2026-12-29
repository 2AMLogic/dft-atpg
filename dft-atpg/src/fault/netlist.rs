//! The levelized primitive gate netlist and its builder.
//!
//! "Stem" and "fanout branch" are used as in M. L. Bushnell and V. D.
//! Agrawal, *Essentials of Electronic Testing for Digital, Memory and
//! Mixed-Signal VLSI Circuits*, Kluwer, 2000, chapter 4. Levelization is the
//! topological sort of A. B. Kahn, *Topological sorting of large networks*,
//! Communications of the ACM 5(11), 1962. Written from scratch for this
//! crate.
//!
//! A library cell instance ([`NetlistBuilder::add_cell_input`],
//! [`NetlistBuilder::add_expansion_gate`]) is expanded into primitive
//! gates, which are ordinary gates of the graph. What the expansion
//! creates is *internal*: an internal net or pin is driven and read like
//! any other, but it is not a fault site
//! ([`Netlist::is_fault_site`](Netlist::is_fault_site)). The one
//! exception is the input pin of the instance, which is the input pin of
//! a buffer the expansion reads through: a fault there reaches every use
//! of that pin inside the cell and nothing else.

use std::collections::HashMap;
use std::fmt;

use super::primitive::GateKind;
use super::FaultSite;

macro_rules! id_type {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        ///
        /// The identity is a bare index and does not record which graph it
        /// belongs to. Keep it with the graph that issued it, which is one
        /// [`NetlistBuilder`] and the [`Netlist`] built from it: in any
        /// other graph it is either out of range or names an unrelated
        /// object, and only the first of those is detected.
        #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub u32);

        impl $name {
            /// Returns the identity as a zero-based index into a dense table.
            pub const fn index(self) -> usize {
                self.0 as usize
            }
        }
    };
}

id_type! {
    /// A net, which is also a fanout stem: it has exactly one driver and any
    /// number of sink pins. Numbered in order of first mention to
    /// [`NetlistBuilder::net`].
    NetId
}

id_type! {
    /// A gate. Numbered in order of [`NetlistBuilder::add_gate`] calls.
    GateId
}

id_type! {
    /// A sink pin: one place where one net is read.
    ///
    /// The input pins of the gates come first, gate by gate and position by
    /// position, then the primary outputs in declaration order, then the
    /// scan cell data inputs in cell order. The pins a library cell
    /// expansion reads its internal nets with are pins too, but not fault
    /// sites; see [`Netlist::is_fault_site`].
    PinId
}

id_type! {
    /// A scan cell. Numbered in order of [`NetlistBuilder::add_scan_cell`]
    /// calls.
    ScanCellId
}

/// What drives a net.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Driver {
    /// A primary input, by its position in [`Netlist::primary_inputs`].
    PrimaryInput(u32),
    /// The output of a scan cell, which makes the net a pseudo-primary
    /// input.
    PseudoPrimaryInput(ScanCellId),
    /// The output of a gate.
    Gate(GateId),
}

impl fmt::Display for Driver {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Driver::PrimaryInput(index) => write!(f, "primary input {index}"),
            Driver::PseudoPrimaryInput(cell) => write!(f, "the output of scan cell {}", cell.0),
            Driver::Gate(gate) => write!(f, "the output of gate {}", gate.0),
        }
    }
}

/// What reads a net at a sink pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Sink {
    /// The input of `gate` at `position`, numbered as in [`GateKind`].
    GateInput {
        /// The reading gate.
        gate: GateId,
        /// The zero-based input position on that gate.
        position: u32,
    },
    /// A primary output, by its position in [`Netlist::primary_outputs`].
    PrimaryOutput(u32),
    /// The data input of a scan cell, which makes the pin a pseudo-primary
    /// output.
    PseudoPrimaryOutput(ScanCellId),
}

impl fmt::Display for Sink {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Sink::GateInput { gate, position } => write!(f, "input {position} of gate {}", gate.0),
            Sink::PrimaryOutput(index) => write!(f, "primary output {index}"),
            Sink::PseudoPrimaryOutput(cell) => write!(f, "the data input of scan cell {}", cell.0),
        }
    }
}

/// A sink pin: the net it reads and what it belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Pin {
    /// The net the pin reads.
    pub net: NetId,
    /// The gate input or output boundary the pin is.
    pub sink: Sink,
}

/// A scan cell: a cut through a state element.
///
/// The cell is not a combinational path. Its output is a source of the
/// combinational logic and its data input is a destination of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ScanCell {
    /// The net the cell drives: a pseudo-primary input.
    pub q: NetId,
    /// The pin the cell captures: a pseudo-primary output.
    pub d: PinId,
}

/// A read-only view of one gate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate<'a> {
    kind: GateKind,
    output: NetId,
    inputs: &'a [NetId],
    first_pin: u32,
}

/// A pin of a library cell instance.
///
/// An input pin is the sink pin the cell reads its net through, so a
/// fault there is [`FaultSite::Pin`] of `site`. An output pin is not a
/// pin of the graph: the cell drives its net, and the faults on the
/// output are the stem faults of that net.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CellPin<'a> {
    /// The name of the instance.
    pub instance: &'a str,
    /// The name of the pin, as the library spells it.
    pub pin: &'a str,
    /// The net the pin is connected to.
    pub net: NetId,
    /// The sink pin of an input, or `None` for an output.
    pub site: Option<PinId>,
}

impl CellPin<'_> {
    /// Returns `instance/pin`, as reports name the pin.
    pub fn name(&self) -> String {
        format!("{}/{}", self.instance, self.pin)
    }
}

impl fmt::Display for CellPin<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}/{}", self.instance, self.pin)
    }
}

impl<'a> Gate<'a> {
    /// Returns the primitive the gate is.
    pub fn kind(&self) -> GateKind {
        self.kind
    }

    /// Returns the net the gate drives.
    pub fn output(&self) -> NetId {
        self.output
    }

    /// Returns the nets the gate reads, indexed by input position.
    pub fn inputs(&self) -> &'a [NetId] {
        self.inputs
    }

    /// Returns the sink pin at input `position`.
    ///
    /// # Panics
    ///
    /// Panics if the gate has no input at `position`.
    pub fn input_pin(&self, position: usize) -> PinId {
        assert!(
            position < self.inputs.len(),
            "{} gate has no input {position}",
            self.kind
        );
        PinId(self.first_pin + position as u32)
    }

    /// Returns the sink pin of every input, in position order.
    pub fn input_pins(&self) -> impl DoubleEndedIterator<Item = PinId> + ExactSizeIterator {
        (self.first_pin..self.first_pin + self.inputs.len() as u32).map(PinId)
    }
}

/// One gate as stored: its inputs are `num_inputs` consecutive pins from
/// `first_pin`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct GateRecord {
    kind: GateKind,
    output: NetId,
    first_pin: u32,
    num_inputs: u32,
}

impl GateRecord {
    fn pins(&self) -> std::ops::Range<usize> {
        let first = self.first_pin as usize;
        first..first + self.num_inputs as usize
    }
}

/// The largest number of net names a
/// [`NetlistError::CombinationalCycle`] lists.
pub const MAX_REPORTED_CYCLE_NETS: usize = 16;

/// Why a [`NetlistBuilder`] does not describe a valid netlist.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum NetlistError {
    /// A gate has a number of inputs its kind does not accept.
    GateArity {
        /// The offending gate.
        gate: GateId,
        /// Its kind, whose [`GateKind::arity`] is the requirement.
        kind: GateKind,
        /// The name of the net it drives.
        output: String,
        /// The number of inputs it was given.
        found: usize,
    },
    /// A net is driven from more than one place. This covers a gate output
    /// wired to a primary input, to a scan cell output or to another gate's
    /// output.
    MultipleDrivers {
        /// The name of the net.
        net: String,
        /// The driver met first in the order
        /// [`build`](NetlistBuilder::build) takes the drivers, which need
        /// not be the one declared first.
        first: Driver,
        /// The conflicting driver, met later in that order.
        second: Driver,
    },
    /// A net is declared a primary output more than once.
    DuplicatePrimaryOutput {
        /// The name of the net.
        net: String,
    },
    /// A net has no driver.
    UndrivenNet {
        /// The name of the net.
        net: String,
        /// The first pin that reads it, or `None` if nothing does.
        reader: Option<Sink>,
    },
    /// The gates form a loop with no scan cell on it.
    CombinationalCycle {
        /// The names of nets on one loop in signal-flow order, each driven
        /// by a gate that reads the one before it and the first by a gate
        /// that reads the last. At most [`MAX_REPORTED_CYCLE_NETS`] names
        /// are kept.
        nets: Vec<String>,
        /// The number of nets on that loop, which exceeds `nets.len()` when
        /// the list was cut short.
        len: usize,
    },
}

impl fmt::Display for NetlistError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            NetlistError::GateArity {
                gate,
                kind,
                output,
                found,
            } => {
                let noun = if *found == 1 { "input" } else { "inputs" };
                write!(
                    f,
                    "gate {} ({kind} driving net `{output}`) has {found} {noun}, but {kind} takes {}",
                    gate.0,
                    kind.arity()
                )
            }
            NetlistError::MultipleDrivers { net, first, second } => {
                write!(
                    f,
                    "net `{net}` has more than one driver: {first} and {second}"
                )
            }
            NetlistError::DuplicatePrimaryOutput { net } => {
                write!(f, "net `{net}` is declared a primary output more than once")
            }
            NetlistError::UndrivenNet {
                net,
                reader: Some(reader),
            } => write!(f, "net `{net}` has no driver but is read by {reader}"),
            NetlistError::UndrivenNet { net, reader: None } => {
                write!(f, "net `{net}` has no driver and nothing reads it")
            }
            NetlistError::CombinationalCycle { nets, len } => {
                let noun = if *len == 1 { "net" } else { "nets" };
                write!(f, "combinational cycle through {len} {noun}")?;
                if nets.len() < *len {
                    write!(f, ", first {} shown", nets.len())?;
                }
                f.write_str(": ")?;
                for net in nets {
                    write!(f, "`{net}` -> ")?;
                }
                match nets.first() {
                    Some(first) if nets.len() == *len => write!(f, "`{first}`"),
                    _ => f.write_str("..."),
                }
            }
        }
    }
}

impl std::error::Error for NetlistError {}

/// Collects nets, gates and boundaries, then validates them into a
/// [`Netlist`].
///
/// Declarations may come in any order: a gate may read a net before the
/// gate or input that drives it is declared. Nothing is checked until
/// [`build`](NetlistBuilder::build).
///
/// # Panics
///
/// Every method that takes a [`NetId`] panics if its index is not below the
/// number of nets [`net`](NetlistBuilder::net) has created on this builder.
/// Nothing else is checked: a [`NetId`] from another builder whose index is
/// in range here is accepted and names the net this builder created at that
/// index. Keeping each id with its own builder is up to the caller.
///
/// The builder panics rather than hold more than `u32::MAX` nets, gates,
/// scan cells or pins.
#[derive(Clone, Debug, Default)]
pub struct NetlistBuilder {
    net_names: Vec<String>,
    net_ids: HashMap<String, NetId>,
    primary_inputs: Vec<NetId>,
    primary_outputs: Vec<NetId>,
    scan_cells: Vec<(NetId, NetId)>,
    gates: Vec<GateRecord>,
    gate_inputs: Vec<NetId>,
    /// Whether each net lies inside a library cell expansion.
    internal_nets: Vec<bool>,
    /// Whether each gate lies inside a library cell expansion.
    internal_gates: Vec<bool>,
    /// The input pins of the cell instances: the sink pin, the instance,
    /// the pin and the net it reads.
    cell_inputs: Vec<(PinId, String, String, NetId)>,
    /// The output pins of the cell instances: the net driven, the
    /// instance and the pin.
    cell_outputs: Vec<(NetId, String, String)>,
}

/// Returns `index` as the `u32` an identity holds.
fn id(index: usize) -> u32 {
    u32::try_from(index).expect("a netlist holds at most u32::MAX nets, gates, scan cells or pins")
}

impl NetlistBuilder {
    /// Creates an empty builder.
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns the net called `name`, creating it on first mention.
    pub fn net(&mut self, name: &str) -> NetId {
        self.net_named(name, false)
    }

    /// Returns the net called `name`, creating it on first mention as a
    /// net inside a library cell expansion.
    ///
    /// An internal net is not a fault site. A net that already exists
    /// keeps what it is, so a name in use by a design net must not be
    /// given to an expansion; the caller chooses names the design does
    /// not use.
    pub fn internal_net(&mut self, name: &str) -> NetId {
        self.net_named(name, true)
    }

    fn net_named(&mut self, name: &str, internal: bool) -> NetId {
        if let Some(&net) = self.net_ids.get(name) {
            return net;
        }
        let net = NetId(id(self.net_names.len()));
        self.net_names.push(name.to_owned());
        self.net_ids.insert(name.to_owned(), net);
        self.internal_nets.push(internal);
        net
    }

    /// Declares `net` a primary input, which drives it.
    pub fn add_primary_input(&mut self, net: NetId) {
        self.check(net);
        self.primary_inputs.push(net);
    }

    /// Declares `net` a primary output, which reads it at a new sink pin.
    pub fn add_primary_output(&mut self, net: NetId) {
        self.check(net);
        self.primary_outputs.push(net);
    }

    /// Adds a scan cell that drives `q` and captures `d`.
    ///
    /// `q` becomes a pseudo-primary input and a new sink pin on `d` becomes
    /// a pseudo-primary output. No combinational edge joins `d` to `q`, so
    /// logic that feeds a cell from its own output is not a cycle.
    pub fn add_scan_cell(&mut self, q: NetId, d: NetId) -> ScanCellId {
        self.check(q);
        self.check(d);
        let cell = ScanCellId(id(self.scan_cells.len()));
        self.scan_cells.push((q, d));
        cell
    }

    /// Adds a `kind` gate that drives `output` and reads `inputs`, in the
    /// pin positions documented on [`GateKind`].
    pub fn add_gate(&mut self, kind: GateKind, output: NetId, inputs: &[NetId]) -> GateId {
        self.add_gate_named(kind, output, inputs, false)
    }

    /// Adds a gate inside a library cell expansion.
    ///
    /// The gate is like any other, but none of its input pins is a fault
    /// site: a fault inside the expansion is not a fault of the design.
    /// The output net is a fault site when it is not an
    /// [`internal_net`](Self::internal_net), which is how the last gate of
    /// an output's function drives the design net.
    pub fn add_expansion_gate(
        &mut self,
        kind: GateKind,
        output: NetId,
        inputs: &[NetId],
    ) -> GateId {
        self.add_gate_named(kind, output, inputs, true)
    }

    fn add_gate_named(
        &mut self,
        kind: GateKind,
        output: NetId,
        inputs: &[NetId],
        internal: bool,
    ) -> GateId {
        self.check(output);
        for &input in inputs {
            self.check(input);
        }
        let gate = GateId(id(self.gates.len()));
        let first_pin = id(self.gate_inputs.len());
        self.gate_inputs.extend_from_slice(inputs);
        let num_inputs = id(self.gate_inputs.len()) - first_pin;
        self.gates.push(GateRecord {
            kind,
            output,
            first_pin,
            num_inputs,
        });
        self.internal_gates.push(internal);
        gate
    }

    /// Adds the input pin `pin` of library cell instance `instance`,
    /// connected to `net`.
    ///
    /// The expansion reads `net` through one buffer it owns, which drives
    /// the internal net `internal`: every gate of the expansion that
    /// uses the pin reads `internal`. The buffer's input pin is the cell
    /// pin, the [`FaultSite::Pin`] a fault on `u1/A` sits at, and the
    /// method returns it. Its input pin is a fault site although the
    /// buffer is inside the expansion.
    pub fn add_cell_input(
        &mut self,
        instance: &str,
        pin: &str,
        net: NetId,
        internal: NetId,
    ) -> PinId {
        let gate = self.add_expansion_gate(GateKind::Buf, internal, &[net]);
        let site = PinId(self.gates[gate.index()].first_pin);
        self.cell_inputs
            .push((site, instance.to_owned(), pin.to_owned(), net));
        site
    }

    /// Records that output pin `pin` of library cell instance `instance`
    /// is connected to `net`, which the expansion drives.
    pub fn add_cell_output(&mut self, instance: &str, pin: &str, net: NetId) {
        self.check(net);
        self.cell_outputs
            .push((net, instance.to_owned(), pin.to_owned()));
    }

    /// Panics unless `net` is the index of a net this builder has created.
    /// Whether this builder is the one that returned it cannot be told.
    fn check(&self, net: NetId) {
        assert!(
            net.index() < self.net_names.len(),
            "net {} is out of range: this builder's net count is {}",
            net.0,
            self.net_names.len()
        );
    }

    /// Validates the declarations and levelizes them.
    ///
    /// Every [`NetId`], [`GateId`] and [`ScanCellId`] this builder returned
    /// names the same object in the result.
    ///
    /// # Errors
    ///
    /// Returns the first problem found, checking in this order and, within
    /// one kind of problem, lowest identity first:
    ///
    /// 1. [`NetlistError::GateArity`]
    /// 2. [`NetlistError::MultipleDrivers`], taking the primary inputs,
    ///    then the scan cell outputs, then the gate outputs as drivers
    /// 3. [`NetlistError::DuplicatePrimaryOutput`]
    /// 4. [`NetlistError::UndrivenNet`], for any net without a driver,
    ///    whether or not something reads it
    /// 5. [`NetlistError::CombinationalCycle`]
    pub fn build(self) -> Result<Netlist, NetlistError> {
        let Self {
            net_names,
            net_ids,
            primary_inputs,
            primary_outputs,
            scan_cells,
            gates,
            gate_inputs,
            internal_nets,
            internal_gates,
            cell_inputs,
            cell_outputs,
        } = self;
        let num_nets = net_names.len();
        let name = |net: NetId| net_names[net.index()].clone();

        for (index, gate) in gates.iter().enumerate() {
            let found = gate.num_inputs as usize;
            if !gate.kind.arity().accepts(found) {
                return Err(NetlistError::GateArity {
                    gate: GateId(id(index)),
                    kind: gate.kind,
                    output: name(gate.output),
                    found,
                });
            }
        }

        let from_inputs = primary_inputs
            .iter()
            .enumerate()
            .map(|(index, &net)| (net, Driver::PrimaryInput(id(index))));
        let from_cells = scan_cells
            .iter()
            .enumerate()
            .map(|(index, &(q, _))| (q, Driver::PseudoPrimaryInput(ScanCellId(id(index)))));
        let from_gates = gates
            .iter()
            .enumerate()
            .map(|(index, gate)| (gate.output, Driver::Gate(GateId(id(index)))));
        let mut declared_drivers = vec![None; num_nets];
        for (net, second) in from_inputs.chain(from_cells).chain(from_gates) {
            if let Some(first) = declared_drivers[net.index()].replace(second) {
                return Err(NetlistError::MultipleDrivers {
                    net: name(net),
                    first,
                    second,
                });
            }
        }

        let mut is_primary_output = vec![false; num_nets];
        for &net in &primary_outputs {
            if std::mem::replace(&mut is_primary_output[net.index()], true) {
                return Err(NetlistError::DuplicatePrimaryOutput { net: name(net) });
            }
        }

        // Sink pins: the gate inputs as declared, then the output boundary.
        let num_pins = gate_inputs.len() + primary_outputs.len() + scan_cells.len();
        // Checked once, so that every pin identity and fanout offset fits.
        id(num_pins);
        let mut pin_nets = gate_inputs;
        let mut pin_sinks = Vec::with_capacity(num_pins);
        for (index, gate) in gates.iter().enumerate() {
            let gate_id = GateId(id(index));
            pin_sinks.extend((0..gate.num_inputs).map(|position| Sink::GateInput {
                gate: gate_id,
                position,
            }));
        }
        let from_outputs = primary_outputs
            .iter()
            .enumerate()
            .map(|(index, &net)| (net, Sink::PrimaryOutput(id(index))));
        let from_cells = scan_cells
            .iter()
            .enumerate()
            .map(|(index, &(_, d))| (d, Sink::PseudoPrimaryOutput(ScanCellId(id(index)))));
        let mut outputs = Vec::with_capacity(primary_outputs.len() + scan_cells.len());
        for (net, sink) in from_outputs.chain(from_cells) {
            outputs.push(PinId(id(pin_nets.len())));
            pin_nets.push(net);
            pin_sinks.push(sink);
        }

        let mut drivers = Vec::with_capacity(num_nets);
        for (net, driver) in declared_drivers.into_iter().enumerate() {
            let Some(driver) = driver else {
                let first_reader = pin_nets.iter().position(|read| read.index() == net);
                return Err(NetlistError::UndrivenNet {
                    net: net_names[net].clone(),
                    reader: first_reader.map(|pin| pin_sinks[pin]),
                });
            };
            drivers.push(driver);
        }

        // The pins of an expansion gate are internal, except the input
        // pins of the cell instances, which read through an expansion
        // buffer. The records are kept by pin and by net for lookup.
        let mut internal_pins = vec![false; num_pins];
        for (index, gate) in gates.iter().enumerate() {
            if internal_gates[index] {
                internal_pins[gate.pins()].fill(true);
            }
        }
        let mut cell_inputs = cell_inputs;
        cell_inputs.sort_unstable_by_key(|(pin, ..)| *pin);
        for (pin, ..) in &cell_inputs {
            internal_pins[pin.index()] = false;
        }
        let mut cell_outputs = cell_outputs;
        cell_outputs.sort_unstable_by_key(|(net, ..)| *net);

        // Group the pins by the net they read, keeping identity order.
        let mut fanout_start = vec![0; num_nets + 1];
        for net in &pin_nets {
            fanout_start[net.index() + 1] += 1;
        }
        for net in 0..num_nets {
            fanout_start[net + 1] += fanout_start[net];
        }
        let mut next_slot = fanout_start.clone();
        let mut fanout = vec![PinId(0); num_pins];
        for (pin, net) in pin_nets.iter().enumerate() {
            let slot = &mut next_slot[net.index()];
            fanout[*slot as usize] = PinId(id(pin));
            *slot += 1;
        }

        let mut inputs = primary_inputs;
        let num_primary_inputs = inputs.len();
        inputs.extend(scan_cells.iter().map(|&(q, _)| q));
        let mut netlist = Netlist {
            net_names,
            net_ids,
            drivers,
            levels: Vec::new(),
            fanout_start,
            fanout,
            gates,
            pin_nets,
            pin_sinks,
            inputs,
            num_primary_inputs,
            outputs,
            num_primary_outputs: primary_outputs.len(),
            internal_nets,
            internal_pins,
            cell_inputs,
            cell_outputs,
            order: Vec::new(),
            depth: 0,
        };
        netlist.levelize()?;
        Ok(netlist)
    }
}

/// A validated, levelized netlist of primitive gates.
///
/// Built by [`NetlistBuilder`]. Every net has exactly one [`Driver`], every
/// gate has the inputs its [`GateKind`] requires, and the gates admit a
/// topological order.
///
/// The netlist may hold library cell instances, expanded into internal
/// gates. Their input pins are fault sites named `instance/pin`
/// ([`cell_pin`](Netlist::cell_pin)); the nets and pins inside the
/// expansion are not fault sites.
///
/// # Panics
///
/// Every method that takes an identity panics if its index is out of range
/// for this netlist. Nothing else is checked: an identity from another
/// netlist or builder whose index is in range here is accepted and names
/// the object this netlist holds at that index.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Netlist {
    net_names: Vec<String>,
    net_ids: HashMap<String, NetId>,
    drivers: Vec<Driver>,
    levels: Vec<u32>,
    /// The sinks of net `n` are `fanout[fanout_start[n]..fanout_start[n + 1]]`.
    fanout_start: Vec<u32>,
    fanout: Vec<PinId>,
    gates: Vec<GateRecord>,
    pin_nets: Vec<NetId>,
    pin_sinks: Vec<Sink>,
    /// Primary inputs, then scan cell outputs.
    inputs: Vec<NetId>,
    num_primary_inputs: usize,
    /// Primary outputs, then scan cell data inputs.
    outputs: Vec<PinId>,
    num_primary_outputs: usize,
    /// Whether each net and each sink pin lies inside a library cell
    /// expansion, in identity order.
    internal_nets: Vec<bool>,
    internal_pins: Vec<bool>,
    /// The input pins of the cell instances by sink pin: the pin, the
    /// instance, the pin name and the net read.
    cell_inputs: Vec<(PinId, String, String, NetId)>,
    /// The output pins of the cell instances by net driven: the net, the
    /// instance and the pin name.
    cell_outputs: Vec<(NetId, String, String)>,
    order: Vec<GateId>,
    depth: u32,
}

impl Netlist {
    /// Returns the number of nets.
    pub fn num_nets(&self) -> usize {
        self.net_names.len()
    }

    /// Returns the number of gates.
    pub fn num_gates(&self) -> usize {
        self.gates.len()
    }

    /// Returns the number of sink pins.
    pub fn num_pins(&self) -> usize {
        self.pin_nets.len()
    }

    /// Returns the number of scan cells.
    pub fn num_scan_cells(&self) -> usize {
        self.inputs.len() - self.num_primary_inputs
    }

    /// Returns every net in identity order.
    pub fn nets(&self) -> impl DoubleEndedIterator<Item = NetId> + ExactSizeIterator {
        (0..id(self.num_nets())).map(NetId)
    }

    /// Returns every gate in identity order, which is not a topological
    /// order; see [`topological_order`](Netlist::topological_order).
    pub fn gates(&self) -> impl DoubleEndedIterator<Item = GateId> + ExactSizeIterator {
        (0..id(self.num_gates())).map(GateId)
    }

    /// Returns every sink pin in identity order.
    pub fn pins(&self) -> impl DoubleEndedIterator<Item = PinId> + ExactSizeIterator {
        (0..id(self.num_pins())).map(PinId)
    }

    /// Returns every scan cell in identity order.
    pub fn scan_cells(&self) -> impl DoubleEndedIterator<Item = ScanCellId> + ExactSizeIterator {
        (0..id(self.num_scan_cells())).map(ScanCellId)
    }

    /// Returns the name of `net`.
    pub fn net_name(&self, net: NetId) -> &str {
        &self.net_names[net.index()]
    }

    /// Returns the net called `name`, if there is one.
    pub fn net_id(&self, name: &str) -> Option<NetId> {
        self.net_ids.get(name).copied()
    }

    /// Returns what drives `net`.
    pub fn driver(&self, net: NetId) -> Driver {
        self.drivers[net.index()]
    }

    /// Returns the sink pins that read `net`, in identity order.
    ///
    /// These are the fanout branches of the stem. A net nothing reads has
    /// none.
    pub fn fanout(&self, net: NetId) -> &[PinId] {
        let start = self.fanout_start[net.index()] as usize;
        let end = self.fanout_start[net.index() + 1] as usize;
        &self.fanout[start..end]
    }

    /// Returns the level of `net`: 0 if a primary input, a scan cell or a
    /// constant gate drives it, and otherwise one more than the highest
    /// level among the inputs of the gate that drives it.
    pub fn net_level(&self, net: NetId) -> u32 {
        self.levels[net.index()]
    }

    /// Returns the highest [`net_level`](Netlist::net_level), or 0 for a
    /// netlist with no nets.
    pub fn depth(&self) -> u32 {
        self.depth
    }

    /// Returns a view of `gate`.
    pub fn gate(&self, gate: GateId) -> Gate<'_> {
        let record = &self.gates[gate.index()];
        Gate {
            kind: record.kind,
            output: record.output,
            inputs: &self.pin_nets[record.pins()],
            first_pin: record.first_pin,
        }
    }

    /// Returns the net `pin` reads and what the pin belongs to.
    pub fn pin(&self, pin: PinId) -> Pin {
        Pin {
            net: self.pin_nets[pin.index()],
            sink: self.pin_sinks[pin.index()],
        }
    }

    /// Returns whether `net` lies inside a library cell expansion, which
    /// makes it no fault site.
    pub fn is_internal_net(&self, net: NetId) -> bool {
        self.internal_nets[net.index()]
    }

    /// Returns whether `pin` lies inside a library cell expansion, which
    /// makes it no fault site. The input pin of a cell instance is not
    /// internal.
    pub fn is_internal_pin(&self, pin: PinId) -> bool {
        self.internal_pins[pin.index()]
    }

    /// Returns whether a fault of the design sits at `site`: every stem
    /// and every sink pin that is not inside a library cell expansion.
    pub fn is_fault_site(&self, site: FaultSite) -> bool {
        match site {
            FaultSite::Stem(net) => !self.is_internal_net(net),
            FaultSite::Pin(pin) => !self.is_internal_pin(pin),
        }
    }

    /// Returns every stem and sink pin a fault sits at: the nets that are
    /// not internal, in identity order, then the pins that are not.
    pub fn fault_sites(&self) -> impl DoubleEndedIterator<Item = FaultSite> + '_ {
        self.nets()
            .filter(|&net| !self.is_internal_net(net))
            .map(FaultSite::Stem)
            .chain(
                self.pins()
                    .filter(|&pin| !self.is_internal_pin(pin))
                    .map(FaultSite::Pin),
            )
    }

    /// Returns the input pin of a library cell instance that reads
    /// through `pin`, or `None` when `pin` is not one.
    pub fn cell_pin(&self, pin: PinId) -> Option<CellPin<'_>> {
        let index = self
            .cell_inputs
            .binary_search_by_key(&pin, |&(site, ..)| site)
            .ok()?;
        let (site, instance, name, net) = &self.cell_inputs[index];
        Some(CellPin {
            instance,
            pin: name,
            net: *net,
            site: Some(*site),
        })
    }

    /// Returns the output pin of a library cell instance that drives
    /// `net`, or `None` when no cell drives it.
    pub fn cell_output(&self, net: NetId) -> Option<CellPin<'_>> {
        let index = self
            .cell_outputs
            .binary_search_by_key(&net, |&(driven, ..)| driven)
            .ok()?;
        let (_, instance, name) = &self.cell_outputs[index];
        Some(CellPin {
            instance,
            pin: name,
            net,
            site: None,
        })
    }

    /// Returns whether any net or pin lies inside a library cell
    /// expansion, and so is not a fault site.
    pub fn has_expansion(&self) -> bool {
        self.internal_nets
            .iter()
            .chain(&self.internal_pins)
            .any(|&internal| internal)
    }

    /// Whether the graph holds a pin of a library cell instance.
    pub(crate) fn has_library_cells(&self) -> bool {
        !self.cell_inputs.is_empty() || !self.cell_outputs.is_empty()
    }

    /// Returns the scan cell `cell`.
    pub fn scan_cell(&self, cell: ScanCellId) -> ScanCell {
        ScanCell {
            q: self.pseudo_primary_inputs()[cell.index()],
            d: self.pseudo_primary_outputs()[cell.index()],
        }
    }

    /// Returns every gate ordered by the level of its output net and then
    /// by identity.
    ///
    /// The order is topological: a gate comes after every gate that drives
    /// one of its inputs. It depends only on the declarations the netlist
    /// was built from.
    pub fn topological_order(&self) -> &[GateId] {
        &self.order
    }

    /// Returns the nets driven by primary inputs, in declaration order.
    pub fn primary_inputs(&self) -> &[NetId] {
        &self.inputs[..self.num_primary_inputs]
    }

    /// Returns the nets driven by scan cells, indexed by [`ScanCellId`].
    pub fn pseudo_primary_inputs(&self) -> &[NetId] {
        &self.inputs[self.num_primary_inputs..]
    }

    /// Returns every net a test pattern controls: the primary inputs
    /// followed by the pseudo-primary inputs.
    ///
    /// Together with the constant gates these are the only nets no other
    /// net determines.
    pub fn combinational_inputs(&self) -> &[NetId] {
        &self.inputs
    }

    /// Returns the primary output pins, in declaration order.
    pub fn primary_outputs(&self) -> &[PinId] {
        &self.outputs[..self.num_primary_outputs]
    }

    /// Returns the scan cell data input pins, indexed by [`ScanCellId`].
    pub fn pseudo_primary_outputs(&self) -> &[PinId] {
        &self.outputs[self.num_primary_outputs..]
    }

    /// Returns every pin a test pattern observes: the primary outputs
    /// followed by the pseudo-primary outputs.
    pub fn combinational_outputs(&self) -> &[PinId] {
        &self.outputs
    }

    /// Fills in the levels, the depth and the topological order, or reports
    /// a combinational cycle.
    fn levelize(&mut self) -> Result<(), NetlistError> {
        // Kahn's algorithm. `waiting[g]` counts the input pins of gate `g`
        // whose driving gate has no level yet.
        let mut waiting: Vec<u32> = self
            .gates()
            .map(|gate| {
                let inputs = self.gate(gate).inputs().iter();
                id(inputs
                    .filter(|&&net| matches!(self.driver(net), Driver::Gate(_)))
                    .count())
            })
            .collect();
        let mut levelized: Vec<GateId> = self
            .gates()
            .filter(|gate| waiting[gate.index()] == 0)
            .collect();
        let mut levels = vec![0; self.num_nets()];
        let mut next = 0;
        while let Some(&ready) = levelized.get(next) {
            next += 1;
            let gate = self.gate(ready);
            let above_inputs = gate.inputs().iter().map(|net| levels[net.index()] + 1);
            levels[gate.output().index()] = above_inputs.max().unwrap_or(0);
            for &pin in self.fanout(gate.output()) {
                if let Sink::GateInput { gate: reader, .. } = self.pin_sinks[pin.index()] {
                    waiting[reader.index()] -= 1;
                    if waiting[reader.index()] == 0 {
                        levelized.push(reader);
                    }
                }
            }
        }
        if levelized.len() < self.num_gates() {
            return Err(self.cycle(&waiting));
        }

        levelized.sort_unstable_by_key(|&gate| (levels[self.gate(gate).output().index()], gate));
        self.depth = levels.iter().copied().max().unwrap_or(0);
        self.levels = levels;
        self.order = levelized;
        Ok(())
    }

    /// Names one loop among the gates Kahn's algorithm left `waiting`.
    fn cycle(&self, waiting: &[u32]) -> NetlistError {
        let stuck = |gate: GateId| waiting[gate.index()] > 0;
        // A stuck gate reads the output of a stuck gate, so a walk from
        // reader to driver never ends and must come back to a gate it has
        // seen. From that gate on, the walk is a loop.
        let mut seen_at = vec![usize::MAX; self.num_gates()];
        let mut walk = Vec::new();
        let mut gate = self
            .gates()
            .find(|&gate| stuck(gate))
            .expect("a cycle leaves a gate waiting");
        while seen_at[gate.index()] == usize::MAX {
            seen_at[gate.index()] = walk.len();
            walk.push(gate);
            let mut drivers = self.gate(gate).inputs().iter().map(|&net| self.driver(net));
            gate = drivers
                .find_map(|driver| match driver {
                    Driver::Gate(driver) if stuck(driver) => Some(driver),
                    _ => None,
                })
                .expect("a waiting gate reads a waiting gate");
        }

        // The walk ran against the signal flow. Start the report at the
        // lowest net so that it does not depend on where the walk began.
        let mut nets: Vec<NetId> = walk[seen_at[gate.index()]..]
            .iter()
            .rev()
            .map(|&gate| self.gate(gate).output())
            .collect();
        let lowest = (0..nets.len())
            .min_by_key(|&index| nets[index])
            .unwrap_or(0);
        nets.rotate_left(lowest);
        NetlistError::CombinationalCycle {
            len: nets.len(),
            nets: nets
                .iter()
                .take(MAX_REPORTED_CYCLE_NETS)
                .map(|&net| self.net_name(net).to_owned())
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests;
