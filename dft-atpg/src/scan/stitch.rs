//! Full-scan insertion and the map of the chains it makes.
//!
//! The cell inserted is the muxed-D scan flip-flop of classical scan
//! design (M. J. Y. Williams and J. B. Angell, *Enhancing testability of
//! large-scale integrated circuits via test points and additional test
//! logic*, IEEE Transactions on Computers C-21(1), 1973; M. L. Bushnell
//! and V. D. Agrawal, *Essentials of Electronic Testing for Digital,
//! Memory and Mixed-Signal VLSI Circuits*, Kluwer, 2000, chapter 14): a
//! multiplexer in front of the data input selects the functional data
//! while scan enable is 0 and the scan input while it is 1. The functions
//! are the ordinary ones of switching algebra. Written from scratch for
//! this crate.

use std::collections::{HashMap, HashSet};

use crate::fault::{GateKind, NetId, ScanCellId};

use super::drc;
use super::{Clock, Design, DesignBuilder, Diagnostics, Reset, SCAN_EN, SCAN_IN};

/// A design with full scan inserted, and the map of its chains.
///
/// Created by [`Design::stitch`], which reports every problem before it
/// creates one, so the artifacts exist only for a design that passed the
/// check.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Stitched {
    design: Design,
    chain_map: ChainMap,
    /// How many primary inputs and outputs the design had before scan.
    inputs: usize,
    outputs: usize,
}

impl Stitched {
    /// Returns the stitched design.
    pub fn design(&self) -> &Design {
        &self.design
    }

    /// Returns the chains of the stitched design.
    pub fn chain_map(&self) -> &ChainMap {
        &self.chain_map
    }

    /// Returns the stitched design as IEEE 1364 Verilog: one module, under
    /// the name of the design, with the scan ports added. Every net of the
    /// design is a net of the module; a flip-flop is a clocked `always`
    /// block whose output net is declared `reg`.
    pub fn verilog(&self) -> String {
        super::verilog::write(self)
    }

    /// Returns [`chain_map`](Self::chain_map) as JSON.
    pub fn chain_map_json(&self) -> String {
        super::json::write(self)
    }

    /// Returns the nets the primary inputs of the design drove before
    /// scan, in their order.
    pub(super) fn original_inputs(&self) -> &[NetId] {
        &self.design.netlist().primary_inputs()[..self.inputs]
    }

    /// Returns the nets the primary outputs of the design read before
    /// scan, in their order.
    pub(super) fn original_outputs(&self) -> Vec<NetId> {
        self.design.netlist().primary_outputs()[..self.outputs]
            .iter()
            .map(|&pin| self.design.netlist().pin(pin).net)
            .collect()
    }
}

/// The chains of a [`Stitched`] design.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChainMap {
    shift_cycles: usize,
    chains: Vec<Chain>,
}

impl ChainMap {
    /// Returns the number of chains, which is the chain count asked for.
    pub fn num_chains(&self) -> usize {
        self.chains.len()
    }

    /// Returns the length of the longest chain: the number of clock edges
    /// that load or unload every chain.
    pub fn shift_cycles(&self) -> usize {
        self.shift_cycles
    }

    /// Returns every chain, chain 0 first.
    pub fn chains(&self) -> &[Chain] {
        &self.chains
    }
}

/// One scan chain, from its scan input to its scan output.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Chain {
    index: usize,
    flip_flops: Vec<ScanCellId>,
}

impl Chain {
    /// Returns the index of the chain, which numbers the scan ports:
    /// `scan_in[0]` and `scan_out[0]` for chain 0.
    pub fn index(&self) -> usize {
        self.index
    }

    /// Returns the flip-flops of the chain in shift order: the first
    /// reads the scan input, each one after it reads the output of the
    /// one before it, and the last drives the scan output.
    pub fn flip_flops(&self) -> &[ScanCellId] {
        &self.flip_flops
    }

    /// Returns how many flip-flops the chain holds.
    pub fn length(&self) -> usize {
        self.flip_flops.len()
    }
}

impl Design {
    /// Checks that the design can take `chains` chains of full scan.
    ///
    /// # Errors
    ///
    /// Returns every problem found, at most
    /// [`MAX_REPORTED_DIAGNOSTICS`] of them, checking in this order and,
    /// within one kind of problem, in the order given:
    ///
    /// 1. [`Diagnostic::NotAnIdentifier`] or [`Diagnostic::Keyword`], at
    ///    most one per name: the module, then every net in identity order;
    ///    then [`Diagnostic::NotAnIdentifier`] alone for every flip-flop in
    ///    name order
    /// 2. [`Diagnostic::DuplicateFlipFlop`], in name order
    /// 3. [`Diagnostic::NoFlipFlops`], when the design has none, in
    ///    which case rules 4 and 5 have nothing to find
    /// 4. [`Diagnostic::FallingEdgeClock`], then
    ///    [`Diagnostic::MultipleClocks`], both in flip-flop name order,
    ///    then [`Diagnostic::GatedClock`] for every distinct clock net
    ///    in name order
    /// 5. [`Diagnostic::AsynchronousControl`], in flip-flop name order
    /// 6. [`Diagnostic::ReservedName`]: `scan_in`, `scan_out` and
    ///    `scan_en` as nets, in that order
    /// 7. [`Diagnostic::NoChains`] for a chain count of 0, or
    ///    [`Diagnostic::TooManyChains`] for one above the flip-flop count
    ///
    /// [`MAX_REPORTED_DIAGNOSTICS`]: super::MAX_REPORTED_DIAGNOSTICS
    pub fn drc(&self, chains: usize) -> Result<(), Diagnostics> {
        let found = drc::check(self, chains);
        if found.is_empty() {
            Ok(())
        } else {
            Err(found)
        }
    }

    /// Checks the design as [`drc`](Self::drc) does and inserts `chains`
    /// chains of full scan into it.
    ///
    /// # Errors
    ///
    /// Returns what [`drc`](Self::drc) returns. Nothing is created for a
    /// design that fails the check.
    pub fn stitch(&self, chains: usize) -> Result<Stitched, Diagnostics> {
        self.drc(chains)?;
        Ok(insert(self, chains))
    }
}

/// Inserts `chains` chains into `design`, which has passed the check.
fn insert(design: &Design, chains: usize) -> Stitched {
    let netlist = design.netlist();
    let mut order: Vec<ScanCellId> = netlist.scan_cells().collect();
    order.sort_unstable_by(|&a, &b| {
        design
            .flip_flop(a)
            .name()
            .cmp(design.flip_flop(b).name())
            .then(Ord::cmp(&a, &b))
    });
    let clock = design.flip_flop(order[0]).clock().net;

    let mut builder = DesignBuilder::new(design.module());
    let mut taken: HashSet<String> = netlist
        .nets()
        .map(|net| netlist.net_name(net).to_owned())
        .collect();
    // Every original net keeps its identity.
    let kept: Vec<NetId> = netlist
        .nets()
        .map(|net| builder.net(netlist.net_name(net)))
        .collect();
    let keep = |net: NetId| kept[net.index()];
    for &net in netlist.primary_inputs() {
        builder.add_primary_input(keep(net));
    }
    for &pin in netlist.primary_outputs() {
        builder.add_primary_output(keep(netlist.pin(pin).net));
    }
    for gate in netlist.gates() {
        let view = netlist.gate(gate);
        let inputs: Vec<NetId> = view.inputs().iter().map(|&net| keep(net)).collect();
        builder.add_gate(view.kind(), keep(view.output()), &inputs);
    }
    let scan_in: Vec<NetId> = (0..chains)
        .map(|index| {
            let net = builder.net(&format!("{SCAN_IN}[{index}]"));
            builder.add_primary_input(net);
            net
        })
        .collect();
    let scan_en = builder.net(SCAN_EN);
    builder.add_primary_input(scan_en);

    let count = order.len();
    let (base, extra) = (count / chains, count % chains);
    let mut inverted: HashMap<NetId, NetId> = HashMap::new();
    let mut stitched = Vec::with_capacity(chains);
    let mut start = 0;
    for (index, &first_source) in scan_in.iter().enumerate() {
        let length = base + usize::from(index < extra);
        let mut cells = Vec::with_capacity(length);
        let mut scan_source = first_source;
        for &cell in &order[start..start + length] {
            let flip_flop = design.flip_flop(cell);
            let q = keep(netlist.scan_cell(cell).q);
            let data = keep(netlist.pin(netlist.scan_cell(cell).d).net);
            let functional = match flip_flop.reset() {
                Reset::None => data,
                Reset::Synchronous { net, value } => {
                    let reset = keep(net);
                    let after_reset =
                        fresh(&mut builder, &mut taken, format!("{}_fd", flip_flop.name()));
                    if value {
                        builder.add_gate(GateKind::Or, after_reset, &[data, reset]);
                    } else {
                        let inverted_reset = match inverted.entry(reset) {
                            std::collections::hash_map::Entry::Occupied(entry) => *entry.get(),
                            std::collections::hash_map::Entry::Vacant(entry) => {
                                let net = fresh(
                                    &mut builder,
                                    &mut taken,
                                    format!("{}_n", netlist.net_name(net)),
                                );
                                builder.add_gate(GateKind::Not, net, &[reset]);
                                *entry.insert(net)
                            }
                        };
                        builder.add_gate(GateKind::And, after_reset, &[data, inverted_reset]);
                    }
                    after_reset
                }
                Reset::Asynchronous { .. } => {
                    unreachable!("the design passed the scan design-rule check")
                }
            };
            let scanned = fresh(&mut builder, &mut taken, format!("{}_sd", flip_flop.name()));
            builder.add_gate(GateKind::Mux, scanned, &[functional, scan_source, scan_en]);
            cells.push(builder.add_flip_flop(
                flip_flop.name(),
                scanned,
                q,
                Clock::rising(keep(clock)),
                Reset::None,
            ));
            scan_source = q;
        }
        start += length;
        stitched.push(Chain {
            index,
            flip_flops: cells,
        });
    }

    Stitched {
        design: builder
            .build()
            .expect("a stitched design repeats the declarations of a validated one"),
        chain_map: ChainMap {
            shift_cycles: base + usize::from(extra > 0),
            chains: stitched,
        },
        inputs: netlist.primary_inputs().len(),
        outputs: netlist.primary_outputs().len(),
    }
}

/// Creates a net called `base`, or the first of `base_1`, `base_2`, ...
/// that no net has yet, and records the name in `taken`.
fn fresh(builder: &mut DesignBuilder, taken: &mut HashSet<String>, base: String) -> NetId {
    let mut name = base.clone();
    let mut suffix = 0;
    while !taken.insert(name.clone()) {
        suffix += 1;
        name = format!("{base}_{suffix}");
    }
    builder.net(&name)
}
