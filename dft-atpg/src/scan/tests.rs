//! Tests of the scan design-rule check, insertion and emission.
//!
//! Every circuit here is an original fixture.
//! Provenance: original construction. Each fixture's doc comment states its
//! equations. Expected values are derived from them: by hand where short,
//! and otherwise by the two-valued simulator below, which evaluates each
//! gate by the definition documented on [`GateKind`] in topological order
//! and samples every flip-flop on one rising clock edge.

use super::*;
use crate::fault::{Driver, GateId, GateKind, NetId, ScanCellId};
use crate::verilog_name::{is_identifier, is_keyword, KEYWORDS};

/// A two-valued simulator of a [`Design`]: every net is 0 or 1, and
/// [`clock`](Simulator::clock) evaluates the combinational logic and
/// samples every flip-flop on one rising edge.
struct Simulator<'a> {
    design: &'a Design,
    values: Vec<bool>,
}

impl<'a> Simulator<'a> {
    /// Every net starts at `initial`, so every flip-flop starts in that
    /// state.
    fn new(design: &'a Design, initial: bool) -> Self {
        Self {
            design,
            values: vec![initial; design.netlist().num_nets()],
        }
    }

    fn net(&self, name: &str) -> NetId {
        self.design
            .netlist()
            .net_id(name)
            .unwrap_or_else(|| panic!("no net called {name}"))
    }

    fn set(&mut self, name: &str, value: bool) {
        let net = self.net(name).index();
        self.values[net] = value;
    }

    fn get(&self, name: &str) -> bool {
        self.values[self.net(name).index()]
    }

    /// The state of a flip-flop: the value of the net it drives.
    fn state(&self, cell: ScanCellId) -> bool {
        self.values[self.design.netlist().scan_cell(cell).q.index()]
    }

    /// Forces the state of `cell` to `value`.
    fn force(&mut self, cell: ScanCellId, value: bool) {
        let net = self.design.netlist().scan_cell(cell).q.index();
        self.values[net] = value;
    }

    /// Evaluates the combinational logic, then samples every flip-flop.
    fn clock(&mut self) {
        let netlist = self.design.netlist();
        for &id in netlist.topological_order() {
            let gate = netlist.gate(id);
            let inputs: Vec<bool> = gate
                .inputs()
                .iter()
                .map(|&net| self.values[net.index()])
                .collect();
            self.values[gate.output().index()] = evaluate(gate.kind(), &inputs);
        }
        let sampled: Vec<(usize, bool)> = netlist
            .scan_cells()
            .map(|cell| {
                let d = netlist.pin(netlist.scan_cell(cell).d).net;
                let data = self.values[d.index()];
                let next = match self.design.flip_flop(cell).reset() {
                    Reset::None => data,
                    Reset::Synchronous { net, value } => {
                        if self.values[net.index()] {
                            value
                        } else {
                            data
                        }
                    }
                    Reset::Asynchronous { .. } => {
                        panic!("an asynchronous control is not simulated")
                    }
                };
                (netlist.scan_cell(cell).q.index(), next)
            })
            .collect();
        for (net, value) in sampled {
            self.values[net] = value;
        }
    }
}

/// The function of one gate, as documented on [`GateKind`].
fn evaluate(kind: GateKind, inputs: &[bool]) -> bool {
    match kind {
        GateKind::Buf => inputs[0],
        GateKind::Not => !inputs[0],
        GateKind::And => inputs.iter().all(|&value| value),
        GateKind::Nand => !inputs.iter().all(|&value| value),
        GateKind::Or => inputs.iter().any(|&value| value),
        GateKind::Nor => !inputs.iter().any(|&value| value),
        GateKind::Xor => inputs.iter().filter(|&&value| value).count() % 2 == 1,
        GateKind::Xnor => inputs.iter().filter(|&&value| value).count() % 2 == 0,
        GateKind::Mux => {
            if inputs[GateKind::MUX_SELECT] {
                inputs[GateKind::MUX_DATA1]
            } else {
                inputs[GateKind::MUX_DATA0]
            }
        }
        GateKind::Tie0 => false,
        GateKind::Tie1 => true,
    }
}

/// A deterministic bit generator: the xorshift triple
/// `x ^= x << 13; x ^= x >> 7; x ^= x << 17` of G. Marsaglia, *Xorshift
/// RNGs*, Journal of Statistical Software 8(14), 2003.
struct Bits(u64);

impl Bits {
    fn next(&mut self) -> bool {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0 >> 63 == 1
    }
}

fn nets<const N: usize>(builder: &mut DesignBuilder, names: [&str; N]) -> [NetId; N] {
    names.map(|name| builder.net(name))
}

fn inputs<const N: usize>(builder: &mut DesignBuilder, names: [&str; N]) -> [NetId; N] {
    names.map(|name| {
        let net = builder.net(name);
        builder.add_primary_input(net);
        net
    })
}

fn build(builder: DesignBuilder) -> Design {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

fn stitch(design: &Design, chains: usize) -> Stitched {
    design
        .stitch(chains)
        .unwrap_or_else(|error| panic!("a stitchable design was rejected: {error}"))
}

fn diagnostics(design: &Design, chains: usize) -> Diagnostics {
    design
        .stitch(chains)
        .expect_err("an unstitchable design was stitched")
}

fn names<'a>(design: &'a Design, cells: &[ScanCellId]) -> Vec<&'a str> {
    cells
        .iter()
        .map(|&cell| design.flip_flop(cell).name())
        .collect()
}

fn chain_names(stitched: &Stitched) -> Vec<Vec<&str>> {
    stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| names(stitched.design(), chain.flip_flops()))
        .collect()
}

fn driver_of(design: &Design, name: &str) -> Driver {
    let netlist = design.netlist();
    netlist.driver(netlist.net_id(name).unwrap())
}

/// A three-bit Johnson counter with enable, synchronous reset and a decode.
///
/// Provenance: original construction. `(q0, q1, q2)` steps
/// `q0' = en ? ~q2 : q0`, `q1' = en ? q0 : q1`, `q2' = en ? q1 : q2` while
/// `rst` is 0 and becomes `000` while `rst` is 1; `hot = q0 ~q2`. From
/// `000` with `en` held at 1 it visits `100, 110, 111, 011, 001` and
/// returns. Flip-flops `j0`, `j1` and `j2`.
fn johnson() -> Design {
    let mut builder = DesignBuilder::new("johnson");
    let [clk, rst, en] = inputs(&mut builder, ["clk", "rst", "en"]);
    let [q0, q1, q2] = nets(&mut builder, ["q0", "q1", "q2"]);
    let [n2, d0, d1, d2, hot] = nets(&mut builder, ["n2", "d0", "d1", "d2", "hot"]);
    builder.add_gate(GateKind::Not, n2, &[q2]);
    builder.add_gate(GateKind::Mux, d0, &[q0, n2, en]);
    builder.add_gate(GateKind::Mux, d1, &[q1, q0, en]);
    builder.add_gate(GateKind::Mux, d2, &[q2, q1, en]);
    builder.add_gate(GateKind::And, hot, &[q0, n2]);
    builder.add_primary_output(hot);
    let reset = Reset::Synchronous {
        net: rst,
        value: false,
    };
    for (name, d, q) in [("j0", d0, q0), ("j1", d1, q1), ("j2", d2, q2)] {
        builder.add_flip_flop(name, d, q, Clock::rising(clk), reset);
    }
    build(builder)
}

/// A flag that a synchronous set drives to 1 and that holds only while
/// `run` is 1.
///
/// Provenance: original construction. `flag' = set ? 1 : flag · run`. The
/// flip-flop `flag` has the synchronous set as its reset control.
fn sticky_flag() -> Design {
    let mut builder = DesignBuilder::new("sticky_flag");
    let [clk, set, run] = inputs(&mut builder, ["clk", "set", "run"]);
    let [flag, d] = nets(&mut builder, ["flag", "d"]);
    builder.add_gate(GateKind::And, d, &[flag, run]);
    builder.add_primary_output(flag);
    let reset = Reset::Synchronous {
        net: set,
        value: true,
    };
    builder.add_flip_flop("flag", d, flag, Clock::rising(clk), reset);
    build(builder)
}

/// A `bits`-stage shift register without reset: flip-flops `s0` to
/// `s{bits - 1}`, each driving the net of the same name and reading the
/// one before it.
///
/// Provenance: original construction. `s0' = in`, `s{i}' = s{i - 1}` and
/// `out = s{bits - 1}`.
fn shift_register(bits: usize) -> Design {
    let mut builder = DesignBuilder::new("shift_register");
    let [clk, input] = inputs(&mut builder, ["clk", "in"]);
    let mut previous = input;
    for stage in 0..bits {
        let q = builder.net(&format!("s{stage}"));
        builder.add_flip_flop(
            &format!("s{stage}"),
            previous,
            q,
            Clock::rising(clk),
            Reset::None,
        );
        previous = q;
    }
    builder.add_primary_output(previous);
    build(builder)
}

/// Five flip-flops on one clock: a two-bit counter `c0`, `c1` with enable
/// and synchronous reset, and a three-stage shift register `r0` to `r2`.
///
/// Provenance: original construction. `c0' = rst ? 0 : c0 ^ en`,
/// `c1' = rst ? 0 : c1 ^ c0`, `r0' = in`, `r{i}' = r{i - 1}` and
/// `sum = c0 ^ c1 ^ r2`.
fn uneven() -> Design {
    let mut builder = DesignBuilder::new("uneven");
    let [clk, rst, en, input] = inputs(&mut builder, ["clk", "rst", "en", "in"]);
    let [c0, c1, r0, r1, r2] = nets(&mut builder, ["c0", "c1", "r0", "r1", "r2"]);
    let [d0, d1, sum] = nets(&mut builder, ["d0", "d1", "sum"]);
    let reset = Reset::Synchronous {
        net: rst,
        value: false,
    };
    builder.add_flip_flop("c0", d0, c0, Clock::rising(clk), reset);
    builder.add_flip_flop("c1", d1, c1, Clock::rising(clk), reset);
    builder.add_flip_flop("r0", input, r0, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("r1", r0, r1, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("r2", r1, r2, Clock::rising(clk), Reset::None);
    builder.add_gate(GateKind::Xor, d0, &[c0, en]);
    builder.add_gate(GateKind::Xor, d1, &[c1, c0]);
    builder.add_gate(GateKind::Xor, sum, &[c0, c1, r2]);
    builder.add_primary_output(sum);
    build(builder)
}

/// The `uneven` circuit with its flip-flops declared as `r2`, `c1`, `r1`,
/// `c0`, `r0` and its gates after them, so that the declaration order is
/// not the name order.
///
/// Provenance: original construction. The equations are those of `uneven`;
/// only the declaration order differs.
fn uneven_backwards() -> Design {
    let mut builder = DesignBuilder::new("uneven");
    let [clk, rst, en, input] = inputs(&mut builder, ["clk", "rst", "en", "in"]);
    let [c0, c1, r0, r1, r2] = nets(&mut builder, ["c0", "c1", "r0", "r1", "r2"]);
    let [d0, d1, sum] = nets(&mut builder, ["d0", "d1", "sum"]);
    let reset = Reset::Synchronous {
        net: rst,
        value: false,
    };
    builder.add_flip_flop("r2", r1, r2, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("c1", d1, c1, Clock::rising(clk), reset);
    builder.add_flip_flop("r1", r0, r1, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("c0", d0, c0, Clock::rising(clk), reset);
    builder.add_flip_flop("r0", input, r0, Clock::rising(clk), Reset::None);
    builder.add_gate(GateKind::Xor, sum, &[c0, c1, r2]);
    builder.add_primary_output(sum);
    builder.add_gate(GateKind::Xor, d1, &[c1, c0]);
    builder.add_gate(GateKind::Xor, d0, &[c0, en]);
    build(builder)
}

/// A design whose one flip-flop `f` holds its own complement, `f' = ~f`,
/// with the clock and reset that `controls` picks on the builder, whose
/// primary inputs are `clk` and `rst`.
fn toggle(
    controls: impl FnOnce(&mut DesignBuilder, NetId, NetId, NetId) -> (Clock, Reset),
) -> Design {
    let mut builder = DesignBuilder::new("toggle");
    let [clk, rst] = inputs(&mut builder, ["clk", "rst"]);
    let [f, d] = nets(&mut builder, ["f", "d"]);
    builder.add_gate(GateKind::Not, d, &[f]);
    builder.add_primary_output(f);
    let (clock, reset) = controls(&mut builder, clk, rst, f);
    builder.add_flip_flop("f", d, f, clock, reset);
    build(builder)
}

/// Runs `original` and its stitched copy on the same inputs with scan
/// disabled, from the state where every flip-flop is `initial`, and
/// checks every net in `observed` after every clock.
fn assert_functionally_equal(
    original: &Design,
    stitched: &Stitched,
    observed: &[&str],
    initial: bool,
) {
    let mut a = Simulator::new(original, initial);
    let mut b = Simulator::new(stitched.design(), initial);
    b.set(SCAN_EN, false);
    let mut bits = Bits(u64::from(initial) | 0x5eed_1234_abcd_0001);
    let driven: Vec<&str> = original
        .netlist()
        .primary_inputs()
        .iter()
        .map(|&net| original.netlist().net_name(net))
        .collect();
    for cycle in 0..120 {
        for &input in &driven {
            let value = bits.next();
            a.set(input, value);
            b.set(input, value);
        }
        a.clock();
        b.clock();
        for &net in observed {
            assert_eq!(a.get(net), b.get(net), "{net} at cycle {cycle}");
        }
    }
}

#[test]
fn with_scan_disabled_a_stitched_design_keeps_its_clocked_function() {
    let cases: [(&str, Design, usize, &[&str]); 3] = [
        ("Johnson counter", johnson(), 2, &["q0", "q1", "q2", "hot"]),
        ("sticky flag", sticky_flag(), 1, &["flag"]),
        (
            "shift register",
            shift_register(5),
            3,
            &["s0", "s1", "s2", "s3", "s4"],
        ),
    ];
    for (name, original, chains, observed) in cases {
        let stitched = stitch(&original, chains);
        for initial in [false, true] {
            assert_functionally_equal(&original, &stitched, observed, initial);
            println!("{name}: {chains} chains, initial state {initial} matches");
        }
    }
}

#[test]
fn a_synchronous_reset_beats_the_data_input_when_scan_is_disabled() {
    // (rst, en, from, to) for the Johnson counter, derived by hand from
    // its equations: the reset wins over shift and over hold.
    let johnson_cases = [
        (true, true, [true, true, true], [false, false, false]),
        (true, false, [true, false, true], [false, false, false]),
        (false, true, [true, true, true], [false, true, true]),
        (false, false, [true, false, true], [true, false, true]),
    ];
    // (set, run, from, to) for the sticky flag.
    let flag_cases = [
        (true, false, false, true),
        (true, true, true, true),
        (false, false, true, false),
        (false, true, true, true),
        (false, true, false, false),
    ];
    let original = johnson();
    let stitched = stitch(&original, 1);
    let cells: Vec<ScanCellId> = stitched.chain_map().chains()[0].flip_flops().to_vec();
    for (rst, en, from, to) in johnson_cases {
        let mut a = Simulator::new(&original, false);
        let mut b = Simulator::new(stitched.design(), false);
        for (index, &cell) in cells.iter().enumerate() {
            a.force(cell, from[index]);
            b.force(cell, from[index]);
        }
        a.set("rst", rst);
        a.set("en", en);
        b.set("rst", rst);
        b.set("en", en);
        b.set(SCAN_EN, false);
        a.clock();
        b.clock();
        for (index, &cell) in cells.iter().enumerate() {
            assert_eq!(a.state(cell), to[index], "original: rst {rst}, en {en}");
            assert_eq!(b.state(cell), to[index], "stitched: rst {rst}, en {en}");
        }
    }

    let original = sticky_flag();
    let stitched = stitch(&original, 1);
    let cell = stitched.chain_map().chains()[0].flip_flops()[0];
    for (set, run, from, to) in flag_cases {
        let mut a = Simulator::new(&original, false);
        let mut b = Simulator::new(stitched.design(), false);
        a.force(cell, from);
        b.force(cell, from);
        a.set("set", set);
        a.set("run", run);
        b.set("set", set);
        b.set("run", run);
        b.set(SCAN_EN, false);
        a.clock();
        b.clock();
        assert_eq!(a.state(cell), to, "original: set {set}, run {run}");
        assert_eq!(b.state(cell), to, "stitched: set {set}, run {run}");
    }
}

#[test]
fn a_synchronous_reset_is_overridden_while_shifting() {
    let stitched = stitch(&johnson(), 1);
    let chain = &stitched.chain_map().chains()[0];
    let mut sim = Simulator::new(stitched.design(), true);
    sim.set(SCAN_EN, true);
    sim.set("rst", true);
    let presented = [false, true, false, true, true];
    for &bit in &presented {
        sim.set(&format!("{SCAN_IN}[0]"), bit);
        sim.clock();
    }
    let held: Vec<bool> = chain
        .flip_flops()
        .iter()
        .map(|&cell| sim.state(cell))
        .collect();
    assert_eq!(held, [true, true, false]);

    sim.set(SCAN_EN, false);
    sim.set("en", true);
    sim.clock();
    let after: Vec<bool> = chain
        .flip_flops()
        .iter()
        .map(|&cell| sim.state(cell))
        .collect();
    assert_eq!(after, [false, false, false]);
}

#[test]
fn a_signature_shifts_through_one_chain_in_the_map_order() {
    let stitched = stitch(&shift_register(4), 1);
    let chain = &stitched.chain_map().chains()[0];
    assert_eq!(
        names(stitched.design(), chain.flip_flops()),
        ["s0", "s1", "s2", "s3"]
    );
    assert_eq!(stitched.chain_map().shift_cycles(), 4);

    let mut sim = Simulator::new(stitched.design(), true);
    sim.set(SCAN_EN, true);
    let presented = [true, false, true, true];
    for &bit in &presented {
        sim.set(&format!("{SCAN_IN}[0]"), bit);
        sim.clock();
    }
    for (position, &cell) in chain.flip_flops().iter().enumerate() {
        assert_eq!(
            sim.state(cell),
            presented[presented.len() - 1 - position],
            "position {position}"
        );
    }

    let at_scan_out = *chain.flip_flops().last().expect("the chain is not empty");
    let mut observed = Vec::new();
    for _ in 0..4 {
        observed.push(sim.state(at_scan_out));
        sim.set(&format!("{SCAN_IN}[0]"), false);
        sim.clock();
    }
    assert_eq!(observed, presented);
}

#[test]
fn signatures_shift_through_unequal_chains_in_the_map_order() {
    let stitched = stitch(&uneven(), 2);
    let map = stitched.chain_map();
    assert_eq!(
        chain_names(&stitched),
        [vec!["c0", "c1", "r0"], vec!["r1", "r2"]]
    );
    let shifts = map.shift_cycles();
    assert_eq!(shifts, 3);
    let signatures: [&[bool]; 2] = [&[true, false, true], &[false, true]];

    let mut sim = Simulator::new(stitched.design(), true);
    sim.set(SCAN_EN, true);
    sim.set("rst", true);
    for edge in 0..shifts {
        for (index, chain) in map.chains().iter().enumerate() {
            // The bit for the flip-flop at position p is presented at
            // edge `shifts - 1 - p`; the earlier edges carry padding.
            let position = shifts - 1 - edge;
            if position < chain.length() {
                sim.set(&format!("{SCAN_IN}[{index}]"), signatures[index][position]);
            }
        }
        sim.clock();
    }
    for (index, chain) in map.chains().iter().enumerate() {
        for (position, &cell) in chain.flip_flops().iter().enumerate() {
            assert_eq!(
                sim.state(cell),
                signatures[index][position],
                "chain {index}, position {position}"
            );
        }
    }

    let mut observed = vec![Vec::new(); map.num_chains()];
    for cycle in 0..shifts {
        for (index, chain) in map.chains().iter().enumerate() {
            if cycle < chain.length() {
                observed[index].push(sim.state(*chain.flip_flops().last().expect("not empty")));
            }
            sim.set(&format!("{SCAN_IN}[{index}]"), false);
        }
        sim.clock();
    }
    let expected: Vec<Vec<bool>> = signatures
        .iter()
        .map(|signature| signature.iter().rev().copied().collect())
        .collect();
    assert_eq!(observed, expected);
}

#[test]
fn every_flip_flop_is_in_one_chain_and_chain_lengths_differ_by_at_most_one() {
    for count in 1..=9 {
        let mut builder = DesignBuilder::new("bank");
        let clk = builder.net("clk");
        builder.add_primary_input(clk);
        let mut expected: Vec<String> = Vec::new();
        for bit in 0..count {
            let name = format!("b{bit:02}");
            let (q, d) = (builder.net(&name), builder.net(&format!("n{bit:02}")));
            builder.add_gate(GateKind::Not, d, &[q]);
            builder.add_flip_flop(&name, d, q, Clock::rising(clk), Reset::None);
            expected.push(name);
        }
        let design = build(builder);
        for chains in 1..=count {
            let stitched = stitch(&design, chains);
            let map = stitched.chain_map();
            assert_eq!(
                map.num_chains(),
                chains,
                "{count} flip-flops, {chains} chains"
            );
            let lengths: Vec<usize> = map.chains().iter().map(Chain::length).collect();
            assert_eq!(lengths.iter().sum::<usize>(), count);
            assert!(
                lengths
                    .windows(2)
                    .all(|pair| pair[0] >= pair[1] && pair[0] - pair[1] <= 1),
                "{count} flip-flops, {chains} chains: {lengths:?}"
            );
            let listed = chain_names(&stitched);
            let mut all: Vec<&str> = listed.iter().flatten().copied().collect();
            all.sort_unstable();
            expected.sort();
            assert_eq!(all, expected, "{count} flip-flops, {chains} chains");
            for chain in listed {
                assert!(chain.windows(2).all(|pair| pair[0] < pair[1]), "{chain:?}");
            }
        }
    }
}

#[test]
fn every_stitched_flip_flop_is_a_plain_rising_edge_one_behind_a_multiplexer() {
    let stitched = stitch(&uneven(), 2);
    let design = stitched.design();
    let netlist = design.netlist();
    let scan_en = netlist.net_id(SCAN_EN).expect("scan_en");
    let clk = netlist.net_id("clk").expect("clk");
    assert_eq!(design.module(), "uneven");
    for cell in netlist.scan_cells() {
        assert_eq!(design.flip_flop(cell).clock(), Clock::rising(clk));
        assert_eq!(design.flip_flop(cell).reset(), Reset::None);
        let d = netlist.pin(netlist.scan_cell(cell).d).net;
        match netlist.driver(d) {
            Driver::Gate(gate) => {
                assert_eq!(netlist.gate(gate).kind(), GateKind::Mux);
                assert_eq!(netlist.gate(gate).inputs()[GateKind::MUX_SELECT], scan_en);
            }
            driver => panic!("the data input of {cell:?} is driven by {driver}"),
        }
    }
}

#[test]
fn the_stitched_design_keeps_its_ports_and_gains_the_scan_ones() {
    let stitched = stitch(&johnson(), 2);
    let netlist = stitched.design().netlist();
    let primary_inputs: Vec<&str> = netlist
        .primary_inputs()
        .iter()
        .map(|&net| netlist.net_name(net))
        .collect();
    assert_eq!(
        primary_inputs,
        ["clk", "rst", "en", "scan_in[0]", "scan_in[1]", SCAN_EN]
    );
    let outputs: Vec<&str> = netlist
        .primary_outputs()
        .iter()
        .map(|&pin| netlist.net_name(netlist.pin(pin).net))
        .collect();
    assert_eq!(outputs, ["hot"]);
}

#[test]
fn generated_nets_never_share_a_name_with_an_existing_one() {
    let design = toggle(|builder, clk, rst, f| {
        let [f_sd, rst_n] = nets(builder, ["f_sd", "rst_n"]);
        builder.add_gate(GateKind::Buf, f_sd, &[f]);
        builder.add_gate(GateKind::Not, rst_n, &[rst]);
        builder.add_primary_output(f_sd);
        (
            Clock::rising(clk),
            Reset::Synchronous {
                net: rst,
                value: false,
            },
        )
    });
    let stitched = stitch(&design, 1);
    let netlist = stitched.design().netlist();
    assert_eq!(
        driver_of(stitched.design(), "f_sd"),
        Driver::Gate(GateId(1))
    );
    assert_eq!(
        driver_of(stitched.design(), "rst_n"),
        Driver::Gate(GateId(2))
    );

    let d = netlist.pin(netlist.scan_cell(ScanCellId(0)).d).net;
    assert_eq!(netlist.net_name(d), "f_sd_1");
    let Driver::Gate(mux) = netlist.driver(d) else {
        panic!("the flip-flop is not fed by a gate");
    };
    let functional = netlist.gate(mux).inputs()[GateKind::MUX_DATA0];
    assert_eq!(netlist.net_name(functional), "f_fd");
    let Driver::Gate(and) = netlist.driver(functional) else {
        panic!("the functional data is not gated");
    };
    assert_eq!(netlist.gate(and).kind(), GateKind::And);
    let inputs = netlist.gate(and).inputs();
    assert_eq!(netlist.net_name(inputs[0]), "d");
    assert_eq!(netlist.net_name(inputs[1]), "rst_n_1");
}

#[test]
fn a_falling_edge_flip_flop_is_diagnosed() {
    let design = toggle(|_, clk, _, _| {
        (
            Clock {
                net: clk,
                edge: ClockEdge::Falling,
            },
            Reset::None,
        )
    });
    assert_eq!(
        diagnostics(&design, 1).reported(),
        [Diagnostic::FallingEdgeClock {
            flip_flop: "f".to_owned(),
            clock: "clk".to_owned(),
        }]
    );
}

#[test]
fn a_second_clock_is_diagnosed_against_the_first() {
    let mut builder = DesignBuilder::new("two_clocks");
    let [clk, clk2] = inputs(&mut builder, ["clk", "clk2"]);
    let [f, g, df, dg] = nets(&mut builder, ["f", "g", "df", "dg"]);
    builder.add_gate(GateKind::Not, df, &[f]);
    builder.add_gate(GateKind::Not, dg, &[g]);
    builder.add_flip_flop("g", dg, g, Clock::rising(clk2), Reset::None);
    builder.add_flip_flop("f", df, f, Clock::rising(clk), Reset::None);
    assert_eq!(
        diagnostics(&build(builder), 1).reported(),
        [Diagnostic::MultipleClocks {
            flip_flop: "g".to_owned(),
            clock: "clk2".to_owned(),
            expected: "clk".to_owned(),
        }]
    );
}

#[test]
fn a_clock_that_is_not_driven_by_a_primary_input_is_diagnosed() {
    let gated = toggle(|builder, clk, en, _| {
        let gated = builder.net("gated");
        builder.add_gate(GateKind::And, gated, &[clk, en]);
        (Clock::rising(gated), Reset::None)
    });
    assert_eq!(
        diagnostics(&gated, 1).reported(),
        [Diagnostic::GatedClock {
            clock: "gated".to_owned(),
            driver: Driver::Gate(GateId(1)),
        }]
    );

    let from_flip_flop = toggle(|builder, clk, rst, _| {
        let a = builder.net("a");
        builder.add_flip_flop("a", rst, a, Clock::rising(clk), Reset::None);
        (Clock::rising(a), Reset::None)
    });
    assert_eq!(
        diagnostics(&from_flip_flop, 1).reported(),
        [
            Diagnostic::MultipleClocks {
                flip_flop: "f".to_owned(),
                clock: "a".to_owned(),
                expected: "clk".to_owned(),
            },
            Diagnostic::GatedClock {
                clock: "a".to_owned(),
                driver: Driver::PseudoPrimaryInput(ScanCellId(0)),
            },
        ]
    );
}

#[test]
fn asynchronous_controls_are_diagnosed() {
    for (value, control) in [(false, "reset"), (true, "set")] {
        let design =
            toggle(|_, clk, rst, _| (Clock::rising(clk), Reset::Asynchronous { net: rst, value }));
        assert_eq!(
            diagnostics(&design, 1).reported(),
            [Diagnostic::AsynchronousControl {
                flip_flop: "f".to_owned(),
                net: "rst".to_owned(),
                value,
            }],
            "{control}"
        );
    }
}

#[test]
fn scan_port_names_already_in_use_are_diagnosed() {
    let design = toggle(|builder, clk, _, f| {
        let [scan_in, scan_out] = nets(builder, ["scan_in", "scan_out"]);
        builder.add_gate(GateKind::Buf, scan_in, &[f]);
        builder.add_gate(GateKind::Buf, scan_out, &[f]);
        builder.add_primary_output(scan_out);
        (Clock::rising(clk), Reset::None)
    });
    assert_eq!(
        diagnostics(&design, 1).reported(),
        [
            Diagnostic::ReservedName {
                name: "scan_in".to_owned()
            },
            Diagnostic::ReservedName {
                name: "scan_out".to_owned()
            },
        ]
    );

    let enable = toggle(|builder, clk, _, f| {
        let scan_en = builder.net(SCAN_EN);
        builder.add_gate(GateKind::And, scan_en, &[f, f]);
        (Clock::rising(clk), Reset::None)
    });
    assert_eq!(
        diagnostics(&enable, 1).reported(),
        [Diagnostic::ReservedName {
            name: "scan_en".to_owned()
        }]
    );
}

#[test]
fn invalid_chain_counts_are_diagnosed() {
    let design = johnson();
    assert_eq!(diagnostics(&design, 0).reported(), [Diagnostic::NoChains]);
    assert_eq!(
        diagnostics(&design, 4).reported(),
        [Diagnostic::TooManyChains {
            requested: 4,
            flip_flops: 3
        }]
    );
    for chains in [1, 2, 3] {
        assert_eq!(design.drc(chains).err(), None, "{chains} chains");
    }
    assert_eq!(
        diagnostics(&build(DesignBuilder::new("empty")), 1).reported(),
        [Diagnostic::NoFlipFlops]
    );
}

#[test]
fn a_flip_flop_name_used_twice_is_diagnosed() {
    let design = toggle(|builder, clk, _, f| {
        let [g, d2] = nets(builder, ["g", "d2"]);
        builder.add_gate(GateKind::Not, d2, &[f]);
        builder.add_flip_flop("f", d2, g, Clock::rising(clk), Reset::None);
        (Clock::rising(clk), Reset::None)
    });
    assert_eq!(
        diagnostics(&design, 1).reported(),
        [Diagnostic::DuplicateFlipFlop {
            name: "f".to_owned()
        }]
    );
}

#[test]
fn names_that_are_not_plain_identifiers_are_diagnosed() {
    let design = toggle(|builder, clk, _, f| {
        let bad = builder.net("not a net");
        builder.add_gate(GateKind::Not, bad, &[f]);
        (Clock::rising(clk), Reset::None)
    });
    assert_eq!(
        diagnostics(&design, 1).reported(),
        [Diagnostic::NotAnIdentifier {
            name: "not a net".to_owned(),
            what: "net",
        }]
    );

    let mut builder = DesignBuilder::new("1bad");
    let clk = builder.net("clk");
    builder.add_primary_input(clk);
    let (q, d) = (builder.net("q"), builder.net("d"));
    builder.add_gate(GateKind::Not, d, &[q]);
    builder.add_flip_flop("cell-1", d, q, Clock::rising(clk), Reset::None);
    assert_eq!(
        diagnostics(&build(builder), 1).reported(),
        [
            Diagnostic::NotAnIdentifier {
                name: "1bad".to_owned(),
                what: "module",
            },
            Diagnostic::NotAnIdentifier {
                name: "cell-1".to_owned(),
                what: "flip-flop",
            },
        ]
    );
}

/// The `toggle` fixture in a module called `module`, with its flip-flop
/// called `flip_flop` and one more net: `extra`, which an inverter drives
/// from `f`.
///
/// Provenance: original construction. `f' = ~f` and `extra = ~f`.
fn named_toggle(module: &str, flip_flop: &str, extra: &str) -> Design {
    let mut builder = DesignBuilder::new(module);
    let [clk, _] = inputs(&mut builder, ["clk", "rst"]);
    let [f, d] = nets(&mut builder, ["f", "d"]);
    builder.add_gate(GateKind::Not, d, &[f]);
    builder.add_primary_output(f);
    let extra = builder.net(extra);
    builder.add_gate(GateKind::Not, extra, &[f]);
    builder.add_flip_flop(flip_flop, d, f, Clock::rising(clk), Reset::None);
    build(builder)
}

#[test]
fn a_net_or_module_named_after_a_verilog_keyword_is_diagnosed() {
    let design = named_toggle("toggle", "f", "wire");
    let Err(found) = design.stitch(1) else {
        panic!("a design with a net called `wire` was stitched");
    };
    assert_eq!(
        found.reported(),
        [Diagnostic::Keyword {
            name: "wire".to_owned(),
            what: "net",
        }]
    );
    assert_eq!(
        found.to_string(),
        "scan design-rule check found 1 problem:\n  - the net `wire` is a Verilog keyword\n"
    );
    assert_eq!(design.drc(1).err(), Some(found));

    let design = named_toggle("module", "f", "spare");
    assert_eq!(
        diagnostics(&design, 1).reported(),
        [Diagnostic::Keyword {
            name: "module".to_owned(),
            what: "module",
        }]
    );
    assert_eq!(
        Diagnostic::Keyword {
            name: "module".to_owned(),
            what: "module",
        }
        .to_string(),
        "the module `module` is a Verilog keyword"
    );
}

#[test]
fn every_verilog_keyword_is_diagnosed_as_a_net_name() {
    assert_eq!(KEYWORDS.len(), 124);
    assert!(
        KEYWORDS.windows(2).all(|pair| pair[0] < pair[1]),
        "the keywords are not in ascending order"
    );
    for keyword in KEYWORDS {
        assert!(is_identifier(keyword));
        assert!(is_keyword(keyword));
        assert_eq!(
            diagnostics(&named_toggle("toggle", "f", keyword), 1).reported(),
            [Diagnostic::Keyword {
                name: keyword.to_owned(),
                what: "net",
            }],
            "{keyword}"
        );
    }
}

#[test]
fn only_a_whole_lowercase_keyword_is_diagnosed() {
    for name in [
        "Wire", "WIRE", "wire_1", "modul", "module_", "alwaysx", "uwire_n", "wi",
    ] {
        assert!(!is_keyword(name), "{name}");
    }

    let verilog = stitch(&named_toggle("Wire", "wire", "wire_1"), 1).verilog();
    assert!(verilog.starts_with("module Wire (\n"), "{verilog}");
    assert!(verilog.contains("  wire wire_1;\n"), "{verilog}");
    assert!(
        verilog.contains("  wire wire_sd;\n"),
        "a flip-flop may be named after a keyword: {verilog}"
    );
    assert!(verilog.contains("  assign wire_1 = ~f;\n"), "{verilog}");
}

#[test]
fn keyword_problems_are_reported_name_by_name() {
    let mut builder = DesignBuilder::new("module");
    let clk = builder.net("clk");
    builder.add_primary_input(clk);
    let (q, d) = (builder.net("q"), builder.net("d"));
    builder.add_gate(GateKind::Not, d, &[q]);
    for name in ["always", "fine", "begin", "not a net", "case"] {
        let net = builder.net(name);
        builder.add_gate(GateKind::Buf, net, &[q]);
    }
    builder.add_flip_flop("wire", d, q, Clock::rising(clk), Reset::None);
    assert_eq!(
        diagnostics(&build(builder), 1).reported(),
        [
            Diagnostic::Keyword {
                name: "module".to_owned(),
                what: "module",
            },
            Diagnostic::Keyword {
                name: "always".to_owned(),
                what: "net",
            },
            Diagnostic::Keyword {
                name: "begin".to_owned(),
                what: "net",
            },
            Diagnostic::NotAnIdentifier {
                name: "not a net".to_owned(),
                what: "net",
            },
            Diagnostic::Keyword {
                name: "case".to_owned(),
                what: "net",
            },
        ]
    );
}

#[test]
fn diagnostics_are_bounded_and_say_how_many_are_missing() {
    let mut builder = DesignBuilder::new("bank");
    let [clk, rst] = inputs(&mut builder, ["clk", "rst"]);
    for bit in 0..40 {
        let (q, d) = (
            builder.net(&format!("q{bit:02}")),
            builder.net(&format!("d{bit:02}")),
        );
        builder.add_gate(GateKind::Not, d, &[q]);
        builder.add_flip_flop(
            &format!("f{bit:02}"),
            d,
            q,
            Clock::rising(clk),
            Reset::Asynchronous {
                net: rst,
                value: false,
            },
        );
    }
    let found = diagnostics(&build(builder), 1);
    let hidden = 40 - MAX_REPORTED_DIAGNOSTICS;
    assert_eq!(found.total(), 40);
    assert_eq!(found.reported().len(), MAX_REPORTED_DIAGNOSTICS);
    assert_eq!(found.truncated(), hidden);
    let text = found.to_string();
    assert!(
        text.starts_with("scan design-rule check found 40 problems"),
        "{text}"
    );
    assert!(
        text.ends_with(&format!("and {hidden} more not shown\n")),
        "{text}"
    );
    assert!(text.contains("flip-flop `f00`"), "{text}");
    assert!(!text.contains("f39"), "{text}");
}

#[test]
fn a_design_that_fails_the_check_yields_no_artifacts() {
    let design = toggle(|_, clk, rst, _| {
        (
            Clock::rising(clk),
            Reset::Asynchronous {
                net: rst,
                value: false,
            },
        )
    });
    let Err(found) = design.stitch(1) else {
        panic!("a design with an asynchronous reset was stitched");
    };
    assert_eq!(
        found.reported(),
        [Diagnostic::AsynchronousControl {
            flip_flop: "f".to_owned(),
            net: "rst".to_owned(),
            value: false,
        }]
    );
    assert!(design.drc(1).is_err());
}

#[test]
fn the_chain_map_is_the_same_whatever_the_declaration_order() {
    let (a, b) = (stitch(&uneven(), 2), stitch(&uneven_backwards(), 2));
    assert_eq!(a.chain_map(), b.chain_map());
    assert_eq!(a.chain_map_json(), b.chain_map_json());
    assert_eq!(a.chain_map_json(), stitch(&uneven(), 2).chain_map_json());
    assert_ne!(a.verilog(), b.verilog());
}

#[test]
fn both_entry_points_report_the_same_problems() {
    let invalid = [
        (
            "a falling clock edge",
            toggle(|_, clk, _, _| {
                (
                    Clock {
                        net: clk,
                        edge: ClockEdge::Falling,
                    },
                    Reset::None,
                )
            }),
            1,
        ),
        (
            "an asynchronous control",
            toggle(|_, clk, rst, _| {
                (
                    Clock::rising(clk),
                    Reset::Asynchronous {
                        net: rst,
                        value: true,
                    },
                )
            }),
            1,
        ),
        (
            "a flip-flop name used twice",
            toggle(|builder, clk, _, f| {
                let [g, d2] = nets(builder, ["g", "d2"]);
                builder.add_gate(GateKind::Not, d2, &[f]);
                builder.add_flip_flop("f", d2, g, Clock::rising(clk), Reset::None);
                (Clock::rising(clk), Reset::None)
            }),
            1,
        ),
        (
            "a net named after a keyword",
            named_toggle("toggle", "f", "wire"),
            1,
        ),
        (
            "a module that is not an identifier",
            named_toggle("1bad", "f", "extra"),
            1,
        ),
        ("no flip-flop", build(DesignBuilder::new("empty")), 1),
        ("no chain", johnson(), 0),
        ("too many chains", johnson(), 4),
    ];
    for (what, design, chains) in invalid {
        let Err(found) = design.drc(chains) else {
            panic!("{what} passed the check");
        };
        assert!(!found.is_empty(), "{what}");
        assert_eq!(design.stitch(chains), Err(found), "{what}");
    }
}

#[test]
fn insertion_follows_the_validated_order() {
    let design = uneven_backwards();
    let declared: Vec<&str> = design
        .netlist()
        .scan_cells()
        .map(|cell| design.flip_flop(cell).name())
        .collect();
    assert_eq!(declared, ["r2", "c1", "r1", "c0", "r0"]);
    for chains in 1..=5 {
        let order = drc::validate(&design, chains).expect("the design is stitchable");
        assert_eq!(
            names(&design, &order),
            ["c0", "c1", "r0", "r1", "r2"],
            "{chains} chains"
        );
        let stitched = stitch(&design, chains);
        assert_eq!(stitched.chain_map().num_chains(), chains);
        let stitched_order: Vec<&str> = chain_names(&stitched).into_iter().flatten().collect();
        assert_eq!(
            stitched_order,
            ["c0", "c1", "r0", "r1", "r2"],
            "{chains} chains"
        );
    }
}

#[test]
fn the_chain_map_json_lists_each_chain_from_scan_in_to_scan_out() {
    let stitched = stitch(&johnson(), 2);
    assert_eq!(
        stitched.chain_map_json(),
        r#"{
  "schema": "dft-atpg/scan-chain-map/1",
  "module": "johnson",
  "clock": "clk",
  "scan_en": "scan_en",
  "num_flops": 3,
  "num_chains": 2,
  "shift_cycles": 2,
  "chains": [
    {
      "index": 0,
      "scan_in": "scan_in[0]",
      "scan_out": "scan_out[0]",
      "length": 2,
      "flops": [
        "j0",
        "j1"
      ],
      "first_shift_in": "j0",
      "first_shift_out": "j1"
    },
    {
      "index": 1,
      "scan_in": "scan_in[1]",
      "scan_out": "scan_out[1]",
      "length": 1,
      "flops": [
        "j2"
      ],
      "first_shift_in": "j2",
      "first_shift_out": "j2"
    }
  ]
}
"#
    );
}

#[test]
fn the_verilog_stitches_each_flip_flop_and_declares_the_scan_ports() {
    let design = toggle(|_, clk, _, _| (Clock::rising(clk), Reset::None));
    assert_eq!(
        stitch(&design, 1).verilog(),
        r#"module toggle (
  input wire clk,
  input wire rst,
  output reg f,
  input wire [0:0] scan_in,
  output wire [0:0] scan_out,
  input wire scan_en
);
  wire d;
  wire f_sd;

  assign d = ~f;
  assign f_sd = scan_en ? scan_in[0] : d;

  always @(posedge clk) begin
    f <= f_sd;
  end

  assign scan_out[0] = f;

endmodule
"#
    );
}

#[test]
fn the_verilog_folds_a_synchronous_reset_into_the_functional_data() {
    assert_eq!(
        stitch(&sticky_flag(), 1).verilog(),
        r#"module sticky_flag (
  input wire clk,
  input wire set,
  input wire run,
  output reg flag,
  input wire [0:0] scan_in,
  output wire [0:0] scan_out,
  input wire scan_en
);
  wire d;
  wire flag_fd;
  wire flag_sd;

  assign d = flag & run;
  assign flag_fd = d | set;
  assign flag_sd = scan_en ? scan_in[0] : flag_fd;

  always @(posedge clk) begin
    flag <= flag_sd;
  end

  assign scan_out[0] = flag;

endmodule
"#
    );
}

#[test]
fn a_net_that_is_both_an_input_and_an_output_becomes_an_inout_port() {
    let mut builder = DesignBuilder::new("pass");
    let [clk, a] = inputs(&mut builder, ["clk", "a"]);
    let [q, d] = nets(&mut builder, ["q", "d"]);
    builder.add_gate(GateKind::And, d, &[q, a]);
    builder.add_flip_flop("q", d, q, Clock::rising(clk), Reset::None);
    builder.add_primary_output(a);
    builder.add_primary_output(q);
    let verilog = stitch(&build(builder), 1).verilog();
    assert!(
        verilog.contains("  input wire clk,\n  inout wire a,\n  output reg q,\n"),
        "{verilog}"
    );
    assert!(
        verilog.contains("  always @(posedge clk) begin\n    q <= q_sd;\n  end\n"),
        "{verilog}"
    );
}
