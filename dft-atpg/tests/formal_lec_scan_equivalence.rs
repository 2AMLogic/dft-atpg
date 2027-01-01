//! Proves that scan insertion keeps the function of a design, with
//! `formal-lec` as a judge outside this crate.
//!
//! Provenance: original construction. The circuits are the fixtures of
//! `src/scan/tests.rs`, wired here again by hand from the equations in
//! their doc comments because that module is private to the crate.
//! `fixtures/scan_lec.lib` is written from the published Liberty syntax.
//! Oracle: `formal-lec` at the commit `scripts/setup-formal-lec.sh` pins,
//! the repository having no tag, release or version flag to cite, run as
//! an external black-box binary with `formal-lec comb --gold gold.v --gate
//! gate.v --gold-lib scan_lec.lib --gate-lib scan_lec.lib`. The verdict is
//! read from the one JSON line the program prints. What it reads is written
//! to a temporary directory and deleted; none of it is committed.
//!
//! # The netlists
//!
//! Both sides are written here from the [`Design`] API, flat: one module,
//! and no instance but the flip-flops.
//!
//! - Every primitive gate is one Boolean `assign`. The reader takes the
//!   bitwise operators only, so a multiplexer is
//!   `(data0 & ~select) | (data1 & select)`.
//! - Every flip-flop is one instance of `DFF`, named after the flip-flop:
//!   `formal-lec` names a state element after its instance and matches the
//!   key points of the two sides by name. The reader refuses a net and an
//!   instance that share a name, and most fixtures name a flip-flop after
//!   its output net, so such a flip-flop is instantiated as `<name>_ff`,
//!   then `<name>_ff_1`, and so on, by the same rule on every side.
//! - A synchronous reset is folded into the data ahead of the flip-flop, as
//!   [`Reset::Synchronous`] defines it: `d & ~rst` for a reset to 0 and
//!   `d | rst` for a reset to 1, on a net `<name>_fd`, or the first of
//!   `<name>_fd_1`, ... that is free. Both the original and the stitched
//!   design are written this way, so a control the stitcher leaves on a
//!   flip-flop is part of what is compared. A falling-edge clock or an
//!   asynchronous reset has no such form and fails the test.
//! - The ports of the stitched design are checked before it is written: its
//!   inputs are the original ones, `scan_in` and `scan_en`, and its outputs
//!   the original ones. `scan_out` is not a port of the [`Design`]; it is
//!   written from the chain map.
//!
//! # What is checked
//!
//! Checks 1 and 2 run on [`proved_fixtures`]: the list of [`fixtures`], the
//! shift register of four stages on one chain, and the `bank` of every size
//! from 1 to 9 flip-flops in every number of chains up to its size. The other
//! circuits are compared in the numbers of chains [`fixtures`] gives, not in
//! every number a unit test stitches them into. The mutants of 3 are made
//! from [`fixtures`].
//!
//! `comb` compares, for every assignment of the primary inputs and of the
//! state elements, every primary output and the next state of every
//! matched flip-flop. It is a one-step statement and unrolls no time.
//!
//! 1. **The function with scan disabled.** The original design against the
//!    stitched one with `scan_en` tied to 0 inside the netlist and
//!    `scan_out` left out. Both sides have the ports of the original design
//!    and `scan_in`, which the original does not read and which stays free,
//!    so scan data cannot reach the function.
//! 2. **The shift order.** The stitched design with `scan_en` tied to 1
//!    against a reference built from the chain map alone: the flip-flop at
//!    position `p` of chain `k` reads the output of the one at `p - 1`, the
//!    first reads `scan_in[k]` and the last drives `scan_out[k]`. The ports
//!    are the original inputs, which the reference declares and does not
//!    read, and the scan ports. The original outputs are internal wires on
//!    the stitched side: the check is about the next state and `scan_out`.
//! 3. **Two mutants are rejected** with `non_equivalent`: the stitched
//!    netlist with the data inputs of the scan multiplexer of the first
//!    flip-flop of chain 0 exchanged, under 1, and the one with the first
//!    two positions of the chain exchanged, under 2. The second passes 1,
//!    since the chain order is invisible while scan is disabled. The
//!    exchange needs a third position after the two, so it is made on one
//!    chain, and the fixtures of one flip-flop are left out.
//!
//! # What it does not cover
//!
//! - [`Stitched::verilog`] is not checked. It writes a flip-flop as a
//!   clocked `always` block, outside what the reader takes, so the
//!   netlists come from the [`Design`] API and not from that text.
//! - The clock is compared only as the net each flip-flop reads; no timing
//!   is modelled, and the sequential checker of `formal-lec` is not run.
//! - Two fixtures of `src/scan/tests.rs` that stitch are left out, because
//!   the reader cannot take them: `pass`, whose port `a` is both an input
//!   and an output (`inout`), and the `named_toggle` whose flip-flop is
//!   called `wire`, a reserved word that cannot name an instance.
//!
//! # When it runs
//!
//! Whenever `formal-lec` is on `PATH`, which [`oracle::available_probing`]
//! asks by running `formal-lec --help`. With `DFT_ATPG_REQUIRE_ORACLES` set,
//! a missing binary fails the test. Otherwise the tests pass without a
//! comparison, after one line on standard error that names the binary.

use std::collections::{HashMap, HashSet};
use std::fs::File;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use dft_atpg::fault::{Driver, GateId, GateKind, NetId, ScanCellId};
use dft_atpg::scan::{
    Clock, ClockEdge, Design, DesignBuilder, Reset, Stitched, SCAN_EN, SCAN_IN, SCAN_OUT,
};

#[allow(dead_code)]
#[path = "common/oracle.rs"]
mod oracle;

/// The program of the oracle, as it is launched.
const PROGRAM: &str = "formal-lec";

/// How long one `formal-lec` process may run before the test gives up on
/// it. The bound is there to stop a process that hangs, not one that works.
const BUDGET: Duration = Duration::from_secs(60);

/// The Liberty library of every netlist, the committed fixture.
const LIBRARY: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/scan_lec.lib");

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

/// Builds a design that must be valid.
fn build(builder: DesignBuilder) -> Design {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

/// Stitches a design that must be stitchable into `chains` chains.
fn stitch(design: &Design, chains: usize) -> Stitched {
    design
        .stitch(chains)
        .unwrap_or_else(|error| panic!("a stitchable design was rejected: {error}"))
}

/// A three-bit Johnson counter with enable, synchronous reset and a decode.
///
/// Provenance: original construction. `(q0, q1, q2)` steps
/// `q0' = en ? ~q2 : q0`, `q1' = en ? q0 : q1`, `q2' = en ? q1 : q2` while
/// `rst` is 0 and becomes `000` while `rst` is 1; `hot = q0 ~q2`.
/// Flip-flops `j0`, `j1` and `j2`.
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
/// Provenance: original construction. `flag' = set ? 1 : flag · run`.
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

/// A design whose one flip-flop `f` holds its own complement, `f' = ~f`.
/// With `reset`, the flip-flop has a synchronous reset to 0 on `rst`, the
/// design already holds nets called `f_sd` and `rst_n`, and a buffer
/// drives a second output from `f`, so the nets the stitcher generates
/// take a suffix.
///
/// Provenance: original construction.
fn toggle(reset: bool) -> Design {
    let mut builder = DesignBuilder::new("toggle");
    let [clk, rst] = inputs(&mut builder, ["clk", "rst"]);
    let [f, d] = nets(&mut builder, ["f", "d"]);
    builder.add_gate(GateKind::Not, d, &[f]);
    builder.add_primary_output(f);
    let reset = if reset {
        let [f_sd, rst_n] = nets(&mut builder, ["f_sd", "rst_n"]);
        builder.add_gate(GateKind::Buf, f_sd, &[f]);
        builder.add_gate(GateKind::Not, rst_n, &[rst]);
        builder.add_primary_output(f_sd);
        Reset::Synchronous {
            net: rst,
            value: false,
        }
    } else {
        Reset::None
    };
    builder.add_flip_flop("f", d, f, Clock::rising(clk), reset);
    build(builder)
}

/// `count` flip-flops without reset, each holding its own complement.
///
/// Provenance: original construction. `b{i}' = ~b{i}`; no primary output.
fn bank(count: usize) -> Design {
    let mut builder = DesignBuilder::new("bank");
    let [clk] = inputs(&mut builder, ["clk"]);
    for bit in 0..count {
        let name = format!("b{bit:02}");
        let (q, d) = (builder.net(&name), builder.net(&format!("n{bit:02}")));
        builder.add_gate(GateKind::Not, d, &[q]);
        builder.add_flip_flop(&name, d, q, Clock::rising(clk), Reset::None);
    }
    build(builder)
}

/// The fixtures that stitch and that the reader takes, with the number of
/// chains each is stitched into; the module documentation names those left
/// out. A design that fails the design-rule check has nothing to stitch.
fn fixtures() -> Vec<(&'static str, Design, usize)> {
    vec![
        ("Johnson counter", johnson(), 2),
        ("sticky flag", sticky_flag(), 1),
        ("shift register", shift_register(5), 3),
        ("uneven", uneven(), 2),
        ("uneven backwards", uneven_backwards(), 2),
        ("toggle", toggle(false), 1),
        ("toggle with a synchronous reset", toggle(true), 1),
        ("bank", bank(9), 4),
    ]
}

/// What the two proofs run on: [`fixtures`], the shift register of four
/// stages, and every other size and chain count of `bank` up to nine
/// flip-flops.
fn proved_fixtures() -> Vec<(String, Design, usize)> {
    let mut proved: Vec<(String, Design, usize)> = fixtures()
        .into_iter()
        .map(|(name, design, chains)| (name.to_owned(), design, chains))
        .collect();
    proved.push(("shift register of 4".to_owned(), shift_register(4), 1));
    for count in 1..=9 {
        for chains in 1..=count {
            // `fixtures` already holds nine flip-flops in four chains.
            if (count, chains) != (9, 4) {
                proved.push((format!("bank of {count}"), bank(count), chains));
            }
        }
    }
    proved
}

/// `base` when no name in `taken` is it, and otherwise the first of
/// `base_1`, `base_2`, ... that is; the name is then taken.
fn fresh(taken: &mut HashSet<String>, base: &str) -> String {
    let mut name = base.to_owned();
    let mut count = 0;
    while !taken.insert(name.clone()) {
        count += 1;
        name = format!("{base}_{count}");
    }
    name
}

/// The `DFF` instance of every flip-flop of a design, by flip-flop name.
///
/// A flip-flop is instantiated under its own name unless a net of the
/// design already has it, because the reader refuses a net and an instance
/// that share a name; then it is the first of `<name>_ff`, `<name>_ff_1`,
/// ... that no net and no flip-flop has. Every side of every comparison is
/// written from the one set made for the design before scan, so the state
/// elements of two sides match.
type Instances = HashMap<String, String>;

/// The instance names of `design`, the design before scan.
fn instances(design: &Design) -> Instances {
    let netlist = design.netlist();
    let nets: HashSet<String> = netlist
        .nets()
        .map(|net| netlist.net_name(net).to_owned())
        .collect();
    let mut taken = nets.clone();
    taken.extend(design.flip_flops().iter().map(|f| f.name().to_owned()));
    design
        .flip_flops()
        .iter()
        .map(|flip_flop| {
            let base = flip_flop.name();
            let name = if nets.contains(base) {
                fresh(&mut taken, &format!("{base}_ff"))
            } else {
                base.to_owned()
            };
            (base.to_owned(), name)
        })
        .collect()
}

/// The `DFF` instance of the flip-flop called `name`.
fn instance<'a>(names: &'a Instances, name: &str) -> &'a str {
    &names[name]
}

/// The expression of one gate over `operands`, in pin order, in the subset
/// of IEEE 1364 the reader takes: what [`GateKind::verilog_expression`]
/// writes, but a multiplexer as `(data0 & ~select) | (data1 & select)`.
fn expression(kind: GateKind, operands: &[&str]) -> String {
    match kind {
        GateKind::Mux => format!(
            "({} & ~{}) | ({} & {})",
            operands[GateKind::MUX_DATA0],
            operands[GateKind::MUX_SELECT],
            operands[GateKind::MUX_DATA1],
            operands[GateKind::MUX_SELECT]
        ),
        kind => kind.verilog_expression(operands),
    }
}

/// One `assign` per gate of `design`, in declaration order.
fn assigns(design: &Design) -> String {
    let netlist = design.netlist();
    let mut text = String::new();
    for gate in netlist.gates() {
        let view = netlist.gate(gate);
        let operands: Vec<&str> = view
            .inputs()
            .iter()
            .map(|&net| netlist.net_name(net))
            .collect();
        text.push_str(&format!(
            "  assign {} = {};\n",
            netlist.net_name(view.output()),
            expression(view.kind(), &operands)
        ));
    }
    text
}

/// The flip-flops of `design` as `DFF` instances, preceded by the logic of
/// their synchronous resets: the data is folded with the reset on a net
/// `<name>_fd` of its own. Every control of a flip-flop is written, or the
/// test fails for one a `DFF` cannot express.
fn flip_flops(design: &Design, names: &Instances) -> String {
    let netlist = design.netlist();
    let mut taken: HashSet<String> = netlist
        .nets()
        .map(|net| netlist.net_name(net).to_owned())
        .collect();
    taken.extend(names.values().cloned());
    let mut folds = String::new();
    let mut instances = String::new();
    for cell in netlist.scan_cells() {
        let flip_flop = design.flip_flop(cell);
        assert_eq!(
            flip_flop.clock().edge,
            ClockEdge::Rising,
            "{}: a `DFF` samples on the rising edge",
            flip_flop.name()
        );
        let data = netlist.net_name(netlist.pin(netlist.scan_cell(cell).d).net);
        let data = match flip_flop.reset() {
            Reset::None => data.to_owned(),
            Reset::Synchronous { net, value } => {
                let reset = netlist.net_name(net);
                let folded = fresh(&mut taken, &format!("{}_fd", flip_flop.name()));
                let joined = if value {
                    format!("{data} | {reset}")
                } else {
                    format!("{data} & ~{reset}")
                };
                folds.push_str(&format!("  wire {folded};\n"));
                folds.push_str(&format!("  assign {folded} = {joined};\n"));
                folded
            }
            Reset::Asynchronous { .. } => {
                panic!("{}: a `DFF` has no asynchronous control", flip_flop.name())
            }
        };
        instances.push_str(&format!(
            "  DFF {} (.D({data}), .CK({}), .Q({}));\n",
            instance(names, flip_flop.name()),
            netlist.net_name(flip_flop.clock().net),
            netlist.net_name(netlist.scan_cell(cell).q)
        ));
    }
    folds + &instances
}

/// The names of the primary inputs of `design`, in port order.
fn input_names(design: &Design) -> Vec<&str> {
    let netlist = design.netlist();
    netlist
        .primary_inputs()
        .iter()
        .map(|&net| netlist.net_name(net))
        .collect()
}

/// The names of the primary outputs of `design`, in port order.
fn output_names(design: &Design) -> Vec<&str> {
    let netlist = design.netlist();
    netlist
        .primary_outputs()
        .iter()
        .map(|&pin| netlist.net_name(netlist.pin(pin).net))
        .collect()
}

/// The port list of a module from `ports`, one per line.
fn port_list(ports: &[String]) -> String {
    let last = ports.len() - 1;
    ports
        .iter()
        .enumerate()
        .map(|(index, port)| format!("  {port}{}\n", if index == last { "" } else { "," }))
        .collect()
}

/// One module called `name`.
fn module(name: &str, ports: &str, body: &str) -> String {
    format!("module {name} (\n{ports});\n{body}endmodule\n")
}

/// `design` before scan: its own ports, then the `scan_in` of `chains`
/// chains, which nothing reads, its gates, and its flip-flops.
fn before_scan(design: &Design, names: &Instances, chains: usize) -> String {
    let netlist = design.netlist();
    let input_names = input_names(design);
    let output_names = output_names(design);
    let mut ports: Vec<String> = input_names
        .iter()
        .map(|name| format!("input wire {name}"))
        .collect();
    ports.push(format!("input wire [{}:0] {SCAN_IN}", chains - 1));
    ports.extend(
        output_names
            .iter()
            .map(|name| format!("output wire {name}")),
    );
    let mut wires = String::new();
    for net in netlist.nets() {
        let name = netlist.net_name(net);
        if input_names.contains(&name) || output_names.contains(&name) {
            continue;
        }
        wires.push_str(&format!("  wire {name};\n"));
    }
    let body = [wires, assigns(design), flip_flops(design, names)].concat();
    module(design.module(), &port_list(&ports), &body)
}

/// The stitched design `logic`, which is the one `stitched` holds or a
/// copy of it with gates rewired, with `scan_en` tied to `scan_en`.
/// `original` names the ports, which `logic` is checked to have.
///
/// With scan disabled, the ports are those of the original design and
/// `scan_in`: `scan_en` is tied to 0 inside the netlist and `scan_out` is
/// not written. With scan enabled, the ports are the original inputs and
/// the scan ports, and the original outputs stay internal wires.
fn after_scan(
    original: &Design,
    names: &Instances,
    stitched: &Stitched,
    logic: &Design,
    scan_en: bool,
) -> String {
    let netlist = logic.netlist();
    let chains = stitched.chain_map().num_chains();
    let last = chains - 1;
    let original_inputs = input_names(original);
    let output_names = output_names(original);
    let mut expected: Vec<String> = original_inputs.iter().map(|&n| n.to_owned()).collect();
    expected.extend((0..chains).map(|index| format!("{SCAN_IN}[{index}]")));
    expected.push(SCAN_EN.to_owned());
    assert_eq!(
        self::input_names(logic),
        expected,
        "the primary inputs of the stitched design"
    );
    assert_eq!(
        self::output_names(logic),
        output_names,
        "the primary outputs of the stitched design"
    );
    let mut ports: Vec<String> = original_inputs
        .iter()
        .map(|name| format!("input wire {name}"))
        .collect();
    ports.push(format!("input wire [{last}:0] {SCAN_IN}"));
    if scan_en {
        ports.push(format!("output wire [{last}:0] {SCAN_OUT}"));
    } else {
        ports.extend(
            output_names
                .iter()
                .map(|name| format!("output wire {name}")),
        );
    }
    let is_output = |net: NetId| !scan_en && output_names.contains(&netlist.net_name(net));
    let scan_in_prefix = format!("{SCAN_IN}[");
    let mut declarations = String::new();
    declarations.push_str(&format!("  wire {SCAN_EN};\n"));
    for net in netlist.nets() {
        let name = netlist.net_name(net);
        if original_inputs.contains(&name)
            || is_output(net)
            || name == SCAN_EN
            || name.starts_with(&scan_in_prefix)
        {
            continue;
        }
        declarations.push_str(&format!("  wire {name};\n"));
    }
    let tie = format!(
        "  assign {SCAN_EN} = {};\n",
        if scan_en { "1'b1" } else { "1'b0" }
    );
    let cell_of = |name: &str| {
        netlist
            .scan_cells()
            .find(|&cell| logic.flip_flop(cell).name() == name)
            .unwrap_or_else(|| panic!("no flip-flop called {name}"))
    };
    let mut outputs = String::new();
    if scan_en {
        for chain in stitched.chain_map().chains() {
            let last_cell = *chain.flip_flops().last().expect("a chain has a flip-flop");
            let name = stitched.design().flip_flop(last_cell).name();
            outputs.push_str(&format!(
                "  assign {SCAN_OUT}[{}] = {};\n",
                chain.index(),
                netlist.net_name(netlist.scan_cell(cell_of(name)).q)
            ));
        }
    }
    let body = [
        declarations,
        tie,
        assigns(logic),
        flip_flops(logic, names),
        outputs,
    ]
    .concat();
    module(logic.module(), &port_list(&ports), &body)
}

/// A netlist built from the chain map of `stitched` alone: the flip-flop
/// at position `p` of chain `k` reads the output of the one at `p - 1`,
/// the first reads `scan_in[k]` and the last drives `scan_out[k]`. The
/// ports are the primary inputs of `original`, which nothing reads, and
/// the scan ports. The output nets keep the names they have in `original`.
fn chain_reference(original: &Design, names: &Instances, stitched: &Stitched) -> String {
    let before = original.netlist();
    let chains = stitched.chain_map().num_chains();
    let last = chains - 1;
    let clock = original
        .flip_flop(
            before
                .scan_cells()
                .next()
                .expect("a design has a flip-flop"),
        )
        .clock()
        .net;
    let output_of = |name: &str| {
        before
            .scan_cells()
            .map(|cell| (original.flip_flop(cell).name(), before.scan_cell(cell).q))
            .find(|(flip_flop, _)| *flip_flop == name)
            .map(|(_, q)| before.net_name(q).to_owned())
            .unwrap_or_else(|| panic!("no flip-flop called {name}"))
    };
    let mut ports: Vec<String> = before
        .primary_inputs()
        .iter()
        .map(|&net| format!("input wire {}", before.net_name(net)))
        .collect();
    ports.push(format!("input wire [{last}:0] {SCAN_IN}"));
    ports.push(format!("output wire [{last}:0] {SCAN_OUT}"));
    let mut wires = String::new();
    let mut instances = String::new();
    let mut outputs = String::new();
    for chain in stitched.chain_map().chains() {
        let mut source = format!("{SCAN_IN}[{}]", chain.index());
        for &cell in chain.flip_flops() {
            let name = stitched.design().flip_flop(cell).name();
            let q = output_of(name);
            wires.push_str(&format!("  wire {q};\n"));
            instances.push_str(&format!(
                "  DFF {} (.D({source}), .CK({}), .Q({q}));\n",
                instance(names, name),
                before.net_name(clock)
            ));
            source = q;
        }
        outputs.push_str(&format!(
            "  assign {SCAN_OUT}[{}] = {source};\n",
            chain.index()
        ));
    }
    let body = [wires, instances, outputs].concat();
    module(stitched.design().module(), &port_list(&ports), &body)
}

/// `design` again, with the inputs of each gate `edits` lists replaced.
/// Every net, gate, port and flip-flop keeps its name and its place.
fn rewired(design: &Design, edits: &[(GateId, &[NetId])]) -> Design {
    let netlist = design.netlist();
    let mut builder = DesignBuilder::new(design.module());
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
        let replaced = edits
            .iter()
            .find(|(id, _)| *id == gate)
            .map(|(_, inputs)| *inputs);
        let inputs: Vec<NetId> = replaced
            .unwrap_or(view.inputs())
            .iter()
            .map(|&net| keep(net))
            .collect();
        builder.add_gate(view.kind(), keep(view.output()), &inputs);
    }
    for cell in netlist.scan_cells() {
        let flip_flop = design.flip_flop(cell);
        builder.add_flip_flop(
            flip_flop.name(),
            keep(netlist.pin(netlist.scan_cell(cell).d).net),
            keep(netlist.scan_cell(cell).q),
            flip_flop.clock(),
            flip_flop.reset(),
        );
    }
    build(builder)
}

/// The scan multiplexer of the flip-flop `cell` of `stitched`: the gate
/// that drives its data input.
fn multiplexer(stitched: &Stitched, cell: ScanCellId) -> GateId {
    let netlist = stitched.design().netlist();
    let Driver::Gate(gate) = netlist.driver(netlist.pin(netlist.scan_cell(cell).d).net) else {
        panic!(
            "no gate drives the data input of {}",
            stitched.design().flip_flop(cell).name()
        )
    };
    assert_eq!(
        netlist.gate(gate).kind(),
        GateKind::Mux,
        "the gate before a stitched flip-flop is its scan multiplexer"
    );
    gate
}

/// `stitched` again with the two data inputs of the scan multiplexer of
/// the flip-flop `cell` exchanged.
fn swapped_multiplexer(stitched: &Stitched, cell: ScanCellId) -> Design {
    let netlist = stitched.design().netlist();
    let gate = multiplexer(stitched, cell);
    let inputs = netlist.gate(gate).inputs();
    let [data0, data1, select] = [inputs[0], inputs[1], inputs[2]];
    rewired(stitched.design(), &[(gate, &[data1, data0, select])])
}

/// `stitched` again with the flip-flops at positions `first` and `second`
/// of chain `chain` exchanged: each reads the scan input the other read,
/// and the flip-flop after `second` reads the output of the one that was
/// at `first`. `second` is not the last position of the chain, so
/// `scan_out` keeps the flip-flop the chain map names.
fn exchanged_positions(stitched: &Stitched, chain: usize, first: usize, second: usize) -> Design {
    let netlist = stitched.design().netlist();
    let flip_flops = stitched.chain_map().chains()[chain].flip_flops();
    assert!(
        second + 1 < flip_flops.len(),
        "the second position is not the last"
    );
    let (a, b, c) = (
        flip_flops[first],
        flip_flops[second],
        flip_flops[second + 1],
    );
    let (a_mux, b_mux, c_mux) = (
        multiplexer(stitched, a),
        multiplexer(stitched, b),
        multiplexer(stitched, c),
    );
    let inputs = |gate: GateId| netlist.gate(gate).inputs().to_vec();
    let (a_in, b_in, c_in) = (inputs(a_mux), inputs(b_mux), inputs(c_mux));
    let q_of = |cell: ScanCellId| netlist.scan_cell(cell).q;
    rewired(
        stitched.design(),
        &[
            (a_mux, &[a_in[0], q_of(b), a_in[2]]),
            (b_mux, &[b_in[0], a_in[1], b_in[2]]),
            (c_mux, &[c_in[0], q_of(a), c_in[2]]),
        ],
    )
}

/// What one comparison said.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Verdict {
    Equivalent,
    NonEquivalent,
    Unknown,
}

/// Why a comparison has no verdict to report. Each fails the test that
/// asked for the comparison.
#[derive(Debug)]
enum Failure {
    /// The binary could not be launched, or could not be waited for.
    Launch(std::io::Error),
    /// The process was still running when its budget ran out. It was killed.
    Timeout,
}

/// Counts the directories the process makes for its comparisons.
static COMPARISONS: AtomicUsize = AtomicUsize::new(0);

/// A directory of its own for one comparison, under the temporary
/// directory Cargo gives the integration tests.
fn scratch() -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!(
        "formal-lec-{}-{}",
        std::process::id(),
        COMPARISONS.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("create a directory for the comparison");
    dir
}

/// Runs `formal-lec comb` on the files of `dir` until it exits or
/// [`BUDGET`] runs out, and returns its exit status with what it wrote.
/// Each stream goes to its own file, so a process that writes much never
/// waits for a reader. A process out of budget is killed.
fn run(dir: &Path) -> Result<Output, Failure> {
    let report = dir.join("report.json");
    let diagnostics = dir.join("formal-lec.log");
    // The child keeps this process's working directory, so a relative entry
    // of `PATH` leads to the program the availability probe ran.
    let mut child = Command::new(PROGRAM)
        .arg("comb")
        .arg("--gold")
        .arg(dir.join("gold.v"))
        .arg("--gate")
        .arg(dir.join("gate.v"))
        .args(["--gold-lib", LIBRARY, "--gate-lib", LIBRARY])
        .stdin(Stdio::null())
        .stdout(File::create(&report).expect("create the report file"))
        .stderr(File::create(&diagnostics).expect("create the diagnostics file"))
        .spawn()
        .map_err(Failure::Launch)?;
    let deadline = Instant::now() + BUDGET;
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break status,
            Ok(None) if Instant::now() < deadline => {
                std::thread::sleep(Duration::from_millis(2));
            }
            ended => {
                // Out of budget, or the process cannot be waited for:
                // either way it must not outlive the test.
                let _ = child.kill();
                let _ = child.wait();
                return Err(match ended {
                    Err(error) => Failure::Launch(error),
                    Ok(_) => Failure::Timeout,
                });
            }
        }
    };
    Ok(Output {
        status,
        stdout: std::fs::read(report).expect("read the report"),
        stderr: std::fs::read(diagnostics).expect("read the diagnostics"),
    })
}

/// Read the complete stdout report and check the status of the same process.
fn checked_verdict(stdout: &[u8], status: Option<i32>) -> Result<Verdict, String> {
    let report: serde_json::Value =
        serde_json::from_slice(stdout).map_err(|error| format!("invalid JSON report: {error}"))?;
    let (verdict, expected) = match report.get("verdict").and_then(|value| value.as_str()) {
        Some("equivalent") => (Verdict::Equivalent, 0),
        Some("non_equivalent") => (Verdict::NonEquivalent, 1),
        Some("unknown") => (Verdict::Unknown, 2),
        _ => return Err("no recognized top-level verdict".into()),
    };
    if status != Some(expected) {
        return Err(format!(
            "the {verdict:?} verdict requires exit status {expected}"
        ));
    }
    Ok(verdict)
}

#[test]
fn only_a_complete_stdout_report_with_a_matching_status_gives_a_verdict() {
    let nested = br#"{"diagnostic":{"verdict":"non_equivalent"},"verdict":"unknown"}"#;
    assert!(checked_verdict(nested, Some(1)).is_err());
    assert_eq!(checked_verdict(nested, Some(2)), Ok(Verdict::Unknown));
    for invalid in [
        r#"{"diagnostic":{"verdict":"equivalent"}}"#,
        r#"{"verdict":"equivalent"} {"verdict":"unknown"}"#,
        r#"{"verdict":"equivalent""#,
    ] {
        assert!(checked_verdict(invalid.as_bytes(), Some(0)).is_err());
    }
}

/// Set for the child of the deadline test, which then sleeps.
const SLEEPER: &str = "DFT_ATPG_PROBE_SLEEPER";

/// The test binary is its own slow program, so the test needs nothing on
/// `PATH`. Without [`SLEEPER`] the child's half returns at once.
#[test]
fn an_availability_probe_that_outlives_its_budget_is_stopped() {
    if std::env::var_os(SLEEPER).is_some() {
        std::thread::sleep(Duration::from_secs(30));
        return;
    }
    let mut child = Command::new(std::env::current_exe().expect("find the test binary"));
    child
        .args([
            "--exact",
            "an_availability_probe_that_outlives_its_budget_is_stopped",
        ])
        .env(SLEEPER, "1");
    let started = Instant::now();
    let error = oracle::output_within(&mut child, Duration::from_millis(100))
        .expect_err("the probe is still running when its budget ends");
    assert_eq!(error.kind(), std::io::ErrorKind::TimedOut);
    assert!(started.elapsed() < Duration::from_secs(10));
}

#[test]
fn a_probe_log_never_takes_a_name_that_is_held() {
    let dir = scratch();
    let (held, _) = oracle::create_log(&dir, &AtomicUsize::new(0)).expect("create a log");
    std::fs::write(&held, "not the probe's").expect("fill the file");
    let (fresh, _) = oracle::create_log(&dir, &AtomicUsize::new(0)).expect("create another");
    assert_ne!(fresh, held);
    assert_eq!(
        std::fs::read_to_string(&held).expect("read the held file"),
        "not the probe's"
    );
    std::fs::remove_dir_all(&dir).expect("remove the directory");
}

/// Compares `gold` with `gate` and returns the verdict of `formal-lec`.
///
/// `case` names the comparison in every failure. The directory of the two
/// netlists is removed once a verdict was read and kept otherwise, so the
/// netlists can be read. A binary that cannot be launched, a run that
/// outlives [`BUDGET`], a usage or read error, a report without a verdict
/// and an exit status that disagrees with the report each fail the test
/// with what the program wrote.
fn compare(case: &str, gold: &str, gate: &str) -> Verdict {
    let dir = scratch();
    std::fs::write(dir.join("gold.v"), gold).expect("write the reference");
    std::fs::write(dir.join("gate.v"), gate).expect("write the netlist under test");
    let output = match run(&dir) {
        Ok(run) => run,
        Err(Failure::Launch(error)) => panic!(
            "{case}: cannot run `{PROGRAM}`: {error}; its netlists are in {}",
            dir.display()
        ),
        Err(Failure::Timeout) => panic!(
            "{case}: `{PROGRAM}` was still running after {BUDGET:?}; its netlists are in {}",
            dir.display()
        ),
    };
    let verdict = checked_verdict(&output.stdout, output.status.code()).unwrap_or_else(|error| {
        panic!(
            "{case}: {error} ({status}); netlists in {dir}\nstdout: {stdout}\nstderr: {stderr}",
            status = output.status,
            dir = dir.display(),
            stdout = String::from_utf8_lossy(&output.stdout),
            stderr = String::from_utf8_lossy(&output.stderr),
        )
    });
    std::fs::remove_dir_all(&dir).expect("remove the directory of the comparison");
    verdict
}

/// Returns whether the oracle is on `PATH`, and says so on standard error
/// past the capture of the test harness when it is not.
fn have_oracle() -> bool {
    let have = oracle::available_probing(PROGRAM, "--help");
    if !have {
        // Nothing depends on the line being read.
        let _ = std::io::stderr().write_all(
            format!("skipping: `{PROGRAM}` is not on PATH, so no netlist can be compared\n")
                .as_bytes(),
        );
    }
    have
}

#[test]
fn formal_lec_proves_every_stitched_design_keeps_its_function_with_scan_disabled() {
    if !have_oracle() {
        return;
    }
    for (name, original, chains) in proved_fixtures() {
        let names = instances(&original);
        let stitched = stitch(&original, chains);
        let verdict = compare(
            &format!("{name}, {chains} chains, scan disabled"),
            &before_scan(&original, &names, chains),
            &after_scan(&original, &names, &stitched, stitched.design(), false),
        );
        assert_eq!(verdict, Verdict::Equivalent, "{name}");
        println!("{name}: {chains} chains, equivalent with scan disabled");
    }
}

#[test]
fn formal_lec_proves_every_chain_shifts_in_the_map_order() {
    if !have_oracle() {
        return;
    }
    for (name, original, chains) in proved_fixtures() {
        let names = instances(&original);
        let stitched = stitch(&original, chains);
        let verdict = compare(
            &format!("{name}, {chains} chains, scan enabled"),
            &chain_reference(&original, &names, &stitched),
            &after_scan(&original, &names, &stitched, stitched.design(), true),
        );
        assert_eq!(verdict, Verdict::Equivalent, "{name}");
        println!("{name}: {chains} chains, every chain shifts in the map order");
    }
}

#[test]
fn formal_lec_rejects_a_scan_multiplexer_with_its_data_inputs_swapped() {
    if !have_oracle() {
        return;
    }
    for (name, original, chains) in fixtures() {
        let names = instances(&original);
        let stitched = stitch(&original, chains);
        let first = stitched.chain_map().chains()[0].flip_flops()[0];
        let flip_flop = stitched.design().flip_flop(first).name();
        let mutant = swapped_multiplexer(&stitched, first);
        let verdict = compare(
            &format!("{name}, the multiplexer of {flip_flop} with its data inputs swapped, scan disabled"),
            &before_scan(&original, &names, chains),
            &after_scan(&original, &names, &stitched, &mutant, false),
        );
        assert_eq!(verdict, Verdict::NonEquivalent, "{name}");
        println!("{name}: the swapped multiplexer of {flip_flop} is rejected");
    }
}

#[test]
fn formal_lec_sees_two_exchanged_chain_positions_only_while_shifting() {
    if !have_oracle() {
        return;
    }
    for (name, original, _) in fixtures() {
        if original.netlist().num_scan_cells() < 3 {
            println!("{name}: one flip-flop, so the chain has no two positions to exchange");
            continue;
        }
        let names = instances(&original);
        // One chain, so that the first chain holds the three positions the
        // exchange reads.
        let stitched = stitch(&original, 1);
        let mutant = exchanged_positions(&stitched, 0, 0, 1);
        let disabled = compare(
            &format!("{name}, positions 0 and 1 of the chain exchanged, scan disabled"),
            &before_scan(&original, &names, 1),
            &after_scan(&original, &names, &stitched, &mutant, false),
        );
        assert_eq!(
            disabled,
            Verdict::Equivalent,
            "{name}: the chain order is invisible with scan disabled"
        );
        let enabled = compare(
            &format!("{name}, positions 0 and 1 of the chain exchanged, scan enabled"),
            &chain_reference(&original, &names, &stitched),
            &after_scan(&original, &names, &stitched, &mutant, true),
        );
        assert_eq!(enabled, Verdict::NonEquivalent, "{name}");
        println!("{name}: the exchanged positions pass with scan disabled and are rejected while shifting");
    }
}
