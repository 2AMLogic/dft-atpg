//! The scan designs and the shift-register oracle that the launch-on-shift
//! tests share.
//!
//! The oracle clocks each scan chain as a shift register, one bit per
//! edge, and records the state one edge before the load is complete and
//! the state after it. It evaluates those two frames with
//! `common/two_frame.rs`, which is two-valued and scalar, and it calls
//! nothing from `dft_atpg::sim` or from a generator. Only the order of
//! each chain is read from the chain map. Provenance: original
//! construction. The circuits are wired by hand from the equations in
//! their doc comments, and the patterns the controls assert as literals
//! are worked out in the comments beside them.
//!
//! Each test that needs it declares it with `#[path = "common/shift.rs"]`.

// Every test binary compiles this module for itself and uses only part of
// it.
#![allow(dead_code)]

use dft_atpg::fault::{GateKind, NetId, Netlist, TransitionFault};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{Pattern, ShiftPattern, Tri};

#[path = "two_frame.rs"]
pub mod two_frame;

use two_frame::{captures, held, site_value, values};

pub fn input(builder: &mut DesignBuilder, name: &str) -> NetId {
    let net = builder.net(name);
    builder.add_primary_input(net);
    net
}

pub fn gate(builder: &mut DesignBuilder, name: &str, kind: GateKind, inputs: &[NetId]) -> NetId {
    let net = builder.net(name);
    builder.add_gate(kind, net, inputs);
    net
}

pub fn build(builder: DesignBuilder) -> Design {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

pub fn stitch(design: &Design, chains: usize) -> Stitched {
    design
        .stitch(chains)
        .unwrap_or_else(|diagnostics| panic!("a valid design was rejected: {diagnostics:?}"))
}

/// Three flip-flops, declared out of name order: `sel = a ? qa : qm`,
/// `x = sel XOR b`, `nm = (b + qz)'`, `dz = b ? x : qz`, `y = (x qz)'`.
pub fn sieve() -> Design {
    let mut builder = DesignBuilder::new("sieve");
    let clk = input(&mut builder, "clk");
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let (qz, qa, qm) = (builder.net("qz"), builder.net("qa"), builder.net("qm"));
    let sel = gate(&mut builder, "sel", GateKind::Mux, &[qm, qa, a]);
    let x = gate(&mut builder, "x", GateKind::Xor, &[sel, b]);
    let nm = gate(&mut builder, "nm", GateKind::Nor, &[b, qz]);
    let dz = gate(&mut builder, "dz", GateKind::Mux, &[qz, x, b]);
    let y = gate(&mut builder, "y", GateKind::Nand, &[x, qz]);
    builder.add_flip_flop("zeta", dz, qz, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("alpha", x, qa, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("mid", nm, qm, Clock::rising(clk), Reset::None);
    builder.add_primary_output(y);
    build(builder)
}

/// A four-bit counter with enable: bit `i` toggles when `en` and every bit
/// below it are 1, and `carry` is the toggle condition of a fifth bit.
pub fn counter() -> Design {
    let mut builder = DesignBuilder::new("counter");
    let clk = input(&mut builder, "clk");
    let mut carry = input(&mut builder, "en");
    for bit in 0..4 {
        let q = builder.net(&format!("q{bit}"));
        let d = gate(&mut builder, &format!("d{bit}"), GateKind::Xor, &[q, carry]);
        carry = gate(&mut builder, &format!("c{bit}"), GateKind::And, &[q, carry]);
        builder.add_flip_flop(&format!("bit{bit}"), d, q, Clock::rising(clk), Reset::None);
    }
    builder.add_primary_output(carry);
    build(builder)
}

/// Five flip-flops behind reconvergent logic: `p = s0 s1`, `r = s2 + s3'`,
/// `t = p XOR r XOR in`, `u = (t s4)'`, `v = s0 + u`; the cells capture
/// `t`, `u`, `p`, `v` and `r`, and `v` and `t` are observed.
pub fn weave() -> Design {
    let mut builder = DesignBuilder::new("weave");
    let clk = input(&mut builder, "clk");
    let data = input(&mut builder, "data");
    let s: Vec<NetId> = (0..5).map(|i| builder.net(&format!("s{i}"))).collect();
    let p = gate(&mut builder, "p", GateKind::And, &[s[0], s[1]]);
    let n3 = gate(&mut builder, "n3", GateKind::Not, &[s[3]]);
    let r = gate(&mut builder, "r", GateKind::Or, &[s[2], n3]);
    let t = gate(&mut builder, "t", GateKind::Xor, &[p, r, data]);
    let u = gate(&mut builder, "u", GateKind::Nand, &[t, s[4]]);
    let v = gate(&mut builder, "v", GateKind::Or, &[s[0], u]);
    for (i, d) in [t, u, p, v, r].into_iter().enumerate() {
        builder.add_flip_flop(&format!("f{i}"), d, s[i], Clock::rising(clk), Reset::None);
    }
    builder.add_primary_output(v);
    builder.add_primary_output(t);
    build(builder)
}

/// Two flip-flops that hold their state. `y = qa en` and `z = qb`. The
/// flip-flop on `qa` is called `names.0` and that on `qb` `names.1`, which
/// orders them in the chain.
pub fn hold(names: (&str, &str)) -> Design {
    let mut builder = DesignBuilder::new("hold");
    let clk = input(&mut builder, "clk");
    let en = input(&mut builder, "en");
    let (qa, qb) = (builder.net("qa"), builder.net("qb"));
    let y = gate(&mut builder, "y", GateKind::And, &[qa, en]);
    let z = gate(&mut builder, "z", GateKind::Buf, &[qb]);
    builder.add_flip_flop(names.0, qa, qa, Clock::rising(clk), Reset::None);
    builder.add_flip_flop(names.1, qb, qb, Clock::rising(clk), Reset::None);
    builder.add_primary_output(y);
    builder.add_primary_output(z);
    build(builder)
}

/// Two flip-flops behind a gate: `y = qa qb`, observed. The cell on `qa`
/// captures the input `i`, so the gate alone reads `qa`; the cell on `qb`
/// holds its state. The flip-flop on `qa` is called `names.0` and that on
/// `qb` `names.1`. The inputs are `clk`, `i`, `qa` and `qb`.
pub fn and_cells(names: (&str, &str)) -> Design {
    let mut builder = DesignBuilder::new("and_cells");
    let clk = input(&mut builder, "clk");
    let i = input(&mut builder, "i");
    let (qa, qb) = (builder.net("qa"), builder.net("qb"));
    let y = gate(&mut builder, "y", GateKind::And, &[qa, qb]);
    builder.add_flip_flop(names.0, i, qa, Clock::rising(clk), Reset::None);
    builder.add_flip_flop(names.1, qb, qb, Clock::rising(clk), Reset::None);
    builder.add_primary_output(y);
    build(builder)
}

/// The chains of `stitched` as cell indices of `design`, in shift order.
pub fn chains(design: &Design, stitched: &Stitched) -> Vec<Vec<usize>> {
    stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| {
            chain
                .flip_flops()
                .iter()
                .map(|&cell| {
                    let name = stitched.design().flip_flop(cell).name();
                    design
                        .flip_flops()
                        .iter()
                        .position(|flip_flop| flip_flop.name() == name)
                        .expect("stitching keeps every flip-flop")
                })
                .collect()
        })
        .collect()
}

/// The combinational inputs of frame 1 and frame 2, made by shifting.
/// `loaded` is the input vector of frame 2 and `pushed` the bit each chain
/// loses at the last edge.
pub fn shifted(
    netlist: &Netlist,
    chains: &[Vec<usize>],
    loaded: &[bool],
    pushed: &[bool],
) -> (Vec<bool>, Vec<bool>) {
    let held_inputs = netlist.primary_inputs().len();
    let mut first = loaded.to_vec();
    let mut second = loaded.to_vec();
    for (chain, &out) in chains.iter().zip(pushed) {
        // The pushed-out bit enters first, then the loaded bits from the
        // one that travels furthest.
        let mut stream = vec![out];
        stream.extend(chain.iter().rev().map(|&cell| loaded[held_inputs + cell]));
        let mut register = vec![false; chain.len()];
        for (edge, &bit) in stream.iter().enumerate() {
            if edge == chain.len() {
                for (&cell, &value) in chain.iter().zip(&register) {
                    first[held_inputs + cell] = value;
                }
            }
            register.rotate_right(1);
            register[0] = bit;
        }
        for (&cell, &value) in chain.iter().zip(&register) {
            second[held_inputs + cell] = value;
        }
    }
    (first, second)
}

/// The brute-force launch-on-shift oracle: whether the test whose frames
/// `shifted` made detects `fault`.
pub fn detects(netlist: &Netlist, first: &[bool], second: &[bool], fault: TransitionFault) -> bool {
    site_value(netlist, fault.site, &values(netlist, first, None)) == held(fault)
        && captures(netlist, second, fault)
}

pub fn bits(word: usize, count: usize) -> Vec<bool> {
    (0..count).map(|bit| word >> bit & 1 == 1).collect()
}

pub fn tri(value: bool) -> Tri {
    if value {
        Tri::One
    } else {
        Tri::Zero
    }
}

pub fn shift_pattern(loaded: &[Tri], pushed: &[Tri]) -> ShiftPattern {
    ShiftPattern::new(Pattern::new(loaded)).with_pushed_out(pushed)
}
