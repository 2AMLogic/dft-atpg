//! The circuits, the seeded random patterns, the truth-table oracle and the
//! PODEM budgets that the integration tests and the unit tests share.
//!
//! Provenance: original construction. Every circuit here is wired by hand
//! from the equation in its doc comment, or drawn by [`random_circuit`] from
//! its seed. The expected detectability of a fault is taken neither from
//! the engine nor from the simulator: [`truth_tables`] evaluates the good
//! and the faulty circuit on every binary input vector at once, one bit of
//! a word per vector, and a fault is detectable exactly when some output
//! word differs. [`injected_tables`] does the same with any number of
//! faults forced at once. The detecting-vector masks and the patterns
//! asserted as literals in the tests are worked by hand in the comments
//! beside them.
//! [`replay_detects`] does run the simulator, but only to replay a pattern
//! a generator returned. Whether the fault has a test at all is still read
//! off the truth tables.
//!
//! Each integration test that needs this module declares it with `mod
//! common;`. The unit tests stay inside the crate, where the PODEM search
//! audits its own state, and read this same file as `crate::common`,
//! through the `#[path]` attribute in `src/lib.rs`. The `dft_atpg::` paths
//! below resolve there through the `extern crate self as dft_atpg;` of the
//! unit-test build.

// Every test binary compiles this module for itself and uses only part of
// it, so what one of them leaves unused is not dead.
#![allow(dead_code)]

use dft_atpg::fault::{Arity, FaultSite, GateKind, NetId, Netlist, NetlistBuilder, StuckAtFault};
use dft_atpg::podem::Limits;
use dft_atpg::sim::{FaultSimulator, Pattern, Tri};

pub fn input(builder: &mut NetlistBuilder, name: &str) -> NetId {
    let net = builder.net(name);
    builder.add_primary_input(net);
    net
}

pub fn gate(builder: &mut NetlistBuilder, name: &str, kind: GateKind, inputs: &[NetId]) -> NetId {
    let net = builder.net(name);
    builder.add_gate(kind, net, inputs);
    net
}

pub fn observe(builder: &mut NetlistBuilder, nets: &[NetId]) {
    for &net in nets {
        builder.add_primary_output(net);
    }
}

pub fn build(builder: NetlistBuilder) -> Netlist {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid netlist was rejected: {error}"))
}

pub fn net(netlist: &Netlist, name: &str) -> NetId {
    netlist
        .net_id(name)
        .unwrap_or_else(|| panic!("no net called {name}"))
}

/// Both polarities of every stem and every pin, in raw fault order.
pub fn raw_faults(netlist: &Netlist) -> Vec<StuckAtFault> {
    netlist
        .nets()
        .map(FaultSite::Stem)
        .chain(netlist.pins().map(FaultSite::Pin))
        .flat_map(|site| [site.stuck_at(false), site.stuck_at(true)])
        .collect()
}

/// The word whose bit `m` is the value of combinational input `index` on
/// the binary input vector numbered `m`: bit `index` of `m`.
pub fn input_word(index: usize) -> u64 {
    (0..64)
        .filter(|vector| (vector >> index) & 1 == 1)
        .fold(0, |word, vector| word | (1 << vector))
}

/// The bits of a word that number an input vector of `netlist`.
pub fn vectors(netlist: &Netlist) -> u64 {
    let inputs = netlist.combinational_inputs().len();
    assert!(inputs <= 6, "a 64-bit truth table holds at most six inputs");
    u64::MAX >> (64 - (1 << inputs))
}

/// One gate on two-valued words, by the definition documented on
/// [`GateKind`].
pub fn word_gate(kind: GateKind, inputs: &[u64]) -> u64 {
    let fold = |start: u64, op: fn(u64, u64) -> u64| inputs.iter().fold(start, |a, &b| op(a, b));
    match kind {
        GateKind::Buf => inputs[0],
        GateKind::Not => !inputs[0],
        GateKind::And => fold(u64::MAX, |a, b| a & b),
        GateKind::Nand => !fold(u64::MAX, |a, b| a & b),
        GateKind::Or => fold(0, |a, b| a | b),
        GateKind::Nor => !fold(0, |a, b| a | b),
        GateKind::Xor => fold(0, |a, b| a ^ b),
        GateKind::Xnor => !fold(0, |a, b| a ^ b),
        GateKind::Mux => (inputs[0] & !inputs[2]) | (inputs[1] & inputs[2]),
        GateKind::Tie0 => 0,
        GateKind::Tie1 => u64::MAX,
    }
}

/// The value every observation pin reads on every binary input vector, with
/// every fault of `faults` forced where its site is written or read. Two
/// faults of one site must agree on the forced value.
pub fn injected_tables(netlist: &Netlist, faults: &[StuckAtFault]) -> Vec<u64> {
    let force = |site: FaultSite, word: u64| match faults.iter().find(|fault| fault.site == site) {
        Some(fault) if fault.stuck_at => u64::MAX,
        Some(_) => 0,
        None => word,
    };
    let mut nets = vec![0; netlist.num_nets()];
    for (index, &net) in netlist.combinational_inputs().iter().enumerate() {
        nets[net.index()] = force(FaultSite::Stem(net), input_word(index));
    }
    for &id in netlist.topological_order() {
        let gate = netlist.gate(id);
        let inputs: Vec<u64> = gate
            .input_pins()
            .zip(gate.inputs())
            .map(|(pin, &net)| force(FaultSite::Pin(pin), nets[net.index()]))
            .collect();
        let output = word_gate(gate.kind(), &inputs);
        nets[gate.output().index()] = force(FaultSite::Stem(gate.output()), output);
    }
    netlist
        .combinational_outputs()
        .iter()
        .map(|&pin| force(FaultSite::Pin(pin), nets[netlist.pin(pin).net.index()]))
        .collect()
}

/// The value every observation pin reads on every binary input vector, with
/// `fault` forced where its site is written or read.
pub fn truth_tables(netlist: &Netlist, fault: Option<StuckAtFault>) -> Vec<u64> {
    match fault {
        Some(fault) => injected_tables(netlist, &[fault]),
        None => injected_tables(netlist, &[]),
    }
}

/// The binary input vectors that detect `fault`, one bit each.
pub fn detecting_vectors(netlist: &Netlist, fault: StuckAtFault) -> u64 {
    let good = truth_tables(netlist, None);
    let faulty = truth_tables(netlist, Some(fault));
    let differing = good
        .iter()
        .zip(&faulty)
        .fold(0, |any, (g, f)| any | (g ^ f));
    differing & vectors(netlist)
}

/// The binary input vectors that agree with every definite value of
/// `pattern`.
pub fn completions(netlist: &Netlist, pattern: &Pattern) -> u64 {
    pattern
        .values()
        .iter()
        .enumerate()
        .fold(vectors(netlist), |agreeing, (index, value)| match value {
            Tri::One => agreeing & input_word(index),
            Tri::Zero => agreeing & !input_word(index),
            Tri::Unknown => agreeing,
        })
}

/// Replays `pattern` the way the acceptance test of a returned assignment
/// is stated: alone, X values intact, in a fresh simulator that holds the
/// target alone.
pub fn replay_detects(netlist: &Netlist, fault: StuckAtFault, pattern: &Pattern) -> bool {
    let mut simulator = FaultSimulator::with_faults(netlist, [fault]);
    simulator
        .simulate(std::slice::from_ref(pattern))
        .unwrap_or_else(|error| panic!("{fault:?}: {error}"));
    simulator.detected(fault)
}

/// A ripple-carry adder of `bits` bits: the sum bits and the carry out of
/// `a + b + cin`. Each half sum fans out to its sum bit and its carry. The
/// inputs are `cin`, then `a` and `b` of each bit from the lowest.
pub fn ripple_adder(bits: usize) -> Netlist {
    let mut builder = NetlistBuilder::new();
    let mut carry = input(&mut builder, "cin");
    let mut sums = Vec::new();
    for bit in 0..bits {
        let a = input(&mut builder, &format!("a{bit}"));
        let b = input(&mut builder, &format!("b{bit}"));
        let half = gate(&mut builder, &format!("h{bit}"), GateKind::Xor, &[a, b]);
        let sum = gate(
            &mut builder,
            &format!("s{bit}"),
            GateKind::Xor,
            &[half, carry],
        );
        let generate = gate(&mut builder, &format!("g{bit}"), GateKind::And, &[a, b]);
        let pass = gate(
            &mut builder,
            &format!("p{bit}"),
            GateKind::And,
            &[half, carry],
        );
        carry = gate(
            &mut builder,
            &format!("c{}", bit + 1),
            GateKind::Or,
            &[generate, pass],
        );
        sums.push(sum);
    }
    observe(&mut builder, &sums);
    observe(&mut builder, &[carry]);
    build(builder)
}

/// A full-scan accumulator of `bits` bits: `s = a + q`, with the carry-in
/// a constant 0, and each scan cell captures the sum bit of its own
/// weight. So every sum net is read twice, at a primary output and at a
/// scan cell. The combinational inputs are the `a` bits from the lowest,
/// then the `q` bits.
pub fn scan_adder(bits: usize) -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a: Vec<NetId> = (0..bits)
        .map(|bit| input(&mut builder, &format!("a{bit}")))
        .collect();
    let q: Vec<NetId> = (0..bits)
        .map(|bit| builder.net(&format!("q{bit}")))
        .collect();
    let zero = builder.net("zero");
    builder.add_gate(GateKind::Tie0, zero, &[]);
    let mut carry = zero;
    let mut sums = Vec::new();
    for bit in 0..bits {
        let half = gate(
            &mut builder,
            &format!("h{bit}"),
            GateKind::Xor,
            &[a[bit], q[bit]],
        );
        let sum = gate(
            &mut builder,
            &format!("s{bit}"),
            GateKind::Xor,
            &[half, carry],
        );
        let generate = gate(
            &mut builder,
            &format!("g{bit}"),
            GateKind::And,
            &[a[bit], q[bit]],
        );
        let pass = gate(
            &mut builder,
            &format!("p{bit}"),
            GateKind::And,
            &[half, carry],
        );
        carry = gate(
            &mut builder,
            &format!("c{}", bit + 1),
            GateKind::Or,
            &[generate, pass],
        );
        sums.push(sum);
    }
    observe(&mut builder, &sums);
    observe(&mut builder, &[carry]);
    for (bit, &sum) in sums.iter().enumerate() {
        builder.add_scan_cell(q[bit], sum);
    }
    build(builder)
}

/// A two-bit counter with an enable behind two scan cells: `d0 = q0 XOR
/// en`, `d1 = q1 XOR (q0 en)`, and the only primary output is `carry =
/// q1 q0 en`. The combinational inputs are `en`, `q0`, `q1`, and `d0` is
/// read by nothing but cell 0.
pub fn scan_counter() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let en = input(&mut builder, "en");
    let q0 = builder.net("q0");
    let q1 = builder.net("q1");
    let t = gate(&mut builder, "t", GateKind::And, &[q0, en]);
    let d0 = gate(&mut builder, "d0", GateKind::Xor, &[q0, en]);
    let d1 = gate(&mut builder, "d1", GateKind::Xor, &[q1, t]);
    let carry = gate(&mut builder, "carry", GateKind::And, &[q1, t]);
    builder.add_scan_cell(q0, d0);
    builder.add_scan_cell(q1, d1);
    observe(&mut builder, &[carry]);
    build(builder)
}

/// A fixed-priority arbiter with an enable: `g0 = en r0`, `g1 = en r1
/// r0'`, `g2 = en r2 (r0 + r1)'`, and `any = g0 + g1 + g2`.
pub fn arbiter() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let en = input(&mut builder, "en");
    let r0 = input(&mut builder, "r0");
    let r1 = input(&mut builder, "r1");
    let r2 = input(&mut builder, "r2");
    let n0 = gate(&mut builder, "n0", GateKind::Not, &[r0]);
    let none = gate(&mut builder, "none", GateKind::Nor, &[r0, r1]);
    let g0 = gate(&mut builder, "g0", GateKind::And, &[en, r0]);
    let g1 = gate(&mut builder, "g1", GateKind::And, &[en, r1, n0]);
    let g2 = gate(&mut builder, "g2", GateKind::And, &[en, r2, none]);
    let any = gate(&mut builder, "any", GateKind::Or, &[g0, g1, g2]);
    observe(&mut builder, &[g0, g1, g2, any]);
    build(builder)
}

/// A four-way selector from three multiplexers: `y = d[2 s1 + s0]`. The
/// low select bit branches to both first-level multiplexers.
pub fn selector() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let data: Vec<NetId> = (0..4)
        .map(|index| input(&mut builder, &format!("d{index}")))
        .collect();
    let s0 = input(&mut builder, "s0");
    let s1 = input(&mut builder, "s1");
    let low = gate(&mut builder, "low", GateKind::Mux, &[data[0], data[1], s0]);
    let high = gate(&mut builder, "high", GateKind::Mux, &[data[2], data[3], s0]);
    let y = gate(&mut builder, "y", GateKind::Mux, &[low, high, s1]);
    observe(&mut builder, &[y]);
    build(builder)
}

/// One gate of every kind, each observed. The multiplexer and the
/// three-input gates read `a`, `b` and `c`, and the buffers read `a`. The
/// gate at position `index` of [`GateKind::ALL`] drives `g{index}`, so
/// `g8` is the multiplexer, `g9` the constant 0 and `g10` the constant 1.
pub fn every_gate() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let inputs = [
        input(&mut builder, "a"),
        input(&mut builder, "b"),
        input(&mut builder, "c"),
    ];
    for (index, kind) in GateKind::ALL.into_iter().enumerate() {
        let inputs: &[NetId] = match kind.arity() {
            Arity::Exactly(0) => &[],
            Arity::Exactly(1) => &inputs[..1],
            _ => &inputs,
        };
        let output = gate(&mut builder, &format!("g{index}"), kind, inputs);
        observe(&mut builder, &[output]);
    }
    build(builder)
}

/// Gates that read the constants: `y = a 1`, `z = 0 XOR b`, `m = a`
/// through a multiplexer with constant data and `a` as its select,
/// `w = NOR(1, 1)` and `v = XNOR(b, b)`. The inputs are `a` and `b`.
pub fn constant_inputs() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let zero = builder.net("zero");
    builder.add_gate(GateKind::Tie0, zero, &[]);
    let one = builder.net("one");
    builder.add_gate(GateKind::Tie1, one, &[]);
    let y = gate(&mut builder, "y", GateKind::And, &[a, one]);
    let z = gate(&mut builder, "z", GateKind::Xor, &[zero, b]);
    let m = gate(&mut builder, "m", GateKind::Mux, &[zero, one, a]);
    let w = gate(&mut builder, "w", GateKind::Nor, &[one, one]);
    let v = gate(&mut builder, "v", GateKind::Xnor, &[b, b]);
    observe(&mut builder, &[y, z, m, w, v]);
    build(builder)
}

/// `y = a b + a' c + b c`. The third product is the consensus of the first
/// two, so `y` is the same function without it. The inputs are `a`, `b`
/// and `c`.
pub fn consensus() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let c = input(&mut builder, "c");
    let na = gate(&mut builder, "na", GateKind::Not, &[a]);
    let t1 = gate(&mut builder, "t1", GateKind::And, &[a, b]);
    let t2 = gate(&mut builder, "t2", GateKind::And, &[na, c]);
    let t3 = gate(&mut builder, "t3", GateKind::And, &[b, c]);
    let y = gate(&mut builder, "y", GateKind::Or, &[t1, t2, t3]);
    observe(&mut builder, &[y]);
    build(builder)
}

/// `y = (p + q) p'`, which is `p' q`. The cheapest way to set `n = p + q`
/// to 1 is `p`, and `p = 1` closes the only path from `n` to `y`. The
/// inputs are `p` and `q`.
pub fn masked_or() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let p = input(&mut builder, "p");
    let q = input(&mut builder, "q");
    let n = gate(&mut builder, "n", GateKind::Or, &[p, q]);
    let np = gate(&mut builder, "np", GateKind::Not, &[p]);
    let y = gate(&mut builder, "y", GateKind::And, &[n, np]);
    observe(&mut builder, &[y]);
    build(builder)
}

/// `y = a XOR a`, which is the constant 0. The net `a` feeds two distinct
/// pins of the same gate.
pub fn tied_xor() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let y = gate(&mut builder, "y", GateKind::Xor, &[a, a]);
    observe(&mut builder, &[y]);
    build(builder)
}

/// `n = a b`, read by the primary output `n` and by `y = n + c`, and both
/// observed. The inputs are `a`, `b` and `c`.
pub fn shared_read() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let c = input(&mut builder, "c");
    let n = gate(&mut builder, "n", GateKind::And, &[a, b]);
    let y = gate(&mut builder, "y", GateKind::Or, &[n, c]);
    observe(&mut builder, &[n, y]);
    build(builder)
}

/// `y = a b`, observed nowhere: its three nets and two pins have no test.
pub fn unobserved() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    gate(&mut builder, "y", GateKind::And, &[a, b]);
    build(builder)
}

/// splitmix64: Guy L. Steele Jr., Doug Lea and Christine H. Flood, "Fast
/// splittable pseudorandom number generators", OOPSLA 2014. The mixing
/// step and its constants are public domain.
pub struct Rng(pub u64);

impl Rng {
    pub fn below(&mut self, n: usize) -> usize {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) % n as u64) as usize
    }
}

/// `count` patterns whose every input is 0, 1 or X with equal probability,
/// or only 0 and 1 when `unknowns` is `false`.
pub fn random_patterns(netlist: &Netlist, seed: u64, count: usize, unknowns: bool) -> Vec<Pattern> {
    let mut rng = Rng(seed);
    (0..count)
        .map(|_| {
            Pattern::new(
                netlist
                    .combinational_inputs()
                    .iter()
                    .map(|_| match rng.below(if unknowns { 3 } else { 2 }) {
                        0 => Tri::Zero,
                        1 => Tri::One,
                        _ => Tri::Unknown,
                    })
                    .collect::<Vec<Tri>>(),
            )
        })
        .collect()
}

/// A random circuit of at most six combinational inputs: two to four
/// primary inputs, up to two scan cells, and gates that read nets driven
/// before them, sometimes the same net twice. Each constant is drawn once
/// for every three draws of each other kind. Every net nothing else reads
/// is observed, so what has no test is masked by reconvergence, by a
/// constant or by a tied input.
pub fn random_circuit(seed: u64) -> Netlist {
    let mut rng = Rng(seed);
    let mut builder = NetlistBuilder::new();
    let mut driven: Vec<NetId> = (0..2 + rng.below(3))
        .map(|index| input(&mut builder, &format!("i{index}")))
        .collect();
    let cells: Vec<NetId> = (0..rng.below(3))
        .map(|index| builder.net(&format!("q{index}")))
        .collect();
    driven.extend(&cells);
    let mut read = Vec::new();
    for index in 0..8 + rng.below(12) {
        let kind = match rng.below(29) {
            0 => GateKind::Tie0,
            1 => GateKind::Tie1,
            other => GateKind::ALL[other % 9],
        };
        let arity = match kind.arity() {
            Arity::Exactly(count) => count,
            Arity::AtLeast(count) => count + rng.below(2),
        };
        let inputs: Vec<NetId> = (0..arity)
            .map(|_| driven[rng.below(driven.len())])
            .collect();
        read.extend(&inputs);
        driven.push(gate(&mut builder, &format!("g{index}"), kind, &inputs));
    }
    for &q in &cells {
        let d = driven[rng.below(driven.len())];
        read.push(d);
        builder.add_scan_cell(q, d);
    }
    let unread: Vec<NetId> = driven
        .iter()
        .copied()
        .filter(|net| !read.contains(net))
        .collect();
    observe(&mut builder, &unread);
    build(builder)
}

/// Every authored circuit that fits a truth table.
pub fn circuits() -> Vec<(&'static str, Netlist)> {
    vec![
        ("ripple adder", ripple_adder(2)),
        ("scan accumulator", scan_adder(1)),
        ("wide scan accumulator", scan_adder(2)),
        ("arbiter", arbiter()),
        ("selector", selector()),
        ("every gate", every_gate()),
        ("constant inputs", constant_inputs()),
        ("consensus", consensus()),
        ("masked or", masked_or()),
        ("tied xor", tied_xor()),
        ("shared read", shared_read()),
        ("scan counter", scan_counter()),
        ("unobserved", unobserved()),
    ]
}

/// A PODEM budget that lets the search assign nothing, so every target
/// that needs an input goes to the miter.
pub fn nothing() -> Limits {
    Limits {
        decisions: Some(0),
        backtracks: Some(0),
    }
}

/// A PODEM budget that stops a search before it reverses its first
/// decision.
pub fn tight() -> Limits {
    Limits {
        decisions: Some(1),
        backtracks: Some(0),
    }
}
