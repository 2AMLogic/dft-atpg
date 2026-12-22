//! Tests of PODEM against exhaustive two-valued truth tables.
//!
//! Provenance: original construction. Every circuit here is wired by hand
//! from the equation in its doc comment, or drawn by [`random_circuit`]
//! from its seed. The expected detectability of a fault is not taken from
//! the engine or from the simulator: [`truth_tables`] evaluates the good
//! and the faulty circuit on every binary input vector at once, one bit
//! of a word per vector, and a fault is detectable exactly when some
//! output word differs. The SCOAP values, patterns and counters asserted
//! as literals are worked by hand in the comments beside them.
//!
//! In this build [`Search::run`] also audits itself: before every step it
//! compares the incrementally implied values with a fresh evaluation of
//! the current assignment, so every test here checks that backtracking
//! restores the implication state.

use super::*;
use crate::fault::{Arity, NetlistBuilder};

fn input(builder: &mut NetlistBuilder, name: &str) -> NetId {
    let net = builder.net(name);
    builder.add_primary_input(net);
    net
}

fn gate(builder: &mut NetlistBuilder, name: &str, kind: GateKind, inputs: &[NetId]) -> NetId {
    let net = builder.net(name);
    builder.add_gate(kind, net, inputs);
    net
}

fn observe(builder: &mut NetlistBuilder, nets: &[NetId]) {
    for &net in nets {
        builder.add_primary_output(net);
    }
}

fn build(builder: NetlistBuilder) -> Netlist {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid netlist was rejected: {error}"))
}

fn net(netlist: &Netlist, name: &str) -> NetId {
    netlist
        .net_id(name)
        .unwrap_or_else(|| panic!("no net called {name}"))
}

/// The gate that drives the net called `name`.
fn driver(netlist: &Netlist, name: &str) -> GateId {
    match netlist.driver(net(netlist, name)) {
        Driver::Gate(gate) => gate,
        other => panic!("{name} is driven by {other}"),
    }
}

/// The pin at input `position` of the gate that drives `name`.
fn input_pin(netlist: &Netlist, name: &str, position: usize) -> PinId {
    netlist.gate(driver(netlist, name)).input_pin(position)
}

fn stem(netlist: &Netlist, name: &str) -> FaultSite {
    FaultSite::Stem(net(netlist, name))
}

/// Both polarities of every stem and every pin, in raw fault order.
fn raw_faults(netlist: &Netlist) -> Vec<StuckAtFault> {
    netlist
        .nets()
        .map(FaultSite::Stem)
        .chain(netlist.pins().map(FaultSite::Pin))
        .flat_map(|site| [site.stuck_at(false), site.stuck_at(true)])
        .collect()
}

/// The word whose bit `m` is the value of combinational input `index` on
/// the binary input vector numbered `m`: bit `index` of `m`.
fn input_word(index: usize) -> u64 {
    (0..64)
        .filter(|vector| (vector >> index) & 1 == 1)
        .fold(0, |word, vector| word | (1 << vector))
}

/// The bits of a word that number an input vector of `netlist`.
fn vectors(netlist: &Netlist) -> u64 {
    let inputs = netlist.combinational_inputs().len();
    assert!(inputs <= 6, "a 64-bit truth table holds at most six inputs");
    u64::MAX >> (64 - (1 << inputs))
}

/// One gate on two-valued words, by the definition documented on
/// [`GateKind`].
fn word_gate(kind: GateKind, inputs: &[u64]) -> u64 {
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

/// The value every observation pin reads on every binary input vector,
/// with `fault` forced where its site is written or read.
fn truth_tables(netlist: &Netlist, fault: Option<StuckAtFault>) -> Vec<u64> {
    let force = |site: FaultSite, word: u64| match fault {
        Some(fault) if fault.site == site => {
            if fault.stuck_at {
                u64::MAX
            } else {
                0
            }
        }
        _ => word,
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

/// The binary input vectors that detect `fault`, one bit each.
fn detecting_vectors(netlist: &Netlist, fault: StuckAtFault) -> u64 {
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
fn completions(netlist: &Netlist, pattern: &Pattern) -> u64 {
    let values = pattern.values().iter().enumerate();
    values.fold(vectors(netlist), |agreeing, (index, value)| match value {
        Tri::One => agreeing & input_word(index),
        Tri::Zero => agreeing & !input_word(index),
        Tri::Unknown => agreeing,
    })
}

/// Replays `pattern` the way the acceptance test of a returned assignment
/// is stated: alone, X values intact, in a fresh simulator that holds the
/// target alone.
fn replay_detects(netlist: &Netlist, fault: StuckAtFault, pattern: &Pattern) -> bool {
    let mut simulator = FaultSimulator::with_faults(netlist, [fault]);
    simulator
        .simulate(std::slice::from_ref(pattern))
        .unwrap_or_else(|error| panic!("{fault:?}: {error}"));
    simulator.detected(fault)
}

/// What a run over every raw fault of one netlist found.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Totals {
    detected: usize,
    exhausted: usize,
    backtracks: u64,
}

/// Generates a test for every raw fault of `netlist` without limits and
/// checks each outcome against the truth tables.
fn check_every_fault(name: &str, netlist: &Netlist) -> Totals {
    let mut podem = Podem::new(netlist);
    let mut totals = Totals::default();
    for fault in raw_faults(netlist) {
        let detecting = detecting_vectors(netlist, fault);
        match podem.generate(fault) {
            Outcome::Detected(pattern) => {
                assert_eq!(
                    pattern.values().len(),
                    netlist.combinational_inputs().len(),
                    "{name}: {fault:?}"
                );
                assert!(
                    replay_detects(netlist, fault, &pattern),
                    "{name}: {fault:?} is not detected by {pattern:?}"
                );
                let completions = completions(netlist, &pattern);
                assert_ne!(completions, 0, "{name}: {fault:?}");
                assert_eq!(
                    completions & !detecting,
                    0,
                    "{name}: a completion of {pattern:?} does not detect {fault:?}"
                );
                totals.detected += 1;
            }
            Outcome::Unresolved(reason) => {
                assert_eq!(reason, Unresolved::Exhausted, "{name}: {fault:?}");
                assert_eq!(
                    detecting, 0,
                    "{name}: {fault:?} is detectable but no test was found"
                );
                totals.exhausted += 1;
            }
        }
        totals.backtracks += podem.statistics().backtracks;
    }
    totals
}

fn generate(netlist: &Netlist, fault: StuckAtFault, limits: Limits) -> (Outcome, Statistics) {
    let mut podem = Podem::new(netlist).limits(limits);
    let outcome = podem.generate(fault);
    (outcome, podem.statistics())
}

fn detected(values: &[Tri]) -> Outcome {
    Outcome::Detected(Pattern::new(values))
}

fn statistics(decisions: u64, backtracks: u64) -> Statistics {
    Statistics {
        decisions,
        backtracks,
    }
}

const O: Tri = Tri::Zero;
const I: Tri = Tri::One;
const X: Tri = Tri::Unknown;

/// A ripple-carry adder of `bits` bits: the sum bits and the carry out of
/// `a + b + cin`. Each half sum fans out to its sum bit and its carry.
/// The inputs are `cin`, then `a` and `b` of each bit from the lowest.
fn ripple_adder(bits: usize) -> Netlist {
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

/// A fixed-priority arbiter with an enable: `g0 = en r0`, `g1 = en r1
/// r0'`, `g2 = en r2 (r0 + r1)'`, and `any = g0 + g1 + g2`.
fn arbiter() -> Netlist {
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
fn selector() -> Netlist {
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

/// A two-bit counter with an enable behind two scan cells: `d0 = q0 XOR
/// en`, `d1 = q1 XOR (q0 en)`, and the only primary output is `carry =
/// q1 q0 en`. The combinational inputs are `en`, `q0`, `q1`, and `d0` is
/// read by nothing but cell 0.
fn scan_counter() -> Netlist {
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

/// One gate of every kind, each observed. The multiplexer and the
/// three-input gates read `a`, `b` and `c`, and the buffers read `a`.
fn every_gate() -> Netlist {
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

/// `y = a b + a' c + b c`. The third product is the consensus of the
/// first two, so `y` is the same function without it.
fn consensus() -> Netlist {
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
/// to 1 is `p`, and `p = 1` closes the only path from `n` to `y`.
fn masked_or() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let p = input(&mut builder, "p");
    let q = input(&mut builder, "q");
    let n = gate(&mut builder, "n", GateKind::Or, &[p, q]);
    let np = gate(&mut builder, "np", GateKind::Not, &[p]);
    let y = gate(&mut builder, "y", GateKind::And, &[n, np]);
    observe(&mut builder, &[y]);
    build(builder)
}

/// `y = (a b) c`.
fn and_chain() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let c = input(&mut builder, "c");
    let n = gate(&mut builder, "n", GateKind::And, &[a, b]);
    let y = gate(&mut builder, "y", GateKind::And, &[n, c]);
    observe(&mut builder, &[y]);
    build(builder)
}

/// splitmix64: Guy L. Steele Jr., Doug Lea and Christine H. Flood, "Fast
/// splittable pseudorandom number generators", OOPSLA 2014. The mixing
/// step and its constants are public domain.
struct Rng(u64);

impl Rng {
    fn below(&mut self, n: usize) -> usize {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) % n as u64) as usize
    }
}

/// A random circuit of at most six combinational inputs: two to four
/// primary inputs, up to two scan cells, and gates that read nets driven
/// before them, sometimes the same net twice. Each constant is drawn once
/// for every three draws of each other kind. Every net nothing else reads
/// is observed, so what has no test is masked by reconvergence, by a
/// constant or by a tied input.
fn random_circuit(seed: u64) -> Netlist {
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

#[test]
fn the_five_values_follow_the_d_calculus() {
    use GateKind::{And, Buf, Mux, Nand, Nor, Not, Or, Xnor, Xor};
    use Value::{Dbar, One, Zero, D};
    let apply = |kind: GateKind, inputs: &[Value]| {
        let words: Vec<Logic> = inputs.iter().map(|value| value.word()).collect();
        evaluate_gate(kind, &words)
    };
    // Each row is read off the pair of circuits: D is (1, 0), D̄ is (0, 1).
    let rows: &[(GateKind, &[Value], Value)] = &[
        (Buf, &[Dbar], Dbar),
        (Not, &[D], Dbar),
        (And, &[D, One], D),
        (And, &[D, Zero], Zero),
        (And, &[D, D], D),
        (And, &[D, Dbar], Zero),
        (And, &[D, Value::X], Value::X),
        (And, &[Zero, Value::X], Zero),
        (Nand, &[D, One], Dbar),
        (Or, &[D, Zero], D),
        (Or, &[Dbar, One], One),
        (Or, &[D, Dbar], One),
        (Or, &[D, Value::X], Value::X),
        (Nor, &[D, Zero], Dbar),
        (Xor, &[D, Zero], D),
        (Xor, &[D, One], Dbar),
        (Xor, &[D, D], Zero),
        (Xor, &[D, Dbar], One),
        (Xor, &[D, Value::X], Value::X),
        (Xnor, &[D, Zero], Dbar),
        (Mux, &[D, Zero, Zero], D),
        (Mux, &[D, Zero, One], Zero),
        (Mux, &[Zero, One, D], D),
        (Mux, &[One, Zero, D], Dbar),
        (Mux, &[D, D, Value::X], D),
        (Mux, &[D, Dbar, Value::X], Value::X),
        (Mux, &[D, Value::X, Value::X], Value::X),
    ];
    for &(kind, inputs, expected) in rows {
        assert_eq!(apply(kind, inputs), expected, "{kind} of {inputs:?}");
    }
    assert_eq!(apply(GateKind::Tie0, &[]), Zero);
    assert_eq!(apply(GateKind::Tie1, &[]), One);
}

#[test]
fn a_gate_value_is_the_two_valued_function_of_each_circuit() {
    const ALL: [Value; 5] = [Value::Zero, Value::One, Value::X, Value::D, Value::Dbar];
    let half = |value: Value, faulty: bool| -> u64 {
        match (value, faulty) {
            (Value::One, _) | (Value::D, false) | (Value::Dbar, true) => 1,
            _ => 0,
        }
    };
    let bit = |word: u64| {
        if word & 1 == 1 {
            Tri::One
        } else {
            Tri::Zero
        }
    };
    for kind in GateKind::ALL {
        let arity = match kind.arity() {
            Arity::Exactly(count) => count,
            Arity::AtLeast(_) => 3,
        };
        for index in 0..5usize.pow(arity as u32) {
            let inputs: Vec<Value> = (0..arity)
                .map(|position| ALL[index / 5usize.pow(position as u32) % 5])
                .collect();
            let words: Vec<Logic> = inputs.iter().map(|value| value.word()).collect();
            let output = evaluate_gate(kind, &words);
            // Every way of making the X inputs definite, each to one of
            // the four definite values.
            let open: Vec<usize> = (0..arity)
                .filter(|&position| inputs[position] == Value::X)
                .collect();
            for choice in 0..4usize.pow(open.len() as u32) {
                let mut definite = inputs.clone();
                for (digit, &position) in open.iter().enumerate() {
                    definite[position] = [Value::Zero, Value::One, Value::D, Value::Dbar]
                        [choice / 4usize.pow(digit as u32) % 4];
                }
                let good: Vec<u64> = definite.iter().map(|&value| half(value, false)).collect();
                let faulty: Vec<u64> = definite.iter().map(|&value| half(value, true)).collect();
                let expected =
                    Value::pair(bit(word_gate(kind, &good)), bit(word_gate(kind, &faulty)));
                if open.is_empty() {
                    assert_eq!(output, expected, "{kind} of {inputs:?}");
                } else if output != Value::X {
                    assert_eq!(
                        output, expected,
                        "{kind} of {inputs:?} is not X, but {definite:?} disagrees"
                    );
                }
            }
        }
    }
}

/// `n = b + c`, `y = a n`, `z = a'`, `w = b XOR n`, `m = c ? n : a`,
/// `u = (1 c)'` and an unread `x = c`. Every other gate is observed.
fn scoap_circuit() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let c = input(&mut builder, "c");
    let n = gate(&mut builder, "n", GateKind::Or, &[b, c]);
    let y = gate(&mut builder, "y", GateKind::And, &[a, n]);
    let z = gate(&mut builder, "z", GateKind::Not, &[a]);
    let w = gate(&mut builder, "w", GateKind::Xor, &[b, n]);
    let m = gate(&mut builder, "m", GateKind::Mux, &[a, n, c]);
    let t = gate(&mut builder, "t", GateKind::Tie1, &[]);
    let u = gate(&mut builder, "u", GateKind::Nand, &[t, c]);
    gate(&mut builder, "x", GateKind::Buf, &[c]);
    observe(&mut builder, &[y, z, w, m, u]);
    build(builder)
}

#[test]
fn scoap_measures_match_a_hand_worked_circuit() {
    const NEVER: u64 = Scoap::UNREACHABLE;
    let netlist = scoap_circuit();
    let scoap = Scoap::new(&netlist);
    let controllability = |name: &str| {
        let net = net(&netlist, name);
        [
            scoap.controllability(net, false),
            scoap.controllability(net, true),
        ]
    };
    // Inputs cost 1. Each gate adds 1 to the cheapest input values that
    // fix its output.
    for name in ["a", "b", "c"] {
        assert_eq!(controllability(name), [1, 1], "{name}");
    }
    // n = b + c: 0 needs both at 0 (1 + 1), 1 needs one at 1.
    assert_eq!(controllability("n"), [3, 2]);
    // y = a n: 0 needs the cheaper 0 (a, 1), 1 needs both (1 + 2).
    assert_eq!(controllability("y"), [2, 4]);
    assert_eq!(controllability("z"), [2, 2]);
    // w = b XOR n: even parity is b = 1, n = 1 (1 + 2), odd is b = 0,
    // n = 1 (1 + 2).
    assert_eq!(controllability("w"), [4, 4]);
    // m: the select at 0 and a at the value (1 + 1) is cheapest for both.
    assert_eq!(controllability("m"), [3, 3]);
    assert_eq!(controllability("t"), [NEVER, 1]);
    // u = (t c)': 0 needs both at 1 (1 + 1), 1 needs c at 0.
    assert_eq!(controllability("u"), [3, 2]);
    assert_eq!(controllability("x"), [2, 2]);

    let pin = |name: &str, position: usize| {
        scoap.observability(FaultSite::Pin(input_pin(&netlist, name, position)))
    };
    let whole = |name: &str| scoap.observability(stem(&netlist, name));
    for &output in netlist.combinational_outputs() {
        assert_eq!(scoap.observability(FaultSite::Pin(output)), 0);
    }
    for name in ["y", "z", "w", "m", "u"] {
        assert_eq!(whole(name), 0, "{name}");
    }
    // Through y = a n: the other input at 1, plus 1.
    assert_eq!([pin("y", 0), pin("y", 1)], [3, 2]);
    assert_eq!(pin("z", 0), 1);
    // Through w: the other input at its cheaper value, plus 1.
    assert_eq!([pin("w", 0), pin("w", 1)], [3, 2]);
    // Through m: a data input needs the select (1), the select needs the
    // data inputs to differ (a = 0, n = 1: 1 + 2).
    assert_eq!([pin("m", 0), pin("m", 1), pin("m", 2)], [2, 2, 4]);
    assert_eq!([pin("u", 0), pin("u", 1)], [2, 2]);
    // A stem is as observable as its best branch.
    assert_eq!(whole("n"), 2);
    // Through n = b + c: 2 for n, the other input at 0, plus 1.
    assert_eq!([pin("n", 0), pin("n", 1)], [4, 4]);
    assert_eq!(whole("a"), 1);
    assert_eq!(whole("b"), 3);
    assert_eq!(whole("c"), 2);
    assert_eq!(whole("t"), 2);
    // Nothing reads x, so neither it nor the pin that feeds it is seen.
    assert_eq!(whole("x"), NEVER);
    assert_eq!(pin("x", 0), NEVER);

    assert_eq!(Scoap::new(&netlist), scoap);
    assert_eq!(Podem::new(&netlist).scoap(), &scoap);
}

#[test]
fn both_polarities_of_every_fault_of_an_adder_are_detected() {
    let netlist = ripple_adder(2);
    let totals = check_every_fault("ripple adder", &netlist);
    assert_eq!(totals.detected, raw_faults(&netlist).len());
    assert_eq!(totals.exhausted, 0);
}

#[test]
fn a_wide_adder_is_covered_within_a_budget_of_the_order_of_its_inputs() {
    // 33 inputs are beyond a truth table, so each test is checked by
    // replay alone. Every fault of this adder has a test.
    let netlist = ripple_adder(16);
    let inputs = netlist.combinational_inputs().len() as u64;
    assert_eq!(inputs, 33);
    let mut podem = Podem::new(&netlist).limits(Limits {
        decisions: Some(2 * inputs),
        backtracks: Some(inputs),
    });
    for fault in raw_faults(&netlist) {
        let Outcome::Detected(pattern) = podem.generate(fault) else {
            panic!("{fault:?} was not detected: {:?}", podem.statistics());
        };
        assert!(replay_detects(&netlist, fault, &pattern), "{fault:?}");
    }
}

#[test]
fn both_polarities_of_every_fault_of_the_control_circuits_are_detected() {
    for (name, netlist) in [("arbiter", arbiter()), ("selector", selector())] {
        let totals = check_every_fault(name, &netlist);
        assert_eq!(totals.detected, raw_faults(&netlist).len(), "{name}");
        assert_eq!(totals.exhausted, 0, "{name}");
    }
}

#[test]
fn every_primitive_passes_or_blocks_a_fault_as_its_truth_table_says() {
    let netlist = every_gate();
    let totals = check_every_fault("every gate", &netlist);
    // The stuck value of each constant is the only one that cannot show:
    // its stem and its observation pin, for TIE0 at 0 and for TIE1 at 1.
    assert_eq!(totals.exhausted, 4);
    assert_eq!(totals.detected, raw_faults(&netlist).len() - 4);
}

#[test]
fn a_constant_is_detected_without_assigning_an_input() {
    let netlist = every_gate();
    let tie1 = GateKind::ALL
        .iter()
        .position(|&kind| kind == GateKind::Tie1)
        .unwrap();
    let fault = stem(&netlist, &format!("g{tie1}")).stuck_at(false);
    let limits = Limits {
        decisions: Some(0),
        backtracks: Some(0),
    };
    assert_eq!(
        generate(&netlist, fault, limits),
        (detected(&[X, X, X]), statistics(0, 0))
    );
    assert_eq!(
        generate(
            &netlist,
            stem(&netlist, &format!("g{tie1}")).stuck_at(true),
            limits
        ),
        (Outcome::Unresolved(Unresolved::Exhausted), statistics(0, 0))
    );
}

#[test]
fn scan_cells_are_assigned_and_observed_as_pseudo_primary_endpoints() {
    let netlist = scan_counter();
    let inputs: Vec<&str> = netlist
        .combinational_inputs()
        .iter()
        .map(|&net| netlist.net_name(net))
        .collect();
    assert_eq!(inputs, ["en", "q0", "q1"]);
    let totals = check_every_fault("scan counter", &netlist);
    assert_eq!(totals.detected, raw_faults(&netlist).len());

    let [capture0, _] = netlist.pseudo_primary_outputs() else {
        unreachable!()
    };
    // The cell's own data pin stuck at 1 shows when d0 = q0 XOR en is 0.
    // Both inputs cost the same, so q0 goes first and to 0, and en then
    // completes the parity.
    assert_eq!(
        generate(
            &netlist,
            FaultSite::Pin(*capture0).stuck_at(true),
            Limits::none()
        ),
        (detected(&[O, O, X]), statistics(2, 0))
    );
    // d0 is read by cell 0 alone, so this fault shows nowhere else.
    let fault = stem(&netlist, "d0").stuck_at(false);
    assert_eq!(
        generate(&netlist, fault, Limits::none()),
        (detected(&[I, O, X]), statistics(2, 0))
    );
    let good = truth_tables(&netlist, None);
    let faulty = truth_tables(&netlist, Some(fault));
    let differs: Vec<bool> = good.iter().zip(&faulty).map(|(g, f)| g != f).collect();
    assert_eq!(differs, [false, true, false], "carry, cell 0, cell 1");
    // A scan cell output stuck at 0 is set to 1 through the cell. d1 and
    // carry are equally observable and d1 is the earlier gate, and
    // t = q0 en is cheaper at 0, through q0.
    assert_eq!(
        generate(
            &netlist,
            stem(&netlist, "q1").stuck_at(false),
            Limits::none()
        ),
        (detected(&[X, O, I]), statistics(2, 0))
    );
}

#[test]
fn a_branch_fault_is_injected_at_its_own_pin_alone() {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let y = gate(&mut builder, "y", GateKind::Xor, &[a, a]);
    observe(&mut builder, &[y]);
    let netlist = build(builder);
    // Forcing the stem moves both inputs of y = a XOR a together, and y
    // stays 0. One decision and its reversal close the search.
    for stuck_at in [false, true] {
        assert_eq!(
            generate(
                &netlist,
                stem(&netlist, "a").stuck_at(stuck_at),
                Limits::none()
            ),
            (Outcome::Unresolved(Unresolved::Exhausted), statistics(1, 1))
        );
    }
    // Forcing one pin leaves the other on the net.
    for position in 0..2 {
        let pin = FaultSite::Pin(input_pin(&netlist, "y", position));
        assert_eq!(
            generate(&netlist, pin.stuck_at(false), Limits::none()),
            (detected(&[I]), statistics(1, 0))
        );
        assert_eq!(
            generate(&netlist, pin.stuck_at(true), Limits::none()),
            (detected(&[O]), statistics(1, 0))
        );
    }
    check_every_fault("tied xor", &netlist);
}

#[test]
fn equal_costs_are_settled_by_pin_position() {
    for swapped in [false, true] {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let b = input(&mut builder, "b");
        let inputs = if swapped { [b, a] } else { [a, b] };
        let y = gate(&mut builder, "y", GateKind::And, &inputs);
        observe(&mut builder, &[y]);
        let netlist = build(builder);
        // One 0 sets y to 0. a and b cost the same, so the input at
        // position 0 of the gate is the one assigned.
        let expected = if swapped { [X, O] } else { [O, X] };
        assert_eq!(
            generate(&netlist, stem(&netlist, "y").stuck_at(true), Limits::none()),
            (detected(&expected), statistics(1, 0)),
            "swapped: {swapped}"
        );
    }
}

#[test]
fn a_backtrace_takes_the_easiest_input_when_one_decides_and_the_hardest_when_all_must() {
    let netlist = and_chain();
    let scoap = Scoap::new(&netlist);
    let y = net(&netlist, "y");
    let fault = FaultSite::Stem(y).stuck_at(false);
    let mut search = Search::new(&netlist, &scoap, fault);
    assert_eq!(search.analyse(), Status::Objective(y, true));
    // y = n c at 1 needs both. n = a b costs 3 and c costs 1, so n is
    // followed, and of a and b, which cost the same, the first.
    assert_eq!(search.backtrace(y, true), (0, true));
    // At 0 one input is enough, and c costs 1 where n costs 2.
    assert_eq!(search.backtrace(y, false), (2, false));
    assert_eq!(
        generate(&netlist, FaultSite::Stem(y).stuck_at(true), Limits::none()),
        (detected(&[X, X, O]), statistics(1, 0))
    );
    assert_eq!(
        generate(&netlist, fault, Limits::none()),
        (detected(&[I, I, I]), statistics(3, 0))
    );
}

#[test]
fn a_backtrace_follows_the_documented_input_of_every_gate_family() {
    // g = kind(p, q) with q = r', so that p costs 1 and q costs 2 for
    // either value. The inputs are p, r and, for the multiplexer, s.
    let expected = [
        // One 0 decides an AND: the cheap p. A 1 needs both: the dear q,
        // which is r at 0.
        (GateKind::And, (0, false), (1, false)),
        (GateKind::Nand, (1, false), (0, false)),
        (GateKind::Or, (1, true), (0, true)),
        (GateKind::Nor, (0, true), (1, true)),
        // Both inputs are needed whatever the parity: the dear q first,
        // at its cheaper value, and 0 when both cost the same.
        (GateKind::Xor, (1, true), (1, true)),
        (GateKind::Xnor, (1, true), (1, true)),
    ];
    for (kind, zero, one) in expected {
        let mut builder = NetlistBuilder::new();
        let p = input(&mut builder, "p");
        let r = input(&mut builder, "r");
        let q = gate(&mut builder, "q", GateKind::Not, &[r]);
        let g = gate(&mut builder, "g", kind, &[p, q]);
        observe(&mut builder, &[g]);
        let netlist = build(builder);
        let scoap = Scoap::new(&netlist);
        let search = Search::new(&netlist, &scoap, FaultSite::Stem(g).stuck_at(false));
        assert_eq!(search.backtrace(g, false), zero, "{kind} at 0");
        assert_eq!(search.backtrace(g, true), one, "{kind} at 1");
    }

    let mut builder = NetlistBuilder::new();
    let p = input(&mut builder, "p");
    let r = input(&mut builder, "r");
    let s = input(&mut builder, "s");
    let q = gate(&mut builder, "q", GateKind::Not, &[r]);
    let g = gate(&mut builder, "g", GateKind::Mux, &[p, q, s]);
    observe(&mut builder, &[g]);
    let netlist = build(builder);
    let scoap = Scoap::new(&netlist);
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(g).stuck_at(false));
    // Through p costs 1 + 1 and through q costs 1 + 2: p first, then the
    // select that picks it.
    assert_eq!(search.backtrace(g, true), (0, true));
    search.decide(0, true, false);
    assert_eq!(search.backtrace(g, true), (2, false));
    // p now holds 1, so a 0 can only come through q, which is r at 1.
    assert_eq!(search.backtrace(g, false), (1, true));
    search.decide(2, true, false);
    // With the select at 1 the output is q.
    assert_eq!(search.backtrace(g, false), (1, true));
}

#[test]
fn the_objective_is_the_input_value_that_passes_the_fault_effect() {
    let mut builder = NetlistBuilder::new();
    let d0 = input(&mut builder, "d0");
    let d1 = input(&mut builder, "d1");
    let s = input(&mut builder, "s");
    let y = gate(&mut builder, "y", GateKind::Mux, &[d0, d1, s]);
    observe(&mut builder, &[y]);
    let netlist = build(builder);
    let scoap = Scoap::new(&netlist);
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(d0).stuck_at(false));
    assert_eq!(search.analyse(), Status::Objective(d0, true));
    search.decide(0, true, false);
    assert_eq!(search.values[d0.index()], Value::D);
    assert_eq!(search.values[y.index()], Value::X);
    // Either value of d1 leaves y X. The select at 0 puts D on y.
    assert_eq!(search.analyse(), Status::Objective(s, false));
    assert_eq!(search.frontier, [driver(&netlist, "y")]);
    search.decide(2, false, false);
    assert_eq!(search.values[y.index()], Value::D);
    assert_eq!(search.analyse(), Status::Detected);

    // An AND passes D only with its other inputs at 1.
    let netlist = and_chain();
    let scoap = Scoap::new(&netlist);
    let a = net(&netlist, "a");
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(a).stuck_at(true));
    assert_eq!(search.analyse(), Status::Objective(a, false));
    search.decide(0, false, false);
    assert_eq!(search.values[a.index()], Value::Dbar);
    assert_eq!(
        search.analyse(),
        Status::Objective(net(&netlist, "b"), true)
    );
}

#[test]
fn a_d_frontier_with_no_x_path_is_blocked() {
    let netlist = and_chain();
    let scoap = Scoap::new(&netlist);
    let a = net(&netlist, "a");
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(a).stuck_at(false));
    // c = 0 fixes y = (a b) c at 0 whatever n = a b becomes.
    search.decide(2, false, false);
    assert_eq!(search.values[net(&netlist, "y").index()], Value::Zero);
    search.decide(0, true, false);
    assert_eq!(search.values[a.index()], Value::D);
    assert_eq!(search.values[net(&netlist, "n").index()], Value::X);
    // n's gate is a D-frontier, but nothing X leads from n to an output.
    assert_eq!(search.analyse(), Status::Blocked);
    assert_eq!(search.frontier, [driver(&netlist, "n")]);

    // With c open the same frontier has an X-path through y.
    let mut search = Search::new(&netlist, &scoap, FaultSite::Stem(a).stuck_at(false));
    search.decide(0, true, false);
    assert_eq!(
        search.analyse(),
        Status::Objective(net(&netlist, "b"), true)
    );
}

#[test]
fn the_x_path_check_prunes_a_path_closed_by_a_constant() {
    // y = (a b) 0: the constant closes the only path from a.
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let zero = gate(&mut builder, "zero", GateKind::Tie0, &[]);
    let n = gate(&mut builder, "n", GateKind::And, &[a, b]);
    let y = gate(&mut builder, "y", GateKind::And, &[n, zero]);
    observe(&mut builder, &[y]);
    let netlist = build(builder);
    // a = 1 activates the fault, the frontier at n has no X-path, and
    // a = 0 does not activate it. b is never tried.
    assert_eq!(
        generate(&netlist, FaultSite::Stem(a).stuck_at(false), Limits::none()),
        (Outcome::Unresolved(Unresolved::Exhausted), statistics(1, 1))
    );
    check_every_fault("closed path", &netlist);
}

#[test]
fn backtracking_restores_the_implied_values() {
    let netlist = ripple_adder(2);
    let scoap = Scoap::new(&netlist);
    let fault = stem(&netlist, "h0").stuck_at(true);
    let mut search = Search::new(&netlist, &scoap, fault);
    let start = search.values.clone();
    let mut snapshots = vec![(search.values.clone(), search.assignment.clone())];
    for (input, value) in [(1, true), (2, true), (0, false), (3, true)] {
        search.decide(input, value, false);
        search.audit();
        snapshots.push((search.values.clone(), search.assignment.clone()));
    }
    // a0 = b0 = 1 makes the half sum 0, which the fault turns into D̄.
    assert_eq!(search.values[net(&netlist, "h0").index()], Value::Dbar);
    assert_ne!(search.values, start);
    while let Some(decision) = search.decisions.pop() {
        snapshots.pop();
        search.undo(decision);
        search.audit();
        let (values, assignment) = snapshots.last().unwrap();
        assert_eq!(&search.values, values);
        assert_eq!(&search.assignment, assignment);
    }
    assert_eq!(search.values, start);
    assert!(search.trail.is_empty());
}

#[test]
fn a_wrong_first_choice_is_reversed() {
    let netlist = masked_or();
    let fault = stem(&netlist, "n").stuck_at(false);
    // p is the first cheapest way to n = 1, and p = 1 sets y = n p' to 0.
    // Reversing it leaves q to activate the fault with the path open.
    assert_eq!(
        generate(&netlist, fault, Limits::none()),
        (detected(&[O, I]), statistics(2, 1))
    );
    check_every_fault("masked or", &netlist);
}

#[test]
fn a_spent_budget_leaves_an_unfinished_search_unresolved() {
    let netlist = masked_or();
    let fault = stem(&netlist, "n").stuck_at(false);
    assert_ne!(detecting_vectors(&netlist, fault), 0);
    let limited = |decisions, backtracks| {
        let limits = Limits {
            decisions,
            backtracks,
        };
        generate(&netlist, fault, limits)
    };
    // The search needs two decisions and one backtrack.
    assert_eq!(
        limited(None, Some(0)),
        (
            Outcome::Unresolved(Unresolved::BacktrackLimit),
            statistics(1, 0)
        )
    );
    assert_eq!(
        limited(Some(1), None),
        (
            Outcome::Unresolved(Unresolved::DecisionLimit),
            statistics(1, 1)
        )
    );
    assert_eq!(
        limited(Some(0), None),
        (
            Outcome::Unresolved(Unresolved::DecisionLimit),
            statistics(0, 0)
        )
    );
    assert_eq!(
        limited(Some(2), Some(1)),
        (detected(&[O, I]), statistics(2, 1))
    );
    assert_eq!(Limits::default(), Limits::none());
    assert_eq!(limited(None, None), limited(Some(2), Some(1)));
}

#[test]
fn a_redundant_fault_is_left_unresolved_and_never_called_redundant() {
    let netlist = consensus();
    let fault = stem(&netlist, "t3").stuck_at(false);
    assert_eq!(detecting_vectors(&netlist, fault), 0);
    // b = 1 and c = 1 activate the fault. Either value of a then sets one
    // of the other products, and so y, to 1. Reversing c and then b
    // leaves the fault inactive. Three decisions, each tried both ways.
    assert_eq!(
        generate(&netlist, fault, Limits::none()),
        (Outcome::Unresolved(Unresolved::Exhausted), statistics(3, 3))
    );
    // Short of that the search is unfinished, and says which limit ended
    // it.
    let limits = Limits {
        decisions: None,
        backtracks: Some(2),
    };
    assert_eq!(
        generate(&netlist, fault, limits),
        (
            Outcome::Unresolved(Unresolved::BacktrackLimit),
            statistics(3, 2)
        )
    );
    let totals = check_every_fault("consensus", &netlist);
    assert!(totals.exhausted > 0 && totals.detected > 0);
}

#[test]
fn unresolved_reasons_read_as_what_ended_the_search() {
    let text = |reason: Unresolved| reason.to_string();
    assert_eq!(text(Unresolved::DecisionLimit), "decision limit reached");
    assert_eq!(text(Unresolved::BacktrackLimit), "backtrack limit reached");
    assert_eq!(
        text(Unresolved::Exhausted),
        "search exhausted without a test"
    );
    assert_eq!(
        text(Unresolved::Unverified),
        "test not confirmed by fault simulation"
    );
}

#[test]
fn a_test_the_simulator_does_not_confirm_is_withheld() {
    let netlist = and_chain();
    let fault = stem(&netlist, "y").stuck_at(false);
    // y stuck at 0 shows only with every input at 1.
    assert_eq!(
        confirm(&netlist, fault, Pattern::new([I, I, I])),
        detected(&[I, I, I])
    );
    for values in [[I, I, X], [I, I, O], [X, X, X]] {
        assert_eq!(
            confirm(&netlist, fault, Pattern::new(values)),
            Outcome::Unresolved(Unresolved::Unverified),
            "{values:?}"
        );
    }
    assert_eq!(
        confirm(&netlist, fault, Pattern::new([I, I])),
        Outcome::Unresolved(Unresolved::Unverified),
        "a pattern of the wrong length"
    );
}

#[test]
fn outcomes_and_counters_do_not_depend_on_what_ran_before() {
    for netlist in [ripple_adder(2), arbiter(), scan_counter(), consensus()] {
        let faults = raw_faults(&netlist);
        let mut forward = Podem::new(&netlist);
        let first: Vec<(Outcome, Statistics)> = faults
            .iter()
            .map(|&fault| (forward.generate(fault), forward.statistics()))
            .collect();
        let again: Vec<(Outcome, Statistics)> = faults
            .iter()
            .map(|&fault| (forward.generate(fault), forward.statistics()))
            .collect();
        assert_eq!(first, again);
        let mut backward = Podem::new(&netlist);
        let mut reversed: Vec<(Outcome, Statistics)> = faults
            .iter()
            .rev()
            .map(|&fault| (backward.generate(fault), backward.statistics()))
            .collect();
        reversed.reverse();
        assert_eq!(first, reversed);
        assert_eq!(forward.netlist(), &netlist);
    }
}

#[test]
fn random_circuits_agree_with_their_truth_tables_under_any_budget() {
    let tight = Limits {
        decisions: Some(3),
        backtracks: Some(1),
    };
    let mut totals = Totals::default();
    let (mut kinds, mut cells, mut stopped) = (Vec::new(), 0, 0);
    for seed in 0..80 {
        let netlist = random_circuit(seed);
        let name = format!("seed {seed}");
        let found = check_every_fault(&name, &netlist);
        totals.detected += found.detected;
        totals.exhausted += found.exhausted;
        totals.backtracks += found.backtracks;
        cells += netlist.num_scan_cells();
        kinds.extend(netlist.gates().map(|gate| netlist.gate(gate).kind()));

        // A limited search is the unlimited one cut short: it ends the
        // same way or at the limit the unlimited search went on past.
        let mut free = Podem::new(&netlist);
        let mut bounded = Podem::new(&netlist).limits(tight);
        for fault in raw_faults(&netlist) {
            let full = free.generate(fault);
            match bounded.generate(fault) {
                Outcome::Unresolved(Unresolved::DecisionLimit) => {
                    assert!(free.statistics().decisions > 3, "{name}: {fault:?}");
                    assert_eq!(bounded.statistics().decisions, 3, "{name}: {fault:?}");
                    stopped += 1;
                }
                Outcome::Unresolved(Unresolved::BacktrackLimit) => {
                    assert!(free.statistics().backtracks > 1, "{name}: {fault:?}");
                    assert_eq!(bounded.statistics().backtracks, 1, "{name}: {fault:?}");
                    stopped += 1;
                }
                finished => {
                    assert_eq!(finished, full, "{name}: {fault:?}");
                    assert_eq!(bounded.statistics(), free.statistics(), "{name}: {fault:?}");
                }
            }
        }
    }
    // The circuits reach every primitive, scan cells, undetectable faults,
    // searches that backtrack and searches a tight budget stops.
    kinds.sort_unstable();
    kinds.dedup();
    assert_eq!(kinds, GateKind::ALL);
    assert!(cells > 0);
    assert!(totals.detected > 0 && totals.exhausted > 0);
    assert!(totals.backtracks > 0);
    assert!(stopped > 0);
}

#[test]
#[should_panic(expected = "site outside the fault universe")]
fn a_stem_outside_the_netlist_is_refused() {
    let netlist = masked_or();
    let beyond = NetId(netlist.num_nets() as u32);
    Podem::new(&netlist).generate(FaultSite::Stem(beyond).stuck_at(false));
}

#[test]
#[should_panic(expected = "site outside the fault universe")]
fn a_pin_outside_the_netlist_is_refused() {
    let netlist = masked_or();
    let beyond = PinId(netlist.num_pins() as u32);
    Podem::new(&netlist).generate(FaultSite::Pin(beyond).stuck_at(true));
}
