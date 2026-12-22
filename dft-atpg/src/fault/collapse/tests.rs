//! Scalar observations and hand-derived counts for structural collapse.
use std::collections::{BTreeMap, BTreeSet};

use super::*;
use crate::fault::{GateKind, NetlistBuilder};

// Provenance: original construction. y = a AND b, with independent inputs.
// Three stems and three pins produce twelve faults. Each stem has one pin
// (six merges), and either input SA0 forces y=0 (two more merges).
// Either input SA1 detection implies y SA1 detection (one removal).
#[test]
fn two_input_and_has_four_equivalence_classes_and_three_targets() {
    let mut b = NetlistBuilder::new();
    let (a, x, y) = (b.net("a"), b.net("b"), b.net("y"));
    b.add_primary_input(a);
    b.add_primary_input(x);
    let g = b.add_gate(GateKind::And, y, &[a, x]);
    b.add_primary_output(y);
    let graph = b.build().unwrap();
    verify(&graph, 12, 4, 3);
    let faults = CollapsedFaults::new(&graph);
    let pin_fault = |pin, stuck_at| StuckAtFault {
        site: FaultSite::Pin(pin),
        stuck_at,
    };
    let first = pin_fault(graph.gate(g).input_pin(0), true);
    let second = pin_fault(graph.gate(g).input_pin(1), true);
    let po = graph.primary_outputs()[0];
    assert_eq!(
        faults.representatives(),
        &[first, second, pin_fault(po, false)]
    );
    assert_eq!(faults.raw_count(), 12);
    assert_eq!(faults.collapsed_count(), 3);
    assert_eq!(faults.retention_ratio(), 0.25);
    let mapped = faults.mapping(pin_fault(po, true));
    assert_eq!(mapped.equivalence_class, pin_fault(po, true));
    assert_eq!(mapped.representative, first);
    assert_eq!(
        faults.coverage(|f| f == first),
        FaultCoverage {
            detected_representatives: 1,
            inferred_raw_detections: 4,
        }
    );
}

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

// Independent scalar injection. Each stem is forced when its driver writes
// it, each pin when its consumer reads it. Compare every boundary pin.
fn response(graph: &Netlist, pattern: usize, injection: Option<StuckAtFault>) -> Vec<bool> {
    let force = |site, good| match injection {
        Some(f) if f.site == site => f.stuck_at,
        _ => good,
    };
    let read =
        |values: &[bool], pin| force(FaultSite::Pin(pin), values[graph.pin(pin).net.index()]);
    let mut values = vec![false; graph.num_nets()];
    for (bit, &net) in graph.combinational_inputs().iter().enumerate() {
        values[net.index()] = force(FaultSite::Stem(net), pattern & (1 << bit) != 0);
    }
    for &id in graph.topological_order() {
        let g = graph.gate(id);
        let mut pins = g.input_pins().map(|pin| read(&values, pin));
        let value = match g.kind() {
            GateKind::Tie0 => false,
            GateKind::Tie1 => true,
            GateKind::Buf => pins.next().unwrap(),
            GateKind::Not => !pins.next().unwrap(),
            GateKind::And => pins.all(|v| v),
            GateKind::Nand => !pins.all(|v| v),
            GateKind::Or => pins.any(|v| v),
            GateKind::Nor => !pins.any(|v| v),
            GateKind::Xor => pins.fold(false, |a, b| a ^ b),
            GateKind::Xnor => pins.fold(true, |a, b| a ^ b),
            GateKind::Mux => {
                let d0 = pins.next().unwrap();
                let d1 = pins.next().unwrap();
                let select = pins.next().unwrap();
                if select {
                    d1
                } else {
                    d0
                }
            }
        };
        values[g.output().index()] = force(FaultSite::Stem(g.output()), value);
    }
    graph
        .combinational_outputs()
        .iter()
        .map(|&pin| read(&values, pin))
        .collect()
}

fn verify(graph: &Netlist, raw: usize, classes: usize, selected: usize) {
    let faults = CollapsedFaults::new(graph);
    assert_eq!(faults, CollapsedFaults::new(graph));
    assert_eq!(
        (faults.raw_count(), faults.collapsed_count()),
        (raw, selected)
    );
    assert_eq!(
        faults
            .mappings()
            .iter()
            .map(|m| m.equivalence_class)
            .collect::<BTreeSet<_>>()
            .len(),
        classes
    );

    let patterns = 1 << graph.combinational_inputs().len();
    let good: Vec<_> = (0..patterns).map(|p| response(graph, p, None)).collect();
    let mut detects = BTreeMap::new();
    for site in graph
        .nets()
        .map(FaultSite::Stem)
        .chain(graph.pins().map(FaultSite::Pin))
    {
        for stuck_at in [false, true] {
            let fault = StuckAtFault { site, stuck_at };
            let table: Vec<_> = good
                .iter()
                .enumerate()
                .map(|(p, expected)| response(graph, p, Some(fault)) != *expected)
                .collect();
            detects.insert(fault, table);
        }
    }
    assert!(detects
        .keys()
        .copied()
        .eq(faults.mappings().iter().map(|m| m.fault)));
    assert!(faults
        .representatives()
        .windows(2)
        .all(|pair| pair[0] < pair[1]));
    for m in faults.mappings() {
        assert_eq!(faults.mapping(m.fault), m);
        assert_eq!(detects[&m.fault], detects[&m.equivalence_class], "{m:?}");
        assert_eq!(
            faults.mapping(m.equivalence_class).equivalence_class,
            m.equivalence_class
        );
        assert!(faults
            .representatives()
            .binary_search(&m.representative)
            .is_ok());
        assert_eq!(
            faults.mapping(m.representative).representative,
            m.representative
        );
        for (&rep, &actual) in detects[&m.representative].iter().zip(&detects[&m.fault]) {
            assert!(!rep || actual, "{m:?}");
        }
    }
    for p in 0..patterns {
        let coverage = faults.coverage(|f| detects[&f][p]);
        assert_eq!(
            coverage.detected_representatives,
            faults
                .representatives()
                .iter()
                .filter(|f| detects[f][p])
                .count()
        );
        assert_eq!(
            coverage.inferred_raw_detections,
            faults
                .mappings()
                .iter()
                .filter(|m| detects[&m.representative][p])
                .count()
        );
        assert!(
            coverage.inferred_raw_detections <= detects.values().filter(|table| table[p]).count()
        );
    }
}

// Provenance: original construction. Observe the output of one primitive,
// with independent inputs. All n+1 stems have one sink, so wire merging
// leaves 2(n+1) classes. A unate reduction merges n controlling faults
// and drops one output class. Unary gates merge both polarities.
#[test]
fn every_primitive_obeys_its_local_rules() {
    use GateKind::*;
    for kind in GateKind::ALL {
        let (arity, classes, selected) = match kind {
            Tie0 | Tie1 => (0, 2, 2),
            Buf | Not => (1, 2, 2),
            And | Nand | Or | Nor => (3, 5, 4),
            Mux | Xor | Xnor => (3, 8, 8),
        };
        let mut b = NetlistBuilder::new();
        let inputs: Vec<_> = (0..arity)
            .map(|i| input(&mut b, &format!("x{i}")))
            .collect();
        let y = gate(&mut b, "y", kind, &inputs);
        b.add_primary_output(y);
        verify(&b.build().unwrap(), 4 * (arity + 1), classes, selected);
    }
}

// Provenance: original construction. Reverse-declare y = !((a & b) & c).
// Six one-sink stems leave 12 faults after wire merging. The NOT and two
// ANDs merge six more, then the two AND output SA1 classes are covered.
#[test]
fn dominance_resolves_through_two_gates_and_an_inverter() {
    let mut b = NetlistBuilder::new();
    let [a, x, c] = ["a", "b", "c"].map(|n| input(&mut b, n));
    let [ab, abc, y] = ["ab", "abc", "y"].map(|n| b.net(n));
    b.add_gate(GateKind::Not, y, &[abc]);
    b.add_gate(GateKind::And, abc, &[ab, c]);
    let first = b.add_gate(GateKind::And, ab, &[a, x]);
    b.add_primary_output(y);
    let graph = b.build().unwrap();
    verify(&graph, 24, 6, 4);
    let faults = CollapsedFaults::new(&graph);
    let po = FaultSite::Pin(graph.primary_outputs()[0]).stuck_at(false);
    assert_eq!(
        faults.mapping(po).representative,
        FaultSite::Pin(graph.gate(first).input_pin(0)).stuck_at(true)
    );
}

// Provenance: original construction. Observe q XOR q at scan D while an
// unrelated primary input drives the primary output. Only the two output
// wires have a single sink. Neither tied branch is equivalent to q's stem.
#[test]
fn tied_xor_branches_are_independent_and_scan_d_is_observed() {
    let mut b = NetlistBuilder::new();
    let a = input(&mut b, "a");
    b.add_primary_output(a);
    let q = b.net("q");
    let d = b.net("d");
    let xor = b.add_gate(GateKind::Xor, d, &[q, q]);
    b.add_scan_cell(q, d);
    let graph = b.build().unwrap();
    verify(&graph, 14, 10, 10);
    let p = 2; // a=0, q=1
    let good = response(&graph, p, None);
    assert_eq!(good, [false, false]);
    assert_eq!(
        good,
        response(&graph, p, Some(FaultSite::Stem(q).stuck_at(false)))
    );
    for pin in graph.gate(xor).input_pins() {
        assert_eq!(
            response(&graph, p, Some(FaultSite::Pin(pin).stuck_at(false))),
            [false, true]
        );
    }
}

// Provenance: original construction. Observe x and (1 AND x). The x stem
// has two sinks, and the other two stems have one sink each. The AND merges
// two controlling faults and removes one class by directional dominance.
#[test]
fn an_undetectable_representative_cannot_establish_raw_coverage() {
    let mut b = NetlistBuilder::new();
    let x = input(&mut b, "x");
    let one = gate(&mut b, "one", GateKind::Tie1, &[]);
    let y = gate(&mut b, "y", GateKind::And, &[one, x]);
    b.add_primary_output(x);
    b.add_primary_output(y);
    let graph = b.build().unwrap();
    verify(&graph, 14, 8, 7);
    let faults = CollapsedFaults::new(&graph);
    let y_sa1 = FaultSite::Stem(y).stuck_at(true);
    let rep = faults.mapping(y_sa1).representative;
    assert_ne!(rep, faults.mapping(y_sa1).equivalence_class);
    for p in 0..2 {
        assert_eq!(response(&graph, p, None), response(&graph, p, Some(rep)));
    }
    let good = response(&graph, 0, None);
    let detected = |f| response(&graph, 0, Some(f)) != good;
    assert!(detected(y_sa1));
    assert!(
        faults.coverage(detected).inferred_raw_detections
            < faults
                .mappings()
                .iter()
                .filter(|m| detected(m.fault))
                .count()
    );
    assert_eq!(
        faults.coverage(|_| false),
        FaultCoverage {
            detected_representatives: 0,
            inferred_raw_detections: 0
        }
    );
}

// Provenance: original construction. With no pins, each driven net adds two
// unobservable stem faults and there are no wire or gate-input merges.
#[test]
fn empty_and_dangling_universes() {
    let mut b = NetlistBuilder::new();
    let empty = NetlistBuilder::new().build().unwrap();
    verify(&empty, 0, 0, 0);
    assert_eq!(CollapsedFaults::new(&empty).retention_ratio(), 0.0);
    input(&mut b, "unused");
    let dangling = b.build().unwrap();
    verify(&dangling, 2, 2, 2);
    assert_eq!(CollapsedFaults::new(&dangling).retention_ratio(), 1.0);
}

// Provenance: original construction. Ripple the full-adder equations
// p = a XOR b, s = p XOR c, g = ab, t = pc, c_next = g OR t.
// For w stages there are 7w+1 nets and 11w+1 pins, hence 36w+4 faults.
// The single-sink nets (s, g, t per stage and final carry) merge 6w+2.
// Each AND/AND/OR stage then merges 6 controlling faults: 24w+2 classes.
// The g and t SA1s share the OR's controlling class, so dominance removes
// that class only once plus the carry SA0 class per stage: 22w+2 retained.
fn ripple_adder(width: usize) -> Netlist {
    let mut b = NetlistBuilder::new();
    let mut carry = input(&mut b, "cin");
    for i in 0..width {
        let a = input(&mut b, &format!("a{i}"));
        let x = input(&mut b, &format!("b{i}"));
        let p = gate(&mut b, &format!("p{i}"), GateKind::Xor, &[a, x]);
        let sum = gate(&mut b, &format!("s{i}"), GateKind::Xor, &[p, carry]);
        let g = gate(&mut b, &format!("g{i}"), GateKind::And, &[a, x]);
        let t = gate(&mut b, &format!("t{i}"), GateKind::And, &[p, carry]);
        carry = gate(&mut b, &format!("carry{i}"), GateKind::Or, &[g, t]);
        b.add_primary_output(sum);
    }
    b.add_primary_output(carry);
    b.build().unwrap()
}

#[test]
fn one_and_four_bit_adders() {
    verify(&ripple_adder(1), 40, 26, 24);
    verify(&ripple_adder(4), 148, 98, 90);
}

// Provenance: original construction. Build c17 from its six NAND equations.
// Let u=!(ac), v=!(cd), w=!(bv), x=!(ve); observe !(uw) and !(wx).
// 11 stems + 14 pins give 50 faults. All stems except c, v and w have
// one sink (16 merges). Six NANDs merge 12 controlling faults. Their six
// output SA0 classes are distinct dominance targets: 22 classes, 16 retained.
#[test]
fn c17_equations() {
    let mut b = NetlistBuilder::new();
    let [a, x2, c, d, e] = ["a", "b", "c", "d", "e"].map(|n| input(&mut b, n));
    let mut nand = |name, left, right| gate(&mut b, name, GateKind::Nand, &[left, right]);
    let u = nand("u", a, c);
    let v = nand("v", c, d);
    let w = nand("w", x2, v);
    let x = nand("x", v, e);
    let y = nand("y", u, w);
    let z = nand("z", w, x);
    b.add_primary_output(y);
    b.add_primary_output(z);
    verify(&b.build().unwrap(), 50, 22, 16);
}
