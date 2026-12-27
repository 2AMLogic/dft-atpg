//! Hand-derived classes for the transition fault universe.
use std::collections::BTreeSet;

use super::*;
use crate::common::{gate, input};
use crate::fault::{CollapsedFaults, NetId, NetlistBuilder};

const RISE: Transition = Transition::SlowToRise;
const FALL: Transition = Transition::SlowToFall;

#[test]
fn a_transition_holds_the_value_its_stuck_at_fault_forces() {
    let site = FaultSite::Stem(NetId(3));
    assert_eq!(
        site.slow_to_rise().stuck_at(),
        StuckAtFault {
            site,
            stuck_at: false
        }
    );
    assert_eq!(
        site.slow_to_fall().stuck_at(),
        StuckAtFault {
            site,
            stuck_at: true
        }
    );
    assert_eq!(RISE.opposite(), FALL);
    assert_eq!(FALL.opposite(), RISE);
}

fn fault(site: FaultSite, transition: Transition) -> TransitionFault {
    TransitionFault { site, transition }
}

fn stem(netlist: &Netlist, name: &str, transition: Transition) -> TransitionFault {
    fault(FaultSite::Stem(netlist.net_id(name).unwrap()), transition)
}

/// Every fault whose representative is that of `fault`.
fn class(faults: &CollapsedTransitionFaults, fault: TransitionFault) -> BTreeSet<TransitionFault> {
    let representative = faults.mapping(fault).representative;
    faults
        .mappings()
        .iter()
        .map(|m| m.fault)
        .filter(|fault| faults.mapping(*fault).representative == representative)
        .collect()
}

fn set(faults: &[TransitionFault]) -> BTreeSet<TransitionFault> {
    faults.iter().copied().collect()
}

/// Checks the map against the raw universe and the shape of the classes.
fn verify(graph: &Netlist, raw: usize, classes: usize) -> CollapsedTransitionFaults {
    let faults = CollapsedTransitionFaults::new(graph);
    assert_eq!(faults, CollapsedTransitionFaults::new(graph));
    assert_eq!(
        (faults.raw_count(), faults.collapsed_count()),
        (raw, classes)
    );
    // Every fault of the universe exactly once, in raw order.
    assert!(faults
        .mappings()
        .iter()
        .map(|m| m.fault)
        .eq(transition_faults(graph)));
    assert_eq!(
        faults.raw_count(),
        2 * (graph.num_nets() + graph.num_pins())
    );
    // The representatives are the distinct representatives, in raw order.
    let distinct: BTreeSet<TransitionFault> =
        faults.mappings().iter().map(|m| m.representative).collect();
    assert_eq!(distinct.len(), classes);
    assert_eq!(faults.representatives().len(), classes);
    assert!(faults
        .representatives()
        .iter()
        .copied()
        .eq(distinct.iter().copied()));
    for &representative in faults.representatives() {
        assert_eq!(
            faults.mapping(representative).representative,
            representative
        );
    }
    for m in faults.mappings() {
        assert_eq!(faults.mapping(m.fault), m);
        // A class is closed: the representative of a member is a member,
        // and it maps to itself.
        let at = faults.mapping(m.representative);
        assert_eq!(at.representative, m.representative);
        assert_eq!(at.fault, m.representative);
    }
    faults
}

// Provenance: original construction. q -> n1 -> n2 -> d, three inverters,
// and the cell that drives q captures d. Four nets and four pins give
// sixteen faults. Every net has one sink and each inverter turns the edge
// over, so a rise held back anywhere is a fall held back at d: two classes
// of eight.
#[test]
fn an_inverter_chain_is_two_classes() {
    let mut b = NetlistBuilder::new();
    let (q, n1, n2, d) = (b.net("q"), b.net("n1"), b.net("n2"), b.net("d"));
    b.add_gate(GateKind::Not, n1, &[q]);
    b.add_gate(GateKind::Not, n2, &[n1]);
    b.add_gate(GateKind::Not, d, &[n2]);
    b.add_scan_cell(q, d);
    let graph = b.build().unwrap();
    let faults = verify(&graph, 16, 2);
    let data = FaultSite::Pin(graph.pseudo_primary_outputs()[0]);
    let first_input = FaultSite::Pin(graph.pins().next().unwrap());
    let rises = [
        stem(&graph, "q", RISE),
        fault(first_input, RISE),
        stem(&graph, "n1", FALL),
        stem(&graph, "n2", RISE),
        stem(&graph, "d", FALL),
    ];
    let falls = [
        stem(&graph, "q", FALL),
        fault(first_input, FALL),
        stem(&graph, "n1", RISE),
        stem(&graph, "n2", FALL),
        stem(&graph, "d", RISE),
    ];
    for member in rises {
        assert_eq!(faults.mapping(member).representative, fault(data, FALL));
    }
    for member in falls {
        assert_eq!(faults.mapping(member).representative, fault(data, RISE));
    }
    assert_eq!(
        faults.representatives(),
        [fault(data, RISE), fault(data, FALL)]
    );
}

// Provenance: original construction. The cell output q feeds a buffer
// chain q -> b1 -> y, observed, and an inverter d = NOT q, captured. Nine
// sites give eighteen faults. q has two sinks, so its stem joins no pin:
// the buffer chain is two classes of five, the inverter two classes of
// three, and q two classes of one.
#[test]
fn a_buffer_chain_keeps_the_edge_and_a_fanout_stem_stands_alone() {
    let mut b = NetlistBuilder::new();
    let (q, b1, y, d) = (b.net("q"), b.net("b1"), b.net("y"), b.net("d"));
    let first = b.add_gate(GateKind::Buf, b1, &[q]);
    let second = b.add_gate(GateKind::Buf, y, &[b1]);
    b.add_primary_output(y);
    let inverter = b.add_gate(GateKind::Not, d, &[q]);
    b.add_scan_cell(q, d);
    let graph = b.build().unwrap();
    let faults = verify(&graph, 18, 6);
    let observed = FaultSite::Pin(graph.primary_outputs()[0]);
    let data = FaultSite::Pin(graph.pseudo_primary_outputs()[0]);
    let pin = |gate, position| FaultSite::Pin(graph.gate(gate).input_pin(position));
    for edge in [RISE, FALL] {
        assert_eq!(
            class(&faults, fault(observed, edge)),
            set(&[
                fault(pin(first, 0), edge),
                stem(&graph, "b1", edge),
                fault(pin(second, 0), edge),
                stem(&graph, "y", edge),
                fault(observed, edge),
            ])
        );
        // The inverter's input pin is at the other edge.
        assert_eq!(
            class(&faults, fault(data, edge)),
            set(&[
                fault(pin(inverter, 0), edge.opposite()),
                stem(&graph, "d", edge),
                fault(data, edge),
            ])
        );
        assert_eq!(
            class(&faults, stem(&graph, "q", edge)),
            set(&[stem(&graph, "q", edge)])
        );
    }
}

// Provenance: original construction. `n = NOT q` is observed and read by
// `y = n AND i`, which the cell captures and which is observed too. Ten
// sites give twenty faults. The two sinks of n keep its stem apart from
// its pin, which the inverter rule joins to the stem at the opposite edge;
// the single sink of q joins that pin too. The two sinks of y keep its
// stem apart from the cell's data input, the stem of i joins its one pin,
// and the four pins that read n, observe n or observe y stand alone:
// fourteen classes.
#[test]
fn a_fanout_stem_joins_its_inverter_pin_and_no_pin_of_its_own() {
    let mut b = NetlistBuilder::new();
    let i = input(&mut b, "i");
    let (q, n, y) = (b.net("q"), b.net("n"), b.net("y"));
    let inverter = b.add_gate(GateKind::Not, n, &[q]);
    b.add_primary_output(n);
    let and = b.add_gate(GateKind::And, y, &[n, i]);
    b.add_primary_output(y);
    b.add_scan_cell(q, y);
    let graph = b.build().unwrap();
    let faults = verify(&graph, 20, 14);
    let observed = FaultSite::Pin(graph.primary_outputs()[0]);
    let out = FaultSite::Pin(graph.primary_outputs()[1]);
    let data = FaultSite::Pin(graph.pseudo_primary_outputs()[0]);
    let pin = |gate, position| FaultSite::Pin(graph.gate(gate).input_pin(position));
    assert_eq!(
        class(&faults, stem(&graph, "n", RISE)),
        set(&[
            fault(pin(inverter, 0), FALL),
            stem(&graph, "q", FALL),
            stem(&graph, "n", RISE),
        ])
    );
    assert_eq!(
        class(&faults, stem(&graph, "n", FALL)),
        set(&[
            fault(pin(inverter, 0), RISE),
            stem(&graph, "q", RISE),
            stem(&graph, "n", FALL),
        ])
    );
    for edge in [RISE, FALL] {
        assert_eq!(
            class(&faults, stem(&graph, "i", edge)),
            set(&[stem(&graph, "i", edge), fault(pin(and, 1), edge)])
        );
        // Nothing else joins: not the AND, whose output has two sinks,
        // nor any pin that reads or observes a net with several sinks.
        for alone in [
            fault(pin(and, 0), edge),
            stem(&graph, "y", edge),
            fault(observed, edge),
            fault(out, edge),
            fault(data, edge),
        ] {
            assert_eq!(class(&faults, alone), set(&[alone]), "{edge:?}");
        }
        assert_ne!(
            faults.mapping(fault(pin(and, 0), edge)).representative,
            faults.mapping(stem(&graph, "y", edge)).representative
        );
    }
}

// Provenance: original construction. One primitive on independent inputs,
// observed. Each input stem has one sink and shares its pin's class, and
// the output stem shares the observation pin's. A unary gate joins input
// and output, at the same edge or at opposite ones: two classes. Every
// other kind leaves its pins apart: two per input and two for the output.
#[test]
fn every_primitive_obeys_its_local_rules() {
    use crate::fault::Arity;
    for kind in GateKind::ALL {
        let arity = match kind.arity() {
            Arity::Exactly(count) => count,
            Arity::AtLeast(_) => 2,
        };
        let mut b = NetlistBuilder::new();
        let inputs: Vec<_> = (0..arity)
            .map(|i| input(&mut b, &format!("x{i}")))
            .collect();
        let y = gate(&mut b, "y", kind, &inputs);
        b.add_primary_output(y);
        let graph = b.build().unwrap();
        let classes = match kind {
            GateKind::Buf | GateKind::Not => 2,
            _ => 2 * arity + 2,
        };
        let faults = verify(&graph, 4 * (arity + 1), classes);
        let observed = FaultSite::Pin(graph.primary_outputs()[0]);
        let only = graph.gates().next().unwrap();
        for edge in [RISE, FALL] {
            let mut expected = set(&[fault(observed, edge), stem(&graph, "y", edge)]);
            if let Some(input_edge) = match kind {
                GateKind::Buf => Some(edge),
                GateKind::Not => Some(edge.opposite()),
                _ => None,
            } {
                expected.insert(fault(
                    FaultSite::Pin(graph.gate(only).input_pin(0)),
                    input_edge,
                ));
                expected.insert(stem(&graph, "x0", input_edge));
            }
            assert_eq!(class(&faults, fault(observed, edge)), expected, "{kind}");
        }
    }
}

// Provenance: original construction. `y = a AND b`, observed. The stuck-at
// collapse puts the input pin and the output in one equivalence class;
// the transition classes keep every site apart: six classes of two.
#[test]
fn an_and_gate_joins_no_two_sites() {
    let mut b = NetlistBuilder::new();
    let a = input(&mut b, "a");
    let c = input(&mut b, "b");
    let y = gate(&mut b, "y", GateKind::And, &[a, c]);
    b.add_primary_output(y);
    let graph = b.build().unwrap();
    let faults = verify(&graph, 12, 6);
    let first = FaultSite::Pin(graph.gate(graph.gates().next().unwrap()).input_pin(0));
    assert_ne!(
        faults.mapping(fault(first, RISE)).representative,
        faults.mapping(stem(&graph, "y", RISE)).representative
    );
    let stuck = CollapsedFaults::new(&graph);
    assert_eq!(
        stuck
            .mapping(fault(first, RISE).stuck_at())
            .equivalence_class,
        stuck
            .mapping(stem(&graph, "y", RISE).stuck_at())
            .equivalence_class
    );
}

// Provenance: original construction. The two-bit ripple adder of `common`
// has 15 nets and 23 pins, hence 76 faults. Its seven single-sink nets,
// the two sums, the two generates, the two passes and the final carry,
// each join their stem to their pin at both edges: 14 faults leave their
// own class, and 62 classes remain. No other net is joined: the half sums
// and inner carries have two sinks, and nothing in the adder is a buffer
// or an inverter.
#[test]
fn the_ripple_adder_joins_only_its_single_sink_nets() {
    let graph = crate::common::ripple_adder(2);
    let faults = verify(&graph, 76, 62);
    assert_eq!(
        faults
            .mappings()
            .iter()
            .filter(|m| m.representative != m.fault)
            .count(),
        14
    );
}

// Provenance: original construction. With no pins, each driven net adds
// two unobservable stem faults and joins nothing.
#[test]
fn empty_and_dangling_universes() {
    let empty = NetlistBuilder::new().build().unwrap();
    verify(&empty, 0, 0);
    assert_eq!(
        CollapsedTransitionFaults::new(&empty).retention_ratio(),
        0.0
    );
    let mut b = NetlistBuilder::new();
    input(&mut b, "unused");
    let dangling = b.build().unwrap();
    verify(&dangling, 2, 2);
    assert_eq!(
        CollapsedTransitionFaults::new(&dangling).retention_ratio(),
        1.0
    );
}

#[test]
#[should_panic(expected = "site outside the fault universe")]
fn a_fault_outside_the_universe_is_refused() {
    let netlist = NetlistBuilder::new().build().unwrap();
    let _ =
        CollapsedTransitionFaults::new(&netlist).mapping(FaultSite::Stem(NetId(0)).slow_to_rise());
}
