//! Transition fault equivalence classes against the brute-force two-frame
//! oracles.
//!
//! The oracles are `common/two_frame.rs` for launch on capture and
//! `common/shift.rs` for launch on shift. Both are scalar and two-valued,
//! evaluate every gate from the definition documented on [`GateKind`], and
//! call nothing from `dft_atpg::sim`. For every circuit, the detection set
//! of every fault over every test is taken from the oracle and from the
//! engine, the engine on a fresh simulator per batch so that no fault has
//! left the worklist; then every fault is checked against the
//! representative of its class. Provenance: original construction. The
//! circuits with an inverter chain, a buffer chain, fanout and the AND gate
//! are wired by hand from the equations in their doc comments; the rest
//! are [`common`]'s and `common/shift.rs`'s.

mod common;
#[path = "common/shift.rs"]
mod shift;

use dft_atpg::fault::{
    transition_faults, CollapsedFaults, CollapsedTransitionFaults, FaultSite, GateKind, Netlist,
    NetlistBuilder, TransitionFault,
};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset};
use dft_atpg::sim::{LaunchOnShiftSimulator, Pattern, ShiftPattern, TransitionSimulator, Tri};
use shift::two_frame::{detects, frames};
use shift::{
    and_cells, bits, build, chains, counter, hold, shift_pattern, shifted, sieve, stitch, tri,
    weave,
};

/// The detection sets of every fault of a circuit over every test, the
/// oracle's and the engine's: `[fault][test]`.
type Sets = [Vec<Vec<bool>>; 2];

fn pattern(bits: &[bool]) -> Pattern {
    Pattern::new(bits.iter().map(|&bit| tri(bit)).collect::<Vec<_>>())
}

/// q -> n1 -> n2 -> d, three inverters, and the cell that drives q
/// captures d. The only input is q.
fn inverter_chain() -> Netlist {
    let mut b = NetlistBuilder::new();
    let (q, n1, n2, d) = (b.net("q"), b.net("n1"), b.net("n2"), b.net("d"));
    b.add_gate(GateKind::Not, n1, &[q]);
    b.add_gate(GateKind::Not, n2, &[n1]);
    b.add_gate(GateKind::Not, d, &[n2]);
    b.add_scan_cell(q, d);
    common::build(b)
}

/// The cell output q feeds a buffer chain q -> b1 -> y, observed, and an
/// inverter d = NOT q, captured. The only input is q.
fn buffer_chain() -> Netlist {
    let mut b = NetlistBuilder::new();
    let (q, b1, y, d) = (b.net("q"), b.net("b1"), b.net("y"), b.net("d"));
    b.add_gate(GateKind::Buf, b1, &[q]);
    b.add_gate(GateKind::Buf, y, &[b1]);
    b.add_primary_output(y);
    b.add_gate(GateKind::Not, d, &[q]);
    b.add_scan_cell(q, d);
    common::build(b)
}

/// `n = NOT q` is observed and read by `y = n AND i`, which the cell
/// captures and which is observed too. The inputs are `i` and `q`.
fn fanout() -> Netlist {
    let mut b = NetlistBuilder::new();
    let i = common::input(&mut b, "i");
    let (q, n, y) = (b.net("q"), b.net("n"), b.net("y"));
    b.add_gate(GateKind::Not, n, &[q]);
    b.add_primary_output(n);
    b.add_gate(GateKind::And, y, &[n, i]);
    b.add_primary_output(y);
    b.add_scan_cell(q, y);
    common::build(b)
}

/// `y = qa AND qb`, observed. Both cells capture the primary input `i`.
/// The inputs are `i`, `qa` and `qb`.
fn and_gate() -> Netlist {
    let mut b = NetlistBuilder::new();
    let i = common::input(&mut b, "i");
    let (qa, qb, y) = (b.net("qa"), b.net("qb"), b.net("y"));
    b.add_gate(GateKind::And, y, &[qa, qb]);
    b.add_primary_output(y);
    b.add_scan_cell(qa, i);
    b.add_scan_cell(qb, i);
    common::build(b)
}

/// An inverter chain, a buffer chain and fanout behind two flip-flops:
/// `na = NOT qa`, `nb = NOT na`, `nc = NOT nb`, observed and read by
/// `y = nc AND i`; `ba = BUF qb`, `bb = BUF ba`, observed. The cell on
/// `qa` captures `i` and the one on `qb` holds its state. The inputs are
/// `clk`, `i`, `qa` and `qb`.
fn wires() -> Design {
    let mut builder = DesignBuilder::new("wires");
    let clk = shift::input(&mut builder, "clk");
    let i = shift::input(&mut builder, "i");
    let (qa, qb) = (builder.net("qa"), builder.net("qb"));
    let na = shift::gate(&mut builder, "na", GateKind::Not, &[qa]);
    let nb = shift::gate(&mut builder, "nb", GateKind::Not, &[na]);
    let nc = shift::gate(&mut builder, "nc", GateKind::Not, &[nb]);
    let y = shift::gate(&mut builder, "y", GateKind::And, &[nc, i]);
    let ba = shift::gate(&mut builder, "ba", GateKind::Buf, &[qb]);
    let bb = shift::gate(&mut builder, "bb", GateKind::Buf, &[ba]);
    builder.add_flip_flop("a", i, qa, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("b", qb, qb, Clock::rising(clk), Reset::None);
    builder.add_primary_output(nc);
    builder.add_primary_output(y);
    builder.add_primary_output(bb);
    build(builder)
}

/// Every netlist with scan cells that the launch-on-capture checks run
/// on: the hand-wired ones, the netlists of the scan designs, and the
/// random circuits that have a cell.
fn capture_circuits() -> Vec<(String, Netlist)> {
    let mut circuits = vec![
        ("inverter chain".to_owned(), inverter_chain()),
        ("buffer chain".to_owned(), buffer_chain()),
        ("fanout".to_owned(), fanout()),
        ("and gate".to_owned(), and_gate()),
        ("scan counter".to_owned(), common::scan_counter()),
        ("scan adder of 1 bit".to_owned(), common::scan_adder(1)),
        ("scan adder of 2 bits".to_owned(), common::scan_adder(2)),
        ("scan adder of 3 bits".to_owned(), common::scan_adder(3)),
    ];
    circuits.extend(
        designs()
            .into_iter()
            .map(|(name, design, _)| (name, design.netlist().clone())),
    );
    circuits.extend((0..150u64).filter_map(|seed| {
        let netlist = common::random_circuit(seed);
        (netlist.num_scan_cells() > 0).then(|| (format!("random circuit {seed}"), netlist))
    }));
    circuits
}

/// The scan designs, each with the chain counts its faults are checked
/// under. One and several chains give chains of unequal length.
fn designs() -> Vec<(String, Design, Vec<usize>)> {
    vec![
        ("hold".to_owned(), hold(("first", "second")), vec![1, 2]),
        ("and cells".to_owned(), and_cells(("a", "b")), vec![1, 2]),
        ("wires".to_owned(), wires(), vec![1, 2]),
        ("sieve".to_owned(), sieve(), vec![1, 3]),
        ("counter".to_owned(), counter(), vec![1, 3]),
        ("weave".to_owned(), weave(), vec![2]),
    ]
}

/// The oracle's and the engine's detection sets of every fault of
/// `netlist` under launch on capture, over every binary input vector.
fn capture_sets(netlist: &Netlist) -> Sets {
    let faults: Vec<TransitionFault> = transition_faults(netlist).collect();
    let inputs = netlist.combinational_inputs().len();
    assert!(inputs <= 7, "an exhaustive search stays small");
    let vectors = 1usize << inputs;
    let patterns: Vec<Pattern> = (0..vectors).map(|v| pattern(&bits(v, inputs))).collect();
    let mut sets: Sets = std::array::from_fn(|_| vec![vec![false; vectors]; faults.len()]);
    for (start, chunk) in patterns.chunks(64).enumerate() {
        // A fresh simulator per batch, so that no fault has left the
        // worklist before its lane comes up.
        let mut simulator = TransitionSimulator::new(netlist);
        let report = simulator.simulate(chunk).unwrap().remove(0);
        assert_eq!(report.detections.len(), faults.len());
        for (index, (found, &fault)) in report.detections.iter().zip(&faults).enumerate() {
            assert_eq!(found.fault, fault);
            for lane in 0..chunk.len() {
                let vector = start * 64 + lane;
                let expected = detects(netlist, &frames(netlist, &bits(vector, inputs)), fault);
                assert_eq!(
                    found.lanes >> lane & 1 == 1,
                    expected,
                    "{fault:?}, input vector {vector}"
                );
                sets[0][index][vector] = expected;
                sets[1][index][vector] = found.lanes >> lane & 1 == 1;
            }
        }
    }
    sets
}

/// The oracle's and the engine's detection sets of every fault of the
/// netlist of `design` under launch on shift in `count` chains, over every
/// loaded state, primary input vector and pushed-out bit vector.
fn shift_sets(design: &Design, count: usize) -> Sets {
    let netlist = design.netlist();
    let faults: Vec<TransitionFault> = transition_faults(netlist).collect();
    let stitched = stitch(design, count);
    let order = chains(design, &stitched);
    let inputs = netlist.combinational_inputs().len();
    let words = 1usize << (inputs + count);
    let tests: Vec<ShiftPattern> = (0..words)
        .map(|word| {
            shift_pattern(
                &bits(word, inputs)
                    .iter()
                    .map(|&bit| tri(bit))
                    .collect::<Vec<_>>(),
                &bits(word >> inputs, count)
                    .iter()
                    .map(|&bit| tri(bit))
                    .collect::<Vec<_>>(),
            )
        })
        .collect();
    let mut sets: Sets = std::array::from_fn(|_| vec![vec![false; words]; faults.len()]);
    for (start, chunk) in tests.chunks(64).enumerate() {
        let mut simulator = LaunchOnShiftSimulator::new(design, &stitched).unwrap();
        let report = simulator.simulate(chunk).unwrap().remove(0);
        assert_eq!(report.detections.len(), faults.len());
        for (index, (found, &fault)) in report.detections.iter().zip(&faults).enumerate() {
            assert_eq!(found.fault, fault);
            for lane in 0..chunk.len() {
                let word = start * 64 + lane;
                let (first, second) = shifted(
                    netlist,
                    &order,
                    &bits(word, inputs),
                    &bits(word >> inputs, count),
                );
                let expected = shift::detects(netlist, &first, &second, fault);
                assert_eq!(
                    found.lanes >> lane & 1 == 1,
                    expected,
                    "{} in {count} chains, {fault:?}, test {word}",
                    design.module()
                );
                sets[0][index][word] = expected;
                sets[1][index][word] = found.lanes >> lane & 1 == 1;
            }
        }
    }
    sets
}

/// Every fault has the detection set of the representative of its class,
/// in the oracle's sets and in the engine's.
fn check_classes(name: &str, netlist: &Netlist, sets: &Sets) {
    let faults: Vec<TransitionFault> = transition_faults(netlist).collect();
    let classes = CollapsedTransitionFaults::new(netlist);
    assert!(classes
        .mappings()
        .iter()
        .map(|m| m.fault)
        .eq(faults.iter().copied()));
    let at = |fault: TransitionFault| {
        faults
            .iter()
            .position(|&other| other == fault)
            .expect("a fault of the universe")
    };
    let mut joined = 0;
    for &fault in &faults {
        let representative = classes.mapping(fault).representative;
        for engine in sets {
            assert_eq!(
                engine[at(fault)],
                engine[at(representative)],
                "{name}: {fault:?} and {representative:?}"
            );
        }
        joined += usize::from(fault != representative);
    }
    assert_eq!(joined, classes.raw_count() - classes.collapsed_count());
}

/// The hand-wired netlists whose cells change state, so that launch on
/// capture detects something in them. A design whose cells hold their
/// state, such as `hold`, detects nothing under launch on capture.
const CHANGING: [&str; 4] = ["inverter chain", "buffer chain", "fanout", "and gate"];

fn detects_something(name: &str, sets: &Sets) -> bool {
    let hits = sets[0].iter().flatten().filter(|&&hit| hit).count();
    assert!(
        hits > 0 || !CHANGING.contains(&name),
        "{name}: nothing is detected"
    );
    hits > 0
}

#[test]
fn every_class_has_one_detection_set_under_launch_on_capture() {
    let circuits = capture_circuits();
    assert!(circuits.len() >= 80, "{} circuits", circuits.len());
    let mut hits = 0;
    for (name, netlist) in &circuits {
        let sets = capture_sets(netlist);
        hits += usize::from(detects_something(name, &sets));
        check_classes(name, netlist, &sets);
    }
    assert!(hits >= CHANGING.len(), "too few circuits detect anything");
}

#[test]
fn every_class_has_one_detection_set_under_launch_on_shift() {
    for (name, design, counts) in designs() {
        for count in counts {
            let name = format!("{name} in {count} chains");
            let sets = shift_sets(&design, count);
            assert!(
                sets[0].iter().any(|set| set.iter().any(|&hit| hit)),
                "{name}: nothing is detected"
            );
            check_classes(&name, design.netlist(), &sets);
        }
    }
}

#[test]
fn a_stuck_at_equality_is_not_a_transition_equality() {
    let netlist = and_gate();
    let classes = CollapsedTransitionFaults::new(&netlist);
    let only = netlist.gates().next().unwrap();
    let y = FaultSite::Stem(common::net(&netlist, "y")).slow_to_rise();
    let a = FaultSite::Pin(netlist.gate(only).input_pin(0)).slow_to_rise();

    // The tempting rule: `a` stuck at 0 and `y` stuck at 0 are one
    // equivalence class of stuck-at faults, since `a = b = 1` detects both.
    let stuck = CollapsedFaults::new(&netlist);
    assert_eq!(
        stuck.mapping(a.stuck_at()).equivalence_class,
        stuck.mapping(y.stuck_at()).equivalence_class
    );
    // The transition classes keep them apart.
    assert_ne!(
        classes.mapping(a).representative,
        classes.mapping(y).representative
    );

    // The inputs are `i`, `qa` and `qb`. Frame 1 = (1, 1, 0) leaves `y`
    // at 0 and `a` at 1; frame 2 holds (1, 1, 1). So `y` rises and `a`
    // never does: the pattern detects `y` slow to rise and not `a` slow
    // to rise, by the oracle and by the simulator.
    let shows = pattern(&[true, true, false]);
    let launch = frames(&netlist, &[true, true, false]);
    assert!(detects(&netlist, &launch, y));
    assert!(!detects(&netlist, &launch, a));
    let mut simulator = TransitionSimulator::with_faults(&netlist, [y, a]);
    simulator.simulate(std::slice::from_ref(&shows)).unwrap();
    assert!(simulator.detected(y));
    assert!(!simulator.detected(a));

    // And the inclusion holds the other way: every test of `a` slow to
    // rise is a test of `y` slow to rise, over all eight vectors, and
    // `y` has a test `a` has not.
    let sets = capture_sets(&netlist);
    let faults: Vec<TransitionFault> = transition_faults(&netlist).collect();
    let at = |fault| faults.iter().position(|&other| other == fault).unwrap();
    let (tests_of_a, tests_of_y) = (&sets[0][at(a)], &sets[0][at(y)]);
    assert!(tests_of_a.iter().any(|&hit| hit));
    for vector in 0..8 {
        assert!(
            !tests_of_a[vector] || tests_of_y[vector],
            "{a:?} is tested by vector {vector} without {y:?}"
        );
    }
    assert!(
        tests_of_y.iter().filter(|&&hit| hit).count()
            > tests_of_a.iter().filter(|&&hit| hit).count()
    );
}

/// Random launch-on-shift tests: the load with X values, and one random
/// pushed-out bit, X included, per chain.
fn random_tests(netlist: &Netlist, count: usize, seed: u64) -> Vec<ShiftPattern> {
    let mut rng = common::Rng(seed);
    common::random_patterns(netlist, seed, 200, true)
        .into_iter()
        .map(|loaded| {
            let pushed = (0..count)
                .map(|_| match rng.below(3) {
                    0 => Tri::Zero,
                    1 => Tri::One,
                    _ => Tri::Unknown,
                })
                .collect::<Vec<Tri>>();
            ShiftPattern::new(loaded).with_pushed_out(pushed)
        })
        .collect()
}

#[test]
fn definite_detections_agree_across_a_class_on_tests_with_x_values() {
    for (name, netlist) in capture_circuits() {
        let classes = CollapsedTransitionFaults::new(&netlist);
        let faults: Vec<TransitionFault> = transition_faults(&netlist).collect();
        let at = |fault: TransitionFault| faults.iter().position(|&other| other == fault).unwrap();
        let patterns = common::random_patterns(&netlist, 7, 300, true);
        let mut detected = false;
        for chunk in patterns.chunks(64) {
            let mut simulator = TransitionSimulator::new(&netlist);
            let report = simulator.simulate(chunk).unwrap().remove(0);
            let lanes = |fault| report.detections[at(fault)].lanes;
            for m in classes.mappings() {
                assert_eq!(
                    lanes(m.fault),
                    lanes(m.representative),
                    "{name}: {:?}",
                    m.fault
                );
                detected |= m.fault == m.representative && lanes(m.fault) != 0;
            }
        }
        assert!(
            detected || !CHANGING.contains(&name.as_str()),
            "{name}: nothing is detected"
        );
    }
    for (name, design, counts) in designs() {
        let netlist = design.netlist();
        let classes = CollapsedTransitionFaults::new(netlist);
        let faults: Vec<TransitionFault> = transition_faults(netlist).collect();
        let at = |fault: TransitionFault| faults.iter().position(|&other| other == fault).unwrap();
        for count in counts {
            let stitched = stitch(&design, count);
            let tests = random_tests(netlist, count, 11);
            let mut detected = 0;
            for chunk in tests.chunks(64) {
                let mut simulator = LaunchOnShiftSimulator::new(&design, &stitched).unwrap();
                let report = simulator.simulate(chunk).unwrap().remove(0);
                let lanes = |fault| report.detections[at(fault)].lanes;
                for m in classes.mappings() {
                    assert_eq!(
                        lanes(m.fault),
                        lanes(m.representative),
                        "{name} in {count} chains: {:?}",
                        m.fault
                    );
                    detected += usize::from(m.fault == m.representative && lanes(m.fault) != 0);
                }
            }
            assert!(
                detected > 0,
                "{name} in {count} chains: nothing is detected"
            );
        }
    }
}

/// A worklist of the representatives alone records the first detecting
/// test of a class where one of every fault records it for each member.
#[test]
fn a_collapsed_worklist_detects_a_class_with_its_representative() {
    for (name, netlist) in capture_circuits() {
        let classes = CollapsedTransitionFaults::new(&netlist);
        let patterns = common::random_patterns(&netlist, 5, 200, false);
        let mut full = TransitionSimulator::new(&netlist);
        full.simulate(&patterns).unwrap();
        let mut collapsed =
            TransitionSimulator::with_faults(&netlist, classes.representatives().iter().copied());
        collapsed.simulate(&patterns).unwrap();
        assert_eq!(
            collapsed.detections().len() + collapsed.undetected().len(),
            classes.collapsed_count(),
            "{name}"
        );
        for m in classes.mappings() {
            let first = |simulator: &TransitionSimulator, fault| {
                simulator
                    .detections()
                    .iter()
                    .find(|hit| hit.fault == fault)
                    .map(|hit| hit.pattern)
            };
            assert_eq!(
                first(&full, m.fault),
                first(&collapsed, m.representative),
                "{name}: {:?}",
                m.fault
            );
            assert_eq!(full.detected(m.fault), collapsed.detected(m.representative));
        }
    }
    for (name, design, counts) in designs() {
        let netlist = design.netlist();
        let classes = CollapsedTransitionFaults::new(netlist);
        let tests: Vec<ShiftPattern> = common::random_patterns(netlist, 17, 200, false)
            .into_iter()
            .map(ShiftPattern::new)
            .collect();
        for count in counts {
            let stitched = stitch(&design, count);
            let mut full = LaunchOnShiftSimulator::new(&design, &stitched).unwrap();
            full.simulate(&tests).unwrap();
            let mut collapsed = LaunchOnShiftSimulator::with_faults(
                &design,
                &stitched,
                classes.representatives().iter().copied(),
            )
            .unwrap();
            collapsed.simulate(&tests).unwrap();
            assert_eq!(
                collapsed.detections().len() + collapsed.undetected().len(),
                classes.collapsed_count(),
                "{name} in {count} chains"
            );
            for m in classes.mappings() {
                let first = |simulator: &LaunchOnShiftSimulator, fault| {
                    simulator
                        .detections()
                        .iter()
                        .find(|hit| hit.fault == fault)
                        .map(|hit| hit.pattern)
                };
                assert_eq!(
                    first(&full, m.fault),
                    first(&collapsed, m.representative),
                    "{name} in {count} chains: {:?}",
                    m.fault
                );
            }
        }
    }
}
