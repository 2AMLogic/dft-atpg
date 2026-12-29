//! Tests of the bit-parallel simulator against an independent scalar
//! evaluator.
//!
//! The scalar side evaluates one pattern at a time on an enum. It
//! re-evaluates every gate of the faulty circuit, forcing a stem when its
//! driver writes it and a pin when its reader reads it, where the simulator
//! copies the good values and walks only the gates after the fault in
//! topological order. Every circuit and vector here is an original
//! construction from its equations.

use super::logic::evaluate;
use super::*;
use crate::common::{build, gate, input, observe, random_patterns, raw_faults, Rng};
use crate::fault::{
    Arity, CollapsedFaults, FaultSite, GateId, GateKind, NetId, Netlist, NetlistBuilder,
    StuckAtFault,
};

mod bridge;

/// The scalar evaluator's value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Bit {
    X,
    T,
    F,
}

fn flip(bit: Bit) -> Bit {
    match bit {
        Bit::T => Bit::F,
        Bit::F => Bit::T,
        Bit::X => Bit::X,
    }
}

fn bit_gate(kind: GateKind, inputs: &[Bit]) -> Bit {
    use Bit::{F, T, X};
    let any = |bit| inputs.contains(&bit);
    match kind {
        GateKind::Buf => inputs[0],
        GateKind::Not => flip(inputs[0]),
        GateKind::And => {
            if any(F) {
                F
            } else if any(X) {
                X
            } else {
                T
            }
        }
        GateKind::Nand => flip(bit_gate(GateKind::And, inputs)),
        GateKind::Or => {
            if any(T) {
                T
            } else if any(X) {
                X
            } else {
                F
            }
        }
        GateKind::Nor => flip(bit_gate(GateKind::Or, inputs)),
        GateKind::Xor => {
            if any(X) {
                X
            } else if inputs.iter().filter(|&&value| value == T).count() % 2 == 1 {
                T
            } else {
                F
            }
        }
        GateKind::Xnor => flip(bit_gate(GateKind::Xor, inputs)),
        GateKind::Mux => match inputs[2] {
            Bit::F => inputs[0],
            Bit::T => inputs[1],
            Bit::X => {
                if inputs[0] == inputs[1] {
                    inputs[0]
                } else {
                    X
                }
            }
        },
        GateKind::Tie0 => F,
        GateKind::Tie1 => T,
    }
}

fn force(injections: &[StuckAtFault], site: FaultSite, good: Bit) -> Bit {
    match injections.iter().find(|fault| fault.site == site) {
        Some(fault) => {
            if fault.stuck_at {
                Bit::T
            } else {
                Bit::F
            }
        }
        _ => good,
    }
}

fn scalar_values(netlist: &Netlist, pattern: &[Bit], injections: &[StuckAtFault]) -> Vec<Bit> {
    scalar_circuit(netlist, pattern, |site, value| {
        force(injections, site, value)
    })
}

fn scalar_circuit(
    netlist: &Netlist,
    pattern: &[Bit],
    inject: impl Fn(FaultSite, Bit) -> Bit,
) -> Vec<Bit> {
    let mut values = vec![Bit::X; netlist.num_nets()];
    for (&net, &bit) in netlist.combinational_inputs().iter().zip(pattern) {
        values[net.index()] = inject(FaultSite::Stem(net), bit);
    }
    for &id in netlist.topological_order() {
        let gate = netlist.gate(id);
        let inputs: Vec<Bit> = gate
            .input_pins()
            .zip(gate.inputs())
            .map(|(pin, &net)| inject(FaultSite::Pin(pin), values[net.index()]))
            .collect();
        let output = bit_gate(gate.kind(), &inputs);
        values[gate.output().index()] = inject(FaultSite::Stem(gate.output()), output);
    }
    values
}

fn scalar_outputs(netlist: &Netlist, values: &[Bit], injections: &[StuckAtFault]) -> Vec<Bit> {
    netlist
        .combinational_outputs()
        .iter()
        .map(|&pin| {
            force(
                injections,
                FaultSite::Pin(pin),
                values[netlist.pin(pin).net.index()],
            )
        })
        .collect()
}

/// The scalar oracle: the good outputs of every pattern, then the lanes of
/// `fault` that definitely detect it.
fn scalar_lanes(
    netlist: &Netlist,
    patterns: &[Vec<Bit>],
    good: &[Vec<Bit>],
    fault: StuckAtFault,
) -> u64 {
    patterns
        .iter()
        .zip(good)
        .enumerate()
        .fold(0, |lanes, (lane, (pattern, good))| {
            let faulty = scalar_outputs(
                netlist,
                &scalar_values(netlist, pattern, &[fault]),
                &[fault],
            );
            let detected = good
                .iter()
                .zip(&faulty)
                .any(|(good, faulty)| *good != Bit::X && *faulty != Bit::X && good != faulty);
            lanes | (u64::from(detected) << lane)
        })
}

fn tri(bit: Bit) -> Tri {
    match bit {
        Bit::F => Tri::Zero,
        Bit::T => Tri::One,
        Bit::X => Tri::Unknown,
    }
}

fn bit(tri: Tri) -> Bit {
    match tri {
        Tri::Zero => Bit::F,
        Tri::One => Bit::T,
        Tri::Unknown => Bit::X,
    }
}

fn bits(pattern: &Pattern) -> Vec<Bit> {
    pattern.values().iter().map(|&value| bit(value)).collect()
}

fn known(value: bool) -> Tri {
    if value {
        Tri::One
    } else {
        Tri::Zero
    }
}

fn scalar_table(
    netlist: &Netlist,
    patterns: &[Pattern],
    faults: &[StuckAtFault],
) -> (Vec<Vec<Bit>>, Vec<Vec<u64>>) {
    let patterns: Vec<Vec<Bit>> = patterns.iter().map(bits).collect();
    let good: Vec<Vec<Bit>> = patterns
        .iter()
        .map(|pattern| scalar_outputs(netlist, &scalar_values(netlist, pattern, &[]), &[]))
        .collect();
    let lanes: Vec<Vec<u64>> = faults
        .iter()
        .map(|&fault| {
            patterns
                .chunks(64)
                .scan(0, |offset, chunk| {
                    let start = *offset;
                    *offset += chunk.len();
                    Some(scalar_lanes(
                        netlist,
                        &patterns[start..*offset],
                        &good[start..*offset],
                        fault,
                    ))
                })
                .collect()
        })
        .collect();
    (good, lanes)
}

/// The first detecting pattern of every fault, in pattern order.
fn scalar_first_detections(faults: &[StuckAtFault], lanes: &[Vec<u64>]) -> Vec<Detection> {
    let mut detections: Vec<Detection> = faults
        .iter()
        .zip(lanes)
        .filter_map(|(&fault, lanes)| {
            let batch = lanes.iter().position(|&lanes| lanes != 0)?;
            let first = lanes[batch].trailing_zeros() as usize;
            Some(Detection {
                fault,
                pattern: batch * 64 + first,
            })
        })
        .collect();
    detections.sort_by_key(|detection| detection.pattern);
    detections
}

fn driving_gate(netlist: &Netlist, net: NetId) -> GateId {
    netlist
        .gates()
        .find(|&gate| netlist.gate(gate).output() == net)
        .expect("something drives the net")
}

fn check_against_scalar(name: &str, netlist: &Netlist, patterns: &[Pattern]) {
    let faults = raw_faults(netlist);
    let (good, lanes) = scalar_table(netlist, patterns, &faults);
    let mut simulator = FaultSimulator::with_faults(netlist, faults.clone());
    let reports = simulator
        .simulate(patterns)
        .unwrap_or_else(|error| panic!("{name}: {error}"));
    assert_eq!(reports.len(), patterns.len().div_ceil(64), "{name}");
    let mut active: Vec<usize> = (0..faults.len()).collect();
    for (report, good) in reports.iter().zip(good.chunks(64)) {
        let first = report.first_pattern;
        assert_eq!(report.patterns, good.len(), "{name}");
        for (pin, word) in report.good_outputs.iter().enumerate() {
            let expected: Vec<Tri> = good.iter().map(|values| tri(values[pin])).collect();
            let observed: Vec<Tri> = (0..report.patterns).map(|lane| word.lane(lane)).collect();
            assert_eq!(
                observed, expected,
                "{name}: good output {pin} from pattern {first}"
            );
            assert!(
                (report.patterns..64).all(|lane| word.lane(lane) == Tri::Unknown),
                "{name}: an unused lane of output {pin} is not X"
            );
        }
        let expected: Vec<(StuckAtFault, u64)> = active
            .iter()
            .map(|&index| (faults[index], lanes[index][first / 64]))
            .collect();
        let observed: Vec<(StuckAtFault, u64)> = report
            .detections
            .iter()
            .map(|lanes| (lanes.fault, lanes.lanes))
            .collect();
        assert_eq!(observed, expected, "{name}: batch at pattern {first}");
        active.retain(|&index| lanes[index][first / 64] == 0);
    }
    let expected = scalar_first_detections(&faults, &lanes);
    assert_eq!(simulator.detections(), expected, "{name}: first detections");
    let undetected: Vec<StuckAtFault> = active.iter().map(|&index| faults[index]).collect();
    assert_eq!(simulator.undetected(), undetected, "{name}: undetected");
    for (index, &fault) in faults.iter().enumerate() {
        assert_eq!(
            simulator.detected(fault),
            lanes[index].iter().any(|&lanes| lanes != 0),
            "{name}: {fault:?}"
        );
    }
    assert_eq!(simulator.patterns_simulated(), patterns.len(), "{name}");
}

fn input_list(builder: &mut NetlistBuilder, names: &[&str]) -> Vec<NetId> {
    names.iter().map(|&name| input(builder, name)).collect()
}

/// `y = NOT a`.
fn inverter() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let y = gate(&mut builder, "y", GateKind::Not, &[a]);
    observe(&mut builder, &[y]);
    builder
}

/// `y = NAND(AND(a, b), OR(NOT c, d))`.
fn tree() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let inputs = input_list(&mut builder, &["a", "b", "c", "d"]);
    let n1 = gate(&mut builder, "n1", GateKind::And, &inputs[..2]);
    let n2 = gate(&mut builder, "n2", GateKind::Not, &[inputs[2]]);
    let n3 = gate(&mut builder, "n3", GateKind::Or, &[n2, inputs[3]]);
    let y = gate(&mut builder, "y", GateKind::Nand, &[n1, n3]);
    observe(&mut builder, &[y]);
    builder
}

/// `a` branches and reconverges in `y = OR(AND(a, NOT b), AND(NOT a, c))`.
/// `z = AND(a, a)` ties both inputs of one gate to one net, and `w` is `a`
/// observed directly.
fn reconvergent() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let inputs = input_list(&mut builder, &["a", "b", "c"]);
    let [a, b, c] = [inputs[0], inputs[1], inputs[2]];
    let na = gate(&mut builder, "na", GateKind::Not, &[a]);
    let nb = gate(&mut builder, "nb", GateKind::Not, &[b]);
    let p = gate(&mut builder, "p", GateKind::And, &[a, nb]);
    let q = gate(&mut builder, "q", GateKind::And, &[na, c]);
    let y = gate(&mut builder, "y", GateKind::Or, &[p, q]);
    let z = gate(&mut builder, "z", GateKind::And, &[a, a]);
    observe(&mut builder, &[y, z, a]);
    builder
}

/// One gate of every kind, each observed. The mux and the three-input
/// gates read `a`, `b` and `c`; the buffers read `a`.
fn every_gate() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let inputs = input_list(&mut builder, &["a", "b", "c"]);
    for (index, kind) in GateKind::ALL.into_iter().enumerate() {
        let inputs: &[NetId] = match kind.arity() {
            Arity::Exactly(0) => &[],
            Arity::Exactly(1) => &inputs[..1],
            _ => &inputs,
        };
        let net = builder.net(&format!("g{index}"));
        builder.add_gate(kind, net, inputs);
        builder.add_primary_output(net);
    }
    builder
}

/// A full adder: the half sum fans out to the sum and the carry.
fn adder() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let inputs = input_list(&mut builder, &["a", "b", "cin"]);
    let half = gate(&mut builder, "half", GateKind::Xor, &inputs[..2]);
    let sum = gate(&mut builder, "sum", GateKind::Xor, &[half, inputs[2]]);
    let p = gate(&mut builder, "p", GateKind::And, &inputs[..2]);
    let q = gate(&mut builder, "q", GateKind::And, &[half, inputs[2]]);
    let carry = gate(&mut builder, "carry", GateKind::Or, &[p, q]);
    observe(&mut builder, &[sum, carry]);
    builder
}

/// Two scan cells cut the feedback: cell 0 captures `AND(q1, a)`, its own
/// output through logic, and cell 1 captures `XOR(q1, d1)`.
fn scan_design() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let q1 = builder.net("q1");
    let d1 = gate(&mut builder, "d1", GateKind::And, &[q1, a]);
    builder.add_scan_cell(q1, d1);
    let q2 = builder.net("q2");
    let d2 = gate(&mut builder, "d2", GateKind::Xor, &[q1, d1]);
    builder.add_scan_cell(q2, d2);
    let y = gate(&mut builder, "y", GateKind::Or, &[a, q2]);
    observe(&mut builder, &[y]);
    builder
}

/// `z = AND(a, a)`, whose pin SA1 faults are redundant, and a constant
/// `y = BUF(TIE0)`, whose SA0 faults are redundant.
fn redundant() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let zero = gate(&mut builder, "zero", GateKind::Tie0, &[]);
    let y = gate(&mut builder, "y", GateKind::Buf, &[zero]);
    let z = gate(&mut builder, "z", GateKind::And, &[a, a]);
    observe(&mut builder, &[y, z]);
    builder
}

/// A scan cell that captures `a` directly: its pseudo-primary output pin
/// reads the same net as the primary output.
fn captured_input() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let q = builder.net("q");
    builder.add_scan_cell(q, a);
    observe(&mut builder, &[a]);
    builder
}

/// A netlist with no nets at all.
fn empty() -> NetlistBuilder {
    NetlistBuilder::new()
}

/// Two primary inputs observed directly, with no gate.
fn wires_only() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let inputs = input_list(&mut builder, &["a", "b"]);
    observe(&mut builder, &inputs);
    builder
}

/// Every three-valued input combination, for a netlist with few inputs.
fn exhaustive_patterns(netlist: &Netlist) -> Vec<Pattern> {
    let count = netlist.combinational_inputs().len();
    assert!(count <= 4, "an exhaustive table needs at most four inputs");
    (0..3usize.pow(count as u32))
        .map(|index| {
            Pattern::new(
                (0..count)
                    .scan(index, |digits, _| {
                        let value = [Tri::Zero, Tri::One, Tri::Unknown][*digits % 3];
                        *digits /= 3;
                        Some(value)
                    })
                    .collect::<Vec<Tri>>(),
            )
        })
        .collect()
}

/// A layered random circuit: every gate reads nets driven before it, the
/// scan cells are declared after a third of the gates, and every gate
/// output is observed.
fn random_circuit(seed: u64, inputs: usize, gates: usize, cells: usize) -> Netlist {
    let mut rng = Rng(seed);
    let mut builder = NetlistBuilder::new();
    let mut driven: Vec<NetId> = (0..inputs)
        .map(|index| input(&mut builder, &format!("i{index}")))
        .collect();
    for index in 0..gates {
        if index == gates / 3 {
            for cell in 0..cells {
                let q = builder.net(&format!("q{cell}"));
                let d = driven[rng.below(driven.len())];
                builder.add_scan_cell(q, d);
                driven.push(q);
            }
        }
        let kind = GateKind::ALL[rng.below(GateKind::ALL.len())];
        let count = match kind.arity() {
            Arity::Exactly(count) => count,
            Arity::AtLeast(2) => 2 + rng.below(2),
            arity => unreachable!("{arity}"),
        };
        let inputs: Vec<NetId> = (0..count)
            .map(|_| driven[rng.below(driven.len())])
            .collect();
        let net = builder.net(&format!("n{index}"));
        builder.add_gate(kind, net, &inputs);
        builder.add_primary_output(net);
        driven.push(net);
    }
    build(builder)
}

fn fixtures() -> Vec<(String, Netlist)> {
    let named = [
        ("tree", tree()),
        ("reconvergent", reconvergent()),
        ("every gate", every_gate()),
        ("adder", adder()),
        ("scan design", scan_design()),
        ("redundant", redundant()),
        ("captured input", captured_input()),
        ("wires only", wires_only()),
        ("empty", empty()),
    ];
    named
        .iter()
        .map(|(name, builder)| (name.to_string(), build(builder.clone())))
        .chain((0..6u64).map(|seed| {
            (
                format!("random circuit {seed}"),
                random_circuit(seed, 3 + seed as usize % 2, 24, 1 + seed as usize % 2),
            )
        }))
        .collect()
}

#[test]
fn every_gate_matches_the_scalar_truth_table_over_three_valued_inputs() {
    for kind in GateKind::ALL {
        for count in [kind.arity().min(), kind.arity().min() + 1] {
            if !kind.arity().accepts(count) {
                continue;
            }
            let lanes = 3usize.pow(count as u32).min(64);
            let mut inputs = vec![Logic::UNKNOWN; count];
            let mut expected = Vec::new();
            for lane in 0..lanes {
                let mut digits = lane;
                let mut bits = Vec::new();
                for input in &mut inputs {
                    let bit = [Bit::F, Bit::T, Bit::X][digits % 3];
                    digits /= 3;
                    *input = Logic {
                        value: input.value | (u64::from(bit == Bit::T) << lane),
                        known: input.known | (u64::from(bit != Bit::X) << lane),
                    };
                    bits.push(bit);
                }
                expected.push(bit_gate(kind, &bits));
            }
            let mask = if lanes == 64 {
                u64::MAX
            } else {
                (1 << lanes) - 1
            };
            let output = evaluate(kind, &inputs, mask);
            let observed: Vec<Bit> = (0..lanes).map(|lane| bit(output.lane(lane))).collect();
            assert_eq!(observed, expected, "{kind} with {count} inputs");
            assert!(
                (lanes..64).all(|lane| output.lane(lane) == Tri::Unknown),
                "{kind}: an unused lane is not X"
            );
        }
    }
}

#[test]
fn good_and_faulty_values_match_the_scalar_evaluator_on_every_raw_fault() {
    for (name, netlist) in fixtures() {
        let seeds = if netlist.combinational_inputs().len() <= 4 {
            let exhaustive = exhaustive_patterns(&netlist);
            check_against_scalar(&format!("{name}, exhaustive"), &netlist, &exhaustive);
            0..3
        } else {
            0..6
        };
        for seed in seeds {
            let patterns = random_patterns(&netlist, seed, 150, true);
            check_against_scalar(&format!("{name}, random {seed}"), &netlist, &patterns);
        }
    }
}

#[test]
fn two_valued_vectors_match_the_scalar_evaluator_too() {
    for (name, netlist) in fixtures() {
        let patterns = random_patterns(&netlist, 11, 100, false);
        check_against_scalar(&format!("{name}, two-valued"), &netlist, &patterns);
    }
}

#[test]
fn detection_points_name_the_pin_of_every_failure_and_fold_to_the_lanes() {
    for (name, netlist) in fixtures() {
        let faults = raw_faults(&netlist);
        let patterns = random_patterns(&netlist, 3, 130, true);
        let (good, lanes) = scalar_table(&netlist, &patterns, &faults);
        let pins = netlist.combinational_outputs().len();
        let mut points = FaultSimulator::with_faults(&netlist, []);
        for &fault in &faults {
            assert_eq!(
                points.detection_points(fault),
                vec![0; pins],
                "{name}: {{fault:?}} before the first batch"
            );
        }
        for (batch, chunk) in patterns.chunks(64).enumerate() {
            points.simulate(chunk).unwrap();
            let patterns: Vec<_> = chunk.iter().map(bits).collect();
            let good = &good[batch * 64..batch * 64 + chunk.len()];
            for (index, &fault) in faults.iter().enumerate() {
                let faulty: Vec<Vec<Bit>> = patterns
                    .iter()
                    .map(|pattern| {
                        let values = scalar_values(&netlist, pattern, &[fault]);
                        scalar_outputs(&netlist, &values, &[fault])
                    })
                    .collect();
                let expected: Vec<u64> = (0..pins)
                    .map(|pin| {
                        good.iter().zip(&faulty).enumerate().fold(
                            0,
                            |lanes, (lane, (good, faulty))| {
                                let differs = good[pin] != Bit::X
                                    && faulty[pin] != Bit::X
                                    && good[pin] != faulty[pin];
                                lanes | u64::from(differs) << lane
                            },
                        )
                    })
                    .collect();
                let observed = points.detection_points(fault);
                assert_eq!(observed, expected, "{name}: {fault:?} at batch {batch}");
                assert_eq!(
                    observed.iter().fold(0, |lanes, &point| lanes | point),
                    lanes[index][batch],
                    "{name}: {fault:?} at batch {batch}"
                );
                assert!(
                    (chunk.len()..64)
                        .all(|lane| observed.iter().all(|&point| point >> lane & 1 == 0)),
                    "{name}: {fault:?}: an unused lane is set"
                );
            }
        }
        assert!(points.undetected().is_empty(), "{name}: the worklist grew");
        assert!(
            points.detections().is_empty(),
            "{name}: something was recorded"
        );
        assert_eq!(points.patterns_simulated(), 130, "{name}");
    }
}

#[test]
fn the_first_detection_of_a_fault_does_not_depend_on_the_batching() {
    for (name, netlist) in fixtures() {
        let faults = raw_faults(&netlist);
        let patterns = random_patterns(&netlist, 5, 130, true);
        let (_, lanes) = scalar_table(&netlist, &patterns, &faults);
        let expected = scalar_first_detections(&faults, &lanes);
        for size in [1, 63, 64, 65, 130] {
            let mut simulator = FaultSimulator::with_faults(&netlist, faults.clone());
            let reports: Vec<_> = patterns
                .chunks(size)
                .map(|chunk| simulator.simulate(chunk).unwrap())
                .collect();
            assert_eq!(
                reports.iter().map(Vec::len).collect::<Vec<_>>(),
                patterns
                    .chunks(size)
                    .map(|chunk| chunk.len().div_ceil(64))
                    .collect::<Vec<_>>(),
                "{name}: batches of {size}"
            );
            assert_eq!(
                simulator.detections(),
                expected,
                "{name}: batches of {size}"
            );
            assert_eq!(simulator.patterns_simulated(), patterns.len(), "{name}");
        }
    }
}

#[test]
fn batches_of_0_1_63_64_and_65_patterns_are_masked_and_split() {
    let netlist = build(inverter());
    let output = FaultSite::Pin(netlist.primary_outputs()[0]);
    let [sa0, sa1] = [output.stuck_at(false), output.stuck_at(true)];
    let mut patterns = vec![Pattern::new([Tri::One]); 65];
    patterns[64] = Pattern::new([Tri::Zero]);

    for count in [0, 1, 63, 64, 65] {
        let mut simulator = FaultSimulator::with_faults(&netlist, [sa0, sa1]);
        let reports = simulator
            .simulate(&patterns[..count])
            .unwrap_or_else(|error| panic!("a valid batch was rejected: {error}"));
        let sizes: Vec<usize> = reports.iter().map(|report| report.patterns).collect();
        match count {
            0 => assert!(reports.is_empty()),
            1 | 63 | 64 => assert_eq!(sizes, [count]),
            _ => assert_eq!(sizes, [64, 1]),
        }
        for (batch, report) in reports.iter().enumerate() {
            assert_eq!(report.first_pattern, batch * 64);
            let used = if report.patterns == 64 {
                u64::MAX
            } else {
                (1 << report.patterns) - 1
            };
            let word = report.good_outputs[0];
            let inverse = if batch == 0 { 0 } else { used };
            assert_eq!(
                word.known, used,
                "{count} patterns: an unused lane is known"
            );
            assert_eq!(word.value, inverse);
        }
        let detection = |fault, pattern| Detection { fault, pattern };
        let expected = match count {
            0 => vec![],
            1..=64 => vec![detection(sa1, 0)],
            _ => vec![detection(sa1, 0), detection(sa0, 64)],
        };
        for report in &reports {
            let used = if report.patterns == 64 {
                u64::MAX
            } else {
                (1 << report.patterns) - 1
            };
            assert!(
                report.detections.iter().all(|d| d.lanes & !used == 0),
                "{count} patterns: an unused lane detected a fault"
            );
        }
        if count == 65 {
            assert_eq!(
                reports[1].detections,
                [FaultLanes {
                    fault: sa0,
                    lanes: 1
                }]
            );
        }
        assert_eq!(simulator.detections(), expected, "{count} patterns");
        assert_eq!(simulator.patterns_simulated(), count);
        let undetected: Vec<_> = [sa0, sa1]
            .into_iter()
            .filter(|fault| !expected.iter().any(|d| d.fault == *fault))
            .collect();
        assert_eq!(simulator.undetected(), undetected, "{count} patterns");
    }
}

#[test]
fn a_fault_detected_by_every_pattern_is_dropped_after_the_first_batch() {
    let netlist = build(every_gate());
    let tie0 = netlist.net_id("g9").unwrap();
    assert_eq!(
        netlist.gate(driving_gate(&netlist, tie0)).kind(),
        GateKind::Tie0
    );
    let fault = FaultSite::Pin(netlist.primary_outputs()[9]).stuck_at(true);
    let patterns = random_patterns(&netlist, 3, 130, true);
    let mut simulator = FaultSimulator::with_faults(&netlist, [fault]);
    let reports = simulator.simulate(&patterns).unwrap();
    assert_eq!(reports.len(), 3);
    assert_eq!(reports[0].detections.len(), 1);
    assert_eq!(reports[0].detections[0].lanes, u64::MAX);
    assert!(reports[1].detections.is_empty());
    assert!(reports[2].detections.is_empty());
    assert_eq!(simulator.detections(), [Detection { fault, pattern: 0 }]);
    assert!(simulator.undetected().is_empty());
    assert!(simulator.detected(fault));
}

#[test]
fn detected_faults_leave_the_worklist_between_batches() {
    let netlist = build(reconvergent());
    let faults = raw_faults(&netlist);
    let patterns = random_patterns(&netlist, 7, 200, true);
    let (good, lanes) = scalar_table(&netlist, &patterns, &faults);
    let mut simulator = FaultSimulator::with_faults(&netlist, faults.clone());
    let reports = simulator.simulate(&patterns).unwrap();
    assert_eq!(reports.len(), good.len().div_ceil(64));
    let mut active: Vec<usize> = (0..faults.len()).collect();
    for (batch, report) in reports.iter().enumerate() {
        assert_eq!(report.first_pattern, batch * 64);
        assert_eq!(
            report
                .detections
                .iter()
                .map(|lanes| lanes.fault)
                .collect::<Vec<_>>(),
            active
                .iter()
                .map(|&index| faults[index])
                .collect::<Vec<_>>(),
            "batch {batch} reports the faults active at its start, in raw order"
        );
        active.retain(|&index| lanes[index][batch] == 0);
    }
    let undetected: Vec<StuckAtFault> = active.iter().map(|&index| faults[index]).collect();
    assert_eq!(simulator.undetected(), undetected);
    assert_eq!(
        simulator.detections(),
        scalar_first_detections(&faults, &lanes)
    );
    let patterns_of: Vec<usize> = simulator.detections().iter().map(|d| d.pattern).collect();
    assert!(patterns_of.windows(2).all(|pair| pair[0] <= pair[1]));
}

#[test]
fn a_redundant_fault_is_never_detected_or_dropped() {
    let netlist = build(redundant());
    let faults = CollapsedFaults::new(&netlist);
    let patterns = exhaustive_patterns(&netlist);
    let mut simulator = FaultSimulator::new(&netlist);
    assert_eq!(simulator.undetected(), faults.representatives());
    let reports = simulator.simulate(&patterns).unwrap();
    let (_, lanes) = scalar_table(&netlist, &patterns, faults.representatives());
    let redundant: Vec<StuckAtFault> = faults
        .representatives()
        .iter()
        .zip(&lanes)
        .filter(|(_, lanes)| lanes.iter().all(|&lanes| lanes == 0))
        .map(|(&fault, _)| fault)
        .collect();
    assert!(!redundant.is_empty());
    assert_eq!(simulator.undetected(), redundant);
    assert!(reports[1..]
        .iter()
        .all(|report| report.detections.iter().all(|lanes| lanes.lanes == 0)));
    for fault in &redundant {
        assert!(!simulator.detected(*fault));
    }
    for pin in netlist
        .gate(driving_gate(&netlist, netlist.net_id("z").unwrap()))
        .input_pins()
    {
        let fault = FaultSite::Pin(pin).stuck_at(true);
        assert!(
            simulator
                .undetected()
                .contains(&faults.mapping(fault).representative),
            "a tied-input SA1 pin fault is redundant: {fault:?}"
        );
    }
    let zero = netlist.net_id("zero").unwrap();
    let representative = faults
        .mapping(FaultSite::Stem(zero).stuck_at(false))
        .representative;
    assert!(
        simulator.undetected().contains(&representative),
        "a constant zero cannot be stuck at zero"
    );
}

#[test]
fn an_unknown_comparison_is_not_a_detection() {
    for builder in [inverter(), tree()] {
        let netlist = build(builder);
        let faults = CollapsedFaults::new(&netlist);
        let unknown = Pattern::new(vec![Tri::Unknown; netlist.combinational_inputs().len()]);
        let mut simulator = FaultSimulator::new(&netlist);
        let reports = simulator.simulate(&[unknown]).unwrap();
        assert!(simulator.detections().is_empty());
        assert_eq!(simulator.undetected(), faults.representatives());
        assert_eq!(reports[0].good_outputs, [Logic::UNKNOWN]);
        assert!(reports[0].detections.iter().all(|lanes| lanes.lanes == 0));
    }
}

#[test]
fn an_unknown_input_detects_only_what_stays_definite() {
    let netlist = build(tree());
    let n1 = netlist.net_id("n1").unwrap();
    let fault = FaultSite::Stem(n1).stuck_at(true);
    let detect = |a, b| {
        let mut simulator = FaultSimulator::with_faults(&netlist, [fault]);
        let pattern = Pattern::new([a, b, Tri::Zero, Tri::One]);
        let report = simulator.simulate(&[pattern]).unwrap().remove(0);
        (
            report.good_outputs[0].lane(0),
            report.detections[0].lanes,
            simulator.detected(fault),
        )
    };
    assert_eq!(
        detect(Tri::Unknown, Tri::One),
        (Tri::Unknown, 0, false),
        "the faulty 0 against a good X is not a definite detection"
    );
    assert_eq!(
        detect(Tri::Unknown, Tri::Zero),
        (Tri::One, 1, true),
        "a forced 1 on AND(X, 0) is seen against the definite good 1"
    );
}

#[test]
fn a_pin_fault_reaches_only_its_reader() {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let y = gate(&mut builder, "y", GateKind::Xor, &[a, a]);
    observe(&mut builder, &[y]);
    let netlist = build(builder);
    let [pin0, pin1] = [
        netlist.gate(driving_gate(&netlist, y)).input_pin(0),
        netlist.gate(driving_gate(&netlist, y)).input_pin(1),
    ];
    let [stem0, stem1, branch0, branch1] = [
        FaultSite::Stem(a).stuck_at(false),
        FaultSite::Stem(a).stuck_at(true),
        FaultSite::Pin(pin0).stuck_at(false),
        FaultSite::Pin(pin1).stuck_at(true),
    ];
    let patterns = [Pattern::new([Tri::Zero]), Pattern::new([Tri::One])];
    let mut simulator = FaultSimulator::with_faults(&netlist, [stem0, stem1, branch0, branch1]);
    let reports = simulator.simulate(&patterns).unwrap();
    let lanes: Vec<u64> = reports[0].detections.iter().map(|d| d.lanes).collect();
    assert_eq!(lanes, [0, 0, 1 << 1, 1 << 0]);
    assert_eq!(
        simulator
            .detections()
            .iter()
            .map(|d| (d.fault, d.pattern))
            .collect::<Vec<_>>(),
        [(branch1, 0), (branch0, 1)]
    );
    assert_eq!(simulator.undetected(), [stem0, stem1]);
}

#[test]
fn a_pseudo_primary_output_pin_fault_changes_only_that_observation() {
    let netlist = build(captured_input());
    let [po] = netlist.primary_outputs() else {
        unreachable!()
    };
    let [ppo] = netlist.pseudo_primary_outputs() else {
        unreachable!()
    };
    let (po, ppo) = (*po, *ppo);
    assert_eq!(netlist.pin(po).net, netlist.pin(ppo).net);
    let fault = FaultSite::Pin(ppo).stuck_at(true);
    let mut simulator = FaultSimulator::with_faults(&netlist, [fault]);
    let reports = simulator
        .simulate(&[
            Pattern::new([Tri::Zero, Tri::Zero]),
            Pattern::new([Tri::One, Tri::Zero]),
        ])
        .unwrap();
    let report = &reports[0];
    assert_eq!(report.good_outputs[0].lane(0), Tri::Zero);
    assert_eq!(report.good_outputs[1].lane(1), Tri::One);
    assert_eq!(
        report.detections[0].lanes, 1,
        "a = 0 against the forced 1 at the cell input"
    );
    assert!(simulator.detected(fault));
}

#[test]
fn the_default_worklist_is_the_collapsed_representatives() {
    let netlist = build(reconvergent());
    let faults = CollapsedFaults::new(&netlist);
    let simulator = FaultSimulator::new(&netlist);
    assert_eq!(simulator.undetected(), faults.representatives());
    assert_eq!(simulator.netlist(), &netlist);
    assert_eq!(simulator.faults(), &faults);
}

#[test]
fn a_custom_worklist_is_deduplicated_and_ordered_like_the_universe() {
    let netlist = build(inverter());
    let faults = CollapsedFaults::new(&netlist);
    let [first, last] = [
        faults.mappings().first().unwrap().fault,
        faults.mappings().last().unwrap().fault,
    ];
    let simulator = FaultSimulator::with_faults(&netlist, [last, first, last]);
    assert_eq!(simulator.undetected(), [first, last]);
    assert!(!simulator.detected(first));
    let empty = FaultSimulator::with_faults(&netlist, []);
    assert!(empty.undetected().is_empty());
}

#[test]
fn a_fault_free_run_reports_the_good_outputs_and_no_detections() {
    let netlist = build(adder());
    let patterns = random_patterns(&netlist, 2, 70, true);
    let mut simulator = FaultSimulator::with_faults(&netlist, []);
    let reports = simulator.simulate(&patterns).unwrap();
    assert_eq!(reports.len(), 2);
    assert!(reports.iter().all(|report| report.detections.is_empty()));
    assert!(simulator.detections().is_empty());
    let (good, _) = scalar_table(&netlist, &patterns, &[]);
    for (report, good) in reports.iter().zip(good.chunks(64)) {
        for (pin, word) in report.good_outputs.iter().enumerate() {
            let expected: Vec<Tri> = good.iter().map(|values| tri(values[pin])).collect();
            let observed: Vec<Tri> = (0..report.patterns).map(|lane| word.lane(lane)).collect();
            assert_eq!(observed, expected);
        }
    }
}

#[test]
fn a_pattern_of_the_wrong_length_is_rejected_without_simulating() {
    let netlist = build(tree());
    let patterns = [
        random_patterns(&netlist, 1, 1, true)[0].clone(),
        Pattern::new([Tri::One, Tri::Zero]),
    ];
    let mut simulator = FaultSimulator::new(&netlist);
    let error = simulator.simulate(&patterns).unwrap_err();
    assert_eq!(
        error,
        SimulationError::PatternLength {
            pattern: 1,
            expected: 4,
            found: 2
        }
    );
    assert_eq!(
        error.to_string(),
        "pattern 1 has 2 input values, but the netlist has 4 combinational inputs"
    );
    assert_eq!(simulator.patterns_simulated(), 0);
    assert!(simulator.detections().is_empty());
    assert_eq!(
        simulator.undetected(),
        CollapsedFaults::new(&netlist).representatives()
    );
}

#[test]
fn an_empty_netlist_simulates_empty_patterns() {
    let netlist = build(empty());
    let patterns: Vec<Pattern> = (0..3).map(|_| Pattern::new(Vec::<Tri>::new())).collect();
    let mut simulator = FaultSimulator::new(&netlist);
    let reports = simulator.simulate(&patterns).unwrap();
    assert_eq!(reports.len(), 1);
    assert!(reports[0].good_outputs.is_empty());
    assert!(simulator.detections().is_empty());
    assert!(simulator.undetected().is_empty());
    assert_eq!(simulator.patterns_simulated(), 3);
}

#[test]
fn a_netlist_without_gates_still_compares_faults_on_observation_pins() {
    let netlist = build(wires_only());
    let patterns = (0..64)
        .map(|lane| Pattern::new([known(lane % 2 == 1), known(lane % 4 < 2)]))
        .collect::<Vec<Pattern>>();
    check_against_scalar("wires only", &netlist, &patterns);
}

#[test]
fn good_values_expose_the_good_circuit_of_the_last_batch() {
    /// The word of the bits of lane 0, 1, and so on; a lane past 63 or an
    /// unknown bit is X.
    fn word_of(bits: impl IntoIterator<Item = Bit>) -> Logic {
        bits.into_iter()
            .take(64)
            .enumerate()
            .fold(Logic::UNKNOWN, |word, (lane, bit)| Logic {
                known: word.known | (u64::from(bit != Bit::X) << lane),
                value: word.value | (u64::from(bit == Bit::T) << lane),
            })
    }

    for (name, netlist) in fixtures() {
        let faults = raw_faults(&netlist);
        let patterns = random_patterns(&netlist, 13, 70, true);
        let nets: Vec<Vec<Bit>> = patterns
            .iter()
            .map(|pattern| scalar_values(&netlist, &bits(pattern), &[]))
            .collect();
        let mut simulator = FaultSimulator::with_faults(&netlist, faults);
        assert!(
            simulator
                .good_values()
                .iter()
                .all(|word| *word == Logic::UNKNOWN),
            "{name}: every net is X before the first batch"
        );
        for (batch, chunk) in patterns.chunks(64).enumerate() {
            simulator.simulate(chunk).unwrap();
            let observed: Vec<Logic> = simulator.good_values().to_vec();
            let expected: Vec<Logic> = (0..netlist.num_nets())
                .map(|net| word_of(nets[batch * 64..].iter().map(|values| values[net])))
                .collect();
            assert_eq!(observed, expected, "{name}: batch {batch}");
        }
    }
}
