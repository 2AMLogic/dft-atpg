//! Launch-on-capture transition fault simulation against an independent
//! brute-force two-frame evaluator.
//!
//! The oracle lives in this file. It is two-valued and scalar: it
//! evaluates every gate from the definition documented on [`GateKind`],
//! once for the launch frame and once for the capture frame, and it calls
//! nothing from `dft_atpg::sim`. A transition fault is detected there when
//! its site holds the value the delayed edge starts from in frame 1 and,
//! in frame 2 with the primary inputs held, forcing the site to that value
//! changes an observed response. Provenance: original construction. The
//! sequential circuits are [`common`]'s and two more wired by hand from the
//! equations in their doc comments; the patterns the controls assert as
//! literals are worked out in the comments beside them.
//!
//! Every verdict on a fully specified pattern must equal the oracle's. A
//! pattern with X bits stands for all its 0/1 completions, and the
//! three-valued simulator may report X where they all agree; so on those a
//! reported detection must hold for every completion, and nothing more is
//! claimed.

mod common;

use std::collections::HashMap;

use common::{build, gate, input, net, observe};
use dft_atpg::fault::{
    transition_faults, CollapsedFaults, FaultSite, GateKind, NetId, Netlist, NetlistBuilder, PinId,
    Sink, Transition, TransitionFault,
};
use dft_atpg::sim::{
    FaultSimulator, Logic, Pattern, SimulationError, TransitionBatchReport, TransitionDetection,
    TransitionFaultLanes, TransitionSimulator, Tri,
};

/// One gate, by the definition documented on [`GateKind`].
fn gate_value(kind: GateKind, inputs: &[bool]) -> bool {
    match kind {
        GateKind::Buf => inputs[0],
        GateKind::Not => !inputs[0],
        GateKind::And => inputs.iter().all(|&value| value),
        GateKind::Nand => !inputs.iter().all(|&value| value),
        GateKind::Or => inputs.iter().any(|&value| value),
        GateKind::Nor => !inputs.iter().any(|&value| value),
        GateKind::Xor => inputs.iter().filter(|&&value| value).count() % 2 == 1,
        GateKind::Xnor => inputs.iter().filter(|&&value| value).count() % 2 == 0,
        GateKind::Mux => inputs[usize::from(inputs[2])],
        GateKind::Tie0 => false,
        GateKind::Tie1 => true,
    }
}

/// A site held at a value: the oracle's own picture of a stuck-at fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Forced {
    site: FaultSite,
    value: bool,
}

fn forced_at(forced: Option<Forced>, site: FaultSite, value: bool) -> bool {
    match forced {
        Some(forced) if forced.site == site => forced.value,
        _ => value,
    }
}

/// The value of every net when the combinational inputs hold `inputs`,
/// with `forced` wherever its site is driven or read.
fn values(netlist: &Netlist, inputs: &[bool], forced: Option<Forced>) -> Vec<bool> {
    let mut nets = vec![false; netlist.num_nets()];
    for (&net, &value) in netlist.combinational_inputs().iter().zip(inputs) {
        nets[net.index()] = forced_at(forced, FaultSite::Stem(net), value);
    }
    for &id in netlist.topological_order() {
        let net_gate = netlist.gate(id);
        let inputs: Vec<bool> = net_gate
            .input_pins()
            .zip(net_gate.inputs())
            .map(|(pin, &net)| forced_at(forced, FaultSite::Pin(pin), nets[net.index()]))
            .collect();
        let output = gate_value(net_gate.kind(), &inputs);
        nets[net_gate.output().index()] =
            forced_at(forced, FaultSite::Stem(net_gate.output()), output);
    }
    nets
}

/// What every observation pin reads, with `forced` where its pin observes.
fn observations(netlist: &Netlist, values: &[bool], forced: Option<Forced>) -> Vec<bool> {
    netlist
        .combinational_outputs()
        .iter()
        .map(|&pin| {
            forced_at(
                forced,
                FaultSite::Pin(pin),
                values[netlist.pin(pin).net.index()],
            )
        })
        .collect()
}

/// The two frames of one pattern: the nets after frame 1, the
/// combinational inputs of frame 2 and the good response of frame 2.
struct Frames {
    first: Vec<bool>,
    second: Vec<bool>,
    good: Vec<bool>,
}

/// Frame 1 from `pattern`, then frame 2 with the primary inputs of frame 1
/// and the state captured at the scan cell data inputs.
fn frames(netlist: &Netlist, pattern: &[bool]) -> Frames {
    let first = values(netlist, pattern, None);
    let mut second = pattern[..netlist.primary_inputs().len()].to_vec();
    second.extend(
        netlist
            .scan_cells()
            .map(|cell| first[netlist.pin(netlist.scan_cell(cell).d).net.index()]),
    );
    let good = observations(netlist, &values(netlist, &second, None), None);
    Frames {
        first,
        second,
        good,
    }
}

/// The value the delayed edge starts from: a rise starts at 0, a fall at 1.
fn held(fault: TransitionFault) -> bool {
    fault.transition == Transition::SlowToFall
}

fn site_value(netlist: &Netlist, site: FaultSite, values: &[bool]) -> bool {
    match site {
        FaultSite::Stem(net) => values[net.index()],
        FaultSite::Pin(pin) => values[netlist.pin(pin).net.index()],
    }
}

/// Whether the frame whose combinational inputs are `inputs` detects the
/// stuck-at fault the transition becomes: the site forced to the value the
/// delayed edge starts from changes some observed response.
fn captures(netlist: &Netlist, inputs: &[bool], fault: TransitionFault) -> bool {
    let forced = Some(Forced {
        site: fault.site,
        value: held(fault),
    });
    let good = observations(netlist, &values(netlist, inputs, None), None);
    let faulty = observations(netlist, &values(netlist, inputs, forced), forced);
    good != faulty
}

/// The brute-force two-frame oracle.
fn detects(netlist: &Netlist, frames: &Frames, fault: TransitionFault) -> bool {
    site_value(netlist, fault.site, &frames.first) == held(fault)
        && captures(netlist, &frames.second, fault)
}

/// The oracle's verdict on every pattern, as `[pattern][fault]`.
fn verdicts(
    netlist: &Netlist,
    faults: &[TransitionFault],
    patterns: &[Vec<bool>],
) -> Vec<Vec<bool>> {
    patterns
        .iter()
        .map(|pattern| {
            let frames = frames(netlist, pattern);
            faults
                .iter()
                .map(|&fault| detects(netlist, &frames, fault))
                .collect()
        })
        .collect()
}

fn tri(value: bool) -> Tri {
    if value {
        Tri::One
    } else {
        Tri::Zero
    }
}

fn pattern(bits: &[bool]) -> Pattern {
    Pattern::new(bits.iter().map(|&bit| tri(bit)).collect::<Vec<Tri>>())
}

/// Every 0/1 completion of `pattern`.
fn completions(pattern: &Pattern) -> Vec<Vec<bool>> {
    let unknown: Vec<usize> = pattern
        .values()
        .iter()
        .enumerate()
        .filter(|(_, value)| **value == Tri::Unknown)
        .map(|(position, _)| position)
        .collect();
    (0..1usize << unknown.len())
        .map(|choice| {
            let mut bits: Vec<bool> = pattern
                .values()
                .iter()
                .map(|&value| value == Tri::One)
                .collect();
            for (index, &position) in unknown.iter().enumerate() {
                bits[position] = choice >> index & 1 == 1;
            }
            bits
        })
        .collect()
}

/// Every binary input vector of `netlist`.
fn binary(netlist: &Netlist) -> Vec<Vec<bool>> {
    let count = netlist.combinational_inputs().len();
    assert!(count <= 7, "an exhaustive set holds at most 128 patterns");
    (0..1usize << count)
        .map(|vector| (0..count).map(|bit| vector >> bit & 1 == 1).collect())
        .collect()
}

/// Every three-valued input vector of `netlist`, as patterns.
fn ternary(netlist: &Netlist) -> Vec<Pattern> {
    let count = netlist.combinational_inputs().len();
    assert!(
        count <= 3,
        "an exhaustive three-valued table holds at most three inputs"
    );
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

/// splitmix64: Guy L. Steele Jr., Doug Lea and Christine H. Flood, "Fast
/// splittable pseudorandom number generators", OOPSLA 2014. The mixing
/// step and its constants are public domain.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

/// `count` patterns whose every input is 0, 1 or X with equal probability.
fn random_patterns(netlist: &Netlist, seed: u64, count: usize) -> Vec<Pattern> {
    let mut rng = Rng(seed);
    (0..count)
        .map(|_| {
            Pattern::new(
                netlist
                    .combinational_inputs()
                    .iter()
                    .map(|_| match rng.below(3) {
                        0 => Tri::Zero,
                        1 => Tri::One,
                        _ => Tri::Unknown,
                    })
                    .collect::<Vec<Tri>>(),
            )
        })
        .collect()
}

/// What one simulator run reported, per pattern.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Outcome {
    /// For each pattern, whether each fault was detected, or `None` when
    /// the fault had already left the worklist.
    verdict: Vec<Vec<Option<bool>>>,
    /// For each pattern, the state captured in frame 1, in cell order.
    captured: Vec<Vec<Tri>>,
    /// For each pattern, the response of frame 2, in observation order.
    outputs: Vec<Vec<Tri>>,
    detections: Vec<TransitionDetection>,
    undetected: Vec<TransitionFault>,
    patterns_simulated: usize,
}

fn lane_mask(report: &TransitionBatchReport) -> u64 {
    if report.patterns == 64 {
        u64::MAX
    } else {
        (1 << report.patterns) - 1
    }
}

/// Copies the used lanes of `words` into `per_pattern` and checks that the
/// lanes beyond the batch are X.
fn spread(
    words: &[Logic],
    first: usize,
    count: usize,
    used: u64,
    per_pattern: &mut [Vec<Tri>],
    what: &str,
) {
    for (pin, word) in words.iter().enumerate() {
        assert_eq!(
            word.known,
            word.known & used,
            "{what}: a lane beyond the batch is known"
        );
        for (lane, values) in per_pattern[first..first + count].iter_mut().enumerate() {
            values[pin] = word.lane(lane);
        }
    }
}

/// Simulates `patterns` with `chunk` of them per call.
fn run(
    netlist: &Netlist,
    faults: &[TransitionFault],
    patterns: &[Pattern],
    chunk: usize,
) -> Outcome {
    let index: HashMap<TransitionFault, usize> = faults
        .iter()
        .enumerate()
        .map(|(index, &fault)| (fault, index))
        .collect();
    let mut simulator = TransitionSimulator::with_faults(netlist, faults.iter().copied());
    let reports: Vec<TransitionBatchReport> = patterns
        .chunks(chunk)
        .flat_map(|part| simulator.simulate(part).unwrap())
        .collect();
    let mut outcome = Outcome {
        verdict: vec![vec![None; faults.len()]; patterns.len()],
        captured: vec![vec![Tri::Unknown; netlist.num_scan_cells()]; patterns.len()],
        outputs: vec![vec![Tri::Unknown; netlist.combinational_outputs().len()]; patterns.len()],
        detections: simulator.detections().to_vec(),
        undetected: simulator.undetected().to_vec(),
        patterns_simulated: simulator.patterns_simulated(),
    };
    let mut next = 0;
    for (batch, report) in reports.iter().enumerate() {
        assert_eq!(report.first_pattern, next, "batch {batch}");
        next += report.patterns;
        let used = lane_mask(report);
        let (first, count) = (report.first_pattern, report.patterns);
        spread(
            &report.captured,
            first,
            count,
            used,
            &mut outcome.captured,
            "captured state",
        );
        spread(
            &report.good_outputs,
            first,
            count,
            used,
            &mut outcome.outputs,
            "frame 2 response",
        );
        for lanes in &report.detections {
            let column = index[&lanes.fault];
            assert_eq!(
                lanes.lanes & !used,
                0,
                "batch {batch}: a lane beyond the batch detected a fault"
            );
            for lane in 0..count {
                outcome.verdict[first + lane][column] = Some(lanes.lanes >> lane & 1 == 1);
            }
        }
    }
    outcome
}

/// The first detecting pattern of every fault under `expected`, a verdict
/// per pattern: in pattern order and then in fault order.
fn first_detections(
    faults: &[TransitionFault],
    expected: &[Vec<bool>],
) -> Vec<TransitionDetection> {
    let mut detections: Vec<TransitionDetection> = (0..faults.len())
        .filter_map(|column| {
            expected
                .iter()
                .position(|row| row[column])
                .map(|pattern| TransitionDetection {
                    fault: faults[column],
                    pattern,
                })
        })
        .collect();
    detections.sort_by_key(|detection| detection.pattern);
    detections
}

/// The simulator's verdict on every pattern when each runs alone in a
/// fresh simulator, so that no fault has left the worklist.
fn alone(netlist: &Netlist, faults: &[TransitionFault], patterns: &[Pattern]) -> Vec<Vec<bool>> {
    patterns
        .iter()
        .map(|pattern| {
            let outcome = run(netlist, faults, std::slice::from_ref(pattern), 1);
            outcome.verdict[0]
                .iter()
                .map(|verdict| verdict.expect("a fresh simulator holds every fault"))
                .collect()
        })
        .collect()
}

/// Checks that `patterns`, simulated with `chunk` of them per call, agree
/// with `expected`, the verdict of every pattern: each batch lists exactly
/// the faults still in the worklist, with those verdicts, and a fault
/// leaves at its first detection.
fn check_run(
    name: &str,
    netlist: &Netlist,
    faults: &[TransitionFault],
    patterns: &[Pattern],
    expected: &[Vec<bool>],
    chunk: usize,
) -> Outcome {
    let outcome = run(netlist, faults, patterns, chunk);
    let detections = first_detections(faults, expected);
    for (pattern, verdicts) in outcome.verdict.iter().enumerate() {
        // The first pattern of the batch `pattern` is in: each call is cut
        // into batches of 64 of its own.
        let start = pattern / chunk * chunk + pattern % chunk / 64 * 64;
        for (column, (fault, verdict)) in faults.iter().zip(verdicts).enumerate() {
            let active = !detections
                .iter()
                .any(|detection| detection.fault == *fault && detection.pattern < start);
            assert_eq!(
                *verdict,
                active.then_some(expected[pattern][column]),
                "{name}, {chunk} per call: pattern {pattern}, {fault:?}"
            );
        }
    }
    assert_eq!(
        outcome.detections, detections,
        "{name}, {chunk} per call: first detections"
    );
    let undetected: Vec<TransitionFault> = faults
        .iter()
        .copied()
        .filter(|fault| !detections.iter().any(|detection| detection.fault == *fault))
        .collect();
    assert_eq!(
        outcome.undetected, undetected,
        "{name}, {chunk} per call: undetected"
    );
    assert_eq!(
        outcome.patterns_simulated,
        patterns.len(),
        "{name}, {chunk} per call: patterns simulated"
    );
    outcome
}

/// Checks the responses of a run against the oracle's frames: the state
/// captured in frame 1 and the good response of frame 2.
fn check_responses(name: &str, netlist: &Netlist, patterns: &[Vec<bool>], outcome: &Outcome) {
    for (pattern, bits) in patterns.iter().enumerate() {
        let pair = frames(netlist, bits);
        for (cell, id) in netlist.scan_cells().enumerate() {
            let expected = tri(pair.first[netlist.pin(netlist.scan_cell(id).d).net.index()]);
            assert_eq!(
                outcome.captured[pattern][cell], expected,
                "{name}: pattern {pattern}, cell {cell} captured"
            );
        }
        for (pin, &expected) in pair.good.iter().enumerate() {
            assert_eq!(
                outcome.outputs[pattern][pin],
                tri(expected),
                "{name}: pattern {pattern}, output {pin}"
            );
        }
    }
}

/// A cell that captures the complement of its own output, behind
/// `s = a + q`, the only primary output. The inputs are `a` and `q`; `d`
/// is read by nothing but the cell.
fn scan_toggle() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let q = builder.net("q");
    let d = gate(&mut builder, "d", GateKind::Not, &[q]);
    builder.add_scan_cell(q, d);
    let s = gate(&mut builder, "s", GateKind::Or, &[a, q]);
    observe(&mut builder, &[s]);
    build(builder)
}

/// A three-cell path with a site of every kind. `h = b XOR q0` feeds a gate
/// and cell 1; `t = q2 a'` feeds cell 0 alone; `m` is `c` when `b` is 0 and
/// `q1` when `b` is 1, and feeds `y` alone; `y = m + h + 0` feeds a primary
/// output and cell 2; `v = XNOR(d, d)` is a constant at a primary output;
/// and `zero` is a constant read by a gate. The cells capture `t`, `h` and
/// `y` for `q0`, `q1` and `q2`. The inputs are `a`, `b`, `c`, `d`, `q0`,
/// `q1`, `q2`, so the circuit has 128 fully specified patterns.
fn scan_path() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let c = input(&mut builder, "c");
    let d = input(&mut builder, "d");
    let q0 = builder.net("q0");
    let q1 = builder.net("q1");
    let q2 = builder.net("q2");
    let zero = builder.net("zero");
    builder.add_gate(GateKind::Tie0, zero, &[]);
    let na = gate(&mut builder, "na", GateKind::Not, &[a]);
    let h = gate(&mut builder, "h", GateKind::Xor, &[b, q0]);
    let m = gate(&mut builder, "m", GateKind::Mux, &[c, q1, b]);
    let t = gate(&mut builder, "t", GateKind::And, &[q2, na]);
    let y = gate(&mut builder, "y", GateKind::Or, &[m, h, zero]);
    let v = gate(&mut builder, "v", GateKind::Xnor, &[d, d]);
    builder.add_scan_cell(q0, t);
    builder.add_scan_cell(q1, h);
    builder.add_scan_cell(q2, y);
    observe(&mut builder, &[y, v]);
    build(builder)
}

/// The sites whose value depends on no scan cell: a net driven by a
/// primary input or a constant, or by a gate all of whose inputs are such
/// nets, and the pins that read them.
fn primary_only(netlist: &Netlist) -> Vec<FaultSite> {
    let mut independent = vec![false; netlist.num_nets()];
    for &net in netlist.primary_inputs() {
        independent[net.index()] = true;
    }
    for &id in netlist.topological_order() {
        let net_gate = netlist.gate(id);
        let constant = matches!(net_gate.kind(), GateKind::Tie0 | GateKind::Tie1);
        independent[net_gate.output().index()] = constant
            || net_gate
                .inputs()
                .iter()
                .all(|&net| independent[net.index()]);
    }
    netlist
        .nets()
        .filter(|&net| independent[net.index()])
        .map(FaultSite::Stem)
        .chain(
            netlist
                .pins()
                .filter(|&pin| independent[netlist.pin(pin).net.index()])
                .map(FaultSite::Pin),
        )
        .collect()
}

/// Both transitions at every site.
fn both(sites: impl IntoIterator<Item = FaultSite>) -> Vec<TransitionFault> {
    sites
        .into_iter()
        .flat_map(|site| [site.slow_to_rise(), site.slow_to_fall()])
        .collect()
}

/// What kind of site a fault is at.
fn kind(netlist: &Netlist, site: FaultSite) -> &'static str {
    match site {
        FaultSite::Stem(_) => "stem",
        FaultSite::Pin(pin) => match netlist.pin(pin).sink {
            Sink::GateInput { .. } => "gate input",
            Sink::PrimaryOutput(_) => "primary output",
            Sink::PseudoPrimaryOutput(_) => "scan cell data input",
        },
    }
}

fn all_faults(netlist: &Netlist) -> Vec<TransitionFault> {
    transition_faults(netlist).collect()
}

/// The patterns of `netlist` that report a detection, and the rest of
/// `faults` with them: the oracle never detects a fault of the rest.
fn no_detection(netlist: &Netlist, faults: &[TransitionFault], patterns: &[Pattern]) {
    let completions: Vec<Vec<bool>> = patterns.iter().flat_map(completions).collect();
    assert!(
        verdicts(netlist, faults, &completions)
            .iter()
            .all(|row| !row.iter().any(|&detected| detected)),
        "the oracle detects none of them"
    );
    let mut simulator = TransitionSimulator::with_faults(netlist, faults.iter().copied());
    let reports = simulator.simulate(patterns).unwrap();
    assert!(reports
        .iter()
        .all(|report| report.detections.iter().all(|lanes| lanes.lanes == 0)));
    assert!(simulator.detections().is_empty());
    assert_eq!(simulator.undetected(), faults);
    for fault in faults {
        assert!(!simulator.detected(*fault));
    }
}

/// Checks every verdict of the fully specified patterns of `netlist`
/// against the oracle: each pattern alone in a fresh simulator, so that no
/// fault has left the worklist, and all of them in one call.
fn check_every_verdict(name: &str, netlist: &Netlist) -> Vec<TransitionDetection> {
    let faults = all_faults(netlist);
    let bits = binary(netlist);
    let patterns: Vec<Pattern> = bits.iter().map(|bits| pattern(bits)).collect();
    let expected = verdicts(netlist, &faults, &bits);
    assert_eq!(
        alone(netlist, &faults, &patterns),
        expected,
        "{name}: every verdict"
    );
    let outcome = check_run(name, netlist, &faults, &patterns, &expected, usize::MAX);
    check_responses(name, netlist, &bits, &outcome);
    first_detections(&faults, &expected)
}

#[test]
fn every_verdict_matches_the_brute_force_oracle_on_fully_specified_patterns() {
    let authored = [
        ("scan toggle", scan_toggle()),
        ("scan path", scan_path()),
        ("scan counter", common::scan_counter()),
        ("scan adder of 2 bits", common::scan_adder(2)),
        ("scan adder of 3 bits", common::scan_adder(3)),
    ];
    // A random circuit may well hold no detectable transition fault, as
    // one whose cells capture constants does; only its verdicts are checked.
    let random: Vec<(String, Netlist)> = (0..12u64)
        .filter_map(|seed| {
            let netlist = common::random_circuit(seed);
            (netlist.num_scan_cells() > 0).then(|| (format!("random circuit {seed}"), netlist))
        })
        .collect();
    assert!(
        random.len() >= 3,
        "{} random circuits have scan cells",
        random.len()
    );

    for (name, netlist) in &authored {
        let detections = check_every_verdict(name, netlist);
        assert!(
            !detections.is_empty() && detections.len() < all_faults(netlist).len(),
            "{name}: some faults are detected and others never are"
        );
    }
    for (name, netlist) in &random {
        check_every_verdict(name, netlist);
    }

    // The scan path, whose 128 patterns cover every site: every kind of
    // site and both transitions have a detected fault.
    let netlist = scan_path();
    let detections = check_every_verdict("scan path", &netlist);
    for site in [
        "stem",
        "gate input",
        "primary output",
        "scan cell data input",
    ] {
        assert!(
            detections
                .iter()
                .any(|detection| kind(&netlist, detection.fault.site) == site),
            "a {site} site is detected"
        );
    }
    for transition in [Transition::SlowToRise, Transition::SlowToFall] {
        assert!(
            detections
                .iter()
                .any(|detection| detection.fault.transition == transition),
            "a {transition:?} fault is detected"
        );
    }
}

#[test]
fn a_difference_seen_only_at_a_scan_cell_data_input_is_a_detection() {
    let netlist = scan_toggle();
    let d = FaultSite::Stem(net(&netlist, "d"));
    let [data] = netlist.pseudo_primary_outputs() else {
        unreachable!()
    };
    let faults = [d.slow_to_fall(), FaultSite::Pin(*data).slow_to_fall()];
    // (a, q) = (0, 0). Frame 1: d = 1, s = 0, so q captures 1.
    // Frame 2: d = 0, s = 1. The cell input falls and only the cell reads d.
    let mut simulator = TransitionSimulator::with_faults(&netlist, faults.iter().copied());
    let reports = simulator.simulate(&[pattern(&[false, false])]).unwrap();
    assert_eq!(reports[0].captured, [Logic { value: 1, known: 1 }]);
    assert_eq!(
        reports[0].good_outputs,
        [Logic { value: 1, known: 1 }, Logic { value: 0, known: 1 }]
    );
    let lanes: Vec<u64> = reports[0]
        .detections
        .iter()
        .map(|lanes| lanes.lanes)
        .collect();
    assert_eq!(
        lanes,
        [1, 1],
        "the fall at d is seen at the cell input alone"
    );
    assert_eq!(
        simulator.detections(),
        [
            TransitionDetection {
                fault: faults[0],
                pattern: 0
            },
            TransitionDetection {
                fault: faults[1],
                pattern: 0
            },
        ]
    );
    // The oracle: the good and the faulty frame 2 differ at the cell input
    // alone, which is observation 1.
    let pair = frames(&netlist, &[false, false]);
    let forced = Some(Forced {
        site: d,
        value: true,
    });
    assert_eq!(pair.good, [true, false]);
    assert_eq!(
        observations(&netlist, &values(&netlist, &pair.second, forced), forced),
        [true, true]
    );
    assert!(detects(&netlist, &pair, faults[0]));
    assert!(detects(&netlist, &pair, faults[1]));
}

#[test]
fn a_rise_seen_only_at_a_scan_cell_data_input_is_a_detection() {
    // The scan counter with (en, q0, q1) = (1, 1, 0).
    // Frame 1: t = 1, d0 = 0, d1 = 1, carry = 0, so q0 captures 0 and q1
    // captures 1. Frame 2: t = 0, d0 = 1, d1 = 1, carry = 0. `d0` rises and
    // only cell 0 reads it.
    let netlist = common::scan_counter();
    let d0 = net(&netlist, "d0");
    assert_eq!(netlist.fanout(d0), &netlist.pseudo_primary_outputs()[..1]);
    let fault = FaultSite::Stem(d0).slow_to_rise();
    let mut simulator = TransitionSimulator::with_faults(&netlist, [fault]);
    let reports = simulator
        .simulate(&[pattern(&[true, true, false])])
        .unwrap();
    assert_eq!(
        reports[0].captured,
        [Logic { value: 0, known: 1 }, Logic { value: 1, known: 1 }]
    );
    assert_eq!(
        reports[0].good_outputs,
        [
            Logic { value: 0, known: 1 },
            Logic { value: 1, known: 1 },
            Logic { value: 1, known: 1 }
        ]
    );
    assert_eq!(
        reports[0].detections,
        [TransitionFaultLanes { fault, lanes: 1 }]
    );
    assert!(simulator.detected(fault));
    let pair = frames(&netlist, &[true, true, false]);
    let forced = Some(Forced {
        site: FaultSite::Stem(d0),
        value: false,
    });
    assert_eq!(
        observations(&netlist, &values(&netlist, &pair.second, forced), forced),
        [false, false, true],
        "only the cell input of `d0` changes"
    );
    assert!(detects(&netlist, &pair, fault));
}

#[test]
fn the_frame_1_value_alone_decides_when_frame_2_detects_the_stuck_at_fault() {
    let netlist = scan_toggle();
    let s = FaultSite::Stem(net(&netlist, "s"));
    let slow = s.slow_to_rise();
    let stuck = slow.stuck_at();
    assert_eq!(stuck, s.stuck_at(false));
    // Frame 1 from (a, q), the state it captures, then frame 2:
    //   (0, 0): d = 1, s = 0 | q = 1 | d = 0, s = 1   `s` rises: detected
    //   (1, 0): d = 1, s = 1 | q = 1 | d = 0, s = 1   `s` stays at 1
    //   (X, 0): d = 1, s = X | q = 1 | d = 0, s = 1   `s` is unknown
    let patterns = [
        pattern(&[false, false]),
        pattern(&[true, false]),
        Pattern::new([Tri::Unknown, Tri::Zero]),
    ];
    let mut simulator = TransitionSimulator::with_faults(&netlist, [slow]);
    let reports = simulator.simulate(&patterns).unwrap();
    assert_eq!(
        reports[0].captured,
        [Logic {
            value: 0b111,
            known: 0b111
        }]
    );
    assert_eq!(
        reports[0].good_outputs,
        [
            Logic {
                value: 0b111,
                known: 0b111
            },
            Logic {
                value: 0,
                known: 0b111
            },
        ]
    );
    assert_eq!(
        reports[0].detections,
        [TransitionFaultLanes {
            fault: slow,
            lanes: 1 << 0
        }]
    );
    assert_eq!(
        simulator.detections(),
        [TransitionDetection {
            fault: slow,
            pattern: 0
        }]
    );
    // Frame 2 of the last two patterns, which the simulator builds from the
    // captured state, detects `s` stuck at 0 just as the first one does.
    for frame in [
        [Tri::Zero, Tri::One],
        [Tri::One, Tri::One],
        [Tri::Unknown, Tri::One],
    ] {
        let mut stuck_at = FaultSimulator::with_faults(&netlist, [stuck]);
        stuck_at.simulate(&[Pattern::new(frame)]).unwrap();
        assert!(
            stuck_at.detected(stuck),
            "{frame:?}: frame 2 detects the stuck-at fault"
        );
    }
    // The oracle agrees: frame 2 captures every one, and only a frame 1
    // that leaves `s` at 0 launches the rise.
    for (a, launched) in [(false, true), (true, false)] {
        let pair = frames(&netlist, &[a, false]);
        assert!(
            captures(&netlist, &pair.second, slow),
            "a = {a}: frame 2 detects the stuck-at fault"
        );
        assert_eq!(detects(&netlist, &pair, slow), launched, "a = {a}");
    }
    // An unknown that reaches nothing is harmless: the fall at `d` needs
    // only `q = 0` in frame 1, and frame 2 has `q = 1`.
    let fall = FaultSite::Stem(net(&netlist, "d")).slow_to_fall();
    let mut simulator = TransitionSimulator::with_faults(&netlist, [fall]);
    let reports = simulator
        .simulate(&[Pattern::new([Tri::Unknown, Tri::Zero])])
        .unwrap();
    assert_eq!(
        reports[0].detections,
        [TransitionFaultLanes {
            fault: fall,
            lanes: 1
        }]
    );
}

#[test]
fn a_site_that_depends_only_on_primary_inputs_is_never_detected() {
    for netlist in [
        scan_toggle(),
        scan_path(),
        common::scan_counter(),
        common::scan_adder(3),
    ] {
        let independent = primary_only(&netlist);
        assert!(!independent.is_empty());
        let faults = both(independent.clone());
        let mut patterns: Vec<Pattern> =
            binary(&netlist).iter().map(|bits| pattern(bits)).collect();
        patterns.extend(random_patterns(&netlist, 9, 130));
        no_detection(&netlist, &faults, &patterns);

        // The guard is not vacuous: the same patterns do detect faults at
        // sites that depend on a scan cell.
        let every = all_faults(&netlist);
        let dependent: Vec<TransitionFault> = every
            .iter()
            .copied()
            .filter(|fault| !independent.contains(&fault.site))
            .collect();
        let bits: Vec<Vec<bool>> = patterns.iter().flat_map(completions).collect();
        assert!(verdicts(&netlist, &dependent, &bits)
            .iter()
            .any(|row| row.iter().any(|&detected| detected)));
        let mut simulator = TransitionSimulator::with_faults(&netlist, dependent.iter().copied());
        simulator.simulate(&patterns).unwrap();
        assert!(!simulator.detections().is_empty());
    }
}

/// Every detection the simulator reports on `patterns` is a detection of
/// the oracle on every 0/1 completion of that pattern.
fn check_sound(netlist: &Netlist, patterns: &[Pattern]) {
    let faults = all_faults(netlist);
    let reported = alone(netlist, &faults, patterns);
    let mut count = 0;
    for ((pattern, verdicts), completions) in patterns
        .iter()
        .zip(&reported)
        .zip(patterns.iter().map(completions))
    {
        for (column, &detected) in verdicts.iter().enumerate() {
            if !detected {
                continue;
            }
            count += 1;
            for bits in &completions {
                assert!(
                    detects(netlist, &frames(netlist, bits), faults[column]),
                    "{pattern:?} reports {:?}, which the completion {:?} does not detect",
                    faults[column],
                    bits
                );
            }
        }
    }
    assert!(count > 0, "the patterns report at least one detection");
}

#[test]
fn every_reported_detection_holds_under_every_completion_of_the_pattern() {
    let exhaustive: Vec<(Netlist, Vec<Pattern>)> = [scan_toggle(), common::scan_counter()]
        .into_iter()
        .map(|netlist| {
            let patterns = ternary(&netlist);
            (netlist, patterns)
        })
        .collect();
    let random: Vec<(Netlist, Vec<Pattern>)> =
        [scan_path(), common::scan_adder(3), common::scan_counter()]
            .into_iter()
            .map(|netlist| {
                let patterns = random_patterns(&netlist, 21, 130);
                (netlist, patterns)
            })
            .collect();
    for (netlist, patterns) in exhaustive.into_iter().chain(random) {
        check_sound(&netlist, &patterns);
    }
}

#[test]
fn verdicts_and_first_detections_do_not_depend_on_the_batching() {
    // Fully specified: 128 patterns of the scan path, against the oracle.
    let netlist = scan_path();
    let faults = all_faults(&netlist);
    let bits = binary(&netlist);
    let patterns: Vec<Pattern> = bits.iter().map(|bits| pattern(bits)).collect();
    let expected = verdicts(&netlist, &faults, &bits);
    assert_eq!(alone(&netlist, &faults, &patterns), expected);
    for chunk in [1, 63, 64, 65, 100, usize::MAX] {
        let outcome = check_run("scan path", &netlist, &faults, &patterns, &expected, chunk);
        check_responses("scan path", &netlist, &bits, &outcome);
    }
    // With X bits: 130 patterns, against the same simulator run one
    // pattern at a time in a fresh simulator.
    for netlist in [scan_path(), common::scan_adder(3), common::scan_counter()] {
        let faults = all_faults(&netlist);
        let patterns = random_patterns(&netlist, 5, 130);
        let expected = alone(&netlist, &faults, &patterns);
        for chunk in [1, 63, 64, 65, 100, usize::MAX] {
            check_run(
                "random patterns",
                &netlist,
                &faults,
                &patterns,
                &expected,
                chunk,
            );
        }
    }
}

#[test]
fn a_netlist_without_scan_cells_detects_no_transition_fault() {
    for netlist in [common::arbiter(), common::selector(), common::every_gate()] {
        let faults = all_faults(&netlist);
        let patterns: Vec<Pattern> = binary(&netlist).iter().map(|bits| pattern(bits)).collect();
        no_detection(&netlist, &faults, &patterns);
    }
}

#[test]
fn the_default_worklist_is_the_uncollapsed_universe() {
    let netlist = scan_path();
    let faults = all_faults(&netlist);
    let simulator = TransitionSimulator::new(&netlist);
    assert_eq!(simulator.netlist(), &netlist);
    assert_eq!(simulator.undetected(), faults);
    assert_eq!(faults.len(), 2 * (netlist.num_nets() + netlist.num_pins()));
    // The same sites in the same order as the stuck-at universe, each
    // stuck-at polarity replaced by the transition that holds its value,
    // and none of the stuck-at collapsing applied.
    let stuck = CollapsedFaults::new(&netlist);
    assert_eq!(faults.len(), stuck.raw_count());
    assert!(stuck.collapsed_count() < faults.len());
    for (fault, mapping) in faults.iter().zip(stuck.mappings()) {
        assert_eq!(fault.site, mapping.fault.site);
        assert_eq!(held(*fault), mapping.fault.stuck_at);
        assert_eq!(fault.stuck_at(), mapping.fault);
    }
    assert_eq!(
        faults[0],
        FaultSite::Stem(netlist.primary_inputs()[0]).slow_to_rise()
    );
    assert_eq!(
        faults[1],
        FaultSite::Stem(netlist.primary_inputs()[0]).slow_to_fall()
    );
}

#[test]
fn a_custom_worklist_is_deduplicated_and_ordered_like_the_universe() {
    let netlist = scan_toggle();
    let faults = all_faults(&netlist);
    let (first, last) = (faults[0], faults[faults.len() - 1]);
    let simulator = TransitionSimulator::with_faults(&netlist, [last, first, last]);
    assert_eq!(simulator.undetected(), [first, last]);
    assert!(!simulator.detected(first));
    assert_eq!(simulator.patterns_simulated(), 0);
    assert!(simulator.detections().is_empty());
    let empty = TransitionSimulator::with_faults(&netlist, []);
    assert!(empty.undetected().is_empty());
}

#[test]
#[should_panic(expected = "site outside the netlist")]
fn a_fault_outside_the_netlist_is_refused() {
    let netlist = scan_toggle();
    let outside = FaultSite::Stem(NetId(99)).slow_to_rise();
    let _ = TransitionSimulator::with_faults(&netlist, [outside]);
}

#[test]
#[should_panic(expected = "site outside the netlist")]
fn a_fault_at_a_pin_outside_the_netlist_is_refused() {
    let netlist = scan_toggle();
    let outside = FaultSite::Pin(PinId(99)).slow_to_fall();
    let _ = TransitionSimulator::with_faults(&netlist, [outside]);
}

#[test]
fn a_pattern_of_the_wrong_length_is_rejected_without_simulating() {
    let netlist = common::scan_counter();
    let faults = all_faults(&netlist);
    let patterns = [
        pattern(&[true, false, true]),
        Pattern::new([Tri::One, Tri::Zero]),
    ];
    let mut simulator = TransitionSimulator::with_faults(&netlist, faults.iter().copied());
    let error = simulator.simulate(&patterns).unwrap_err();
    assert_eq!(
        error,
        SimulationError::PatternLength {
            pattern: 1,
            expected: 3,
            found: 2
        }
    );
    assert_eq!(simulator.patterns_simulated(), 0);
    assert!(simulator.detections().is_empty());
    assert_eq!(simulator.undetected(), faults);
}

#[test]
fn an_empty_call_returns_no_report_and_an_empty_netlist_simulates() {
    let netlist = scan_toggle();
    let mut simulator = TransitionSimulator::new(&netlist);
    assert!(simulator.simulate(&[]).unwrap().is_empty());
    assert_eq!(simulator.patterns_simulated(), 0);

    let netlist = build(NetlistBuilder::new());
    let patterns: Vec<Pattern> = (0..3).map(|_| Pattern::new(Vec::<Tri>::new())).collect();
    let mut simulator = TransitionSimulator::new(&netlist);
    let reports = simulator.simulate(&patterns).unwrap();
    assert_eq!(reports.len(), 1);
    assert!(reports[0].captured.is_empty());
    assert!(reports[0].good_outputs.is_empty());
    assert!(reports[0].detections.is_empty());
    assert_eq!(simulator.patterns_simulated(), 3);
}
