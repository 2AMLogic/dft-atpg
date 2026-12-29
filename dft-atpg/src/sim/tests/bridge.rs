//! Provenance: original construction. The scan fixture has b = !!q,
//! y = sel ? b : !a, and scan D = a & b. The scalar reference forces
//! each stem as its driver writes it, and compares the two circuits at
//! every observation pin for every three-valued input combination.

use super::*;
use crate::common::{net, shared_read};
use crate::json::{parse, Value};
use BridgeModel::{ADominant, BDominant, WiredAnd, WiredOr};
use BridgeOutcome::{Detected, SkippedFeedback, Undetected};
use Tri::{One, Unknown, Zero};

fn scan_fanout() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let a = input(&mut builder, "a");
    let sel = input(&mut builder, "sel");
    let q = builder.net("q");
    let low = gate(&mut builder, "low", GateKind::Not, &[a]);
    let mid = gate(&mut builder, "mid", GateKind::Not, &[q]);
    let b = gate(&mut builder, "b", GateKind::Not, &[mid]);
    let y = gate(&mut builder, "y", GateKind::Mux, &[low, b, sel]);
    let d = gate(&mut builder, "d", GateKind::And, &[a, b]);
    builder.add_scan_cell(q, d);
    builder.add_primary_output(y);
    build(builder)
}

fn scalar_detects(
    netlist: &Netlist,
    pattern: &[Bit],
    a: NetId,
    b: NetId,
    model: BridgeModel,
) -> bool {
    let good = scalar_values(netlist, pattern, &[]);
    let drivers = [good[a.index()], good[b.index()]];
    let resolved = match model {
        WiredAnd => bit_gate(GateKind::And, &drivers),
        WiredOr => bit_gate(GateKind::Or, &drivers),
        ADominant => drivers[0],
        BDominant => drivers[1],
    };
    let faulty = scalar_circuit(netlist, pattern, |site, value| match site {
        FaultSite::Stem(net) if net == a || net == b => resolved,
        _ => value,
    });
    netlist.combinational_outputs().iter().any(|&pin| {
        let i = netlist.pin(pin).net.index();
        matches!((good[i], faulty[i]), (Bit::T, Bit::F) | (Bit::F, Bit::T))
    })
}

#[test]
fn every_pattern_agrees_with_the_scalar_reference() {
    // In each row only the named dominant model can run when the pair
    // has a path. No path crosses the scan boundary from d to q.
    let fixtures = [
        (
            scan_fanout(),
            [
                ("a", "b", None),
                ("q", "b", Some(ADominant)),
                ("d", "b", Some(BDominant)),
            ],
        ),
        (
            shared_read(),
            [
                ("c", "n", None),
                ("a", "y", Some(ADominant)),
                ("y", "n", Some(BDominant)),
            ],
        ),
    ];
    for (netlist, cases) in fixtures {
        let pairs = cases.map(|(a, b, _)| (net(&netlist, a), net(&netlist, b)));
        let width = netlist.combinational_inputs().len();
        for vector in 0..3usize.pow(width as u32) {
            let digits: Vec<_> = (0..width)
                .map(|i| Tri::ALL[vector / 3usize.pow(i as u32) % 3])
                .collect();
            let pattern = Pattern::new(digits);
            let scalar = bits(&pattern);
            let report = simulate_bridges(&netlist, &pairs, &[pattern]).unwrap();
            assert_eq!(report.trials.len(), 4 * pairs.len());
            for (i, trials) in report.trials.chunks(4).enumerate() {
                let (a, b) = pairs[i];
                let (_, _, allowed) = cases[i];
                for (trial, model) in trials.iter().zip(BridgeModel::ALL) {
                    let expected = if allowed.is_some_and(|only| only != model) {
                        SkippedFeedback
                    } else if scalar_detects(&netlist, &scalar, a, b, model) {
                        Detected { first_pattern: 0 }
                    } else {
                        Undetected
                    };
                    assert_eq!(
                        (trial.a, trial.b, trial.model, trial.outcome),
                        (a, b, model, expected),
                        "pair ({a:?}, {b:?}), {model:?}, inputs {scalar:?}"
                    );
                }
            }
        }
    }
}

#[test]
fn first_detection_indices_span_batches_and_x_never_detects_alone() {
    let circuit = scan_fanout();
    let pair = [(net(&circuit, "a"), net(&circuit, "b"))];
    let outcomes = |patterns: &[Pattern]| {
        simulate_bridges(&circuit, &pair, patterns)
            .unwrap()
            .trials
            .iter()
            .map(|trial| trial.outcome)
            .collect::<Vec<_>>()
    };
    // With sel = 1, y reads b directly. A change to or from X at
    // y or d yields no opposite known response.
    assert_eq!(
        outcomes(&[
            Pattern::new([Unknown, One, Zero]),
            Pattern::new([One, One, Unknown])
        ]),
        [Undetected; 4]
    );
    let mut patterns = vec![Pattern::new([Zero, Zero, Zero]); 131];
    patterns[63] = Pattern::new([One, One, Zero]); // b rising is observable
    patterns[129] = Pattern::new([One, Zero, Zero]); // now !a is observable too
    patterns[130] = patterns[129].clone();
    let early = Detected { first_pattern: 63 };
    let late = Detected { first_pattern: 129 };
    assert_eq!(outcomes(&patterns), [late, early, early, late]);
}

#[test]
fn reports_unique_pairs_in_first_orientation_and_counts_only_simulated_trials_for_coverage() {
    let circuit = scan_fanout();
    let (a, b, q) = (net(&circuit, "a"), net(&circuit, "b"), net(&circuit, "q"));
    let pairs = [(b, a), (a, b), (b, a), (q, b)];
    let patterns = [Pattern::new([One, One, Zero])];
    let report = simulate_bridges(&circuit, &pairs, &patterns).unwrap();
    let json = report.json();
    assert_eq!(
        json,
        simulate_bridges(&circuit, &[(b, a), (q, b)], &patterns)
            .unwrap()
            .json()
    );
    let expected = format!(
        r#"{{
        "schema": "dft-atpg/bridge-coverage/1",
        "detected": 2, "undetected": 3, "skipped": 3, "fault_coverage_pct": 40,
        "undetected_trials": [
            {{"a":{b},"b":{a},"model":"wired-and"}},
            {{"a":{b},"b":{a},"model":"a-dominant"}},
            {{"a":{q},"b":{b},"model":"a-dominant"}}
        ]}}"#,
        a = a.index(),
        b = b.index(),
        q = q.index()
    );
    assert_eq!(parse(&json).unwrap(), parse(&expected).unwrap());
}

#[test]
fn json_bounds_only_the_list_and_empty_denominator_is_one_hundred() {
    let mut builder = NetlistBuilder::new();
    let stem = input(&mut builder, "source");
    let pairs: Vec<_> = (0..=BridgeReport::MAX_UNDETECTED / 4)
        .map(|i| (stem, input(&mut builder, &format!("other{i}"))))
        .collect();
    let circuit = build(builder);
    let report = simulate_bridges(&circuit, &pairs, &[]).unwrap();
    let json = parse(&report.json()).unwrap();
    assert_eq!(
        json.member("undetected"),
        Some(&Value::Number((pairs.len() * 4) as f64))
    );
    assert_eq!(json.member("fault_coverage_pct"), Some(&Value::Number(0.0)));
    let Some(Value::Array(entries)) = json.member("undetected_trials") else {
        panic!("missing list")
    };
    assert_eq!(entries.len(), BridgeReport::MAX_UNDETECTED);
    for (i, entry) in entries.iter().enumerate() {
        let (a, b) = pairs[i / 4];
        let model = ["wired-and", "wired-or", "a-dominant", "b-dominant"][i % 4];
        assert_eq!(entry.member("a"), Some(&Value::Number(a.index() as f64)));
        assert_eq!(entry.member("b"), Some(&Value::Number(b.index() as f64)));
        assert_eq!(
            entry.member("model"),
            Some(&Value::String(model.to_owned()))
        );
    }
    let empty = simulate_bridges(&circuit, &[], &[]).unwrap();
    let json = parse(&empty.json()).unwrap();
    for count in ["detected", "undetected", "skipped"] {
        assert_eq!(json.member(count), Some(&Value::Number(0.0)));
    }
    assert_eq!(
        json.member("fault_coverage_pct"),
        Some(&Value::Number(100.0))
    );
    assert_eq!(
        json.member("undetected_trials"),
        Some(&Value::Array(Vec::new()))
    );
}

#[test]
fn rejects_invalid_endpoints_and_ill_sized_patterns() {
    let circuit = scan_fanout();
    let (a, b) = (net(&circuit, "a"), net(&circuit, "b"));
    let outside = NetId(circuit.num_nets() as u32);
    for (left, right) in [(a, a), (outside, b), (a, outside)] {
        assert_eq!(
            simulate_bridges(&circuit, &[(a, b), (left, right)], &[]),
            Err(SimulationError::InvalidBridgePair {
                pair: 1,
                a: left,
                b: right
            })
        );
    }
    assert_eq!(
        simulate_bridges(&circuit, &[], &[Pattern::new([Zero; 3]), Pattern::new([])]),
        Err(SimulationError::PatternLength {
            pattern: 1,
            expected: 3,
            found: 0
        })
    );
}
