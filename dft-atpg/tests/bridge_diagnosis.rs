//! Diagnosis of two-net shorts from a failing-response log, on a
//! primitive full-scan circuit and on the same circuit mapped to the
//! library cells of `tests/fixtures/cells.lib`.
//!
//! Provenance: original construction. Every circuit here is wired by hand
//! from the equations in its doc comment, and the mapped copy is the same
//! equations as cell instances. Every expected response, failure and
//! score is worked by hand in the comment beside it, from the resolution
//! rule of the model: both stems take the AND, the OR or one driver's
//! good value, and the short shows where the good and the shorted value
//! are both known and differ. No simulator is consulted for what a trial
//! must predict.

mod common;

use common::{build, gate, input, net};
use dft_atpg::diagnosis::{
    BridgeCandidate, BridgeDiagnoser, BridgeDiagnosis, ChainOrder, Failure, FailureLog, LogError,
    Observation, SetupError,
};
use dft_atpg::fault::liberty::Library;
use dft_atpg::fault::{GateKind, NetId, Netlist, NetlistBuilder, ScanCellId};
use dft_atpg::sim::{BridgeModel, Pattern, SimulationError, Tri};

const CELLS: &str = include_str!("fixtures/cells.lib");

/// The full-scan fixture, wired from primitive gates.
///
/// | Net | Function |
/// |---|---|
/// | `m` | `p q` |
/// | `n` | `q'` |
/// | `y` | `n + g`, the one primary output |
/// | `d` | `m XOR p`, what the one scan cell captures |
///
/// The scan cell drives `g`, so the combinational inputs are `p`, `q` and
/// `g`, and the observation points are `y` and then the data input `d`.
/// Neither `m` nor `n` feeds the other, and `m` feeds `d` through the
/// XOR.
fn primitive() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let p = input(&mut builder, "p");
    let q = input(&mut builder, "q");
    let g = builder.net("g");
    let m = gate(&mut builder, "m", GateKind::And, &[p, q]);
    let n = gate(&mut builder, "n", GateKind::Not, &[q]);
    let y = gate(&mut builder, "y", GateKind::Or, &[n, g]);
    let d = gate(&mut builder, "d", GateKind::Xor, &[m, p]);
    builder.add_primary_output(y);
    builder.add_scan_cell(g, d);
    build(builder)
}

/// The same circuit, every gate an instance of a library cell, so that
/// `m`, `n`, `y` and `d` are each driven by a cell output and the cells
/// expand into nets of their own.
fn mapped() -> Netlist {
    Library::parse(CELLS)
        .expect("the fixture is well-formed Liberty")
        .parse_verilog(
            r"
        module bridged(p, q, y);
        input p, q; output y; wire m, n, d, g;
        AND2 u1 (.A(p), .B(q), .Y(m));
        INV u2 (.A(q), .Y(n));
        OR2 u3 (.A(n), .B(g), .Y(y));
        XOR2 u4 (.A(m), .B(p), .Y(d));
        DFT_SCAN ff (.D(d), .Q(g));
        endmodule
    ",
        )
        .expect("the mapped fixture is a well-formed netlist")
}

/// Both spellings of the fixture, each under the name a failure names it
/// by in a report.
fn fixtures() -> [(&'static str, Netlist); 2] {
    [("primitive", primitive()), ("mapped", mapped())]
}

/// The two patterns every fixture test applies, as `(p, q, g)`:
///
/// | Pattern | `m` | `n` | `y` | `d` |
/// |---|---|---|---|---|
/// | 0: `1, 1, 0` | 1 | 0 | 0 | 0 |
/// | 1: `1, 0, X` | 0 | 1 | 1 | 1 |
fn patterns() -> Vec<Pattern> {
    vec![
        Pattern::new([Tri::One, Tri::One, Tri::Zero]),
        Pattern::new([Tri::One, Tri::Zero, Tri::Unknown]),
    ]
}

/// The tester's chain: the one scan cell, at position 0 of chain 0.
fn chains() -> ChainOrder {
    ChainOrder::new(vec![vec![ScanCellId(0)]])
}

/// The one primary output of a pattern.
fn at_output(pattern: usize) -> Failure {
    Failure {
        pattern,
        observation: Observation::Output { index: 0 },
    }
}

/// The one scan position of a pattern.
fn at_scan(pattern: usize) -> Failure {
    Failure {
        pattern,
        observation: Observation::Scan {
            chain: 0,
            position: 0,
        },
    }
}

/// A log of both patterns holding `failures`, whole unless `cut_after`
/// says where it stops.
fn log(failures: Vec<Failure>, cut_after: Option<usize>) -> FailureLog {
    FailureLog {
        applied: vec![0, 1],
        failures,
        cut_after,
    }
}

/// The ranked candidate for the short between `a` and `b` under `model`.
fn candidate_of(
    diagnosis: &BridgeDiagnosis<'_>,
    a: NetId,
    b: NetId,
    model: BridgeModel,
) -> Option<BridgeCandidate> {
    diagnosis
        .ranked()
        .iter()
        .copied()
        .find(|candidate| (candidate.a, candidate.b, candidate.model) == (a, b, model))
}

/// The three counts of `candidate`.
fn counts(candidate: &BridgeCandidate) -> (u64, u64, u64) {
    (candidate.matched, candidate.missed, candidate.extra)
}

/// Whether `candidate` explains every known failure and nothing else.
fn exact(candidate: &BridgeCandidate) -> bool {
    candidate.missed + candidate.extra == 0
}

/// Two buffered primary inputs, `a` and `b`, each its own primary output,
/// so that the four models of the one pair fail four different points.
fn forked() -> Netlist {
    let mut builder = NetlistBuilder::new();
    let p = input(&mut builder, "p");
    let q = input(&mut builder, "q");
    let a = gate(&mut builder, "a", GateKind::Buf, &[p]);
    let b = gate(&mut builder, "b", GateKind::Buf, &[q]);
    builder.add_primary_output(a);
    builder.add_primary_output(b);
    build(builder)
}

/// The four binary patterns of [`forked`], `(p, q)` from `00` to `11`.
fn four_patterns() -> Vec<Pattern> {
    [[0, 0], [0, 1], [1, 0], [1, 1]]
        .iter()
        .map(|values| {
            Pattern::new(
                values
                    .iter()
                    .map(|&value| if value == 1 { Tri::One } else { Tri::Zero })
                    .collect::<Vec<_>>(),
            )
        })
        .collect()
}

#[test]
fn each_model_is_the_one_exact_candidate_for_the_log_of_its_own_failures() {
    // `a` is `p` and `b` is `q`, each observed. The patterns where the two
    // differ are `01` (pattern 1) and `10` (pattern 2), and there each
    // model resolves both stems to a value of its own: `p q` is 0, `p + q`
    // is 1, A holds `p` and B holds `q`. So the short shows at the stem
    // whose good value the resolved one differs from:
    //
    // | Model | On `01` | On `10` |
    // |---|---|---|
    // | wired-AND | `b` falls to 0 | `a` falls to 0 |
    // | wired-OR | `a` rises to 1 | `b` rises to 1 |
    // | A dominant | `b` takes `a`, 0 | `b` takes `a`, 1 |
    // | B dominant | `a` takes `b`, 1 | `a` takes `b`, 0 |
    let netlist = forked();
    let (a, b) = (net(&netlist, "a"), net(&netlist, "b"));
    let patterns = four_patterns();
    let mut diagnoser =
        BridgeDiagnoser::new(&netlist, &[(a, b)], &patterns, &ChainOrder::none()).unwrap();
    assert_eq!((diagnoser.trials(), diagnoser.skipped_feedback()), (4, 0));

    let signatures = [
        (
            BridgeModel::WiredAnd,
            [at_output_of(1, 1), at_output_of(2, 0)],
        ),
        (
            BridgeModel::WiredOr,
            [at_output_of(1, 0), at_output_of(2, 1)],
        ),
        (
            BridgeModel::ADominant,
            [at_output_of(1, 1), at_output_of(2, 1)],
        ),
        (
            BridgeModel::BDominant,
            [at_output_of(1, 0), at_output_of(2, 0)],
        ),
    ];
    for (model, failures) in signatures {
        let log = FailureLog {
            applied: vec![0, 1, 2, 3],
            failures: failures.to_vec(),
            cut_after: None,
        };
        let diagnosis = diagnoser.diagnose(&log, 8).unwrap();
        // Every other model shares one of the two failures at most, so it
        // misses the other: three candidates and one exact.
        assert_eq!(
            (diagnosis.candidates(), diagnosis.exact()),
            (3, 1),
            "{model:?}"
        );
        let best = diagnosis.ranked()[0];
        assert_eq!((best.a, best.b, best.model), (a, b, model));
        assert_eq!(counts(&best), (2, 0, 0), "{model:?}");
        for other in BridgeModel::ALL {
            if other != model {
                assert!(
                    candidate_of(&diagnosis, a, b, other)
                        .is_none_or(|candidate| !exact(&candidate)),
                    "{other:?} is exact for the failures of {model:?}"
                );
            }
        }
    }
}

/// A failure at primary output `index` of `pattern`.
fn at_output_of(pattern: usize, index: usize) -> Failure {
    Failure {
        pattern,
        observation: Observation::Output { index },
    }
}

#[test]
fn an_x_at_a_covered_point_is_a_miss_only_where_the_tester_logged_a_failure() {
    // The short between `m` and `n` under wired-AND resolves both to
    // `m n`, which is `p q q'`, a constant 0.
    //
    // On pattern 0 that leaves `n` as it is, at 0, and pulls `m` down from
    // 1, so `d = m XOR p` rises from 0 to 1: the scan position fails.
    // `y = n + g` does not change.
    //
    // On pattern 1 it leaves `m` at 0 and pulls `n` down from 1, so
    // `y = n + g` is `0 + X`, an X where the good circuit holds 1: the
    // short predicts no failure there, whatever the tester saw. `d` stays
    // at 1.
    for (name, netlist) in fixtures() {
        let (m, n) = (net(&netlist, "m"), net(&netlist, "n"));
        let patterns = patterns();
        let mut diagnoser =
            BridgeDiagnoser::new(&netlist, &[(m, n)], &patterns, &chains()).unwrap();
        assert_eq!((diagnoser.trials(), diagnoser.skipped_feedback()), (4, 0));

        // A pass at the X: the one predicted failure is the one logged.
        let diagnosis = diagnoser.diagnose(&log(vec![at_scan(0)], None), 8).unwrap();
        let candidate = candidate_of(&diagnosis, m, n, BridgeModel::WiredAnd).unwrap();
        assert_eq!(counts(&candidate), (1, 0, 0), "{name}");
        assert!(exact(&candidate), "{name}");
        assert_eq!(
            (diagnosis.applied(), diagnosis.failures()),
            (2, 1),
            "{name}"
        );
        assert!(!diagnosis.log_cut(), "{name}");
        // B dominant fails the same scan position on both patterns, so it
        // matches the failure and predicts one more nobody saw.
        let dominant = candidate_of(&diagnosis, m, n, BridgeModel::BDominant).unwrap();
        assert_eq!(counts(&dominant), (1, 0, 1), "{name}");
        assert_eq!(
            (diagnosis.candidates(), diagnosis.exact()),
            (2, 1),
            "{name}"
        );

        // The same trial against a log that failed at the X too: the
        // failure is one the short does not explain.
        let diagnosis = diagnoser
            .diagnose(&log(vec![at_scan(0), at_output(1)], None), 8)
            .unwrap();
        let candidate = candidate_of(&diagnosis, m, n, BridgeModel::WiredAnd).unwrap();
        assert_eq!(counts(&candidate), (1, 1, 0), "{name}");
        assert!(!exact(&candidate), "{name}");
        assert_eq!(
            (diagnosis.candidates(), diagnosis.exact()),
            (2, 0),
            "{name}"
        );
    }
}

#[test]
fn a_pair_whose_a_feeds_b_keeps_the_dominant_model_of_its_source_alone() {
    // `m` feeds `d` through the XOR, so resolving the two stems from both
    // drivers, or from `d`, would close a loop: the wired models and B
    // dominant are skipped. A dominant overwrites `d` with the good `m`,
    // which is 1 on pattern 0, where `d` is 0, and 0 on pattern 1, where
    // `d` is 1: the scan position fails on both.
    for (name, netlist) in fixtures() {
        let (m, d) = (net(&netlist, "m"), net(&netlist, "d"));
        let patterns = patterns();
        // The same unordered pair twice, in both orientations, is one pair.
        let mut diagnoser =
            BridgeDiagnoser::new(&netlist, &[(m, d), (d, m)], &patterns, &chains()).unwrap();
        assert_eq!((diagnoser.trials(), diagnoser.skipped_feedback()), (1, 3));

        let failures = vec![at_scan(0), at_scan(1)];
        let diagnosis = diagnoser.diagnose(&log(failures.clone(), None), 8).unwrap();
        assert_eq!(
            (diagnosis.candidates(), diagnosis.exact()),
            (1, 1),
            "{name}"
        );
        assert_eq!(diagnosis.skipped_feedback(), 3, "{name}");
        let candidate = diagnosis.ranked()[0];
        assert_eq!((candidate.a, candidate.b), (m, d), "{name}");
        assert_eq!(candidate.model, BridgeModel::ADominant, "{name}");
        assert_eq!(counts(&candidate), (2, 0, 0), "{name}");

        // The other orientation of the first occurrence makes `d` the A
        // endpoint, so the model left is the one that lets `m` drive: B
        // dominant, the same short under the other name.
        let mut reversed =
            BridgeDiagnoser::new(&netlist, &[(d, m), (m, d)], &patterns, &chains()).unwrap();
        assert_eq!((reversed.trials(), reversed.skipped_feedback()), (1, 3));
        let diagnosis = reversed.diagnose(&log(failures, None), 8).unwrap();
        let candidate = diagnosis.ranked()[0];
        assert_eq!((candidate.a, candidate.b), (d, m), "{name}");
        assert_eq!(candidate.model, BridgeModel::BDominant, "{name}");
        assert_eq!(counts(&candidate), (2, 0, 0), "{name}");
    }
}

#[test]
fn a_cut_log_ties_the_trials_that_differ_beyond_it_and_the_limit_bounds_the_ranking() {
    // The log stops at its one failure, the scan position of pattern 0,
    // so the primary output of pattern 0 is covered, as the point before
    // it, and nothing of pattern 1 is. Wired-AND and B dominant both fail
    // that position and differ only on pattern 1, so they tie for first
    // in trial order. Wired-OR and A dominant fail the primary output of
    // pattern 0, which passed, and match nothing.
    for (name, netlist) in fixtures() {
        let (m, n) = (net(&netlist, "m"), net(&netlist, "n"));
        let patterns = patterns();
        let mut diagnoser =
            BridgeDiagnoser::new(&netlist, &[(m, n)], &patterns, &chains()).unwrap();
        let cut = log(vec![at_scan(0)], Some(1));

        let whole = diagnoser.diagnose(&cut, 8).unwrap();
        assert!(whole.log_cut(), "{name}");
        assert_eq!((whole.candidates(), whole.exact()), (2, 2), "{name}");
        assert_eq!(whole.candidates_cut(), 0, "{name}");
        let models: Vec<BridgeModel> = whole
            .ranked()
            .iter()
            .map(|candidate| candidate.model)
            .collect();
        assert_eq!(
            models,
            [BridgeModel::WiredAnd, BridgeModel::BDominant],
            "{name}"
        );
        for candidate in whole.ranked() {
            assert_eq!(counts(candidate), (1, 0, 0), "{name}");
        }

        // The limit cuts the ranking and nothing else.
        let limited = diagnoser.diagnose(&cut, 1).unwrap();
        assert_eq!(
            (limited.candidates(), limited.exact()),
            (whole.candidates(), whole.exact()),
            "{name}"
        );
        assert_eq!(limited.ranked().len(), 1, "{name}");
        assert_eq!(
            limited.candidates_cut(),
            limited.candidates() - limited.ranked().len(),
            "{name}"
        );
        assert_eq!(limited.ranked()[0], whole.ranked()[0], "{name}");
        assert_eq!(limited.json().matches("\"matched\":").count(), 1, "{name}");

        // The same log twice gives the same bytes.
        assert_eq!(diagnoser.diagnose(&cut, 8).unwrap().json(), whole.json());
    }
}

#[test]
fn a_bad_pair_a_bad_pattern_or_an_unordered_log_is_a_typed_error() {
    for (name, netlist) in fixtures() {
        let (m, n) = (net(&netlist, "m"), net(&netlist, "n"));
        let patterns = patterns();
        let beyond = NetId(netlist.num_nets() as u32);
        for (pairs, expected) in [
            (
                vec![(m, n), (m, m)],
                SimulationError::InvalidBridgePair {
                    pair: 1,
                    a: m,
                    b: m,
                },
            ),
            (
                vec![(m, beyond)],
                SimulationError::InvalidBridgePair {
                    pair: 0,
                    a: m,
                    b: beyond,
                },
            ),
        ] {
            assert_eq!(
                BridgeDiagnoser::new(&netlist, &pairs, &patterns, &chains()).err(),
                Some(SetupError::Bridge(expected)),
                "{name}"
            );
        }

        // The patterns and the chain order are checked as the other
        // diagnosers check them, before the pairs.
        let short = [Pattern::new([Tri::Zero])];
        assert_eq!(
            BridgeDiagnoser::new(&netlist, &[(m, n)], &short, &chains()).err(),
            Some(SetupError::Pattern(SimulationError::PatternLength {
                pattern: 0,
                expected: 3,
                found: 1,
            })),
            "{name}"
        );
        let absent = ChainOrder::new(vec![vec![ScanCellId(7)]]);
        assert_eq!(
            BridgeDiagnoser::new(&netlist, &[(m, n)], &patterns, &absent).err(),
            Some(SetupError::UnknownCell {
                chain: 0,
                position: 0,
                cell: ScanCellId(7),
            }),
            "{name}"
        );

        // Within one pattern the primary output comes before the scan
        // position, and a failure is listed once.
        let mut diagnoser =
            BridgeDiagnoser::new(&netlist, &[(m, n)], &patterns, &chains()).unwrap();
        for failures in [
            vec![at_scan(0), at_output(0)],
            vec![at_scan(0), at_scan(0)],
            vec![at_output(1), at_output(0)],
        ] {
            assert_eq!(
                diagnoser.diagnose(&log(failures, None), 8).err(),
                Some(LogError::UnorderedFailure { failure: 1 }),
                "{name}"
            );
        }
    }
}

#[test]
fn a_net_inside_a_library_cell_expansion_is_no_endpoint() {
    let netlist = mapped();
    let m = net(&netlist, "m");
    let internal = netlist
        .nets()
        .find(|&net| netlist.is_internal_net(net))
        .expect("a cell expansion holds a net of its own");
    assert_eq!(
        BridgeDiagnoser::new(&netlist, &[(m, internal)], &patterns(), &chains()).err(),
        Some(SetupError::Bridge(SimulationError::InvalidBridgePair {
            pair: 0,
            a: m,
            b: internal,
        }))
    );
}

#[test]
fn the_json_has_a_fixed_shape() {
    // The log of the wired-AND signature of [`forked`]: A dominant shares
    // its failure on `01` and B dominant the one on `10`, so each matches
    // one, misses one and predicts one nobody saw. Wired-OR matches
    // nothing. The limit keeps the two best of the three candidates.
    let netlist = forked();
    let (a, b) = (net(&netlist, "a"), net(&netlist, "b"));
    let patterns = four_patterns();
    let mut diagnoser =
        BridgeDiagnoser::new(&netlist, &[(a, b)], &patterns, &ChainOrder::none()).unwrap();
    let log = FailureLog {
        applied: vec![0, 1, 2, 3],
        failures: vec![at_output_of(1, 1), at_output_of(2, 0)],
        cut_after: None,
    };
    let diagnosis = diagnoser.diagnose(&log, 2).unwrap();
    assert_eq!(
        diagnosis.json(),
        concat!(
            "{\n",
            "  \"schema\": \"dft-atpg/diagnosis/bridge/1\",\n",
            "  \"fault_model\": \"bridge\",\n",
            "  \"applied\": 4,\n",
            "  \"failures\": 2,\n",
            "  \"log_cut\": false,\n",
            "  \"skipped_feedback\": 0,\n",
            "  \"candidates\": 3,\n",
            "  \"exact_candidates\": 1,\n",
            "  \"candidates_cut\": 1,\n",
            "  \"ranked\": [\n",
            "    {\n",
            "      \"matched\": 2,\n",
            "      \"missed\": 0,\n",
            "      \"extra\": 0,\n",
            "      \"model\": \"wired-and\",\n",
            "      \"a\": {\"net\": \"a\"},\n",
            "      \"b\": {\"net\": \"b\"}\n",
            "    },\n",
            "    {\n",
            "      \"matched\": 1,\n",
            "      \"missed\": 1,\n",
            "      \"extra\": 1,\n",
            "      \"model\": \"a-dominant\",\n",
            "      \"a\": {\"net\": \"a\"},\n",
            "      \"b\": {\"net\": \"b\"}\n",
            "    }\n",
            "  ]\n",
            "}\n",
        )
    );
    assert_eq!(
        diagnoser.diagnose(&log, 2).unwrap().json(),
        diagnosis.json()
    );
    assert_eq!(diagnoser.diagnose(&log, 0).unwrap().candidates_cut(), 3);
}

#[test]
fn the_json_of_a_mapped_netlist_names_the_driving_cell_pins() {
    let netlist = mapped();
    let (m, n) = (net(&netlist, "m"), net(&netlist, "n"));
    let patterns = patterns();
    let mut diagnoser = BridgeDiagnoser::new(&netlist, &[(m, n)], &patterns, &chains()).unwrap();
    let json = diagnoser
        .diagnose(&log(vec![at_scan(0)], None), 8)
        .unwrap()
        .json();
    assert!(
        json.contains("\"schema\": \"dft-atpg/diagnosis/bridge/2\","),
        "{json}"
    );
    assert!(
        json.contains("\"a\": {\"net\": \"m\", \"driver\": \"u1/Y\"},\n"),
        "{json}"
    );
    assert!(
        json.contains("\"b\": {\"net\": \"n\", \"driver\": \"u2/Y\"}\n"),
        "{json}"
    );
}

#[test]
fn a_net_name_is_escaped_in_the_json() {
    let mut builder = NetlistBuilder::new();
    let p = input(&mut builder, "p");
    let q = input(&mut builder, "q");
    let a = gate(&mut builder, "a\"b\\c", GateKind::Buf, &[p]);
    let b = gate(&mut builder, "b", GateKind::Buf, &[q]);
    builder.add_primary_output(a);
    builder.add_primary_output(b);
    let netlist = build(builder);
    let patterns = four_patterns();
    let mut diagnoser =
        BridgeDiagnoser::new(&netlist, &[(a, b)], &patterns, &ChainOrder::none()).unwrap();
    let json = diagnoser
        .diagnose(
            &FailureLog {
                applied: vec![0, 1, 2, 3],
                failures: vec![at_output_of(1, 1), at_output_of(2, 0)],
                cut_after: None,
            },
            1,
        )
        .unwrap()
        .json();
    assert!(
        json.contains("\"a\": {\"net\": \"a\\\"b\\\\c\"},"),
        "{json}"
    );
}

#[test]
fn no_pair_and_no_failure_leave_the_report_empty() {
    let netlist = primitive();
    let patterns = patterns();
    let mut diagnoser = BridgeDiagnoser::new(&netlist, &[], &patterns, &chains()).unwrap();
    assert_eq!((diagnoser.trials(), diagnoser.skipped_feedback()), (0, 0));
    let diagnosis = diagnoser.diagnose(&log(Vec::new(), None), 8).unwrap();
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (0, 0));
    assert!(diagnosis.json().contains("\"ranked\": []"));

    // A pair with nothing to explain is no candidate either.
    let (m, n) = (net(&netlist, "m"), net(&netlist, "n"));
    let mut diagnoser = BridgeDiagnoser::new(&netlist, &[(m, n)], &patterns, &chains()).unwrap();
    let diagnosis = diagnoser.diagnose(&log(Vec::new(), None), 8).unwrap();
    assert_eq!((diagnosis.candidates(), diagnosis.exact()), (0, 0));
    assert_eq!(diagnosis.ranked(), []);
}
