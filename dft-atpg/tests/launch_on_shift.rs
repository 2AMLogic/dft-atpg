//! Launch-on-shift transition fault simulation against an independent
//! brute-force evaluator.
//!
//! The oracle is `common/shift.rs`, over the two-frame evaluator of
//! `common/two_frame.rs`: it clocks each scan chain as a shift register,
//! one bit per edge, records the state one edge before the load is
//! complete and the state after it, and evaluates those two frames without
//! calling anything from `dft_atpg::sim`. Only the order of each chain is
//! read from the chain map. The circuits are wired by hand from the
//! equations in their doc comments, and the patterns the controls assert
//! as literals are worked out in the comments beside them.

#[path = "common/shift.rs"]
mod shift;

use dft_atpg::fault::{transition_faults, FaultSite, TransitionFault};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{
    LaunchOnShiftBatchReport, LaunchOnShiftError, LaunchOnShiftSimulator, LaunchScheme, Pattern,
    ShiftPattern, SimulationError, TransitionDetection, TransitionSimulator, Tri,
};
use shift::two_frame::{self, observations, values};
use shift::{
    bits, build, chains, counter, detects, hold, input, shift_pattern, shifted, sieve, stitch, tri,
    weave,
};

/// A test written as `0`, `1` and `X`: one character per combinational
/// input, then, if given, one per chain for the pushed-out bits.
fn test(loaded: &str, pushed: &str) -> ShiftPattern {
    let parse = |text: &str| -> Vec<Tri> {
        text.chars()
            .map(|character| match character {
                '0' => Tri::Zero,
                '1' => Tri::One,
                'X' => Tri::Unknown,
                other => panic!("`{other}` is not a pattern value"),
            })
            .collect()
    };
    shift_pattern(&parse(loaded), &parse(pushed))
}

/// The lanes of one fault of one test, on a simulator that holds only it.
fn detected_alone(
    design: &Design,
    stitched: &Stitched,
    fault: TransitionFault,
    test: ShiftPattern,
) -> bool {
    let mut simulator = LaunchOnShiftSimulator::with_faults(design, stitched, [fault]).unwrap();
    simulator.simulate(&[test]).unwrap();
    simulator.detected(fault)
}

fn designs() -> [(Design, Vec<usize>); 3] {
    // Three flip-flops in 2 chains, four in 3 and five in 2 or 3 give
    // chains of unequal length.
    [
        (sieve(), vec![1, 2]),
        (counter(), vec![1, 3]),
        (weave(), vec![1, 2, 3]),
    ]
}

#[test]
fn every_fully_specified_verdict_equals_the_shift_register_oracle() {
    for (design, counts) in designs() {
        let netlist = design.netlist();
        let faults: Vec<TransitionFault> = transition_faults(netlist).collect();
        let inputs = netlist.combinational_inputs().len();
        for count in counts {
            let stitched = stitch(&design, count);
            let order = chains(&design, &stitched);
            let mut tests = Vec::new();
            let mut frames = Vec::new();
            for word in 0..1usize << (inputs + count) {
                let loaded = bits(word, inputs);
                let pushed = bits(word >> inputs, count);
                frames.push(shifted(netlist, &order, &loaded, &pushed));
                tests.push(shift_pattern(
                    &loaded.iter().map(|&b| tri(b)).collect::<Vec<_>>(),
                    &pushed.iter().map(|&b| tri(b)).collect::<Vec<_>>(),
                ));
            }
            // One call per batch of 64 on a fresh simulator, so that no
            // fault has left the worklist before the batch.
            let mut hits = 0;
            for (tests, frames) in tests.chunks(64).zip(frames.chunks(64)) {
                let mut simulator = LaunchOnShiftSimulator::new(&design, &stitched).unwrap();
                let report = simulator.simulate(tests).unwrap().remove(0);
                assert_eq!(report.scheme(), LaunchScheme::OnShift);
                assert_eq!(report.detections.len(), faults.len());
                for (lane, (first, second)) in frames.iter().enumerate() {
                    for (cell, word) in report.launch_state.iter().enumerate() {
                        let expected = first[netlist.primary_inputs().len() + cell];
                        assert_eq!(word.lane(lane), tri(expected));
                    }
                    let good = observations(netlist, &values(netlist, second, None), None);
                    for (word, value) in report.good_outputs.iter().zip(good) {
                        assert_eq!(word.lane(lane), tri(value));
                    }
                    for (found, &fault) in report.detections.iter().zip(&faults) {
                        assert_eq!(found.fault, fault);
                        let expected = detects(netlist, first, second, fault);
                        assert_eq!(
                            found.lanes >> lane & 1 == 1,
                            expected,
                            "{} in {count} chains, {fault:?}, lane {lane}",
                            design.module()
                        );
                        hits += usize::from(expected);
                    }
                }
            }
            assert!(hits > 0);
        }
    }
}

/// `y = qa en`, slow to rise. Under launch on capture both flip-flops hold,
/// so frame 2 equals frame 1 and `y` cannot change. Under launch on shift
/// the chain is `first` then `second`: loading `qa` = 1, `qb` = 0 with
/// `en` = 1 leaves frame 1 with `qa` = 0, the bit now in `second`. So `y`
/// is 0, then 1, and it is observed. The inputs are `clk`, `en`, `qa`, `qb`.
#[test]
fn launch_on_shift_detects_a_fault_no_launch_on_capture_pattern_does() {
    let design = hold(("first", "second"));
    let netlist = design.netlist();
    let stitched = stitch(&design, 1);
    let fault = FaultSite::Stem(netlist.net_id("y").unwrap()).slow_to_rise();

    assert!(detected_alone(&design, &stitched, fault, test("0110", "")));

    // Every three-valued launch-on-capture pattern.
    let every: Vec<Pattern> = (0..81)
        .map(|index| {
            Pattern::new(
                (0..4)
                    .map(|digit| Tri::ALL[index / 3usize.pow(digit) % 3])
                    .collect::<Vec<_>>(),
            )
        })
        .collect();
    let mut capture = TransitionSimulator::with_faults(netlist, [fault]);
    capture.simulate(&every).unwrap();
    assert_eq!(capture.undetected(), [fault]);
    // And by the two-frame oracle, on every binary pattern.
    for word in 0..16 {
        let frames = two_frame::frames(netlist, &bits(word, 4));
        assert!(!two_frame::detects(netlist, &frames, fault));
    }
}

/// The same circuit and test with the chain reversed. Chains are ordered
/// by name, so the names are exchanged: `qb` is now first and `qa` last.
/// Frame 1 then takes `qa` from the pushed-out bit. With that bit 1, `y` is
/// already 1 in frame 1 and nothing rises.
#[test]
fn reversing_the_chain_order_changes_a_verdict() {
    let verdict = |names| {
        let design = hold(names);
        let fault = FaultSite::Stem(design.netlist().net_id("y").unwrap()).slow_to_rise();
        detected_alone(&design, &stitch(&design, 1), fault, test("0110", "1"))
    };
    assert!(verdict(("first", "second")));
    assert!(!verdict(("second", "first")));
}

/// `z = qb` is last in the chain, so its frame-1 value is the pushed-out
/// bit. Loading `qb` = 1 raises it only if that bit was 0.
#[test]
fn an_unknown_pushed_out_bit_launches_nothing() {
    let design = hold(("first", "second"));
    let stitched = stitch(&design, 1);
    let fault = FaultSite::Stem(design.netlist().net_id("z").unwrap()).slow_to_rise();

    for unknown in ["", "X"] {
        assert!(!detected_alone(
            &design,
            &stitched,
            fault,
            test("0001", unknown)
        ));
    }
    assert!(detected_alone(&design, &stitched, fault, test("0001", "0")));
    assert!(!detected_alone(
        &design,
        &stitched,
        fault,
        test("0001", "1")
    ));
}

#[test]
fn a_detection_with_unknowns_holds_under_every_completion() {
    let design = sieve();
    let netlist = design.netlist();
    let inputs = netlist.combinational_inputs().len();
    for count in [1, 2] {
        let stitched = stitch(&design, count);
        let order = chains(&design, &stitched);
        let width = inputs + count;
        let mut detected_with_unknowns = 0;
        for index in 0..3usize.pow(width as u32) {
            let digits: Vec<Tri> = (0..width)
                .map(|digit| Tri::ALL[index / 3usize.pow(digit as u32) % 3])
                .collect();
            let unknown: Vec<usize> = (0..width).filter(|&i| digits[i] == Tri::Unknown).collect();
            let mut simulator = LaunchOnShiftSimulator::new(&design, &stitched).unwrap();
            simulator
                .simulate(&[shift_pattern(&digits[..inputs], &digits[inputs..])])
                .unwrap();
            for choice in 0..1usize << unknown.len() {
                let mut full: Vec<bool> = digits.iter().map(|&d| d == Tri::One).collect();
                for (bit, &position) in unknown.iter().enumerate() {
                    full[position] = choice >> bit & 1 == 1;
                }
                let (first, second) = shifted(netlist, &order, &full[..inputs], &full[inputs..]);
                for found in simulator.detections() {
                    assert!(detects(netlist, &first, &second, found.fault));
                }
            }
            if !unknown.is_empty() {
                detected_with_unknowns += simulator.detections().len();
            }
        }
        assert!(detected_with_unknowns > 0);
    }
}

#[test]
fn verdicts_do_not_depend_on_the_batches() {
    let design = weave();
    let stitched = stitch(&design, 2);
    let inputs = design.netlist().combinational_inputs().len();
    // 200 tests, with X bits in both the patterns and the pushed-out bits.
    let tests: Vec<ShiftPattern> = (0..200usize)
        .map(|index| {
            let digits: Vec<Tri> = (0..inputs + 2)
                .map(|bit| Tri::ALL[(((index + 1) * 2_654_435_761) >> (bit + 7)) % 3])
                .collect();
            shift_pattern(&digits[..inputs], &digits[inputs..])
        })
        .collect();
    let run = |chunk: usize| {
        let mut simulator = LaunchOnShiftSimulator::new(&design, &stitched).unwrap();
        let reports: Vec<LaunchOnShiftBatchReport> = tests
            .chunks(chunk)
            .flat_map(|part| simulator.simulate(part).unwrap())
            .collect();
        let mut next = 0;
        for report in &reports {
            assert_eq!(report.first_pattern, next);
            next += report.patterns;
        }
        assert_eq!(simulator.patterns_simulated(), 200);
        let detections: Vec<TransitionDetection> = simulator.detections().to_vec();
        (detections, simulator.undetected().to_vec())
    };
    let whole = run(200);
    assert!(whole.0.iter().any(|found| found.pattern >= 64));
    for chunk in [1, 7, 64, 65] {
        assert_eq!(run(chunk), whole, "{chunk} tests per call");
    }
}

#[test]
fn a_chain_map_of_another_design_is_a_typed_error() {
    let small = hold(("first", "second"));
    let large = sieve();
    let refused = |design: &Design, stitched: &Stitched| {
        LaunchOnShiftSimulator::new(design, stitched)
            .err()
            .expect("the chain map does not fit")
    };
    // The chains hold `alpha`, `mid` and `zeta`; `alpha` comes first.
    assert_eq!(
        refused(&small, &stitch(&large, 1)),
        LaunchOnShiftError::NotInDesign {
            flip_flop: "alpha".into()
        }
    );
    // Chains that cover only one of the two flip-flops.
    let mut builder = DesignBuilder::new("one");
    let clk = input(&mut builder, "clk");
    let q = builder.net("q");
    builder.add_flip_flop("second", q, q, Clock::rising(clk), Reset::None);
    builder.add_primary_output(q);
    assert_eq!(
        refused(&small, &stitch(&build(builder), 1)),
        LaunchOnShiftError::NotInChain {
            flip_flop: "first".into()
        }
    );
    // Of two flip-flops of one name, only one can be in a chain.
    let mut builder = DesignBuilder::new("one");
    let clk = input(&mut builder, "clk");
    let q = builder.net("q");
    builder.add_flip_flop("first", q, q, Clock::rising(clk), Reset::None);
    builder.add_primary_output(q);
    assert_eq!(
        refused(&hold(("first", "first")), &stitch(&build(builder), 1)),
        LaunchOnShiftError::NotInChain {
            flip_flop: "first".into()
        }
    );
}

#[test]
fn a_flip_flop_with_a_reset_is_refused() {
    let mut builder = DesignBuilder::new("reset");
    let clk = input(&mut builder, "clk");
    let rst = input(&mut builder, "rst");
    let q = builder.net("q");
    let reset = Reset::Synchronous {
        net: rst,
        value: false,
    };
    builder.add_flip_flop("flag", q, q, Clock::rising(clk), reset);
    builder.add_primary_output(q);
    let design = build(builder);
    assert_eq!(
        LaunchOnShiftSimulator::new(&design, &stitch(&design, 1)).err(),
        Some(LaunchOnShiftError::Reset {
            flip_flop: "flag".into()
        })
    );
}

#[test]
fn a_wrong_count_of_values_simulates_nothing() {
    let design = hold(("first", "second"));
    let mut simulator = LaunchOnShiftSimulator::new(&design, &stitch(&design, 1)).unwrap();
    let good = test("0110", "");
    assert_eq!(
        simulator.simulate(&[good.clone(), test("0110", "00")]),
        Err(SimulationError::PushedOutLength {
            pattern: 1,
            expected: 1,
            found: 2
        })
    );
    assert_eq!(
        simulator.simulate(&[good, test("011", "")]),
        Err(SimulationError::PatternLength {
            pattern: 1,
            expected: 4,
            found: 3
        })
    );
    assert_eq!(simulator.patterns_simulated(), 0);
    assert!(simulator.detections().is_empty());
}
