//! Replays the patterns of the ATPG flow on fault-injected copies of a
//! stitched design, with Icarus Verilog as the judge of every detection
//! the flow claims.
//!
//! Provenance: original construction. [`sieve`] is wired by hand for this
//! test from the equations in its doc comment. The values asserted as
//! literals (the scan test of one pattern, the lines a fault replaces, the
//! faults that must be detected and the one that has no test) are worked by
//! hand in the comments beside them.
//! Oracle: Icarus Verilog 12.0, run as an external black-box binary, with
//! `iverilog -o replay.vvp design.v bench.v` and `vvp -N replay.vvp`. The
//! replay exits 0 where the bench finished and 1 where it stopped on a
//! mismatch. What Icarus writes is read back and deleted; none of it is
//! committed.
//!
//! # What is checked
//!
//! [`Flow`] generates patterns for the netlist of the design before scan,
//! and the same bench, written by [`Testbench`], is replayed on the good
//! stitched design and on one faulted copy of it for every sampled fault
//! the flow claims to detect. The good design must pass. Every copy must
//! stop the bench on a response mismatch. A copy that does not compile, a
//! binary that cannot be launched and a run that outlives [`BUDGET`] each
//! fail the test.
//!
//! # Which netlist the patterns come from
//!
//! The netlist before scan, [`Design::netlist`]. Scan insertion puts a
//! multiplexer in front of every flip-flop that passes its data input
//! while `scan_en` is 0, which is how the bench captures, so for a design
//! whose flip-flops have no reset that netlist is the capture function of
//! the stitched design. The stitched netlist has `scan_en` and `scan_in`
//! as ordinary inputs, and a pattern generated there may set them to
//! values the bench never applies. [`scan_tests`] refuses a design with a
//! reset, which the netlist before scan does not hold.
//!
//! # From a pattern to a scan test
//!
//! A pattern holds one bit per combinational input: the primary inputs,
//! then the flip-flop outputs by [`ScanCellId`]. [`scan_tests`] gives the
//! bench the primary inputs but the clock, which nothing reads and the
//! bench drives itself, and puts every flip-flop bit at the chain position
//! of the flip-flop of the same name. The stitcher orders the flip-flops
//! by name, so its cell identities are not those of the design. The
//! expected responses are the good values of a [`FaultSimulator`] on the
//! same pattern.
//!
//! # The sample and its mapping
//!
//! The sample is every fault of the netlist before scan: both polarities
//! of every net as a stem and of every sink pin. A sampled fault is
//! claimed detected when the flow reports its representative
//! [`Status::Detected`]. The copy injects the fault itself, at its own
//! site, so a claim made through a representative is checked as well.
//! What scan insertion adds (`scan_en`, `scan_in` and the scan operand of
//! every multiplexer) is no part of that netlist, so no fault there is
//! sampled.
//!
//! [`Stitched::verilog`] writes one `assign` per gate and every net keeps
//! its name, so a fault is a change to the lines that read or drive its
//! site ([`injection`]):
//!
//! | Site | The copy |
//! |---|---|
//! | the stem of a gate output | drives the net with the constant |
//! | the stem of a primary input or of a flip-flop output | reads the constant at every pin of the net |
//! | an input pin of a gate | reads the constant at that operand |
//! | the data input of a flip-flop | reads the constant at the data operand of its scan multiplexer |
//! | a primary output pin, the only read of a gate output | drives the net with the constant |
//!
//! The stem of a flip-flop output is forced where the capture logic reads
//! it. The read the next scan multiplexer makes and the `scan_out` port
//! are not pins of the netlist the patterns come from, and they stay as
//! they are, so the load and the unload are the ones the pattern assumes.
//! A site outside the table stops the test rather than being skipped.
//! Every line replaced is first rebuilt from the stitched netlist and
//! found exactly once in the good Verilog.
//!
//! # When it runs
//!
//! Whenever `iverilog` and `vvp` are both on `PATH`. With
//! `DFT_ATPG_REQUIRE_ORACLES` set, either missing binary fails the test.
//! Otherwise the tests that need it pass without a replay, after one line
//! on standard error that says which binary is missing. That line and the
//! counts of the run are written past the capture of the test harness, so
//! the output of `cargo test` shows whether the oracle ran.

use std::time::{Duration, Instant};

use dft_atpg::atpg::{Flow, Status, TestSet};
use dft_atpg::export::{Capture, Expect, Load, Pattern as ScanTest, Testbench};
use dft_atpg::fault::{Driver, FaultSite, GateKind, NetId, Netlist, ScanCellId, StuckAtFault};
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched};
use dft_atpg::sim::{FaultSimulator, Pattern, Tri};

#[path = "common/icarus.rs"]
mod icarus;

use icarus::*;

/// The number of chains [`sieve`] is stitched into: three flip-flops in
/// two chains, so the chains are of unequal length.
const CHAINS: usize = 2;

fn input(builder: &mut DesignBuilder, name: &str) -> NetId {
    let net = builder.net(name);
    builder.add_primary_input(net);
    net
}

fn gate(builder: &mut DesignBuilder, name: &str, kind: GateKind, inputs: &[NetId]) -> NetId {
    let net = builder.net(name);
    builder.add_gate(kind, net, inputs);
    net
}

/// The design under test. Its primary inputs are `clk`, `a` and `b`, its
/// flip-flops `zeta`, `alpha` and `mid`, declared in that order, drive
/// `qz`, `qa` and `qm`, and none has a reset.
///
/// | Net | Function |
/// |---|---|
/// | `na` | `a'` |
/// | `t1`, `t2`, `t3` | `a qa`, `na qm`, `qa qm` |
/// | `sel` | `t1 + t2 + t3`, which is `qa` while `a` is 1 and `qm` while it is 0 |
/// | `x` | `sel XOR b` |
/// | `nm` | `(b + qz)'` |
/// | `dz` | `x` while `b` is 1 and `qz` while it is 0 |
/// | `y` | `(x qz)'` |
/// | `w` | `(qa XOR qz)'` |
///
/// `alpha` captures `x`, `mid` captures `nm` and `zeta` captures `dz`.
/// The primary outputs are `y` and `w`, each the only read of its net.
/// `t3` is the consensus of `t1` and `t2`: with `qa` and `qm` both 1 one
/// of the two is 1 whatever `a` is, so `sel` is the same function without
/// it.
fn sieve() -> Design {
    let mut builder = DesignBuilder::new("sieve");
    let clk = input(&mut builder, "clk");
    let a = input(&mut builder, "a");
    let b = input(&mut builder, "b");
    let qz = builder.net("qz");
    let qa = builder.net("qa");
    let qm = builder.net("qm");
    let na = gate(&mut builder, "na", GateKind::Not, &[a]);
    let t1 = gate(&mut builder, "t1", GateKind::And, &[a, qa]);
    let t2 = gate(&mut builder, "t2", GateKind::And, &[na, qm]);
    let t3 = gate(&mut builder, "t3", GateKind::And, &[qa, qm]);
    let sel = gate(&mut builder, "sel", GateKind::Or, &[t1, t2, t3]);
    let x = gate(&mut builder, "x", GateKind::Xor, &[sel, b]);
    let nm = gate(&mut builder, "nm", GateKind::Nor, &[b, qz]);
    let dz = gate(&mut builder, "dz", GateKind::Mux, &[qz, x, b]);
    let y = gate(&mut builder, "y", GateKind::Nand, &[x, qz]);
    let w = gate(&mut builder, "w", GateKind::Xnor, &[qa, qz]);
    builder.add_flip_flop("zeta", dz, qz, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("alpha", x, qa, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("mid", nm, qm, Clock::rising(clk), Reset::None);
    builder.add_primary_output(y);
    builder.add_primary_output(w);
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

fn stitch(design: &Design, chains: usize) -> Stitched {
    design
        .stitch(chains)
        .unwrap_or_else(|diagnostics| panic!("a valid design was rejected: {diagnostics:?}"))
}

fn net(design: &Design, name: &str) -> NetId {
    design
        .netlist()
        .net_id(name)
        .unwrap_or_else(|| panic!("no net called {name}"))
}

/// The flip-flop of `design` called `name`.
fn cell(design: &Design, name: &str) -> ScanCellId {
    design
        .netlist()
        .scan_cells()
        .find(|&cell| design.flip_flop(cell).name() == name)
        .unwrap_or_else(|| panic!("no flip-flop called {name}"))
}

/// The stem of the net called `name`.
fn stem(design: &Design, name: &str) -> FaultSite {
    FaultSite::Stem(net(design, name))
}

/// The input pin at `position` of the gate that drives the net `name`.
fn gate_input(design: &Design, name: &str, position: usize) -> FaultSite {
    let netlist = design.netlist();
    let Driver::Gate(gate) = netlist.driver(net(design, name)) else {
        panic!("no gate drives {name}");
    };
    FaultSite::Pin(netlist.gate(gate).input_pin(position))
}

/// The data input pin of the flip-flop called `name`.
fn data_input(design: &Design, name: &str) -> FaultSite {
    FaultSite::Pin(design.netlist().scan_cell(cell(design, name)).d)
}

/// The primary output pin that reads the net called `name`.
fn output_pin(design: &Design, name: &str) -> FaultSite {
    let netlist = design.netlist();
    let net = net(design, name);
    let pin = netlist
        .primary_outputs()
        .iter()
        .find(|&&pin| netlist.pin(pin).net == net)
        .unwrap_or_else(|| panic!("no primary output reads {name}"));
    FaultSite::Pin(*pin)
}

/// The sample: both polarities of every stem and of every pin of
/// `netlist`, stems first, in identity order, stuck at 0 before stuck at
/// 1. That is the uncollapsed universe of the fault model.
fn sample(netlist: &Netlist) -> Vec<StuckAtFault> {
    netlist
        .nets()
        .map(FaultSite::Stem)
        .chain(netlist.pins().map(FaultSite::Pin))
        .flat_map(|site| [site.stuck_at(false), site.stuck_at(true)])
        .collect()
}

/// Whether `test_set` claims to detect `fault`: whether the status of the
/// representative `fault` collapses to is [`Status::Detected`].
fn claims(test_set: &TestSet, fault: StuckAtFault) -> bool {
    let faults = test_set.faults();
    let representative = faults.mapping(fault).representative;
    let index = faults
        .representatives()
        .iter()
        .position(|&retained| retained == representative)
        .expect("a representative is one of the retained targets");
    test_set.statuses()[index] == Status::Detected
}

fn expect(value: Tri) -> Expect {
    match value {
        Tri::Zero => Expect::Zero,
        Tri::One => Expect::One,
        Tri::Unknown => panic!("a binary pattern left a response unknown"),
    }
}

/// Maps `patterns`, patterns of the netlist of `design`, to the scan
/// tests that replay them on `stitched`, the same design with scan.
///
/// # Panics
///
/// Panics if a flip-flop has a reset, if a gate or an observation reads
/// the clock, or if a pattern holds an X.
fn scan_tests(design: &Design, stitched: &Stitched, patterns: &[Pattern]) -> Vec<ScanTest> {
    let netlist = design.netlist();
    let clock = design.flip_flops()[0].clock().net;
    for flip_flop in design.flip_flops() {
        assert_eq!(
            (flip_flop.clock().net, flip_flop.reset()),
            (clock, Reset::None),
            "the netlist before scan is the capture function only of flip-flops \
             on one clock and without a reset, and {} is not one",
            flip_flop.name()
        );
    }
    assert!(
        netlist.fanout(clock).is_empty(),
        "the bench drives the clock itself, so no pattern bit can reach a read of it"
    );

    let position = |net: NetId| {
        netlist
            .combinational_inputs()
            .iter()
            .position(|&input| input == net)
            .expect("a pattern holds a bit for every primary input and flip-flop output")
    };
    let outputs = netlist.primary_outputs().len();
    // The flip-flop of the design behind each position of each chain.
    let chains: Vec<Vec<ScanCellId>> = stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| {
            chain
                .flip_flops()
                .iter()
                .map(|&scanned| cell(design, stitched.design().flip_flop(scanned).name()))
                .collect()
        })
        .collect();

    let mut simulator = FaultSimulator::new(netlist);
    let reports = simulator
        .simulate(patterns)
        .unwrap_or_else(|error| panic!("a pattern of the flow was rejected: {error}"));
    let mut tests = Vec::with_capacity(patterns.len());
    for report in &reports {
        for lane in 0..report.patterns {
            let number = report.first_pattern + lane;
            let bit = |net: NetId| match patterns[number].values()[position(net)] {
                Tri::Zero => false,
                Tri::One => true,
                Tri::Unknown => panic!("pattern {number} holds an X"),
            };
            let good = |observation: usize| expect(report.good_outputs[observation].lane(lane));
            tests.push(ScanTest {
                name: format!("atpg {number}"),
                capture: Capture::Single,
                load: chains
                    .iter()
                    .map(|chain| {
                        chain
                            .iter()
                            .map(|&cell| bit(netlist.scan_cell(cell).q))
                            .collect()
                    })
                    .collect(),
                pushed_out: Vec::new(),
                inputs: netlist
                    .primary_inputs()
                    .iter()
                    .filter(|&&net| net != clock)
                    .map(|&net| bit(net))
                    .collect(),
                outputs: (0..outputs).map(good).collect(),
                response: chains
                    .iter()
                    .map(|chain| {
                        chain
                            .iter()
                            .map(|&cell| good(outputs + cell.index()))
                            .collect()
                    })
                    .collect(),
            });
        }
    }
    tests
}

/// The bench that replays `patterns` on `stitched`, as Verilog.
fn bench(design: &Design, stitched: &Stitched, patterns: &[Pattern]) -> String {
    Testbench::new(stitched, scan_tests(design, stitched, patterns))
        .unwrap_or_else(|error| panic!("a scan test does not fit the design: {error}"))
        .verilog()
}

/// Returns the Verilog of `stitched` with `fault` injected, or `None`
/// when no pin reads the site, so that no copy differs from the good
/// design.
fn mutant(design: &Design, stitched: &Stitched, fault: StuckAtFault) -> Option<String> {
    let netlist = stitched.design().netlist();
    let forced = injection(design, stitched, fault);
    if forced.is_empty() {
        return None;
    }
    let mut text = stitched.verilog();
    for gate in netlist.gates() {
        let Some(forced) = forced.get(&gate.index()) else {
            continue;
        };
        let good = assignment(netlist, gate, &Forced::default());
        assert_eq!(
            text.matches(&good).count(),
            1,
            "the good design does not hold exactly one `{}`",
            good.trim()
        );
        text = text.replace(&good, &assignment(netlist, gate, forced));
    }
    Some(text)
}

/// The lines of `mutant` that differ from `good`, each after the line it
/// replaces.
fn edits(good: &str, mutant: &str) -> Vec<(String, String)> {
    assert_eq!(good.lines().count(), mutant.lines().count());
    good.lines()
        .zip(mutant.lines())
        .filter(|(before, after)| before != after)
        .map(|(before, after)| (before.trim().to_owned(), after.trim().to_owned()))
        .collect()
}

/// The faults [`sieve`] must be claimed and shown to detect, one of each
/// kind of site, each with a detecting vector worked by hand.
fn fixtures(design: &Design) -> Vec<StuckAtFault> {
    vec![
        // The stem of a gate output. `alpha` captures `x`, so any vector
        // with `x` at 1 shows it: `a = 1`, `qa = 1`, `b = 0`.
        stem(design, "x").stuck_at(false),
        // The stem of a primary input, read by `na` and `t1`. With
        // `a = 0`, `qa = 1`, `qm = 0`, `sel` is `qm = 0`; at 1 it is
        // `qa = 1`, and `x`, which `alpha` captures, follows it.
        stem(design, "a").stuck_at(true),
        // The stem of a flip-flop output, read by `t1`, `t3` and `w`.
        // With `qa = 1` and `qz = 1`, `w` is 1; at 0 it is 0.
        stem(design, "qa").stuck_at(false),
        // One branch of `qz`, at input 1 of `y`. With `x = 1` and
        // `qz = 0`, `y` is 1; with that read at 1 it is 0.
        gate_input(design, "y", 1).stuck_at(true),
        // The data input of a flip-flop. `nm` is 0 whenever `b` is 1, and
        // `mid` then captures 0; with the pin at 1 it captures 1.
        data_input(design, "mid").stuck_at(true),
        // A primary output pin. `w` is 1 whenever `qa` equals `qz`.
        output_pin(design, "w").stuck_at(false),
    ]
}

#[test]
fn the_flip_flops_are_chained_by_name_and_not_by_declaration() {
    let design = sieve();
    let stitched = stitch(&design, CHAINS);
    let declared: Vec<&str> = design
        .flip_flops()
        .iter()
        .map(|flip_flop| flip_flop.name())
        .collect();
    assert_eq!(declared, ["zeta", "alpha", "mid"]);
    let chains: Vec<Vec<&str>> = stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| {
            chain
                .flip_flops()
                .iter()
                .map(|&scanned| stitched.design().flip_flop(scanned).name())
                .collect()
        })
        .collect();
    assert_eq!(chains, [vec!["alpha", "mid"], vec!["zeta"]]);
    assert_eq!(stitched.chain_map().shift_cycles(), 2);
}

#[test]
fn a_pattern_becomes_a_scan_test_placed_by_flip_flop_name() {
    const O: Tri = Tri::Zero;
    const I: Tri = Tri::One;
    let design = sieve();
    let stitched = stitch(&design, CHAINS);
    // The inputs are clk, a, b, qz, qa, qm. With a = 1, b = 1, qz = 0,
    // qa = 0 and qm = 1: sel = qa = 0, x = sel XOR b = 1, nm = (b + qz)' =
    // 0, dz = x = 1 since b is 1, y = (x qz)' = 1 and w = (qa XOR qz)' =
    // 1. The clock bit is 1 here and takes no part.
    let pattern = Pattern::new([I, I, I, O, O, I]);
    assert_eq!(
        scan_tests(&design, &stitched, &[pattern]),
        [ScanTest {
            name: "atpg 0".to_owned(),
            capture: Capture::Single,
            // Chain 0 is alpha, mid and chain 1 is zeta: qa, qm and qz.
            load: vec![vec![false, true], vec![false]],
            pushed_out: Vec::new(),
            // a and b.
            inputs: vec![true, true],
            // y and w.
            outputs: vec![Expect::One, Expect::One],
            // alpha captures x, mid captures nm and zeta captures dz.
            response: vec![vec![Expect::One, Expect::Zero], vec![Expect::One]],
        }]
    );
}

#[test]
fn a_fault_is_injected_on_the_lines_that_read_or_drive_its_site() {
    let design = sieve();
    let stitched = stitch(&design, CHAINS);
    let good = stitched.verilog();
    let changed = |fault: StuckAtFault| {
        let mutant = mutant(&design, &stitched, fault)
            .unwrap_or_else(|| panic!("{} changes nothing", describe(&design, fault)));
        edits(&good, &mutant)
    };
    let pair = |before: &str, after: &str| (before.to_owned(), after.to_owned());

    assert_eq!(
        changed(stem(&design, "x").stuck_at(false)),
        [pair("assign x = sel ^ b;", "assign x = 1'b0;")]
    );
    assert_eq!(
        changed(gate_input(&design, "y", 1).stuck_at(true)),
        [pair("assign y = ~(x & qz);", "assign y = ~(x & 1'b1);")]
    );
    assert_eq!(
        changed(gate_input(&design, "dz", GateKind::MUX_SELECT).stuck_at(false)),
        [pair(
            "assign dz = b ? x : qz;",
            "assign dz = 1'b0 ? x : qz;"
        )]
    );
    // Both branches of a primary input, and nothing else.
    assert_eq!(
        changed(stem(&design, "a").stuck_at(true)),
        [
            pair("assign na = ~a;", "assign na = ~1'b1;"),
            pair("assign t1 = a & qa;", "assign t1 = 1'b1 & qa;"),
        ]
    );
    // Every read the capture logic makes of a flip-flop output. `mid`
    // follows `alpha` in chain 0, and the read its scan multiplexer makes
    // of `qa` stays.
    assert!(good.contains("  assign mid_sd = scan_en ? qa : nm;\n"));
    assert_eq!(
        changed(stem(&design, "qa").stuck_at(false)),
        [
            pair("assign t1 = a & qa;", "assign t1 = a & 1'b0;"),
            pair("assign t3 = qa & qm;", "assign t3 = 1'b0 & qm;"),
            pair("assign w = ~(qa ^ qz);", "assign w = ~(1'b0 ^ qz);"),
        ]
    );
    // The data input of a flip-flop is the data operand of its scan
    // multiplexer, and the other reads of `nm`, of which there are none
    // here, and of `x` below, stay.
    assert_eq!(
        changed(data_input(&design, "mid").stuck_at(true)),
        [pair(
            "assign mid_sd = scan_en ? qa : nm;",
            "assign mid_sd = scan_en ? qa : 1'b1;"
        )]
    );
    assert_eq!(
        changed(data_input(&design, "alpha").stuck_at(false)),
        [pair(
            "assign alpha_sd = scan_en ? scan_in[0] : x;",
            "assign alpha_sd = scan_en ? scan_in[0] : 1'b0;"
        )]
    );
    // A primary output pin that is the only read of its net.
    assert_eq!(
        changed(output_pin(&design, "w").stuck_at(false)),
        [pair("assign w = ~(qa ^ qz);", "assign w = 1'b0;")]
    );
    // Nothing reads the clock in the netlist the patterns come from.
    for stuck_at in [false, true] {
        assert_eq!(
            mutant(&design, &stitched, stem(&design, "clk").stuck_at(stuck_at)),
            None
        );
    }
}

#[test]
fn every_sampled_fault_can_be_injected_and_the_fixtures_are_claimed() {
    let design = sieve();
    let stitched = stitch(&design, CHAINS);
    let good = stitched.verilog();
    let test_set = Flow::new(design.netlist()).run();
    let sample = sample(design.netlist());
    // 16 nets (3 primary inputs, 3 flip-flop outputs, 10 gate outputs)
    // and 26 pins (21 gate inputs, 2 primary outputs, 3 data inputs).
    assert_eq!(sample.len(), 2 * (16 + 26));
    for &fault in &sample {
        match mutant(&design, &stitched, fault) {
            Some(mutant) => assert_ne!(mutant, good, "{}", describe(&design, fault)),
            // Only a fault nothing reads has no copy, and a pattern
            // cannot detect one.
            None => assert!(
                fault.site == stem(&design, "clk") && !claims(&test_set, fault),
                "{}",
                describe(&design, fault)
            ),
        }
    }
    for fault in fixtures(&design) {
        assert!(sample.contains(&fault), "{}", describe(&design, fault));
        assert!(
            claims(&test_set, fault),
            "the flow does not claim {}",
            describe(&design, fault)
        );
    }
    // The consensus term stuck at 0 has no test, so no run may claim it.
    assert!(!claims(&test_set, stem(&design, "t3").stuck_at(false)));
}

#[test]
fn icarus_rejects_every_sampled_mutant_the_flow_claims_to_detect() {
    let design = sieve();
    let stitched = stitch(&design, CHAINS);
    let test_set = Flow::new(design.netlist()).run();
    let bench = bench(&design, &stitched, test_set.patterns());
    let sample = sample(design.netlist());
    let claimed: Vec<StuckAtFault> = sample
        .iter()
        .copied()
        .filter(|&fault| claims(&test_set, fault))
        .collect();
    assert!(!claimed.is_empty(), "the flow claims no sampled fault");
    if !have_icarus() {
        return;
    }

    assert_eq!(
        oracle(&stitched.verilog(), &bench),
        Verdict::Passed,
        "the good design fails the bench of its own patterns"
    );
    let mut rejected = Vec::new();
    let mut survivors = Vec::new();
    for &fault in &claimed {
        let mutant = mutant(&design, &stitched, fault).unwrap_or_else(|| {
            panic!(
                "{} is claimed detected and nothing reads it",
                describe(&design, fault)
            )
        });
        match oracle(&mutant, &bench) {
            Verdict::Mismatch => rejected.push(fault),
            Verdict::Passed => survivors.push(describe(&design, fault)),
        }
    }
    announce(&format!(
        "icarus stuck-at oracle: {} faults sampled, {} claimed detected by {} patterns, \
         {} rejected by the oracle",
        sample.len(),
        claimed.len(),
        test_set.patterns().len(),
        rejected.len()
    ));
    assert!(
        survivors.is_empty(),
        "the bench passes on {} of the {} mutants the flow claims to detect: {survivors:#?}",
        survivors.len(),
        claimed.len()
    );
    for fault in fixtures(&design) {
        assert!(
            rejected.contains(&fault),
            "the oracle did not reject {}",
            describe(&design, fault)
        );
    }
}

#[test]
fn icarus_passes_a_mutant_that_has_no_test() {
    let design = sieve();
    let stitched = stitch(&design, CHAINS);
    let test_set = Flow::new(design.netlist()).run();
    let bench = bench(&design, &stitched, test_set.patterns());
    // `sel` is the same function with `t3` at 0, so this copy differs
    // from the good design in its text and in no response. A harness that
    // rejected every copy it was given would reject this one too.
    let fault = stem(&design, "t3").stuck_at(false);
    let mutant = mutant(&design, &stitched, fault).expect("a gate drives t3");
    assert_eq!(
        edits(&stitched.verilog(), &mutant),
        [(
            "assign t3 = qa & qm;".to_owned(),
            "assign t3 = 1'b0;".to_owned()
        )]
    );
    if !have_icarus() {
        return;
    }
    assert_eq!(oracle(&mutant, &bench), Verdict::Passed);
}

#[test]
fn a_verdict_needs_the_exit_status_and_the_report_to_agree() {
    let replay = |status: Option<i32>, output: &str| Replay {
        status,
        output: output.to_owned(),
    };
    let pass = "atpg 0: pass\npass: 1 pattern, 5 comparisons\n";
    let mismatch = "mismatch: pattern 0 (atpg 0): y expected 1'b1, got 0\n";
    assert_eq!(verdict(&replay(Some(0), pass)), Verdict::Passed);
    assert_eq!(verdict(&replay(Some(1), mismatch)), Verdict::Mismatch);
    for (status, output) in [
        // A stop with no mismatch reported, and a mismatch reported by a
        // run that did not stop.
        (Some(1), pass),
        (Some(0), mismatch),
        // A run that reported nothing.
        (Some(0), ""),
        (Some(1), ""),
        // Any other status, and a death by signal.
        (Some(2), mismatch),
        (None, mismatch),
    ] {
        let ended = std::panic::catch_unwind(|| verdict(&replay(status, output)));
        assert!(ended.is_err(), "{status:?} with {output:?} is a verdict");
    }
}

#[test]
fn a_binary_that_cannot_be_launched_is_an_error() {
    let missing = "dft-atpg-no-such-simulator";
    for simulator in [
        Simulator {
            compiler: missing,
            ..ICARUS
        },
        Simulator {
            runtime: missing,
            ..ICARUS
        },
    ] {
        // The runtime is only launched once the compiler has succeeded.
        if simulator.compiler != missing && !have_icarus() {
            continue;
        }
        let error = simulator
            .replay("module idle;\nendmodule\n", "module idle_tb;\nendmodule\n")
            .expect_err("a binary that does not exist was launched");
        assert!(
            matches!(&error, ReplayError::Launch { program, .. } if program == missing),
            "{error}"
        );
    }
}

#[test]
fn a_design_that_does_not_compile_is_an_error() {
    if !have_icarus() {
        return;
    }
    let design = sieve();
    let stitched = stitch(&design, CHAINS);
    let test_set = Flow::new(design.netlist()).run();
    let bench = bench(&design, &stitched, test_set.patterns());
    // An operand with no operator after it.
    let broken = stitched
        .verilog()
        .replace("  assign x = sel ^ b;\n", "  assign x = sel ^ ;\n");
    assert_ne!(broken, stitched.verilog());
    let error = ICARUS
        .replay(&broken, &bench)
        .expect_err("a design with a syntax error compiled");
    assert!(matches!(error, ReplayError::Compile { .. }), "{error}");
}

#[test]
fn a_replay_that_outlives_its_budget_is_killed_and_is_an_error() {
    if !have_icarus() {
        return;
    }
    // A clock that never stops, and nothing that finishes the run.
    let endless = "module endless_tb;\n  reg tick = 1'b0;\n  always #1 tick = ~tick;\nendmodule\n";
    // The compiler keeps its budget, so a slow host cannot make this a
    // timeout of the wrong process.
    let hasty = Simulator {
        run_budget: Duration::from_millis(300),
        ..ICARUS
    };
    let started = Instant::now();
    let error = hasty
        .replay("module idle;\nendmodule\n", endless)
        .expect_err("a run with no end ended");
    assert!(
        matches!(&error, ReplayError::Timeout { program, .. } if program == "vvp"),
        "{error}"
    );
    assert!(
        started.elapsed() < BUDGET,
        "the run was not stopped at its budget"
    );
}

/// Every copy a sampled fault of the netlist makes of `stitched`, the
/// good one first, each with what it is.
fn copies(design: &Design, stitched: &Stitched) -> Vec<(String, String)> {
    std::iter::once((stitched.verilog(), "the good design".to_owned()))
        .chain(sample(design.netlist()).into_iter().filter_map(|fault| {
            mutant(design, stitched, fault).map(|copy| (copy, describe(design, fault)))
        }))
        .collect()
}

#[test]
fn replay_sample_keeps_the_even_indices_in_order() {
    let copies = ["good", "a", "b", "c", "d"].map(|name| (String::new(), name.to_owned()));
    let expected = [&copies[0], &copies[2], &copies[4]];
    for (length, count) in [(0, 0), (1, 1), (4, 2), (5, 3)] {
        let sample = every_other(&copies[..length]);
        assert_eq!(sample.len(), count);
        assert!(sample.eq(expected[..count].iter().copied()));
    }
}

/// The parallel bench judges every pattern as the serial one does, one
/// pattern at a time, on the good design and on every second faulty copy,
/// keeping one shift cycle. The two chains hold two and one cells, so one
/// is the only count below `shift_cycles`; at three, above it, every
/// pattern is shifted in full, which the good design shows in Icarus.
#[test]
fn icarus_judges_every_pattern_alike_in_the_serial_and_the_parallel_bench() {
    let design = sieve();
    let stitched = stitch(&design, CHAINS);
    let test_set = Flow::new(design.netlist()).run();
    let tests = scan_tests(&design, &stitched, test_set.patterns());
    if !have_icarus() {
        return;
    }
    // The cells are set and read by their Q nets, which differ from the
    // names of the flip-flops zeta, alpha and mid: qa and qm are set
    // directly, and alpha, the first cell of its chain, is read directly
    // and named by its flip-flop.
    let verilog = Testbench::with_load(&stitched, tests.clone(), Load::Parallel { kept_shifts: 1 })
        .expect("the tests fit the design")
        .verilog();
    assert!(verilog.contains(" tb_dut.qm = 1'b"), "{verilog}");
    assert!(verilog.contains("if (tb_dut.qa !== "), "{verilog}");
    assert!(
        verilog.contains("scan cell `alpha' after the capture"),
        "{verilog}"
    );
    for flip_flop in ["zeta", "alpha", "mid"] {
        assert!(
            !verilog.contains(&format!("tb_dut.{flip_flop}")),
            "{verilog}"
        );
    }

    let copies = copies(&design, &stitched);
    for copy in every_other(&copies) {
        forms_agree(&copy.0, &stitched, &tests, 1)
            .unwrap_or_else(|disagreement| panic!("{}: {disagreement}", copy.1));
    }
    forms_agree(&copies[0].0, &stitched, &tests, CHAINS + 1).expect("the good design");
    announce(&format!(
        "icarus parallel-load bench: {} patterns judged alike by both forms on the good design \
         and every second faulty copy, {} copies, at 1 kept shift cycle, and once at {}",
        tests.len(),
        every_other(&copies).len(),
        CHAINS + 1
    ));
}

/// With every flip-flop in one chain of three cells, two kept shift
/// cycles lie between the least count and `shift_cycles`.
#[test]
fn icarus_judges_every_pattern_alike_with_two_of_three_shift_cycles_kept() {
    let design = sieve();
    let stitched = stitch(&design, 1);
    assert_eq!(stitched.chain_map().shift_cycles(), 3);
    let test_set = Flow::new(design.netlist()).run();
    let tests = scan_tests(&design, &stitched, test_set.patterns());
    if !have_icarus() {
        return;
    }
    let copies = copies(&design, &stitched);
    for copy in every_other(&copies) {
        forms_agree(&copy.0, &stitched, &tests, 2)
            .unwrap_or_else(|disagreement| panic!("{}: {disagreement}", copy.1));
    }
    announce(&format!(
        "icarus parallel-load bench: one chain: {} patterns judged alike by both forms on {} \
         copies at 2 kept shift cycles",
        tests.len(),
        every_other(&copies).len()
    ));
}
