//! The chain check of a parallel-load bench, with Icarus Verilog as the
//! judge of what it catches.
//!
//! Provenance: original construction. [`pipeline`] is wired by hand from
//! the equation in its doc comment, and its two pattern lists are the
//! all-zero and the all-one one, which are derived by hand from it.
//! Oracle: Icarus Verilog 12.0, run as an external black-box binary, with
//! `iverilog -o replay.vvp design.v bench.v` and `vvp -N replay.vvp`.
//!
//! # What is checked
//!
//! A parallel-load bench sets and reads the scan cells directly, so a
//! broken chain would pass every pattern were it not for the chain check
//! it replays first. Every link of every chain is broken in turn, stuck
//! at 0 and at 1: from `scan_in` to the first cell, from a cell to the
//! next and from the last cell to `scan_out`. The link is broken where
//! the scan path alone reads it, the scan operand of a scan multiplexer
//! or the `scan_out` port, so the functional capture is untouched. With
//! the list whose values hide the break, all zeros under a link stuck at
//! 0 and all ones under a link stuck at 1, the serial bench passes on
//! the broken copy; the parallel bench must stop in its chain check.
//!
//! # When it runs
//!
//! Whenever `iverilog` and `vvp` are both on `PATH`. A missing binary
//! fails the test with `DFT_ATPG_REQUIRE_ORACLES` set. Otherwise the
//! tests that need it pass without a replay after one line on standard
//! error.

use dft_atpg::export::{Capture, Expect, Load, Pattern as ScanTest, Testbench};
use dft_atpg::fault::NetId;
use dft_atpg::scan::{Clock, Design, DesignBuilder, Reset, Stitched, SCAN_OUT};

#[path = "common/icarus.rs"]
mod icarus;

use icarus::*;

fn input(builder: &mut DesignBuilder, name: &str) -> NetId {
    let net = builder.net(name);
    builder.add_primary_input(net);
    net
}

/// Five flip-flops `f0` to `f4`, driving `q0` to `q4`, that each capture
/// the primary input `in`: a register the scan chains run through, whose
/// functional capture reads no chain.
///
/// Provenance: original construction. `q{i}' = in`.
fn pipeline() -> Design {
    let mut builder = DesignBuilder::new("pipeline");
    let clk = input(&mut builder, "clk");
    let data = input(&mut builder, "in");
    let mut last = data;
    for index in 0..5 {
        let q = builder.net(&format!("q{index}"));
        builder.add_flip_flop(
            &format!("f{index}"),
            data,
            q,
            Clock::rising(clk),
            Reset::None,
        );
        last = q;
    }
    builder.add_primary_output(last);
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

fn stitch(design: &Design, chains: usize) -> Stitched {
    design
        .stitch(chains)
        .unwrap_or_else(|diagnostics| panic!("a valid design was rejected: {diagnostics:?}"))
}

/// A pattern for `pipeline` stitched into two chains, `f0 f1 f2` and
/// `f3 f4`, that loads `bit` everywhere, captures with `in` at `bit` and
/// expects `bit` everywhere: the response of `q{i}' = in`.
///
/// Provenance: original construction, derived by hand from the equation
/// of `pipeline`.
fn uniform(bit: bool) -> ScanTest {
    let expect = if bit { Expect::One } else { Expect::Zero };
    ScanTest {
        name: if bit {
            "ones".to_owned()
        } else {
            "zeros".to_owned()
        },
        capture: Capture::Single,
        load: vec![vec![bit; 3], vec![bit; 2]],
        pushed_out: Vec::new(),
        inputs: vec![bit],
        outputs: vec![expect],
        response: vec![vec![expect; 3], vec![expect; 2]],
    }
}

fn bench(stitched: &Stitched, tests: Vec<ScanTest>, load: Load) -> String {
    Testbench::with_load(stitched, tests, load)
        .unwrap_or_else(|error| panic!("a scan test does not fit the design: {error}"))
        .verilog()
}

/// The Verilog of `stitched` with the link `into` the scan cell at
/// `position` of chain `chain` stuck at `stuck_at`: position 0 reads
/// `scan_in`, any other the cell before it, and the position past the
/// last is `scan_out`. The scan path alone reads the link, so the line
/// of the scan multiplexer or of the `scan_out` port is the one changed.
fn broken(stitched: &Stitched, chain: usize, position: usize, stuck_at: bool) -> Option<String> {
    let netlist = stitched.design().netlist();
    let cells = stitched.chain_map().chains()[chain].flip_flops();
    let name = |cell: dft_atpg::fault::ScanCellId| netlist.net_name(netlist.scan_cell(cell).q);
    let good = stitched.verilog();
    let (before, after) = match position.checked_sub(1) {
        None => (
            format!("scan_en ? scan_in[{chain}] :"),
            format!("scan_en ? 1'b{}:", u8::from(stuck_at)),
        ),
        Some(previous) if position < cells.len() => (
            format!("scan_en ? {} :", name(cells[previous])),
            format!("scan_en ? 1'b{} :", u8::from(stuck_at)),
        ),
        Some(previous) => (
            format!(
                "  assign {SCAN_OUT}[{chain}] = {};\n",
                name(cells[previous])
            ),
            format!(
                "  assign {SCAN_OUT}[{chain}] = 1'b{};\n",
                u8::from(stuck_at)
            ),
        ),
    };
    match good.matches(&before).count() {
        1 => Some(good.replacen(&before, &after, 1)),
        _ => None,
    }
}

#[test]
fn the_chain_check_breaks_at_every_link_the_patterns_alone_would_hide() {
    if !have_icarus() {
        return;
    }
    let stitched = stitch(&pipeline(), 2);
    assert_eq!(stitched.chain_map().shift_cycles(), 3);
    let lengths: Vec<usize> = stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| chain.length())
        .collect();
    assert_eq!(lengths, [3, 2]);
    let good = stitched.verilog();
    assert_eq!(
        oracle(&good, &bench(&stitched, vec![uniform(false)], Load::Serial)),
        Verdict::Passed
    );
    assert_eq!(
        oracle(&good, &bench(&stitched, vec![uniform(true)], Load::Serial)),
        Verdict::Passed
    );
    let mut broken_links = Vec::new();
    for (chain, &length) in lengths.iter().enumerate() {
        for position in 0..=length {
            for stuck_at in [false, true] {
                let copy = broken(&stitched, chain, position, stuck_at)
                    .unwrap_or_else(|| panic!("chain {chain}, position {position}"));
                assert_ne!(copy, good);
                // Zeros hide a link stuck at 0 and ones a link stuck at 1.
                let hiding = vec![uniform(stuck_at), uniform(stuck_at)];
                let serial = bench(&stitched, hiding.clone(), Load::Serial);
                let replay = ICARUS
                    .replay(&copy, &serial)
                    .unwrap_or_else(|error| panic!("{error}"));
                assert_eq!(
                    verdict(&replay),
                    Verdict::Passed,
                    "chain {chain}, position {position}, stuck at {stuck_at}: the values alone \
                     expose the break:\n{}",
                    replay.output
                );
                let replay = ICARUS
                    .replay(
                        &copy,
                        &bench(&stitched, hiding, Load::Parallel { kept_shifts: 1 }),
                    )
                    .unwrap_or_else(|error| panic!("{error}"));
                assert_eq!(
                    verdict(&replay),
                    Verdict::Mismatch,
                    "chain {chain}, position {position}, stuck at {stuck_at}:\n{}",
                    replay.output
                );
                assert!(
                    replay.output.contains("mismatch: chain check: scan_out["),
                    "chain {chain}, position {position}, stuck at {stuck_at}:\n{}",
                    replay.output
                );
                assert!(
                    !replay.output.contains("pattern 0"),
                    "the bench went past the chain check:\n{}",
                    replay.output
                );
                broken_links.push((chain, position, stuck_at));
            }
        }
    }
    announce(&format!(
        "icarus parallel-load bench: the chain check caught {} broken links, each hidden from \
         the serial bench by the values of the patterns",
        broken_links.len()
    ));
}
