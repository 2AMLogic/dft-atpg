//! Writes a stitched design with one long scan chain and the two benches
//! that replay a list of patterns on it, the serial one and the
//! parallel-load one, so that the simulation time of the two forms can be
//! measured side by side.
//!
//! Provenance: original construction. The design is a register of `cells`
//! flip-flops: `q0' = in` and `q{i}' = q{i - 1} XOR in` for `i` above 0.
//! Every pattern is drawn from a small seeded generator, and its expected
//! responses follow from the equations by hand: a capture with `in` at `b`
//! leaves `b` in `q0` and `load[i - 1] XOR b` in `q{i}`.
//!
//! Run `cargo run -p dft-atpg --example parallel_load -- DIR [CELLS]
//! [PATTERNS] [KEPT]`, then replay each form with Icarus Verilog, run as
//! an external black-box binary:
//!
//! ```text
//! iverilog -o DIR/serial.vvp DIR/design.v DIR/serial.v && time vvp -N DIR/serial.vvp
//! iverilog -o DIR/parallel.vvp DIR/design.v DIR/parallel.v && time vvp -N DIR/parallel.vvp
//! ```
//!
//! # A measurement
//!
//! With 1,000 cells, 50 patterns and 8 kept shift cycles, on one core of
//! an Intel Xeon Platinum 8488C, with Icarus Verilog 12.0 as
//! `scripts/setup-oracles.sh` pins it: five replays of each form took,
//! under `vvp -N`, 25.5 s to 27.9 s for the serial bench and 2.0 s to
//! 2.1 s for the parallel one, and `iverilog` took 3.1 s and 4.3 s. The
//! serial replay ends at simulation time 1,000,250 and the parallel one
//! at 38,240.

use std::path::PathBuf;

use dft_atpg::export::{Capture, Expect, Load, Pattern, Testbench};
use dft_atpg::fault::GateKind;
use dft_atpg::scan::{Clock, DesignBuilder, Reset};

/// A 64-bit linear congruential generator: the state advances by
/// `6364136223846793005 * state + 1442695040888963407`, and the bit drawn
/// is bit 31 of the state.
struct Bits(u64);

impl Bits {
    fn next(&mut self) -> bool {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        self.0 >> 31 & 1 == 1
    }
}

/// The register: `q0' = in` and `q{i}' = q{i - 1} XOR in`.
fn register(cells: usize) -> dft_atpg::scan::Design {
    let mut builder = DesignBuilder::new("register");
    let clk = builder.net("clk");
    builder.add_primary_input(clk);
    let input = builder.net("in");
    builder.add_primary_input(input);
    // Flip-flops are chained in name order, so the names are zero-padded
    // to keep `q{i}` at position `i`.
    let width = format!("{}", cells - 1).len();
    let mut before = input;
    for index in 0..cells {
        let name = format!("q{index:0width$}");
        let q = builder.net(&name);
        let d = if index == 0 {
            input
        } else {
            let d = builder.net(&format!("d{index}"));
            builder.add_gate(GateKind::Xor, d, &[before, input]);
            d
        };
        builder.add_flip_flop(&name, d, q, Clock::rising(clk), Reset::None);
        before = q;
    }
    builder.add_primary_output(before);
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid design was rejected: {error}"))
}

/// `count` patterns for `cells` cells in one chain: a random loaded state
/// and a random capture input, with the responses the equations give.
fn patterns(cells: usize, count: usize) -> Vec<Pattern> {
    let mut bits = Bits(0x1234_5678_9abc_def0);
    (0..count)
        .map(|index| {
            let load: Vec<bool> = (0..cells).map(|_| bits.next()).collect();
            let input = bits.next();
            let mut response = vec![input; cells];
            for i in 1..cells {
                response[i] = load[i - 1] ^ input;
            }
            // The primary output is read before the capture edge, so it
            // shows the loaded state of the last cell.
            let last = load[cells - 1];
            Pattern {
                name: format!("random{index}"),
                capture: Capture::Single,
                load: vec![load],
                pushed_out: Vec::new(),
                inputs: vec![input],
                outputs: vec![if last { Expect::One } else { Expect::Zero }],
                response: vec![response
                    .into_iter()
                    .map(|bit| if bit { Expect::One } else { Expect::Zero })
                    .collect()],
            }
        })
        .collect()
}

fn main() {
    let args: Vec<usize> = std::env::args()
        .skip(2)
        .map(|arg| arg.parse().expect("a number"))
        .collect();
    let [cells, count, kept] = match args.as_slice() {
        [] => [1000, 50, 8],
        [cells, count, kept] => [*cells, *count, *kept],
        _ => panic!("usage: parallel_load DIR [CELLS] [PATTERNS] [KEPT]"),
    };
    let dir = PathBuf::from(std::env::args().nth(1).expect("a directory"));
    std::fs::create_dir_all(&dir).expect("create the directory");

    let stitched = register(cells)
        .stitch(1)
        .expect("the register passes the check");
    let tests = patterns(cells, count);
    std::fs::write(dir.join("design.v"), stitched.verilog()).expect("write the design");
    let serial = Testbench::new(&stitched, tests.clone()).expect("the patterns fit");
    std::fs::write(dir.join("serial.v"), serial.verilog()).expect("write the serial bench");
    let parallel = Testbench::with_load(&stitched, tests, Load::Parallel { kept_shifts: kept })
        .expect("the patterns fit");
    std::fs::write(dir.join("parallel.v"), parallel.verilog()).expect("write the parallel bench");
    println!(
        "{} cells in one chain, {} patterns, {kept} kept shift cycles; replay with\n  \
         iverilog -o {}/serial.vvp {}/design.v {}/serial.v && vvp -N {}/serial.vvp\n  \
         iverilog -o {}/parallel.vvp {}/design.v {}/parallel.v && vvp -N {}/parallel.vvp",
        cells,
        count,
        dir.display(),
        dir.display(),
        dir.display(),
        dir.display(),
        dir.display(),
        dir.display(),
        dir.display(),
        dir.display()
    );
}
