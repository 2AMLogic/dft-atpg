//! Provenance: original construction. The good circuit selects between
//! !a and b, where a = !x. Each faulty instance connects both reader
//! ports to one resolved wire. The bench exhausts the eight binary
//! vectors (x, b, sel) and reports the four good/faulty differences.
//! Oracle: Icarus Verilog 13.0, run as an external black-box binary with
//! `iverilog -o replay.vvp design.v bench.v` and `vvp -N replay.vvp`.

use dft_atpg::fault::{GateKind, NetlistBuilder};
use dft_atpg::sim::{simulate_bridges, BridgeOutcome, Pattern, Tri};

mod common;
#[path = "common/icarus.rs"]
mod icarus;

const DESIGN: &str = r"
module reader(input a, b, sel, output z);
  assign z = sel ? b : ~a;
endmodule
module copies(input x, b, sel, output good, output [3:0] faulty);
  wire a = ~x;
  wand both_and;
  wor both_or;
  assign both_and = a;
  assign both_and = b;
  assign both_or = a;
  assign both_or = b;
  reader original(a, b, sel, good);
  reader wired_and(both_and, both_and, sel, faulty[0]);
  reader wired_or(both_or, both_or, sel, faulty[1]);
  reader a_dominant(a, a, sel, faulty[2]);
  reader b_dominant(b, b, sel, faulty[3]);
endmodule
";

const BENCH: &str = r#"
module bench;
  reg x, b, sel;
  wire good;
  wire [3:0] faulty;
  integer i;
  copies dut(x, b, sel, good, faulty);
  initial for (i = 0; i < 8; i = i + 1) begin
    {sel, b, x} = i;
    #1;
    $display("diff %b", faulty ^ {4{good}});
  end
endmodule
"#;

#[test]
fn icarus_matches_each_pattern_and_bridge_model() {
    if !icarus::have_icarus() {
        return;
    }
    let replay = icarus::ICARUS.replay(DESIGN, BENCH).unwrap();
    assert_eq!(replay.status, Some(0), "{}", replay.output);
    let differences: Vec<_> = replay
        .output
        .lines()
        .filter_map(|line| line.strip_prefix("diff "))
        .map(|bits| u8::from_str_radix(bits, 2).expect("binary response"))
        .collect();
    assert_eq!(differences.len(), 8, "{}", replay.output);

    let mut builder = NetlistBuilder::new();
    let [x, b, sel] = ["x", "b", "sel"].map(|name| common::input(&mut builder, name));
    let a = common::gate(&mut builder, "a", GateKind::Not, &[x]);
    let inverted = common::gate(&mut builder, "inverted", GateKind::Not, &[a]);
    let z = common::gate(&mut builder, "z", GateKind::Mux, &[inverted, b, sel]);
    builder.add_primary_output(z);
    let circuit = common::build(builder);
    let mut detections = [0; 4];
    for (i, mask) in differences.into_iter().enumerate() {
        let pattern =
            Pattern::new([1, 2, 4].map(|bit| if i & bit == 0 { Tri::Zero } else { Tri::One }));
        let report = simulate_bridges(&circuit, &[(a, b)], &[pattern]).unwrap();
        for (bit, trial) in report.trials.iter().enumerate() {
            let expected = if mask & (1 << bit) == 0 {
                BridgeOutcome::Undetected
            } else {
                detections[bit] += 1;
                BridgeOutcome::Detected { first_pattern: 0 }
            };
            assert_eq!(
                trial.outcome, expected,
                "vector {i}, model {:?}",
                trial.model
            );
        }
    }
    // A model is visible on the two vectors where the selected stem flips.
    assert_eq!(detections, [2; 4]);
}
