//! Tests of the scan-pattern replay testbench.
//!
//! Every circuit here is an original fixture.
//! Provenance: original construction. Each fixture's doc comment states its
//! equations, and every expected response is derived from them: by hand
//! where a test names one, and otherwise by [`Model`], which evaluates each
//! gate by the definition documented on [`GateKind`] in topological order
//! with the state set directly and never shifts a chain. A test that runs a
//! bench uses `iverilog` and `vvp` as external black-box binaries.
//! Oracle: Icarus Verilog 12.0, run as an external black-box binary, with
//! `iverilog -o sim.vvp design.v bench.v` and `vvp -N sim.vvp`: the replay
//! exits 1 where the bench stopped and 0 where it finished.
//! A missing binary skips the replay unless `DFT_ATPG_REQUIRE_ORACLES` is set.

use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};

use super::{Capture, Expect, Load, Pattern, PatternError, Testbench};
use crate::fault::{GateKind, NetId, ScanCellId};
use crate::scan::{Clock, Design, DesignBuilder, Reset, Stitched, SCAN_EN, SCAN_IN, SCAN_OUT};
use crate::test_support::{build, chain_names, evaluate_combinational, inputs, nets, stitch, Bits};

use Expect::{DontCare, One, Zero};

#[path = "../../tests/common/oracle.rs"]
mod oracle;

/// A two-valued model of a stitched design with scan disabled. The state of
/// every flip-flop is set directly and [`respond`](Model::respond) evaluates
/// the combinational logic around it. It never shifts, so it is independent
/// of the shift order the bench replays with.
struct Model<'a> {
    stitched: &'a Stitched,
    values: Vec<bool>,
}

impl<'a> Model<'a> {
    /// Every net starts at 0.
    fn new(stitched: &'a Stitched) -> Self {
        let mut values = vec![false; stitched.design().netlist().num_nets()];
        values[net(stitched, SCAN_EN).index()] = false;
        Self { stitched, values }
    }

    fn set(&mut self, net: NetId, value: bool) {
        self.values[net.index()] = value;
    }

    /// Evaluates the combinational logic and returns every primary output
    /// and the state every scan cell takes on the next clock edge.
    fn respond(&self) -> (Vec<bool>, Vec<bool>) {
        let netlist = self.stitched.design().netlist();
        let mut values = self.values.clone();
        evaluate_combinational(netlist, &mut values);
        let outputs = self
            .stitched
            .original_outputs()
            .iter()
            .map(|&net| values[net.index()])
            .collect();
        let next = netlist
            .scan_cells()
            .map(|cell| values[cell_input(self.stitched, cell).index()])
            .collect();
        (outputs, next)
    }
}

fn net(stitched: &Stitched, name: &str) -> NetId {
    stitched
        .design()
        .netlist()
        .net_id(name)
        .unwrap_or_else(|| panic!("no net called {name}"))
}

/// The net that carries the data input of `cell`.
fn cell_input(stitched: &Stitched, cell: ScanCellId) -> NetId {
    let netlist = stitched.design().netlist();
    netlist.pin(netlist.scan_cell(cell).d).net
}

/// The primary inputs other than the clock, in declaration order.
fn capture_inputs(stitched: &Stitched) -> Vec<NetId> {
    let clock = stitched.design().flip_flop(ScanCellId(0)).clock().net;
    stitched
        .original_inputs()
        .iter()
        .copied()
        .filter(|&net| net != clock)
        .collect()
}

/// The values driven on `scan_in`, in the order the bench drives them.
fn scan_in_drives(verilog: &str) -> Vec<&str> {
    verilog
        .lines()
        .filter_map(|line| line.trim().strip_prefix("tb_scan_in = "))
        .map(|rest| rest.trim_end_matches(';'))
        .collect()
}

/// The comparisons of `verilog`, in order: each `if` line that makes one.
fn comparisons(verilog: &str) -> Vec<&str> {
    verilog
        .lines()
        .filter(|line| line.contains("!=="))
        .map(str::trim)
        .collect()
}

/// Every identifier the bench declares: its module, its nets and registers,
/// its task and its instance of `awk`.
fn declared(verilog: &str) -> Vec<&str> {
    const STARTS: [(&str, char); 5] = [
        ("module ", ';'),
        ("reg ", ';'),
        ("wire ", ';'),
        ("task ", ';'),
        ("awk ", ' '),
    ];
    verilog
        .lines()
        .filter_map(|line| {
            let line = line.trim();
            let (rest, end) = STARTS
                .iter()
                .find_map(|&(keyword, end)| line.strip_prefix(keyword).map(|rest| (rest, end)))?;
            let rest = rest.trim_start();
            let rest = match rest.strip_prefix('[') {
                Some(range) => range.split_once(']').map_or(rest, |(_, after)| after),
                None => rest,
            };
            rest.trim_start()
                .split(end)
                .next()
                .filter(|name| !name.is_empty())
        })
        .collect()
}

/// One flip-flop `f` that holds its own complement and a decode of its
/// state and `d`.
///
/// Provenance: original construction. `f' = ~f` and `y = f & d`.
fn unit() -> Design {
    let mut builder = DesignBuilder::new("unit");
    let [clk, d] = inputs(&mut builder, ["clk", "d"]);
    let [f, x, y] = nets(&mut builder, ["f", "x", "y"]);
    builder.add_gate(GateKind::Not, x, &[f]);
    builder.add_gate(GateKind::And, y, &[f, d]);
    builder.add_flip_flop("f", x, f, Clock::rising(clk), Reset::None);
    builder.add_primary_output(y);
    build(builder)
}

/// A pattern for `unit` that loads 1 and captures with `d` at 1.
///
/// Provenance: original construction, derived by hand from the equations of
/// `unit`: `y = 1 & 1 = 1` before the capture and `f' = ~1 = 0` after it.
fn set() -> Pattern {
    Pattern {
        name: "set".to_owned(),
        capture: Capture::Single,
        load: vec![vec![true]],
        pushed_out: Vec::new(),
        inputs: vec![true],
        outputs: vec![One],
        response: vec![vec![Zero]],
    }
}

/// A two-bit counter `c0`, `c1` with enable and synchronous reset, a
/// three-stage shift register `r0` to `r2` whose first stage gates `in`
/// with `io`, and two decodes. `io` is both a primary input and a primary
/// output.
///
/// Provenance: original construction. `c0' = rst ? 0 : c0 ^ en`,
/// `c1' = rst ? 0 : c1 ^ c0`, `r0' = in & io`, `r{i}' = r{i - 1}` for
/// `i` = 1, 2, `sum = c0 ^ c1 ^ r2` and `odd = c1 | io`.
fn delta() -> Design {
    let mut builder = DesignBuilder::new("delta");
    let [clk, rst, en, input, io] = inputs(&mut builder, ["clk", "rst", "en", "in", "io"]);
    let [c0, c1, r0, r1, r2] = nets(&mut builder, ["c0", "c1", "r0", "r1", "r2"]);
    let [d0, d1, r0d, sum, odd] = nets(&mut builder, ["d0", "d1", "r0d", "sum", "odd"]);
    let reset = Reset::Synchronous {
        net: rst,
        value: false,
    };
    builder.add_flip_flop("c0", d0, c0, Clock::rising(clk), reset);
    builder.add_flip_flop("c1", d1, c1, Clock::rising(clk), reset);
    builder.add_flip_flop("r0", r0d, r0, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("r1", r0, r1, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("r2", r1, r2, Clock::rising(clk), Reset::None);
    builder.add_gate(GateKind::Xor, d0, &[c0, en]);
    builder.add_gate(GateKind::Xor, d1, &[c1, c0]);
    builder.add_gate(GateKind::And, r0d, &[input, io]);
    builder.add_gate(GateKind::Xor, sum, &[c0, c1, r2]);
    builder.add_gate(GateKind::Or, odd, &[c1, io]);
    builder.add_primary_output(sum);
    builder.add_primary_output(io);
    builder.add_primary_output(odd);
    build(builder)
}

/// Three patterns for `delta` stitched with two chains, whose lengths are
/// 3 and 2.
///
/// Provenance: original construction, derived by hand from the equations of
/// `delta`. Chain 0 is `c0 c1 r0`, chain 1 is `r1 r2`, the capture inputs
/// are `rst en in io` and the primary outputs `sum io odd`.
///
/// | Pattern | Load | Capture | Outputs | Response |
/// |---|---|---|---|---|
/// | `count` | `c0 c1 r0` = `0 1 1`, `r1 r2` = `0 1` | `0 1 0 1` | `0 1 1` | `1 1 0`, `1 0` |
/// | `reset` | `1 1 0`, `1 0` | `1 0 1 0` | `x x 1` | `0 0 x`, `0 1` |
/// | `toggle` | `1 0 1`, `0 0` | `0 1 1 1` | `1 x 1` | `0 1 1`, `1 0` |
///
/// An `x` is a don't care. In `reset` the synchronous reset is asserted at
/// the capture while the shift has just loaded 1s into `c0` and `c1`.
fn delta_patterns() -> Vec<Pattern> {
    vec![
        Pattern {
            name: "count".to_owned(),
            capture: Capture::Single,
            load: vec![vec![false, true, true], vec![false, true]],
            pushed_out: Vec::new(),
            inputs: vec![false, true, false, true],
            outputs: vec![Zero, One, One],
            response: vec![vec![One, One, Zero], vec![One, Zero]],
        },
        Pattern {
            name: "reset".to_owned(),
            capture: Capture::Single,
            load: vec![vec![true, true, false], vec![true, false]],
            pushed_out: Vec::new(),
            inputs: vec![true, false, true, false],
            outputs: vec![DontCare, DontCare, One],
            response: vec![vec![Zero, Zero, DontCare], vec![Zero, One]],
        },
        Pattern {
            name: "toggle".to_owned(),
            capture: Capture::Single,
            load: vec![vec![true, false, true], vec![false, false]],
            pushed_out: Vec::new(),
            inputs: vec![false, true, true, true],
            outputs: vec![One, DontCare, One],
            response: vec![vec![Zero, One, One], vec![One, Zero]],
        },
    ]
}

/// A launch-on-shift test for `delta` stitched with two chains: the load
/// and the capture inputs of `count`, with the bit each chain pushes out.
///
/// Provenance: original construction, derived by hand from the equations
/// of `delta`. The last shift leaves the loaded state in the chains, so
/// frame 2 sees what `count` captures and the expected values are those of
/// `count`. Chain 0 is `c0 c1 r0` and pushes out 1; chain 1 is `r1 r2` and
/// pushes out 0.
fn skew() -> Pattern {
    Pattern {
        name: "skew".to_owned(),
        capture: Capture::LaunchOnShift,
        load: vec![vec![false, true, true], vec![false, true]],
        pushed_out: vec![true, false],
        inputs: vec![false, true, false, true],
        outputs: vec![Zero, One, One],
        response: vec![vec![One, One, Zero], vec![One, Zero]],
    }
}

/// A one-stage shift register with no primary output: the scan response is
/// its only observation.
///
/// Provenance: original construction. `s0' = in`.
fn lane() -> Design {
    let mut builder = DesignBuilder::new("lane");
    let [clk, input] = inputs(&mut builder, ["clk", "in"]);
    let s0 = builder.net("s0");
    builder.add_flip_flop("s0", input, s0, Clock::rising(clk), Reset::None);
    build(builder)
}

/// A pattern for `lane` that loads 0 and captures with `in` at 1.
///
/// Provenance: original construction, derived by hand from the equation of
/// `lane`: `s0' = 1` after the capture.
fn fill() -> Pattern {
    Pattern {
        name: "fill".to_owned(),
        capture: Capture::Single,
        load: vec![vec![false]],
        pushed_out: Vec::new(),
        inputs: vec![true],
        outputs: vec![],
        response: vec![vec![One]],
    }
}

/// A one-flip-flop design whose ports take the names a testbench would
/// otherwise give itself: `tb_d` has the prefix, `dut`, `pulse` and
/// `io_drive` are what it calls its instance, its task and its drive
/// register, and `awk_tb` is the name of its module. `io` and `awk_tb` are
/// both a primary input and a primary output.
///
/// Provenance: original construction. `f' = d ^ f` and `y = f & io_drive`.
fn awkward() -> Design {
    let mut builder = DesignBuilder::new("awk");
    let [clk, d, io, _tb_d, _dut, _pulse, io_drive, awk_tb] = inputs(
        &mut builder,
        [
            "clk", "d", "io", "tb_d", "dut", "pulse", "io_drive", "awk_tb",
        ],
    );
    let [f, x, y] = nets(&mut builder, ["f", "x", "y"]);
    builder.add_gate(GateKind::Xor, x, &[f, d]);
    builder.add_gate(GateKind::And, y, &[f, io_drive]);
    builder.add_flip_flop("f", x, f, Clock::rising(clk), Reset::None);
    builder.add_primary_output(y);
    builder.add_primary_output(io);
    builder.add_primary_output(awk_tb);
    build(builder)
}

/// A pattern for `awkward` that loads 0 and captures with `d`, `io` and
/// `io_drive` at 1 and the rest at 0.
///
/// Provenance: original construction, derived by hand from the equations of
/// `awkward`: `y = 0 & 1 = 0`, `io` reads back 1 and `awk_tb` reads back 0
/// before the capture, and `f' = 1 ^ 0 = 1` after it.
fn poke() -> Pattern {
    Pattern {
        name: "poke".to_owned(),
        capture: Capture::Single,
        load: vec![vec![false]],
        pushed_out: Vec::new(),
        inputs: vec![true, true, false, false, false, true, false],
        outputs: vec![Zero, One, Zero],
        response: vec![vec![One]],
    }
}

/// The same pattern with the expected `outputs[index]` flipped.
fn with_output_flipped(pattern: &Pattern, index: usize) -> Pattern {
    let mut flipped = pattern.clone();
    flipped.outputs[index] = match flipped.outputs[index] {
        One => Zero,
        _ => One,
    };
    flipped
}

/// The same pattern with the expected `response[chain][position]` flipped.
fn with_response_flipped(pattern: &Pattern, chain: usize, position: usize) -> Pattern {
    let mut flipped = pattern.clone();
    flipped.response[chain][position] = match flipped.response[chain][position] {
        One => Zero,
        _ => One,
    };
    flipped
}

/// The expected bit for a response of `bit`: a don't care when `bits` says
/// so.
fn expected(bits: bool, value: bool) -> Expect {
    if bits {
        DontCare
    } else if value {
        One
    } else {
        Zero
    }
}

fn bench(stitched: &Stitched, patterns: Vec<Pattern>) -> Testbench<'_> {
    Testbench::new(stitched, patterns).expect("a valid pattern set was rejected")
}

/// Counts the directories the process makes for its replays.
static REPLAYS: AtomicUsize = AtomicUsize::new(0);

/// Returns `false`, after saying why, when `iverilog` or `vvp` is not on
/// `PATH`.
fn have_icarus() -> bool {
    for binary in ["iverilog", "vvp"] {
        if !oracle::available(binary) {
            println!("skipping: `{binary}` is not on PATH, so the bench cannot be replayed");
            return false;
        }
    }
    true
}

/// Compiles a design and its bench with `iverilog` and replays the result
/// with `vvp -N`. Returns the exit status and what the replay printed. A
/// design or bench that does not compile fails the test.
fn replay(design: &str, bench: &str) -> (Option<i32>, String) {
    let dir = std::env::temp_dir().join(format!(
        "dft-atpg-replay-{}-{}",
        std::process::id(),
        REPLAYS.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("create a directory for the replay");
    std::fs::write(dir.join("design.v"), design).expect("write the design");
    std::fs::write(dir.join("bench.v"), bench).expect("write the bench");
    let compiled = Command::new("iverilog")
        .arg("-o")
        .arg(dir.join("sim.vvp"))
        .arg(dir.join("design.v"))
        .arg(dir.join("bench.v"))
        .output()
        .expect("run `iverilog`");
    let run = compiled.status.success().then(|| {
        Command::new("vvp")
            .arg("-N")
            .arg(dir.join("sim.vvp"))
            .output()
            .expect("run `vvp`")
    });
    std::fs::remove_dir_all(&dir).expect("remove the directory of the replay");
    assert!(
        compiled.status.success(),
        "`iverilog` did not compile the bench:\n{}",
        String::from_utf8_lossy(&compiled.stderr)
    );
    let run = run.expect("`iverilog` compiled the bench");
    (
        run.status.code(),
        format!(
            "{}{}",
            String::from_utf8_lossy(&run.stdout),
            String::from_utf8_lossy(&run.stderr)
        ),
    )
}

#[test]
fn the_bench_is_one_self_checking_module_for_the_design() {
    let stitched = stitch(&unit(), 1);
    let built = bench(&stitched, vec![set()]);
    assert_eq!(built.module(), "unit_tb");
    assert_eq!(built.patterns(), &[set()][..]);
    assert_eq!(
        built.verilog(),
        r#"// Self-checking scan replay bench for `unit`, written by dft-atpg.
//
// Compile with the design and replay:
//   iverilog -o replay design.v unit_tb.v
//   vvp -N replay
// With `vvp -N` the replay exits 1 where the bench stops on a mismatch and
// 0 where it finishes. Delays count simulator time units: the design
// declares no timescale, so neither does the bench. Patterns are numbered
// from 0 in the order they were given.
module unit_tb;
  reg tb_clk;
  reg tb_d;
  wire tb_y;
  reg [0:0] tb_scan_in;
  wire [0:0] tb_scan_out;
  reg tb_scan_en;

  unit tb_dut (
    .clk(tb_clk),
    .d(tb_d),
    .y(tb_y),
    .scan_in(tb_scan_in),
    .scan_out(tb_scan_out),
    .scan_en(tb_scan_en)
  );

  task tb_pulse;
    begin
      #5;
      tb_clk = 1'b1;
      #5;
      tb_clk = 1'b0;
    end
  endtask

  initial begin
    tb_clk = 1'b0;
    tb_scan_en = 1'b1;
    tb_scan_in = 1'b0;

    // Pattern 0 (set): load f = 1.
    tb_d = 1'b1;
    tb_scan_en = 1'b1;
    // Load edge 0 of 1: chain 0 takes position 0.
    tb_scan_in = 1'b1;
    tb_pulse;
    // Capture with scan disabled.
    tb_scan_en = 1'b0;
    #5;
    if (tb_y !== 1'b1) begin
      $display("mismatch: pattern 0 (set): primary output `y' expected 1'b1, got %b", tb_y);
      $stop;
    end
    tb_pulse;
    tb_scan_en = 1'b1;
    tb_scan_in = 1'b0;
    // Unload cycle 0 of 1.
    if (tb_scan_out[0] !== 1'b0) begin
      $display("mismatch: pattern 0 (set): scan_out[0] at unload cycle 0 (f) expected 1'b0, got %b", tb_scan_out[0]);
      $stop;
    end
    $display("pattern 0 (set): pass");

    $display("pass: 1 pattern, 2 comparisons");
    $finish;
  end
endmodule
"#
    );
    assert_eq!(bench(&stitched, vec![set()]).verilog(), built.verilog());
}

#[test]
fn the_load_and_the_unload_follow_the_chain_map_order() {
    let stitched = stitch(&delta(), 2);
    assert_eq!(
        chain_names(&stitched),
        [vec!["c0", "c1", "r0"], vec!["r1", "r2"]]
    );
    assert_eq!(stitched.chain_map().shift_cycles(), 3);
    let verilog = bench(&stitched, delta_patterns()).verilog();

    // Edge e carries the bit for position 2 - e of chain 0 and for
    // position 1 - e of chain 1, which takes padding on edge 0. The first
    // value is set before the first pattern, and one follows every load:
    // the unload.
    assert_eq!(
        scan_in_drives(&verilog),
        [
            "2'b00", "2'b01", "2'b11", "2'b00", "2'b00", "2'b00", "2'b01", "2'b11", "2'b00",
            "2'b01", "2'b00", "2'b01", "2'b00",
        ],
        "{verilog}"
    );
    assert_eq!(verilog.matches("    // Load edge ").count(), 9, "{verilog}");
    assert!(
        verilog
            .contains("    // Load edge 0 of 3: chain 0 takes position 2; padding on chain 1.\n"),
        "{verilog}"
    );
    assert!(
        verilog.contains(
            "    // Load edge 1 of 3: chain 0 takes position 1; chain 1 takes position 1.\n"
        ),
        "{verilog}"
    );

    // Cycle t shows position 2 - t of chain 0 until cycle 2 and position
    // 1 - t of chain 1 until cycle 1.
    assert_eq!(
        comparisons(&verilog),
        [
            // count
            "if (tb_sum !== 1'b0) begin",
            "if (tb_io !== 1'b1) begin",
            "if (tb_odd !== 1'b1) begin",
            "if (tb_scan_out[0] !== 1'b0) begin",
            "if (tb_scan_out[1] !== 1'b0) begin",
            "if (tb_scan_out[0] !== 1'b1) begin",
            "if (tb_scan_out[1] !== 1'b1) begin",
            "if (tb_scan_out[0] !== 1'b1) begin",
            // reset
            "if (tb_odd !== 1'b1) begin",
            "if (tb_scan_out[1] !== 1'b1) begin",
            "if (tb_scan_out[0] !== 1'b0) begin",
            "if (tb_scan_out[1] !== 1'b0) begin",
            "if (tb_scan_out[0] !== 1'b0) begin",
            // toggle
            "if (tb_sum !== 1'b1) begin",
            "if (tb_odd !== 1'b1) begin",
            "if (tb_scan_out[0] !== 1'b1) begin",
            "if (tb_scan_out[1] !== 1'b0) begin",
            "if (tb_scan_out[0] !== 1'b1) begin",
            "if (tb_scan_out[1] !== 1'b1) begin",
            "if (tb_scan_out[0] !== 1'b0) begin",
        ],
        "{verilog}"
    );
    // Two edges between the three unload cycles, after one capture edge.
    assert_eq!(
        verilog.matches("    tb_pulse;\n").count(),
        3 * (3 + 1 + 2),
        "{verilog}"
    );

    assert!(
        verilog.contains(
            r#"  delta tb_dut (
    .clk(tb_clk),
    .rst(tb_rst),
    .en(tb_en),
    .in(tb_in),
    .io(tb_io),
    .sum(tb_sum),
    .odd(tb_odd),
    .scan_in(tb_scan_in),
    .scan_out(tb_scan_out),
    .scan_en(tb_scan_en)
  );
"#
        ),
        "{verilog}"
    );
    // `io` is an inout port: the bench drives it through a net.
    assert!(
        verilog.contains("  wire tb_io;\n  reg tb_io_drive;\n"),
        "{verilog}"
    );
    assert!(
        verilog.contains("\n  assign tb_io = tb_io_drive;\n"),
        "{verilog}"
    );
}

#[test]
fn a_launch_on_shift_load_ends_in_the_launch_edge() {
    let stitched = stitch(&delta(), 2);
    let verilog = bench(&stitched, vec![skew()]).verilog();

    // Edge e carries the bit for position 3 - e: chain 0 takes its
    // pushed-out bit at edge 0 and positions 2, 1 and 0 at edges 1, 2 and
    // 3; chain 1, one shorter, takes padding, its pushed-out bit and its
    // two positions. The first value is set before the pattern and the
    // last is the unload's.
    assert_eq!(
        scan_in_drives(&verilog),
        ["2'b00", "2'b01", "2'b01", "2'b11", "2'b00", "2'b00"],
        "{verilog}"
    );
    assert_eq!(verilog.matches("    // Load edge ").count(), 4, "{verilog}");
    assert!(
        verilog.contains(
            "    // Load edge 0 of 4: chain 0 takes the bit it pushes out; padding on chain 1.\n"
        ),
        "{verilog}"
    );
    assert!(
        verilog.contains(
            "    // Load edge 1 of 4: chain 0 takes position 2; chain 1 takes the bit it pushes out.\n"
        ),
        "{verilog}"
    );
    // The launch edge is the last load edge, with scan enabled, and the
    // scan enable falls with the clock.
    assert!(
        verilog.contains(
            r#"    // Load edge 3 of 4, the launch edge: chain 0 takes position 0; chain 1 takes position 0.
    tb_scan_in = 2'b00;
    #5;
    tb_clk = 1'b1;
    #2;
    tb_clk = 1'b0;
    // Capture with scan disabled. Frame 2, compared before the capture edge.
    tb_scan_en = 1'b0;
    #1;
"#
        ),
        "{verilog}"
    );
    // The capture edge follows the comparisons as under launch on capture.
    assert!(
        verilog.contains(
            "    #1;\n    tb_clk = 1'b1;\n    #5;\n    tb_clk = 1'b0;\n    tb_scan_en = 1'b1;\n"
        ),
        "{verilog}"
    );
    // Three ordinary load edges and two between the three unload cycles.
    assert_eq!(verilog.matches("    tb_pulse;\n").count(), 5, "{verilog}");

    // Frame 2 sees the loaded state, so the comparisons are those of
    // `count`.
    assert_eq!(
        comparisons(&verilog),
        comparisons(&bench(&stitched, vec![delta_patterns().remove(0)]).verilog()),
        "{verilog}"
    );
    if !have_icarus() {
        return;
    }
    let (code, output) = replay(&stitched.verilog(), &verilog);
    assert_eq!(code, Some(0), "{output}");
    assert!(
        output.contains("pass: 1 pattern, 8 comparisons\n"),
        "{output}"
    );
}

#[test]
fn a_dont_care_expected_bit_is_not_compared() {
    let stitched = stitch(&delta(), 2);
    let verilog = bench(&stitched, delta_patterns()).verilog();
    // 8 comparisons in count, 5 in reset and 7 in toggle.
    assert_eq!(comparisons(&verilog).len(), 20, "{verilog}");
    assert!(
        verilog.contains("    $display(\"pass: 3 patterns, 20 comparisons\");\n"),
        "{verilog}"
    );
    // `sum` and `r0` at cycle 0 are don't-cares in reset alone.
    assert_eq!(verilog.matches("primary output `sum' expected").count(), 2);
    assert_eq!(verilog.matches("unload cycle 0 (r0) expected").count(), 2);
    assert!(
        verilog.contains(
            "    // Pattern 1 (reset): load c0 c1 r0 = 1 1 0, r1 r2 = 1 0.\n    tb_rst = 1'b1;\n"
        ),
        "{verilog}"
    );
    assert!(
        verilog.contains(
            r#"      $display("mismatch: pattern 1 (reset): scan_out[0] at unload cycle 1 (c1) expected 1'b0, got %b", tb_scan_out[0]);
"#
        ),
        "{verilog}"
    );
}

#[test]
fn an_expected_bit_is_a_value_or_a_dont_care() {
    assert_eq!(Zero.known(), Some(false));
    assert_eq!(One.known(), Some(true));
    assert_eq!(DontCare.known(), None);
}

#[test]
fn patterns_that_do_not_fit_the_design_are_rejected() {
    let stitched = stitch(&delta(), 2);
    let count = || delta_patterns().remove(0);
    let reject = |patterns: Vec<Pattern>, problem| {
        let error = Testbench::new(&stitched, patterns).expect_err("accepted");
        assert_eq!(error, problem);
        error.to_string()
    };

    assert_eq!(
        reject(vec![], PatternError::NoPatterns),
        "no pattern to replay"
    );

    let mut wrong = count();
    wrong.load.pop();
    assert_eq!(
        reject(
            vec![wrong],
            PatternError::ChainCount {
                pattern: 0,
                name: "count".to_owned(),
                field: "load",
                expected: 2,
                found: 1,
            }
        ),
        "pattern 0 (count): `load` has 1 vector, but the design has 2 chains"
    );

    let mut wrong = count();
    wrong.response.clear();
    assert_eq!(
        reject(
            vec![wrong],
            PatternError::ChainCount {
                pattern: 0,
                name: "count".to_owned(),
                field: "response",
                expected: 2,
                found: 0,
            }
        ),
        "pattern 0 (count): `response` has 0 vectors, but the design has 2 chains"
    );

    let mut wrong = count();
    wrong.load[1].pop();
    assert_eq!(
        reject(
            vec![wrong],
            PatternError::ChainLength {
                pattern: 0,
                name: "count".to_owned(),
                field: "load",
                chain: 1,
                expected: 2,
                found: 1,
            }
        ),
        "pattern 0 (count): `load` of chain 1 has 1 bit, but the chain holds 2 flip-flops"
    );

    let mut wrong = count();
    wrong.response[0].push(Zero);
    assert_eq!(
        reject(
            vec![wrong],
            PatternError::ChainLength {
                pattern: 0,
                name: "count".to_owned(),
                field: "response",
                chain: 0,
                expected: 3,
                found: 4,
            }
        ),
        "pattern 0 (count): `response` of chain 0 has 4 bits, but the chain holds 3 flip-flops"
    );

    let mut wrong = count();
    wrong.inputs.pop();
    assert_eq!(
        reject(
            vec![wrong],
            PatternError::InputCount {
                pattern: 0,
                name: "count".to_owned(),
                expected: 4,
                found: 3,
            }
        ),
        "pattern 0 (count): `inputs` has 3 bits, but the design has 4 primary inputs other than the clock"
    );

    let mut wrong = delta_patterns();
    wrong[2].outputs.push(One);
    assert_eq!(
        reject(
            wrong,
            PatternError::OutputCount {
                pattern: 2,
                name: "toggle".to_owned(),
                expected: 3,
                found: 4,
            }
        ),
        "pattern 2 (toggle): `outputs` has 4 bits, but the design has 3 primary outputs"
    );

    let mut wrong = count();
    wrong.pushed_out = vec![false, false];
    assert_eq!(
        reject(
            vec![wrong],
            PatternError::PushedOutCount {
                pattern: 0,
                name: "count".to_owned(),
                expected: 0,
                found: 2,
            }
        ),
        "pattern 0 (count): `pushed_out` has 2 bits, but only launch on shift pushes a bit out of a chain"
    );

    let mut wrong = count();
    wrong.capture = Capture::LaunchOnShift;
    wrong.pushed_out = vec![false];
    assert_eq!(
        reject(
            vec![wrong],
            PatternError::PushedOutCount {
                pattern: 0,
                name: "count".to_owned(),
                expected: 2,
                found: 1,
            }
        ),
        "pattern 0 (count): `pushed_out` has 1 bit, but the design has 2 chains"
    );

    let mut wrong = count();
    wrong.outputs = vec![DontCare; 3];
    wrong.response = vec![vec![DontCare; 3], vec![DontCare; 2]];
    assert_eq!(
        reject(
            vec![wrong],
            PatternError::NothingExpected {
                pattern: 0,
                name: "count".to_owned(),
            }
        ),
        "pattern 0 (count): every expected response is a don't care, so the bench would compare nothing"
    );
}

#[test]
fn a_design_with_no_primary_output_observes_the_scan_response_alone() {
    let stitched = stitch(&lane(), 1);
    let mut wrong = poke();
    wrong.outputs.clear();
    assert_eq!(
        Testbench::new(&stitched, vec![wrong]).err(),
        Some(PatternError::InputCount {
            pattern: 0,
            name: "poke".to_owned(),
            expected: 1,
            found: 7,
        })
    );
    let verilog = bench(&stitched, vec![fill()]).verilog();
    assert_eq!(
        comparisons(&verilog),
        ["if (tb_scan_out[0] !== 1'b1) begin"],
        "{verilog}"
    );
    assert!(
        verilog.contains(
            "    // Capture with scan disabled.\n    tb_scan_en = 1'b0;\n    tb_pulse;\n"
        ),
        "{verilog}"
    );
}

#[test]
fn bench_names_never_collide_with_the_design() {
    let stitched = stitch(&awkward(), 1);
    let verilog = bench(&stitched, vec![poke()]).verilog();
    let netlist = stitched.design().netlist();
    let mut ports: Vec<String> = stitched
        .original_inputs()
        .iter()
        .map(|&net| netlist.net_name(net).to_owned())
        .collect();
    ports.extend(
        stitched
            .original_outputs()
            .iter()
            .map(|&net| netlist.net_name(net).to_owned()),
    );
    ports.extend([SCAN_IN, SCAN_OUT, SCAN_EN].map(str::to_owned));

    // `tb_` is taken by the port `tb_d`, so every name the bench makes for
    // itself starts with `tb1_`, and so does the one that a port has.
    let names = declared(&verilog);
    assert_eq!(names.first(), Some(&"awk_tb_1"), "{names:?}");
    assert!(
        names[1..].iter().all(|name| name.starts_with("tb1_")),
        "{names:?}"
    );
    let mut sorted = names.clone();
    sorted.sort_unstable();
    sorted.dedup();
    assert_eq!(sorted.len(), names.len(), "a name is declared twice");
    for name in names {
        assert!(
            !ports.iter().any(|port| port == name) && name != "awk",
            "{name}"
        );
    }
    assert!(
        verilog.contains("  wire tb1_io;\n  reg tb1_io_drive_1;\n"),
        "{verilog}"
    );
    assert!(
        verilog.contains("  wire tb1_awk_tb;\n  reg tb1_awk_tb_drive;\n"),
        "{verilog}"
    );
    assert!(
        verilog.contains("  assign tb1_io = tb1_io_drive_1;\n"),
        "{verilog}"
    );
    assert!(verilog.contains("  awk tb1_dut_1 (\n"), "{verilog}");
    assert!(verilog.contains("  task tb1_pulse_1;\n"), "{verilog}");
    assert!(
        verilog.contains("      tb1_clk = 1'b1;\n      #5;\n      tb1_clk = 1'b0;\n"),
        "{verilog}"
    );
    assert!(
        verilog.contains("    .io_drive(tb1_io_drive),\n"),
        "{verilog}"
    );
}

#[test]
fn icarus_passes_a_bench_on_the_correct_responses() {
    if !have_icarus() {
        return;
    }
    let cases: [(&str, Stitched, Vec<Pattern>, &str); 3] = [
        (
            "delta",
            stitch(&delta(), 2),
            delta_patterns(),
            "pass: 3 patterns, 20 comparisons\n",
        ),
        (
            "lane",
            stitch(&lane(), 1),
            vec![fill()],
            "pass: 1 pattern, 1 comparison\n",
        ),
        (
            "awkward",
            stitch(&awkward(), 1),
            vec![poke()],
            "pass: 1 pattern, 4 comparisons\n",
        ),
    ];
    for (name, stitched, patterns, pass) in cases {
        let (code, output) = replay(&stitched.verilog(), &bench(&stitched, patterns).verilog());
        assert_eq!(code, Some(0), "{name}: {output}");
        assert!(output.contains(pass), "{name}: {output}");
    }
}

#[test]
fn icarus_fails_a_bench_on_a_wrong_primary_output_bit() {
    if !have_icarus() {
        return;
    }
    let stitched = stitch(&delta(), 2);
    // `sum` is an ordinary output; `io` is an inout port the bench reads
    // back through its net.
    let cases = [
        (0, "primary output `sum' expected 1'b1, got 0"),
        (1, "primary output `io' expected 1'b0, got 1"),
    ];
    for (output, mismatch) in cases {
        let mut patterns = delta_patterns();
        let wrong = with_output_flipped(&patterns[0], output);
        patterns[0] = wrong;
        let (code, printed) = replay(&stitched.verilog(), &bench(&stitched, patterns).verilog());
        assert_eq!(code, Some(1), "{printed}");
        assert!(
            printed.contains(&format!("mismatch: pattern 0 (count): {mismatch}\n")),
            "{printed}"
        );
        assert!(!printed.contains("pattern 0 (count): pass"), "{printed}");
    }
}

#[test]
fn a_pattern_name_keeps_its_place_in_a_display_and_a_comment() {
    let stitched = stitch(&unit(), 1);
    let name = "say \"hi\" at 50%\nand \\ more";
    let mut pattern = set();
    pattern.name = name.to_owned();
    let verilog = bench(&stitched, vec![pattern]).verilog();
    // A percent sign, a quote, a backslash or a newline in the name is
    // escaped in the format of `$display`, and a newline becomes a space in
    // the comment.
    assert!(
        verilog.contains(
            "    $display(\"pattern 0 (say \\\"hi\\\" at 50%%\\nand \\\\ more): pass\");\n"
        ),
        "{verilog}"
    );
    assert!(
        verilog.contains("// Pattern 0 (say \"hi\" at 50% and \\ more): load f = 1.\n"),
        "{verilog}"
    );
    if !have_icarus() {
        return;
    }
    let (code, printed) = replay(&stitched.verilog(), &verilog);
    assert_eq!(code, Some(0), "{printed}");
    assert!(
        printed.contains(&format!("pattern 0 ({name}): pass")),
        "{printed}"
    );
}

#[test]
fn a_carriage_return_in_a_pattern_name_survives_the_replay() {
    let stitched = stitch(&unit(), 1);
    let name = "load\rA";
    let mut pattern = set();
    pattern.name = name.to_owned();
    let verilog = bench(&stitched, vec![pattern]).verilog();
    assert!(
        verilog.contains("    $display(\"pattern 0 (load\\015A): pass\");\n"),
        "{verilog}"
    );
    assert!(
        verilog.contains("// Pattern 0 (load A): load f = 1.\n"),
        "{verilog}"
    );
    if !have_icarus() {
        return;
    }
    let (code, printed) = replay(&stitched.verilog(), &verilog);
    assert_eq!(code, Some(0), "{printed}");
    assert!(
        printed.contains(&format!("pattern 0 ({name}): pass")),
        "{printed}"
    );
    let mut wrong = with_output_flipped(&set(), 0);
    wrong.name = name.to_owned();
    let (code, printed) = replay(
        &stitched.verilog(),
        &bench(&stitched, vec![wrong]).verilog(),
    );
    assert_eq!(code, Some(1), "{printed}");
    assert!(
        printed.contains(&format!(
            "mismatch: pattern 0 ({name}): primary output `y' expected 1'b0, got 1\n"
        )),
        "{printed}"
    );
    assert!(
        !printed.contains(&format!("pattern 0 ({name}): pass")),
        "{printed}"
    );
}

#[test]
fn icarus_fails_a_bench_on_a_wrong_scan_response_bit() {
    if !have_icarus() {
        return;
    }
    let stitched = stitch(&delta(), 2);
    // r2 is position 1 of chain 1, seen at cycle 0; c0 is position 0 of
    // chain 0, seen at cycle 2.
    let cases = [
        (
            1,
            1,
            "scan_out[1] at unload cycle 0 (r2) expected 1'b1, got 0",
        ),
        (
            0,
            0,
            "scan_out[0] at unload cycle 2 (c0) expected 1'b0, got 1",
        ),
    ];
    for (chain, position, mismatch) in cases {
        let mut patterns = delta_patterns();
        let wrong = with_response_flipped(&patterns[0], chain, position);
        patterns[0] = wrong;
        let (code, output) = replay(&stitched.verilog(), &bench(&stitched, patterns).verilog());
        assert_eq!(code, Some(1), "{output}");
        assert!(
            output.contains(&format!("mismatch: pattern 0 (count): {mismatch}\n")),
            "{output}"
        );
        assert!(!output.contains("pattern 0 (count): pass"), "{output}");
    }
}

#[test]
fn icarus_compares_a_dont_care_once_it_is_a_value() {
    if !have_icarus() {
        return;
    }
    let stitched = stitch(&delta(), 2);
    // In reset, sum is 0 and so is r0, position 2 of chain 0 at cycle 0:
    // both are don't-cares in `delta_patterns`.
    let cases = [
        (
            with_output_flipped(&delta_patterns()[1], 0),
            "primary output `sum' expected 1'b1, got 0",
        ),
        (
            with_response_flipped(&delta_patterns()[1], 0, 2),
            "scan_out[0] at unload cycle 0 (r0) expected 1'b1, got 0",
        ),
    ];
    for (wrong, mismatch) in cases {
        let mut patterns = delta_patterns();
        patterns[1] = wrong;
        let (code, output) = replay(&stitched.verilog(), &bench(&stitched, patterns).verilog());
        assert_eq!(code, Some(1), "{output}");
        assert!(
            output.contains(&format!("mismatch: pattern 1 (reset): {mismatch}\n")),
            "{output}"
        );
    }
}

/// Three patterns for a stitch of `delta` with `chains` chains: a seeded
/// random state and capture inputs per pattern, with the responses
/// [`Model`] predicts and some expected bits left as don't cares. The
/// first primary output is always compared, so a wrong value can be put
/// in its place.
fn model_patterns(stitched: &Stitched, chains: usize) -> Vec<Pattern> {
    let map = stitched.chain_map();
    let inputs = capture_inputs(stitched);
    let cells: Vec<ScanCellId> = stitched.design().netlist().scan_cells().collect();
    let mut bits =
        Bits(0x1234_5678_9abc_def0 ^ u64::try_from(chains).expect("a small chain count"));
    let mut patterns = Vec::new();
    for index in 0..3 {
        let mut model = Model::new(stitched);
        let driven: Vec<bool> = inputs.iter().map(|_| bits.next()).collect();
        for (net, &bit) in inputs.iter().zip(&driven) {
            model.set(*net, bit);
        }
        let state: Vec<bool> = cells.iter().map(|_| bits.next()).collect();
        for &cell in &cells {
            model.set(
                stitched.design().netlist().scan_cell(cell).q,
                state[cell.index()],
            );
        }
        let (outputs, next) = model.respond();
        let by_position = |values: &[bool]| -> Vec<Vec<bool>> {
            map.chains()
                .iter()
                .map(|chain| {
                    chain
                        .flip_flops()
                        .iter()
                        .map(|&cell| values[cell.index()])
                        .collect()
                })
                .collect()
        };
        let response: Vec<Vec<Expect>> = by_position(&next)
            .iter()
            .map(|vector| {
                vector
                    .iter()
                    .map(|&bit| expected(bits.next(), bit))
                    .collect()
            })
            .collect();
        let outputs: Vec<Expect> = outputs
            .iter()
            .enumerate()
            .map(|(position, &bit)| expected(position != 0 && bits.next(), bit))
            .collect();
        patterns.push(Pattern {
            name: format!("random{index}"),
            capture: Capture::Single,
            load: by_position(&state),
            pushed_out: Vec::new(),
            inputs: driven,
            outputs,
            response,
        });
    }
    patterns
}

/// The comparisons of `verilog` on `scan_out`, in order.
fn scan_out_comparisons(verilog: &str) -> Vec<&str> {
    comparisons(verilog)
        .into_iter()
        .filter(|line| line.starts_with("if (tb_scan_out"))
        .collect()
}

#[test]
fn icarus_agrees_with_a_model_that_never_shifts_on_every_chain_count() {
    if !have_icarus() {
        return;
    }
    for chains in 1..=5 {
        let stitched = stitch(&delta(), chains);
        let patterns = model_patterns(&stitched, chains);
        let compared: usize = patterns
            .iter()
            .map(|pattern| {
                pattern
                    .outputs
                    .iter()
                    .chain(pattern.response.iter().flatten())
                    .filter(|bit| bit.known().is_some())
                    .count()
            })
            .sum();
        let design = stitched.verilog();
        let (code, output) = replay(&design, &bench(&stitched, patterns.clone()).verilog());
        assert_eq!(code, Some(0), "{chains} chains: {output}");
        assert!(
            output.contains(&format!("pass: 3 patterns, {compared} comparisons\n")),
            "{chains} chains: {output}"
        );

        let mut wrong = patterns;
        wrong[1].outputs[0] = match wrong[1].outputs[0] {
            One => Zero,
            _ => One,
        };
        let (code, output) = replay(&design, &bench(&stitched, wrong).verilog());
        assert_eq!(code, Some(1), "{chains} chains: {output}");
        assert!(
            output.contains("mismatch: pattern 1 (random1): primary output `sum'"),
            "{chains} chains: {output}"
        );
    }
}

/// `usize::BITS + 1` flip-flops that each hold their own value, so that a
/// stitch with one chain each has more chains than a host word has bits.
///
/// Provenance: original construction. `w{i}' = w{i}`.
fn wide() -> Design {
    let mut builder = DesignBuilder::new("wide");
    let [clk] = inputs(&mut builder, ["clk"]);
    for index in 0..=usize::BITS {
        let name = format!("w{index}");
        let q = builder.net(&name);
        builder.add_flip_flop(&name, q, q, Clock::rising(clk), Reset::None);
    }
    build(builder)
}

/// A pattern for `wide`, one flip-flop to a chain, that loads 1 on the last
/// chain and 0 on every other.
///
/// Provenance: original construction, derived by hand from the equations of
/// `wide`: the capture leaves every state as loaded.
fn last_chain_only() -> Pattern {
    let last = usize::BITS;
    Pattern {
        name: "last".to_owned(),
        capture: Capture::Single,
        load: (0..=last).map(|chain| vec![chain == last]).collect(),
        pushed_out: Vec::new(),
        inputs: vec![],
        outputs: vec![],
        response: (0..=last)
            .map(|chain| vec![expected(false, chain == last)])
            .collect(),
    }
}

#[test]
fn a_load_is_as_wide_as_the_chains_beyond_a_host_word() {
    let chains = usize::try_from(usize::BITS).expect("a word width fits a word") + 1;
    let stitched = stitch(&wide(), chains);
    let verilog = bench(&stitched, vec![last_chain_only()]).verilog();
    let load = format!("{chains}'b1{}", "0".repeat(chains - 1));
    let unload = format!("{chains}'b{}", "0".repeat(chains));
    assert_eq!(
        scan_in_drives(&verilog),
        [unload.as_str(), load.as_str(), unload.as_str()]
    );
    if !have_icarus() {
        return;
    }
    let (code, output) = replay(&stitched.verilog(), &verilog);
    assert_eq!(code, Some(0), "{output}");
    assert!(
        output.contains(&format!("pass: 1 pattern, {chains} comparisons\n")),
        "{output}"
    );
}

// --- Parallel load ----------------------------------------------------------

/// Two flip-flops whose names differ from their Q nets: `alpha` drives
/// `state_a` and `beta` drives `state_b`, and each holds its own
/// complement.
///
/// Provenance: original construction. `state_a' = ~state_a` and
/// `state_b' = ~state_b`.
fn renamed() -> Design {
    let mut builder = DesignBuilder::new("renamed");
    let [clk] = inputs(&mut builder, ["clk"]);
    let [state_a, state_b, not_a, not_b] =
        nets(&mut builder, ["state_a", "state_b", "not_a", "not_b"]);
    builder.add_gate(GateKind::Not, not_a, &[state_a]);
    builder.add_gate(GateKind::Not, not_b, &[state_b]);
    builder.add_flip_flop("alpha", not_a, state_a, Clock::rising(clk), Reset::None);
    builder.add_flip_flop("beta", not_b, state_b, Clock::rising(clk), Reset::None);
    build(builder)
}

/// A pattern for `renamed` that loads `1 0` and expects the complement.
///
/// Provenance: original construction, derived by hand from the equations
/// of `renamed`: after the capture `state_a' = ~1 = 0` and `state_b' =
/// ~0 = 1`.
fn complement() -> Pattern {
    Pattern {
        name: "complement".to_owned(),
        capture: Capture::Single,
        load: vec![vec![true, false]],
        pushed_out: Vec::new(),
        inputs: vec![],
        outputs: vec![],
        response: vec![vec![Zero, One]],
    }
}

/// A bench that replays `patterns` on `stitched` in parallel, keeping
/// `kept` shift cycles.
fn parallel(stitched: &Stitched, patterns: Vec<Pattern>, kept: usize) -> Testbench<'_> {
    Testbench::with_load(stitched, patterns, Load::Parallel { kept_shifts: kept })
        .expect("a valid pattern set was rejected")
}

/// The part of a bench from its first pattern to the summary: under a
/// parallel load, what follows the chain check.
fn patterns_of(verilog: &str) -> &str {
    let start = verilog.find("    // Pattern 0").expect("a first pattern");
    let end = verilog.rfind("    $display(\"pass: ").expect("a summary");
    &verilog[start..end]
}

#[test]
fn a_parallel_bench_checks_the_chains_and_keeps_the_last_shift_cycles() {
    let stitched = stitch(&delta(), 2);
    let verilog = parallel(&stitched, delta_patterns(), 2).verilog();
    assert!(
        verilog.starts_with(
            "// Self-checking parallel-load scan replay bench for `delta`, written by dft-atpg.\n"
        ),
        "{verilog}"
    );
    assert!(
        verilog.contains(concat!(
            "// The bench sets and reads the scan cells through `tb_dut.<net>`, so the design\n",
            "// must be the Verilog dft-atpg writes for it, where a scan cell is a `reg`\n",
            "// named after its Q net. A chain check shifts every chain in full first;\n",
            "// each pattern then keeps the last 2 of 3 shift cycles of its load\n",
            "// and of its unload, and sets or reads the other cells directly.\n"
        )),
        "{verilog}"
    );

    // The chain check shifts 0 1 0 up chain 0 and 0 1 up chain 1: edge e
    // carries position 2 - e of chain 0 and position 1 - e of chain 1,
    // for three edges. Three cycles then show the state while the
    // complement shifts in, an edge after each, and two more cycles show
    // the complement.
    let check = &verilog[verilog.find("    // Chain check: ").unwrap()
        ..verilog.find(patterns_of(&verilog)).unwrap()];
    assert_eq!(
        scan_in_drives(check),
        ["2'b00", "2'b11", "2'b00", "2'b01", "2'b00", "2'b11", "2'b00"],
        "{check}"
    );
    assert_eq!(
        check.matches("    // Chain check load edge ").count(),
        3,
        "{check}"
    );
    assert_eq!(
        check.matches("    // Chain check cycle ").count(),
        6,
        "{check}"
    );
    assert_eq!(
        scan_out_comparisons(check),
        [
            "if (tb_scan_out[0] !== 1'b0) begin",
            "if (tb_scan_out[1] !== 1'b1) begin",
            "if (tb_scan_out[0] !== 1'b1) begin",
            "if (tb_scan_out[1] !== 1'b0) begin",
            "if (tb_scan_out[0] !== 1'b0) begin",
            "if (tb_scan_out[0] !== 1'b1) begin",
            "if (tb_scan_out[1] !== 1'b0) begin",
            "if (tb_scan_out[0] !== 1'b0) begin",
            "if (tb_scan_out[1] !== 1'b1) begin",
            "if (tb_scan_out[0] !== 1'b1) begin",
        ],
        "{check}"
    );
    assert!(
        check.contains(
            "      $display(\"mismatch: chain check: scan_out[0] at chain check cycle 1 (c1) expected 1'b1, got %b\", tb_scan_out[0]);\n"
        ),
        "{check}"
    );
    // Three load edges, three in the first unload and two in the second.
    assert_eq!(check.matches("    tb_pulse;\n").count(), 8, "{check}");

    // Pattern 0 loads c0 c1 r0 = 0 1 1 and r1 r2 = 0 1. Two shift cycles
    // move the bit of position p to p + 2, so the cells first take the
    // bits of positions 2 and 3, then edges 1 and 2 shift in those of
    // positions 1 and 0. The direct reads take position 0 of chain 0
    // alone, as chain 1 has two cells; the kept cycles show positions 2
    // and 1 of chain 0 and 1 and 0 of chain 1.
    let patterns = patterns_of(&verilog);
    assert!(
        patterns.contains(concat!(
            "    // Keep the last 2 of 3 shift cycles: set c0 c1 r0 = 1 0 0, r1 r2 = 0 0 directly first.\n",
            "    tb_dut.c0 = 1'b1; tb_dut.c1 = 1'b0; tb_dut.r0 = 1'b0;\n",
            "    tb_dut.r1 = 1'b0; tb_dut.r2 = 1'b0;\n",
            "    // Load edge 1 of 3: chain 0 takes position 1; chain 1 takes position 1.\n",
            "    tb_scan_in = 2'b11;\n",
        )),
        "{patterns}"
    );
    assert!(
        patterns.contains("    // Pattern 1 (reset): load c0 c1 r0 = 1 1 0, r1 r2 = 1 0.\n"),
        "{patterns}"
    );
    assert!(
        patterns.contains(
            "    // Keep the last 2 of 3 shift cycles: set c0 c1 r0 = 0 0 0, r1 r2 = 0 0 directly first.\n"
        ),
        "{patterns}"
    );
    assert_eq!(
        scan_in_drives(patterns),
        ["2'b11", "2'b00", "2'b00", "2'b01", "2'b11", "2'b00", "2'b00", "2'b01", "2'b00"],
        "{patterns}"
    );
    assert_eq!(
        patterns.matches("    // Load edge ").count(),
        6,
        "{patterns}"
    );
    assert_eq!(
        patterns.matches("    // Unload cycle ").count(),
        6,
        "{patterns}"
    );
    assert!(
        patterns.contains("    // Unload cycle 1 of 2.\n"),
        "{patterns}"
    );
    assert_eq!(
        patterns
            .lines()
            .filter(|line| line.starts_with("    if (tb_dut."))
            .collect::<Vec<_>>(),
        [
            "    if (tb_dut.c0 !== 1'b1) begin",
            "    if (tb_dut.c0 !== 1'b0) begin",
            "    if (tb_dut.c0 !== 1'b0) begin",
        ],
        "{patterns}"
    );
    assert!(
        patterns.contains(concat!(
            "    // Read the positions the kept unload cycles do not reach directly.\n",
            "    if (tb_dut.c0 !== 1'b1) begin\n",
            "      $display(\"mismatch: pattern 0 (count): scan cell `c0' after the capture expected 1'b1, got %b\", tb_dut.c0);\n",
            "      $stop;\n",
            "    end\n",
            "    tb_scan_en = 1'b1;\n",
        )),
        "{patterns}"
    );

    // The kept cycles are the first two of the serial unload, with the
    // same comparisons: those before cycle 2 of each pattern.
    let serial = bench(&stitched, delta_patterns()).verilog();
    let mut later = false;
    let kept: Vec<&str> = serial
        .lines()
        .filter(|line| {
            let line = line.trim();
            if line.starts_with("// Pattern ") {
                later = false;
            } else if line.starts_with("// Unload cycle 2 ") {
                later = true;
            }
            !later && line.starts_with("if (tb_scan_out")
        })
        .map(str::trim)
        .collect();
    assert_eq!(scan_out_comparisons(patterns), kept, "{patterns}");
    // Ten comparisons in the check and the twenty of the patterns.
    assert_eq!(comparisons(&verilog).len(), 30, "{verilog}");
    assert!(
        verilog.contains("    $display(\"pass: chain check and 3 patterns, 30 comparisons\");\n"),
        "{verilog}"
    );

    if !have_icarus() {
        return;
    }
    let (code, output) = replay(&stitched.verilog(), &verilog);
    assert_eq!(code, Some(0), "{output}");
    assert!(
        output.contains(
            "chain check: pass\npattern 0 (count): pass\npattern 1 (reset): pass\npattern 2 (toggle): pass\npass: chain check and 3 patterns, 30 comparisons\n"
        ),
        "{output}"
    );
}

#[test]
fn a_kept_count_of_m_or_more_shifts_every_pattern_in_full() {
    let stitched = stitch(&delta(), 2);
    assert_eq!(stitched.chain_map().shift_cycles(), 3);
    let serial = bench(&stitched, delta_patterns()).verilog();
    for kept in [3, 5] {
        let bench = parallel(&stitched, delta_patterns(), kept);
        assert_eq!(bench.load(), Load::Parallel { kept_shifts: kept });
        let verilog = bench.verilog();
        // The header alone names the instance.
        assert_eq!(
            verilog
                .lines()
                .filter(|line| line.contains("tb_dut."))
                .count(),
            1,
            "{verilog}"
        );
        // Seven drives in the check, then the thirteen of the serial bench.
        assert_eq!(scan_in_drives(&verilog).len(), 20, "{verilog}");
        assert_eq!(patterns_of(&verilog), patterns_of(&serial), "{verilog}");
    }
    assert_eq!(
        parallel(&stitched, delta_patterns(), 3).verilog(),
        parallel(&stitched, delta_patterns(), 5).verilog()
    );
    if !have_icarus() {
        return;
    }
    let (code, output) = replay(
        &stitched.verilog(),
        &parallel(&stitched, delta_patterns(), 5).verilog(),
    );
    assert_eq!(code, Some(0), "{output}");
}

#[test]
fn a_kept_count_of_zero_is_refused() {
    let stitched = stitch(&delta(), 2);
    let none = Load::Parallel { kept_shifts: 0 };
    let error = Testbench::with_load(&stitched, delta_patterns(), none).expect_err("accepted");
    assert_eq!(error, PatternError::NoKeptShifts);
    assert_eq!(
        error.to_string(),
        "the parallel load keeps no shift cycle: every pattern keeps at least one, and M or more shifts it in full"
    );
    // The patterns are checked first.
    let mut wrong = delta_patterns();
    wrong[0].load.pop();
    assert_eq!(
        Testbench::with_load(&stitched, wrong, none).expect_err("accepted"),
        PatternError::ChainCount {
            pattern: 0,
            name: "count".to_owned(),
            field: "load",
            expected: 2,
            found: 1,
        }
    );
    assert_eq!(
        Testbench::with_load(&stitched, Vec::new(), none).expect_err("accepted"),
        PatternError::NoPatterns
    );
    assert_eq!(bench(&stitched, delta_patterns()).load(), Load::Serial);
    assert_eq!(
        Testbench::with_load(&stitched, delta_patterns(), Load::Serial),
        Testbench::new(&stitched, delta_patterns())
    );
}

#[test]
fn a_parallel_launch_on_shift_sets_frame_1_and_keeps_the_launch_edge() {
    let stitched = stitch(&delta(), 2);
    let verilog = parallel(&stitched, vec![skew()], 1).verilog();
    let patterns = patterns_of(&verilog);
    // One kept ordinary edge carries position 1, and then the launch
    // carries position 0. The set leaves each cell the bit of the
    // position two ahead: for chain 0 (c0 c1 r0) the loaded bit of
    // position 2 in c0, the pushed-out bit 1 in c1, and 0 in r0, which
    // the kept edge shifts out; chain 1 (r1 r2) takes its pushed-out bit
    // 0 at the kept edge, so both its cells are set to 0. After the kept
    // edge chain 0 holds frame 1, c0 c1 r0 = 1 1 1.
    assert!(
        patterns.contains(concat!(
            "    // Keep the last 1 of 3 shift cycles: set c0 c1 r0 = 1 1 0, r1 r2 = 0 0 directly first.\n",
            "    tb_dut.c0 = 1'b1; tb_dut.c1 = 1'b1; tb_dut.r0 = 1'b0;\n",
            "    tb_dut.r1 = 1'b0; tb_dut.r2 = 1'b0;\n",
            "    // Load edge 2 of 4: chain 0 takes position 1; chain 1 takes position 1.\n",
            "    tb_scan_in = 2'b11;\n",
            "    tb_pulse;\n",
            "    // Load edge 3 of 4, the launch edge: chain 0 takes position 0; chain 1 takes position 0.\n",
            "    tb_scan_in = 2'b00;\n",
            "    #5;\n",
            "    tb_clk = 1'b1;\n",
            "    #2;\n",
            "    tb_clk = 1'b0;\n",
        )),
        "{patterns}"
    );
    // Every position but the last of each chain is read directly.
    assert_eq!(
        patterns
            .lines()
            .filter(|line| line.starts_with("    if (tb_dut."))
            .collect::<Vec<_>>(),
        [
            "    if (tb_dut.c1 !== 1'b1) begin",
            "    if (tb_dut.c0 !== 1'b1) begin",
            "    if (tb_dut.r1 !== 1'b1) begin",
        ],
        "{patterns}"
    );
    assert_eq!(
        patterns.matches("    // Unload cycle ").count(),
        1,
        "{patterns}"
    );
    // The capture is the serial one; the direct reads follow it.
    let serial = bench(&stitched, vec![skew()]).verilog();
    let capture = |text: &str| {
        let at = text.find("    // Capture with scan disabled").unwrap();
        let end =
            at + text[at..].find("    tb_clk = 1'b0;\n").unwrap() + "    tb_clk = 1'b0;\n".len();
        text[at..end].to_owned()
    };
    assert!(patterns.contains(&capture(&serial)), "{patterns}");
    if !have_icarus() {
        return;
    }
    let (code, output) = replay(&stitched.verilog(), &verilog);
    assert_eq!(code, Some(0), "{output}");
    assert!(output.contains("pattern 0 (skew): pass\n"), "{output}");
}

#[test]
fn a_parallel_bench_names_cells_by_their_q_nets() {
    let stitched = stitch(&renamed(), 1);
    // The chain is alpha then beta, by name, driving state_a and state_b.
    assert_eq!(chain_names(&stitched), [vec!["alpha", "beta"]]);
    let verilog = parallel(&stitched, vec![complement()], 1).verilog();
    let patterns = patterns_of(&verilog);
    assert!(
        patterns.contains(concat!(
            "    // Keep the last 1 of 2 shift cycles: set alpha beta = 0 0 directly first.\n",
            "    tb_dut.state_a = 1'b0; tb_dut.state_b = 1'b0;\n",
            "    // Load edge 1 of 2: chain 0 takes position 0.\n",
            "    tb_scan_in = 1'b1;\n",
        )),
        "{patterns}"
    );
    assert!(
        patterns.contains(concat!(
            "    if (tb_dut.state_a !== 1'b0) begin\n",
            "      $display(\"mismatch: pattern 0 (complement): scan cell `alpha' after the capture expected 1'b0, got %b\", tb_dut.state_a);\n",
        )),
        "{patterns}"
    );
    if !have_icarus() {
        return;
    }
    let (code, output) = replay(&stitched.verilog(), &verilog);
    assert_eq!(code, Some(0), "{output}");
}

#[test]
fn icarus_passes_a_parallel_bench_on_the_correct_responses_and_fails_on_a_wrong_bit() {
    if !have_icarus() {
        return;
    }
    for chains in 1..=5 {
        let stitched = stitch(&delta(), chains);
        let patterns = model_patterns(&stitched, chains);
        for kept in 1..=3 {
            let verilog = parallel(&stitched, patterns.clone(), kept).verilog();
            let (code, output) = replay(&stitched.verilog(), &verilog);
            assert_eq!(code, Some(0), "{chains} chains, {kept} kept: {output}");
            assert!(
                output.contains(&format!(
                    "pass: chain check and 3 patterns, {}",
                    comparisons(&verilog).len()
                )),
                "{chains} chains, {kept} kept: {output}"
            );
            // The first compared response bit of pattern 1, flipped.
            let (chain, position) = patterns[1]
                .response
                .iter()
                .enumerate()
                .find_map(|(chain, vector)| {
                    vector
                        .iter()
                        .position(|bit| bit.known().is_some())
                        .map(|position| (chain, position))
                })
                .expect("a compared response bit");
            let mut wrong = patterns.clone();
            wrong[1] = with_response_flipped(&wrong[1], chain, position);
            let (code, output) = replay(
                &stitched.verilog(),
                &parallel(&stitched, wrong, kept).verilog(),
            );
            assert_eq!(code, Some(1), "{chains} chains, {kept} kept: {output}");
            assert!(
                output.contains("mismatch: pattern 1 (random1): "),
                "{chains} chains, {kept} kept: {output}"
            );
        }
    }

    // Position 0 of chain 0 is read directly and position 2 on scan_out.
    let stitched = stitch(&delta(), 2);
    let cases = [
        (0, "scan cell `c0' after the capture expected 1'b0, got 1"),
        (2, "scan_out[0] at unload cycle 0 (r0) expected 1'b1, got 0"),
    ];
    for (position, mismatch) in cases {
        let mut patterns = delta_patterns();
        patterns[0] = with_response_flipped(&patterns[0], 0, position);
        let (code, output) = replay(
            &stitched.verilog(),
            &parallel(&stitched, patterns, 2).verilog(),
        );
        assert_eq!(code, Some(1), "{output}");
        assert!(
            output.contains(&format!("mismatch: pattern 0 (count): {mismatch}\n")),
            "{output}"
        );
    }

    // One chain check and the full shift: lane, awkward and wide keep
    // their one shift cycle.
    let cases: [(&str, Stitched, Vec<Pattern>); 3] = [
        ("lane", stitch(&lane(), 1), vec![fill()]),
        ("awkward", stitch(&awkward(), 1), vec![poke()]),
        (
            "wide",
            stitch(&wide(), usize::BITS as usize + 1),
            vec![last_chain_only()],
        ),
    ];
    for (name, stitched, patterns) in cases {
        let verilog = parallel(&stitched, patterns, 1).verilog();
        let (code, output) = replay(&stitched.verilog(), &verilog);
        assert_eq!(code, Some(0), "{name}: {output}");
        assert!(output.contains("chain check: pass\n"), "{name}: {output}");
    }
    // `awkward` takes the names a bench gives itself, so its instance is
    // `tb1_dut_1`; with one cell per chain nothing is set directly.
    let verilog = parallel(&stitch(&awkward(), 1), vec![poke()], 1).verilog();
    assert!(verilog.contains("    tb1_scan_in = 1'b0;\n"), "{verilog}");
}
