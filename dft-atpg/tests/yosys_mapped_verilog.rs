//! Maps small designs with Yosys and checks the graph `parse_verilog` builds
//! from what Yosys writes against the function each design was written to
//! compute.
//!
//! Provenance: original construction. Every design below is written by hand
//! for this test. The expected value of each output bit is the design's own
//! equation, evaluated in Rust on every combination of the inputs.
//! Oracle: Yosys 0.67+post (git sha1 b8e7da6), run as an external black-box
//! binary, with `yosys -q -p "read_verilog design.v; synth -flatten -top
//! <top>; abc -g AND,NAND,OR,NOR,XOR,XNOR,MUX; clean; write_verilog -noattr
//! -noexpr mapped.v"`, and again with `splitnets -ports;` before
//! `write_verilog`. What Yosys writes is read back and deleted; none of it
//! is committed. A test says so and passes without checking anything when
//! `yosys` is not on `PATH`.

use std::io::ErrorKind;
use std::path::Path;
use std::process::Command;

use dft_atpg::fault::parse_verilog;
use dft_atpg::sim::{FaultSimulator, Pattern, Tri};

/// Reads the value of one input bit by its net name.
type Read<'a> = &'a dyn Fn(&str) -> bool;

/// Returns `false`, after saying why, when `yosys` is not on `PATH`.
fn have_yosys() -> bool {
    match Command::new("yosys").arg("-V").output() {
        Ok(_) => true,
        Err(error) if error.kind() == ErrorKind::NotFound => {
            println!("skipping: `yosys` is not on PATH, so no design can be mapped");
            false
        }
        Err(error) => panic!("cannot run `yosys`: {error}"),
    }
}

/// Maps `source`, whose module is `top`, to the gates the parser reads and
/// returns the Verilog Yosys writes: with every port bit split into its own
/// scalar when `split` is set, and with vector ports otherwise.
fn map(top: &str, source: &str, split: bool) -> String {
    let dir =
        Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("yosys-{top}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("create a directory for the mapping");
    std::fs::write(dir.join("design.v"), source).expect("write the design");
    let split = if split { "splitnets -ports; " } else { "" };
    let script = format!(
        "read_verilog design.v; synth -flatten -top {top}; \
         abc -g AND,NAND,OR,NOR,XOR,XNOR,MUX; clean; \
         {split}write_verilog -noattr -noexpr mapped.v"
    );
    let run = Command::new("yosys")
        .current_dir(&dir)
        .args(["-q", "-p", &script])
        .output()
        .expect("run `yosys`");
    let mapped = std::fs::read_to_string(dir.join("mapped.v"));
    std::fs::remove_dir_all(&dir).expect("remove the directory of the mapping");
    assert!(
        run.status.success(),
        "`yosys` did not map `{top}`:\n{}",
        String::from_utf8_lossy(&run.stderr)
    );
    mapped.expect("read what `yosys` wrote")
}

/// Maps `source` with and without split ports, parses each result and
/// simulates it on every combination of the inputs. Stimulus and responses
/// are bound by net name, because the two forms list the port bits in
/// different orders. The good outputs of the simulator must equal
/// `function`, which returns every output bit by name, and the input bits
/// must be exactly `inputs`.
fn check(
    top: &str,
    source: &str,
    inputs: &[&str],
    function: impl Fn(Read<'_>) -> Vec<(String, bool)>,
) {
    if !have_yosys() {
        return;
    }
    for split in [false, true] {
        let mapped = map(top, source, split);
        let netlist = parse_verilog(&mapped)
            .unwrap_or_else(|error| panic!("`{top}`, split {split}: {error}\n{mapped}"));
        let stimulated: Vec<&str> = netlist
            .combinational_inputs()
            .iter()
            .map(|&net| netlist.net_name(net))
            .collect();
        let mut sorted = stimulated.clone();
        sorted.sort_unstable();
        let mut expected = inputs.to_vec();
        expected.sort_unstable();
        assert_eq!(sorted, expected, "inputs of `{top}`, split {split}");
        let observed: Vec<&str> = netlist
            .combinational_outputs()
            .iter()
            .map(|&pin| netlist.net_name(netlist.pin(pin).net))
            .collect();

        let patterns: Vec<Pattern> = (0..1usize << stimulated.len())
            .map(|code| {
                let values: Vec<Tri> = (0..stimulated.len())
                    .map(|bit| [Tri::Zero, Tri::One][code >> bit & 1])
                    .collect();
                Pattern::new(values)
            })
            .collect();
        let reports = FaultSimulator::new(&netlist)
            .simulate(&patterns)
            .expect("each pattern has one value per input");
        assert_eq!(
            reports.iter().map(|report| report.patterns).sum::<usize>(),
            patterns.len()
        );
        for report in &reports {
            for lane in 0..report.patterns {
                let code = report.first_pattern + lane;
                let read = |name: &str| {
                    let bit = stimulated
                        .iter()
                        .position(|&input| input == name)
                        .unwrap_or_else(|| panic!("`{top}` has no input `{name}`"));
                    code >> bit & 1 == 1
                };
                let mut expected = function(&read);
                expected.sort();
                let mut found: Vec<(String, bool)> = observed
                    .iter()
                    .zip(&report.good_outputs)
                    .map(|(&name, word)| match word.lane(lane) {
                        Tri::Zero => (name.to_owned(), false),
                        Tri::One => (name.to_owned(), true),
                        Tri::Unknown => panic!("`{name}` of `{top}` is X"),
                    })
                    .collect();
                found.sort();
                assert_eq!(
                    found, expected,
                    "`{top}`, split {split}, inputs {stimulated:?} = {code:#b}, first name lowest"
                );
            }
        }
    }
}

/// Returns the unsigned value of the bits `bus[index]`, most significant
/// first.
fn value(read: Read<'_>, bus: &str, indices: &[u32]) -> u32 {
    indices.iter().fold(0, |value, index| {
        value << 1 | u32::from(read(&format!("{bus}[{index}]")))
    })
}

/// Names the bits `bus[index]`, most significant first, with the bits of
/// `value`.
fn bits(bus: &str, indices: &[u32], value: u32) -> Vec<(String, bool)> {
    indices
        .iter()
        .rev()
        .enumerate()
        .map(|(place, index)| (format!("{bus}[{index}]"), value >> place & 1 == 1))
        .collect()
}

#[test]
fn yosys_maps_an_adder_with_constant_outputs() {
    // `sum` is the three-bit sum of two two-bit numbers. `one` and `ten`
    // are constants: 1 and binary 1010.
    check(
        "adder",
        "module adder(input [1:0] a, input [1:0] b, output [2:0] sum,
                      output one, output [3:0] ten);
           assign sum = a + b;
           assign one = 1'b1;
           assign ten = 4'd10;
         endmodule",
        &["a[1]", "a[0]", "b[1]", "b[0]"],
        |read| {
            let sum = value(read, "a", &[1, 0]) + value(read, "b", &[1, 0]);
            let mut outputs = bits("sum", &[2, 1, 0], sum);
            outputs.extend(bits("ten", &[3, 2, 1, 0], 0b1010));
            outputs.push(("one".to_owned(), true));
            outputs
        },
    );
}

#[test]
fn yosys_maps_feed_through_buses() {
    // `p` repeats a descending bus and `q` an ascending one, bit for bit.
    // `mixed` is `a[0]`, 0, `u[3]`, 1 and `halves` swaps the two halves of
    // `u`, each read most significant bit first.
    check(
        "feed",
        "module feed(input [2:0] a, input [0:3] u, output [2:0] p,
                     output [0:3] q, output [3:0] mixed, output [3:0] halves);
           assign p = a;
           assign q = u;
           assign mixed = {a[0], 1'b0, u[3], 1'b1};
           assign halves = {u[2:3], u[0:1]};
         endmodule",
        &["a[2]", "a[1]", "a[0]", "u[0]", "u[1]", "u[2]", "u[3]"],
        |read| {
            let mut outputs = bits("p", &[2, 1, 0], value(read, "a", &[2, 1, 0]));
            outputs.extend(bits("q", &[0, 1, 2, 3], value(read, "u", &[0, 1, 2, 3])));
            let mixed = [read("a[0]"), false, read("u[3]"), true];
            let halves = ["u[2]", "u[3]", "u[0]", "u[1]"].map(read);
            for (bus, word) in [("mixed", mixed), ("halves", halves)] {
                for (index, bit) in [3, 2, 1, 0].into_iter().zip(word) {
                    outputs.push((format!("{bus}[{index}]"), bit));
                }
            }
            outputs
        },
    );
}

#[test]
fn yosys_maps_a_mux() {
    // Each bit of `y` is the bit of `b` when `s` is 1 and of `a` when 0.
    check(
        "mux",
        "module mux(input s, input [1:0] a, input [1:0] b, output [1:0] y);
           assign y = s ? b : a;
         endmodule",
        &["s", "a[1]", "a[0]", "b[1]", "b[0]"],
        |read| {
            let chosen = if read("s") { "b" } else { "a" };
            bits("y", &[1, 0], value(read, chosen, &[1, 0]))
        },
    );
}
