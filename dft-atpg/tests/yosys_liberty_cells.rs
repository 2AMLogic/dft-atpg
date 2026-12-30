//! Maps small designs with Yosys to the Liberty library of the fixtures
//! and checks that what the reader expands from the cells computes what
//! the design was written to compute, and the same as the internal gates
//! Yosys maps to without a library.
//!
//! Provenance: original construction. Every design below is written by
//! hand for this test, and the library is `tests/fixtures/cells.lib`,
//! whose every cell's function is its equation. Oracle: Yosys, run as an
//! external black-box binary (0.33, git sha1 2584903a060, through
//! `scripts/setup-oracles.sh` in CI; 0.67+post, git sha1
//! b8e7da6f40ae8f552c116bf6c359b07c6533e159, on the development host),
//! with `yosys -q -p "read_verilog design.v; synth -flatten -top <top>;
//! read_liberty -lib cells.lib; abc -liberty cells.lib; opt_clean;
//! write_verilog -noattr -noexpr mapped.v"`, and again with `abc -g
//! AND,NAND,OR,NOR,XOR,XNOR,MUX` in place of the library. What Yosys
//! writes is read back and deleted; none of it is committed. If `yosys`
//! is missing from `PATH`, a test reports a skip unless
//! `DFT_ATPG_REQUIRE_ORACLES` is set, in which case it fails.

use std::path::Path;
use std::process::Command;

use dft_atpg::fault::liberty::Library;
use dft_atpg::fault::{parse_verilog, Driver, FaultSite, Netlist};
use dft_atpg::sim::{FaultSimulator, Pattern, Tri};

#[path = "common/oracle.rs"]
mod oracle;

const CELLS: &str = include_str!("fixtures/cells.lib");

/// Maps `source`, whose module is `top`, to the cells of the fixture
/// library, or with `library` clear to the internal gates the parser
/// reads without one, and returns the Verilog Yosys writes.
fn map(top: &str, source: &str, library: bool) -> String {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("yosys-liberty-{top}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("create a directory for the mapping");
    std::fs::write(dir.join("design.v"), source).expect("write the design");
    std::fs::write(dir.join("cells.lib"), CELLS).expect("write the library");
    let mapping = if library {
        "read_liberty -lib cells.lib; abc -liberty cells.lib"
    } else {
        "abc -g AND,NAND,OR,NOR,XOR,XNOR,MUX"
    };
    let script = format!(
        "read_verilog design.v; synth -flatten -top {top}; \
         {mapping}; opt_clean; write_verilog -noattr -noexpr mapped.v"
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

/// The good value of every observation of `netlist` on every combination
/// of its inputs, by the name of the net observed, sorted by name.
fn responses(netlist: &Netlist) -> Vec<(String, Vec<bool>)> {
    let inputs = netlist.combinational_inputs().len();
    let patterns: Vec<Pattern> = (0..1usize << inputs)
        .map(|code| {
            Pattern::new(
                (0..inputs)
                    .map(|bit| [Tri::Zero, Tri::One][code >> bit & 1])
                    .collect::<Vec<_>>(),
            )
        })
        .collect();
    let reports = FaultSimulator::new(netlist)
        .simulate(&patterns)
        .expect("one value per input");
    let mut tables: Vec<_> = netlist
        .combinational_outputs()
        .iter()
        .map(|&pin| {
            (
                netlist.net_name(netlist.pin(pin).net).to_owned(),
                vec![false; patterns.len()],
            )
        })
        .collect();
    for report in &reports {
        for lane in 0..report.patterns {
            for (table, word) in tables.iter_mut().zip(&report.good_outputs) {
                table.1[report.first_pattern + lane] = match word.lane(lane) {
                    Tri::One => true,
                    Tri::Zero => false,
                    Tri::Unknown => panic!("`{}` is X", table.0),
                };
            }
        }
    }
    tables.sort();
    tables
}

/// Maps `source` both ways, reads each result and checks that the two
/// netlists compute the same outputs on every input vector, by net name,
/// and that the library netlist holds the cells: every net inside the
/// expansion feeds the cell that created it or is driven by it, and no
/// site inside is a fault site.
fn check(top: &str, source: &str) {
    if !oracle::available("yosys") {
        println!("skipping: `yosys` is not on PATH, so no design can be mapped");
        return;
    }
    let library = Library::parse(CELLS).unwrap();
    let mapped = map(top, source, true);
    let with_cells = library
        .parse_verilog(&mapped)
        .unwrap_or_else(|error| panic!("`{top}` over the library: {error}\n{mapped}"));
    let with_gates = parse_verilog(&map(top, source, false))
        .unwrap_or_else(|error| panic!("`{top}` over the internal gates: {error}"));
    assert!(
        with_cells.has_expansion(),
        "{top}: no library cell in\n{mapped}"
    );
    assert!(!with_gates.has_expansion());
    assert_eq!(responses(&with_cells), responses(&with_gates), "{top}");
    // Every cell input pin is a fault site that reads a design net through
    // a buffer the cell owns; the nets inside are named after the cell.
    let mut pins = 0;
    for pin in with_cells.pins() {
        let Some(cell_pin) = with_cells.cell_pin(pin) else {
            continue;
        };
        pins += 1;
        assert!(with_cells.is_fault_site(FaultSite::Pin(pin)));
        assert!(!with_cells.is_internal_net(cell_pin.net));
        let buffer = format!("${}${}", cell_pin.instance, cell_pin.pin);
        let Driver::Gate(gate) = with_cells.driver(with_cells.net_id(&buffer).unwrap()) else {
            panic!("{top}: `{buffer}` is not driven by a gate");
        };
        assert_eq!(with_cells.gate(gate).inputs(), [cell_pin.net]);
    }
    assert!(pins > 0);
    let internal = with_cells
        .nets()
        .filter(|&net| with_cells.is_internal_net(net))
        .count();
    assert!(
        internal >= pins,
        "{top}: {internal} internal nets, {pins} cell pins"
    );
    assert!(with_cells
        .fault_sites()
        .all(|site| with_cells.is_fault_site(site)));
    // The universe holds exactly the design's nets and pins.
    let design_nets = with_cells.num_nets() - internal;
    let design_pins = with_cells.num_pins()
        - with_cells
            .pins()
            .filter(|&pin| with_cells.is_internal_pin(pin))
            .count();
    assert_eq!(
        with_cells.fault_sites().count(),
        design_nets + design_pins,
        "{top}"
    );
}

#[test]
fn yosys_maps_a_mux_and_a_carry_to_the_library() {
    // `y` is `a & b` when `s` is 1 and `a ^ b` when 0; `c` is the carry
    // of the half adders together with `s & a[0]`.
    check(
        "library_top",
        "module library_top(input [1:0] a, input [1:0] b, input s, output [1:0] y, output c);
           assign y = s ? (a & b) : (a ^ b);
           assign c = (a[0] & b[1]) | (a[1] & b[0]) | (s & a[0]);
         endmodule",
    );
}

#[test]
fn yosys_maps_an_adder_to_the_library() {
    // `sum` is the three-bit sum of two two-bit numbers.
    check(
        "library_adder",
        "module library_adder(input [1:0] a, input [1:0] b, output [2:0] sum);
           assign sum = a + b;
         endmodule",
    );
}
