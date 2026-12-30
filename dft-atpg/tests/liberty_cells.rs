//! Library cells read from a Liberty file and expanded into the graph.
//!
//! Provenance: original construction. The library is
//! `tests/fixtures/cells.lib`, written for these tests,
//! `tests/fixtures/cells_spelled_again.lib` is the same library with
//! every function written another way, and `tests/fixtures/cells_refused.lib`
//! holds the cells the reader refuses beside an inverter. The expected value of every cell
//! is its equation, evaluated in Rust on every combination of the inputs,
//! and the fault universes are checked against hand-wired primitive
//! graphs and against the simulator itself.

use std::collections::{BTreeSet, HashMap};

use dft_atpg::atpg::{SlackTable, SlackWeighting, TransitionFlow, TwoFrame};
use dft_atpg::diagnosis::{
    ChainOrder, Diagnoser, Failure, FailureLog, Observation, TransitionDiagnoser,
};
use dft_atpg::fault::liberty::Library;
use dft_atpg::fault::{
    transition_faults, CollapsedFaults, CollapsedTransitionFaults, FaultSite, GateKind, Netlist,
    NetlistBuilder, StuckAtFault, Transition, TransitionFault,
};
use dft_atpg::sim::{simulate_bridges, FaultSimulator, Pattern, SimulationError, Tri};

const CELLS: &str = include_str!("fixtures/cells.lib");
const SPELLING_AGAIN: &str = include_str!("fixtures/cells_spelled_again.lib");
const REFUSED_CELLS: &str = include_str!("fixtures/cells_refused.lib");

/// The equation of a cell output over the cell's inputs, in pin order.
type Equation = fn(&[bool]) -> bool;

/// One output of a [`CellCase`]: its pin and equation.
struct OutputCase {
    pin: &'static str,
    equation: Equation,
}

/// One combinational cell of the fixture: its input pins in order, and
/// each output pin with the equation of its function over the inputs.
struct CellCase {
    cell: &'static str,
    inputs: &'static [&'static str],
    outputs: &'static [OutputCase],
}

const CASES: &[CellCase] = &[
    CellCase {
        cell: "INV",
        inputs: &["A"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| !v[0],
        }],
    },
    CellCase {
        cell: "BUF",
        inputs: &["A"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| v[0],
        }],
    },
    CellCase {
        cell: "AND2",
        inputs: &["A", "B"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| v[0] & v[1],
        }],
    },
    CellCase {
        cell: "AND3",
        inputs: &["A", "B", "C"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| v[0] & v[1] & v[2],
        }],
    },
    CellCase {
        cell: "NAND2",
        inputs: &["A", "B"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| !(v[0] & v[1]),
        }],
    },
    CellCase {
        cell: "NAND3",
        inputs: &["A", "B", "C"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| !(v[0] & v[1] & v[2]),
        }],
    },
    CellCase {
        cell: "OR2",
        inputs: &["A", "B"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| v[0] | v[1],
        }],
    },
    CellCase {
        cell: "NOR2",
        inputs: &["A", "B"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| !(v[0] | v[1]),
        }],
    },
    CellCase {
        cell: "XOR2",
        inputs: &["A", "B"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| v[0] ^ v[1],
        }],
    },
    CellCase {
        cell: "XNOR2",
        inputs: &["A", "B"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| !(v[0] ^ v[1]),
        }],
    },
    CellCase {
        cell: "MUX2",
        inputs: &["A", "B", "S"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| if v[2] { v[1] } else { v[0] },
        }],
    },
    CellCase {
        cell: "MAJ3",
        inputs: &["A", "B", "C"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| (v[0] & v[1]) | (v[0] & v[2]) | (v[1] & v[2]),
        }],
    },
    CellCase {
        cell: "AOI21",
        inputs: &["A", "B", "C"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| !((v[0] & v[1]) | v[2]),
        }],
    },
    CellCase {
        cell: "OAI21",
        inputs: &["A", "B", "C"],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |v| !((v[0] | v[1]) & v[2]),
        }],
    },
    CellCase {
        cell: "HA",
        inputs: &["A", "B"],
        outputs: &[
            OutputCase {
                pin: "S",
                equation: |v| v[0] ^ v[1],
            },
            OutputCase {
                pin: "C",
                equation: |v| v[0] & v[1],
            },
        ],
    },
    CellCase {
        cell: "TIE0",
        inputs: &[],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |_| false,
        }],
    },
    CellCase {
        cell: "TIE1",
        inputs: &[],
        outputs: &[OutputCase {
            pin: "Y",
            equation: |_| true,
        }],
    },
];

/// The cells of the fixture the reader refuses, with what refuses each.
const REFUSED: &[(&str, &str)] = &[
    ("DFF", "`ff` group"),
    ("DFFB", "`ff_bank` group"),
    ("DLAT", "`latch` group"),
    ("DLATB", "`latch_bank` group"),
    ("STCELL", "`statetable` group"),
    ("TBUF", "`three_state` attribute"),
    ("BUSCELL", "`bus` group"),
    ("BUNDLECELL", "`bundle` group"),
    ("NOFUNC", "output `Y` has no function"),
    ("IOCELL", "direction `inout`"),
];

/// The truth table of `equation` over `inputs` inputs: the input vectors
/// at which it is 1, with input `i` of the vector at bit `i`.
fn ones(inputs: usize, equation: impl Fn(&[bool]) -> bool) -> BTreeSet<usize> {
    (0..1usize << inputs)
        .filter(|&code| equation(&(0..inputs).map(|i| code >> i & 1 == 1).collect::<Vec<_>>()))
        .collect()
}

/// Every combination of the inputs of `netlist` as a pattern, input `i`
/// at bit `i` of the vector.
fn every_pattern(inputs: usize) -> Vec<Pattern> {
    (0..1usize << inputs)
        .map(|code| {
            Pattern::new(
                (0..inputs)
                    .map(|bit| [Tri::Zero, Tri::One][code >> bit & 1])
                    .collect::<Vec<_>>(),
            )
        })
        .collect()
}

/// Simulates the good circuit on every combination of the inputs of
/// `netlist` and returns the truth table of every observation pin, by the
/// name of its net. Panics on an X.
fn truth_tables(netlist: &Netlist) -> Vec<(String, BTreeSet<usize>)> {
    let patterns = every_pattern(netlist.combinational_inputs().len());
    let reports = FaultSimulator::new(netlist)
        .simulate(&patterns)
        .expect("one value per input");
    let mut tables: Vec<_> = netlist
        .combinational_outputs()
        .iter()
        .map(|&pin| {
            (
                netlist.net_name(netlist.pin(pin).net).to_owned(),
                BTreeSet::new(),
            )
        })
        .collect();
    for report in &reports {
        for lane in 0..report.patterns {
            for (table, word) in tables.iter_mut().zip(&report.good_outputs) {
                match word.lane(lane) {
                    Tri::One => {
                        table.1.insert(report.first_pattern + lane);
                    }
                    Tri::Zero => {}
                    Tri::Unknown => panic!(
                        "`{}` is X at vector {}",
                        table.0,
                        report.first_pattern + lane
                    ),
                }
            }
        }
    }
    tables
}

/// One instance of `case` with each input pin on the net of its name in
/// lower case and each output on the primary output `y_<pin>`.
fn instance(case: &CellCase) -> String {
    let mut source = String::from("module m(");
    let ports: Vec<_> = case
        .inputs
        .iter()
        .map(|pin| pin.to_lowercase())
        .chain(
            case.outputs
                .iter()
                .map(|output| format!("y_{}", output.pin)),
        )
        .collect();
    source.push_str(&ports.join(", "));
    source.push_str(");\n");
    for input in case.inputs {
        source.push_str(&format!("input {}; ", input.to_lowercase()));
    }
    for output in case.outputs {
        source.push_str(&format!("output y_{}; ", output.pin));
    }
    let connections: Vec<_> = case
        .inputs
        .iter()
        .map(|pin| format!(".{pin}({})", pin.to_lowercase()))
        .chain(
            case.outputs
                .iter()
                .map(|output| format!(".{}(y_{})", output.pin, output.pin)),
        )
        .collect();
    source.push_str(&format!(
        "\n  {} u1 ({});\nendmodule",
        case.cell,
        connections.join(", ")
    ));
    source
}

/// The truth tables `case` promises, by output net.
fn expected_tables(case: &CellCase) -> Vec<(String, BTreeSet<usize>)> {
    case.outputs
        .iter()
        .map(|output| {
            (
                format!("y_{}", output.pin),
                ones(case.inputs.len(), output.equation),
            )
        })
        .collect()
}

fn library() -> Library {
    Library::parse(CELLS).expect("the fixture is well-formed Liberty")
}

/// The fault on input pin `instance/pin` of `netlist`.
fn pin_fault(netlist: &Netlist, instance: &str, pin: &str, stuck_at: bool) -> StuckAtFault {
    let site = netlist
        .pins()
        .find(|&site| {
            netlist
                .cell_pin(site)
                .is_some_and(|cell_pin| cell_pin.instance == instance && cell_pin.pin == pin)
        })
        .unwrap_or_else(|| panic!("no input pin `{instance}/{pin}`"));
    FaultSite::Pin(site).stuck_at(stuck_at)
}

#[test]
fn every_cell_of_the_fixture_matches_its_truth_table() {
    let library = library();
    for case in CASES {
        let cell = library.cell(case.cell).unwrap();
        assert_eq!(cell.refusal(), None, "{}", case.cell);
        let inputs: Vec<_> = cell
            .pins()
            .iter()
            .filter(|pin| pin.function().is_none())
            .map(|pin| pin.name())
            .collect();
        assert_eq!(inputs, case.inputs, "{}", case.cell);
        let netlist = library
            .parse_verilog(&instance(case))
            .unwrap_or_else(|error| panic!("{}: {error}", case.cell));
        assert_eq!(
            truth_tables(&netlist),
            expected_tables(case),
            "{}",
            case.cell
        );
    }
}

#[test]
fn every_cell_matches_its_truth_table_however_its_function_is_spelled() {
    let library = Library::parse(SPELLING_AGAIN).expect("well-formed Liberty");
    for case in CASES {
        let netlist = library.parse_verilog(&instance(case)).unwrap();
        assert_eq!(
            truth_tables(&netlist),
            expected_tables(case),
            "{}",
            case.cell
        );
    }
}

#[test]
fn library_cells_work_beside_internal_cells_scan_cuts_assignments_and_constants() {
    // y = q ^ b, where q is the state the DFT_SCAN cut isolates; its data
    // input reads !a & 1. The carry output of the half adder is unconnected.
    let netlist = library()
        .parse_verilog(
            r"
        module mixed(a, b, ck, y, z);
        input a, b, ck; output y, z; wire n, q, d;
        INV u1 (.A(a), .Y(n));
        \$_AND_ u2 (.A(n), .B(1'b1), .Y(d));
        DFT_SCAN state (.D(d), .Q(q));
        assign z = b;
        HA u3 (.A(q), .B(z), .S(y), .C());
        endmodule
    ",
        )
        .unwrap();
    // Combinational inputs in order: a, b, ck, q.
    assert_eq!(
        truth_tables(&netlist),
        [
            ("y".to_owned(), ones(4, |v| v[3] ^ v[1])),
            ("z".to_owned(), ones(4, |v| v[1])),
            ("d".to_owned(), ones(4, |v| !v[0])),
        ]
    );
    assert_eq!(netlist.num_scan_cells(), 1);
    // INV: buffer and inverter; the AND and the tie it reads; the
    // assignment buffer; the half adder's two buffers and its XOR. Nothing
    // for the cut or the carry.
    assert_eq!(netlist.num_gates(), 2 + 1 + 1 + 1 + 3);
    assert_eq!(
        netlist
            .cell_output(netlist.net_id("y").unwrap())
            .unwrap()
            .name(),
        "u3/S"
    );
    assert!(netlist.cell_output(netlist.net_id("z").unwrap()).is_none());
    assert_eq!(
        netlist.net_name(
            netlist
                .pin(netlist.scan_cell(netlist.scan_cells().next().unwrap()).d)
                .net
        ),
        "d"
    );
}

#[test]
fn a_library_cell_overrides_a_plain_primitive_name_but_not_a_yosys_cell() {
    // `AND` is a three-input cell of the library, and `MUX` an odd-parity
    // gate; `\$_AND_` stays the two-input primitive.
    let library = Library::parse(
        r#"library (l) {
      cell (AND) {
        pin (A) { direction : input; }
        pin (B) { direction : input; }
        pin (C) { direction : input; }
        pin (Y) { direction : output; function : "A & B & C"; }
      }
      cell (MUX) {
        pin (A) { direction : input; }
        pin (B) { direction : input; }
        pin (S) { direction : input; }
        pin (Y) { direction : output; function : "A ^ B ^ S"; }
      }
    }"#,
    )
    .unwrap();
    let netlist = library
        .parse_verilog(
            r"
        module m(a, b, c, y, z); input a, b, c; output y, z;
        AND u1 (.A(a), .B(b), .C(c), .Y(y));
        \$_AND_ u2 (.A(a), .B(b), .Y(z));
        endmodule
    ",
        )
        .unwrap();
    assert_eq!(
        truth_tables(&netlist),
        [
            ("y".to_owned(), ones(3, |v| v[0] & v[1] & v[2])),
            ("z".to_owned(), ones(3, |v| v[0] & v[1])),
        ]
    );
    let netlist = library
        .parse_verilog(
            "module m(a, b, c, y); input a, b, c; output y; MUX u (.S(c), .B(b), .A(a), .Y(y)); endmodule",
        )
        .unwrap();
    assert_eq!(truth_tables(&netlist)[0].1, ones(3, |v| v[0] ^ v[1] ^ v[2]));
    // Without the library, `AND` is the two-input primitive.
    let error = dft_atpg::fault::parse_verilog(
        "module m(a, b, c, y); input a, b, c; output y; AND u1 (.A(a), .B(b), .C(c), .Y(y)); endmodule",
    )
    .unwrap_err();
    assert!(
        error.to_string().ends_with("unknown pin `C` on `AND`"),
        "{error}"
    );
}

#[test]
fn outputs_can_be_left_unconnected_and_inputs_cannot() {
    let library = library();
    // Both spellings of an unconnected output: empty parentheses, and left
    // out of the list.
    for source in [
        "module m(a, b, s); input a, b; output s; HA u (.A(a), .B(b), .S(s), .C()); endmodule",
        "module m(a, b, s); input a, b; output s; HA u (.A(a), .B(b), .S(s)); endmodule",
    ] {
        let netlist = library.parse_verilog(source).unwrap();
        assert_eq!(
            truth_tables(&netlist),
            [("s".to_owned(), ones(2, |v| v[0] ^ v[1]))]
        );
        assert!(netlist.cell_output(netlist.net_id("s").unwrap()).is_some());
    }
    for (source, message) in [
        (
            "module m(a, b, s); input a, b; output s;\n  HA u (.A(a), .S(s)); endmodule",
            "2:24: missing pin `B` on `u`",
        ),
        (
            "module m(a, b, s); input a, b; output s;\n  HA u (.A(), .B(b), .S(s)); endmodule",
            "2:10: pin `A` on `u` is not connected",
        ),
        (
            "module m(a, b, s); input a, b; output s;\n  HA u (.A(a), .B(b), .Z(s)); endmodule",
            "2:26: unknown pin `Z` on `u`",
        ),
        (
            "module m(a, b, s); input a, b; output s;\n  HA u (.A(a), .B(b), .S(s), .S(s)); endmodule",
            "2:31: repeated pin `S` on `u`",
        ),
        (
            "module m(a, b, s); input a, b; output s;\n  HA u (.A(a), .B(b), .S(), .S(s)); endmodule",
            "2:30: repeated pin `S` on `u`",
        ),
        (
            "module m(a, b, s); input a, b; output s;\n  HA u (.A(a), .B(b), .S(s), .S()); endmodule",
            "2:31: repeated pin `S` on `u`",
        ),
        (
            "module m(a, b, s); input a, b; output s;\n  HA u (.A(a), .B(b), .S(), .S()); endmodule",
            "2:30: repeated pin `S` on `u`",
        ),
        (
            "module m(a, b, s); input a, b; output s;\n  HA u (.A({a, b}), .B(b), .S(s)); endmodule",
            "2:12: pin `A` needs a 1-bit connection, found 2 bits",
        ),
        (
            "module m(a, b, s); input a, b; output s; wire s;\n  assign s = a; HA u (.A(a), .B(b), .S(s)); endmodule",
            "2:40: `s` already has a driver",
        ),
        (
            "module m(a, b, s); input a, b; output s;\n  \\$_AND_ u (.A(), .B(b), .Y(s)); endmodule",
            "2:15: pin `A` on `u` is not connected",
        ),
    ] {
        let error = library.parse_verilog(source).unwrap_err().to_string();
        assert_eq!(error, message, "{source}");
    }
    // An output takes a net, never a constant.
    let error = library
        .parse_verilog(
            "module m(a, b, s); input a, b; output s;\n  HA u (.A(a), .B(b), .S(1'b1)); endmodule",
        )
        .unwrap_err();
    assert_eq!(error.to_string(), "2:26: expected an identifier");
}

#[test]
fn cells_the_reader_cannot_model_are_refused_when_instantiated() {
    // The library with all of them loads, and its combinational cells are
    // accepted; each refusal names the cell and the reason, at the cell
    // type of the instance.
    let library = Library::parse(REFUSED_CELLS).unwrap();
    assert_eq!(library.cells().len(), 1 + REFUSED.len());
    for (cell, reason) in REFUSED {
        let refusal = library.cell(cell).unwrap().refusal().unwrap();
        assert!(refusal.contains(reason), "{cell}: {refusal}");
        let source = format!(
            "module m(a, b, y); input a, b; output y;\n  {cell} u (.A(a), .E(b), .Y(y)); endmodule"
        );
        let error = library.parse_verilog(&source).unwrap_err().to_string();
        assert_eq!(error, format!("2:3: cell `{cell}` {refusal}"));
    }
    let source = "module m(a, y); input a; output y; INV u (.A(a), .Y(y)); endmodule";
    assert!(library.parse_verilog(source).is_ok());
    let error = library
        .parse_verilog("module m(a, y); input a; output y;\n  NOINV u (.A(a), .Y(y)); endmodule")
        .unwrap_err();
    assert_eq!(error.to_string(), "2:3: unsupported cell `NOINV`");
}

#[test]
fn a_cell_with_a_function_that_cannot_be_read_is_refused_when_instantiated() {
    for (cell, function, twice, expected) in [
        (
            "BROKEN",
            "A &",
            false,
            "output `Y` has a function that is not an expression: 1:4: expected an expression, found the end of the expression",
        ),
        (
            "STRANGE",
            "A & D",
            false,
            "output `Y` has a function that names `D`, which is not an input pin",
        ),
        (
            "BUSY",
            "A[0]",
            false,
            "output `Y` has a function that names `A[0]`, which is not an input pin",
        ),
        ("TWICE", "A", true, "is defined more than once"),
    ] {
        let again = if twice {
            r#"cell (TWICE) { pin (A) { direction : input; } pin (Y) { direction : output; function : "A"; } }"#
        } else {
            ""
        };
        let library = Library::parse(&format!(
            r#"library (l) {{
      cell ({cell}) {{
        pin (A) {{ direction : input; }}
        pin (Y) {{ direction : output; function : "{function}"; }}
      }}
      {again}
    }}"#
        ))
        .unwrap();
        // The library loads whatever its cells say.
        assert!(library.cell(cell).is_some());
        let error = library
            .parse_verilog(&format!(
                "module m(a, y); input a; output y;\n  {cell} u (.A(a), .Y(y)); endmodule"
            ))
            .unwrap_err();
        assert_eq!(
            error.to_string(),
            format!("2:3: cell `{cell}` {expected}"),
            "{cell}"
        );
    }
}

#[test]
fn a_liberty_file_that_is_not_well_formed_or_has_no_library_is_an_error() {
    let error = Library::parse("library (l) { cell (a) { }").unwrap_err();
    assert_eq!(
        error.to_string(),
        "liberty 1:27: unclosed group 'library' (opened at 1:1): expected '}', found end of input"
    );
    assert_eq!(
        Library::parse("time_unit : \"1ns\";")
            .unwrap_err()
            .to_string(),
        "liberty 1:1: no library group"
    );
    assert!(Library::parse("")
        .unwrap_err()
        .to_string()
        .starts_with("liberty 1:1:"));
}

#[test]
fn a_fault_on_a_mux_select_pin_reaches_both_uses_of_the_select() {
    // y = s ? b : a with s read twice inside the cell; the stem of `s`
    // has another reader, the inverter to z. A fault on u1/S changes y
    // alone, through whichever use of S the pattern exercises, and leaves
    // z alone; the stem fault of `s` changes z as well.
    let netlist = library()
        .parse_verilog(
            r"
        module m(a, b, s, y, z);
        input a, b, s; output y, z;
        MUX2 u1 (.A(a), .B(b), .S(s), .Y(y));
        INV u2 (.A(s), .Y(z));
        endmodule
    ",
        )
        .unwrap();
    let mut simulator = FaultSimulator::new(&netlist);
    simulator.simulate(&every_pattern(3)).unwrap();
    let (y, z) = (0usize, 1usize);
    let bits = |code: usize| (code & 1 == 1, code >> 1 & 1 == 1, code >> 2 & 1 == 1);
    // u1/S stuck at 1 makes the cell read B whatever s is.
    let stuck = pin_fault(&netlist, "u1", "S", true);
    for code in 0..8 {
        let (a, b, s) = bits(code);
        let points = simulator.detection_points(stuck);
        assert_eq!(points[y] >> code & 1 == 1, !s && a != b, "vector {code}");
        assert_eq!(
            points[z], 0,
            "vector {code}: the other reader of `s` sees nothing"
        );
    }
    // u1/S stuck at 0 is the other use of the pin: read A whatever s is.
    let stuck = pin_fault(&netlist, "u1", "S", false);
    for code in 0..8 {
        let (a, b, s) = bits(code);
        let points = simulator.detection_points(stuck);
        assert_eq!(points[y] >> code & 1 == 1, s && a != b, "vector {code}");
        assert_eq!(points[z], 0, "vector {code}");
    }
    // The stem fault of `s` reaches both readers.
    let stem = FaultSite::Stem(netlist.net_id("s").unwrap()).stuck_at(true);
    for code in 0..8 {
        let points = simulator.detection_points(stem);
        assert_eq!(points[z] >> code & 1 == 1, !bits(code).2, "vector {code}");
    }
}

#[test]
fn a_fault_on_a_majority_input_pin_reaches_either_use_of_the_pin() {
    // MAJ3 = AB | AC | BC. u1/A stuck at 1 makes the cell compute B | C:
    // seen through the term A&B when b = 1 and c = 0 (vector 010), and
    // through A&C when c = 1 and b = 0 (vector 100); in both the good
    // output is 0 and the faulty one is 1. Stuck at 0 it makes the cell
    // compute B & C, which differs when a = 1 and b differs from c.
    let netlist = library()
        .parse_verilog(
            "module m(a, b, c, y); input a, b, c; output y; MAJ3 u1 (.A(a), .B(b), .C(c), .Y(y)); endmodule",
        )
        .unwrap();
    let mut simulator = FaultSimulator::new(&netlist);
    simulator.simulate(&every_pattern(3)).unwrap();
    assert_eq!(
        simulator.detection_points(pin_fault(&netlist, "u1", "A", true))[0],
        1 << 2 | 1 << 4
    );
    assert_eq!(
        simulator.detection_points(pin_fault(&netlist, "u1", "A", false))[0],
        1 << 3 | 1 << 5
    );
}

#[test]
fn every_connected_cell_pin_is_a_fault_site_named_by_instance_and_pin() {
    let netlist = library()
        .parse_verilog(
            r"
        module m(a, b, c, y, z, t);
        input a, b, c; output y, z, t;
        HA u1 (.A(a), .B(b), .S(y), .C(z));
        AOI21 u2 (.A(y), .B(b), .C(c), .Y(t));
        endmodule
    ",
        )
        .unwrap();
    let mut pins = BTreeSet::new();
    for pin in netlist.pins() {
        if let Some(cell_pin) = netlist.cell_pin(pin) {
            assert!(netlist.is_fault_site(FaultSite::Pin(pin)));
            assert_eq!(cell_pin.site, Some(pin));
            assert_eq!(cell_pin.pin.to_uppercase(), cell_pin.pin);
            pins.insert(cell_pin.name());
        }
    }
    let expected: BTreeSet<String> = ["u1/A", "u1/B", "u2/A", "u2/B", "u2/C"]
        .into_iter()
        .map(str::to_owned)
        .collect();
    assert_eq!(pins, expected);
    // The outputs are the stems of their nets, named by the cell too.
    assert_eq!(
        netlist
            .cell_output(netlist.net_id("y").unwrap())
            .unwrap()
            .name(),
        "u1/S"
    );
    assert_eq!(
        netlist
            .cell_output(netlist.net_id("t").unwrap())
            .unwrap()
            .name(),
        "u2/Y"
    );
    assert_eq!(netlist.cell_output(netlist.net_id("a").unwrap()), None);
    // Stuck-at and transition faults sit on each of them and on nothing
    // inside the expansions.
    let sites: BTreeSet<_> = netlist.fault_sites().collect();
    assert!(netlist.has_expansion());
    assert!(netlist.nets().any(|net| netlist.is_internal_net(net)));
    assert!(netlist.pins().any(|pin| netlist.is_internal_pin(pin)));
    let stuck = CollapsedFaults::new(&netlist);
    assert_eq!(stuck.raw_count(), 2 * sites.len());
    for mapping in stuck.mappings() {
        assert!(sites.contains(&mapping.fault.site));
    }
    let transitions: BTreeSet<_> = transition_faults(&netlist)
        .map(|fault| fault.site)
        .collect();
    assert_eq!(transitions, sites);
    assert_eq!(
        CollapsedTransitionFaults::new(&netlist).raw_count(),
        2 * sites.len()
    );
    // The design's own view: its six nets, one pin per cell input, and
    // the three primary outputs.
    assert_eq!(sites.len(), 6 + 5 + 3);
}

#[test]
fn fault_classes_reach_through_a_cell() {
    // An inverter: the input pin stuck at 0 is in the class of the output
    // stuck at 1, as for a primitive NOT, and the transition classes run
    // through it as well.
    let netlist = library()
        .parse_verilog("module m(a, y); input a; output y; INV u1 (.A(a), .Y(y)); endmodule")
        .unwrap();
    let classes = CollapsedTransitionFaults::new(&netlist);
    let a = pin_fault(&netlist, "u1", "A", false).site;
    let y = netlist.primary_outputs()[0];
    let slow = |site, transition| TransitionFault { site, transition };
    assert_eq!(
        classes
            .mapping(slow(a, Transition::SlowToRise))
            .representative,
        slow(FaultSite::Pin(y), Transition::SlowToFall)
    );
    assert_eq!(
        classes
            .mapping(slow(a, Transition::SlowToFall))
            .representative,
        slow(FaultSite::Pin(y), Transition::SlowToRise)
    );
    let stuck = CollapsedFaults::new(&netlist);
    assert_eq!(
        stuck
            .mapping(pin_fault(&netlist, "u1", "A", false))
            .representative,
        FaultSite::Pin(y).stuck_at(true)
    );
    // The class is named by its member farthest downstream, the output.
    assert_eq!(
        stuck
            .mapping(pin_fault(&netlist, "u1", "A", true))
            .equivalence_class,
        FaultSite::Pin(y).stuck_at(false)
    );
    assert_eq!(
        stuck
            .mapping(FaultSite::Stem(netlist.net_id("a").unwrap()).stuck_at(true))
            .representative,
        FaultSite::Pin(y).stuck_at(false)
    );
    // The universe is the primitive inverter's: three classes.
    assert_eq!((stuck.raw_count(), stuck.collapsed_count()), (8, 2));
    assert_eq!((classes.raw_count(), classes.collapsed_count()), (8, 2));
}

#[test]
fn expansion_internals_are_not_faults_however_the_functions_are_spelled() {
    // The same netlist over each library: the same raw and collapsed
    // counts, the same detected pin faults under every pattern, and never
    // a fault inside.
    let source = r"
        module m(a, b, c, y, z, t, u);
        input a, b, c; output y, z, t, u;
        HA h (.A(a), .B(b), .S(y), .C(z));
        MUX2 x (.A(y), .B(z), .S(c), .Y(t));
        AOI21 o (.A(t), .B(b), .C(c), .Y(u));
        endmodule
    ";
    let mut detected = Vec::new();
    let mut counts = Vec::new();
    for text in [CELLS, SPELLING_AGAIN] {
        let netlist = Library::parse(text).unwrap().parse_verilog(source).unwrap();
        let (a, b, c) = (0, 1, 2);
        assert_eq!(
            truth_tables(&netlist),
            [
                ("y".to_owned(), ones(3, |v| v[a] ^ v[b])),
                ("z".to_owned(), ones(3, |v| v[a] & v[b])),
                (
                    "t".to_owned(),
                    ones(3, |v| if v[c] { v[a] & v[b] } else { v[a] ^ v[b] })
                ),
                (
                    "u".to_owned(),
                    ones(3, |v| !((if v[c] { v[a] & v[b] } else { v[a] ^ v[b] }
                        & v[b])
                        | v[c]))
                ),
            ]
        );
        counts.push(raw_counts(&netlist));
        for net in netlist.nets() {
            assert_eq!(
                netlist.net_name(net).starts_with('$'),
                netlist.is_internal_net(net),
                "{}",
                netlist.net_name(net)
            );
        }
        // Every fault of the design, simulated under every pattern: the
        // faults detected on the cell pins, by name.
        let all: Vec<_> = netlist
            .fault_sites()
            .flat_map(|site| [site.stuck_at(false), site.stuck_at(true)])
            .collect();
        let mut simulator = FaultSimulator::with_faults(&netlist, all);
        simulator.simulate(&every_pattern(3)).unwrap();
        let pins: BTreeSet<_> = netlist
            .fault_sites()
            .filter(|site| matches!(site, FaultSite::Pin(pin) if netlist.cell_pin(*pin).is_some()))
            .collect();
        detected.push(
            simulator
                .detections()
                .iter()
                .filter(|d| pins.contains(&d.fault.site))
                .map(|d| {
                    let FaultSite::Pin(pin) = d.fault.site else {
                        unreachable!()
                    };
                    (
                        netlist.cell_pin(pin).unwrap().name(),
                        d.fault.stuck_at,
                        d.pattern,
                    )
                })
                .collect::<BTreeSet<_>>(),
        );
    }
    assert_eq!(counts[0], counts[1]);
    assert_eq!(detected[0], detected[1]);
    assert!(!detected[0].is_empty());
}

/// The raw stuck-at and transition fault counts of `netlist`.
fn raw_counts(netlist: &Netlist) -> (usize, usize) {
    (
        CollapsedFaults::new(netlist).raw_count(),
        CollapsedTransitionFaults::new(netlist).raw_count(),
    )
}

/// A fault by the net of its site and its value, so that a cell pin and
/// the input of a primitive gate reading the same net compare equal.
fn named(netlist: &Netlist, fault: StuckAtFault) -> String {
    let net = match fault.site {
        FaultSite::Stem(net) => net,
        FaultSite::Pin(pin) => netlist.pin(pin).net,
    };
    format!(
        "{} sa{}",
        netlist.net_name(net),
        usize::from(fault.stuck_at)
    )
}

#[test]
fn a_cell_netlist_collapses_like_the_hand_wired_primitives() {
    // The pins the cell reads `a` and `b` through stand where the inputs
    // of a primitive NAND stand: the same classes over the same nets.
    let netlist = library()
        .parse_verilog(
            "module m(a, b, y); input a, b; output y; NAND2 u1 (.A(a), .B(b), .Y(y)); endmodule",
        )
        .unwrap();
    let mut builder = NetlistBuilder::new();
    let (a, b, y) = (builder.net("a"), builder.net("b"), builder.net("y"));
    builder.add_primary_input(a);
    builder.add_primary_input(b);
    builder.add_gate(GateKind::Nand, y, &[a, b]);
    builder.add_primary_output(y);
    let primitive = builder.build().unwrap();
    let (cells, wires) = (
        CollapsedFaults::new(&netlist),
        CollapsedFaults::new(&primitive),
    );
    assert_eq!(
        (cells.raw_count(), cells.collapsed_count()),
        (wires.raw_count(), wires.collapsed_count())
    );
    let classes = |graph: &Netlist, faults: &CollapsedFaults| -> BTreeSet<BTreeSet<String>> {
        faults
            .mappings()
            .iter()
            .map(|m| faults.mapping(m.fault).equivalence_class)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .map(|class| {
                faults
                    .mappings()
                    .iter()
                    .filter(|m| faults.mapping(m.fault).equivalence_class == class)
                    .map(|m| named(graph, m.fault))
                    .collect()
            })
            .collect()
    };
    assert_eq!(classes(&netlist, &cells), classes(&primitive, &wires));
}

#[test]
fn internal_net_names_cannot_collide_with_user_net_names() {
    // Provenance: original construction. The design has the escaped
    // primary inputs `\$u1$A `, `\$u1$A$ ` and `\$u1$Y$1 `, declared
    // before the instance in one module and after it in another. The
    // expansion takes `$u1$A$$` and `$u1$Y$1$` instead.
    let declarations = "input \\$u1$A ; input \\$u1$A$ ; input \\$u1$Y$1 ;";
    let readers = "BUF u2 (.A(\\$u1$A ), .Y(k)); BUF u3 (.A(\\$u1$A$ ), .Y(l)); BUF u4 (.A(\\$u1$Y$1 ), .Y(m));";
    for (before, after) in [(declarations, ""), ("", declarations)] {
        let source = format!(
            "module m(a, y, k, l, m, \\$u1$A , \\$u1$A$ , \\$u1$Y$1 ); input a; output y, k, l, m; {before}\n  \
             AOI21 u1 (.A(a), .B(a), .C(a), .Y(y)); {after} {readers}\nendmodule"
        );
        let netlist = library().parse_verilog(&source).unwrap();
        let names: BTreeSet<_> = netlist
            .nets()
            .map(|net| netlist.net_name(net).to_owned())
            .collect();
        assert_eq!(names.len(), netlist.num_nets());
        for name in ["$u1$A", "$u1$A$", "$u1$Y$1"] {
            let net = netlist.net_id(name).unwrap();
            assert!(!netlist.is_internal_net(net), "{name} is a design net");
        }
        let internal: Vec<String> = netlist
            .nets()
            .filter(|&net| netlist.is_internal_net(net))
            .map(|net| netlist.net_name(net).to_owned())
            .collect();
        assert_eq!(
            internal,
            [
                "$u1$A$$", "$u1$B", "$u1$C", "$u1$Y$1$", "$u1$Y$2", "$u1$Y$3", "$u1$Y$4",
                "$u1$Y$5", "$u1$Y$6", "$u2$A", "$u3$A", "$u4$A"
            ]
        );
        assert!(netlist
            .fault_sites()
            .all(|site| netlist.is_fault_site(site)));
        let FaultSite::Pin(pin) = pin_fault(&netlist, "u1", "A", false).site else {
            unreachable!()
        };
        assert_eq!(
            netlist.cell_pin(pin).unwrap().net,
            netlist.net_id("a").unwrap()
        );
    }
    // An escaped instance name gives the expansion its own prefix.
    let netlist = library()
        .parse_verilog("module m(a, y); input a; output y; INV \\u.1 (.A(a), .Y(y)); endmodule")
        .unwrap();
    assert!(netlist
        .net_id("$u.1$A")
        .is_some_and(|net| netlist.is_internal_net(net)));
}

#[test]
fn reports_name_a_cell_pin_by_instance_and_pin() {
    // Provenance: original construction. The diagnosis of the failures a
    // fault on u1/A causes ranks that pin first, and its JSON names it.
    let netlist = library()
        .parse_verilog(
            r"
        module m(a, b, y, z);
        input a, b; output y, z;
        AND2 u1 (.A(a), .B(b), .Y(y));
        AND2 u2 (.A(a), .B(b), .Y(z));
        endmodule
    ",
        )
        .unwrap();
    let patterns = every_pattern(2);
    let fault = pin_fault(&netlist, "u1", "A", false);
    let mut simulator = FaultSimulator::with_faults(&netlist, [fault]);
    simulator.simulate(&patterns).unwrap();
    let points = simulator.detection_points(fault);
    assert_eq!(points, [1 << 3, 0]);
    let failures = FailureLog {
        applied: (0..4).collect(),
        failures: vec![Failure {
            pattern: 3,
            observation: Observation::Output { index: 0 },
        }],
        cut_after: None,
    };
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::new(vec![])).unwrap();
    let diagnosis = diagnoser.diagnose(&failures, usize::MAX).unwrap();
    let first = diagnosis.ranked().first().expect("a candidate");
    assert!(
        first.equivalent_faults.contains(&fault),
        "{:?}",
        first.equivalent_faults
    );
    let json = diagnosis.json();
    assert!(json.contains(r#""reader": "u1/A""#), "{json}");
    assert!(!json.contains("input 0 of gate"), "{json}");
}

#[test]
fn a_primitive_netlist_is_unchanged_by_a_library() {
    let source = "module m(a, y); input a; output y; \\$_NOT_ u (.A(a), .Y(y)); endmodule";
    let without = dft_atpg::fault::parse_verilog(source).unwrap();
    let with = library().parse_verilog(source).unwrap();
    assert_eq!(without, with);
    assert!(!with.has_expansion());
    assert_eq!(
        with.fault_sites().count(),
        with.num_nets() + with.num_pins()
    );
}

#[test]
fn the_slack_report_names_a_cell_pin_by_instance_and_pin() {
    // Provenance: original construction. B of u1 is 0, so nothing on
    // u1/A is testable and its critical class is listed.
    let netlist = library()
        .parse_verilog(
            r"
        module m(a, b, y, z);
        input a, b; output y, z;
        AND2 u1 (.A(a), .B(1'b0), .Y(y));
        AND2 u2 (.A(a), .B(b), .Y(z));
        endmodule
    ",
        )
        .unwrap();
    let site = pin_fault(&netlist, "u1", "A", false).site;
    let FaultSite::Pin(pin) = site else {
        unreachable!()
    };
    let mut table = SlackTable::new(&netlist);
    table.set(site.slow_to_rise(), -2.0).unwrap();
    let stem = FaultSite::Stem(netlist.net_id("a").unwrap());
    table.set(stem.slow_to_rise(), -1.0).unwrap();
    let weighting = SlackWeighting::new(0.0, 100.0).unwrap();
    let set = TransitionFlow::new(&netlist)
        .slack(table, weighting, 8)
        .run();
    let report = set.slack_report().expect("slack was given");
    let sites: Vec<_> = report
        .undetected_critical_classes()
        .iter()
        .map(|class| class.site.as_deref())
        .collect();
    assert_eq!(sites, [Some("u1/A"), None]);
    let json = report.json();
    let named = format!(r#""net": "a", "pin": {}, "site": "u1/A""#, pin.index());
    assert!(json.contains(&named), "{json}");
    assert!(
        json.contains(r#""net": "a", "pin": null, "site": null"#),
        "{json}"
    );
    assert!(
        json.contains("dft-atpg/transition-slack-coverage/2"),
        "{json}"
    );
}

#[test]
fn unknown_values_cross_a_cell_the_same_way_however_it_is_spelled() {
    let tri = |code: usize, bit: usize| {
        [Tri::Zero, Tri::One, Tri::Unknown][code / 3usize.pow(bit as u32) % 3]
    };
    for text in [CELLS, SPELLING_AGAIN] {
        let library = Library::parse(text).unwrap();
        for case in CASES {
            let netlist = library.parse_verilog(&instance(case)).unwrap();
            let width = case.inputs.len();
            let patterns: Vec<_> = (0..3usize.pow(width as u32))
                .map(|code| Pattern::new((0..width).map(|bit| tri(code, bit)).collect::<Vec<_>>()))
                .collect();
            let reports = FaultSimulator::new(&netlist).simulate(&patterns).unwrap();
            for report in &reports {
                for lane in 0..report.patterns {
                    let code = report.first_pattern + lane;
                    for (output, word) in case.outputs.iter().zip(&report.good_outputs) {
                        // Every completion of the unknown inputs.
                        let values: BTreeSet<bool> = (0..1usize << width)
                            .map(|c| (0..width).map(|i| c >> i & 1 == 1).collect::<Vec<_>>())
                            .filter(|v| {
                                (0..width).all(|i| match tri(code, i) {
                                    Tri::Zero => !v[i],
                                    Tri::One => v[i],
                                    Tri::Unknown => true,
                                })
                            })
                            .map(|v| (output.equation)(&v))
                            .collect();
                        let expected = match (values.contains(&false), values.contains(&true)) {
                            (true, false) => Tri::Zero,
                            (false, true) => Tri::One,
                            _ => Tri::Unknown,
                        };
                        assert_eq!(word.lane(lane), expected, "{} at {code}", case.cell);
                    }
                }
            }
        }

        // A select left unknown between two equal data inputs.
        let netlist = library
            .parse_verilog(
                "module m(a, b, s, en, y); input a, b, s, en; output y; wire n;\n\
                 MUX2 u1 (.A(a), .B(b), .S(s), .Y(n)); AND2 u2 (.A(n), .B(en), .Y(y));\n\
                 endmodule",
            )
            .unwrap();
        let fault = pin_fault(&netlist, "u2", "B", false);
        let mut simulator = FaultSimulator::with_faults(&netlist, [fault]);
        simulator
            .simulate(&[Pattern::new(vec![
                Tri::One,
                Tri::One,
                Tri::Unknown,
                Tri::One,
            ])])
            .unwrap();
        assert!(simulator.detected(fault));
    }
}

#[test]
fn an_internal_pin_without_an_internal_net_is_left_out_of_the_tables() {
    let mut builder = NetlistBuilder::new();
    let (a, y) = (builder.net("a"), builder.net("y"));
    builder.add_primary_input(a);
    builder.add_primary_output(y);
    builder.add_expansion_gate(GateKind::Buf, y, &[a]);
    let netlist = builder.build().unwrap();
    let sites: Vec<_> = netlist.fault_sites().collect();
    assert_eq!(sites.len(), 3);
    let stuck = CollapsedFaults::new(&netlist);
    let transitions = CollapsedTransitionFaults::new(&netlist);
    assert_eq!(stuck.raw_count(), 6);
    assert_eq!(transitions.raw_count(), 6);
    for site in sites {
        for value in [false, true] {
            let fault = site.stuck_at(value);
            assert_eq!(stuck.mapping(fault).fault, fault);
        }
        for fault in [site.slow_to_rise(), site.slow_to_fall()] {
            assert_eq!(transitions.mapping(fault).fault, fault);
        }
    }
}

#[test]
fn pins_declared_twice_or_together_are_refused_when_instantiated() {
    let library = Library::parse(
        r#"library (l) {
             cell (TWICE) {
               pin (A) { direction : input; }
               pin (Y) { direction : output; function : "A"; }
               pin (Y) { direction : output; function : "!A"; }
             }
             cell (TOGETHER) {
               pin (A, B) { direction : input; }
               pin (Y) { direction : output; function : "A"; }
             }
           }"#,
    )
    .unwrap();
    for (cell, reason) in [
        ("TWICE", "declares pin `Y` more than once"),
        ("TOGETHER", "`pin` group with more than one name"),
    ] {
        let source =
            format!("module m(a, y); input a; output y; {cell} u1 (.A(a), .Y(y)); endmodule");
        let error = library.parse_verilog(&source).unwrap_err().to_string();
        assert!(error.contains(reason), "{error}");
    }
}

/// An inverter whose output net has two readers, so that its stem is a
/// class of its own.
const FORKED: &str = "module m(a, y, z); input a; output y, z;\n\
                      INV u1 (.A(a), .Y(y)); assign z = y; endmodule";

#[test]
#[should_panic(expected = "not a fault site")]
fn no_two_frame_problem_is_built_for_a_net_inside_a_cell() {
    let netlist = library().parse_verilog(FORKED).unwrap();
    let internal = netlist
        .nets()
        .find(|&net| netlist.is_internal_net(net))
        .unwrap();
    TwoFrame::new(&netlist, FaultSite::Stem(internal).slow_to_rise());
}

#[test]
fn a_bridge_to_a_net_inside_a_cell_is_refused() {
    let netlist = library().parse_verilog(FORKED).unwrap();
    let internal = netlist
        .nets()
        .find(|&net| netlist.is_internal_net(net))
        .unwrap();
    let a = netlist.combinational_inputs()[0];
    assert!(matches!(
        simulate_bridges(&netlist, &[(a, internal)], &[]),
        Err(SimulationError::InvalidBridgePair { .. })
    ));
}

#[test]
fn reports_name_the_cell_output_on_a_stem() {
    // The input is a constant 0, so `y` cannot rise and the slack report
    // lists the class of its stem.
    let netlist = library()
        .parse_verilog(
            "module m(y, z); output y, z; INV u1 (.A(1'b1), .Y(y)); assign z = y; endmodule",
        )
        .unwrap();
    let y = netlist.net_id("y").unwrap();
    let mut table = SlackTable::new(&netlist);
    table.set(FaultSite::Stem(y).slow_to_rise(), 0.0).unwrap();
    let tests = TransitionFlow::new(&netlist)
        .slack(table, SlackWeighting::new(0.0, 100.0).unwrap(), 10)
        .run();
    let report = tests.slack_report().unwrap();
    let sites: Vec<_> = report
        .undetected_critical_classes()
        .iter()
        .map(|class| class.site.as_deref())
        .collect();
    assert_eq!(sites, [Some("u1/Y")]);
    assert!(report.json().contains(r#""site": "u1/Y""#));

    let netlist = library().parse_verilog(FORKED).unwrap();
    let y = netlist.net_id("y").unwrap();
    let fault = FaultSite::Stem(y).stuck_at(false);
    let patterns = every_pattern(1);
    // `y` is 1 at `a = 0`, so both outputs fail there.
    let failures = FailureLog {
        applied: (0..2).collect(),
        failures: (0..2)
            .map(|index| Failure {
                pattern: 0,
                observation: Observation::Output { index },
            })
            .collect(),
        cut_after: None,
    };
    let mut diagnoser = Diagnoser::new(&netlist, &patterns, &ChainOrder::new(vec![])).unwrap();
    let diagnosis = diagnoser.diagnose(&failures, usize::MAX).unwrap();
    let first = diagnosis.ranked().first().expect("a candidate");
    assert!(first.equivalent_faults.contains(&fault));
    let json = diagnosis.json();
    assert!(json.contains(r#""net": "y", "driver": "u1/Y""#), "{json}");
    assert!(
        json.contains(r#""schema": "dft-atpg/diagnosis/2","#),
        "{json}"
    );
}

#[test]
fn the_transition_diagnosis_of_a_cell_netlist_has_its_own_schema() {
    // Provenance: original construction.
    // At `q = 0` frame 1 holds `d = 1` and frame 2, with the captured
    // state, `d = 0`.
    let netlist = library()
        .parse_verilog(
            "module m(d); output d; wire q; DFT_SCAN ff (.D(d), .Q(q)); \
             INV u1 (.A(q), .Y(d)); endmodule",
        )
        .unwrap();
    let d = netlist.net_id("d").unwrap();
    let patterns = every_pattern(1);
    let failures = FailureLog {
        applied: (0..2).collect(),
        failures: vec![Failure {
            pattern: 0,
            observation: Observation::Output { index: 0 },
        }],
        cut_after: None,
    };
    let chains = ChainOrder::new(vec![]);
    let mut diagnoser = TransitionDiagnoser::on_capture(&netlist, &patterns, &chains).unwrap();
    let diagnosis = diagnoser.diagnose(&failures, usize::MAX).unwrap();
    let first = diagnosis.ranked().first().expect("a candidate");
    assert!(first
        .equivalent_faults
        .contains(&FaultSite::Stem(d).slow_to_fall()));
    let json = diagnosis.json();
    assert!(json.contains(r#""net": "d", "driver": "u1/Y""#), "{json}");
    assert!(
        json.contains(r#""schema": "dft-atpg/diagnosis/transition/2","#),
        "{json}"
    );
}

#[test]
fn equivalent_sites_share_one_stuck_at_target() {
    // Provenance: original construction.
    for (cell, pins) in [
        ("MAJ3", ".A(a), .B(b), .C(c)"),
        ("MUX2", ".A(a), .B(b), .S(c)"),
    ] {
        let source = format!(
            "module m(a, b, c, y); input a, b, c; output y; {cell} u1 ({pins}, .Y(y)); endmodule"
        );
        let netlist = library().parse_verilog(&source).unwrap();
        let faults = CollapsedFaults::new(&netlist);
        let mut targets = HashMap::new();
        for mapping in faults.mappings() {
            let target = targets
                .entry(mapping.equivalence_class)
                .or_insert(mapping.representative);
            assert_eq!(*target, mapping.representative, "{cell} {mapping:?}");
        }
        assert!(faults.collapsed_count() <= targets.len(), "{cell}");
    }
}

#[test]
fn a_net_read_inside_an_expansion_takes_its_slack_on_the_sites_only() {
    // Provenance: original construction.
    let mut builder = NetlistBuilder::new();
    let (a, y) = (builder.net("a"), builder.net("y"));
    builder.add_primary_input(a);
    builder.add_primary_output(y);
    builder.add_expansion_gate(GateKind::Buf, y, &[a]);
    let netlist = builder.build().unwrap();
    let stem = FaultSite::Stem(a).slow_to_rise();
    let mut table = SlackTable::new(&netlist);
    table.set_net("a", -2.0).unwrap();
    assert_eq!(table.slack(stem), Ok(Some(-2.0)));
    let guidance = r#"{"nets": [{"net_name": "a", "worst_setup_slack_ps": -2.0}]}"#;
    assert_eq!(
        SlackTable::from_chronos_guidance(&netlist, guidance),
        Ok(table)
    );
}

#[test]
fn an_output_left_unconnected_is_not_expanded() {
    // Provenance: original construction. P is the parity of 13 inputs,
    // one more than an expanded function may name.
    let names: Vec<String> = (0..13).map(|i| format!("A{i}")).collect();
    let pins: String = names
        .iter()
        .map(|name| format!("pin ({name}) {{ direction : input; }}\n"))
        .collect();
    let library = Library::parse(&format!(
        "library (l) {{ cell (WIDE) {{ {pins}
           pin (Y) {{ direction : output; function : \"A0\"; }}
           pin (P) {{ direction : output; function : \"{}\"; }} }} }}",
        names.join(" ^ ")
    ))
    .unwrap();
    let connections: String = names.iter().map(|name| format!(".{name}(a), ")).collect();
    let read = |outputs: &str| {
        library.parse_verilog(&format!(
            "module m(a, y, p); input a; output y, p; WIDE u1 ({connections}{outputs}); endmodule"
        ))
    };
    for outputs in [".Y(y)", ".Y(y), .P()", ".P(), .Y(y)"] {
        let netlist = library
            .parse_verilog(&format!(
                "module m(a, y); input a; output y; WIDE u1 ({connections}{outputs}); endmodule"
            ))
            .unwrap();
        assert!(netlist.cell_output(netlist.net_id("y").unwrap()).is_some());
    }
    let error = read(".Y(y), .P(p)").unwrap_err().to_string();
    assert!(error.contains("more than 12 inputs"), "{error}");
}
