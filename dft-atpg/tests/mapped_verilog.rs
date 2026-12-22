//! Provenance: original construction. The half adder implements sum and carry
//! directly. In the second circuit, two branches of a select signal reconverge
//! at a mux. Each reference graph below is wired by hand.

use dft_atpg::fault::{parse_verilog, GateKind, Netlist, NetlistBuilder};

fn compare_named_graphs(parsed: Netlist, reference: Netlist) {
    fn topology(graph: &Netlist) -> Vec<(&str, GateKind, Vec<&str>)> {
        let mut gates: Vec<_> = graph
            .gates()
            .map(|id| {
                let gate = graph.gate(id);
                (
                    graph.net_name(gate.output()),
                    gate.kind(),
                    gate.inputs()
                        .iter()
                        .map(|&net| graph.net_name(net))
                        .collect(),
                )
            })
            .collect();
        gates.sort_by_key(|gate| gate.0);
        gates
    }
    fn inputs(graph: &Netlist) -> Vec<&str> {
        graph
            .primary_inputs()
            .iter()
            .map(|&net| graph.net_name(net))
            .collect()
    }
    fn outputs(graph: &Netlist) -> Vec<&str> {
        graph
            .primary_outputs()
            .iter()
            .map(|&pin| graph.net_name(graph.pin(pin).net))
            .collect()
    }
    assert_eq!(topology(&parsed), topology(&reference));
    assert_eq!(inputs(&parsed), inputs(&reference));
    assert_eq!(outputs(&parsed), outputs(&reference));
    assert_eq!(parsed.num_nets(), reference.num_nets());
    assert_eq!(parsed.num_scan_cells(), reference.num_scan_cells());
}

#[test]
fn mapped_half_adder_matches_hand_wired_graph() {
    let parsed = parse_verilog(
        r"
        module half_adder(b, a, sum, carry);
        input a, b;
        wire a, b;
        output carry, sum;
        \$_AND_  carry_gate (.B(b), .Y(carry), .A(a));
        \$_XOR_  sum_gate   (.Y(sum), .A(b), .B(a));
        endmodule
    ",
    )
    .unwrap();
    let mut graph = NetlistBuilder::new();
    let [a, b, sum, carry] = ["a", "b", "sum", "carry"].map(|n| graph.net(n));
    graph.add_primary_input(b);
    graph.add_primary_input(a);
    graph.add_gate(GateKind::Xor, sum, &[b, a]);
    graph.add_gate(GateKind::And, carry, &[a, b]);
    graph.add_primary_output(sum);
    graph.add_primary_output(carry);
    compare_named_graphs(parsed, graph.build().unwrap());
}

#[test]
fn reconvergent_bus_and_shuffled_mux_pins_match_hand_wiring() {
    let parsed = parse_verilog(
        r"
        module reconverge(a, s, z);
        input [2:1] a; input s; output z; wire [4:5] t;
        \$_MUX_ m (.S(s), .B(t[4]), .Y(z), .A(t[5]));
        \$_NAND_ n (.Y(t[5]), .A(s), .B(a[2]));
        \$_OR_ o (.A(a[1]), .Y(t[4]), .B(s));
        endmodule
    ",
    )
    .unwrap();
    let mut graph = NetlistBuilder::new();
    let [s, a1, a2, t4, t5, z] = ["s", "a[1]", "a[2]", "t[4]", "t[5]", "z"].map(|n| graph.net(n));
    for input in [a2, a1, s] {
        graph.add_primary_input(input);
    }
    graph.add_primary_output(z);
    graph.add_gate(GateKind::Nand, t5, &[s, a2]);
    graph.add_gate(GateKind::Or, t4, &[a1, s]);
    graph.add_gate(GateKind::Mux, z, &[t5, t4, s]);
    compare_named_graphs(parsed, graph.build().unwrap());
}

#[test]
fn every_cell_spelling_maps_to_its_named_pins() {
    // Provenance: original construction. Drive one output per case and read
    // back each input by position, with all pins written in reverse order.
    let cases: &[(GateKind, &[&str])] = &[
        (GateKind::Buf, &["A"]),
        (GateKind::Not, &["A"]),
        (GateKind::And, &["A", "B"]),
        (GateKind::Nand, &["A", "B"]),
        (GateKind::Or, &["A", "B"]),
        (GateKind::Nor, &["A", "B"]),
        (GateKind::Xor, &["A", "B"]),
        (GateKind::Xnor, &["A", "B"]),
        (GateKind::Mux, &["A", "B", "S"]),
        (GateKind::Tie0, &[]),
        (GateKind::Tie1, &[]),
    ];
    for &(kind, pins) in cases {
        let mut names = vec![kind.to_string()];
        if !pins.is_empty() {
            names.push(format!(r"\$_{kind}_"));
        }
        for cell in names {
            let connections = pins
                .iter()
                .rev()
                .map(|pin| format!(", .{pin}({pin})"))
                .collect::<String>();
            let source = format!("module mapped(A,B,S,y); input A,B,S; output y; {cell} u (.Y(y){connections}); endmodule");
            let graph = parse_verilog(&source).unwrap();
            assert_eq!(graph.num_gates(), 1);
            let gate = graph.gate(graph.gates().next().unwrap());
            assert_eq!(gate.kind(), kind, "{cell}");
            assert_eq!(graph.net_name(gate.output()), "y");
            let names: Vec<_> = gate.inputs().iter().map(|&n| graph.net_name(n)).collect();
            assert_eq!(names, pins, "{cell}");
        }
    }
}

#[test]
fn cell_types_are_resolved_against_the_enclosing_module_name() {
    // Provenance: original construction. Vary only the enclosing module and
    // the type of its single instance in an otherwise valid one-gate circuit.
    let circuit = |module: &str, cell: &str| {
        format!("module {module} (a,y); input a; output y;\n  {cell} u (.A(a), .Y(y));\nendmodule")
    };
    for (module, cell) in [("BUF", "BUF"), (r"\BUF", "BUF"), ("BUF", r"\BUF")] {
        let error = parse_verilog(&circuit(module, cell)).unwrap_err();
        assert_eq!(
            error.to_string(),
            "2:3: module `BUF` cannot instantiate itself"
        );
    }
    for (module, cell, kind) in [
        ("BUF", "NOT", GateKind::Not),
        ("Buf", "BUF", GateKind::Buf),
        ("BUF", r"\$_BUF_", GateKind::Buf),
    ] {
        let graph = parse_verilog(&circuit(module, cell)).unwrap();
        assert_eq!(graph.gate(graph.gates().next().unwrap()).kind(), kind);
    }
}

#[test]
fn unsupported_cell_points_to_the_type_name() {
    // Provenance: original construction. Put the unsupported type and
    // instance name on different lines to distinguish their locations.
    let error = parse_verilog("module m();\n  UNKNOWN\n    u();\nendmodule").unwrap_err();
    assert_eq!(error.to_string(), "2:3: unsupported cell `UNKNOWN`");
}

#[test]
fn assignments_and_literal_pins_share_constant_drivers() {
    // Provenance: original construction. Reuse the high literal twice and
    // route the low literal through a buffer to a bit of the output bus.
    let graph = parse_verilog(
        r"
        /* two inputs at one */ module ties(z);
        wire [1:2] z; output [1:2] z;
        AND high (.A(1'b1), .Y(z[2]), .B(1'b1)); // repeated fanout
        assign z[1] = 1'b0;
        endmodule",
    )
    .unwrap();
    let mut expected = NetlistBuilder::new();
    let [z1, z2, low, high] = ["z[1]", "z[2]", "1'b0", "1'b1"].map(|n| expected.net(n));
    expected.add_primary_output(z1);
    expected.add_primary_output(z2);
    expected.add_gate(GateKind::Tie0, low, &[]);
    expected.add_gate(GateKind::Tie1, high, &[]);
    expected.add_gate(GateKind::Buf, z1, &[low]);
    expected.add_gate(GateKind::And, z2, &[high, high]);
    compare_named_graphs(graph, expected.build().unwrap());
}

#[test]
fn explicit_scan_cut_breaks_feedback_at_q_and_d() {
    // Provenance: original construction. A toggle captures its inverted Q.
    let graph = parse_verilog(
        r"
        module toggle(out);
        output out; wire q, d;
        NOT invert (.A(q), .Y(d));
        DFT_SCAN state (.Q(q), .D(d));
        assign out = q;
        endmodule",
    )
    .unwrap();
    let q = graph.net_id("q").unwrap();
    assert!(graph.primary_inputs().is_empty());
    assert_eq!(graph.num_scan_cells(), 1);
    let id = graph.scan_cells().next().unwrap();
    let cell = graph.scan_cell(id);
    assert_eq!(graph.pseudo_primary_inputs(), [q]);
    assert_eq!(cell.q, q);
    assert_eq!(
        graph.driver(q),
        dft_atpg::fault::Driver::PseudoPrimaryInput(id)
    );
    assert_eq!(graph.pseudo_primary_outputs(), [cell.d]);
    assert_eq!(graph.pin(cell.d).net, graph.net_id("d").unwrap());
    assert_eq!(
        graph.pin(cell.d).sink,
        dft_atpg::fault::Sink::PseudoPrimaryOutput(id)
    );
}

#[test]
fn invalid_syntax_and_connections_are_rejected() {
    // Provenance: original construction. Each edit breaks one rule in a
    // small otherwise valid buffer module.
    for (statement, reason) in [
        ("OTHER u (.A(a[0]), .Y(y));", "unsupported cell `OTHER`"),
        ("BUF u (.I(a[0]), .Y(y));", "unknown pin `I`"),
        ("BUF u (.A(a[0]));", "missing pin `Y`"),
        ("AND u (.Y(y), .A(a[0]));", "missing pin `B`"),
        ("BUF u (.A(a[0]), .A(a[1]), .Y(y));", "repeated pin `A`"),
        ("BUF u (.A(a[2]), .Y(y));", "bit 2 outside"),
        ("assign y = a;", "requires a bit select"),
        ("assign y = z;", "undeclared net `z`"),
        ("assign y[0] = a[1];", "bit select on scalar"),
        ("assign y = a[1] & a[0];", "expected `;`"),
        ("assign y = 1'bx;", "expected an identifier"),
        ("assign 1'b0 = a[1];", "expected an identifier"),
        ("BUF u (a[0],y);", "expected `.`"),
        ("always @* y = a[0];", "expected an identifier"),
        (
            "BUF u (.A(a[1]), .Y(y)); endmodule module next();",
            "after endmodule",
        ),
        ("/* unfinished", "unterminated block comment"),
    ] {
        let source = format!("module m(a,y); input [1:0] a; output y;\n{statement}\nendmodule");
        let error = parse_verilog(&source).unwrap_err().to_string();
        assert!(
            error.contains(reason),
            "{statement} => {error}, expected {reason}"
        );
    }
}

#[test]
fn port_declarations_names_and_expansion_limits_are_checked() {
    for (source, reason) in [
        ("module m(x,x); input x; endmodule", "repeated port"),
        ("module m(x); wire x; endmodule", "no direction"),
        (
            "module m(); input x; endmodule",
            "missing from module header",
        ),
        (
            "module m(x); wire x; input [1:0] x; endmodule",
            "conflicting declaration",
        ),
        (
            "module m(x); input x; output x; endmodule",
            "conflicting declaration",
        ),
        (
            "module m(x); input x; TIE0 x(.Y(x)); endmodule",
            "already in use",
        ),
        (
            "module m(); wire a,b; TIE0 x(.Y(a)); TIE1 x(.Y(b)); endmodule",
            "already in use",
        ),
        (
            "module m(); wire [0:4294967295] x; endmodule",
            "declared net bits",
        ),
        (
            "module m(); wire [0:4294967296] x; endmodule",
            "decimal index",
        ),
        (
            "module m(); wire always; endmodule",
            "expected an identifier",
        ),
        ("module m();\n\u{03bb}\nendmodule", "2:1:"),
        (
            "module m();\r\n// logic follows\rBAD u();\r\nendmodule",
            "unsupported cell `BAD`",
        ),
    ] {
        let error = parse_verilog(source).unwrap_err().to_string();
        assert!(error.contains(reason), "{source} => {error}");
    }
    let escaped = parse_verilog(r"module m(\wire ); input \wire ; endmodule").unwrap();
    assert_eq!(escaped.net_name(escaped.primary_inputs()[0]), "wire");
}

#[test]
fn graph_validation_preserves_connectivity_errors() {
    use dft_atpg::fault::{NetlistError, VerilogError};
    let error = parse_verilog("module m(y); output y; TIE1 p(.Y(y)); TIE0 q(.Y(y)); endmodule")
        .unwrap_err();
    assert!(
        matches!(error, VerilogError::Netlist(NetlistError::MultipleDrivers { net, .. }) if net == "y")
    );
    let error = parse_verilog("module m(y); output y; endmodule").unwrap_err();
    assert!(
        matches!(error, VerilogError::Netlist(NetlistError::UndrivenNet { net, .. }) if net == "y")
    );
    let error = parse_verilog("module m(y); output y; NOT g(.A(y),.Y(y)); endmodule").unwrap_err();
    assert!(matches!(
        error,
        VerilogError::Netlist(NetlistError::CombinationalCycle { .. })
    ));
}
