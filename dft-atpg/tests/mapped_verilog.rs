//! Provenance: original construction. The half adder implements sum and carry
//! directly. In the second circuit, two branches of a select signal reconverge
//! at a mux. Each reference graph below is wired by hand.

use dft_atpg::fault::{parse_verilog, tokenize_verilog, GateKind, Netlist, NetlistBuilder};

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
        (
            "assign y = a;",
            "width mismatch: 1-bit left-hand side, 2-bit right-hand side",
        ),
        ("assign y = z;", "undeclared net `z`"),
        ("assign y[0] = a[1];", "bit select on scalar"),
        ("assign y = a[1] & a[0];", "expected `;`"),
        ("assign y = 1'bx;", "constant has an `x` digit"),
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

#[test]
fn tokens_carry_their_text_offset_line_and_byte_column() {
    // Provenance: original construction. One module whose white space and
    // comments hold a form feed, a non-ASCII letter and each kind of line
    // break, so that every position below is counted by hand.
    let source = "module m(a,\u{c}b); // caf\u{e9}\r\n  /* c\r\nomment */ wire a;\r  UNKNOWN \u{fc} ();\nendmodule";
    let tokens: Vec<_> = tokenize_verilog(source)
        .unwrap()
        .iter()
        .map(|token| (token.text, token.offset, token.line, token.column))
        .collect();
    assert_eq!(
        tokens,
        [
            ("module", 0, 1, 1),
            ("m", 7, 1, 8),
            ("(", 8, 1, 9),
            ("a", 9, 1, 10),
            (",", 10, 1, 11),
            ("b", 12, 1, 13),
            (")", 13, 1, 14),
            (";", 14, 1, 15),
            ("wire", 44, 3, 11),
            ("a", 49, 3, 16),
            (";", 50, 3, 17),
            ("UNKNOWN", 54, 4, 3),
            ("\u{fc}", 62, 4, 11),
            ("(", 65, 4, 14),
            (")", 66, 4, 15),
            (";", 67, 4, 16),
            ("endmodule", 69, 5, 1),
        ]
    );
    // The error `parse_verilog` reports at a token starts with that token's position.
    assert_eq!(
        parse_verilog(source).unwrap_err().to_string(),
        "4:3: unsupported cell `UNKNOWN`"
    );
    let escaped: Vec<_> = tokenize_verilog(r"\$_NOT_ \k.c (")
        .unwrap()
        .iter()
        .map(|token| token.text)
        .collect();
    assert_eq!(escaped, [r"\$_NOT_", r"\k.c", "("]);
    assert_eq!(
        tokenize_verilog("module m(); /* open")
            .unwrap_err()
            .to_string(),
        "1:13: unterminated block comment"
    );
    let huge = " ".repeat(16 * 1024 * 1024 + 1);
    for error in [
        tokenize_verilog(&huge).unwrap_err(),
        parse_verilog(&huge).unwrap_err(),
    ] {
        assert_eq!(error.to_string(), "1:1: module source exceeds 16 MiB");
    }
}

#[test]
fn one_bit_constants_in_every_base_share_one_tie_per_value() {
    // Provenance: original construction. Each bit of `y` is assigned one
    // spelling of a one-bit constant: one for the upper four bits and zero
    // for the lower four, in binary, octal, decimal and hexadecimal, with
    // the base letter in either case. The reference wires every bit to the
    // single driver of its value.
    let parsed = parse_verilog(
        r"
        module bases(y);
        output [7:0] y;
        assign y[7] = 1'b1; assign y[6] = 1'o1; assign y[5] = 1'd1; assign y[4] = 1'h1;
        assign y[3] = 1'B0; assign y[2] = 1'O0; assign y[1] = 1'D0; assign y[0] = 1'H0;
        endmodule",
    )
    .unwrap();
    let mut graph = NetlistBuilder::new();
    let [low, high] = ["1'b0", "1'b1"].map(|n| graph.net(n));
    graph.add_gate(GateKind::Tie0, low, &[]);
    graph.add_gate(GateKind::Tie1, high, &[]);
    for index in (0..8).rev() {
        let bit = graph.net(&format!("y[{index}]"));
        graph.add_primary_output(bit);
        graph.add_gate(GateKind::Buf, bit, &[if index >= 4 { high } else { low }]);
    }
    compare_named_graphs(parsed, graph.build().unwrap());
}

#[test]
fn sized_vector_constants_drive_one_buffer_per_bit() {
    // Provenance: original construction. Each output takes one constant.
    // The expected bits are the value written out by hand in binary, most
    // significant first, which is the order each range is declared in:
    // hexadecimal a is 1010 and C3 is 1100 0011, decimal 37 is 100101,
    // octal 147 is 001 100 111, and decimal 5 in 32 bits is 29 zeros and
    // then 101.
    let parsed = parse_verilog(
        r"
        module wide(c, h, d, o, pad);
        output [3:0] c; output [8:1] h; output [0:5] d; output [8:0] o; output [31:0] pad;
        assign c = 4'ha;
        assign h = 8'HC3;
        assign d = 6'd37;
        assign o = 9'o1_4_7;
        assign pad = 32'd5;
        endmodule",
    )
    .unwrap();
    let mut graph = NetlistBuilder::new();
    let [low, high] = ["1'b0", "1'b1"].map(|n| graph.net(n));
    graph.add_gate(GateKind::Tie0, low, &[]);
    graph.add_gate(GateKind::Tie1, high, &[]);
    let pad = format!("{}101", "0".repeat(29));
    let buses: [(&str, Vec<u32>, &str); 5] = [
        ("c", (0..4).rev().collect(), "1010"),
        ("h", (1..9).rev().collect(), "11000011"),
        ("d", (0..6).collect(), "100101"),
        ("o", (0..9).rev().collect(), "001100111"),
        ("pad", (0..32).rev().collect(), &pad),
    ];
    for (bus, indices, bits) in buses {
        assert_eq!(indices.len(), bits.len());
        for (index, bit) in indices.into_iter().zip(bits.chars()) {
            let net = graph.net(&format!("{bus}[{index}]"));
            graph.add_primary_output(net);
            graph.add_gate(GateKind::Buf, net, &[if bit == '1' { high } else { low }]);
        }
    }
    compare_named_graphs(parsed, graph.build().unwrap());
}

#[test]
fn vectors_part_selects_and_concatenations_map_bit_for_bit() {
    // Provenance: original construction. `a` descends and `u` ascends. Each
    // assignment pairs the two sides left to right, so the wiring below is
    // read off the source one position at a time: `q = a` joins the left
    // ends `q[0]` and `a[3]`, and `r[2:1] = u[1:2]` joins `r[2]` to `u[1]`.
    let parsed = parse_verilog(
        r"
        module route(a, u, p, q, r, s, t);
        input [3:0] a;
        input [0:3] u;
        output [3:0] p;
        output [0:3] q;
        output [3:0] r;
        output [0:3] s;
        output [5:0] t;
        assign p = a;
        assign q = a;
        assign r[2:1] = u[1:2];
        assign {r[3], r[0]} = {u[3], u[0]};
        assign s[0:1] = a[1:0];
        assign {s[3], s[2:2]} = a[3:2];
        assign t = {a[2], 1'h0, u[2:3], a[2], 1'h1};
        endmodule",
    )
    .unwrap();
    let wiring = [
        ("p[3]", "a[3]"),
        ("p[2]", "a[2]"),
        ("p[1]", "a[1]"),
        ("p[0]", "a[0]"),
        ("q[0]", "a[3]"),
        ("q[1]", "a[2]"),
        ("q[2]", "a[1]"),
        ("q[3]", "a[0]"),
        ("r[2]", "u[1]"),
        ("r[1]", "u[2]"),
        ("r[3]", "u[3]"),
        ("r[0]", "u[0]"),
        ("s[0]", "a[1]"),
        ("s[1]", "a[0]"),
        ("s[3]", "a[3]"),
        ("s[2]", "a[2]"),
        ("t[5]", "a[2]"),
        ("t[4]", "1'b0"),
        ("t[3]", "u[2]"),
        ("t[2]", "u[3]"),
        ("t[1]", "a[2]"),
        ("t[0]", "1'b1"),
    ];
    // One buffer per bit, in the order the left-hand sides are written.
    let buffers: Vec<_> = parsed
        .gates()
        .map(|id| parsed.gate(id))
        .filter(|gate| gate.kind() == GateKind::Buf)
        .map(|gate| parsed.net_name(gate.output()))
        .collect();
    assert_eq!(buffers, wiring.map(|(output, _)| output));

    let mut graph = NetlistBuilder::new();
    for input in [
        "a[3]", "a[2]", "a[1]", "a[0]", "u[0]", "u[1]", "u[2]", "u[3]",
    ] {
        let net = graph.net(input);
        graph.add_primary_input(net);
    }
    for (bus, indices) in [
        ("p", [3, 2, 1, 0].as_slice()),
        ("q", &[0, 1, 2, 3]),
        ("r", &[3, 2, 1, 0]),
        ("s", &[0, 1, 2, 3]),
        ("t", &[5, 4, 3, 2, 1, 0]),
    ] {
        for index in indices {
            let net = graph.net(&format!("{bus}[{index}]"));
            graph.add_primary_output(net);
        }
    }
    let [low, high] = ["1'b0", "1'b1"].map(|n| graph.net(n));
    graph.add_gate(GateKind::Tie0, low, &[]);
    graph.add_gate(GateKind::Tie1, high, &[]);
    for (output, input) in wiring {
        let (output, input) = (graph.net(output), graph.net(input));
        graph.add_gate(GateKind::Buf, output, &[input]);
    }
    compare_named_graphs(parsed, graph.build().unwrap());
}

#[test]
fn escaped_bit_names_are_scalar_nets_under_their_own_names() {
    // Provenance: original construction. Every port bit is its own escaped
    // scalar, written in the header in an order no vector would expand to.
    // `\plain ` and `plain` spell one net (IEEE 1364-2005 3.7.1). One XOR
    // and a two-bit assignment from a net and a constant are wired by hand.
    let parsed = parse_verilog(
        r"
        module split(\a[0] , \a[1] , \y[1] , \y[0] , \k.c , plain);
        input \a[0] ;
        wire \a[0] ;
        input \a[1] ;
        output \y[1] , \y[0] ;
        output \k.c ;
        input plain;
        \$_XOR_ \g<1> (.A(\a[1] ), .B(\plain ), .Y(\y[1] ));
        assign { \y[0] , \k.c  } = { \a[0] , 1'h1 };
        endmodule",
    )
    .unwrap();
    let mut graph = NetlistBuilder::new();
    let [a0, a1, y1, y0, kc, plain, high] =
        ["a[0]", "a[1]", "y[1]", "y[0]", "k.c", "plain", "1'b1"].map(|n| graph.net(n));
    for input in [a0, a1, plain] {
        graph.add_primary_input(input);
    }
    for output in [y1, y0, kc] {
        graph.add_primary_output(output);
    }
    graph.add_gate(GateKind::Xor, y1, &[a1, plain]);
    graph.add_gate(GateKind::Tie1, high, &[]);
    graph.add_gate(GateKind::Buf, y0, &[a0]);
    graph.add_gate(GateKind::Buf, kc, &[high]);
    compare_named_graphs(parsed, graph.build().unwrap());

    // Every printable ASCII character other than a blank may be in a name.
    let name: String = (b'!'..=b'~').map(char::from).collect();
    let graph = parse_verilog(&format!("module m(\\{name} ); input \\{name} ; endmodule")).unwrap();
    assert_eq!(graph.net_name(graph.primary_inputs()[0]), name);
}

#[test]
fn cell_pins_take_every_one_bit_form() {
    // Provenance: original construction. Each pin is connected through a
    // different one-bit form: a one-bit part select, a constant in each
    // base, a one-item concatenation and a whole one-bit vector. The
    // reference names the single net each form stands for.
    let parsed = parse_verilog(
        r"
        module pins(a, y);
        input [1:0] a; output [3:0] y; wire [0:0] one;
        AND g0 (.A(a[1:1]), .B(1'h1), .Y(y[3]));
        OR g1 (.A({a[0]}), .B(1'D0), .Y(y[2:2]));
        XOR g2 (.A(1'o1), .B(one), .Y({y[1]}));
        BUF g3 (.A(1'b0), .Y(one[0]));
        assign y[0] = one;
        endmodule",
    )
    .unwrap();
    let mut graph = NetlistBuilder::new();
    let [a1, a0, y3, y2, y1, y0, one, low, high] = [
        "a[1]", "a[0]", "y[3]", "y[2]", "y[1]", "y[0]", "one[0]", "1'b0", "1'b1",
    ]
    .map(|n| graph.net(n));
    graph.add_primary_input(a1);
    graph.add_primary_input(a0);
    for output in [y3, y2, y1, y0] {
        graph.add_primary_output(output);
    }
    graph.add_gate(GateKind::Tie0, low, &[]);
    graph.add_gate(GateKind::Tie1, high, &[]);
    graph.add_gate(GateKind::And, y3, &[a1, high]);
    graph.add_gate(GateKind::Or, y2, &[a0, low]);
    graph.add_gate(GateKind::Xor, y1, &[high, one]);
    graph.add_gate(GateKind::Buf, one, &[low]);
    graph.add_gate(GateKind::Buf, y0, &[one]);
    compare_named_graphs(parsed, graph.build().unwrap());
}

/// Puts `statement` on line 3 of a module with a descending input `a`, an
/// ascending input `u`, a four-bit output `y` and a scalar output `z`.
fn with_statement(statement: &str) -> String {
    format!(
        "module m(a, u, y, z);\n\
         input [3:0] a; input [0:3] u; output [3:0] y; output z;\n\
         {statement}\nendmodule"
    )
}

#[test]
fn mismatched_widths_and_unknown_digits_point_to_the_operand() {
    // Provenance: original construction. Each statement breaks one rule and
    // the expected column is counted by hand to the first character of the
    // operand at fault: the right-hand side of a mismatched assignment, the
    // connection of a pin, or the constant holding the digit.
    for (statement, reason) in [
        (
            "assign y = a[1:0];",
            "3:12: width mismatch: 4-bit left-hand side, 2-bit right-hand side",
        ),
        (
            "assign z = a;",
            "3:12: width mismatch: 1-bit left-hand side, 4-bit right-hand side",
        ),
        (
            "assign y = 3'h7;",
            "3:12: width mismatch: 4-bit left-hand side, 3-bit right-hand side",
        ),
        (
            "assign {z, y[0]} = {a, u};",
            "3:20: width mismatch: 2-bit left-hand side, 8-bit right-hand side",
        ),
        // The size of a constant is compared before any bit is expanded.
        (
            "assign y = 4294967295'h0;",
            "3:12: width mismatch: 4-bit left-hand side, 4294967295-bit right-hand side",
        ),
        (
            "BUF g (.A(a), .Y(z));",
            "3:11: pin `A` needs a 1-bit connection, found 4 bits",
        ),
        (
            "BUF g (.A(a[0]), .Y(y));",
            "3:21: pin `Y` needs a 1-bit connection, found 4 bits",
        ),
        (
            "AND g (.A(a[0]), .B(2'b01), .Y(z));",
            "3:21: pin `B` needs a 1-bit connection, found 2 bits",
        ),
        (
            "assign z = 1'bx;",
            "3:12: constant has an `x` digit; every bit must be 0 or 1",
        ),
        (
            "assign z = 1'hZ;",
            "3:12: constant has a `z` digit; every bit must be 0 or 1",
        ),
        (
            "assign y = 4'b1?01;",
            "3:12: constant has a `z` digit; every bit must be 0 or 1",
        ),
        (
            "assign y = 4'dX;",
            "3:12: constant has an `x` digit; every bit must be 0 or 1",
        ),
        (
            "AND g (.A(1'dx), .B(a[0]), .Y(z));",
            "3:11: constant has an `x` digit; every bit must be 0 or 1",
        ),
        (
            "assign y = {a[3:1], 1'bz};",
            "3:21: constant has a `z` digit; every bit must be 0 or 1",
        ),
    ] {
        let error = parse_verilog(&with_statement(statement)).unwrap_err();
        assert_eq!(error.to_string(), reason, "{statement}");
    }
}

#[test]
fn selects_outside_or_against_a_range_point_to_the_operand() {
    // Provenance: original construction. Each select names a bit `a[3:0]`
    // or `u[0:3]` does not have, or runs against the declared direction.
    // Columns are counted by hand to the name the select follows.
    for (statement, reason) in [
        ("assign z = a[4];", "3:12: bit 4 outside `a[3:0]`"),
        ("assign y[1:0] = u[3:4];", "3:17: bit 4 outside `u[0:3]`"),
        ("assign y[4:3] = a[1:0];", "3:8: bit 4 outside `y[3:0]`"),
        ("NOT g (.A(u[4]), .Y(z));", "3:11: bit 4 outside `u[0:3]`"),
        (
            "assign y[1:0] = a[0:1];",
            "3:17: part select `[0:1]` runs against `a[3:0]`",
        ),
        (
            "assign y[1:0] = u[1:0];",
            "3:17: part select `[1:0]` runs against `u[0:3]`",
        ),
        ("assign z[0:0] = a[0];", "3:8: bit select on scalar `z`"),
        ("assign z = b;", "3:12: undeclared net `b`"),
    ] {
        let error = parse_verilog(&with_statement(statement)).unwrap_err();
        assert_eq!(error.to_string(), reason, "{statement}");
    }
}

#[test]
fn a_second_driver_points_to_the_bit_driven_twice() {
    // Provenance: original construction. Each case drives one bit from two
    // places: twice in one concatenation, from two assignments, from a cell
    // and an assignment in either order, from a scan cell, from two cells,
    // or on an input port. The column is counted by hand to the operand
    // holding the second driver.
    for (statement, reason) in [
        (
            "assign {y[3:2], y[2:1]} = a;",
            "3:17: `y[2]` already has a driver",
        ),
        (
            "assign z = a[0]; assign z = a[1];",
            "3:25: `z` already has a driver",
        ),
        (
            "NOT g (.A(a[0]), .Y(z)); assign z = a[1];",
            "3:33: `z` already has a driver",
        ),
        (
            "assign y = a; NOT g (.A(a[0]), .Y(y[1]));",
            "3:35: `y[1]` already has a driver",
        ),
        (
            "DFT_SCAN s (.D(a[0]), .Q(z)); assign z = a[1];",
            "3:38: `z` already has a driver",
        ),
        (
            "TIE1 p (.Y(z)); TIE0 q (.Y(z));",
            "3:28: `z` already has a driver",
        ),
        ("assign a[0] = z;", "3:8: `a[0]` already has a driver"),
    ] {
        let error = parse_verilog(&with_statement(statement)).unwrap_err();
        assert_eq!(error.to_string(), reason, "{statement}");
    }
    // An input declared after its net was driven is the second driver.
    let late = "module m(a);\nwire a;\nTIE0 t (.Y(a));\ninput a;\nendmodule";
    let error = parse_verilog(late).unwrap_err();
    assert_eq!(error.to_string(), "4:7: `a` already has a driver");
}

#[test]
fn two_nets_that_would_share_a_name_are_rejected() {
    // Provenance: original construction. An escaped scalar is spelled like
    // bit 1 of a vector, in either declaration order, and an escaped scalar
    // is spelled like the net of a constant driver, declared before and
    // after the constant is used. Columns are counted by hand to the
    // declaration or constant that asks for the name second.
    for (source, reason) in [
        (
            "module m(a, \\a[1] );\ninput [1:0] a;\ninput \\a[1] ;\nendmodule",
            "3:7: net name `a[1]` is already in use",
        ),
        (
            "module m(a, \\a[1] );\ninput \\a[1] ;\ninput [1:0] a;\nendmodule",
            "3:13: net name `a[1]` is already in use",
        ),
        (
            "module m(y);\noutput y; wire \\1'b1 ;\nassign y = 1'h1;\nendmodule",
            "3:12: constant 1 needs the net name `1'b1`, which is already in use",
        ),
        (
            "module m(y);\noutput y;\nassign y = 1'h0;\nwire \\1'b0 ;\nendmodule",
            "4:6: net name `1'b0` is already in use",
        ),
    ] {
        let error = parse_verilog(source).unwrap_err();
        assert_eq!(error.to_string(), reason, "{source}");
    }
    // An escaped bit name beside a vector of another name is no collision.
    let graph =
        parse_verilog("module m(a, \\b[1] ); input [1:0] a; input \\b[1] ; endmodule").unwrap();
    let names: Vec<_> = graph
        .primary_inputs()
        .iter()
        .map(|&net| graph.net_name(net))
        .collect();
    assert_eq!(names, ["a[1]", "a[0]", "b[1]"]);
    // Nor does an escaped name stand for bit 1 of the vector `a`.
    let error = parse_verilog(&with_statement("assign z = \\a[1] ;")).unwrap_err();
    assert_eq!(error.to_string(), "3:12: undeclared net `a[1]`");
}

#[test]
fn malformed_constants_expressions_and_names_are_rejected() {
    // Provenance: original construction. Each statement holds one constant
    // or expression outside the documented subset; the column is counted by
    // hand to the token at fault.
    for (statement, reason) in [
        (
            "assign z = 5;",
            "3:12: expected a net or a sized constant such as `4'ha`",
        ),
        (
            "assign z = 'h1;",
            "3:12: expected a net or a sized constant such as `4'ha`",
        ),
        (
            "assign z = 0'b0;",
            "3:12: constant size must be a decimal count from 1 to 4294967295",
        ),
        (
            "assign z = 4294967296'b0;",
            "3:12: constant size must be a decimal count from 1 to 4294967295",
        ),
        (
            "assign z = 1'sb1;",
            "3:12: constant base must be `b`, `o`, `d` or `h`",
        ),
        ("assign z = 1'b;", "3:12: constant has no digits"),
        ("assign z = 1'b2;", "3:12: `2` is not a binary digit"),
        ("assign z = 1'o8;", "3:12: `8` is not an octal digit"),
        ("assign z = 1'da;", "3:12: `a` is not a decimal digit"),
        ("assign z = 1'hg;", "3:12: `g` is not a hexadecimal digit"),
        ("assign z = 1'b_1;", "3:12: `_` is not a binary digit"),
        (
            "assign z = 1'h3;",
            "3:12: constant needs 2 bits but its size is 1",
        ),
        (
            "assign y = 4'd16;",
            "3:12: constant needs 5 bits but its size is 4",
        ),
        (
            "assign y = 4'd340282366920938463463374607431768211456;",
            "3:12: decimal constant exceeds 128 bits",
        ),
        (
            "assign y = {a[1:0], {a[3:2]}};",
            "3:21: expected an identifier",
        ),
        ("assign {y[3:1], 1'b0} = a;", "3:17: expected an identifier"),
        (
            "assign y = {2{a[1:0]}};",
            "3:13: expected a net or a sized constant such as `4'ha`",
        ),
        ("assign y = {};", "3:13: expected an identifier"),
    ] {
        let error = parse_verilog(&with_statement(statement)).unwrap_err();
        assert_eq!(error.to_string(), reason, "{statement}");
    }
    for (source, reason) in [
        (
            "module m(\\ );\nendmodule",
            "1:10: escaped identifier has no characters",
        ),
        (
            "module m(\\caf\u{e9} );\nendmodule",
            "1:10: escaped identifier holds a character outside printable ASCII",
        ),
    ] {
        let error = parse_verilog(source).unwrap_err();
        assert_eq!(error.to_string(), reason, "{source}");
    }
    // One operand more than a module can declare bits, on line 3 after
    // `assign y = {` and 262,144 operands of two bytes each.
    let long = with_statement(&format!("assign y = {{{}a}};", "a,".repeat(262_144)));
    let error = parse_verilog(&long).unwrap_err();
    assert_eq!(
        error.to_string(),
        "3:524301: concatenation exceeds 262144 operands"
    );
    // The widest decimal value and a constant wider than its digits.
    let graph = parse_verilog(
        "module m(y); output [129:0] y;\n\
         assign y = 130'd340282366920938463463374607431768211455;\nendmodule",
    )
    .unwrap();
    let driver = |index: u32| {
        let net = graph.net_id(&format!("y[{index}]")).unwrap();
        let dft_atpg::fault::Driver::Gate(buffer) = graph.driver(net) else {
            panic!("y[{index}] is not driven by a gate");
        };
        graph.net_name(graph.gate(buffer).inputs()[0])
    };
    assert_eq!([driver(129), driver(128)], ["1'b0", "1'b0"]);
    assert!((0..128).all(|index| driver(index) == "1'b1"));
}

#[test]
fn names_only_an_escape_can_spell_stop_at_the_scan_check() {
    // Provenance: original construction. An AND of two inputs whose names
    // are not plain identifiers, and a constant output. The copy below adds
    // one flip-flop on its own clock, so the names are all the scan
    // design-rule check can object to. Both exporters take a stitched
    // design, and only `Design::stitch` makes one.
    use dft_atpg::scan::{Clock, DesignBuilder, Diagnostic, Reset};
    let graph = parse_verilog(
        r"
        module names(\a[1] , \k.c , y, one);
        input \a[1] , \k.c ; output y, one;
        AND g (.A(\a[1] ), .B(\k.c ), .Y(y));
        assign one = 1'h1;
        endmodule",
    )
    .unwrap();
    let mut design = DesignBuilder::new("names");
    let nets: Vec<_> = graph
        .nets()
        .map(|net| design.net(graph.net_name(net)))
        .collect();
    for &input in graph.primary_inputs() {
        design.add_primary_input(nets[input.index()]);
    }
    for &pin in graph.primary_outputs() {
        design.add_primary_output(nets[graph.pin(pin).net.index()]);
    }
    for id in graph.gates() {
        let gate = graph.gate(id);
        let inputs: Vec<_> = gate.inputs().iter().map(|net| nets[net.index()]).collect();
        design.add_gate(gate.kind(), nets[gate.output().index()], &inputs);
    }
    let [clk, d, q] = ["clk", "d", "q"].map(|n| design.net(n));
    design.add_primary_input(clk);
    design.add_gate(GateKind::Not, d, &[q]);
    design.add_flip_flop("state", d, q, Clock::rising(clk), Reset::None);
    let Err(refused) = design.build().unwrap().stitch(1) else {
        panic!("a design with names that are not identifiers was stitched");
    };
    let expected = ["a[1]", "k.c", "1'b1"].map(|name| Diagnostic::NotAnIdentifier {
        name: name.to_owned(),
        what: "net",
    });
    assert_eq!(refused.reported(), expected);
}
