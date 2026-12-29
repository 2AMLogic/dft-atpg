//! The mapped structural Verilog reader for sequential designs, layered over
//! [`parse_verilog`] and [`DesignBuilder`].
//!
//! # The supported subset
//!
//! The module syntax and the combinational cells are those of
//! [`fault`](crate::fault::parse_verilog)'s mapped subset. To it this reader
//! adds these clocked gate-level flip-flops, connected by named pins:
//!
//! | Cell | Pins | Behaviour |
//! |---|---|---|
//! | `DFF`, `\$_DFF_P_` | `C`, `D`, `Q` | rising edge |
//! | `DFF_N`, `\$_DFF_N_` | `C`, `D`, `Q` | falling edge |
//! | `SDFF`, `\$_SDFF_PP0_` | `C`, `R`, `D`, `Q` | rising edge, synchronous reset to 0 |
//! | `SDFF1`, `\$_SDFF_PP1_` | `C`, `R`, `D`, `Q` | rising edge, synchronous reset to 1 |
//! | `DFFR`, `ADFF`, `\$_DFF_PP0_` | `C`, `R`, `D`, `Q` | rising edge, asynchronous reset to 0 |
//! | `DFFS`, `ADFF1`, `\$_DFF_PP1_` | `C`, `R`, `D`, `Q` | rising edge, asynchronous reset to 1 |
//!
//! Reading a design says nothing about whether it can be scanned:
//! [`Design::drc`] refuses falling edges, asynchronous resets and every name
//! that is not a plain identifier, which includes vector bits and constants.
//!
//! Combinational modules (and modules pre-cut with `DFT_SCAN`) pass straight
//! to [`parse_verilog`]. A module with flip-flops is lowered to `DFT_SCAN`
//! cuts for structural validation and then assembled into a [`Design`]
//! carrying each flip-flop's clock edge and reset. The flip-flops are found
//! among the tokens of [`tokenize_verilog`], the lexer [`parse_verilog`]
//! reads, so both agree on what is lexable.

use super::{Clock, ClockEdge, Design, DesignBuilder, Reset};
use crate::fault::{parse_verilog, tokenize_verilog, NetId, Netlist, VerilogToken};

/// Parsed structural Verilog module: either a clocked sequential [`Design`]
/// eligible for scan DRC and chain stitching, or a combinational / pre-cut
/// [`Netlist`].
pub enum ParsedModule {
    Sequential(Design),
    Combinational {
        module: String,
        netlist: Netlist,
        pre_cut_scan: bool,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ResetSpec {
    None,
    Sync { value: bool },
    Async { value: bool },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct DffSpec {
    edge: ClockEdge,
    reset: ResetSpec,
}

impl DffSpec {
    fn from_cell(name: &str) -> Option<Self> {
        match name {
            "DFF" | "$_DFF_P_" => Some(Self {
                edge: ClockEdge::Rising,
                reset: ResetSpec::None,
            }),
            "DFF_N" | "$_DFF_N_" => Some(Self {
                edge: ClockEdge::Falling,
                reset: ResetSpec::None,
            }),
            "SDFF" | "$_SDFF_PP0_" => Some(Self {
                edge: ClockEdge::Rising,
                reset: ResetSpec::Sync { value: false },
            }),
            "SDFF1" | "$_SDFF_PP1_" => Some(Self {
                edge: ClockEdge::Rising,
                reset: ResetSpec::Sync { value: true },
            }),
            "DFFR" | "ADFF" | "$_DFF_PP0_" => Some(Self {
                edge: ClockEdge::Rising,
                reset: ResetSpec::Async { value: false },
            }),
            "DFFS" | "ADFF1" | "$_DFF_PP1_" => Some(Self {
                edge: ClockEdge::Rising,
                reset: ResetSpec::Async { value: true },
            }),
            _ => None,
        }
    }

    fn needs_reset(self) -> bool {
        !matches!(self.reset, ResetSpec::None)
    }
}

/// Returns `true` if the core lexer read `text` as an identifier: a simple
/// one, or an escaped one, whose token begins with a backslash.
fn is_ident(text: &str) -> bool {
    text.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_' || c == '\\')
}

/// The name a token spells: an escaped identifier loses its backslash,
/// which is not part of the name.
fn token_name(text: &str) -> &str {
    text.strip_prefix('\\').unwrap_or(text)
}

struct NetRef {
    name: String,
    line: usize,
    col: usize,
}

struct LoweredDff {
    name: String,
    spec: DffSpec,
    clock: NetRef,
    reset: Option<NetRef>,
}

struct Replacement {
    start: usize,
    end: usize,
    text: String,
}

/// Parses a mapped structural Verilog module into a [`ParsedModule`].
pub fn parse_structural_module(source: &str) -> Result<ParsedModule, String> {
    let tokens = tokenize_verilog(source).map_err(|e| e.to_string())?;

    let Some(module_name) = extract_module_name(&tokens) else {
        // The core parser requires the same header, so it rejects this source.
        let error = parse_verilog(source).expect_err("source has no module header");
        return Err(error.to_string());
    };

    let (dffs, replacements, saw_raw_scan) = scan_dff_instances(source, &tokens, &module_name)?;
    if dffs.is_empty() {
        let netlist = parse_verilog(source).map_err(|e| e.to_string())?;
        return Ok(ParsedModule::Combinational {
            module: module_name,
            pre_cut_scan: netlist.num_scan_cells() > 0,
            netlist,
        });
    }

    if saw_raw_scan {
        return Err(
            "1:1: cannot mix unclocked `DFT_SCAN` cuts with clocked flip-flop cells in one module"
                .to_owned(),
        );
    }

    let mut rewritten = String::with_capacity(source.len() + 64);
    let mut cursor = 0;
    for rep in &replacements {
        rewritten.push_str(&source[cursor..rep.start]);
        rewritten.push_str(&rep.text);
        cursor = rep.end;
    }
    rewritten.push_str(&source[cursor..]);

    let netlist = parse_verilog(&rewritten).map_err(|e| e.to_string())?;
    debug_assert_eq!(netlist.num_scan_cells(), dffs.len());

    let mut builder = DesignBuilder::new(&module_name);
    let mapped_nets: Vec<NetId> = netlist
        .nets()
        .map(|id| builder.net(netlist.net_name(id)))
        .collect();

    for &pi in netlist.primary_inputs() {
        builder.add_primary_input(mapped_nets[pi.index()]);
    }
    for &po_pin in netlist.primary_outputs() {
        let po_net = netlist.pin(po_pin).net;
        builder.add_primary_output(mapped_nets[po_net.index()]);
    }
    for gate_id in netlist.gates() {
        let gate = netlist.gate(gate_id);
        let inputs: Vec<NetId> = gate
            .inputs()
            .iter()
            .map(|&n| mapped_nets[n.index()])
            .collect();
        builder.add_gate(gate.kind(), mapped_nets[gate.output().index()], &inputs);
    }

    let mapped_net = |r: &NetRef, pin: &str, inst: &str| {
        let id = netlist.net_id(&r.name).ok_or_else(|| {
            format!(
                "{}:{}: undeclared net `{}` on pin `{pin}` of `{inst}`",
                r.line, r.col, r.name
            )
        })?;
        Ok::<NetId, String>(mapped_nets[id.index()])
    };

    for (cell_id, dff) in netlist.scan_cells().zip(&dffs) {
        let clock = Clock {
            net: mapped_net(&dff.clock, "C", &dff.name)?,
            edge: dff.spec.edge,
        };
        let reset_net = dff
            .reset
            .as_ref()
            .map(|r| mapped_net(r, "R", &dff.name))
            .transpose()?;
        let reset = match (dff.spec.reset, reset_net) {
            (ResetSpec::None, _) => Reset::None,
            (ResetSpec::Sync { value }, Some(net)) => Reset::Synchronous { net, value },
            (ResetSpec::Async { value }, Some(net)) => Reset::Asynchronous { net, value },
            (_, None) => unreachable!("validated pin R presence"),
        };

        let cell = netlist.scan_cell(cell_id);
        let q = mapped_nets[cell.q.index()];
        let d = mapped_nets[netlist.pin(cell.d).net.index()];
        builder.add_flip_flop(&dff.name, d, q, clock, reset);
    }

    let design = builder.build().map_err(|e| e.to_string())?;
    Ok(ParsedModule::Sequential(design))
}

fn extract_module_name(tokens: &[VerilogToken<'_>]) -> Option<String> {
    if tokens.len() < 2 {
        return None;
    }
    if tokens[0].text == "module" && is_ident(tokens[1].text) {
        Some(token_name(tokens[1].text).to_owned())
    } else {
        None
    }
}

fn scan_dff_instances<'a>(
    source: &'a str,
    tokens: &[VerilogToken<'a>],
    module_name: &str,
) -> Result<(Vec<LoweredDff>, Vec<Replacement>, bool), String> {
    let mut dffs = Vec::new();
    let mut replacements = Vec::new();
    let mut saw_raw_scan = false;

    // Advance past `module <name> (...) ;`.
    let mut idx = 0;
    while idx < tokens.len() && tokens[idx].text != ";" {
        idx += 1;
    }
    if idx < tokens.len() {
        idx += 1;
    }

    while idx < tokens.len() {
        let first = &tokens[idx];
        if first.text == "endmodule" {
            break;
        }
        if matches!(first.text, "input" | "output" | "wire" | "assign") {
            while idx < tokens.len() && tokens[idx].text != ";" {
                idx += 1;
            }
            if idx < tokens.len() {
                idx += 1;
            }
            continue;
        }

        let cell = token_name(first.text);
        if cell != module_name {
            if cell == "DFT_SCAN" {
                saw_raw_scan = true;
            }
            if let Some(spec) = DffSpec::from_cell(cell) {
                let (dff, rep, next_idx) = parse_one_dff(source, tokens, idx, spec)?;
                dffs.push(dff);
                replacements.push(rep);
                idx = next_idx;
                continue;
            }
        }

        while idx < tokens.len() && tokens[idx].text != ";" {
            idx += 1;
        }
        if idx < tokens.len() {
            idx += 1;
        }
    }

    Ok((dffs, replacements, saw_raw_scan))
}

fn parse_one_dff<'a>(
    source: &'a str,
    tokens: &[VerilogToken<'a>],
    start_idx: usize,
    spec: DffSpec,
) -> Result<(LoweredDff, Replacement, usize), String> {
    let cell_tok = &tokens[start_idx];
    let err_at = |tok: VerilogToken<'_>, msg: String| format!("{}:{}: {msg}", tok.line, tok.column);

    let Some(inst_tok) = tokens.get(start_idx + 1) else {
        return Err(err_at(*cell_tok, "expected flip-flop instance name".into()));
    };
    if !is_ident(inst_tok.text) {
        return Err(err_at(*inst_tok, "expected flip-flop instance name".into()));
    }

    let Some(open_tok) = tokens.get(start_idx + 2) else {
        return Err(err_at(*inst_tok, "expected `(` after instance name".into()));
    };
    if open_tok.text != "(" {
        return Err(err_at(*open_tok, "expected `(` after instance name".into()));
    }

    let repeated = |pin_tok: VerilogToken<'_>| {
        let (pin, inst) = (token_name(pin_tok.text), token_name(inst_tok.text));
        err_at(pin_tok, format!("repeated pin `{pin}` on `{inst}`"))
    };

    let mut idx = start_idx + 3;
    let mut pin_c: Option<NetRef> = None;
    let mut pin_r: Option<NetRef> = None;
    let mut pin_d_raw: Option<&'a str> = None;
    let mut pin_q_raw: Option<&'a str> = None;

    if tokens.get(idx).map(|t| t.text) != Some(")") {
        loop {
            let dot = tokens
                .get(idx)
                .ok_or_else(|| err_at(*cell_tok, "unterminated port list".into()))?;
            if dot.text != "." {
                return Err(err_at(*dot, "expected `.` for named pin connection".into()));
            }
            let pin_tok = tokens
                .get(idx + 1)
                .ok_or_else(|| err_at(*dot, "expected pin name".into()))?;
            if !is_ident(pin_tok.text) {
                return Err(err_at(*pin_tok, "expected pin name".into()));
            }
            let lparen = tokens
                .get(idx + 2)
                .ok_or_else(|| err_at(*pin_tok, "expected `(`".into()))?;
            if lparen.text != "(" {
                return Err(err_at(*lparen, "expected `(`".into()));
            }

            let expr_first = idx + 3;
            let mut cursor = expr_first;
            let mut depth = 1usize;
            while cursor < tokens.len() && depth > 0 {
                match tokens[cursor].text {
                    "(" => depth += 1,
                    ")" => {
                        depth -= 1;
                        if depth == 0 {
                            break;
                        }
                    }
                    _ => {}
                }
                cursor += 1;
            }
            if depth != 0 || cursor >= tokens.len() {
                return Err(err_at(*lparen, "unclosed pin connection `(`".into()));
            }
            let expr_tokens = &tokens[expr_first..cursor];
            if expr_tokens.is_empty() {
                return Err(err_at(
                    *pin_tok,
                    format!("pin `{}` connection is empty", token_name(pin_tok.text)),
                ));
            }
            let last = &expr_tokens[expr_tokens.len() - 1];
            let raw_slice = &source[expr_tokens[0].offset..last.offset + last.text.len()];

            match token_name(pin_tok.text) {
                "C" => {
                    if pin_c.is_some() {
                        return Err(repeated(*pin_tok));
                    }
                    pin_c = Some(parse_one_bit_net_ref(expr_tokens, "C")?);
                }
                "R" if spec.needs_reset() => {
                    if pin_r.is_some() {
                        return Err(repeated(*pin_tok));
                    }
                    pin_r = Some(parse_one_bit_net_ref(expr_tokens, "R")?);
                }
                "D" => {
                    if pin_d_raw.replace(raw_slice).is_some() {
                        return Err(repeated(*pin_tok));
                    }
                }
                "Q" => {
                    if pin_q_raw.replace(raw_slice).is_some() {
                        return Err(repeated(*pin_tok));
                    }
                }
                other => {
                    return Err(err_at(
                        *pin_tok,
                        format!("unknown pin `{other}` on `{}`", token_name(cell_tok.text)),
                    ));
                }
            }

            idx = cursor + 1;
            match tokens.get(idx).map(|t| t.text) {
                Some(",") => idx += 1,
                Some(")") => break,
                Some(_) => {
                    return Err(err_at(
                        tokens[idx],
                        "expected `,` or `)` after pin connection".into(),
                    ))
                }
                None => return Err(err_at(*cell_tok, "unterminated cell instance".into())),
            }
        }
    }

    let close_paren = &tokens[idx];
    let semi = tokens
        .get(idx + 1)
        .ok_or_else(|| err_at(*close_paren, "expected `;`".into()))?;
    if semi.text != ";" {
        return Err(err_at(
            *semi,
            "expected `;` after flip-flop instance".into(),
        ));
    }

    let missing = |pin: &str| {
        err_at(
            *close_paren,
            format!("missing pin `{pin}` on `{}`", token_name(inst_tok.text)),
        )
    };
    let clock = pin_c.ok_or_else(|| missing("C"))?;
    let reset = if spec.needs_reset() {
        Some(pin_r.ok_or_else(|| missing("R"))?)
    } else {
        None
    };
    let d_raw = pin_d_raw.ok_or_else(|| missing("D"))?;
    let q_raw = pin_q_raw.ok_or_else(|| missing("Q"))?;

    let span_start = cell_tok.offset;
    let span_end = semi.offset + semi.text.len();
    let newlines = source[span_start..span_end]
        .bytes()
        .filter(|&b| b == b'\n')
        .count();

    let inst_spelling = if inst_tok.text.starts_with('\\') {
        format!("{} ", inst_tok.text)
    } else {
        inst_tok.text.to_owned()
    };
    let mut replacement = format!("DFT_SCAN {inst_spelling} (.D({d_raw}), .Q({q_raw}));");
    for _ in 0..newlines {
        replacement.push('\n');
    }

    Ok((
        LoweredDff {
            name: token_name(inst_tok.text).to_owned(),
            spec,
            clock,
            reset,
        },
        Replacement {
            start: span_start,
            end: span_end,
            text: replacement,
        },
        idx + 2,
    ))
}

fn parse_one_bit_net_ref(
    expr_tokens: &[VerilogToken<'_>],
    pin_name: &str,
) -> Result<NetRef, String> {
    let first = &expr_tokens[0];
    if expr_tokens.len() == 1 && is_ident(first.text) {
        return Ok(NetRef {
            name: token_name(first.text).to_owned(),
            line: first.line,
            col: first.column,
        });
    }
    if expr_tokens.len() == 4
        && is_ident(first.text)
        && expr_tokens[1].text == "["
        && expr_tokens[2].text.bytes().all(|b| b.is_ascii_digit())
        && expr_tokens[3].text == "]"
    {
        return Ok(NetRef {
            name: format!("{}[{}]", token_name(first.text), expr_tokens[2].text),
            line: first.line,
            col: first.column,
        });
    }
    Err(format!(
        "{}:{}: pin `{pin_name}` requires a 1-bit declared net",
        first.line, first.column
    ))
}

#[cfg(test)]
mod tests {
    use super::parse_structural_module;

    /// Parses a module holding one flip-flop instance `ff` on line 5.
    fn error_for(cell: &str, pins: &str) -> String {
        let source = format!(
            "module m (clk, rst, d, q);\n\
             input clk, rst, d;\n\
             output q;\n\
             \n  {cell} ff ({pins});\n\
             endmodule\n"
        );
        match parse_structural_module(&source) {
            Ok(_) => panic!("expected an error for:\n{source}"),
            Err(e) => e,
        }
    }

    #[test]
    fn source_without_a_module_header_reports_the_core_parser_error() {
        for source in ["", "module", "wire a;", "module ( a );\nendmodule\n"] {
            let expected = crate::fault::parse_verilog(source)
                .expect_err(source)
                .to_string();
            assert_eq!(parse_structural_module(source).err(), Some(expected));
        }
    }

    #[test]
    fn repeated_pin_messages() {
        assert_eq!(
            error_for("DFF", ".C(clk), .C(clk), .D(d), .Q(q)"),
            "5:21: repeated pin `C` on `ff`"
        );
        assert_eq!(
            error_for("SDFF", ".R(rst), .R(rst), .C(clk), .D(d), .Q(q)"),
            "5:22: repeated pin `R` on `ff`"
        );
        assert_eq!(
            error_for("DFF", ".D(d), .D(d), .C(clk), .Q(q)"),
            "5:19: repeated pin `D` on `ff`"
        );
        assert_eq!(
            error_for("DFF", ".Q(q), .Q(q), .C(clk), .D(d)"),
            "5:19: repeated pin `Q` on `ff`"
        );
    }

    #[test]
    fn repeated_pin_is_reported_before_a_bad_expression() {
        assert_eq!(
            error_for("DFF", ".C(clk), .C(a b), .D(d), .Q(q)"),
            "5:21: repeated pin `C` on `ff`"
        );
        assert_eq!(
            error_for("SDFF", ".R(rst), .R(a b), .C(clk), .D(d), .Q(q)"),
            "5:22: repeated pin `R` on `ff`"
        );
    }

    #[test]
    fn reset_pin_on_a_cell_without_reset_is_unknown() {
        assert_eq!(
            error_for("DFF", ".C(clk), .R(rst), .D(d), .Q(q)"),
            "5:21: unknown pin `R` on `DFF`"
        );
    }

    #[test]
    fn undeclared_net_messages() {
        assert_eq!(
            error_for("DFF", ".C(nope), .D(d), .Q(q)"),
            "5:14: undeclared net `nope` on pin `C` of `ff`"
        );
        assert_eq!(
            error_for("SDFF", ".C(clk), .R(nope), .D(d), .Q(q)"),
            "5:24: undeclared net `nope` on pin `R` of `ff`"
        );
        assert_eq!(
            error_for("DFFR", ".C(clk), .R(nope), .D(d), .Q(q)"),
            "5:24: undeclared net `nope` on pin `R` of `ff`"
        );
    }

    #[test]
    fn undeclared_clock_is_reported_before_undeclared_reset() {
        assert_eq!(
            error_for("SDFF", ".R(nor), .C(noc), .D(d), .Q(q)"),
            "5:24: undeclared net `noc` on pin `C` of `ff`"
        );
    }
}
