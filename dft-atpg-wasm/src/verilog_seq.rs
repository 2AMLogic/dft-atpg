//! Sequential-aware structural Verilog reader layered over
//! [`dft_atpg::fault::parse_verilog`] and [`dft_atpg::scan::DesignBuilder`].
//!
//! Combinational modules (and modules pre-cut with `DFT_SCAN`) pass straight to
//! [`parse_verilog`]. Modules instantiating clocked gate-level flip-flops
//! (`DFF` / `\$_DFF_P_`, `DFF_N` / `\$_DFF_N_`, `SDFF` / `\$_SDFF_PP0_`,
//! `SDFF1` / `\$_SDFF_PP1_`, `DFFR` / `ADFF` / `\$_DFF_PP0_`,
//! `DFFS` / `ADFF1` / `\$_DFF_PP1_`) are lowered to `DFT_SCAN` cuts for
//! structural validation and then assembled into a [`dft_atpg::scan::Design`]
//! carrying each flip-flop's clock edge and synchronous/asynchronous reset.

use dft_atpg::fault::{parse_verilog, NetId, Netlist};
use dft_atpg::scan::{Clock, ClockEdge, Design, DesignBuilder, Reset};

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TokKind {
    Ident,
    Number,
    Punct(char),
}

#[derive(Clone, Debug)]
struct Tok<'a> {
    kind: TokKind,
    raw: &'a str,
    logical: &'a str,
    start: usize,
    end: usize,
    line: usize,
    col: usize,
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
    let tokens = match tokenize(source) {
        Ok(t) => t,
        Err(()) => {
            // Defer lexical edge cases (such as unterminated block comments or
            // non-ASCII bytes) to `parse_verilog` for canonical diagnostics.
            let netlist = parse_verilog(source).map_err(|e| e.to_string())?;
            return Ok(ParsedModule::Combinational {
                module: "top".to_owned(),
                pre_cut_scan: netlist.num_scan_cells() > 0,
                netlist,
            });
        }
    };

    let Some(module_name) = extract_module_name(&tokens) else {
        let netlist = parse_verilog(source).map_err(|e| e.to_string())?;
        return Ok(ParsedModule::Combinational {
            module: "top".to_owned(),
            pre_cut_scan: netlist.num_scan_cells() > 0,
            netlist,
        });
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

    for (cell_id, dff) in netlist.scan_cells().zip(&dffs) {
        let clk_orig = netlist.net_id(&dff.clock.name).ok_or_else(|| {
            format!(
                "{}:{}: undeclared net `{}` on pin `C` of `{}`",
                dff.clock.line, dff.clock.col, dff.clock.name, dff.name
            )
        })?;
        let clock = Clock {
            net: mapped_nets[clk_orig.index()],
            edge: dff.spec.edge,
        };
        let reset = match (&dff.spec.reset, &dff.reset) {
            (ResetSpec::None, _) => Reset::None,
            (ResetSpec::Sync { value }, Some(r_ref)) => {
                let rst_orig = netlist.net_id(&r_ref.name).ok_or_else(|| {
                    format!(
                        "{}:{}: undeclared net `{}` on pin `R` of `{}`",
                        r_ref.line, r_ref.col, r_ref.name, dff.name
                    )
                })?;
                Reset::Synchronous {
                    net: mapped_nets[rst_orig.index()],
                    value: *value,
                }
            }
            (ResetSpec::Async { value }, Some(r_ref)) => {
                let rst_orig = netlist.net_id(&r_ref.name).ok_or_else(|| {
                    format!(
                        "{}:{}: undeclared net `{}` on pin `R` of `{}`",
                        r_ref.line, r_ref.col, r_ref.name, dff.name
                    )
                })?;
                Reset::Asynchronous {
                    net: mapped_nets[rst_orig.index()],
                    value: *value,
                }
            }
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

fn extract_module_name(tokens: &[Tok<'_>]) -> Option<String> {
    if tokens.len() < 2 {
        return None;
    }
    if tokens[0].kind == TokKind::Ident
        && tokens[0].raw == "module"
        && tokens[1].kind == TokKind::Ident
    {
        Some(tokens[1].logical.to_owned())
    } else {
        None
    }
}

fn scan_dff_instances<'a>(
    source: &'a str,
    tokens: &[Tok<'a>],
    module_name: &str,
) -> Result<(Vec<LoweredDff>, Vec<Replacement>, bool), String> {
    let mut dffs = Vec::new();
    let mut replacements = Vec::new();
    let mut saw_raw_scan = false;

    // Advance past `module <name> (...) ;`.
    let mut idx = 0;
    while idx < tokens.len() && tokens[idx].kind != TokKind::Punct(';') {
        idx += 1;
    }
    if idx < tokens.len() {
        idx += 1;
    }

    while idx < tokens.len() {
        let first = &tokens[idx];
        if first.kind == TokKind::Ident && first.raw == "endmodule" {
            break;
        }
        if first.kind == TokKind::Ident
            && matches!(first.raw, "input" | "output" | "wire" | "assign")
        {
            while idx < tokens.len() && tokens[idx].kind != TokKind::Punct(';') {
                idx += 1;
            }
            if idx < tokens.len() {
                idx += 1;
            }
            continue;
        }

        if first.kind == TokKind::Ident && first.logical != module_name {
            if first.logical == "DFT_SCAN" {
                saw_raw_scan = true;
            }
            if let Some(spec) = DffSpec::from_cell(first.logical) {
                let (dff, rep, next_idx) = parse_one_dff(source, tokens, idx, spec)?;
                dffs.push(dff);
                replacements.push(rep);
                idx = next_idx;
                continue;
            }
        }

        while idx < tokens.len() && tokens[idx].kind != TokKind::Punct(';') {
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
    tokens: &[Tok<'a>],
    start_idx: usize,
    spec: DffSpec,
) -> Result<(LoweredDff, Replacement, usize), String> {
    let cell_tok = &tokens[start_idx];
    let err_at = |tok: &Tok<'_>, msg: String| format!("{}:{}: {msg}", tok.line, tok.col);

    let Some(inst_tok) = tokens.get(start_idx + 1) else {
        return Err(err_at(cell_tok, "expected flip-flop instance name".into()));
    };
    if inst_tok.kind != TokKind::Ident {
        return Err(err_at(inst_tok, "expected flip-flop instance name".into()));
    }

    let Some(open_tok) = tokens.get(start_idx + 2) else {
        return Err(err_at(inst_tok, "expected `(` after instance name".into()));
    };
    if open_tok.kind != TokKind::Punct('(') {
        return Err(err_at(open_tok, "expected `(` after instance name".into()));
    }

    let mut idx = start_idx + 3;
    let mut pin_c: Option<NetRef> = None;
    let mut pin_r: Option<NetRef> = None;
    let mut pin_d_raw: Option<&'a str> = None;
    let mut pin_q_raw: Option<&'a str> = None;

    if tokens.get(idx).map(|t| t.kind) != Some(TokKind::Punct(')')) {
        loop {
            let dot = tokens
                .get(idx)
                .ok_or_else(|| err_at(cell_tok, "unterminated port list".into()))?;
            if dot.kind != TokKind::Punct('.') {
                return Err(err_at(dot, "expected `.` for named pin connection".into()));
            }
            let pin_tok = tokens
                .get(idx + 1)
                .ok_or_else(|| err_at(dot, "expected pin name".into()))?;
            if pin_tok.kind != TokKind::Ident {
                return Err(err_at(pin_tok, "expected pin name".into()));
            }
            let lparen = tokens
                .get(idx + 2)
                .ok_or_else(|| err_at(pin_tok, "expected `(`".into()))?;
            if lparen.kind != TokKind::Punct('(') {
                return Err(err_at(lparen, "expected `(`".into()));
            }

            let expr_first = idx + 3;
            let mut cursor = expr_first;
            let mut depth = 1usize;
            while cursor < tokens.len() && depth > 0 {
                match tokens[cursor].kind {
                    TokKind::Punct('(') => depth += 1,
                    TokKind::Punct(')') => {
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
                return Err(err_at(lparen, "unclosed pin connection `(`".into()));
            }
            let expr_tokens = &tokens[expr_first..cursor];
            if expr_tokens.is_empty() {
                return Err(err_at(
                    pin_tok,
                    format!("pin `{}` connection is empty", pin_tok.logical),
                ));
            }
            let raw_slice = &source[expr_tokens[0].start..expr_tokens[expr_tokens.len() - 1].end];

            match pin_tok.logical {
                "C" => {
                    if pin_c.is_some() {
                        return Err(err_at(
                            pin_tok,
                            format!("repeated pin `C` on `{}`", inst_tok.logical),
                        ));
                    }
                    pin_c = Some(parse_one_bit_net_ref(expr_tokens, "C")?);
                }
                "R" if spec.needs_reset() => {
                    if pin_r.is_some() {
                        return Err(err_at(
                            pin_tok,
                            format!("repeated pin `R` on `{}`", inst_tok.logical),
                        ));
                    }
                    pin_r = Some(parse_one_bit_net_ref(expr_tokens, "R")?);
                }
                "D" => {
                    if pin_d_raw.replace(raw_slice).is_some() {
                        return Err(err_at(
                            pin_tok,
                            format!("repeated pin `D` on `{}`", inst_tok.logical),
                        ));
                    }
                }
                "Q" => {
                    if pin_q_raw.replace(raw_slice).is_some() {
                        return Err(err_at(
                            pin_tok,
                            format!("repeated pin `Q` on `{}`", inst_tok.logical),
                        ));
                    }
                }
                other => {
                    return Err(err_at(
                        pin_tok,
                        format!("unknown pin `{other}` on `{}`", cell_tok.logical),
                    ));
                }
            }

            idx = cursor + 1;
            match tokens.get(idx).map(|t| t.kind) {
                Some(TokKind::Punct(',')) => idx += 1,
                Some(TokKind::Punct(')')) => break,
                Some(_) => {
                    return Err(err_at(
                        &tokens[idx],
                        "expected `,` or `)` after pin connection".into(),
                    ))
                }
                None => return Err(err_at(cell_tok, "unterminated cell instance".into())),
            }
        }
    }

    let close_paren = &tokens[idx];
    let semi = tokens
        .get(idx + 1)
        .ok_or_else(|| err_at(close_paren, "expected `;`".into()))?;
    if semi.kind != TokKind::Punct(';') {
        return Err(err_at(semi, "expected `;` after flip-flop instance".into()));
    }

    let missing = |pin: &str| {
        err_at(
            close_paren,
            format!("missing pin `{pin}` on `{}`", inst_tok.logical),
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

    let span_start = cell_tok.start;
    let span_end = semi.end;
    let newlines = source[span_start..span_end]
        .bytes()
        .filter(|&b| b == b'\n')
        .count();

    let inst_spelling = if inst_tok.raw.starts_with('\\') {
        format!("{} ", inst_tok.raw)
    } else {
        inst_tok.raw.to_owned()
    };
    let mut replacement = format!("DFT_SCAN {inst_spelling} (.D({d_raw}), .Q({q_raw}));");
    for _ in 0..newlines {
        replacement.push('\n');
    }

    Ok((
        LoweredDff {
            name: inst_tok.logical.to_owned(),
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

fn parse_one_bit_net_ref(expr_tokens: &[Tok<'_>], pin_name: &str) -> Result<NetRef, String> {
    let first = &expr_tokens[0];
    if expr_tokens.len() == 1 && first.kind == TokKind::Ident {
        return Ok(NetRef {
            name: first.logical.to_owned(),
            line: first.line,
            col: first.col,
        });
    }
    if expr_tokens.len() == 4
        && first.kind == TokKind::Ident
        && expr_tokens[1].kind == TokKind::Punct('[')
        && expr_tokens[2].kind == TokKind::Number
        && expr_tokens[2].raw.bytes().all(|b| b.is_ascii_digit())
        && expr_tokens[3].kind == TokKind::Punct(']')
    {
        return Ok(NetRef {
            name: format!("{}[{}]", first.logical, expr_tokens[2].raw),
            line: first.line,
            col: first.col,
        });
    }
    Err(format!(
        "{}:{}: pin `{pin_name}` requires a 1-bit declared net",
        first.line, first.col
    ))
}

fn tokenize(source: &str) -> Result<Vec<Tok<'_>>, ()> {
    if !source.is_ascii() {
        return Err(());
    }
    let bytes = source.as_bytes();
    let mut tokens = Vec::new();
    let mut i = 0usize;
    let mut line = 1usize;
    let mut col = 1usize;

    let advance_newline = |i: &mut usize, line: &mut usize, col: &mut usize| {
        if bytes[*i] == b'\r' {
            *i += 1;
            if *i < bytes.len() && bytes[*i] == b'\n' {
                *i += 1;
            }
        } else {
            *i += 1;
        }
        *line += 1;
        *col = 1;
    };

    while i < bytes.len() {
        let b = bytes[i];
        if b == b' ' || b == b'\t' {
            i += 1;
            col += 1;
            continue;
        }
        if b == b'\n' || b == b'\r' {
            advance_newline(&mut i, &mut line, &mut col);
            continue;
        }
        if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'/' {
            i += 2;
            col += 2;
            while i < bytes.len() && bytes[i] != b'\n' && bytes[i] != b'\r' {
                i += 1;
                col += 1;
            }
            continue;
        }
        if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'*' {
            i += 2;
            col += 2;
            let mut closed = false;
            while i < bytes.len() {
                if bytes[i] == b'*' && i + 1 < bytes.len() && bytes[i + 1] == b'/' {
                    i += 2;
                    col += 2;
                    closed = true;
                    break;
                }
                if bytes[i] == b'\n' || bytes[i] == b'\r' {
                    advance_newline(&mut i, &mut line, &mut col);
                } else {
                    i += 1;
                    col += 1;
                }
            }
            if !closed {
                return Err(());
            }
            continue;
        }
        if b == b'\\' {
            let start = i;
            let tok_line = line;
            let tok_col = col;
            i += 1;
            col += 1;
            while i < bytes.len() && !matches!(bytes[i], b' ' | b'\t' | b'\r' | b'\n') {
                if !bytes[i].is_ascii_graphic() {
                    return Err(());
                }
                i += 1;
                col += 1;
            }
            if i == start + 1 {
                return Err(());
            }
            tokens.push(Tok {
                kind: TokKind::Ident,
                raw: &source[start..i],
                logical: &source[start + 1..i],
                start,
                end: i,
                line: tok_line,
                col: tok_col,
            });
            continue;
        }
        if b.is_ascii_alphabetic() || b == b'_' {
            let start = i;
            let tok_line = line;
            let tok_col = col;
            while i < bytes.len()
                && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_' || bytes[i] == b'$')
            {
                i += 1;
                col += 1;
            }
            let slice = &source[start..i];
            tokens.push(Tok {
                kind: TokKind::Ident,
                raw: slice,
                logical: slice,
                start,
                end: i,
                line: tok_line,
                col: tok_col,
            });
            continue;
        }
        if b.is_ascii_digit() || b == b'\'' {
            let start = i;
            let tok_line = line;
            let tok_col = col;
            while i < bytes.len()
                && (bytes[i].is_ascii_alphanumeric() || matches!(bytes[i], b'_' | b'\'' | b'?'))
            {
                i += 1;
                col += 1;
            }
            let slice = &source[start..i];
            tokens.push(Tok {
                kind: TokKind::Number,
                raw: slice,
                logical: slice,
                start,
                end: i,
                line: tok_line,
                col: tok_col,
            });
            continue;
        }
        if matches!(
            b,
            b'(' | b')' | b'[' | b']' | b'{' | b'}' | b',' | b';' | b':' | b'.' | b'='
        ) {
            let start = i;
            let tok_line = line;
            let tok_col = col;
            i += 1;
            col += 1;
            tokens.push(Tok {
                kind: TokKind::Punct(b as char),
                raw: &source[start..i],
                logical: &source[start..i],
                start,
                end: i,
                line: tok_line,
                col: tok_col,
            });
            continue;
        }
        return Err(());
    }

    Ok(tokens)
}
