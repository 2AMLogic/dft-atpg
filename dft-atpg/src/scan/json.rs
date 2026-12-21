//! The chain map as JSON.
//!
//! Written by hand with a fixed key order, so the same design gives the
//! same text whatever declared it. Written from scratch for this crate.

use std::fmt::{self, Write};

use crate::fault::ScanCellId;

use super::{ChainMap, Design, Stitched, SCAN_EN, SCAN_IN, SCAN_OUT};

/// The `schema` value of every chain map. It names the members below;
/// a change to them is a change to this value.
const SCHEMA: &str = "dft-atpg/scan-chain-map/1";

/// A JSON document under construction. Every member sits on its own line.
struct Json(String);

impl Json {
    fn new() -> Self {
        Self(String::new())
    }

    /// Appends `indent` spaces and the formatted `line`, closed with a
    /// newline.
    fn line(&mut self, indent: usize, line: fmt::Arguments<'_>) {
        self.0.push_str(&" ".repeat(indent));
        self.0
            .write_fmt(line)
            .expect("writing to a `String` cannot fail");
        self.0.push('\n');
    }

    fn text(&mut self, indent: usize, key: &str, value: &str, comma: &str) {
        self.line(
            indent,
            format_args!("\"{key}\": \"{}\"{comma}", escaped(value)),
        );
    }

    fn number(&mut self, indent: usize, key: &str, value: usize, comma: &str) {
        self.line(indent, format_args!("\"{key}\": {value}{comma}"));
    }

    fn string(&mut self, indent: usize, value: &str, comma: &str) {
        self.line(indent, format_args!("\"{}\"{comma}", escaped(value)));
    }

    fn raw(&mut self, indent: usize, text: &str) {
        self.line(indent, format_args!("{text}"));
    }
}

/// Returns `text` as the inside of a JSON string: the two characters
/// JSON escapes and the control characters it must.
fn escaped(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for character in text.chars() {
        match character {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            control if control.is_control() => write!(out, "\\u{:04x}", u32::from(control as u8))
                .expect("writing to a `String` cannot fail"),
            other => out.push(other),
        }
    }
    out
}

/// Appends one chain.
fn write_chain(json: &mut Json, design: &Design, chain: &super::Chain, comma: &str) {
    let flip_flops = chain.flip_flops();
    let name = |cell| design.flip_flop(cell).name();
    let index = chain.index();
    json.raw(4, "{");
    json.number(6, "index", index, ",");
    json.text(6, "scan_in", &format!("{SCAN_IN}[{index}]"), ",");
    json.text(6, "scan_out", &format!("{SCAN_OUT}[{index}]"), ",");
    json.number(6, "length", chain.length(), ",");
    json.raw(6, "\"flops\": [");
    for (position, &cell) in flip_flops.iter().enumerate() {
        let comma = if position + 1 < flip_flops.len() {
            ","
        } else {
            ""
        };
        json.string(8, name(cell), comma);
    }
    json.raw(6, "],");
    json.text(6, "first_shift_in", name(flip_flops[0]), ",");
    json.text(
        6,
        "first_shift_out",
        name(flip_flops[flip_flops.len() - 1]),
        "",
    );
    json.raw(4, &format!("}}{comma}"));
}

/// Returns the chain map of `stitched` as JSON.
pub(super) fn write(stitched: &Stitched) -> String {
    let design = stitched.design();
    let map: &ChainMap = stitched.chain_map();
    let clock = design
        .netlist()
        .net_name(design.flip_flop(ScanCellId(0)).clock().net);
    let mut json = Json::new();
    json.raw(0, "{");
    json.text(2, "schema", SCHEMA, ",");
    json.text(2, "module", design.module(), ",");
    json.text(2, "clock", clock, ",");
    json.text(2, "scan_en", SCAN_EN, ",");
    json.number(2, "num_flops", design.netlist().num_scan_cells(), ",");
    json.number(2, "num_chains", map.num_chains(), ",");
    json.number(2, "shift_cycles", map.shift_cycles(), ",");
    json.raw(2, "\"chains\": [");
    for (position, chain) in map.chains().iter().enumerate() {
        let comma = if position + 1 < map.num_chains() {
            ","
        } else {
            ""
        };
        write_chain(&mut json, design, chain, comma);
    }
    json.raw(2, "]");
    json.raw(0, "}");
    json.0
}
