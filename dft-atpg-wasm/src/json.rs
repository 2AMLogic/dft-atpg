//! Minimal, pure-`std` JSON writer with RFC 8259 string escaping and finite
//! numeric formatting.

use std::fmt::Write as _;

/// Writes deterministic JSON text into an owned `String` without external
/// serialization crates.
#[derive(Debug, Default)]
pub struct JsonWriter {
    buf: String,
}

impl JsonWriter {
    pub fn new() -> Self {
        Self {
            buf: String::with_capacity(4096),
        }
    }

    pub fn finish(self) -> String {
        self.buf
    }

    pub fn raw(&mut self, text: &str) {
        self.buf.push_str(text);
    }

    pub fn null(&mut self) {
        self.buf.push_str("null");
    }

    pub fn bool(&mut self, value: bool) {
        self.buf.push_str(if value { "true" } else { "false" });
    }

    pub fn usize(&mut self, value: usize) {
        let _ = write!(self.buf, "{value}");
    }

    pub fn u32(&mut self, value: u32) {
        let _ = write!(self.buf, "{value}");
    }

    pub fn u64(&mut self, value: u64) {
        let _ = write!(self.buf, "{value}");
    }

    pub fn f64_4(&mut self, value: f64) {
        if value.is_finite() {
            let _ = write!(self.buf, "{value:.4}");
        } else {
            self.buf.push_str("0.0000");
        }
    }

    pub fn str(&mut self, value: &str) {
        write_escaped_str(&mut self.buf, value);
    }

    pub fn key(&mut self, name: &str) {
        write_escaped_str(&mut self.buf, name);
        self.buf.push(':');
    }
}

/// Appends `value` as a double-quoted RFC 8259 JSON string.
pub fn write_escaped_str(out: &mut String, value: &str) {
    out.push('"');
    for ch in value.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{0008}' => out.push_str("\\b"),
            '\u{000c}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn escapes_quotes_backslashes_and_control_bytes() {
        let mut w = JsonWriter::new();
        w.str("a\"b\\c\nd\re\tf\u{0000}\u{001f}");
        assert_eq!(w.finish(), r#""a\"b\\c\nd\re\tf\u0000\u001f""#);
    }

    #[test]
    fn non_finite_floats_never_emit_nan_or_inf() {
        let mut w = JsonWriter::new();
        w.raw("[");
        w.f64_4(f64::NAN);
        w.raw(",");
        w.f64_4(f64::INFINITY);
        w.raw(",");
        w.f64_4(93.333333);
        w.raw("]");
        assert_eq!(w.finish(), "[0.0000,0.0000,93.3333]");
    }
}
