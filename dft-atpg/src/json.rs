//! The inside of a JSON string, for the JSON the crate writes by hand.

use std::fmt::Write as _;

/// Returns `text` as the inside of a JSON string: the two characters
/// JSON escapes and the control characters it must.
pub(crate) fn escaped(text: &str) -> String {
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
