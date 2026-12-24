//! Verilog identifiers and reserved words from IEEE 1364-2005 clause 3 and Annex B.

/// Returns `true` if `name` is a plain Verilog identifier, as the lexical
/// conventions of IEEE 1364 define a simple identifier: a letter or an
/// underscore, then any number of letters, digits, underscores and dollar
/// signs. A keyword has that form too; [`is_keyword`] tells those apart.
pub(crate) fn is_identifier(name: &str) -> bool {
    let mut chars = name.chars();
    chars
        .next()
        .is_some_and(|first| first.is_ascii_alphabetic() || first == '_')
        && chars.all(|rest| rest.is_ascii_alphanumeric() || rest == '_' || rest == '$')
}

/// The keywords of IEEE 1364-2005: the 124 identifiers that clause 3.7.2
/// reserves for the language constructs and Annex B lists, in ascending
/// order so that [`is_keyword`] can search them.
pub(crate) const KEYWORDS: [&str; 124] = [
    "always",
    "and",
    "assign",
    "automatic",
    "begin",
    "buf",
    "bufif0",
    "bufif1",
    "case",
    "casex",
    "casez",
    "cell",
    "cmos",
    "config",
    "deassign",
    "default",
    "defparam",
    "design",
    "disable",
    "edge",
    "else",
    "end",
    "endcase",
    "endconfig",
    "endfunction",
    "endgenerate",
    "endmodule",
    "endprimitive",
    "endspecify",
    "endtable",
    "endtask",
    "event",
    "for",
    "force",
    "forever",
    "fork",
    "function",
    "generate",
    "genvar",
    "highz0",
    "highz1",
    "if",
    "ifnone",
    "incdir",
    "include",
    "initial",
    "inout",
    "input",
    "instance",
    "integer",
    "join",
    "large",
    "liblist",
    "library",
    "localparam",
    "macromodule",
    "medium",
    "module",
    "nand",
    "negedge",
    "nmos",
    "nor",
    "noshowcancelled",
    "not",
    "notif0",
    "notif1",
    "or",
    "output",
    "parameter",
    "pmos",
    "posedge",
    "primitive",
    "pull0",
    "pull1",
    "pulldown",
    "pullup",
    "pulsestyle_ondetect",
    "pulsestyle_onevent",
    "rcmos",
    "real",
    "realtime",
    "reg",
    "release",
    "repeat",
    "rnmos",
    "rpmos",
    "rtran",
    "rtranif0",
    "rtranif1",
    "scalared",
    "showcancelled",
    "signed",
    "small",
    "specify",
    "specparam",
    "strong0",
    "strong1",
    "supply0",
    "supply1",
    "table",
    "task",
    "time",
    "tran",
    "tranif0",
    "tranif1",
    "tri",
    "tri0",
    "tri1",
    "triand",
    "trior",
    "trireg",
    "unsigned",
    "use",
    "uwire",
    "vectored",
    "wait",
    "wand",
    "weak0",
    "weak1",
    "while",
    "wire",
    "wor",
    "xnor",
    "xor",
];

/// Returns `true` if `name` is a keyword of IEEE 1364-2005, one of
/// [`KEYWORDS`]. The comparison is of the whole name and is
/// case-sensitive, since clause 3.7.2 defines every keyword in lowercase:
/// `Wire` and `wire_1` are not keywords.
pub(crate) fn is_keyword(name: &str) -> bool {
    KEYWORDS.binary_search(&name).is_ok()
}

/// Returns `true` if `name` can be written as it is, as a plain Verilog
/// identifier: it has the form `is_identifier` accepts and is not a
/// keyword `is_keyword` reserves. Every other name is legal only as an
/// escaped identifier (3.7.1), so a net called `wire` is written
/// `\wire `.
pub fn is_plain_name(name: &str) -> bool {
    is_identifier(name) && !is_keyword(name)
}

#[cfg(test)]
mod tests {
    use super::{is_plain_name, KEYWORDS};

    #[test]
    fn a_plain_name_is_an_identifier_that_is_not_a_keyword() {
        for keyword in KEYWORDS {
            assert!(!is_plain_name(keyword), "{keyword}");
        }
        for name in [
            "a", "Wire", "WIRE", "wire_1", "_x", "x$1", "modul", "module_",
        ] {
            assert!(is_plain_name(name), "{name}");
        }
        for name in ["", "1a", "$x", "a b", "a[0]", "\\a", "a-b", "a.b", "é"] {
            assert!(!is_plain_name(name), "{name}");
        }
    }
}
