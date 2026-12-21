//! The primitive gate library: kinds, input arity and pin positions.
//!
//! The Boolean functions are the ordinary ones of switching algebra, stated
//! here from first principles. Written from scratch for this crate.

use std::fmt;

/// A primitive gate. Every gate drives exactly one output net.
///
/// Input pins are numbered from zero in connection order, and that number is
/// the pin's *position*. The table is the contract the parser, the fault
/// universe and the simulator share:
///
/// | Kind | Inputs | Output |
/// |---|---|---|
/// | [`Buf`](GateKind::Buf) | exactly 1: `a` | `a` |
/// | [`Not`](GateKind::Not) | exactly 1: `a` | complement of `a` |
/// | [`And`](GateKind::And) | 2 or more | 1 if and only if every input is 1 |
/// | [`Nand`](GateKind::Nand) | 2 or more | complement of `And` |
/// | [`Or`](GateKind::Or) | 2 or more | 1 if and only if at least one input is 1 |
/// | [`Nor`](GateKind::Nor) | 2 or more | complement of `Or` |
/// | [`Xor`](GateKind::Xor) | 2 or more | 1 if and only if an odd number of inputs are 1 |
/// | [`Xnor`](GateKind::Xnor) | 2 or more | complement of `Xor` |
/// | [`Mux`](GateKind::Mux) | exactly 3: `d0`, `d1`, `sel` | `d0` when `sel` is 0, `d1` when `sel` is 1 |
/// | [`Tie0`](GateKind::Tie0) | none | constant 0 |
/// | [`Tie1`](GateKind::Tie1) | none | constant 1 |
///
/// The functions of `And`, `Nand`, `Or`, `Nor`, `Xor` and `Xnor` do not
/// depend on the order of their inputs, but each position is still a
/// distinct pin. For `Mux` the positions are named by
/// [`MUX_DATA0`](GateKind::MUX_DATA0), [`MUX_DATA1`](GateKind::MUX_DATA1) and
/// [`MUX_SELECT`](GateKind::MUX_SELECT): the data input that reaches the
/// output is the one whose position equals the select value.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum GateKind {
    /// Buffer.
    Buf,
    /// Inverter.
    Not,
    /// Conjunction.
    And,
    /// Complemented conjunction.
    Nand,
    /// Disjunction.
    Or,
    /// Complemented disjunction.
    Nor,
    /// Odd parity.
    Xor,
    /// Even parity.
    Xnor,
    /// Two-way multiplexer.
    Mux,
    /// Constant 0.
    Tie0,
    /// Constant 1.
    Tie1,
}

impl GateKind {
    /// Every primitive, in declaration order.
    pub const ALL: [GateKind; 11] = [
        GateKind::Buf,
        GateKind::Not,
        GateKind::And,
        GateKind::Nand,
        GateKind::Or,
        GateKind::Nor,
        GateKind::Xor,
        GateKind::Xnor,
        GateKind::Mux,
        GateKind::Tie0,
        GateKind::Tie1,
    ];

    /// Position of the [`Mux`](GateKind::Mux) data input selected when the
    /// select input is 0.
    pub const MUX_DATA0: usize = 0;

    /// Position of the [`Mux`](GateKind::Mux) data input selected when the
    /// select input is 1.
    pub const MUX_DATA1: usize = 1;

    /// Position of the [`Mux`](GateKind::Mux) select input.
    pub const MUX_SELECT: usize = 2;

    /// Returns the upper-case name of the primitive, such as `"NAND"`.
    pub const fn name(self) -> &'static str {
        match self {
            GateKind::Buf => "BUF",
            GateKind::Not => "NOT",
            GateKind::And => "AND",
            GateKind::Nand => "NAND",
            GateKind::Or => "OR",
            GateKind::Nor => "NOR",
            GateKind::Xor => "XOR",
            GateKind::Xnor => "XNOR",
            GateKind::Mux => "MUX",
            GateKind::Tie0 => "TIE0",
            GateKind::Tie1 => "TIE1",
        }
    }

    /// Returns how many inputs a gate of this kind takes.
    pub const fn arity(self) -> Arity {
        match self {
            GateKind::Buf | GateKind::Not => Arity::Exactly(1),
            GateKind::And
            | GateKind::Nand
            | GateKind::Or
            | GateKind::Nor
            | GateKind::Xor
            | GateKind::Xnor => Arity::AtLeast(2),
            GateKind::Mux => Arity::Exactly(3),
            GateKind::Tie0 | GateKind::Tie1 => Arity::Exactly(0),
        }
    }
}

impl fmt::Display for GateKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// The number of inputs a [`GateKind`] accepts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Arity {
    /// Exactly this many inputs.
    Exactly(usize),
    /// This many inputs or more.
    AtLeast(usize),
}

impl Arity {
    /// Returns `true` if a gate may have `inputs` inputs.
    pub const fn accepts(self, inputs: usize) -> bool {
        match self {
            Arity::Exactly(count) => inputs == count,
            Arity::AtLeast(count) => inputs >= count,
        }
    }

    /// Returns the smallest accepted number of inputs.
    pub const fn min(self) -> usize {
        match self {
            Arity::Exactly(count) | Arity::AtLeast(count) => count,
        }
    }

    /// Returns the largest accepted number of inputs, or `None` if there is
    /// no upper limit.
    pub const fn max(self) -> Option<usize> {
        match self {
            Arity::Exactly(count) => Some(count),
            Arity::AtLeast(_) => None,
        }
    }
}

impl fmt::Display for Arity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Arity::Exactly(0) => f.write_str("no inputs"),
            Arity::Exactly(1) => f.write_str("exactly 1 input"),
            Arity::Exactly(count) => write!(f, "exactly {count} inputs"),
            Arity::AtLeast(count) => write!(f, "at least {count} inputs"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_primitive_has_its_documented_arity() {
        let documented = [
            (GateKind::Buf, "BUF", Arity::Exactly(1)),
            (GateKind::Not, "NOT", Arity::Exactly(1)),
            (GateKind::And, "AND", Arity::AtLeast(2)),
            (GateKind::Nand, "NAND", Arity::AtLeast(2)),
            (GateKind::Or, "OR", Arity::AtLeast(2)),
            (GateKind::Nor, "NOR", Arity::AtLeast(2)),
            (GateKind::Xor, "XOR", Arity::AtLeast(2)),
            (GateKind::Xnor, "XNOR", Arity::AtLeast(2)),
            (GateKind::Mux, "MUX", Arity::Exactly(3)),
            (GateKind::Tie0, "TIE0", Arity::Exactly(0)),
            (GateKind::Tie1, "TIE1", Arity::Exactly(0)),
        ];
        assert_eq!(
            documented.map(|(kind, _, _)| kind),
            GateKind::ALL,
            "the table must cover every primitive once, in order"
        );
        for (kind, name, arity) in documented {
            assert_eq!(kind.name(), name);
            assert_eq!(kind.to_string(), name);
            assert_eq!(kind.arity(), arity, "{name}");
        }
    }

    #[test]
    fn arity_accepts_only_its_documented_counts() {
        let exact = Arity::Exactly(3);
        assert_eq!((exact.min(), exact.max()), (3, Some(3)));
        assert!(!exact.accepts(2) && exact.accepts(3) && !exact.accepts(4));

        let open = Arity::AtLeast(2);
        assert_eq!((open.min(), open.max()), (2, None));
        assert!(!open.accepts(1) && open.accepts(2) && open.accepts(9));

        let none = Arity::Exactly(0);
        assert!(none.accepts(0) && !none.accepts(1));
    }

    #[test]
    fn arity_reads_as_a_requirement() {
        assert_eq!(Arity::Exactly(0).to_string(), "no inputs");
        assert_eq!(Arity::Exactly(1).to_string(), "exactly 1 input");
        assert_eq!(Arity::Exactly(3).to_string(), "exactly 3 inputs");
        assert_eq!(Arity::AtLeast(2).to_string(), "at least 2 inputs");
    }

    #[test]
    fn mux_data_positions_equal_the_select_value_that_picks_them() {
        assert_eq!(GateKind::MUX_DATA0, 0);
        assert_eq!(GateKind::MUX_DATA1, 1);
        assert_eq!(GateKind::MUX_SELECT, 2);
        assert_eq!(GateKind::Mux.arity(), Arity::Exactly(3));
    }
}
