//! The five values of the D-calculus and the gate functions on them.
//!
//! J. P. Roth, "Diagnosis of automata failures: a calculus and a method",
//! IBM Journal of Research and Development 10(4), 1966, describes a signal
//! by its value in the good circuit and its value in the faulty circuit at
//! once. D is 1 in the good circuit and 0 in the faulty one, and D̄ is the
//! reverse. A [`Value`] is that pair, kept only while both halves are
//! definite: a pair with an unknown half is X.
//!
//! Provenance: original construction. No truth table is written out. A
//! gate is evaluated by putting the good half of every input on one lane
//! of a [`Logic`] word and the faulty half on another, running the
//! simulator's own three-valued kernel on both lanes, and reading the pair
//! back. The five-valued functions are therefore the simulator's X
//! semantics applied to each circuit, which is what makes a D or D̄ found
//! here a difference the simulator also finds.

use crate::fault::GateKind;
use crate::sim::{evaluate, Logic, Tri};

/// The lane of a [`Logic`] word that holds the good circuit's value.
const GOOD: u64 = 1 << 0;

/// The lane that holds the faulty circuit's value.
const FAULTY: u64 = 1 << 1;

/// Both lanes.
const LANES: u64 = GOOD | FAULTY;

/// The value of a signal in the good and the faulty circuit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(super) enum Value {
    /// 0 in both circuits.
    Zero,
    /// 1 in both circuits.
    One,
    /// Unknown in at least one circuit.
    X,
    /// 1 in the good circuit and 0 in the faulty one.
    D,
    /// 0 in the good circuit and 1 in the faulty one.
    Dbar,
}

impl Value {
    /// Returns the same definite value in both circuits.
    pub(super) const fn known(one: bool) -> Value {
        if one {
            Value::One
        } else {
            Value::Zero
        }
    }

    /// Returns the value that is `good` in the good circuit and `faulty`
    /// in the faulty one, which is X unless both are definite.
    pub(super) const fn pair(good: Tri, faulty: Tri) -> Value {
        match (good, faulty) {
            (Tri::Zero, Tri::Zero) => Value::Zero,
            (Tri::One, Tri::One) => Value::One,
            (Tri::One, Tri::Zero) => Value::D,
            (Tri::Zero, Tri::One) => Value::Dbar,
            _ => Value::X,
        }
    }

    /// Returns the value in the good circuit.
    pub(super) const fn good(self) -> Tri {
        match self {
            Value::Zero | Value::Dbar => Tri::Zero,
            Value::One | Value::D => Tri::One,
            Value::X => Tri::Unknown,
        }
    }

    /// Returns `true` for D and D̄: the two circuits differ here.
    pub(super) const fn is_error(self) -> bool {
        matches!(self, Value::D | Value::Dbar)
    }

    /// Returns the value as a word with the good circuit on lane 0 and the
    /// faulty circuit on lane 1.
    pub(super) const fn word(self) -> Logic {
        let value = match self {
            Value::Zero | Value::X => 0,
            Value::One => LANES,
            Value::D => GOOD,
            Value::Dbar => FAULTY,
        };
        let known = if matches!(self, Value::X) { 0 } else { LANES };
        Logic { value, known }
    }

    /// Reads a value back from lanes 0 and 1 of `word`.
    fn from_word(word: Logic) -> Value {
        if word.known & LANES != LANES {
            return Value::X;
        }
        match (word.value & GOOD != 0, word.value & FAULTY != 0) {
            (false, false) => Value::Zero,
            (true, true) => Value::One,
            (true, false) => Value::D,
            (false, true) => Value::Dbar,
        }
    }
}

/// Evaluates one gate of `kind` on the words of its inputs, in position
/// order, each made by [`Value::word`].
pub(super) fn evaluate_gate(kind: GateKind, inputs: &[Logic]) -> Value {
    Value::from_word(evaluate(kind, inputs, LANES))
}
