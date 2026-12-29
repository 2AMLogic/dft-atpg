//! The nine pairs of good and faulty circuit values used by PODEM.
//!
//! J. P. Roth, "Diagnosis of automata failures: a calculus and a method",
//! IBM Journal of Research and Development 10(4), 1966, describes a signal
//! by its value in the good and faulty circuits. D is 1/0 and D̄ is 0/1.
//! P. Muth, "A nine-valued circuit model for test generation", IEEE
//! Transactions on Computers C-25(6), 1976, retains the four pairs with
//! one unknown half as well.
//!
//! Provenance: original construction. Each half occupies one lane of a
//! [`Logic`] word. The simulator's three-valued kernel evaluates both
//! circuits in one call and tracks which lanes are known independently.

use crate::fault::GateKind;
use crate::sim::{evaluate, Logic, Tri};

/// The value of a signal in each circuit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Value {
    pub(super) good: Tri,
    pub(super) faulty: Tri,
}

impl Value {
    pub(super) const X: Self = Self::pair(Tri::Unknown, Tri::Unknown);

    pub(super) const fn pair(good: Tri, faulty: Tri) -> Self {
        Self { good, faulty }
    }

    pub(super) fn is_error(self) -> bool {
        !self.is_unresolved() && self.good != self.faulty
    }

    pub(super) fn is_unresolved(self) -> bool {
        !self.good.is_known() || !self.faulty.is_known()
    }

    /// Tries a propagation objective by filling each unknown half.
    pub(super) fn fill(self, one: bool) -> Self {
        let bit = if one { Tri::One } else { Tri::Zero };
        let fill = |half: Tri| if half.is_known() { half } else { bit };
        Self::pair(fill(self.good), fill(self.faulty))
    }

    /// Lane 0 holds the good circuit and lane 1 the faulty circuit.
    pub(super) fn word(self) -> Logic {
        let lanes = |good: bool, faulty: bool| u64::from(good) | (u64::from(faulty) << 1);
        Logic {
            value: lanes(self.good == Tri::One, self.faulty == Tri::One),
            known: lanes(self.good.is_known(), self.faulty.is_known()),
        }
    }
}

/// Evaluates one gate on the words of its inputs in pin order.
pub(super) fn evaluate_gate(kind: GateKind, inputs: &[Logic]) -> Value {
    let word = evaluate(kind, inputs, 0b11);
    Value::pair(word.lane(0), word.lane(1))
}
