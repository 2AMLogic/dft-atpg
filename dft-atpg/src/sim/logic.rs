//! Three-valued logic words and the bit-parallel gate kernel.
//!
//! Provenance: original construction from first principles. The Boolean
//! functions are the ones documented on [`GateKind`], each extended to the
//! unknown value X by one rule: an output is X exactly when the two-valued
//! function is not fixed by the definite inputs alone.

use std::fmt;

use crate::fault::GateKind;

/// A three-valued logic value.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Tri {
    /// A definite zero.
    Zero,
    /// A definite one.
    One,
    /// An unknown value, written X.
    Unknown,
}

impl Tri {
    /// Zero, One and Unknown, in that order.
    pub const ALL: [Tri; 3] = [Tri::Zero, Tri::One, Tri::Unknown];

    /// Returns `true` for [`Zero`](Tri::Zero) and [`One`](Tri::One).
    pub const fn is_known(self) -> bool {
        !matches!(self, Tri::Unknown)
    }
}

impl fmt::Display for Tri {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Tri::Zero => "0",
            Tri::One => "1",
            Tri::Unknown => "X",
        })
    }
}

/// The value of one net on up to 64 patterns, one bit each.
///
/// Bit position `i` is *lane* `i`, the pattern at index `i` of the batch.
/// A lane is kept on two rails: `known` says whether the lane holds a
/// definite value, and `value` is that value. A lane with `known` clear is
/// X, and the simulator never sets its `value` bit, so `value & !known` is
/// zero for every word it produces. The lanes beyond a partial batch are X
/// from the primary inputs to the outputs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Logic {
    /// The value rail: set where the definite value is 1.
    pub value: u64,
    /// The known rail: set where the lane holds a definite value.
    pub known: u64,
}

impl Logic {
    /// Lanes holding opposite known values.
    pub(super) fn differences(self, other: Self) -> u64 {
        self.known & other.known & (self.value ^ other.value)
    }

    /// X on every lane.
    pub const UNKNOWN: Logic = Logic { value: 0, known: 0 };

    /// Zero on every lane.
    pub const ZERO: Logic = Logic {
        value: 0,
        known: u64::MAX,
    };

    /// One on every lane.
    pub const ONE: Logic = Logic {
        value: u64::MAX,
        known: u64::MAX,
    };

    /// Returns zero or one on every lane.
    pub const fn constant(one: bool) -> Logic {
        if one {
            Logic::ONE
        } else {
            Logic::ZERO
        }
    }

    /// Returns the value on `lane`.
    ///
    /// # Panics
    ///
    /// Panics if `lane` is 64 or more.
    pub fn lane(self, lane: usize) -> Tri {
        assert!(lane < 64, "a logic word has lanes 0 to 63");
        let bit = 1 << lane;
        if self.known & bit == 0 {
            Tri::Unknown
        } else if self.value & bit == 0 {
            Tri::Zero
        } else {
            Tri::One
        }
    }
}

/// (Lanes at definite 1, lanes at definite 0) under an AND.
fn conjunction(inputs: &[Logic]) -> (u64, u64) {
    inputs.iter().fold((u64::MAX, 0), |(ones, zeros), input| {
        (
            ones & input.value & input.known,
            zeros | input.known & !input.value,
        )
    })
}

/// (Lanes at definite 1, lanes at definite 0) under an OR.
fn disjunction(inputs: &[Logic]) -> (u64, u64) {
    inputs.iter().fold((0, u64::MAX), |(ones, zeros), input| {
        (
            ones | input.value & input.known,
            zeros & input.known & !input.value,
        )
    })
}

/// Evaluates one gate of `kind` on its input words, for the `lanes` of the
/// batch.
///
/// `inputs` holds the word of every input pin in position order; the
/// constants are definite only on `lanes`.
///
/// # Panics
///
/// Panics if `inputs` does not have the number of entries `kind` takes.
pub(crate) fn evaluate(kind: GateKind, inputs: &[Logic], lanes: u64) -> Logic {
    let parity = |complement: bool| {
        let known = inputs
            .iter()
            .fold(u64::MAX, |known, input| known & input.known);
        let value = inputs.iter().fold(0, |value, input| value ^ input.value);
        Logic {
            value: (value ^ (if complement { u64::MAX } else { 0 })) & known,
            known,
        }
    };
    match kind {
        GateKind::Buf => inputs[0],
        GateKind::Not => Logic {
            value: !inputs[0].value & inputs[0].known,
            known: inputs[0].known,
        },
        GateKind::And | GateKind::Nand => {
            let (ones, zeros) = conjunction(inputs);
            Logic {
                value: if kind == GateKind::And { ones } else { zeros },
                known: ones | zeros,
            }
        }
        GateKind::Or | GateKind::Nor => {
            let (ones, zeros) = disjunction(inputs);
            Logic {
                value: if kind == GateKind::Or { ones } else { zeros },
                known: ones | zeros,
            }
        }
        GateKind::Xor => parity(false),
        GateKind::Xnor => parity(true),
        GateKind::Mux => {
            let (data0, data1, select) = (inputs[0], inputs[1], inputs[2]);
            let chosen = Logic {
                value: (data0.value & !select.value) | (data1.value & select.value),
                known: (data0.known & !select.value) | (data1.known & select.value),
            };
            let common = data0.known & data1.known & !(data0.value ^ data1.value);
            Logic {
                value: (chosen.value & select.known) | (data0.value & common),
                known: (chosen.known & select.known) | common,
            }
        }
        GateKind::Tie0 => Logic {
            value: 0,
            known: lanes,
        },
        GateKind::Tie1 => Logic {
            value: lanes,
            known: lanes,
        },
    }
}
