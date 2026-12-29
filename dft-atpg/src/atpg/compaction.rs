//! X-aware pattern compaction: merging compatible test cubes, completing
//! the cubes that keep X values, and dropping the patterns a later
//! pattern makes unnecessary.
//!
//! # Sources
//!
//! Provenance: original construction from first principles. Both
//! compactions follow from the definition of detection in
//! [`FaultSimulator`](crate::sim::FaultSimulator): a pattern *definitely
//! detects* a fault when some observation pin holds opposite known values
//! in the good and the faulty circuit, so a comparison against X is never
//! a detection. A pattern with X values definitely detects a fault only
//! when every binary completion of it does. The seeded fill is SplitMix64:
//! G. L. Steele Jr., D. Lea and C. H. Flood, *Fast splittable pseudorandom
//! number generators*, Proceedings of OOPSLA 2015.
//!
//! # Dynamic compaction
//!
//! A *test cube* is a pattern with X on the inputs its generator left
//! free. Two cubes are *compatible* when every input they both assign
//! holds the same value, and [`merge`] returns their union: the value
//! either assigns, and X where both are X. The union is a completion of
//! each cube, so it definitely detects every fault either cube does.
//! [`Flow`](super::Flow) keeps one cube *open* and merges each new test
//! into it while the two are compatible, and starts a new cube otherwise;
//! a cube without an X cannot take another. This is the dynamic
//! compaction of test generation, done on finished cubes.
//!
//! # The X fill
//!
//! The final patterns are binary, so before compaction every cube that
//! still holds an X is completed by the [`Fill`] of the run. A completion
//! cannot lose a definite detection.
//!
//! # Reverse-order compaction
//!
//! [`compact`] replays a list of patterns from the last to the first in a
//! fresh simulator, which records the first pattern to detect each fault
//! and drops the fault. That is the last pattern of the list to detect
//! it. Those patterns are kept, in their original order. A kept pattern
//! detects a fault no later pattern detects, and the kept list detects
//! exactly what the whole list does.
//!
//! # Launch on shift
//!
//! A [`ShiftPattern`] cube is the load with the primary inputs and the
//! pushed-out bit of each chain. Merging and filling treat the two as one
//! vector, the load first, and an empty list of pushed-out bits is all X.
//! [`compact_shifts`] is the reverse-order compaction over the
//! [`LaunchOnShiftSimulator`].

#[cfg(test)]
mod tests;

use std::fmt;

use crate::fault::Netlist;
use crate::scan::{Design, Stitched};
use crate::sim::{
    check_tests, FaultSimulator, LaunchOnShiftError, LaunchOnShiftSimulator, Pattern, ShiftPattern,
    SimulationError, TransitionSimulator, Tri,
};

/// How a cube that still holds X values is completed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fill {
    /// Every X becomes 0.
    Zero,
    /// Every X becomes the low bit of the next word of SplitMix64. The
    /// generator starts from `seed` plus the position of the cube among
    /// the cubes before compaction, and the X values of a cube are read
    /// in input order.
    Random(u64),
}

impl Fill {
    /// The fill a [`Flow`](super::Flow) starts with: `Random` with seed 0.
    pub const DEFAULT: Self = Self::Random(0);
}

/// Returns the cube that holds every value `pattern` and `other` assign,
/// or `None` when they disagree on an input or hold different numbers of
/// values. The result is X exactly where both are X.
pub fn merge(pattern: &Pattern, other: &Pattern) -> Option<Pattern> {
    let (left, right) = (pattern.values(), other.values());
    if left.len() != right.len() {
        return None;
    }
    let values = left
        .iter()
        .zip(right)
        .map(|(&x, &y)| match (x, y) {
            (Tri::Unknown, _) => Some(y),
            (_, Tri::Unknown) => Some(x),
            _ if x == y => Some(x),
            _ => None,
        })
        .collect::<Option<Vec<_>>>()?;
    Some(Pattern::new(values))
}

/// Returns the patterns of `patterns` that are the last to detect some
/// representative of the collapsed fault universe of `netlist`, in their
/// original order. The result detects exactly what `patterns` detect.
///
/// # Errors
///
/// Returns the [`SimulationError`] of the first replay, for a pattern
/// that does not hold one value per combinational input of `netlist`.
pub fn compact(netlist: &Netlist, patterns: &[Pattern]) -> Result<Vec<Pattern>, SimulationError> {
    let mut simulator = FaultSimulator::new(netlist);
    simulator.simulate(&reversed(patterns))?;
    let detecting = simulator.detections().iter().map(|hit| hit.pattern);
    Ok(keep_reversed(patterns, detecting))
}

/// [`compact`] over every transition fault of `netlist` under launch on
/// capture: the patterns that are the last to detect some fault.
pub(super) fn compact_transitions(
    netlist: &Netlist,
    patterns: &[Pattern],
) -> Result<Vec<Pattern>, SimulationError> {
    let mut simulator = TransitionSimulator::new(netlist);
    simulator.simulate(&reversed(patterns))?;
    let detecting = simulator.detections().iter().map(|hit| hit.pattern);
    Ok(keep_reversed(patterns, detecting))
}

/// Why [`compact_shifts`] compacted nothing.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CompactShiftsError {
    /// The design and the chain map cannot be simulated.
    LaunchOnShift(LaunchOnShiftError),
    /// A test does not fit the design. The index it names is the test's
    /// position in the list given.
    Simulation(SimulationError),
}

impl fmt::Display for CompactShiftsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CompactShiftsError::LaunchOnShift(error) => error.fmt(f),
            CompactShiftsError::Simulation(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for CompactShiftsError {}

/// [`compact`] for launch on shift: returns the tests of `tests` that are
/// the last to detect some transition fault of the netlist of `design`,
/// with the chains of `stitched`, in their original order. The result
/// detects exactly what `tests` detect. It need not be a smallest such set.
/// The kept tests are returned as given, X values included.
///
/// # Errors
///
/// Returns what [`LaunchOnShiftSimulator::new`] refuses, and the
/// [`SimulationError`] of [`LaunchOnShiftSimulator::simulate`] for a test
/// that does not fit the design.
pub fn compact_shifts(
    design: &Design,
    stitched: &Stitched,
    tests: &[ShiftPattern],
) -> Result<Vec<ShiftPattern>, CompactShiftsError> {
    let mut simulator =
        LaunchOnShiftSimulator::new(design, stitched).map_err(CompactShiftsError::LaunchOnShift)?;
    check_tests(design.netlist(), stitched.chain_map().num_chains(), tests)
        .map_err(CompactShiftsError::Simulation)?;
    keep_last_shifts(&mut simulator, tests).map_err(CompactShiftsError::Simulation)
}

/// The reverse-order compaction of `tests` on `simulator`, which must be
/// fresh and hold the faults whose detection is to be kept.
pub(super) fn keep_last_shifts(
    simulator: &mut LaunchOnShiftSimulator<'_>,
    tests: &[ShiftPattern],
) -> Result<Vec<ShiftPattern>, SimulationError> {
    simulator.simulate(&reversed(tests))?;
    let detecting = simulator.detections().iter().map(|hit| hit.pattern);
    Ok(keep_reversed(tests, detecting))
}

/// The patterns from the last to the first, which a simulator takes in
/// batches of 64.
fn reversed<T: Clone>(patterns: &[T]) -> Vec<T> {
    patterns.iter().rev().cloned().collect()
}

/// Returns the patterns that `detecting` names, by their positions in the
/// reversed list, in their original order.
fn keep_reversed<T: Clone>(patterns: &[T], detecting: impl Iterator<Item = usize>) -> Vec<T> {
    let mut keep = vec![false; patterns.len()];
    for position in detecting {
        keep[patterns.len() - 1 - position] = true;
    }
    patterns
        .iter()
        .zip(keep)
        .filter(|(_, keep)| *keep)
        .map(|(pattern, _)| pattern.clone())
        .collect()
}

/// The test cubes of a run, at most one of them open to be merged into.
#[derive(Debug)]
pub(super) struct Cubes<T = Pattern> {
    cubes: Vec<T>,
    /// The cube that still holds an X and takes the next compatible test.
    open: Option<usize>,
}

impl<T> Default for Cubes<T> {
    fn default() -> Self {
        Self {
            cubes: Vec::new(),
            open: None,
        }
    }
}

impl<T: Cube> Cubes<T> {
    /// Returns the cube at `index`.
    pub(super) fn get(&self, index: usize) -> &T {
        &self.cubes[index]
    }

    /// Adds `cube`: merged into the open cube when the two are compatible,
    /// and a new cube otherwise, which then is the open one if it holds an
    /// X. An open cube that refuses a test is closed. Returns the index
    /// of the cube that holds the test.
    pub(super) fn add(&mut self, cube: T) -> usize {
        if let Some(index) = self.open {
            if let Some(merged) = self.cubes[index].merged(&cube) {
                self.open = merged.holds_unknown().then_some(index);
                self.cubes[index] = merged;
                return index;
            }
        }
        self.open = cube.holds_unknown().then_some(self.cubes.len());
        self.cubes.push(cube);
        self.cubes.len() - 1
    }

    /// Adds `cube` as a cube of its own, completed by `fill` at once: it
    /// merges into no open cube and no later test merges into it. Returns
    /// the index of the cube.
    pub(super) fn add_complete(&mut self, cube: &T, fill: Fill) -> usize {
        let index = self.cubes.len();
        self.cubes.push(cube.completed(fill, index));
        index
    }

    /// Removes the cube that was added last, which must not be the open
    /// one.
    pub(super) fn pop(&mut self) {
        self.cubes.pop();
    }

    /// Returns every cube completed by `fill`, in order.
    pub(super) fn finish(self, fill: Fill) -> Vec<T> {
        self.cubes
            .into_iter()
            .enumerate()
            .map(|(index, cube)| cube.completed(fill, index))
            .collect()
    }
}

/// A test cube, as [`Cubes`] merges and completes it.
pub(super) trait Cube: Sized {
    /// The union of two compatible cubes, as [`merge`] gives it.
    fn merged(&self, other: &Self) -> Option<Self>;
    /// Whether a value of the cube is X.
    fn holds_unknown(&self) -> bool;
    /// The cube with every X given a value by `fill`, at position `index`.
    fn completed(&self, fill: Fill, index: usize) -> Self;
}

impl Cube for Pattern {
    fn merged(&self, other: &Self) -> Option<Self> {
        merge(self, other)
    }

    fn holds_unknown(&self) -> bool {
        self.values().contains(&Tri::Unknown)
    }

    fn completed(&self, fill: Fill, index: usize) -> Self {
        complete(self, fill, index)
    }
}

impl Cube for ShiftPattern {
    fn merged(&self, other: &Self) -> Option<Self> {
        let pattern = merge(self.pattern(), other.pattern())?;
        let (left, right) = (self.pushed_out(), other.pushed_out());
        let pushed_out = if left.is_empty() {
            right.to_vec()
        } else if right.is_empty() {
            left.to_vec()
        } else {
            merge(&Pattern::new(left.to_vec()), &Pattern::new(right.to_vec()))?
                .values()
                .to_vec()
        };
        Some(ShiftPattern::new(pattern).with_pushed_out(pushed_out))
    }

    /// The generator gives one pushed-out bit per chain, so an empty list
    /// is that of a design without a chain and holds no X.
    fn holds_unknown(&self) -> bool {
        self.pattern().holds_unknown() || self.pushed_out().contains(&Tri::Unknown)
    }

    fn completed(&self, fill: Fill, index: usize) -> Self {
        // One fill over the load and then the pushed-out bits.
        let mut values = self.pattern().values().to_vec();
        let loaded = values.len();
        values.extend_from_slice(self.pushed_out());
        let filled = complete(&Pattern::new(values), fill, index);
        let (pattern, pushed_out) = filled.values().split_at(loaded);
        ShiftPattern::new(Pattern::new(pattern.to_vec())).with_pushed_out(pushed_out.to_vec())
    }
}

/// Returns `cube` with every X given a value by `fill`, which reads the
/// cube's position before compaction as `index`.
fn complete(cube: &Pattern, fill: Fill, index: usize) -> Pattern {
    let mut state = match fill {
        Fill::Random(seed) => seed.wrapping_add(index as u64),
        Fill::Zero => 0,
    };
    let values: Vec<Tri> = cube
        .values()
        .iter()
        .map(|&value| match (value, fill) {
            (Tri::Unknown, Fill::Zero) => Tri::Zero,
            (Tri::Unknown, Fill::Random(_)) => {
                if splitmix64(&mut state) & 1 == 1 {
                    Tri::One
                } else {
                    Tri::Zero
                }
            }
            (known, _) => known,
        })
        .collect();
    Pattern::new(values)
}

/// Returns the next 64-bit word of SplitMix64 and advances `state`.
fn splitmix64(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}
