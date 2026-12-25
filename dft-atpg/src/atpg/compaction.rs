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

#[cfg(test)]
mod tests;

use crate::fault::Netlist;
use crate::sim::{FaultSimulator, Pattern, SimulationError, TransitionSimulator, Tri};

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

/// The patterns from the last to the first, which a simulator takes in
/// batches of 64.
fn reversed(patterns: &[Pattern]) -> Vec<Pattern> {
    patterns.iter().rev().cloned().collect()
}

/// Returns the patterns that `detecting` names, by their positions in the
/// reversed list, in their original order.
fn keep_reversed(patterns: &[Pattern], detecting: impl Iterator<Item = usize>) -> Vec<Pattern> {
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
#[derive(Debug, Default)]
pub(super) struct Cubes {
    cubes: Vec<Pattern>,
    /// The cube that still holds an X and takes the next compatible test.
    open: Option<usize>,
}

impl Cubes {
    /// Returns the cube at `index`.
    pub(super) fn get(&self, index: usize) -> &Pattern {
        &self.cubes[index]
    }

    /// Adds `cube`: merged into the open cube when the two are compatible,
    /// and a new cube otherwise, which then is the open one if it holds an
    /// X. An open cube that refuses a test is closed. Returns the index
    /// of the cube that holds the test.
    pub(super) fn add(&mut self, cube: Pattern) -> usize {
        if let Some(index) = self.open {
            if let Some(merged) = merge(&self.cubes[index], &cube) {
                self.open = holds_unknown(&merged).then_some(index);
                self.cubes[index] = merged;
                return index;
            }
        }
        self.open = holds_unknown(&cube).then_some(self.cubes.len());
        self.cubes.push(cube);
        self.cubes.len() - 1
    }

    /// Adds `cube` as a cube of its own, completed by `fill` at once: it
    /// merges into no open cube and no later test merges into it. Returns
    /// the index of the cube.
    pub(super) fn add_complete(&mut self, cube: Pattern, fill: Fill) -> usize {
        let index = self.cubes.len();
        self.cubes.push(complete(&cube, fill, index));
        index
    }

    /// Removes the cube that was added last, which must not be the open
    /// one.
    pub(super) fn pop(&mut self) {
        self.cubes.pop();
    }

    /// Returns every cube completed by `fill`, in order.
    pub(super) fn finish(self, fill: Fill) -> Vec<Pattern> {
        self.cubes
            .into_iter()
            .enumerate()
            .map(|(index, cube)| complete(&cube, fill, index))
            .collect()
    }
}

fn holds_unknown(pattern: &Pattern) -> bool {
    pattern.values().contains(&Tri::Unknown)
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
