//! Single-capture (stuck-at) scan tests built from patterns of the capture
//! netlist. Written from scratch for this crate.

use super::testbench::capture_inputs;
use super::{Capture, Expect, Pattern};
use crate::fault::Netlist;
use crate::scan::Stitched;
use crate::sim::{self, FaultSimulator, Tri};

/// Builds the scan tests that replay `patterns` of
/// [`Stitched::capture_netlist`] on `stitched`, each with
/// [`Capture::Single`] and named `pN`, with `N` its index.
///
/// `capture` must be the capture netlist of `stitched`. A pattern holds one
/// value per combinational input of it; an input that is not 1 is driven
/// with 0. The expected outputs and response are the good values the
/// simulator gives for the unfilled pattern, and one left at X is
/// [`Expect::DontCare`].
///
/// # Panics
///
/// Panics if a pattern does not have one value per combinational input of
/// `capture`, or if `capture` is smaller than the capture netlist of
/// `stitched`.
pub fn single_capture(
    stitched: &Stitched,
    capture: &Netlist,
    patterns: &[sim::Pattern],
) -> Vec<Pattern> {
    let inputs = capture_inputs(stitched).len();
    let outputs = stitched.original_outputs().len();
    let reports = FaultSimulator::with_faults(capture, [])
        .simulate(patterns)
        .expect("a pattern holds one value per combinational input");
    let chains = stitched.chain_map().chains();

    patterns
        .iter()
        .enumerate()
        .map(|(index, pattern)| {
            let report = &reports[index / 64];
            let expect = |pin: usize| match report.good_outputs[pin].lane(index % 64) {
                Tri::Zero => Expect::Zero,
                Tri::One => Expect::One,
                Tri::Unknown => Expect::DontCare,
            };
            let values = pattern.values();
            let bit = |at: usize| values[at] == Tri::One;
            let mut load = Vec::with_capacity(chains.len());
            let mut response = Vec::with_capacity(chains.len());
            let mut start = 0;
            for chain in chains {
                let cells = start..start + chain.length();
                start = cells.end;
                load.push(cells.clone().map(|cell| bit(inputs + cell)).collect());
                response.push(cells.map(|cell| expect(outputs + cell)).collect());
            }
            Pattern {
                name: format!("p{index}"),
                capture: Capture::Single,
                load,
                pushed_out: Vec::new(),
                inputs: (0..inputs).map(bit).collect(),
                outputs: (0..outputs).map(expect).collect(),
                response,
            }
        })
        .collect()
}
