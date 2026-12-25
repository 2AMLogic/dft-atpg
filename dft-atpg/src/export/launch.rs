//! Launch-on-capture scan tests built from a batch of the two-frame
//! simulator. Written from scratch for this crate.

use std::fmt;

use super::{Capture, Expect, Pattern};
use crate::fault::{NetId, ScanCellId};
use crate::scan::{Design, Reset, Stitched};
use crate::sim::{self, Logic, TransitionBatchReport, Tri};

/// Why [`launch_on_capture`] built no patterns.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum LaunchError {
    /// A flip-flop has a synchronous reset. The netlist the two-frame
    /// model simulates does not hold it, so the states it predicts are not
    /// those of the design.
    SynchronousReset {
        /// The flip-flop, the first in [`ScanCellId`] order with a reset.
        flip_flop: String,
    },
    /// The logic or a primary output reads the clock. The two-frame model
    /// holds it like any primary input, which a clock is not.
    ClockRead {
        /// The clock net.
        clock: String,
    },
    /// The stitched design is not the one [`Design::stitch`] makes of the
    /// design.
    OtherDesign,
    /// The report does not have one captured bit per flip-flop and one
    /// response per observation pin of the design.
    OtherReport,
    /// The number of patterns given is not that of the batch.
    PatternCount {
        /// The number of patterns of the batch.
        expected: usize,
        /// The number given.
        found: usize,
    },
    /// A pattern does not have one value per combinational input.
    PatternLength {
        /// The pattern, numbered from 0 within the batch.
        pattern: usize,
        /// The number of combinational inputs of the netlist.
        expected: usize,
        /// The number of values found.
        found: usize,
    },
}

impl fmt::Display for LaunchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SynchronousReset { flip_flop } => write!(
                f,
                "flip-flop `{flip_flop}` has a synchronous reset, which the two-frame model does not describe"
            ),
            Self::ClockRead { clock } => write!(
                f,
                "the clock `{clock}` is read as data, which the two-frame model does not describe"
            ),
            Self::OtherDesign => f.write_str("the stitched design was not made from this design"),
            Self::OtherReport => f.write_str("the batch report is not one of this design"),
            Self::PatternCount { expected, found } => write!(
                f,
                "the batch holds {expected} patterns, but {found} were given"
            ),
            Self::PatternLength {
                pattern,
                expected,
                found,
            } => write!(
                f,
                "pattern {pattern} has {found} input values, but the netlist has {expected} combinational inputs"
            ),
        }
    }
}

impl std::error::Error for LaunchError {}

/// Builds the scan tests that replay one batch of a
/// [`TransitionSimulator`](crate::sim::TransitionSimulator) on `stitched`,
/// each with [`Capture::LaunchOnCapture`].
///
/// The simulator must have run on the netlist of `design`, the design
/// before scan, and `stitched` must be that design with scan. `patterns`
/// are the patterns of the batch `report` describes, in order: the
/// reports of one call follow `patterns.chunks(64)`. That the two belong
/// together is the caller's to see to; only their sizes are checked.
///
/// The load and the primary inputs are those of the pattern. A scanned
/// design has to be driven with 0 or 1, so an X among them becomes `fill`.
/// The expected outputs are the good values of frame 2 and the expected
/// response is the state after the second edge, both as the report has
/// them for the unfilled pattern: a response the simulator leaves at X is
/// [`Expect::DontCare`]. A filled pattern may therefore detect more faults
/// than the simulator reported, never fewer.
///
/// A pattern is named `launch on capture N`, with `N` its index among all
/// the patterns the simulator was given. A pattern with no definite
/// response is built as any other, and
/// [`Testbench::new`](super::Testbench::new) refuses it.
///
/// ```
/// use dft_atpg::export::{launch_on_capture, Capture, Testbench};
/// use dft_atpg::fault::GateKind;
/// use dft_atpg::scan::{Clock, DesignBuilder, Reset};
/// use dft_atpg::sim::{Pattern, TransitionSimulator, Tri};
///
/// let mut builder = DesignBuilder::new("toggle");
/// let clk = builder.net("clk");
/// builder.add_primary_input(clk);
/// let (q, d) = (builder.net("q"), builder.net("d"));
/// builder.add_gate(GateKind::Not, d, &[q]);
/// builder.add_flip_flop("f", d, q, Clock::rising(clk), Reset::None);
/// builder.add_primary_output(d);
/// let design = builder.build()?;
/// let stitched = design.stitch(1)?;
///
/// // The combinational inputs are clk and q.
/// let patterns = [Pattern::new([Tri::Zero, Tri::Zero])];
/// let mut simulator = TransitionSimulator::new(design.netlist());
/// let reports = simulator.simulate(&patterns)?;
/// let tests = launch_on_capture(&design, &stitched, &patterns, &reports[0], false)?;
/// assert_eq!(tests[0].capture, Capture::LaunchOnCapture);
/// Testbench::new(&stitched, tests)?;
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// # Errors
///
/// Returns a [`LaunchError`] for a design the two-frame model does not
/// describe, and for arguments that do not fit one another.
pub fn launch_on_capture(
    design: &Design,
    stitched: &Stitched,
    patterns: &[sim::Pattern],
    report: &TransitionBatchReport,
    fill: bool,
) -> Result<Vec<Pattern>, LaunchError> {
    let netlist = design.netlist();
    if let Some(flip_flop) = design
        .flip_flops()
        .iter()
        .find(|flip_flop| flip_flop.reset() != Reset::None)
    {
        return Err(LaunchError::SynchronousReset {
            flip_flop: flip_flop.name().to_owned(),
        });
    }
    if design.stitch(stitched.chain_map().num_chains()).as_ref() != Ok(stitched) {
        return Err(LaunchError::OtherDesign);
    }
    // A stitched design has flip-flops, and they share one clock.
    let clock = design.flip_flop(ScanCellId(0)).clock().net;
    if !netlist.fanout(clock).is_empty() {
        return Err(LaunchError::ClockRead {
            clock: netlist.net_name(clock).to_owned(),
        });
    }
    let outputs = netlist.primary_outputs().len();
    if report.captured.len() != design.flip_flops().len()
        || report.good_outputs.len() != netlist.combinational_outputs().len()
    {
        return Err(LaunchError::OtherReport);
    }
    if patterns.len() != report.patterns {
        return Err(LaunchError::PatternCount {
            expected: report.patterns,
            found: patterns.len(),
        });
    }
    let width = netlist.combinational_inputs().len();
    if let Some((pattern, found)) = patterns
        .iter()
        .map(|pattern| pattern.values().len())
        .enumerate()
        .find(|&(_, found)| found != width)
    {
        return Err(LaunchError::PatternLength {
            pattern,
            expected: width,
            found,
        });
    }

    // The position of the value of `net` in a pattern.
    let position = |net: NetId| {
        netlist
            .combinational_inputs()
            .iter()
            .position(|&input| input == net)
            .expect("primary inputs and flip-flop outputs are combinational inputs")
    };
    // The flip-flop of the design behind each position of each chain. The
    // stitcher numbers its cells in chain order, so they are matched by
    // name.
    let chains: Vec<Vec<ScanCellId>> = stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| {
            chain
                .flip_flops()
                .iter()
                .map(|&scanned| {
                    let name = stitched.design().flip_flop(scanned).name();
                    netlist
                        .scan_cells()
                        .find(|&cell| design.flip_flop(cell).name() == name)
                        .expect("stitching keeps every flip-flop")
                })
                .collect()
        })
        .collect();

    let tests = patterns.iter().enumerate().map(|(lane, pattern)| {
        let bit = |net: NetId| match pattern.values()[position(net)] {
            Tri::Zero => false,
            Tri::One => true,
            Tri::Unknown => fill,
        };
        let expect = |word: &Logic| match word.lane(lane) {
            Tri::Zero => Expect::Zero,
            Tri::One => Expect::One,
            Tri::Unknown => Expect::DontCare,
        };
        Pattern {
            name: format!("launch on capture {}", report.first_pattern + lane),
            capture: Capture::LaunchOnCapture,
            load: chains
                .iter()
                .map(|chain| {
                    chain
                        .iter()
                        .map(|&cell| bit(netlist.scan_cell(cell).q))
                        .collect()
                })
                .collect(),
            inputs: netlist
                .primary_inputs()
                .iter()
                .filter(|&&net| net != clock)
                .map(|&net| bit(net))
                .collect(),
            outputs: report.good_outputs[..outputs].iter().map(expect).collect(),
            response: chains
                .iter()
                .map(|chain| {
                    chain
                        .iter()
                        .map(|&cell| expect(&report.good_outputs[outputs + cell.index()]))
                        .collect()
                })
                .collect(),
        }
    });
    Ok(tests.collect())
}
