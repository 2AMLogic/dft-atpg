//! Launch-on-capture and launch-on-shift scan tests built from a batch of
//! the two-frame simulators. Written from scratch for this crate.

use std::fmt;

use super::{Capture, Expect, Pattern};
use crate::fault::{Driver, NetId, Netlist, ScanCellId};
use crate::scan::{Design, Reset, Stitched};
use crate::sim::{self, LaunchOnShiftBatchReport, Logic, TransitionBatchReport, Tri};

/// Why [`launch_on_capture`] or [`launch_on_shift`] built no patterns.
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
    /// The report does not have one bit of state per flip-flop and one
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
    /// A test gives pushed-out bits, but not one per chain. A test that
    /// gives none leaves every bit unknown.
    PushedOutLength {
        /// The test, numbered from 0 within the batch.
        pattern: usize,
        /// The number of chains.
        expected: usize,
        /// The number of bits found.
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
            Self::PatternCount { expected, found } => {
                write!(
                    f,
                    "the batch holds {expected} patterns, but {found} were given"
                )
            }
            Self::PatternLength {
                pattern,
                expected,
                found,
            } => {
                write!(
                    f,
                    "pattern {pattern} has {found} input values, but the netlist has {expected} combinational inputs"
                )
            }
            Self::PushedOutLength {
                pattern,
                expected,
                found,
            } => write!(
                f,
                "pattern {pattern} has {found} pushed-out bits, but the design has {expected} chains"
            ),
        }
    }
}

impl std::error::Error for LaunchError {}

/// Checks that a stitched design can be used for launch on capture and
/// launch on shift, independently of any generated patterns or reports.
///
/// # Errors
///
/// Returns [`LaunchError`] if `stitched` was not made from `design`, a
/// flip-flop has a reset, or logic or a primary output reads the clock.
pub fn validate_transition_design(design: &Design, stitched: &Stitched) -> Result<(), LaunchError> {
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
    if !design.netlist().fanout(clock).is_empty() {
        return Err(LaunchError::ClockRead {
            clock: design.netlist().net_name(clock).to_owned(),
        });
    }
    Ok(())
}

/// A design before and after scan that the two-frame model describes, with
/// what both exporters read of it.
struct Scanned<'a> {
    netlist: &'a Netlist,
    /// The flip-flop of the design behind each position of each chain.
    chains: Vec<Vec<ScanCellId>>,
    clock: NetId,
    /// The flip-flops of the design.
    cells: usize,
    /// The values of a pattern that are primary inputs, which come first.
    inputs: usize,
    /// The observation pins that are primary outputs, which come first.
    outputs: usize,
}

impl<'a> Scanned<'a> {
    /// Returns `design` with `stitched`, once the two-frame model
    /// describes the design and `stitched` is its scan insertion.
    fn new(design: &'a Design, stitched: &Stitched) -> Result<Self, LaunchError> {
        validate_transition_design(design, stitched)?;
        let netlist = design.netlist();
        let clock = design.flip_flop(ScanCellId(0)).clock().net;
        let cells = design.flip_flops().len();
        let chains = stitch_chains(design, stitched);
        let inputs = netlist.primary_inputs().len();
        let outputs = netlist.primary_outputs().len();
        Ok(Self {
            netlist,
            chains,
            clock,
            cells,
            inputs,
            outputs,
        })
    }

    /// Returns [`LaunchError::OtherReport`] unless a report of this design
    /// holds `state` bits of state and `pins` responses.
    fn check_report(&self, state: usize, pins: usize) -> Result<(), LaunchError> {
        if state != self.cells || pins != self.netlist.combinational_outputs().len() {
            return Err(LaunchError::OtherReport);
        }
        Ok(())
    }

    /// Checks that `patterns` are `count` in number and that each has one
    /// value per combinational input.
    fn check_patterns<'b>(
        &self,
        patterns: impl ExactSizeIterator<Item = &'b [Tri]>,
        count: usize,
    ) -> Result<(), LaunchError> {
        if patterns.len() != count {
            return Err(LaunchError::PatternCount {
                expected: count,
                found: patterns.len(),
            });
        }
        let width = self.netlist.combinational_inputs().len();
        if let Some((pattern, found)) = patterns
            .map(|values| values.len())
            .enumerate()
            .find(|&(_, found)| found != width)
        {
            return Err(LaunchError::PatternLength {
                pattern,
                expected: width,
                found,
            });
        }
        Ok(())
    }

    /// Returns the state `pattern` loads, one vector per chain. The state
    /// values of a pattern are those after its primary inputs, one per
    /// flip-flop.
    fn load(&self, pattern: &sim::Pattern, fill: bool) -> Vec<Vec<bool>> {
        let state = &pattern.values()[self.inputs..];
        self.chains
            .iter()
            .map(|chain| {
                chain
                    .iter()
                    .map(|&cell| filled(state[cell.index()], fill))
                    .collect()
            })
            .collect()
    }

    /// Returns the primary inputs of `pattern` other than the clock, which
    /// the bench drives itself.
    fn inputs(&self, pattern: &sim::Pattern, fill: bool) -> Vec<bool> {
        pattern.values()[..self.inputs]
            .iter()
            .zip(self.netlist.primary_inputs())
            .filter(|&(_, &net)| net != self.clock)
            .map(|(&value, _)| filled(value, fill))
            .collect()
    }

    /// Returns what the test at lane `lane` of a batch whose good values at
    /// the observation pins were `good_outputs` expects: its primary
    /// outputs and, per chain, its response. A value the simulator left at
    /// X is [`Expect::DontCare`].
    fn expected(&self, good_outputs: &[Logic], lane: usize) -> (Vec<Expect>, Vec<Vec<Expect>>) {
        let expect = |word: &Logic| match word.lane(lane) {
            Tri::Zero => Expect::Zero,
            Tri::One => Expect::One,
            Tri::Unknown => Expect::DontCare,
        };
        let outputs = good_outputs[..self.outputs].iter().map(expect).collect();
        let response = self
            .chains
            .iter()
            .map(|chain| {
                chain
                    .iter()
                    .map(|&cell| expect(&good_outputs[self.outputs + cell.index()]))
                    .collect()
            })
            .collect();
        (outputs, response)
    }
}

/// Returns `value` as a bit to drive a scanned design with, `fill` for an
/// unknown one.
fn filled(value: Tri, fill: bool) -> bool {
    match value {
        Tri::Zero => false,
        Tri::One => true,
        Tri::Unknown => fill,
    }
}

/// Returns the flip-flop of `design` behind each position of each chain
/// of `stitched`, which [`Design::stitch`] made of it: the stitcher gives
/// a scanned flip-flop the Q net of the flip-flop it replaces, and in the
/// design before scan each Q is driven by its scan cell.
fn stitch_chains(design: &Design, stitched: &Stitched) -> Vec<Vec<ScanCellId>> {
    let netlist = design.netlist();
    let scanned = stitched.design().netlist();
    stitched
        .chain_map()
        .chains()
        .iter()
        .map(|chain| {
            chain
                .flip_flops()
                .iter()
                .map(|&cell| match netlist.driver(scanned.scan_cell(cell).q) {
                    Driver::PseudoPrimaryInput(cell) => cell,
                    _ => unreachable!("a scanned Q is the Q of a flip-flop of the design"),
                })
                .collect()
        })
        .collect()
}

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
    let scanned = Scanned::new(design, stitched)?;
    scanned.check_report(report.captured.len(), report.good_outputs.len())?;
    scanned.check_patterns(patterns.iter().map(sim::Pattern::values), report.patterns)?;
    Ok(patterns
        .iter()
        .enumerate()
        .map(|(lane, pattern)| {
            let (outputs, response) = scanned.expected(&report.good_outputs, lane);
            Pattern {
                name: format!("launch on capture {}", report.first_pattern + lane),
                capture: Capture::LaunchOnCapture,
                load: scanned.load(pattern, fill),
                pushed_out: Vec::new(),
                inputs: scanned.inputs(pattern, fill),
                outputs,
                response,
            }
        })
        .collect())
}

/// Builds the scan tests that replay one batch of a
/// [`LaunchOnShiftSimulator`](crate::sim::LaunchOnShiftSimulator) on
/// `stitched`, each with [`Capture::LaunchOnShift`].
///
/// The simulator must have run on `design` and `stitched`, and `tests`
/// are the tests of the batch `report` describes, in order: the reports
/// of one call follow `tests.chunks(64)`. That the two belong together is
/// the caller's to see to; only their sizes are checked.
///
/// The load is the loaded state of the test, with the primary inputs held
/// over both frames, and the expected outputs and response are the good
/// values of frame 2 at the observation pins, as the report has them for
/// the unfilled test. The bench shifts the load in behind the bit the
/// launch edge pushes out of each chain, which is
/// [`pushed_out`](crate::sim::ShiftPattern::pushed_out) where the test
/// gives it. A scanned design has to be driven with 0 or 1, so an X among
/// the load, the primary inputs and the pushed-out bits, and a pushed-out
/// bit the test leaves out, become `fill`. An expected value the
/// simulator left at X is [`Expect::DontCare`].
///
/// A test is named `launch on shift N`, with `N` its index among all the
/// tests the simulator was given.
///
/// ```
/// use dft_atpg::export::{launch_on_shift, Capture, Expect, Testbench};
/// use dft_atpg::fault::GateKind;
/// use dft_atpg::scan::{Clock, DesignBuilder, Reset};
/// use dft_atpg::sim::{LaunchOnShiftSimulator, Pattern, ShiftPattern, Tri};
///
/// let mut builder = DesignBuilder::new("hold");
/// let clk = builder.net("clk");
/// builder.add_primary_input(clk);
/// let (qa, qb, y) = (builder.net("qa"), builder.net("qb"), builder.net("y"));
/// builder.add_gate(GateKind::Buf, y, &[qa]);
/// builder.add_primary_output(y);
/// builder.add_flip_flop("first", qa, qa, Clock::rising(clk), Reset::None);
/// builder.add_flip_flop("second", qb, qb, Clock::rising(clk), Reset::None);
/// let design = builder.build()?;
/// let stitched = design.stitch(1)?;
///
/// // The combinational inputs are clk, qa and qb, and the chain is
/// // `first` then `second`. One shift before `qa` = 1 and `qb` = 0, `qa`
/// // held the 0 now in `qb` and `qb` the pushed-out bit.
/// let tests = [ShiftPattern::new(Pattern::new([Tri::Zero, Tri::One, Tri::Zero]))
///     .with_pushed_out([Tri::One])];
/// let mut simulator = LaunchOnShiftSimulator::new(&design, &stitched)?;
/// let reports = simulator.simulate(&tests)?;
/// let scan_tests = launch_on_shift(&design, &stitched, &tests, &reports[0], false)?;
/// assert_eq!(scan_tests[0].capture, Capture::LaunchOnShift);
/// assert_eq!(scan_tests[0].load, [vec![true, false]]);
/// assert_eq!(scan_tests[0].pushed_out, [true]);
/// // `y` rises at the launch edge, and the capture leaves the load as it is.
/// assert_eq!(scan_tests[0].outputs, [Expect::One]);
/// assert_eq!(scan_tests[0].response, [vec![Expect::One, Expect::Zero]]);
/// Testbench::new(&stitched, scan_tests)?;
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
///
/// # Errors
///
/// Returns a [`LaunchError`] for a design the two-frame model does not
/// describe, for arguments that do not fit one another, and for a test
/// that gives pushed-out bits but not one per chain.
pub fn launch_on_shift(
    design: &Design,
    stitched: &Stitched,
    tests: &[sim::ShiftPattern],
    report: &LaunchOnShiftBatchReport,
    fill: bool,
) -> Result<Vec<Pattern>, LaunchError> {
    let scanned = Scanned::new(design, stitched)?;
    scanned.check_report(report.launch_state.len(), report.good_outputs.len())?;
    scanned.check_patterns(
        tests.iter().map(|test| test.pattern().values()),
        report.patterns,
    )?;
    let chains = scanned.chains.len();
    if let Some((pattern, found)) = tests.iter().enumerate().find_map(|(pattern, test)| {
        let found = test.pushed_out().len();
        (found != 0 && found != chains).then_some((pattern, found))
    }) {
        return Err(LaunchError::PushedOutLength {
            pattern,
            expected: chains,
            found,
        });
    }
    Ok(tests
        .iter()
        .enumerate()
        .map(|(lane, test)| {
            let (outputs, response) = scanned.expected(&report.good_outputs, lane);
            Pattern {
                name: format!("launch on shift {}", report.first_pattern + lane),
                capture: Capture::LaunchOnShift,
                load: scanned.load(test.pattern(), fill),
                // An X, and a bit the test leaves out, become the fill.
                pushed_out: (0..chains)
                    .map(|chain| {
                        filled(
                            test.pushed_out()
                                .get(chain)
                                .copied()
                                .unwrap_or(Tri::Unknown),
                            fill,
                        )
                    })
                    .collect(),
                inputs: scanned.inputs(test.pattern(), fill),
                outputs,
                response,
            }
        })
        .collect())
}
