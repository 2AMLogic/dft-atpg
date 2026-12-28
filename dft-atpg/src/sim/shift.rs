//! Two-frame launch-on-shift simulation of transition faults.
//!
//! Launch on shift, also called skewed load (J. Savir, "Skewed-load
//! transition test: part I, calculus", Proceedings of the International
//! Test Conference, 1992), launches the change with the last edge of the
//! scan load instead of a functional capture. Frame 1 is therefore set up
//! through the scan chain and is not tied to what the logic can compute.
//! Provenance: original construction from first principles.
//!
//! A chain lists its flip-flops in shift order, position 0 reading the scan
//! input. One shift moves the bit at position `i` to position `i + 1`, so
//! with the loaded state known, the state one shift earlier is too:
//!
//! - **Frame 1** holds, at position `i`, the bit that ends at position
//!   `i + 1`. The last position of a chain holds the bit the final shift
//!   *pushes out* of the chain. A pattern does not fix that bit: it is an
//!   optional input of [`ShiftPattern`], and X when it is not given. A
//!   chain of length 1 holds nothing but that bit. Nothing is observed in
//!   frame 1.
//! - **Frame 2** holds the fully loaded state. Its values at the primary
//!   outputs and at the flip-flop data inputs, the pins of
//!   [`combinational_outputs`](Netlist::combinational_outputs), are the
//!   response of the test.
//!
//! The primary inputs are held over both frames. The netlist simulated is
//! the one before scan, [`Design::netlist`], so faults of the scan path
//! itself are not modelled. On a tester, `scan_en` is 1 at the launch edge,
//! the last shift, and must be 0 at the capture edge: it has to change
//! within one functional clock period. The simulator assumes that it does.
//!
//! A fault is definitely detected as under launch on capture (see
//! [`TransitionSimulator`](super::TransitionSimulator)): frame 1 leaves the
//! site at a definite value the delayed edge starts from, and frame 2
//! definitely detects the site stuck at it. A reported detection holds
//! under every 0/1 completion of the pattern and of the pushed-out bits.
//!
//! # The chain order
//!
//! It is taken from the [`ChainMap`](crate::scan::ChainMap) of a
//! [`Stitched`] design. The stitched design has its own cell identities, so
//! its flip-flops are matched to those of the design before scan **by
//! name**, and every flip-flop of the design must be in exactly one chain.
//!
//! A design with a flip-flop that has a reset is refused: [`Design::netlist`]
//! leaves the reset out, so it would predict wrong captured states.
//!
//! ```
//! use dft_atpg::fault::{FaultSite, GateKind};
//! use dft_atpg::scan::{Clock, DesignBuilder, Reset};
//! use dft_atpg::sim::{LaunchOnShiftSimulator, Pattern, ShiftPattern, Tri};
//!
//! // Two flip-flops that hold their state, `first` observed. No captured
//! // state ever differs from the launch state, but a shift does.
//! let mut builder = DesignBuilder::new("hold");
//! let clk = builder.net("clk");
//! builder.add_primary_input(clk);
//! let (qa, qb, y) = (builder.net("qa"), builder.net("qb"), builder.net("y"));
//! builder.add_gate(GateKind::Buf, y, &[qa]);
//! builder.add_primary_output(y);
//! builder.add_flip_flop("first", qa, qa, Clock::rising(clk), Reset::None);
//! builder.add_flip_flop("second", qb, qb, Clock::rising(clk), Reset::None);
//! let design = builder.build()?;
//! let stitched = design.stitch(1)?;
//! let slow = FaultSite::Stem(y).slow_to_rise();
//!
//! // Load `first` = 1 and `second` = 0: one shift earlier `first` held the
//! // 0 that is now in `second`, so `y` rises at the last shift.
//! let mut simulator = LaunchOnShiftSimulator::with_faults(&design, &stitched, [slow])?;
//! let reports = simulator.simulate(&[ShiftPattern::new(Pattern::new([
//!     Tri::Zero,
//!     Tri::One,
//!     Tri::Zero,
//! ]))])?;
//!
//! assert_eq!(reports[0].launch_state[0].lane(0), Tri::Zero);
//! // The bit pushed out of the chain was not given.
//! assert_eq!(reports[0].launch_state[1].lane(0), Tri::Unknown);
//! assert_eq!(reports[0].detections[0].lanes, 1);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::collections::HashMap;
use std::fmt;

use super::transition::Worklist;
use super::{
    FaultSimulator, LaunchScheme, Logic, Pattern, SimulationError, TransitionDetection,
    TransitionFaultLanes, Tri,
};
use crate::fault::{Netlist, TransitionFault};
use crate::scan::{Design, Reset, Stitched};

/// One launch-on-shift test: the loaded state with the primary inputs, and
/// what is known of the bits the last shift pushes out of the chains.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShiftPattern {
    pattern: Pattern,
    /// One bit per chain, or none at all.
    pushed_out: Vec<Tri>,
}

impl ShiftPattern {
    /// Creates a test from `pattern`: the value of every combinational
    /// input of the netlist before scan, the flip-flop outputs holding the
    /// fully loaded state. Every pushed-out bit is X.
    pub fn new(pattern: Pattern) -> Self {
        Self {
            pattern,
            pushed_out: Vec::new(),
        }
    }

    /// Gives the bit the last shift pushes out of each chain, the one its
    /// last flip-flop holds in frame 1: one value per chain, chain 0 first.
    /// X stands for a bit that is not known. An empty list gives no bit.
    /// The simulator checks the count when the test is simulated.
    pub fn with_pushed_out(mut self, bits: impl Into<Vec<Tri>>) -> Self {
        self.pushed_out = bits.into();
        self
    }

    /// Returns the primary inputs and the loaded state.
    pub fn pattern(&self) -> &Pattern {
        &self.pattern
    }

    /// Returns the pushed-out bits as given, empty when none were.
    pub fn pushed_out(&self) -> &[Tri] {
        &self.pushed_out
    }
}

/// Why a [`LaunchOnShiftSimulator`] was not created.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum LaunchOnShiftError {
    /// A flip-flop of the design has a reset, which its netlist does not
    /// model.
    Reset {
        /// The flip-flop.
        flip_flop: String,
    },
    /// A chain holds a flip-flop the design does not have.
    NotInDesign {
        /// The flip-flop.
        flip_flop: String,
    },
    /// A flip-flop of the design is in no chain.
    NotInChain {
        /// The flip-flop.
        flip_flop: String,
    },
}

impl fmt::Display for LaunchOnShiftError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LaunchOnShiftError::Reset { flip_flop } => write!(
                f,
                "flip-flop `{flip_flop}` has a reset, which launch-on-shift simulation does not model"
            ),
            LaunchOnShiftError::NotInDesign { flip_flop } => write!(
                f,
                "the chain map holds flip-flop `{flip_flop}`, which the design does not have"
            ),
            LaunchOnShiftError::NotInChain { flip_flop } => {
                write!(f, "flip-flop `{flip_flop}` of the design is in no scan chain")
            }
        }
    }
}

impl std::error::Error for LaunchOnShiftError {}

/// The two frames of one batch of up to 64 launch-on-shift tests and, for
/// every fault in the worklist when the batch began, the tests that
/// detected it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LaunchOnShiftBatchReport {
    /// The index of the batch's first test among all the tests the
    /// simulator has been given, in input order.
    pub first_pattern: usize,
    /// How many tests the batch holds, from 1 to 64.
    pub patterns: usize,
    /// The state of frame 1, one shift before the load is complete: the
    /// value of every flip-flop output, in the cell order of the design.
    /// Nothing captured it. The lanes at `patterns` and above are X.
    pub launch_state: Vec<Logic>,
    /// The good circuit's value at every observation pin in frame 2, in the
    /// order of [`Netlist::combinational_outputs`]: the primary outputs,
    /// then the state the capture edge takes. The lanes at `patterns` and
    /// above are X.
    pub good_outputs: Vec<Logic>,
    /// Every fault of the worklist when the batch began, in raw order.
    pub detections: Vec<TransitionFaultLanes>,
}

impl LaunchOnShiftBatchReport {
    /// Returns [`LaunchScheme::OnShift`], the scheme of this report.
    pub const fn scheme(&self) -> LaunchScheme {
        LaunchScheme::OnShift
    }
}

/// Where a flip-flop's frame-1 value comes from.
#[derive(Clone, Copy)]
pub(crate) enum Source {
    /// The loaded bit of the flip-flop after it, at this position among the
    /// combinational inputs.
    Loaded(usize),
    /// The bit pushed out of this chain.
    PushedOut(usize),
}

/// Simulates the transition faults of a scan design over two frames per
/// test, launched on shift.
///
/// The faults are those of the netlist before scan,
/// [`Design::netlist`]. The faults a batch detects leave the worklist when
/// the batch ends.
pub struct LaunchOnShiftSimulator<'a> {
    /// Evaluates frame 1, fault-free, and keeps its good value of every
    /// net.
    launch: FaultSimulator<'a>,
    worklist: Worklist<'a>,
    /// Indexed by the scan cell of the design.
    sources: Vec<Source>,
    chains: usize,
}

impl<'a> LaunchOnShiftSimulator<'a> {
    /// Creates a simulator for every transition fault of `design`,
    /// uncollapsed, with the chain order of `stitched`.
    ///
    /// # Errors
    ///
    /// Returns the first of: a flip-flop of the design with a reset, in
    /// cell order; a flip-flop of a chain the design does not have, in
    /// chain and shift order; a flip-flop of the design in no chain, in
    /// cell order.
    pub fn new(design: &'a Design, stitched: &Stitched) -> Result<Self, LaunchOnShiftError> {
        Self::with_worklist(design, stitched, Worklist::all(design.netlist()))
    }

    /// Creates a simulator for `faults` of the netlist of `design`, in raw
    /// fault order and without repeats. The representatives of
    /// [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults)
    /// give a collapsed run: a class is detected exactly when its
    /// representative is, under launch on shift as under launch on capture.
    ///
    /// # Errors
    ///
    /// Returns what [`new`](Self::new) returns.
    ///
    /// # Panics
    ///
    /// Panics if a fault names a site outside the netlist.
    pub fn with_faults(
        design: &'a Design,
        stitched: &Stitched,
        faults: impl IntoIterator<Item = TransitionFault>,
    ) -> Result<Self, LaunchOnShiftError> {
        let worklist = Worklist::chosen(design.netlist(), faults);
        Self::with_worklist(design, stitched, worklist)
    }

    fn with_worklist(
        design: &'a Design,
        stitched: &Stitched,
        worklist: Worklist<'a>,
    ) -> Result<Self, LaunchOnShiftError> {
        Ok(Self::assemble(
            sources(design, stitched)?,
            stitched.chain_map().num_chains(),
            worklist,
        ))
    }

    /// Creates a simulator for `faults` of the netlist before scan, in raw
    /// fault order and without repeats, from the frame-1 `sources` of its
    /// scan cells that [`sources`] lists for a chain map that fits, and
    /// the number of chains. The chain map is not checked again.
    ///
    /// # Panics
    ///
    /// Panics if a fault names a site outside the netlist.
    pub(crate) fn with_sources(
        netlist: &'a Netlist,
        sources: Vec<Source>,
        chains: usize,
        faults: impl IntoIterator<Item = TransitionFault>,
    ) -> Self {
        Self::assemble(sources, chains, Worklist::chosen(netlist, faults))
    }

    fn assemble(sources: Vec<Source>, chains: usize, worklist: Worklist<'a>) -> Self {
        Self {
            launch: FaultSimulator::with_faults(worklist.netlist, []),
            sources,
            chains,
            worklist,
        }
    }

    /// Returns the netlist being simulated, the one before scan.
    pub fn netlist(&self) -> &'a Netlist {
        self.worklist.netlist
    }

    /// Returns [`LaunchScheme::OnShift`].
    pub const fn scheme(&self) -> LaunchScheme {
        LaunchScheme::OnShift
    }

    /// Returns how many tests the simulator has been given.
    pub fn patterns_simulated(&self) -> usize {
        self.worklist.patterns_simulated
    }

    /// Returns every detection so far, in test order and, for one test, in
    /// raw fault order.
    pub fn detections(&self) -> &[TransitionDetection] {
        &self.worklist.detections
    }

    /// Returns the faults still in the worklist, in raw order.
    pub fn undetected(&self) -> &[TransitionFault] {
        &self.worklist.active
    }

    /// Returns whether `fault` was in the worklist and has been detected.
    pub fn detected(&self, fault: TransitionFault) -> bool {
        self.worklist.seen.contains(&fault)
    }

    /// Returns the lanes of the batch simulated last at which each
    /// observation pin definitely detects `fault`, as
    /// [`TransitionSimulator::detection_points`](super::TransitionSimulator::detection_points)
    /// does, with frame 1 made by shifting: a cell whose frame-1 bit is an
    /// unknown pushed-out bit launches nothing.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the netlist.
    pub fn detection_points(&mut self, fault: TransitionFault) -> Vec<u64> {
        self.worklist.detection_points(fault)
    }

    /// Checks `tests` against the netlist and the chain map before
    /// anything is simulated, as [`simulate`](Self::simulate) does.
    pub(crate) fn check(&self, tests: &[ShiftPattern]) -> Result<(), SimulationError> {
        check_tests(self.netlist(), self.chains, tests)
    }

    /// Simulates `tests` in batches of 64, two frames each, and returns one
    /// report per batch.
    ///
    /// An empty slice returns no report. After each batch the faults it
    /// detected are recorded and dropped.
    ///
    /// # Errors
    ///
    /// Before simulating any test, returns
    /// [`SimulationError::PatternLength`] for the first whose pattern does
    /// not have one value per combinational input and otherwise
    /// [`SimulationError::PushedOutLength`] for the first that gives
    /// pushed-out bits but not one per chain.
    pub fn simulate(
        &mut self,
        tests: &[ShiftPattern],
    ) -> Result<Vec<LaunchOnShiftBatchReport>, SimulationError> {
        check_tests(self.netlist(), self.chains, tests)?;
        let loaded: Vec<Pattern> = tests.iter().map(|test| test.pattern.clone()).collect();
        Ok(tests
            .chunks(64)
            .zip(loaded.chunks(64))
            .map(|(tests, loaded)| self.simulate_batch(tests, loaded))
            .collect())
    }

    /// Runs the two frames of one batch. `loaded` holds the patterns of
    /// `tests`, which are frame 2 as they stand.
    fn simulate_batch(
        &mut self,
        tests: &[ShiftPattern],
        loaded: &[Pattern],
    ) -> LaunchOnShiftBatchReport {
        let netlist = self.worklist.netlist;
        let held = netlist.primary_inputs().len();
        let earlier: Vec<Pattern> = tests
            .iter()
            .map(|test| {
                let loaded = test.pattern.values();
                let mut values = loaded[..held].to_vec();
                values.extend(self.sources.iter().map(|&source| match source {
                    Source::Loaded(position) => loaded[position],
                    Source::PushedOut(chain) => {
                        test.pushed_out.get(chain).copied().unwrap_or(Tri::Unknown)
                    }
                }));
                Pattern::new(values)
            })
            .collect();
        self.launch
            .simulate(&earlier)
            .expect("a derived frame has one value per combinational input");
        let launched = self.launch.good_values();
        let launch_state = netlist
            .pseudo_primary_inputs()
            .iter()
            .map(|&net| launched[net.index()])
            .collect();
        let batch = self.worklist.capture(launched, loaded);

        LaunchOnShiftBatchReport {
            first_pattern: batch.first_pattern,
            patterns: tests.len(),
            launch_state,
            good_outputs: batch.good_outputs,
            detections: batch.detections,
        }
    }
}

/// Checks that every test has one value per combinational input of
/// `netlist` and, when it gives pushed-out bits, one per chain, before
/// anything is simulated.
pub(crate) fn check_tests(
    netlist: &Netlist,
    chains: usize,
    tests: &[ShiftPattern],
) -> Result<(), SimulationError> {
    let expected = netlist.combinational_inputs().len();
    if let Some((pattern, found)) = tests
        .iter()
        .enumerate()
        .map(|(pattern, test)| (pattern, test.pattern.values().len()))
        .find(|(_, found)| *found != expected)
    {
        return Err(SimulationError::PatternLength {
            pattern,
            expected,
            found,
        });
    }
    if let Some((pattern, test)) = tests
        .iter()
        .enumerate()
        .find(|(_, test)| !test.pushed_out.is_empty() && test.pushed_out.len() != chains)
    {
        return Err(SimulationError::PushedOutLength {
            pattern,
            expected: chains,
            found: test.pushed_out.len(),
        });
    }
    Ok(())
}

/// Returns where the frame-1 value of every flip-flop of `design` comes
/// from, with the chains of `stitched`.
pub(crate) fn sources(
    design: &Design,
    stitched: &Stitched,
) -> Result<Vec<Source>, LaunchOnShiftError> {
    if let Some(flip_flop) = design
        .flip_flops()
        .iter()
        .find(|flip_flop| flip_flop.reset() != Reset::None)
    {
        return Err(LaunchOnShiftError::Reset {
            flip_flop: flip_flop.name().to_owned(),
        });
    }
    let netlist = design.netlist();
    let cells: HashMap<&str, usize> = netlist
        .scan_cells()
        .map(|cell| (design.flip_flop(cell).name(), cell.index()))
        .collect();
    let held = netlist.primary_inputs().len();

    let mut sources = vec![None; netlist.num_scan_cells()];
    for (index, chain) in stitched.chain_map().chains().iter().enumerate() {
        // The cells of the design along the chain, in shift order.
        let order = chain
            .flip_flops()
            .iter()
            .map(|&scanned| {
                let name = stitched.design().flip_flop(scanned).name();
                cells
                    .get(name)
                    .copied()
                    .ok_or_else(|| LaunchOnShiftError::NotInDesign {
                        flip_flop: name.to_owned(),
                    })
            })
            .collect::<Result<Vec<usize>, _>>()?;
        for (position, &cell) in order.iter().enumerate() {
            sources[cell] = Some(match order.get(position + 1) {
                Some(&next) => Source::Loaded(held + next),
                None => Source::PushedOut(index),
            });
        }
    }
    // The names of a stitched design are unique, so no cell was listed
    // twice; of two flip-flops of `design` with one name, one has no source.
    netlist
        .scan_cells()
        .zip(sources)
        .map(|(cell, source)| {
            source.ok_or_else(|| LaunchOnShiftError::NotInChain {
                flip_flop: design.flip_flop(cell).name().to_owned(),
            })
        })
        .collect()
}
