//! Test generation for every representative of a netlist, with fault
//! dropping and compaction.
//!
//! # Sources
//!
//! Provenance: original construction from first principles, over the
//! per-target generator [`Atpg`], the bit-parallel [`FaultSimulator`] and
//! the two compactions of [`compaction`]. The only rule is that a
//! representative counts as detected when the simulator definitely detects
//! it, never when a generator claims to have a test for it.
//!
//! # The run
//!
//! [`Flow::run`] takes the representatives of [`CollapsedFaults`] in their
//! order and asks [`Atpg::generate`] for each one that no pattern so far
//! definitely detects. That is fault dropping: a pattern tested against
//! the representatives still undetected removes each one it detects from
//! the work of the generator.
//!
//! - A [`Detected`](Outcome::Detected) answer is a test cube. With
//!   compaction on, it is merged into the open cube of the dynamic
//!   compaction or starts a new one, and the cube that holds it is
//!   simulated against the representatives still undetected. Every one it
//!   definitely detects is dropped. Should the simulator not confirm the
//!   target, the target is [`Aborted`](Status::Aborted) as an unverified
//!   model, as [`Atpg`] reports one.
//! - [`Redundant`](Outcome::Redundant) and [`Aborted`](Outcome::Aborted)
//!   are recorded as they stand.
//!
//! The cubes are then completed by the [`Fill`] and compacted in reverse
//! order by re-simulation, which keeps exactly the patterns the detected
//! set needs ([`compact`]). A fresh simulation of the final binary
//! patterns gives every representative its [`Status`]: detected when a
//! final pattern definitely detects it, and otherwise what the generator
//! recorded. So an aborted target that a later pattern detects is
//! detected, and `detected` is always what the final patterns detect.
//!
//! # Without compaction
//!
//! [`Flow::compaction`] switches both compactions off. A test is then a
//! cube of its own, completed by the [`Fill`] as it comes and simulated
//! as that binary pattern for fault dropping. No cube merges into
//! another, no pattern is dropped, and the patterns are the cubes in
//! target order. A cube whose target the simulator does not confirm is
//! left out. The report is made the same way.
//!
//! Each run depends on nothing but the netlist and the configuration, so
//! the same inputs give the same patterns and the same report.
//!
//! ```
//! use dft_atpg::atpg::{Fill, Flow, Status};
//! use dft_atpg::fault::{FaultSite, GateKind, NetlistBuilder};
//! use dft_atpg::sim::Tri;
//!
//! let mut builder = NetlistBuilder::new();
//! let (a, b) = (builder.net("a"), builder.net("b"));
//! let (y, z) = (builder.net("y"), builder.net("z"));
//! builder.add_primary_input(a);
//! builder.add_primary_input(b);
//! builder.add_gate(GateKind::Not, y, &[a]);
//! builder.add_gate(GateKind::Not, z, &[b]);
//! builder.add_primary_output(y);
//! builder.add_primary_output(z);
//! let netlist = builder.build()?;
//!
//! // Every fault of an inverter needs its own input alone, so the cubes
//! // are `0X` and `1X` for `y`, then `X0` and `X1` for `z`. The first
//! // refuses the second, which then takes `X0` as `10`. Completed with 0,
//! // the first cube detects only what `01` does, and two patterns remain.
//! let test_set = Flow::new(&netlist).fill(Fill::Zero).run();
//! assert_eq!(test_set.counters().targets, 4);
//! assert_eq!(test_set.counters().cubes, 3);
//! assert_eq!(test_set.summary().detected, 4);
//! assert_eq!(test_set.statuses(), [Status::Detected; 4]);
//! let patterns: Vec<String> = test_set
//!     .patterns()
//!     .iter()
//!     .map(|pattern| pattern.values().iter().map(|value| value.to_string()).collect())
//!     .collect();
//! assert_eq!(patterns, ["10", "01"]);
//! # Ok::<(), dft_atpg::fault::NetlistError>(())
//! ```

use std::collections::HashSet;
use std::slice;

use super::compaction::{compact, Cubes, Fill};
use super::report::{Status, Summary};
use super::{Aborted, Atpg, Outcome, Statistics};
use crate::fault::{CollapsedFaults, FaultCoverage, Netlist, StuckAtFault};
use crate::podem;
use crate::sat;
use crate::sim::{FaultSimulator, Pattern};

/// Test generation for every representative of one [`Netlist`].
pub struct Flow<'a> {
    atpg: Atpg<'a>,
    fill: Fill,
    compaction: bool,
}

impl<'a> Flow<'a> {
    /// Creates a flow for `netlist`, with neither method of its [`Atpg`]
    /// limited, with [`Fill::DEFAULT`] and with compaction on.
    pub fn new(netlist: &'a Netlist) -> Self {
        Self {
            atpg: Atpg::new(netlist),
            fill: Fill::DEFAULT,
            compaction: true,
        }
    }

    /// Sets the PODEM budget of every target, in the units of
    /// [`podem::Limits`].
    pub fn podem_limits(mut self, limits: podem::Limits) -> Self {
        self.atpg = self.atpg.podem_limits(limits);
        self
    }

    /// Sets the solver budget of every target that goes to the miter, in
    /// the units of [`sat::Limits`].
    pub fn sat_limits(mut self, limits: sat::Limits) -> Self {
        self.atpg = self.atpg.sat_limits(limits);
        self
    }

    /// Sets how a finished cube that still holds X values is completed.
    pub fn fill(mut self, fill: Fill) -> Self {
        self.fill = fill;
        self
    }

    /// Sets whether tests are compacted. On, each test merges into the
    /// open cube when it can, and the completed cubes are compacted in
    /// reverse order. Off, each test is one pattern, completed by the
    /// [`Fill`] as it comes; none merges and none is dropped. On by
    /// default.
    pub fn compaction(mut self, on: bool) -> Self {
        self.compaction = on;
        self
    }

    /// Returns the netlist tests are generated for.
    pub fn netlist(&self) -> &'a Netlist {
        self.atpg.netlist()
    }

    /// Generates tests for every representative nobody has detected yet,
    /// drops what each pattern detects, compacts the patterns when
    /// compaction is on, and reports.
    pub fn run(mut self) -> TestSet {
        let netlist = self.atpg.netlist();
        let faults = CollapsedFaults::new(netlist);
        let representatives = faults.representatives();
        let mut simulator = FaultSimulator::with_faults(netlist, representatives.iter().copied());
        // What the generator concluded, for a target it was asked about.
        let mut verdicts: Vec<Option<Status>> = vec![None; representatives.len()];
        let mut cubes = Cubes::default();
        let mut targets = 0;
        for (index, &fault) in representatives.iter().enumerate() {
            if simulator.detected(fault) {
                continue;
            }
            targets += 1;
            match self.atpg.generate(fault) {
                Outcome::Detected(test) => {
                    // Without compaction the test is a cube of its own,
                    // completed at once.
                    let cube = if self.compaction {
                        cubes.add(test)
                    } else {
                        cubes.add_complete(&test, self.fill)
                    };
                    verdicts[index] = match simulator.simulate(slice::from_ref(cubes.get(cube))) {
                        Ok(_) if simulator.detected(fault) => None,
                        _ => {
                            if !self.compaction {
                                cubes.pop();
                            }
                            Some(Status::Aborted(Aborted::UnverifiedModel))
                        }
                    };
                }
                Outcome::Redundant => verdicts[index] = Some(Status::Redundant),
                Outcome::Aborted(why) => verdicts[index] = Some(Status::Aborted(why)),
            }
        }
        let filled = cubes.finish(self.fill);
        let counters = Counters {
            targets,
            cubes: filled.len(),
            generator: self.atpg.statistics(),
        };
        let patterns = if self.compaction {
            compact(netlist, &filled).expect("a test cube holds one value per combinational input")
        } else {
            filled
        };
        let mut replay = FaultSimulator::with_faults(netlist, representatives.iter().copied());
        replay
            .simulate(&patterns)
            .expect("a final pattern holds one value per combinational input");
        let statuses: Vec<Status> = representatives
            .iter()
            .zip(verdicts)
            .map(|(&fault, verdict)| {
                if replay.detected(fault) {
                    Status::Detected
                } else {
                    // A dropped target the final patterns do not detect
                    // is an error of this integration, reported as such.
                    verdict.unwrap_or(Status::Aborted(Aborted::UnverifiedModel))
                }
            })
            .collect();
        let summary = Summary::new(&faults, &statuses, patterns.len());
        TestSet {
            faults,
            patterns,
            statuses,
            summary,
            counters,
        }
    }
}

/// What one [`Flow::run`] produced.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TestSet {
    faults: CollapsedFaults,
    patterns: Vec<Pattern>,
    statuses: Vec<Status>,
    summary: Summary,
    counters: Counters,
}

impl TestSet {
    /// Returns the final binary patterns, in the order of
    /// [`Netlist::combinational_inputs`] and in their original order.
    pub fn patterns(&self) -> &[Pattern] {
        &self.patterns
    }

    /// Returns the [`Status`] of every representative, in the order of
    /// [`CollapsedFaults::representatives`].
    pub fn statuses(&self) -> &[Status] {
        &self.statuses
    }

    /// Returns the fault universe the statuses are over.
    pub fn faults(&self) -> &CollapsedFaults {
        &self.faults
    }

    /// Returns the counts of the report.
    pub fn summary(&self) -> Summary {
        self.summary
    }

    /// Returns what the run did.
    pub fn counters(&self) -> Counters {
        self.counters
    }

    /// Returns the representative coverage and the lower bound on
    /// uncollapsed detections, over the detected representatives.
    pub fn coverage(&self) -> FaultCoverage {
        let detected: HashSet<StuckAtFault> = self
            .faults
            .representatives()
            .iter()
            .zip(&self.statuses)
            .filter(|(_, status)| **status == Status::Detected)
            .map(|(&fault, _)| fault)
            .collect();
        self.faults.coverage(|fault| detected.contains(&fault))
    }

    /// Returns the report as JSON, as [`Summary::json`] writes it.
    pub fn coverage_json(&self) -> String {
        self.summary.json()
    }
}

/// Counters of one [`Flow::run`],
/// [`TransitionFlow::run`](super::TransitionFlow::run) or
/// [`ShiftFlow::run`](super::ShiftFlow::run).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    /// Faults the generator was asked about: the representatives for a
    /// [`Flow`] or a collapsed
    /// [`TransitionFlow`](super::TransitionFlow), every transition fault
    /// for an uncollapsed one. A fault that a pattern before its turn
    /// definitely detects is never asked.
    pub targets: usize,
    /// Test cubes submitted to the reverse pass that produced the final
    /// patterns. This can include filled tests and merged alternatives in
    /// a [`ShiftFlow`](super::ShiftFlow). Without compaction the cubes
    /// are the patterns.
    pub cubes: usize,
    /// The counters of the generator over the `targets` it was given.
    pub generator: Statistics,
}
