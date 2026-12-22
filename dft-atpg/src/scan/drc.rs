//! The scan design-rule check: what [`Design::drc`] reports and how it
//! finds it.
//!
//! The rules are the classical ones of scan design (M. J. Y. Williams and
//! J. B. Angell, *Enhancing testability of large-scale integrated circuits
//! via test points and additional test logic*, IEEE Transactions on
//! Computers C-21(1), 1973; E. B. Eichelberger and T. W. Williams, *A
//! logic design structure for LSI testability*, Journal of Digital Systems
//! 2(2), 1978): one clock every state element sees, that clock
//! controllable from a primary input, and no asynchronous control that a
//! shift could not override. Written from scratch for this crate.

use std::fmt;

use crate::fault::{Driver, ScanCellId};

use super::{Design, Reset, SCAN_EN, SCAN_IN, SCAN_OUT};
use crate::verilog_name::{is_identifier, is_keyword};

/// The largest number of problems a [`Diagnostics`] lists.
pub const MAX_REPORTED_DIAGNOSTICS: usize = 16;

/// One reason a [`Design`] cannot take full scan.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Diagnostic {
    /// The design has no flip-flop.
    NoFlipFlops,
    /// A module, net or flip-flop has a name that is not a plain Verilog
    /// identifier, so the stitched netlist cannot declare it.
    NotAnIdentifier {
        /// The name.
        name: String,
        /// What it names: `"module"`, `"net"` or `"flip-flop"`.
        what: &'static str,
    },
    /// The module or a net has the name of a Verilog keyword, which the
    /// stitched netlist cannot declare. A flip-flop may have such a name:
    /// the netlist declares only nets derived from it, such as `wire_sd`
    /// for a flip-flop called `wire`.
    Keyword {
        /// The name.
        name: String,
        /// What it names: `"module"` or `"net"`.
        what: &'static str,
    },
    /// Two flip-flops have the same name.
    DuplicateFlipFlop {
        /// The name they share.
        name: String,
    },
    /// A flip-flop samples on the falling clock edge.
    FallingEdgeClock {
        /// The flip-flop.
        flip_flop: String,
        /// Its clock net.
        clock: String,
    },
    /// A flip-flop is clocked by a net other than the one that clocks the
    /// flip-flop first in name order.
    MultipleClocks {
        /// The flip-flop.
        flip_flop: String,
        /// The net that clocks it.
        clock: String,
        /// The net that clocks the rest of the design.
        expected: String,
    },
    /// A clock net is driven by something other than a primary input: a
    /// gate, so the clock is gated, or a flip-flop.
    GatedClock {
        /// The clock net.
        clock: String,
        /// What drives it.
        driver: Driver,
    },
    /// A flip-flop has an asynchronous reset or set, which a shift cannot
    /// override.
    AsynchronousControl {
        /// The flip-flop.
        flip_flop: String,
        /// The net that asserts the control.
        net: String,
        /// The state it forces.
        value: bool,
    },
    /// A net has the name of a scan port the stitched design adds.
    ReservedName {
        /// The name.
        name: String,
    },
    /// The chain count is zero.
    NoChains,
    /// The chain count exceeds the number of flip-flops, so a chain would
    /// be empty.
    TooManyChains {
        /// The chain count asked for.
        requested: usize,
        /// The number of flip-flops to stitch.
        flip_flops: usize,
    },
}

impl fmt::Display for Diagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Diagnostic::NoFlipFlops => f.write_str("the design has no flip-flop to stitch"),
            Diagnostic::NotAnIdentifier { name, what } => {
                write!(f, "the {what} `{name}` is not a plain Verilog identifier")
            }
            Diagnostic::Keyword { name, what } => {
                write!(f, "the {what} `{name}` is a Verilog keyword")
            }
            Diagnostic::DuplicateFlipFlop { name } => {
                write!(f, "two flip-flops are named `{name}`")
            }
            Diagnostic::FallingEdgeClock { flip_flop, clock } => write!(
                f,
                "flip-flop `{flip_flop}` samples on the falling edge of `{clock}`; only rising-edge flip-flops are stitched"
            ),
            Diagnostic::MultipleClocks {
                flip_flop,
                clock,
                expected,
            } => write!(
                f,
                "flip-flop `{flip_flop}` is clocked by `{clock}` but `{expected}` clocks the other flip-flops; one clock is stitched"
            ),
            Diagnostic::GatedClock { clock, driver } => write!(
                f,
                "clock `{clock}` is driven by {driver}, not a primary input; a scan clock must reach the flip-flops directly from a primary input"
            ),
            Diagnostic::AsynchronousControl {
                flip_flop,
                net,
                value,
            } => {
                let control = if *value { "set" } else { "reset" };
                write!(
                    f,
                    "flip-flop `{flip_flop}` has an asynchronous {control} on `{net}`; a shift cannot override it"
                )
            }
            Diagnostic::ReservedName { name } => {
                write!(f, "a net called `{name}` collides with the scan port of that name")
            }
            Diagnostic::NoChains => f.write_str("the chain count is 0; at least one chain is required"),
            Diagnostic::TooManyChains { requested, flip_flops } => {
                let noun = if *flip_flops == 1 { "flip-flop" } else { "flip-flops" };
                write!(
                    f,
                    "the chain count {requested} exceeds the {flip_flops} {noun} to stitch; a chain would be empty"
                )
            }
        }
    }
}

/// What the scan design-rule check found.
///
/// At most [`MAX_REPORTED_DIAGNOSTICS`] problems are kept; [`total`]
/// counts every one found, in the order [`Design::drc`] documents.
///
/// [`total`]: Diagnostics::total
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Diagnostics {
    reported: Vec<Diagnostic>,
    total: usize,
}

impl Diagnostics {
    /// Returns the problems kept, the first [`MAX_REPORTED_DIAGNOSTICS`]
    /// found at most.
    pub fn reported(&self) -> &[Diagnostic] {
        &self.reported
    }

    /// Returns how many problems were found.
    pub fn total(&self) -> usize {
        self.total
    }

    /// Returns how many problems were found but not kept.
    pub fn truncated(&self) -> usize {
        self.total - self.reported.len()
    }

    /// Returns `true` if nothing was found.
    pub fn is_empty(&self) -> bool {
        self.total == 0
    }

    fn push(&mut self, diagnostic: Diagnostic) {
        if self.reported.len() < MAX_REPORTED_DIAGNOSTICS {
            self.reported.push(diagnostic);
        }
        self.total += 1;
    }
}

impl fmt::Display for Diagnostics {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "scan design-rule check found {} problem", self.total)?;
        if self.total != 1 {
            f.write_str("s")?;
        }
        f.write_str(":\n")?;
        for diagnostic in &self.reported {
            writeln!(f, "  - {diagnostic}")?;
        }
        let hidden = self.truncated();
        if hidden > 0 {
            writeln!(f, "  ... and {hidden} more not shown")?;
        }
        Ok(())
    }
}

impl std::error::Error for Diagnostics {}

/// Returns the reason the stitched netlist cannot declare `name`, which
/// names a `what`, or `None` if it can.
fn undeclarable(name: &str, what: &'static str) -> Option<Diagnostic> {
    if !is_identifier(name) {
        Some(Diagnostic::NotAnIdentifier {
            name: name.to_owned(),
            what,
        })
    } else if is_keyword(name) {
        Some(Diagnostic::Keyword {
            name: name.to_owned(),
            what,
        })
    } else {
        None
    }
}

/// Checks `design` for stitching `chains` chains and returns its
/// flip-flops in the order they are stitched in: by name, then by
/// scan-cell identity.
///
/// Returns every problem found instead, as
/// [`Design::drc`](super::Design::drc) documents, at most
/// [`MAX_REPORTED_DIAGNOSTICS`] of them kept.
pub(super) fn validate(design: &Design, chains: usize) -> Result<Vec<ScanCellId>, Diagnostics> {
    let mut order: Vec<ScanCellId> = design.netlist().scan_cells().collect();
    order.sort_unstable_by(|&a, &b| {
        design
            .flip_flop(a)
            .name()
            .cmp(design.flip_flop(b).name())
            .then(Ord::cmp(&a, &b))
    });
    let found = check(design, chains, &order);
    if found.is_empty() {
        Ok(order)
    } else {
        Err(found)
    }
}

/// Checks `design` for stitching `chains` chains, in the order
/// [`Design::drc`](super::Design::drc) documents, among the flip-flops in
/// `order`.
fn check(design: &Design, chains: usize, order: &[ScanCellId]) -> Diagnostics {
    let netlist = design.netlist();
    let mut found = Diagnostics::default();

    let declared = std::iter::once((design.module(), "module"))
        .chain(netlist.nets().map(|net| (netlist.net_name(net), "net")));
    for (name, what) in declared {
        if let Some(problem) = undeclarable(name, what) {
            found.push(problem);
        }
    }
    for &cell in order {
        let name = design.flip_flop(cell).name();
        if !is_identifier(name) {
            found.push(Diagnostic::NotAnIdentifier {
                name: name.to_owned(),
                what: "flip-flop",
            });
        }
    }
    for (index, &cell) in order.iter().enumerate() {
        let name = design.flip_flop(cell).name();
        let before = index
            .checked_sub(1)
            .is_some_and(|previous| design.flip_flop(order[previous]).name() == name);
        let after = order
            .get(index + 1)
            .is_some_and(|&next| design.flip_flop(next).name() == name);
        if after && !before {
            found.push(Diagnostic::DuplicateFlipFlop {
                name: name.to_owned(),
            });
        }
    }

    let Some(&first) = order.first() else {
        found.push(Diagnostic::NoFlipFlops);
        return finish(design, chains, found);
    };
    let expected = design.flip_flop(first).clock().net;
    for &cell in order {
        let flip_flop = design.flip_flop(cell);
        let clock = flip_flop.clock();
        if clock.edge == super::ClockEdge::Falling {
            found.push(Diagnostic::FallingEdgeClock {
                flip_flop: flip_flop.name().to_owned(),
                clock: netlist.net_name(clock.net).to_owned(),
            });
        }
        if clock.net != expected {
            found.push(Diagnostic::MultipleClocks {
                flip_flop: flip_flop.name().to_owned(),
                clock: netlist.net_name(clock.net).to_owned(),
                expected: netlist.net_name(expected).to_owned(),
            });
        }
    }
    let mut clocks: Vec<_> = order
        .iter()
        .map(|&cell| design.flip_flop(cell).clock().net)
        .collect();
    clocks.sort_unstable_by(|&a, &b| {
        netlist
            .net_name(a)
            .cmp(netlist.net_name(b))
            .then(Ord::cmp(&a, &b))
    });
    clocks.dedup();
    for clock in clocks {
        let driver = netlist.driver(clock);
        if !matches!(driver, Driver::PrimaryInput(_)) {
            found.push(Diagnostic::GatedClock {
                clock: netlist.net_name(clock).to_owned(),
                driver,
            });
        }
    }
    for &cell in order {
        let flip_flop = design.flip_flop(cell);
        if let Reset::Asynchronous { net, value } = flip_flop.reset() {
            found.push(Diagnostic::AsynchronousControl {
                flip_flop: flip_flop.name().to_owned(),
                net: netlist.net_name(net).to_owned(),
                value,
            });
        }
    }
    finish(design, chains, found)
}

/// Checks the scan port names and the chain count, which come after
/// every other rule.
fn finish(design: &Design, chains: usize, mut found: Diagnostics) -> Diagnostics {
    let netlist = design.netlist();
    for name in [SCAN_IN, SCAN_OUT, SCAN_EN] {
        if netlist.net_id(name).is_some() {
            found.push(Diagnostic::ReservedName {
                name: name.to_owned(),
            });
        }
    }
    let flip_flops = netlist.num_scan_cells();
    if chains == 0 {
        found.push(Diagnostic::NoChains);
    } else if chains > flip_flops && flip_flops > 0 {
        found.push(Diagnostic::TooManyChains {
            requested: chains,
            flip_flops,
        });
    }
    found
}
