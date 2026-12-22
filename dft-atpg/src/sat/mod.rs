//! Boolean satisfiability: CNF formulas, a clean-room CDCL solver, and
//! the fault miter that connects them to the netlist.
//!
//! - [`Cnf`], [`Lit`], [`Var`] and [`Model`] describe a formula in
//!   conjunctive normal form and an assignment to it.
//! - [`Solver`] decides it with conflict-driven clause learning under
//!   optional [`Limits`], answering [`Outcome::Sat`], [`Outcome::Unsat`] or
//!   [`Outcome::Unknown`].
//! - [`Miter`] writes one stuck-at fault of a
//!   [`Netlist`](crate::fault::Netlist) as such a formula, satisfiable
//!   exactly when the fault has a test.

mod cnf;
mod miter;
mod solver;

pub use cnf::{ClauseStatus, Cnf, CnfError, Lit, Model, Var};
pub use miter::Miter;
pub use solver::{Config, Limits, Outcome, ResourceLimit, Solver, Statistics};
