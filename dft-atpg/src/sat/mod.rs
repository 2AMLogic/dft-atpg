//! Boolean satisfiability: CNF formulas and a clean-room CDCL solver.
//!
//! - [`Cnf`], [`Lit`], [`Var`] and [`Model`] describe a formula in
//!   conjunctive normal form and an assignment to it.
//! - [`Solver`] decides it with conflict-driven clause learning under
//!   optional [`Limits`], answering [`Outcome::Sat`], [`Outcome::Unsat`] or
//!   [`Outcome::Unknown`].

mod cnf;
mod solver;

pub use cnf::{ClauseStatus, Cnf, CnfError, Lit, Model, Var};
pub use solver::{Config, Limits, Outcome, ResourceLimit, Solver, Statistics};
