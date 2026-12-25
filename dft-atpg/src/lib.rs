//! `dft-atpg` — clean-room mit rust scan-chain drc/insertion, 64-way bit-parallel fault simulator, and podem/cdcl-sat stuck-at and transition-delay atpg engine.
//! Seed crate skeleton; implementation follows the workspace plan.

pub mod atpg;
pub mod export;
pub mod fault;
pub mod podem;
pub mod sat;
pub mod scan;
pub mod sim;
#[cfg(test)]
mod test_support;
pub mod verilog_name;

// The unit tests compile `tests/common/mod.rs`, the module the integration
// tests share, and that file names this crate as `dft_atpg`.
#[cfg(test)]
extern crate self as dft_atpg;

// The file the integration tests declare as `mod common;`, included once
// for every unit-test module that needs its circuits and helpers.
#[cfg(test)]
#[path = "../tests/common/mod.rs"]
mod common;

#[cfg(test)]
mod tests {
    #[test]
    fn skeleton_builds() {
        assert_eq!(2 + 2, 4);
    }
}
