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
mod verilog_name;

#[cfg(test)]
mod tests {
    #[test]
    fn skeleton_builds() {
        assert_eq!(2 + 2, 4);
    }
}
