//! The coverage report of a test set: its counts, its two percentages
//! and its JSON.
//!
//! # The counts
//!
//! | Member | Meaning |
//! |---|---|
//! | `total_faults` | The uncollapsed universe: both polarities of every driven net and of every sink pin, the `raw_count` of [`CollapsedFaults`]. |
//! | `collapsed_faults` | The representatives that universe collapses to, its `collapsed_count`. |
//! | `detected` | The representatives the final binary patterns definitely detect. |
//! | `redundant` | The representatives proved to have no test. |
//! | `aborted` | The representatives neither detected nor proved redundant: the budget was spent before a verdict, and no final pattern detects them. |
//! | `pattern_count` | The number of final binary patterns. |
//!
//! The three statuses partition the representatives, so
//! `detected + redundant + aborted = collapsed_faults`.
//!
//! # The percentages
//!
//! - `fault_coverage_pct` is `100 × detected / collapsed_faults`.
//! - `test_efficiency_pct` is `100 × detected / (collapsed_faults -
//!   redundant)`, the share of the testable representatives that a pattern
//!   detects. An aborted target is in that denominator and in neither
//!   count, so it lowers the efficiency and is never taken for a proof of
//!   redundancy.
//!
//! An empty denominator gives 100: an empty universe is wholly detected.
//! An empty netlist reports 100 for both. A universe whose every
//! representative is redundant reports 0 coverage and 100 efficiency,
//! since nothing in it is testable. Read either figure with the counts
//! beside it.
//!
//! # Representative coverage and uncollapsed coverage
//!
//! Both percentages are over the representatives, and the report has no
//! figure over `total_faults`. A detected representative is a detected
//! raw fault, and it covers the rest of its equivalence class. A raw fault
//! it dominates is covered only by inference, and a representative proved
//! redundant or left aborted says nothing about the faults it dominates.
//! So a count of raw detections is a lower bound,
//! [`FaultCoverage::inferred_raw_detections`], which
//! [`TestSet::coverage`](super::TestSet::coverage) returns beside the
//! representative count. The representative coverage is the exact one.
//!
//! # The JSON
//!
//! [`Summary::json`] writes one object, by hand with a fixed key order:
//! the `schema` member, then the six counts and the two percentages in the
//! order of the table, one member per line. The percentages are rounded
//! to four decimal places, and no value is ever NaN or infinite. The same
//! summary gives the same text.

use std::fmt::{self, Write as _};

use crate::fault::CollapsedFaults;

use super::Aborted;

/// The `schema` value of every coverage report. It names the members of
/// the JSON; a change to them is a change to this value.
const SCHEMA: &str = "dft-atpg/atpg-coverage/1";

/// What a run concluded about one representative.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// A final binary pattern definitely detects it.
    Detected,
    /// No input assignment detects it.
    Redundant,
    /// No verdict was reached, and no final pattern detects it.
    Aborted(Aborted),
}

/// The counts of a test set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Summary {
    /// Faults before structural collapse.
    pub total_faults: usize,
    /// Representatives after structural collapse.
    pub collapsed_faults: usize,
    /// Representatives the final patterns definitely detect.
    pub detected: usize,
    /// Representatives proved redundant.
    pub redundant: usize,
    /// Representatives left without a verdict and undetected.
    pub aborted: usize,
    /// Final binary patterns.
    pub pattern_count: usize,
}

impl Summary {
    /// Counts `statuses`, which hold one [`Status`] per representative of
    /// `faults`, beside `pattern_count` final patterns.
    pub(super) fn new(faults: &CollapsedFaults, statuses: &[Status], pattern_count: usize) -> Self {
        debug_assert_eq!(statuses.len(), faults.collapsed_count());
        let mut counts = (0, 0, 0);
        for status in statuses {
            match status {
                Status::Detected => counts.0 += 1,
                Status::Redundant => counts.1 += 1,
                Status::Aborted(_) => counts.2 += 1,
            }
        }
        Self {
            total_faults: faults.raw_count(),
            collapsed_faults: faults.collapsed_count(),
            detected: counts.0,
            redundant: counts.1,
            aborted: counts.2,
            pattern_count,
        }
    }

    /// Returns `100 × detected / collapsed_faults`, over the
    /// representatives, or 100 when there is no representative.
    pub fn fault_coverage_pct(&self) -> f64 {
        percentage(self.detected, self.collapsed_faults)
    }

    /// Returns `100 × detected / (collapsed_faults - redundant)`, over
    /// the testable representatives, or 100 when none is testable.
    pub fn test_efficiency_pct(&self) -> f64 {
        percentage(
            self.detected,
            self.collapsed_faults.saturating_sub(self.redundant),
        )
    }

    /// Returns the report as JSON, in the format the module
    /// documentation describes.
    pub fn json(&self) -> String {
        let mut json = String::from("{\n");
        line(&mut json, format_args!("\"schema\": \"{SCHEMA}\","));
        line(
            &mut json,
            format_args!("\"total_faults\": {},", self.total_faults),
        );
        line(
            &mut json,
            format_args!("\"collapsed_faults\": {},", self.collapsed_faults),
        );
        line(&mut json, format_args!("\"detected\": {},", self.detected));
        line(
            &mut json,
            format_args!("\"redundant\": {},", self.redundant),
        );
        line(&mut json, format_args!("\"aborted\": {},", self.aborted));
        line(
            &mut json,
            format_args!("\"fault_coverage_pct\": {:.4},", self.fault_coverage_pct()),
        );
        line(
            &mut json,
            format_args!(
                "\"test_efficiency_pct\": {:.4},",
                self.test_efficiency_pct()
            ),
        );
        line(
            &mut json,
            format_args!("\"pattern_count\": {}", self.pattern_count),
        );
        json.push_str("}\n");
        json
    }
}

/// Returns `100 × part / whole`, and 100 when `whole` is zero.
pub(super) fn percentage(part: usize, whole: usize) -> f64 {
    if whole == 0 {
        100.0
    } else {
        part as f64 / whole as f64 * 100.0
    }
}

/// Appends an indented member and a newline.
pub(super) fn line(json: &mut String, member: fmt::Arguments<'_>) {
    json.push_str("  ");
    json.write_fmt(member)
        .expect("writing to a `String` cannot fail");
    json.push('\n');
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_percentages_are_over_the_representatives_and_the_testable_representatives() {
        let summary = Summary {
            total_faults: 38,
            collapsed_faults: 15,
            detected: 10,
            redundant: 4,
            aborted: 1,
            pattern_count: 3,
        };
        assert_eq!(summary.fault_coverage_pct(), 10.0 / 15.0 * 100.0);
        assert_eq!(summary.test_efficiency_pct(), 10.0 / 11.0 * 100.0);
        assert_eq!(summary.detected + summary.redundant + summary.aborted, 15);
    }

    #[test]
    fn an_empty_denominator_is_100() {
        for summary in [
            Summary {
                total_faults: 0,
                collapsed_faults: 0,
                detected: 0,
                redundant: 0,
                aborted: 0,
                pattern_count: 0,
            },
            Summary {
                total_faults: 10,
                collapsed_faults: 5,
                detected: 0,
                redundant: 5,
                aborted: 0,
                pattern_count: 0,
            },
        ] {
            assert_eq!(
                summary.fault_coverage_pct() == 100.0,
                summary.collapsed_faults == 0
            );
            assert_eq!(summary.test_efficiency_pct(), 100.0);
        }
    }

    #[test]
    fn every_percentage_is_a_finite_number_with_four_decimals() {
        for collapsed in [0usize, 1, 3, 7, 15, 64] {
            for detected in 0..=collapsed {
                for redundant in 0..=collapsed - detected {
                    let summary = Summary {
                        total_faults: collapsed * 2,
                        collapsed_faults: collapsed,
                        detected,
                        redundant,
                        aborted: collapsed - detected - redundant,
                        pattern_count: 0,
                    };
                    let json = summary.json();
                    for key in ["fault_coverage_pct", "test_efficiency_pct"] {
                        let value = json
                            .lines()
                            .find_map(|line| line.trim().strip_prefix(&format!("\"{key}\": ")))
                            .unwrap_or_else(|| panic!("no {key} in {json}"))
                            .trim_end_matches(',');
                        let (whole, decimals) = value
                            .split_once('.')
                            .unwrap_or_else(|| panic!("{key}: {value} is not a decimal"));
                        let mut digits = whole.bytes().chain(decimals.bytes());
                        assert!(
                            !whole.is_empty() && digits.all(|byte| byte.is_ascii_digit()),
                            "{key}: {value}"
                        );
                        assert_eq!(decimals.len(), 4, "{key}: {value}");
                    }
                }
            }
        }
    }
}
