//! Coverage of two-net bridging faults on caller-supplied patterns.
//!
//! Provenance: original construction from the stem-resolution definition.
//! Both stems take the AND, OR, or one selected driver's value. A wired
//! bridge can use the good driver values when neither stem feeds the
//! other. A dominant bridge needs only the dominant driver's good value,
//! so a path from that driver to the overwritten stem is allowed. In
//! either case, holding the resolved stems during a second topological
//! walk propagates the short to every reader, even one at a lower level
//! than the other stem's driver.

use std::collections::HashSet;

use crate::fault::{Driver, GateKind, NetId, Netlist};

use super::{
    check_patterns, evaluate, propagate_gates, simulate_good, Logic, Pattern, SimulationError,
};

/// How a short resolves the two drivers, in the endpoint order of a trial.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BridgeModel {
    /// Both stems take the three-valued AND of the drivers.
    WiredAnd,
    /// Both stems take the three-valued OR of the drivers.
    WiredOr,
    /// A drives both stems.
    ADominant,
    /// B drives both stems.
    BDominant,
}

impl BridgeModel {
    /// The four models in report order.
    pub const ALL: [Self; 4] = [
        Self::WiredAnd,
        Self::WiredOr,
        Self::ADominant,
        Self::BDominant,
    ];

    fn resolve(self, a: Logic, b: Logic, used: u64) -> Logic {
        match self {
            Self::WiredAnd => evaluate(GateKind::And, &[a, b], used),
            Self::WiredOr => evaluate(GateKind::Or, &[a, b], used),
            Self::ADominant => a,
            Self::BDominant => b,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::WiredAnd => "wired-and",
            Self::WiredOr => "wired-or",
            Self::ADominant => "a-dominant",
            Self::BDominant => "b-dominant",
        }
    }
}

/// What the supplied patterns establish for a single pair and model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BridgeOutcome {
    /// At least one primary or pseudo-primary output had opposite known values.
    Detected {
        /// The zero-based index of the first detecting pattern in caller order.
        first_pattern: usize,
    },
    /// No supplied pattern gave opposite known output values.
    Undetected,
    /// Resolving the bridge would introduce combinational feedback.
    SkippedFeedback,
}

/// One independently simulated or skipped short.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BridgeTrial {
    /// First stem of the supplied pair.
    pub a: NetId,
    /// Second stem of the supplied pair.
    pub b: NetId,
    /// Resolution rule.
    pub model: BridgeModel,
    /// Detection or reason for skipping this model on this pair.
    pub outcome: BridgeOutcome,
}

/// The full results of [`simulate_bridges`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BridgeReport {
    /// One entry per distinct pair and model, in order of the pair's
    /// first occurrence, then [`BridgeModel::ALL`].
    pub trials: Vec<BridgeTrial>,
}

impl BridgeReport {
    /// Maximum number of undetected trials listed in the JSON report.
    pub const MAX_UNDETECTED: usize = 32;

    /// Writes deterministic JSON in trial order. The counts cover every
    /// trial. Coverage is 100 × detected / (detected + undetected), or
    /// 100 for an empty denominator. The first [`Self::MAX_UNDETECTED`]
    /// undetected trials are listed by their two net indices and model.
    pub fn json(&self) -> String {
        let (mut detected, mut undetected, mut skipped) = (0usize, 0usize, 0usize);
        let mut entries = Vec::new();
        for trial in &self.trials {
            match trial.outcome {
                BridgeOutcome::Detected { .. } => detected += 1,
                BridgeOutcome::SkippedFeedback => skipped += 1,
                BridgeOutcome::Undetected => {
                    undetected += 1;
                    if entries.len() < Self::MAX_UNDETECTED {
                        entries.push(format!(
                            r#"{{"a":{},"b":{},"model":"{}"}}"#,
                            trial.a.index(),
                            trial.b.index(),
                            trial.model.name()
                        ));
                    }
                }
            }
        }
        let simulated = detected + undetected;
        let coverage = if simulated == 0 {
            100.0
        } else {
            detected as f64 / simulated as f64 * 100.0
        };
        format!(
            r#"{{
  "schema": "dft-atpg/bridge-coverage/1",
  "detected": {detected},
  "undetected": {undetected},
  "skipped": {skipped},
  "fault_coverage_pct": {coverage:.4},
  "undetected_trials": [{}]
}}
"#,
            entries.join(",")
        )
    }
}

/// Simulates the supplied shorts independently over the same patterns.
/// Each unordered pair counts once. Its first occurrence fixes its
/// position and which net is A for the two dominant models. Supply
/// [`NetId`]s from this netlist. An in-range index from another netlist
/// names the local net with that index.
///
/// A combinational path in either direction skips the wired models. A
/// path from the overwritten stem to the dominant stem skips that
/// dominant model. Scan cells cut these paths at D and Q.
///
/// # Errors
///
/// Returns [`SimulationError::PatternLength`] for an ill-sized pattern
/// or [`SimulationError::InvalidBridgePair`] for a repeated endpoint
/// within a pair, an out-of-range endpoint or one that is inside a library
/// cell expansion.
pub fn simulate_bridges(
    netlist: &Netlist,
    pairs: &[(NetId, NetId)],
    patterns: &[Pattern],
) -> Result<BridgeReport, SimulationError> {
    check_patterns(netlist, patterns)?;
    let mut trials = bridge_trials(netlist, pairs)?;
    if patterns.is_empty() || trials.is_empty() {
        return Ok(BridgeReport { trials });
    }

    let mut pending: Vec<_> = trials
        .iter_mut()
        .filter(|trial| trial.outcome == BridgeOutcome::Undetected)
        .collect();
    let mut good = vec![Logic::UNKNOWN; netlist.num_nets()];
    let mut faulty = good.clone();
    let mut inputs = Vec::new();
    for (batch, chunk) in patterns.chunks(64).enumerate() {
        if pending.is_empty() {
            break;
        }
        let used = simulate_good(netlist, chunk, &mut good, &mut inputs);
        pending.retain_mut(|trial| {
            let (a, b) = (trial.a, trial.b);
            let resolved = trial.model.resolve(good[a.index()], good[b.index()], used);
            faulty.copy_from_slice(&good);
            faulty[a.index()] = resolved;
            faulty[b.index()] = resolved;
            propagate_gates(netlist, &mut faulty, &[a, b], used, &mut inputs);

            let mut lanes = 0;
            for &pin in netlist.combinational_outputs() {
                let net = netlist.pin(pin).net.index();
                lanes |= good[net].differences(faulty[net]);
            }
            if lanes != 0 {
                trial.outcome = BridgeOutcome::Detected {
                    first_pattern: batch * 64 + lanes.trailing_zeros() as usize,
                };
            }
            lanes == 0
        });
    }
    Ok(BridgeReport { trials })
}

/// Validates and deduplicates the pairs and marks feedback before the first batch.
fn bridge_trials(
    netlist: &Netlist,
    pairs: &[(NetId, NetId)],
) -> Result<Vec<BridgeTrial>, SimulationError> {
    let mut seen = HashSet::new();
    let mut trials = Vec::new();
    for (pair, &(a, b)) in pairs.iter().enumerate() {
        let outside =
            |net: NetId| net.index() >= netlist.num_nets() || netlist.is_internal_net(net);
        if a == b || outside(a) || outside(b) {
            return Err(SimulationError::InvalidBridgePair { pair, a, b });
        }
        if !seen.insert((a.min(b), a.max(b))) {
            continue;
        }
        let a_to_b = feeds(netlist, a, b);
        let b_to_a = feeds(netlist, b, a);
        for model in BridgeModel::ALL {
            let feedback = match model {
                BridgeModel::WiredAnd | BridgeModel::WiredOr => a_to_b || b_to_a,
                BridgeModel::ADominant => b_to_a,
                BridgeModel::BDominant => a_to_b,
            };
            let outcome = if feedback {
                BridgeOutcome::SkippedFeedback
            } else {
                BridgeOutcome::Undetected
            };
            trials.push(BridgeTrial {
                a,
                b,
                model,
                outcome,
            });
        }
    }
    Ok(trials)
}

/// Walk target's fanin back to source, pruning at the source level.
/// Only a gate driver has combinational predecessors.
fn feeds(netlist: &Netlist, source: NetId, target: NetId) -> bool {
    let level = netlist.net_level(source);
    if level >= netlist.net_level(target) {
        return false;
    }
    let mut stack = vec![target];
    let mut seen = HashSet::new();
    while let Some(net) = stack.pop() {
        if let Driver::Gate(id) = netlist.driver(net) {
            for &input in netlist.gate(id).inputs() {
                if input == source {
                    return true;
                }
                if netlist.net_level(input) > level && seen.insert(input) {
                    stack.push(input);
                }
            }
        }
    }
    false
}
