//! Setup slack for transition fault sites: the order it puts the targets of
//! a [`TransitionFlow`](super::TransitionFlow) in and the coverage it
//! weighs. [`SlackTable`] documents the input and [`SlackWeighting`] the
//! weight.
//!
//! Provenance: original construction.

use std::cmp::Ordering;
use std::fmt;

use super::report::line;
use super::TransitionStatus;
use crate::fault::{
    CollapsedTransitionFaults, FaultSite, FaultSites, Netlist, Transition, TransitionFault,
};
use crate::json::{self, escaped, Value};
use crate::sim::LaunchScheme;

/// The `schema` value of the slack coverage report.
const SCHEMA: &str = "dft-atpg/transition-slack-coverage/1";

/// The `schema` value for a netlist with library cells, whose class entries
/// also have a `site` member.
const LIBRARY_SCHEMA: &str = "dft-atpg/transition-slack-coverage/2";

/// Why slack input or a weight parameter was refused.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum SlackError {
    /// The text is not JSON.
    Json {
        /// The byte the reader stopped at.
        offset: usize,
        /// What was wrong there.
        message: &'static str,
    },
    /// The JSON does not have the shape of `chronos` timing guidance.
    Schema {
        /// The member that is missing or of the wrong type.
        member: &'static str,
    },
    /// The netlist has no net of this name.
    UnknownNet {
        /// The name.
        net: String,
    },
    /// The netlist has no such stem or sink pin.
    UnknownSite {
        /// The site.
        site: FaultSite,
    },
    /// The guidance lists a net twice.
    DuplicateNet {
        /// The name.
        net: String,
    },
    /// A slack is infinite or not a number.
    NonFiniteSlack {
        /// The value.
        slack_ps: f64,
    },
    /// The critical threshold is infinite or not a number.
    InvalidThreshold {
        /// The value.
        threshold_ps: f64,
    },
    /// The horizon is not a finite number above zero.
    InvalidHorizon {
        /// The value.
        horizon_ps: f64,
    },
}

impl fmt::Display for SlackError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SlackError::Json { offset, message } => {
                write!(f, "invalid JSON at byte {offset}: {message}")
            }
            SlackError::Schema { member } => {
                write!(f, "`{member}` is missing or of the wrong type")
            }
            SlackError::UnknownNet { net } => write!(f, "the netlist has no net `{net}`"),
            SlackError::UnknownSite { site } => write!(f, "the netlist has no site {site:?}"),
            SlackError::DuplicateNet { net } => write!(f, "net `{net}` is listed twice"),
            SlackError::NonFiniteSlack { slack_ps } => write!(f, "slack {slack_ps} is not finite"),
            SlackError::InvalidThreshold { threshold_ps } => {
                write!(f, "critical threshold {threshold_ps} is not finite")
            }
            SlackError::InvalidHorizon { horizon_ps } => {
                write!(f, "horizon {horizon_ps} is not a finite number above zero")
            }
        }
    }
}

impl std::error::Error for SlackError {}

/// The setup slack, in picoseconds, of the transition faults of one
/// [`Netlist`].
///
/// This weighs transition fault coverage. It does not make a test propagate
/// a fault through the longest path, so it says nothing about the small
/// delay defects a test would detect.
///
/// # Slack
///
/// Slack follows [`chronos`](https://github.com/2AMLogic/chronos): setup
/// slack in picoseconds, negative where the check fails, and `null` where
/// the analysis states none, which is never zero. A [`SlackTable`] holds
/// one optional value per transition fault, that is per site and edge. A
/// value annotated twice keeps the lesser, so the order of annotations does
/// not matter.
///
/// The faults of one equivalence class of
/// [`CollapsedTransitionFaults`](crate::fault::CollapsedTransitionFaults)
/// have the same tests, so a class has one slack: the minimum over its
/// annotated members. A class with none is unannotated. Class slack orders
/// the targets and determines which classes appear in the diagnostic list.
/// Coverage uses the annotation of each individual fault.
///
/// # The `chronos` guidance JSON
///
/// [`SlackTable::from_chronos_guidance`] reads `nets[].net_name` and
/// `nets[].worst_setup_slack_ps` of the timing guidance `chronos` writes
/// (`chronos-harness/src/guidance.rs`) and ignores the other members. The
/// value is the least setup slack over the paths through the net, so it is
/// applied to both edges of the net's stem and of every sink pin that reads
/// the net. For one branch of a fanout that may be pessimistic: `chronos`
/// publishes no slack per sink pin. Finer values go in with
/// [`SlackTable::set`].
///
/// A `null` slack leaves the net unannotated. So does absence from the
/// list: `chronos` can truncate it (`summary.nets_truncated`), and a net it
/// left out is not known to have slack to spare. A name the netlist does
/// not have is an error, so a list that holds nets outside the netlist,
/// such as those of a clock tree, has to be filtered first.
///
/// ```
/// use dft_atpg::atpg::{SlackTable, SlackWeighting, TransitionFlow};
/// use dft_atpg::fault::{GateKind, NetlistBuilder};
///
/// let mut builder = NetlistBuilder::new();
/// let (q, d) = (builder.net("q"), builder.net("d"));
/// builder.add_gate(GateKind::Not, d, &[q]);
/// builder.add_scan_cell(q, d);
/// let netlist = builder.build()?;
///
/// let slacks = SlackTable::from_chronos_guidance(
///     &netlist,
///     r#"{"nets": [{"net_name": "d", "worst_setup_slack_ps": -5.0}]}"#,
/// )?;
/// let weighting = SlackWeighting::new(0.0, 100.0)?;
/// let test_set = TransitionFlow::new(&netlist).slack(slacks, weighting, 10).run();
/// let report = test_set.slack_report().unwrap();
/// assert_eq!(report.critical_faults(), 4);
/// assert_eq!(report.weighted_coverage_pct(), Some(100.0));
/// assert!(report.json().contains("dft-atpg/transition-slack-coverage/1"));
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct SlackTable<'a> {
    netlist: &'a Netlist,
    sites: FaultSites,
    /// By the position among the netlist's transition faults, as
    /// [`CollapsedTransitionFaults::mappings`] orders them. Every value
    /// is finite.
    slacks: Vec<Option<f64>>,
}

impl<'a> SlackTable<'a> {
    /// Creates a table for `netlist` with every fault unannotated.
    pub fn new(netlist: &'a Netlist) -> Self {
        let sites = FaultSites::of(netlist);
        Self {
            netlist,
            slacks: vec![None; sites.len()],
            sites,
        }
    }

    /// Reads the net slacks of `chronos` timing guidance, as the
    /// [type documentation](SlackTable) describes.
    ///
    /// # Errors
    ///
    /// Returns a [`SlackError`] for text that is not JSON, for a `nets`
    /// array that is missing, for an entry without a string `net_name` or
    /// without a number or `null` as `worst_setup_slack_ps`, for a name
    /// listed twice or unknown to `netlist`, and for a slack that is not
    /// finite.
    pub fn from_chronos_guidance(netlist: &'a Netlist, text: &str) -> Result<Self, SlackError> {
        let report = json::parse(text).map_err(|error| SlackError::Json {
            offset: error.offset,
            message: error.message,
        })?;
        let Some(Value::Array(nets)) = report.member("nets") else {
            return Err(SlackError::Schema { member: "nets" });
        };
        let mut table = Self::new(netlist);
        let mut listed = vec![false; netlist.num_nets()];
        for entry in nets {
            let Some(Value::String(name)) = entry.member("net_name") else {
                return Err(SlackError::Schema {
                    member: "nets[].net_name",
                });
            };
            let Some(net) = netlist.net_id(name) else {
                return Err(SlackError::UnknownNet { net: name.clone() });
            };
            if std::mem::replace(&mut listed[net.index()], true) {
                return Err(SlackError::DuplicateNet { net: name.clone() });
            }
            match entry.member("worst_setup_slack_ps") {
                Some(Value::Null) => {}
                Some(&Value::Number(slack_ps)) => table.set_net(name, slack_ps)?,
                _ => {
                    return Err(SlackError::Schema {
                        member: "nets[].worst_setup_slack_ps",
                    })
                }
            }
        }
        Ok(table)
    }

    /// Annotates one site and edge.
    ///
    /// # Errors
    ///
    /// Returns [`SlackError::UnknownSite`] for a site outside the netlist
    /// and [`SlackError::NonFiniteSlack`] for a slack that is not finite.
    pub fn set(&mut self, fault: TransitionFault, slack_ps: f64) -> Result<(), SlackError> {
        let index = self.fault_index(fault)?;
        if !slack_ps.is_finite() {
            return Err(SlackError::NonFiniteSlack { slack_ps });
        }
        // Adding zero turns -0.0 into 0.0.
        let slack_ps = slack_ps + 0.0;
        let slot = &mut self.slacks[index];
        *slot = Some(slot.map_or(slack_ps, |old| old.min(slack_ps)));
        Ok(())
    }

    /// Annotates both edges of the stem of the net called `name` and of
    /// every sink pin that reads it and is a fault site. Nothing is written
    /// when an error is returned.
    ///
    /// # Errors
    ///
    /// Returns [`SlackError::UnknownNet`] for a name the netlist does not
    /// have, [`SlackError::UnknownSite`] for a net inside a library cell
    /// expansion and [`SlackError::NonFiniteSlack`] for a slack that is not
    /// finite.
    pub fn set_net(&mut self, name: &str, slack_ps: f64) -> Result<(), SlackError> {
        let netlist = self.netlist;
        let net = netlist.net_id(name).ok_or_else(|| SlackError::UnknownNet {
            net: name.to_owned(),
        })?;
        // The stem comes first, so a refusal happens before any write. The
        // pins of an expansion that read the net are not sites.
        let pins = netlist
            .fanout(net)
            .iter()
            .copied()
            .map(FaultSite::Pin)
            .filter(|&site| netlist.is_fault_site(site));
        for site in std::iter::once(FaultSite::Stem(net)).chain(pins) {
            self.set(site.slow_to_rise(), slack_ps)?;
            self.set(site.slow_to_fall(), slack_ps)?;
        }
        Ok(())
    }

    /// Returns what `fault` itself was annotated with, not the slack of its
    /// class.
    ///
    /// # Errors
    ///
    /// Returns [`SlackError::UnknownSite`] for a site outside the netlist.
    pub fn slack(&self, fault: TransitionFault) -> Result<Option<f64>, SlackError> {
        Ok(self.slacks[self.fault_index(fault)?])
    }

    fn fault_index(&self, fault: TransitionFault) -> Result<usize, SlackError> {
        self.sites
            .slot(fault.site)
            .map(|slot| 2 * slot + usize::from(fault.transition == Transition::SlowToFall))
            .ok_or(SlackError::UnknownSite { site: fault.site })
    }

    pub(super) fn netlist(&self) -> &'a Netlist {
        self.netlist
    }

    /// Orders targets by class slack, keeping raw order for ties.
    /// Returns class data indexed by the representative's raw fault index.
    pub(super) fn order_targets(
        &self,
        classes: &CollapsedTransitionFaults,
        targets: &mut [TransitionFault],
    ) -> Vec<ClassSlack> {
        let mut class_slacks = vec![ClassSlack::default(); self.slacks.len()];
        for (mapping, &slack) in classes.mappings().iter().zip(&self.slacks) {
            let class = &mut class_slacks[classes.row(mapping.representative)];
            class.faults += 1;
            if let Some(slack) = slack {
                class.slack_ps = Some(class.slack_ps.map_or(slack, |old| old.min(slack)));
            }
        }
        let slack = |fault: TransitionFault| {
            class_slacks[classes.row(classes.mapping(fault).representative)].slack_ps
        };
        targets.sort_by(|&a, &b| tighter(slack(a), slack(b)));
        class_slacks
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct ClassSlack {
    slack_ps: Option<f64>,
    faults: usize,
}

/// Orders two class slacks: the tighter first, unannotated last.
fn tighter(a: Option<f64>, b: Option<f64>) -> Ordering {
    match (a, b) {
        (Some(a), Some(b)) => a.total_cmp(&b),
        (a, b) => a.is_none().cmp(&b.is_none()),
    }
}

/// The critical threshold and the horizon of the weight.
///
/// # The weight
///
/// [`SlackWeighting`] takes a critical threshold and a horizon `H > 0`,
/// both in picoseconds. A fault is **critical** when its slack is at most
/// the threshold. Its weight is
///
/// ```text
/// w = min(1, max(0, 1 - slack / H))
/// ```
///
/// which is 1 at a slack of zero or less, falls linearly and is 0 from `H`
/// on. An unannotated fault weighs 0 and is not critical. The weighted
/// coverage is `100 × Σw(detected) / Σw(all faults)` over the uncollapsed
/// universe, untestable and aborted faults in the denominator. When every
/// weight is 0 it has no value and the JSON says `null`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlackWeighting {
    threshold_ps: f64,
    horizon_ps: f64,
}

impl SlackWeighting {
    /// A fault is critical at a slack of `threshold_ps` or less, and weighs
    /// nothing from a slack of `horizon_ps` on.
    ///
    /// # Errors
    ///
    /// Returns [`SlackError::InvalidThreshold`] unless `threshold_ps` is
    /// finite, and [`SlackError::InvalidHorizon`] unless `horizon_ps` is
    /// finite and above zero.
    pub fn new(threshold_ps: f64, horizon_ps: f64) -> Result<Self, SlackError> {
        if !threshold_ps.is_finite() {
            return Err(SlackError::InvalidThreshold { threshold_ps });
        }
        if !(horizon_ps.is_finite() && horizon_ps > 0.0) {
            return Err(SlackError::InvalidHorizon { horizon_ps });
        }
        Ok(Self {
            threshold_ps: threshold_ps + 0.0,
            horizon_ps,
        })
    }

    /// Returns the weight of a fault from a validated table, within `[0, 1]`.
    fn weight(&self, slack_ps: Option<f64>) -> f64 {
        slack_ps.map_or(0.0, |slack| (1.0 - slack / self.horizon_ps).clamp(0.0, 1.0))
    }
}

/// A critical fault class no final pattern detects.
#[derive(Clone, Debug, PartialEq)]
pub struct CriticalClass {
    /// The representative of the class.
    pub representative: TransitionFault,
    /// The name of the net at the representative's site.
    pub net: String,
    /// `instance/pin` when the representative sits on the input pin of a
    /// library cell instance or on the stem of a net a cell output
    /// drives, and `None` otherwise, when `net` names the site.
    pub site: Option<String>,
    /// The slack of the class.
    pub slack_ps: f64,
    /// What the run concluded about the representative.
    pub status: TransitionStatus,
    /// The faults in the class.
    pub faults: usize,
}

/// The slack-aware counts of a transition test set, over every fault of the
/// uncollapsed universe, each with its own slack annotation. The list of
/// undetected critical classes uses class slack and the run's limit.
#[derive(Clone, Debug, PartialEq)]
pub struct SlackReport {
    scheme: LaunchScheme,
    library_cells: bool,
    weighting: SlackWeighting,
    total_faults: usize,
    annotated_faults: usize,
    critical_faults: usize,
    critical_detected: usize,
    critical_untestable: usize,
    critical_aborted: usize,
    weighted_coverage_pct: Option<f64>,
    undetected_total: usize,
    undetected: Vec<CriticalClass>,
}

// Every number in a report is finite, so equality is reflexive.
impl Eq for SlackReport {}

impl SlackReport {
    /// Statuses are in raw fault order. Class slack and the ordered targets
    /// come from [`SlackTable::order_targets`].
    pub(super) fn new(
        scheme: LaunchScheme,
        table: &SlackTable<'_>,
        weighting: SlackWeighting,
        limit: usize,
        statuses: &[TransitionStatus],
        class_slacks: &[ClassSlack],
        targets: &[TransitionFault],
    ) -> Self {
        let mut report = Self {
            scheme,
            library_cells: table.netlist().has_library_cells(),
            weighting,
            total_faults: statuses.len(),
            annotated_faults: 0,
            critical_faults: 0,
            critical_detected: 0,
            critical_untestable: 0,
            critical_aborted: 0,
            weighted_coverage_pct: None,
            undetected_total: 0,
            undetected: Vec::new(),
        };
        let (mut detected_weight, mut total_weight) = (0.0, 0.0);
        for (&status, &slack) in statuses.iter().zip(&table.slacks) {
            let weight = weighting.weight(slack);
            total_weight += weight;
            if status == TransitionStatus::Detected {
                detected_weight += weight;
            }
            let Some(slack_ps) = slack else { continue };
            report.annotated_faults += 1;
            if slack_ps > weighting.threshold_ps {
                continue;
            }
            report.critical_faults += 1;
            match status {
                TransitionStatus::Detected => report.critical_detected += 1,
                TransitionStatus::Untestable => report.critical_untestable += 1,
                TransitionStatus::Aborted(_) => report.critical_aborted += 1,
            }
        }
        if total_weight > 0.0 {
            report.weighted_coverage_pct = Some(detected_weight / total_weight * 100.0);
        }

        // Only representatives hold class data, including in an uncollapsed run.
        let netlist = table.netlist();
        for &fault in targets {
            let index = table.sites.transition_row(fault);
            let class = class_slacks[index];
            let Some(slack_ps) = class.slack_ps else {
                continue;
            };
            let status = statuses[index];
            if slack_ps > weighting.threshold_ps || status == TransitionStatus::Detected {
                continue;
            }
            report.undetected_total += 1;
            if report.undetected.len() < limit {
                let cell_pin = match fault.site {
                    FaultSite::Stem(net) => netlist.cell_output(net),
                    FaultSite::Pin(pin) => netlist.cell_pin(pin),
                };
                let net = match fault.site {
                    FaultSite::Stem(net) => net,
                    FaultSite::Pin(pin) => netlist.pin(pin).net,
                };
                report.undetected.push(CriticalClass {
                    representative: fault,
                    net: netlist.net_name(net).to_owned(),
                    site: cell_pin.map(|cell_pin| cell_pin.name()),
                    slack_ps,
                    status,
                    faults: class.faults,
                });
            }
        }
        report
    }

    /// Returns the number of faults whose own slack is at most the threshold.
    pub fn critical_faults(&self) -> usize {
        self.critical_faults
    }

    /// Returns the critical faults the final patterns detect.
    pub fn critical_detected(&self) -> usize {
        self.critical_detected
    }

    /// Returns the slack-weighted transition coverage, or `None` when every
    /// fault weighs nothing.
    pub fn weighted_coverage_pct(&self) -> Option<f64> {
        self.weighted_coverage_pct
    }

    /// Returns the number of undetected critical classes before the limit.
    pub fn undetected_critical_classes_total(&self) -> usize {
        self.undetected_total
    }

    /// Returns the number of undetected critical classes left out by the limit.
    pub fn undetected_critical_classes_cut(&self) -> usize {
        self.undetected_total - self.undetected.len()
    }

    /// Returns the undetected critical classes, by ascending class slack
    /// and then raw fault order, up to the limit set in
    /// [`TransitionFlow::slack`](super::TransitionFlow::slack) or
    /// [`ShiftFlow::slack`](super::ShiftFlow::slack).
    pub fn undetected_critical_classes(&self) -> &[CriticalClass] {
        &self.undetected
    }

    /// Returns the report as one JSON object with a fixed key order,
    /// including the bounded list from [`Self::undetected_critical_classes`].
    /// `undetected_critical_classes_cut` counts those left out. `pin` is
    /// the [`PinId`](crate::fault::PinId) index of a sink pin site, and
    /// `null` for a stem. For a netlist with library cells the schema is
    /// `dft-atpg/transition-slack-coverage/2` and each class also has a
    /// `site` member: [`CriticalClass::site`], or `null`. `untestable` is relative to the `launch_scheme`
    /// with held primary inputs: launch on capture, or launch on shift with
    /// the chains of the stitched design.
    pub fn json(&self) -> String {
        let mut json = String::from("{\n");
        let schema = if self.library_cells {
            LIBRARY_SCHEMA
        } else {
            SCHEMA
        };
        line(&mut json, format_args!("\"schema\": \"{schema}\","));
        line(
            &mut json,
            format_args!("\"launch_scheme\": \"launch-on-{}\",", self.scheme.name()),
        );
        line(&mut json, format_args!("\"primary_inputs\": \"held\","));
        line(
            &mut json,
            format_args!("\"threshold_ps\": {},", self.weighting.threshold_ps),
        );
        line(
            &mut json,
            format_args!("\"horizon_ps\": {},", self.weighting.horizon_ps),
        );
        for (name, count) in [
            ("total_faults", self.total_faults),
            ("annotated_faults", self.annotated_faults),
            ("critical_faults", self.critical_faults),
            ("critical_detected", self.critical_detected),
            ("critical_untestable", self.critical_untestable),
            ("critical_aborted", self.critical_aborted),
        ] {
            line(&mut json, format_args!("\"{name}\": {count},"));
        }
        let weighted = self
            .weighted_coverage_pct
            .map_or_else(|| "null".to_owned(), |pct| format!("{pct:.4}"));
        line(
            &mut json,
            format_args!("\"weighted_coverage_pct\": {weighted},"),
        );
        line(
            &mut json,
            format_args!(
                "\"undetected_critical_classes_total\": {},",
                self.undetected_critical_classes_total()
            ),
        );
        line(
            &mut json,
            format_args!(
                "\"undetected_critical_classes_cut\": {},",
                self.undetected_critical_classes_cut()
            ),
        );
        let entries: Vec<String> = self
            .undetected
            .iter()
            .map(|class| {
                let pin = match class.representative.site {
                    FaultSite::Stem(_) => "null".to_owned(),
                    FaultSite::Pin(pin) => pin.index().to_string(),
                };
                let status = match class.status {
                    TransitionStatus::Detected => "detected",
                    TransitionStatus::Untestable => "untestable",
                    TransitionStatus::Aborted(_) => "aborted",
                };
                let site = if self.library_cells {
                    let name = class.site.as_deref().map_or_else(
                        || "null".to_owned(),
                        |site| format!("\"{}\"", escaped(site)),
                    );
                    format!("\"site\": {name}, ")
                } else {
                    String::new()
                };
                format!(
                    "\n    {{\"net\": \"{}\", \"pin\": {pin}, {site}\
                     \"transition\": \"{}\", \
                     \"slack_ps\": {}, \"status\": \"{status}\", \"faults\": {}}}",
                    escaped(&class.net),
                    class.representative.transition.name(),
                    class.slack_ps,
                    class.faults,
                )
            })
            .collect();
        let close = if entries.is_empty() { "" } else { "\n  " };
        line(
            &mut json,
            format_args!(
                "\"undetected_critical_classes\": [{}{close}]",
                entries.join(",")
            ),
        );
        json.push_str("}\n");
        json
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atpg::Aborted;
    use crate::fault::{GateKind, NetlistBuilder};

    /// An inverter chain from a scan cell to its own data input, and a
    /// primary input wired to a primary output: two classes of six faults
    /// and two of two.
    fn netlist() -> Netlist {
        let mut builder = NetlistBuilder::new();
        let (q, n, d) = (builder.net("q"), builder.net("n"), builder.net("d"));
        let a = builder.net("a\"");
        builder.add_primary_input(a);
        builder.add_primary_output(a);
        builder.add_gate(GateKind::Not, n, &[q]);
        builder.add_gate(GateKind::Not, d, &[n]);
        builder.add_scan_cell(q, d);
        builder.build().expect("a valid netlist")
    }

    fn report(
        netlist: &Netlist,
        table: &SlackTable<'_>,
        status: impl Fn(&str, TransitionFault) -> TransitionStatus,
        weighting: SlackWeighting,
        limit: usize,
    ) -> SlackReport {
        let classes = CollapsedTransitionFaults::new(netlist);
        let statuses: Vec<_> = classes
            .mappings()
            .iter()
            .map(|mapping| {
                let fault = mapping.representative;
                let net = match fault.site {
                    FaultSite::Stem(net) => net,
                    FaultSite::Pin(pin) => netlist.pin(pin).net,
                };
                status(netlist.net_name(net), fault)
            })
            .collect();
        let mut targets = classes.representatives().to_vec();
        let class_slacks = table.order_targets(&classes, &mut targets);
        SlackReport::new(
            LaunchScheme::OnCapture,
            table,
            weighting,
            limit,
            &statuses,
            &class_slacks,
            &targets,
        )
    }

    #[test]
    fn the_hand_computed_fixture() {
        use crate::fault::Transition::{SlowToFall, SlowToRise};
        let netlist = netlist();
        let q = FaultSite::Stem(netlist.net_id("q").unwrap());
        let a = FaultSite::Stem(netlist.net_id("a\"").unwrap());
        let mut table = SlackTable::new(&netlist);
        // The rise at q belongs to the detected class of d slow to rise.
        // Annotate just one member of each of the three critical classes.
        table.set(q.slow_to_rise(), -50.0).unwrap();
        table.set(a.slow_to_rise(), 40.0).unwrap();
        table.set(a.slow_to_fall(), 25.0).unwrap();
        let status = |net: &str, fault: TransitionFault| match (net, fault.transition) {
            ("d", SlowToRise) => TransitionStatus::Detected,
            ("a\"", SlowToRise) => TransitionStatus::Untestable,
            _ => TransitionStatus::Aborted(Aborted::UnverifiedModel),
        };
        let weighting = SlackWeighting::new(40.0, 100.0).unwrap();
        let full = report(&netlist, &table, status, weighting, 10);
        // Weights: one fault each at 1, 0.75 and 0.6, with the other 13 at 0.
        assert_eq!(full.total_faults, 16);
        assert_eq!(full.annotated_faults, 3);
        assert_eq!(full.critical_faults(), 3);
        assert_eq!(full.critical_detected(), 1);
        assert_eq!(full.critical_untestable, 1);
        assert_eq!(full.critical_aborted, 1);
        let weighted = full.weighted_coverage_pct().unwrap();
        assert!((weighted - 100.0 / 2.35).abs() < 1e-9, "{weighted}");
        let listed: Vec<_> = full
            .undetected_critical_classes()
            .iter()
            .map(|class| {
                (
                    class.representative.transition,
                    class.slack_ps,
                    class.faults,
                )
            })
            .collect();
        assert_eq!(listed, [(SlowToFall, 25.0, 2), (SlowToRise, 40.0, 2)]);
        assert_eq!(full.undetected_critical_classes_total(), 2);
        assert_eq!(full.undetected_critical_classes_cut(), 0);

        let pin = netlist.fanout(netlist.net_id("a\"").unwrap())[0].index();
        let one = report(&netlist, &table, status, weighting, 1);
        assert_eq!(one.undetected_critical_classes_total(), 2);
        assert_eq!(one.undetected_critical_classes_cut(), 1);
        assert_eq!(
            one.undetected_critical_classes(),
            &full.undetected_critical_classes()[..1]
        );
        let cut = one.json();
        assert_eq!(
            cut,
            format!(
                r#"{{
  "schema": "dft-atpg/transition-slack-coverage/1",
  "launch_scheme": "launch-on-capture",
  "primary_inputs": "held",
  "threshold_ps": 40,
  "horizon_ps": 100,
  "total_faults": 16,
  "annotated_faults": 3,
  "critical_faults": 3,
  "critical_detected": 1,
  "critical_untestable": 1,
  "critical_aborted": 1,
  "weighted_coverage_pct": 42.5532,
  "undetected_critical_classes_total": 2,
  "undetected_critical_classes_cut": 1,
  "undetected_critical_classes": [
    {{"net": "a\"", "pin": {pin}, "transition": "slow_to_fall", "slack_ps": 25, "status": "aborted", "faults": 2}}
  ]
}}
"#
            )
        );
        assert!(json::parse(&cut).is_ok());
        assert!(json::parse(&full.json()).is_ok());

        let counts_only = report(&netlist, &table, status, weighting, 0);
        assert!(counts_only.undetected_critical_classes().is_empty());
        assert_eq!(counts_only.undetected_critical_classes_total(), 2);
        assert_eq!(counts_only.undetected_critical_classes_cut(), 2);
        let json = counts_only.json();
        assert!(json.contains("\"undetected_critical_classes\": []\n"));
        assert!(json.contains("\"undetected_critical_classes_cut\": 2,"));

        table.set(a.slow_to_rise(), 25.0).unwrap();
        let tied = report(&netlist, &table, status, weighting, 1);
        assert_eq!(
            tied.undetected_critical_classes()[0]
                .representative
                .transition,
            SlowToRise
        );
    }

    #[test]
    fn without_any_weight_the_weighted_coverage_is_null() {
        let netlist = netlist();
        let weighting = SlackWeighting::new(0.0, 100.0).unwrap();
        let detected = |_: &str, _| TransitionStatus::Detected;
        let mut table = SlackTable::new(&netlist);
        for slack in [None, Some(100.0)] {
            if let Some(slack) = slack {
                table.set_net("d", slack).unwrap();
            }
            let report = report(&netlist, &table, detected, weighting, 1);
            assert_eq!(report.weighted_coverage_pct(), None);
            assert!(report.json().contains("\"weighted_coverage_pct\": null,"));
        }
    }
}
