//! The diagnosis as JSON.
//!
//! Written by hand with a fixed key order, so the same diagnosis gives
//! the same text. Written from scratch for this crate.

use crate::fault::{FaultSite, NetId, Netlist, PinId, StuckAtFault, TransitionFault};
use crate::json::escaped;

use super::{
    bridge::{LIBRARY_SCHEMA as BRIDGE_LIBRARY_SCHEMA, SCHEMA as BRIDGE_SCHEMA},
    transition::{LIBRARY_SCHEMA as TRANSITION_LIBRARY_SCHEMA, SCHEMA as TRANSITION_SCHEMA},
    BridgeCandidate, BridgeDiagnosis, Candidate, Diagnosis, TransitionCandidate,
    TransitionDiagnosis, LIBRARY_SCHEMA, SCHEMA,
};

/// Returns the comma that follows the entry at `index` of `len`.
fn trailing(index: usize, len: usize) -> &'static str {
    if index + 1 < len {
        ","
    } else {
        ""
    }
}

/// Appends `indent` levels of two spaces, `text` and a newline.
fn line(json: &mut String, indent: usize, text: &str) {
    json.push_str(&" ".repeat(indent * 2));
    json.push_str(text);
    json.push('\n');
}

/// What reads the net at `pin`: `instance/pin` for the input pin of a
/// library cell instance, and otherwise the sink as it is described.
fn reader(netlist: &Netlist, pin: PinId) -> String {
    netlist
        .cell_pin(pin)
        .map(|cell_pin| cell_pin.name())
        .unwrap_or_else(|| netlist.pin(pin).sink.to_string())
}

/// The `driver` member of a stem fault: `instance/pin` when a library
/// cell output drives the net, and otherwise nothing.
fn driver(netlist: &Netlist, net: NetId) -> String {
    netlist
        .cell_output(net)
        .map(|cell_pin| format!(", \"driver\": \"{}\"", escaped(&cell_pin.name())))
        .unwrap_or_default()
}

/// Returns one endpoint of a short as a JSON object: its net, and the
/// cell output that drives it where one does.
fn endpoint_json(netlist: &Netlist, net: NetId) -> String {
    format!(
        "{{\"net\": \"{}\"{}}}",
        escaped(netlist.net_name(net)),
        driver(netlist, net)
    )
}

/// Returns one fault as a JSON object.
fn fault_json(netlist: &Netlist, fault: StuckAtFault) -> String {
    let stuck_at = usize::from(fault.stuck_at);
    match fault.site {
        FaultSite::Stem(net) => format!(
            "{{\"stuck_at\": {stuck_at}, \"site\": \"stem\", \"net\": \"{}\"{}}}",
            escaped(netlist.net_name(net)),
            driver(netlist, net)
        ),
        FaultSite::Pin(pin) => {
            let observed = netlist.pin(pin);
            format!(
                "{{\"stuck_at\": {stuck_at}, \"site\": \"pin\", \"net\": \"{}\", \"pin\": {}, \"reader\": \"{}\"}}",
                escaped(netlist.net_name(observed.net)),
                pin.0,
                escaped(&reader(netlist, pin))
            )
        }
    }
}

/// Returns one transition fault as a JSON object.
fn transition_fault_json(netlist: &Netlist, fault: TransitionFault) -> String {
    let transition = fault.transition.name();
    match fault.site {
        FaultSite::Stem(net) => format!(
            "{{\"transition\": \"{transition}\", \"site\": \"stem\", \"net\": \"{}\"{}}}",
            escaped(netlist.net_name(net)),
            driver(netlist, net)
        ),
        FaultSite::Pin(pin) => {
            let observed = netlist.pin(pin);
            format!(
                "{{\"transition\": \"{transition}\", \"site\": \"pin\", \"net\": \"{}\", \"pin\": {}, \"reader\": \"{}\"}}",
                escaped(netlist.net_name(observed.net)),
                pin.0,
                escaped(&reader(netlist, pin))
            )
        }
    }
}

/// What every ranked candidate lets the JSON write, whatever the fault
/// model: its three counts.
trait Ranked {
    /// The `matched`, `missed` and `extra` counts.
    fn counts(&self) -> (u64, u64, u64);
}

impl Ranked for Candidate {
    fn counts(&self) -> (u64, u64, u64) {
        (self.matched, self.missed, self.extra)
    }
}

impl Ranked for TransitionCandidate {
    fn counts(&self) -> (u64, u64, u64) {
        (self.matched, self.missed, self.extra)
    }
}

impl Ranked for BridgeCandidate {
    fn counts(&self) -> (u64, u64, u64) {
        (self.matched, self.missed, self.extra)
    }
}

/// Appends the `equivalent_faults` member of one candidate: every raw
/// fault of its class, as `fault_json` writes them.
fn write_faults<F: Copy>(json: &mut String, faults: &[F], fault_json: impl Fn(F) -> String) {
    if faults.is_empty() {
        line(json, 3, "\"equivalent_faults\": []");
    } else {
        line(json, 3, "\"equivalent_faults\": [");
        for (index, &fault) in faults.iter().enumerate() {
            line(
                json,
                4,
                &format!("{}{}", fault_json(fault), trailing(index, faults.len())),
            );
        }
        line(json, 3, "]");
    }
}

/// Appends the two endpoints and the model of one short.
fn write_short(json: &mut String, netlist: &Netlist, candidate: &BridgeCandidate) {
    line(
        json,
        3,
        &format!("\"model\": \"{}\",", candidate.model.name()),
    );
    line(
        json,
        3,
        &format!("\"a\": {},", endpoint_json(netlist, candidate.a)),
    );
    line(
        json,
        3,
        &format!("\"b\": {}", endpoint_json(netlist, candidate.b)),
    );
}

/// Appends one candidate, closed with `closer`: its three counts, then
/// what `body` writes of the fault it names.
fn write_candidate<C: Ranked>(
    json: &mut String,
    candidate: &C,
    body: impl Fn(&mut String, &C),
    closer: &str,
) {
    let (matched, missed, extra) = candidate.counts();
    line(json, 2, "{");
    line(json, 3, &format!("\"matched\": {matched},"));
    line(json, 3, &format!("\"missed\": {missed},"));
    line(json, 3, &format!("\"extra\": {extra},"));
    body(json, candidate);
    line(json, 2, &format!("}}{closer}"));
}

/// Appends the candidate counts and the ranked candidates.
fn write_ranked<C: Ranked>(
    json: &mut String,
    candidates: usize,
    exact: usize,
    ranked: &[C],
    body: impl Fn(&mut String, &C),
) {
    line(json, 1, &format!("\"candidates\": {candidates},"));
    line(json, 1, &format!("\"exact_candidates\": {exact},"));
    line(
        json,
        1,
        &format!("\"candidates_cut\": {},", candidates - ranked.len()),
    );
    if ranked.is_empty() {
        line(json, 1, "\"ranked\": []");
    } else {
        line(json, 1, "\"ranked\": [");
        for (index, candidate) in ranked.iter().enumerate() {
            write_candidate(json, candidate, &body, trailing(index, ranked.len()));
        }
        line(json, 1, "]");
    }
}

/// Returns `diagnosis` as JSON.
pub(super) fn write(diagnosis: &Diagnosis<'_>) -> String {
    let netlist = diagnosis.netlist;
    let mut json = String::from("{\n");
    let schema = if netlist.has_library_cells() {
        LIBRARY_SCHEMA
    } else {
        SCHEMA
    };
    line(&mut json, 1, &format!("\"schema\": \"{schema}\","));
    line(
        &mut json,
        1,
        &format!("\"applied\": {},", diagnosis.applied),
    );
    line(
        &mut json,
        1,
        &format!("\"failures\": {},", diagnosis.failures),
    );
    line(
        &mut json,
        1,
        &format!("\"log_cut\": {},", diagnosis.log_cut),
    );
    write_ranked(
        &mut json,
        diagnosis.candidates,
        diagnosis.exact,
        &diagnosis.ranked,
        |json: &mut String, candidate: &Candidate| {
            write_faults(json, &candidate.equivalent_faults, |fault| {
                fault_json(netlist, fault)
            })
        },
    );
    json.push_str("}\n");
    json
}

/// Returns `diagnosis` as JSON.
pub(super) fn write_transition(diagnosis: &TransitionDiagnosis<'_>) -> String {
    let netlist = diagnosis.netlist;
    let mut json = String::from("{\n");
    let schema = if netlist.has_library_cells() {
        TRANSITION_LIBRARY_SCHEMA
    } else {
        TRANSITION_SCHEMA
    };
    line(&mut json, 1, &format!("\"schema\": \"{schema}\","));
    line(&mut json, 1, "\"fault_model\": \"transition\",");
    line(
        &mut json,
        1,
        &format!("\"launch\": \"{}\",", diagnosis.scheme.name()),
    );
    line(
        &mut json,
        1,
        &format!("\"applied\": {},", diagnosis.applied),
    );
    line(
        &mut json,
        1,
        &format!("\"failures\": {},", diagnosis.failures),
    );
    line(
        &mut json,
        1,
        &format!("\"log_cut\": {},", diagnosis.log_cut),
    );
    line(
        &mut json,
        1,
        &format!("\"known_points\": {},", diagnosis.known_points),
    );
    write_ranked(
        &mut json,
        diagnosis.candidates,
        diagnosis.exact,
        &diagnosis.ranked,
        |json: &mut String, candidate: &TransitionCandidate| {
            write_faults(json, &candidate.equivalent_faults, |fault| {
                transition_fault_json(netlist, fault)
            })
        },
    );
    json.push_str("}\n");
    json
}

/// Returns `diagnosis` as JSON.
pub(super) fn write_bridge(diagnosis: &BridgeDiagnosis<'_>) -> String {
    let netlist = diagnosis.netlist;
    let mut json = String::from("{\n");
    let schema = if netlist.has_library_cells() {
        BRIDGE_LIBRARY_SCHEMA
    } else {
        BRIDGE_SCHEMA
    };
    line(&mut json, 1, &format!("\"schema\": \"{schema}\","));
    line(&mut json, 1, "\"fault_model\": \"bridge\",");
    line(
        &mut json,
        1,
        &format!("\"applied\": {},", diagnosis.applied),
    );
    line(
        &mut json,
        1,
        &format!("\"failures\": {},", diagnosis.failures),
    );
    line(
        &mut json,
        1,
        &format!("\"log_cut\": {},", diagnosis.log_cut),
    );
    line(
        &mut json,
        1,
        &format!("\"skipped_feedback\": {},", diagnosis.skipped_feedback),
    );
    write_ranked(
        &mut json,
        diagnosis.candidates,
        diagnosis.exact,
        &diagnosis.ranked,
        |json: &mut String, candidate: &BridgeCandidate| write_short(json, netlist, candidate),
    );
    json.push_str("}\n");
    json
}
