//! The diagnosis as JSON.
//!
//! Written by hand with a fixed key order, so the same diagnosis gives
//! the same text. Written from scratch for this crate.

use crate::fault::{FaultSite, Netlist, StuckAtFault};
use crate::json::escaped;

use super::{Candidate, Diagnosis, SCHEMA};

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

/// Returns one fault as a JSON object.
fn fault_json(netlist: &Netlist, fault: StuckAtFault) -> String {
    let stuck_at = usize::from(fault.stuck_at);
    match fault.site {
        FaultSite::Stem(net) => format!(
            "{{\"stuck_at\": {stuck_at}, \"site\": \"stem\", \"net\": \"{}\"}}",
            escaped(netlist.net_name(net))
        ),
        FaultSite::Pin(pin) => {
            let observed = netlist.pin(pin);
            format!(
                "{{\"stuck_at\": {stuck_at}, \"site\": \"pin\", \"net\": \"{}\", \"pin\": {}, \"reader\": \"{}\"}}",
                escaped(netlist.net_name(observed.net)),
                pin.0,
                escaped(&observed.sink.to_string())
            )
        }
    }
}

/// Appends one candidate, closed with `closer`.
fn write_candidate(json: &mut String, netlist: &Netlist, candidate: &Candidate, closer: &str) {
    let faults = &candidate.equivalent_faults;
    line(json, 2, "{");
    line(json, 3, &format!("\"matched\": {},", candidate.matched));
    line(json, 3, &format!("\"missed\": {},", candidate.missed));
    line(json, 3, &format!("\"extra\": {},", candidate.extra));
    if faults.is_empty() {
        line(json, 3, "\"equivalent_faults\": []");
    } else {
        line(json, 3, "\"equivalent_faults\": [");
        for (index, &fault) in faults.iter().enumerate() {
            line(
                json,
                4,
                &format!(
                    "{}{}",
                    fault_json(netlist, fault),
                    trailing(index, faults.len())
                ),
            );
        }
        line(json, 3, "]");
    }
    line(json, 2, &format!("}}{closer}"));
}

/// Returns `diagnosis` as JSON.
pub(super) fn write(diagnosis: &Diagnosis<'_>) -> String {
    let netlist = diagnosis.netlist;
    let ranked = &diagnosis.ranked;
    let mut json = String::from("{\n");
    line(&mut json, 1, &format!("\"schema\": \"{SCHEMA}\","));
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
        &format!("\"candidates\": {},", diagnosis.candidates),
    );
    line(
        &mut json,
        1,
        &format!("\"exact_candidates\": {},", diagnosis.exact),
    );
    line(
        &mut json,
        1,
        &format!("\"candidates_cut\": {},", diagnosis.candidates_cut()),
    );
    if ranked.is_empty() {
        line(&mut json, 1, "\"ranked\": []");
    } else {
        line(&mut json, 1, "\"ranked\": [");
        for (index, candidate) in ranked.iter().enumerate() {
            write_candidate(&mut json, netlist, candidate, trailing(index, ranked.len()));
        }
        line(&mut json, 1, "]");
    }
    json.push_str("}\n");
    json
}
