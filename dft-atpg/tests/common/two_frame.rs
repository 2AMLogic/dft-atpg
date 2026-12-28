//! The brute-force two-frame oracle of the transition tests. It is
//! two-valued and scalar, evaluates every gate from the definition
//! documented on [`GateKind`], and calls nothing from `dft_atpg::sim` or
//! from a generator. Provenance: original construction.

// Each test binary uses only part of it.
#![allow(dead_code)]

use dft_atpg::fault::{FaultSite, GateKind, Netlist, Transition, TransitionFault};

/// One gate, by the definition documented on [`GateKind`].
pub fn gate_value(kind: GateKind, inputs: &[bool]) -> bool {
    match kind {
        GateKind::Buf => inputs[0],
        GateKind::Not => !inputs[0],
        GateKind::And => inputs.iter().all(|&value| value),
        GateKind::Nand => !inputs.iter().all(|&value| value),
        GateKind::Or => inputs.iter().any(|&value| value),
        GateKind::Nor => !inputs.iter().any(|&value| value),
        GateKind::Xor => inputs.iter().filter(|&&value| value).count() % 2 == 1,
        GateKind::Xnor => inputs.iter().filter(|&&value| value).count() % 2 == 0,
        GateKind::Mux => inputs[usize::from(inputs[2])],
        GateKind::Tie0 => false,
        GateKind::Tie1 => true,
    }
}

/// A site held at a value: the oracle's own picture of a stuck-at fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Forced {
    pub site: FaultSite,
    pub value: bool,
}

fn forced_at(forced: Option<Forced>, site: FaultSite, value: bool) -> bool {
    match forced {
        Some(forced) if forced.site == site => forced.value,
        _ => value,
    }
}

/// The value of every net when the combinational inputs hold `inputs`,
/// with `forced` wherever its site is driven or read.
pub fn values(netlist: &Netlist, inputs: &[bool], forced: Option<Forced>) -> Vec<bool> {
    let mut nets = vec![false; netlist.num_nets()];
    for (&net, &value) in netlist.combinational_inputs().iter().zip(inputs) {
        nets[net.index()] = forced_at(forced, FaultSite::Stem(net), value);
    }
    for &id in netlist.topological_order() {
        let net_gate = netlist.gate(id);
        let inputs: Vec<bool> = net_gate
            .input_pins()
            .zip(net_gate.inputs())
            .map(|(pin, &net)| forced_at(forced, FaultSite::Pin(pin), nets[net.index()]))
            .collect();
        let output = gate_value(net_gate.kind(), &inputs);
        nets[net_gate.output().index()] =
            forced_at(forced, FaultSite::Stem(net_gate.output()), output);
    }
    nets
}

/// What every observation pin reads, with `forced` where its pin observes.
pub fn observations(netlist: &Netlist, values: &[bool], forced: Option<Forced>) -> Vec<bool> {
    netlist
        .combinational_outputs()
        .iter()
        .map(|&pin| {
            forced_at(
                forced,
                FaultSite::Pin(pin),
                values[netlist.pin(pin).net.index()],
            )
        })
        .collect()
}

/// The two frames of one pattern: the nets after frame 1, the
/// combinational inputs of frame 2 and the good response of frame 2.
pub struct Frames {
    pub first: Vec<bool>,
    pub second: Vec<bool>,
    pub good: Vec<bool>,
}

/// Frame 1 from `pattern`, then frame 2 with the primary inputs of frame 1
/// and the state captured at the scan cell data inputs.
pub fn frames(netlist: &Netlist, pattern: &[bool]) -> Frames {
    let first = values(netlist, pattern, None);
    let mut second = pattern[..netlist.primary_inputs().len()].to_vec();
    second.extend(
        netlist
            .scan_cells()
            .map(|cell| first[netlist.pin(netlist.scan_cell(cell).d).net.index()]),
    );
    let good = observations(netlist, &values(netlist, &second, None), None);
    Frames {
        first,
        second,
        good,
    }
}

/// The value the delayed edge starts from: a rise starts at 0, a fall at 1.
pub fn held(fault: TransitionFault) -> bool {
    fault.transition == Transition::SlowToFall
}

pub fn site_value(netlist: &Netlist, site: FaultSite, values: &[bool]) -> bool {
    match site {
        FaultSite::Stem(net) => values[net.index()],
        FaultSite::Pin(pin) => values[netlist.pin(pin).net.index()],
    }
}

/// Whether the frame whose combinational inputs are `inputs` detects the
/// stuck-at fault the transition becomes: the site forced to the value the
/// delayed edge starts from changes some observed response.
pub fn captures(netlist: &Netlist, inputs: &[bool], fault: TransitionFault) -> bool {
    capture_differences(netlist, inputs, fault)
        .into_iter()
        .any(|differs| differs)
}

/// At which observation pins the frame whose combinational inputs are
/// `inputs` detects the stuck-at fault the transition becomes: the pin's
/// good response, and its response with the site forced to the value the
/// delayed edge starts from, differ there.
pub fn capture_differences(
    netlist: &Netlist,
    inputs: &[bool],
    fault: TransitionFault,
) -> Vec<bool> {
    let forced = Some(Forced {
        site: fault.site,
        value: held(fault),
    });
    let good = observations(netlist, &values(netlist, inputs, None), None);
    let faulty = observations(netlist, &values(netlist, inputs, forced), forced);
    good.iter().zip(faulty).map(|(g, f)| *g != f).collect()
}

/// The brute-force two-frame oracle.
pub fn detects(netlist: &Netlist, frames: &Frames, fault: TransitionFault) -> bool {
    site_value(netlist, fault.site, &frames.first) == held(fault)
        && captures(netlist, &frames.second, fault)
}
