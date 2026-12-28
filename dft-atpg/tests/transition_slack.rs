//! Slack-ordered transition test generation and the slack input it takes.
//! Provenance: original construction.

mod common;

use common::{build, gate};
use dft_atpg::atpg::{
    SlackError, SlackTable, SlackWeighting, TransitionFlow, TransitionStatus, TransitionTestSet,
};
use dft_atpg::fault::{
    transition_faults, CollapsedTransitionFaults, FaultSite, GateKind, NetId, Netlist,
    NetlistBuilder, PinId, TransitionFault,
};
use dft_atpg::sim::TransitionSimulator;

/// Two independent cones, each a two-bit ring with an AND: `x` before `y`
/// in net, pin and fault order.
fn two_cones() -> Netlist {
    let mut builder = NetlistBuilder::new();
    for cone in ["x", "y"] {
        let q0 = builder.net(&format!("{cone}q0"));
        let q1 = builder.net(&format!("{cone}q1"));
        let d0 = gate(&mut builder, &format!("{cone}d0"), GateKind::Not, &[q1]);
        let d1 = gate(&mut builder, &format!("{cone}d1"), GateKind::And, &[q0, q1]);
        builder.add_scan_cell(q0, d0);
        builder.add_scan_cell(q1, d1);
    }
    build(builder)
}

fn weighting() -> SlackWeighting {
    SlackWeighting::new(0.0, 100.0).unwrap()
}

fn first_pattern_detects(
    netlist: &Netlist,
    set: &TransitionTestSet,
    fault: TransitionFault,
) -> bool {
    let mut simulator = TransitionSimulator::with_faults(netlist, [fault]);
    simulator.simulate(&set.patterns()[..1]).unwrap();
    simulator.detected(fault)
}

#[test]
fn the_tightest_class_is_targeted_first() {
    let netlist = two_cones();
    let classes = CollapsedTransitionFaults::new(&netlist);
    let flow = || TransitionFlow::new(&netlist).compaction(false);
    let plain = flow().run();
    // The last class in raw order that has a test and that the first
    // pattern of a run without slack misses.
    let tight = classes
        .representatives()
        .iter()
        .rev()
        .copied()
        .find(|&fault| {
            let at = plain.faults().iter().position(|&f| f == fault).unwrap();
            plain.statuses()[at] == TransitionStatus::Detected
                && !first_pattern_detects(&netlist, &plain, fault)
        })
        .expect("some class is missed by the first pattern");
    let net = match tight.site {
        FaultSite::Stem(net) => net,
        FaultSite::Pin(pin) => netlist.pin(pin).net,
    };
    assert!(netlist.net_name(net).starts_with('y'));

    let mut table = SlackTable::new(&netlist);
    table.set(tight, -10.0).unwrap();
    // Looser slack on the first cone must not come ahead.
    table.set_net("xd0", 50.0).unwrap();
    for collapse in [true, false] {
        let ordered = flow()
            .collapse(collapse)
            .slack(table.clone(), weighting(), 0)
            .run();
        assert!(first_pattern_detects(&netlist, &ordered, tight));
    }
}

/// `q -> m = BUF q -> n = <kind> m -> d = BUF n`, captured by a second
/// cell whose inverted output q's cell captures, behind an unrelated cone
/// that comes first in raw fault order.
fn chain(kind: GateKind) -> Netlist {
    let mut builder = NetlistBuilder::new();
    let p = builder.net("p");
    let e = gate(&mut builder, "e", GateKind::Not, &[p]);
    builder.add_scan_cell(p, e);
    let q = builder.net("q");
    let m = gate(&mut builder, "m", GateKind::Buf, &[q]);
    let n = gate(&mut builder, "n", kind, &[m]);
    let d = gate(&mut builder, "d", GateKind::Buf, &[n]);
    let s = builder.net("s");
    let back = gate(&mut builder, "back", GateKind::Not, &[s]);
    builder.add_scan_cell(s, d);
    builder.add_scan_cell(q, back);
    build(builder)
}

#[test]
fn a_chain_takes_the_slack_of_its_most_downstream_pin() {
    for kind in [GateKind::Buf, GateKind::Not] {
        let netlist = chain(kind);
        // The data pin that reads d.
        let data: PinId = netlist.fanout(netlist.net_id("d").unwrap())[0];
        let q: NetId = netlist.net_id("q").unwrap();
        // The fall at the data pin starts as a rise at q through an inverter.
        let fault = FaultSite::Pin(data).slow_to_fall();
        let upstream = if kind == GateKind::Not {
            FaultSite::Stem(q).slow_to_rise()
        } else {
            FaultSite::Stem(q).slow_to_fall()
        };
        let classes = CollapsedTransitionFaults::new(&netlist);
        assert_eq!(classes.mapping(upstream).representative, fault);

        let plain = TransitionFlow::new(&netlist).compaction(false).run();
        assert!(!first_pattern_detects(&netlist, &plain, upstream), "{kind}");

        let mut table = SlackTable::new(&netlist);
        table.set(fault, -1.0).unwrap();
        let set = TransitionFlow::new(&netlist)
            .compaction(false)
            .slack(table, weighting(), 0)
            .run();
        assert!(first_pattern_detects(&netlist, &set, upstream), "{kind}");
        let report = set.slack_report().unwrap();
        // The class inherits the target priority, and only the annotated
        // downstream pin contributes to the critical fault count.
        assert_eq!(report.critical_faults(), 1, "{kind}");
        assert_eq!(report.critical_detected(), 1, "{kind}");
    }
}

#[test]
fn coverage_uses_individual_annotations_within_a_class() {
    // The scan cell can toggle q. The held input a cannot transition.
    let mut builder = NetlistBuilder::new();
    let q = builder.net("q");
    let d = gate(&mut builder, "d", GateKind::Not, &[q]);
    builder.add_scan_cell(q, d);
    let a = builder.net("a");
    builder.add_primary_input(a);
    builder.add_primary_output(a);
    let netlist = build(builder);

    let detected = FaultSite::Stem(q).slow_to_rise();
    let untestable = FaultSite::Stem(a).slow_to_rise();
    let mut table = SlackTable::new(&netlist);
    for fault in transition_faults(&netlist) {
        table.set(fault, 200.0).unwrap();
    }
    for fault in [detected, untestable] {
        table.set(fault, -1.0).unwrap();
    }

    for collapse in [true, false] {
        let set = TransitionFlow::new(&netlist)
            .collapse(collapse)
            .slack(table.clone(), weighting(), 1)
            .run();
        let status = |fault| {
            let index = set.faults().iter().position(|&f| f == fault).unwrap();
            set.statuses()[index]
        };
        assert_eq!(status(detected), TransitionStatus::Detected);
        assert_eq!(status(untestable), TransitionStatus::Untestable);

        let report = set.slack_report().unwrap();
        assert_eq!(report.critical_faults(), 2);
        assert_eq!(report.critical_detected(), 1);
        assert_eq!(report.weighted_coverage_pct(), Some(50.0));
        assert_eq!(report.undetected_critical_classes_total(), 1);
        assert_eq!(report.undetected_critical_classes_cut(), 0);
        let undetected = report.undetected_critical_classes();
        assert_eq!(undetected.len(), 1);
        let class = &undetected[0];
        assert_eq!(
            class.representative,
            set.classes().mapping(untestable).representative
        );
        assert_eq!(table.slack(class.representative), Ok(Some(200.0)));
        assert_eq!(class.slack_ps, -1.0);
        assert_eq!(class.faults, 2);
    }
}

#[test]
fn without_slack_there_is_no_report_and_with_it_the_output_repeats() {
    let netlist = common::scan_adder(3);
    let plain = TransitionFlow::new(&netlist).run();
    assert!(plain.slack_report().is_none());
    // An empty table changes neither the order nor the coverage report.
    let empty = TransitionFlow::new(&netlist)
        .slack(SlackTable::new(&netlist), weighting(), 0)
        .run();
    assert_eq!(empty.patterns(), plain.patterns());
    assert_eq!(empty.statuses(), plain.statuses());
    assert_eq!(empty.coverage_json(), plain.coverage_json());

    let run = || {
        let mut table = SlackTable::new(&netlist);
        for (index, net) in netlist.nets().enumerate() {
            let slack = (index % 7) as f64 * 10.0 - 20.0;
            table.set_net(netlist.net_name(net), slack).unwrap();
        }
        TransitionFlow::new(&netlist)
            .slack(table, weighting(), 5)
            .run()
    };
    let (first, second) = (run(), run());
    assert_eq!(first, second);
    assert_eq!(
        first.slack_report().unwrap().json(),
        second.slack_report().unwrap().json()
    );
}

#[test]
fn guidance_is_read_by_net_and_null_or_absent_is_unannotated() {
    let netlist = chain(GateKind::Not);
    let table = SlackTable::from_chronos_guidance(
        &netlist,
        r#"{"design": "t", "summary": {"nets_truncated": true}, "nets": [
            {"net_name": "q", "worst_setup_slack_ps": -3.5, "criticality": 1.0},
            {"net_name": "m", "worst_setup_slack_ps": null}
        ]}"#,
    )
    .unwrap();
    let net = |name| netlist.net_id(name).unwrap();
    for site in [
        FaultSite::Stem(net("q")),
        FaultSite::Pin(netlist.fanout(net("q"))[0]),
    ] {
        assert_eq!(table.slack(site.slow_to_rise()), Ok(Some(-3.5)));
        assert_eq!(table.slack(site.slow_to_fall()), Ok(Some(-3.5)));
    }
    for name in ["m", "p"] {
        assert_eq!(
            table.slack(FaultSite::Stem(net(name)).slow_to_rise()),
            Ok(None)
        );
    }
}

#[test]
fn bad_input_is_a_typed_error() {
    let netlist = chain(GateKind::Buf);
    let read = |text: &str| SlackTable::from_chronos_guidance(&netlist, text).unwrap_err();
    let entry = |name: &str, slack: &str| {
        format!(r#"{{"nets": [{{"net_name": "{name}", "worst_setup_slack_ps": {slack}}}]}}"#)
    };
    assert!(matches!(read("{"), SlackError::Json { .. }));
    assert!(matches!(read("{}"), SlackError::Schema { .. }));
    assert!(matches!(
        read(r#"{"nets": [{}]}"#),
        SlackError::Schema { .. }
    ));
    assert!(matches!(
        read(r#"{"nets": [{"net_name": "q"}]}"#),
        SlackError::Schema { .. }
    ));
    assert!(matches!(
        read(&entry("q", "\"1\"")),
        SlackError::Schema { .. }
    ));
    // An unknown net is refused even without a slack.
    for slack in ["1", "null"] {
        assert_eq!(
            read(&entry("zz", slack)),
            SlackError::UnknownNet { net: "zz".into() }
        );
    }
    assert!(matches!(
        read(&entry("q", "1e999")),
        SlackError::NonFiniteSlack { .. }
    ));
    assert_eq!(
        read(
            r#"{"nets": [{"net_name": "q", "worst_setup_slack_ps": null},
                         {"net_name": "q", "worst_setup_slack_ps": 1}]}"#
        ),
        SlackError::DuplicateNet { net: "q".into() }
    );

    let mut table = SlackTable::new(&netlist);
    // The first out-of-range stem would alias pin 0 if flattened unchecked.
    let first_pin = FaultSite::Pin(PinId(0)).slow_to_rise();
    table.set(first_pin, -7.0).unwrap();
    assert_eq!(table.slack(first_pin), Ok(Some(-7.0)));
    for site in [
        FaultSite::Pin(PinId(netlist.num_pins() as u32)),
        FaultSite::Stem(NetId(netlist.num_nets() as u32)),
    ] {
        assert_eq!(
            table.set(site.slow_to_rise(), 0.0),
            Err(SlackError::UnknownSite { site })
        );
        assert_eq!(
            table.slack(site.slow_to_rise()),
            Err(SlackError::UnknownSite { site })
        );
    }
    for slack in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(
            table.set_net("q", slack),
            Err(SlackError::NonFiniteSlack { .. })
        ));
        assert!(matches!(
            SlackWeighting::new(slack, 1.0),
            Err(SlackError::InvalidThreshold { .. })
        ));
    }
    for horizon in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(
            SlackWeighting::new(0.0, horizon),
            Err(SlackError::InvalidHorizon { .. })
        ));
    }
}
