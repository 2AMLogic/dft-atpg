//! Tests of netlist construction, validation and levelization.
//!
//! Every circuit here is an original fixture written from its equations.

use super::*;
use crate::fault::Arity;

/// Creates one net per name, in order.
fn nets<const N: usize>(builder: &mut NetlistBuilder, names: [&str; N]) -> [NetId; N] {
    names.map(|name| builder.net(name))
}

/// Creates one primary input per name, in order.
fn inputs<const N: usize>(builder: &mut NetlistBuilder, names: [&str; N]) -> [NetId; N] {
    names.map(|name| {
        let net = builder.net(name);
        builder.add_primary_input(net);
        net
    })
}

fn build(builder: NetlistBuilder) -> Netlist {
    builder
        .build()
        .unwrap_or_else(|error| panic!("a valid netlist was rejected: {error}"))
}

fn error(builder: NetlistBuilder) -> NetlistError {
    builder
        .build()
        .expect_err("an invalid netlist was accepted")
}

fn net(netlist: &Netlist, name: &str) -> NetId {
    netlist
        .net_id(name)
        .unwrap_or_else(|| panic!("no net called {name}"))
}

fn level(netlist: &Netlist, name: &str) -> u32 {
    netlist.net_level(net(netlist, name))
}

/// Names a pin by what reads it: `y.1` is input 1 of the gate driving `y`.
fn describe(netlist: &Netlist, pin: PinId) -> String {
    match netlist.pin(pin).sink {
        Sink::GateInput { gate, position } => {
            let output = netlist.gate(gate).output();
            format!("{}.{position}", netlist.net_name(output))
        }
        Sink::PrimaryOutput(index) => format!("PO{index}"),
        Sink::PseudoPrimaryOutput(cell) => format!("PPO{}", cell.0),
    }
}

fn fanout(netlist: &Netlist, name: &str) -> Vec<String> {
    netlist
        .fanout(net(netlist, name))
        .iter()
        .map(|&pin| describe(netlist, pin))
        .collect()
}

/// The topological order, each gate named by the net it drives.
fn order(netlist: &Netlist) -> Vec<&str> {
    netlist
        .topological_order()
        .iter()
        .map(|&gate| netlist.net_name(netlist.gate(gate).output()))
        .collect()
}

/// `y = NAND(AND(a, b), OR(NOT(c), d))`. The gates are declared from the
/// output back to the inputs, so identity order is no topological order.
fn fanout_free_tree() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let [a, b, c, d] = inputs(&mut builder, ["a", "b", "c", "d"]);
    let [n1, n2, n3, y] = nets(&mut builder, ["n1", "n2", "n3", "y"]);
    builder.add_gate(GateKind::Nand, y, &[n1, n3]);
    builder.add_gate(GateKind::Or, n3, &[n2, d]);
    builder.add_gate(GateKind::Not, n2, &[c]);
    builder.add_gate(GateKind::And, n1, &[a, b]);
    builder.add_primary_output(y);
    builder
}

/// A full adder: `sum = a ^ b ^ cin` and `cout = a b + (a ^ b) cin`. All
/// three inputs and the half sum `s1` fan out and reconverge.
fn full_adder() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let [a, b, cin] = inputs(&mut builder, ["a", "b", "cin"]);
    let [s1, sum, c1, c2, cout] = nets(&mut builder, ["s1", "sum", "c1", "c2", "cout"]);
    builder.add_gate(GateKind::Xor, s1, &[a, b]);
    builder.add_gate(GateKind::Xor, sum, &[s1, cin]);
    builder.add_gate(GateKind::And, c1, &[a, b]);
    builder.add_gate(GateKind::And, c2, &[s1, cin]);
    builder.add_gate(GateKind::Or, cout, &[c1, c2]);
    builder.add_primary_output(sum);
    builder.add_primary_output(cout);
    builder
}

/// A ripple-carry adder of `bits` full adders, declared most significant
/// bit first so that every carry is read before its gate is declared.
fn ripple_adder(bits: usize) -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let carry_in = builder.net("c0");
    builder.add_primary_input(carry_in);
    for bit in (0..bits).rev() {
        let [a, b] = [format!("a{bit}"), format!("b{bit}")].map(|name| {
            let net = builder.net(&name);
            builder.add_primary_input(net);
            net
        });
        let [half, sum, generate, propagate, carry, carry_out] = [
            format!("h{bit}"),
            format!("s{bit}"),
            format!("g{bit}"),
            format!("p{bit}"),
            format!("c{bit}"),
            format!("c{}", bit + 1),
        ]
        .map(|name| builder.net(&name));
        builder.add_gate(GateKind::Xor, half, &[a, b]);
        builder.add_gate(GateKind::Xor, sum, &[half, carry]);
        builder.add_gate(GateKind::And, generate, &[a, b]);
        builder.add_gate(GateKind::And, propagate, &[half, carry]);
        builder.add_gate(GateKind::Or, carry_out, &[generate, propagate]);
        builder.add_primary_output(sum);
    }
    let carry_out = builder.net(&format!("c{bits}"));
    builder.add_primary_output(carry_out);
    builder
}

/// A two-bit counter with enable, cut at both state bits: `d0 = q0 ^ en`,
/// `d1 = q1 ^ (q0 en)` and `carry = q1 q0 en`. Each next-state function
/// reads the state bit it feeds.
fn scan_counter() -> NetlistBuilder {
    let mut builder = NetlistBuilder::new();
    let [en] = inputs(&mut builder, ["en"]);
    let [q0, q1, d0, d1, t, carry] = nets(&mut builder, ["q0", "q1", "d0", "d1", "t", "carry"]);
    builder.add_scan_cell(q0, d0);
    builder.add_scan_cell(q1, d1);
    builder.add_gate(GateKind::Xor, d0, &[q0, en]);
    builder.add_gate(GateKind::And, t, &[q0, en]);
    builder.add_gate(GateKind::Xor, d1, &[q1, t]);
    builder.add_gate(GateKind::And, carry, &[q1, t]);
    builder.add_primary_output(carry);
    builder
}

fn fixtures() -> Vec<(&'static str, NetlistBuilder)> {
    vec![
        ("empty", NetlistBuilder::new()),
        ("fanout-free tree", fanout_free_tree()),
        ("full adder", full_adder()),
        ("ripple adder", ripple_adder(8)),
        ("scan counter", scan_counter()),
    ]
}

/// Checks that drivers, sink pins and boundaries all describe one graph.
fn assert_consistent(netlist: &Netlist) {
    for net in netlist.nets() {
        assert_eq!(netlist.net_id(netlist.net_name(net)), Some(net));
    }

    // Every pin is a branch of exactly the net it reads.
    let mut listed = vec![0; netlist.num_pins()];
    for net in netlist.nets() {
        let branches = netlist.fanout(net);
        assert!(branches.windows(2).all(|pair| pair[0] < pair[1]));
        for &pin in branches {
            assert_eq!(netlist.pin(pin).net, net);
            listed[pin.index()] += 1;
        }
    }
    assert!(listed.iter().all(|&count| count == 1));

    // Pins are numbered gate inputs, then primary outputs, then scan cells.
    let mut pins = netlist.pins();
    for id in netlist.gates() {
        let gate = netlist.gate(id);
        assert!(gate.kind().arity().accepts(gate.inputs().len()));
        assert_eq!(netlist.driver(gate.output()), Driver::Gate(id));
        assert_eq!(gate.input_pins().len(), gate.inputs().len());
        for (position, (&net, pin)) in gate.inputs().iter().zip(gate.input_pins()).enumerate() {
            assert_eq!(Some(pin), pins.next());
            assert_eq!(gate.input_pin(position), pin);
            let sink = Sink::GateInput {
                gate: id,
                position: position as u32,
            };
            assert_eq!(netlist.pin(pin), Pin { net, sink });
        }
    }
    for (index, &pin) in netlist.primary_outputs().iter().enumerate() {
        assert_eq!(Some(pin), pins.next());
        assert_eq!(netlist.pin(pin).sink, Sink::PrimaryOutput(index as u32));
    }
    for cell in netlist.scan_cells() {
        let ScanCell { q, d } = netlist.scan_cell(cell);
        assert_eq!(netlist.driver(q), Driver::PseudoPrimaryInput(cell));
        assert_eq!(Some(d), pins.next());
        assert_eq!(netlist.pin(d).sink, Sink::PseudoPrimaryOutput(cell));
    }
    assert_eq!(pins.next(), None);

    for (index, &net) in netlist.primary_inputs().iter().enumerate() {
        assert_eq!(netlist.driver(net), Driver::PrimaryInput(index as u32));
    }
    assert_eq!(
        netlist.combinational_inputs(),
        [netlist.primary_inputs(), netlist.pseudo_primary_inputs()].concat()
    );
    assert_eq!(
        netlist.combinational_outputs(),
        [netlist.primary_outputs(), netlist.pseudo_primary_outputs()].concat()
    );
    // One driver per net, and no driver without a net.
    assert_eq!(
        netlist.num_nets(),
        netlist.primary_inputs().len() + netlist.num_scan_cells() + netlist.num_gates()
    );
}

/// Checks that the topological order visits every driver before its sinks
/// and that the levels are the longest distance from a source.
fn assert_levelized(netlist: &Netlist) {
    let order = netlist.topological_order();
    assert_eq!(order.len(), netlist.num_gates());
    let mut rank = vec![usize::MAX; netlist.num_gates()];
    for (index, &gate) in order.iter().enumerate() {
        assert_eq!(rank[gate.index()], usize::MAX, "a gate is listed twice");
        rank[gate.index()] = index;
    }

    for (index, &id) in order.iter().enumerate() {
        let gate = netlist.gate(id);
        let mut expected = 0;
        for &input in gate.inputs() {
            if let Driver::Gate(driver) = netlist.driver(input) {
                assert!(rank[driver.index()] < index, "a sink precedes its driver");
            }
            expected = expected.max(netlist.net_level(input) + 1);
        }
        assert_eq!(netlist.net_level(gate.output()), expected);
    }

    let key = |gate: GateId| (netlist.net_level(netlist.gate(gate).output()), gate);
    assert!(order.windows(2).all(|pair| key(pair[0]) < key(pair[1])));
    for &net in netlist.combinational_inputs() {
        assert_eq!(netlist.net_level(net), 0);
    }
    let deepest = netlist.nets().map(|net| netlist.net_level(net)).max();
    assert_eq!(netlist.depth(), deepest.unwrap_or(0));
}

#[test]
fn every_fixture_is_one_consistent_levelized_graph() {
    for (name, builder) in fixtures() {
        let netlist = build(builder);
        println!("checking the {name}");
        assert_consistent(&netlist);
        assert_levelized(&netlist);
    }
}

#[test]
fn building_the_same_declarations_twice_gives_the_same_netlist() {
    for ((name, first), (_, second)) in fixtures().into_iter().zip(fixtures()) {
        let (first, second) = (build(first), build(second));
        assert_eq!(
            first.topological_order(),
            second.topological_order(),
            "{name}"
        );
        assert_eq!(first, second, "{name}");
    }
}

#[test]
fn an_empty_builder_gives_an_empty_netlist() {
    let netlist = build(NetlistBuilder::new());
    assert_eq!(
        (
            netlist.num_nets(),
            netlist.num_gates(),
            netlist.num_pins(),
            netlist.num_scan_cells()
        ),
        (0, 0, 0, 0)
    );
    assert_eq!(netlist.depth(), 0);
    assert!(netlist.topological_order().is_empty());
    assert!(netlist.combinational_inputs().is_empty());
    assert!(netlist.combinational_outputs().is_empty());
}

#[test]
fn a_net_keeps_the_identity_of_its_first_mention() {
    let mut builder = NetlistBuilder::new();
    let [a, b, again] = nets(&mut builder, ["a", "b", "a"]);
    assert_eq!((a, b, again), (NetId(0), NetId(1), NetId(0)));
    builder.add_primary_input(a);
    builder.add_primary_input(b);

    let netlist = build(builder);
    assert_eq!(netlist.num_nets(), 2);
    assert_eq!((netlist.net_name(a), netlist.net_name(b)), ("a", "b"));
    assert_eq!(netlist.net_id("b"), Some(b));
    assert_eq!(netlist.net_id("c"), None);
}

#[test]
fn a_fanout_free_tree_levelizes_whatever_the_declaration_order() {
    let netlist = build(fanout_free_tree());

    for net in netlist.nets() {
        assert_eq!(netlist.fanout(net).len(), 1, "{}", netlist.net_name(net));
    }
    assert_eq!(order(&netlist), ["n2", "n1", "n3", "y"]);
    assert_eq!(
        netlist.topological_order(),
        [GateId(2), GateId(3), GateId(1), GateId(0)]
    );
    assert_eq!(
        ["a", "b", "c", "d", "n1", "n2", "n3", "y"].map(|name| level(&netlist, name)),
        [0, 0, 0, 0, 1, 1, 2, 3]
    );
    assert_eq!(netlist.depth(), 3);
}

#[test]
fn gates_on_one_level_are_ordered_by_identity() {
    let mut builder = NetlistBuilder::new();
    let [x, y] = inputs(&mut builder, ["x", "y"]);
    let [late, early, k, m] = nets(&mut builder, ["late", "early", "k", "m"]);
    // `early` is ready as soon as `k` is, one gate before `late` is, yet
    // `late` has the lower identity and both are on level 2.
    let late_gate = builder.add_gate(GateKind::And, late, &[m, x]);
    let early_gate = builder.add_gate(GateKind::Buf, early, &[k]);
    let k_gate = builder.add_gate(GateKind::Not, k, &[y]);
    let m_gate = builder.add_gate(GateKind::Not, m, &[x]);

    let netlist = build(builder);
    assert_levelized(&netlist);
    assert_eq!((level(&netlist, "late"), level(&netlist, "early")), (2, 2));
    assert_eq!(
        netlist.topological_order(),
        [k_gate, m_gate, late_gate, early_gate]
    );
}

#[test]
fn a_reconvergent_adder_exposes_every_driver_and_branch() {
    let netlist = build(full_adder());

    assert_eq!(order(&netlist), ["s1", "c1", "sum", "c2", "cout"]);
    assert_eq!(
        ["a", "b", "cin", "s1", "c1", "sum", "c2", "cout"].map(|name| level(&netlist, name)),
        [0, 0, 0, 1, 1, 2, 2, 3]
    );
    assert_eq!(netlist.depth(), 3);

    assert_eq!(fanout(&netlist, "a"), ["s1.0", "c1.0"]);
    assert_eq!(fanout(&netlist, "b"), ["s1.1", "c1.1"]);
    assert_eq!(fanout(&netlist, "cin"), ["sum.1", "c2.1"]);
    assert_eq!(fanout(&netlist, "s1"), ["sum.0", "c2.0"]);
    assert_eq!(fanout(&netlist, "c1"), ["cout.0"]);
    assert_eq!(fanout(&netlist, "c2"), ["cout.1"]);
    assert_eq!(fanout(&netlist, "sum"), ["PO0"]);
    assert_eq!(fanout(&netlist, "cout"), ["PO1"]);

    let driver = |name| netlist.driver(net(&netlist, name));
    assert_eq!(driver("a"), Driver::PrimaryInput(0));
    assert_eq!(driver("b"), Driver::PrimaryInput(1));
    assert_eq!(driver("cin"), Driver::PrimaryInput(2));
    assert_eq!(driver("s1"), Driver::Gate(GateId(0)));
    assert_eq!(driver("sum"), Driver::Gate(GateId(1)));
    assert_eq!(driver("c1"), Driver::Gate(GateId(2)));
    assert_eq!(driver("c2"), Driver::Gate(GateId(3)));
    assert_eq!(driver("cout"), Driver::Gate(GateId(4)));

    // The two branches of `s1` are different pins of different gates.
    let [to_sum, to_carry] = netlist.fanout(net(&netlist, "s1")) else {
        panic!("s1 has two branches");
    };
    assert_ne!(to_sum, to_carry);
    assert_eq!(*to_sum, netlist.gate(GateId(1)).input_pin(0));
    assert_eq!(*to_carry, netlist.gate(GateId(3)).input_pin(0));
}

#[test]
fn a_ripple_adder_is_as_deep_as_its_carry_chain() {
    let bits = 8;
    let netlist = build(ripple_adder(bits));
    assert_eq!(netlist.num_gates(), 5 * bits);
    assert_eq!(netlist.primary_inputs().len(), 2 * bits + 1);
    assert_eq!(netlist.primary_outputs().len(), bits + 1);
    // Each stage adds an AND and an OR to the carry path after the first XOR.
    assert_eq!(level(&netlist, "c8"), 2 * bits as u32 + 1);
    assert_eq!(netlist.depth(), 2 * bits as u32 + 1);
    // Bit 7 was declared first, yet the carry chain is evaluated from bit 0.
    let carries: Vec<&str> = order(&netlist)
        .into_iter()
        .filter(|name| name.starts_with('c'))
        .collect();
    assert_eq!(carries, ["c1", "c2", "c3", "c4", "c5", "c6", "c7", "c8"]);
}

#[test]
fn scan_cells_cut_feedback_into_pseudo_primary_boundaries() {
    let netlist = build(scan_counter());
    let [en, q0, q1, d0, d1, carry] =
        ["en", "q0", "q1", "d0", "d1", "carry"].map(|name| net(&netlist, name));
    let cells = [ScanCellId(0), ScanCellId(1)];

    // Controllable boundary: the ordinary inputs, then the cut state bits.
    assert_eq!(netlist.primary_inputs(), [en]);
    assert_eq!(netlist.pseudo_primary_inputs(), [q0, q1]);
    assert_eq!(netlist.combinational_inputs(), [en, q0, q1]);
    assert_eq!(netlist.driver(q0), Driver::PseudoPrimaryInput(cells[0]));
    assert_eq!(netlist.driver(q1), Driver::PseudoPrimaryInput(cells[1]));

    // Observable boundary: the ordinary outputs, then the next-state pins.
    let observed: Vec<(String, NetId)> = netlist
        .combinational_outputs()
        .iter()
        .map(|&pin| (describe(&netlist, pin), netlist.pin(pin).net))
        .collect();
    assert_eq!(
        observed,
        [
            ("PO0".to_owned(), carry),
            ("PPO0".to_owned(), d0),
            ("PPO1".to_owned(), d1)
        ]
    );
    assert_eq!(netlist.primary_outputs().len(), 1);
    assert_eq!(netlist.pseudo_primary_outputs().len(), 2);
    assert_eq!(netlist.num_scan_cells(), 2);
    for cell in cells {
        let ScanCell { q, d } = netlist.scan_cell(cell);
        assert_eq!(q, netlist.pseudo_primary_inputs()[cell.index()]);
        assert_eq!(d, netlist.pseudo_primary_outputs()[cell.index()]);
    }

    // No edge crosses a cell: `d0` is computed from `q0`, never the reverse.
    assert_eq!(fanout(&netlist, "d0"), ["PPO0"]);
    assert_eq!(fanout(&netlist, "q0"), ["d0.0", "t.0"]);
    assert_eq!((level(&netlist, "q0"), level(&netlist, "d0")), (0, 1));
    assert_eq!((level(&netlist, "q1"), level(&netlist, "d1")), (0, 2));
    assert_eq!(order(&netlist), ["d0", "t", "d1", "carry"]);
}

#[test]
fn feedback_is_a_cycle_until_a_scan_cell_cuts_it() {
    let toggle = |cut: bool| {
        let mut builder = NetlistBuilder::new();
        let [en] = inputs(&mut builder, ["en"]);
        let [q, d] = nets(&mut builder, ["q", "d"]);
        builder.add_gate(GateKind::Xor, d, &[q, en]);
        if cut {
            builder.add_scan_cell(q, d);
        } else {
            builder.add_gate(GateKind::Buf, q, &[d]);
        }
        builder
    };

    let cycle = error(toggle(false));
    assert_eq!(
        cycle,
        NetlistError::CombinationalCycle {
            nets: vec!["q".to_owned(), "d".to_owned()],
            len: 2
        }
    );
    assert_eq!(
        cycle.to_string(),
        "combinational cycle through 2 nets: `q` -> `d` -> `q`"
    );

    let netlist = build(toggle(true));
    assert_consistent(&netlist);
    assert_levelized(&netlist);
    assert_eq!(order(&netlist), ["d"]);
}

#[test]
fn a_scan_cell_may_capture_its_own_output() {
    let mut builder = NetlistBuilder::new();
    let [q] = nets(&mut builder, ["q"]);
    let cell = builder.add_scan_cell(q, q);

    let netlist = build(builder);
    assert_consistent(&netlist);
    assert_eq!(netlist.driver(q), Driver::PseudoPrimaryInput(cell));
    assert_eq!(fanout(&netlist, "q"), ["PPO0"]);
}

#[test]
fn a_gate_reading_its_own_output_is_a_cycle_of_one_net() {
    let mut builder = NetlistBuilder::new();
    let [a] = inputs(&mut builder, ["a"]);
    let [y] = nets(&mut builder, ["y"]);
    builder.add_gate(GateKind::And, y, &[a, y]);

    let cycle = error(builder);
    assert_eq!(
        cycle,
        NetlistError::CombinationalCycle {
            nets: vec!["y".to_owned()],
            len: 1
        }
    );
    assert_eq!(
        cycle.to_string(),
        "combinational cycle through 1 net: `y` -> `y`"
    );
}

#[test]
fn a_cycle_report_names_the_loop_and_not_the_logic_around_it() {
    let mut builder = NetlistBuilder::new();
    let [a] = inputs(&mut builder, ["a"]);
    let [before, l1, l2, l3, after] = nets(&mut builder, ["before", "l1", "l2", "l3", "after"]);
    // Declared first, so the search for the loop starts downstream of it.
    builder.add_gate(GateKind::Or, after, &[a, l3]);
    builder.add_gate(GateKind::Not, l3, &[l2]);
    builder.add_gate(GateKind::Buf, l2, &[l1]);
    builder.add_gate(GateKind::And, l1, &[before, l3]);
    builder.add_gate(GateKind::Not, before, &[a]);
    builder.add_primary_output(after);

    assert_eq!(
        error(builder),
        NetlistError::CombinationalCycle {
            nets: vec!["l1".to_owned(), "l2".to_owned(), "l3".to_owned()],
            len: 3
        }
    );
}

#[test]
fn a_long_cycle_report_is_cut_short() {
    let len = 40;
    let mut builder = NetlistBuilder::new();
    let ring: Vec<NetId> = (0..len)
        .map(|index| builder.net(&format!("r{index}")))
        .collect();
    for index in 0..len {
        builder.add_gate(GateKind::Buf, ring[index], &[ring[(index + len - 1) % len]]);
    }

    let cycle = error(builder);
    let shown: Vec<String> = (0..MAX_REPORTED_CYCLE_NETS)
        .map(|index| format!("r{index}"))
        .collect();
    assert_eq!(cycle, NetlistError::CombinationalCycle { nets: shown, len });
    let message = cycle.to_string();
    assert!(
        message.starts_with("combinational cycle through 40 nets, first 16 shown: `r0` -> `r1`"),
        "{message}"
    );
    assert!(message.ends_with("`r15` -> ..."), "{message}");
}

#[test]
fn a_net_nothing_drives_is_rejected_wherever_it_is_read() {
    // Read by a gate input.
    let mut builder = NetlistBuilder::new();
    let [a] = inputs(&mut builder, ["a"]);
    let [ghost, y] = nets(&mut builder, ["ghost", "y"]);
    let gate = builder.add_gate(GateKind::And, y, &[a, ghost]);
    builder.add_primary_output(ghost);
    let undriven = error(builder);
    assert_eq!(
        undriven,
        NetlistError::UndrivenNet {
            net: "ghost".to_owned(),
            reader: Some(Sink::GateInput { gate, position: 1 })
        }
    );
    assert_eq!(
        undriven.to_string(),
        "net `ghost` has no driver but is read by input 1 of gate 0"
    );

    // Read by a primary output.
    let mut builder = NetlistBuilder::new();
    let [ghost] = nets(&mut builder, ["ghost"]);
    builder.add_primary_output(ghost);
    let undriven = error(builder);
    assert_eq!(
        undriven,
        NetlistError::UndrivenNet {
            net: "ghost".to_owned(),
            reader: Some(Sink::PrimaryOutput(0))
        }
    );
    assert_eq!(
        undriven.to_string(),
        "net `ghost` has no driver but is read by primary output 0"
    );

    // Read by a scan cell.
    let mut builder = NetlistBuilder::new();
    let [q, ghost] = nets(&mut builder, ["q", "ghost"]);
    let cell = builder.add_scan_cell(q, ghost);
    let undriven = error(builder);
    assert_eq!(
        undriven,
        NetlistError::UndrivenNet {
            net: "ghost".to_owned(),
            reader: Some(Sink::PseudoPrimaryOutput(cell))
        }
    );
    assert_eq!(
        undriven.to_string(),
        "net `ghost` has no driver but is read by the data input of scan cell 0"
    );

    // Read by nothing at all.
    let mut builder = NetlistBuilder::new();
    inputs(&mut builder, ["a"]);
    nets(&mut builder, ["ghost"]);
    let undriven = error(builder);
    assert_eq!(
        undriven,
        NetlistError::UndrivenNet {
            net: "ghost".to_owned(),
            reader: None
        }
    );
    assert_eq!(
        undriven.to_string(),
        "net `ghost` has no driver and nothing reads it"
    );
}

#[test]
fn the_first_undriven_net_is_the_one_reported() {
    let mut builder = NetlistBuilder::new();
    let [first, second, y] = nets(&mut builder, ["first", "second", "y"]);
    builder.add_gate(GateKind::Or, y, &[second, first]);
    assert_eq!(
        error(builder),
        NetlistError::UndrivenNet {
            net: "first".to_owned(),
            reader: Some(Sink::GateInput {
                gate: GateId(0),
                position: 1
            })
        }
    );
}

#[test]
fn a_net_with_two_drivers_is_rejected_whatever_the_drivers_are() {
    let rejected = |declare: fn(&mut NetlistBuilder, NetId, NetId)| {
        let mut builder = NetlistBuilder::new();
        let [a] = inputs(&mut builder, ["a"]);
        let [y] = nets(&mut builder, ["y"]);
        declare(&mut builder, a, y);
        error(builder)
    };
    let conflict = |first, second| NetlistError::MultipleDrivers {
        net: "y".to_owned(),
        first,
        second,
    };

    // Two gate outputs wired together.
    let two_gates = rejected(|builder, a, y| {
        builder.add_gate(GateKind::Buf, y, &[a]);
        builder.add_gate(GateKind::Not, y, &[a]);
    });
    assert_eq!(
        two_gates,
        conflict(Driver::Gate(GateId(0)), Driver::Gate(GateId(1)))
    );
    assert_eq!(
        two_gates.to_string(),
        "net `y` has more than one driver: the output of gate 0 and the output of gate 1"
    );

    // A gate output wired to a primary input.
    let gate_onto_input = rejected(|builder, a, y| {
        builder.add_primary_input(y);
        builder.add_gate(GateKind::Buf, y, &[a]);
    });
    assert_eq!(
        gate_onto_input,
        conflict(Driver::PrimaryInput(1), Driver::Gate(GateId(0)))
    );
    assert_eq!(
        gate_onto_input.to_string(),
        "net `y` has more than one driver: primary input 1 and the output of gate 0"
    );

    // A gate output wired to a scan cell output.
    let gate_onto_cell = rejected(|builder, a, y| {
        builder.add_gate(GateKind::Buf, y, &[a]);
        builder.add_scan_cell(y, a);
    });
    assert_eq!(
        gate_onto_cell,
        conflict(
            Driver::PseudoPrimaryInput(ScanCellId(0)),
            Driver::Gate(GateId(0))
        )
    );
    assert_eq!(
        gate_onto_cell.to_string(),
        "net `y` has more than one driver: the output of scan cell 0 and the output of gate 0"
    );

    // The same net declared a primary input twice.
    let input_twice = rejected(|builder, _, y| {
        builder.add_primary_input(y);
        builder.add_primary_input(y);
    });
    assert_eq!(
        input_twice,
        conflict(Driver::PrimaryInput(1), Driver::PrimaryInput(2))
    );

    // Two scan cells driving one net.
    let two_cells = rejected(|builder, a, y| {
        builder.add_scan_cell(y, a);
        builder.add_scan_cell(y, a);
    });
    assert_eq!(
        two_cells,
        conflict(
            Driver::PseudoPrimaryInput(ScanCellId(0)),
            Driver::PseudoPrimaryInput(ScanCellId(1))
        )
    );

    // A primary input that is also a scan cell output.
    let input_and_cell = rejected(|builder, a, y| {
        builder.add_scan_cell(y, a);
        builder.add_primary_input(y);
    });
    assert_eq!(
        input_and_cell,
        conflict(
            Driver::PrimaryInput(1),
            Driver::PseudoPrimaryInput(ScanCellId(0))
        )
    );
}

#[test]
fn a_net_is_a_primary_output_at_most_once() {
    let mut builder = NetlistBuilder::new();
    let [a] = inputs(&mut builder, ["a"]);
    builder.add_primary_output(a);
    builder.add_primary_output(a);

    let duplicate = error(builder);
    assert_eq!(
        duplicate,
        NetlistError::DuplicatePrimaryOutput {
            net: "a".to_owned()
        }
    );
    assert_eq!(
        duplicate.to_string(),
        "net `a` is declared a primary output more than once"
    );
}

#[test]
fn a_primary_input_may_feed_a_primary_output_directly() {
    let mut builder = NetlistBuilder::new();
    let [a] = inputs(&mut builder, ["a"]);
    builder.add_primary_output(a);

    let netlist = build(builder);
    assert_consistent(&netlist);
    assert_eq!(fanout(&netlist, "a"), ["PO0"]);
    assert_eq!(netlist.depth(), 0);
    assert!(netlist.topological_order().is_empty());
}

#[test]
fn every_primitive_takes_exactly_its_documented_number_of_inputs() {
    let documented: [(GateKind, &[usize]); 11] = [
        (GateKind::Buf, &[1]),
        (GateKind::Not, &[1]),
        (GateKind::And, &[2, 3, 4, 5]),
        (GateKind::Nand, &[2, 3, 4, 5]),
        (GateKind::Or, &[2, 3, 4, 5]),
        (GateKind::Nor, &[2, 3, 4, 5]),
        (GateKind::Xor, &[2, 3, 4, 5]),
        (GateKind::Xnor, &[2, 3, 4, 5]),
        (GateKind::Mux, &[3]),
        (GateKind::Tie0, &[0]),
        (GateKind::Tie1, &[0]),
    ];
    assert_eq!(documented.map(|(kind, _)| kind), GateKind::ALL);

    for (kind, accepted) in documented {
        for count in 0..=5 {
            let mut builder = NetlistBuilder::new();
            let operands: Vec<NetId> = (0..count)
                .map(|index| {
                    let net = builder.net(&format!("i{index}"));
                    builder.add_primary_input(net);
                    net
                })
                .collect();
            let y = builder.net("y");
            let gate = builder.add_gate(kind, y, &operands);
            builder.add_primary_output(y);

            match builder.build() {
                Ok(netlist) => {
                    assert!(accepted.contains(&count), "{kind} took {count} inputs");
                    assert_eq!(netlist.gate(gate).kind(), kind);
                    assert_eq!(netlist.gate(gate).inputs(), operands);
                }
                Err(rejection) => {
                    assert!(
                        !accepted.contains(&count),
                        "{kind} refused {count} inputs: {rejection}"
                    );
                    assert_eq!(
                        rejection,
                        NetlistError::GateArity {
                            gate,
                            kind,
                            output: "y".to_owned(),
                            found: count
                        }
                    );
                }
            }
        }
    }
}

#[test]
fn an_arity_error_states_what_the_primitive_takes() {
    let message = |kind, count: usize| {
        let mut builder = NetlistBuilder::new();
        let [a] = inputs(&mut builder, ["a"]);
        let [y] = nets(&mut builder, ["y"]);
        builder.add_gate(kind, y, &vec![a; count]);
        error(builder).to_string()
    };
    assert_eq!(
        message(GateKind::And, 1),
        "gate 0 (AND driving net `y`) has 1 input, but AND takes at least 2 inputs"
    );
    assert_eq!(
        message(GateKind::Not, 2),
        "gate 0 (NOT driving net `y`) has 2 inputs, but NOT takes exactly 1 input"
    );
    assert_eq!(
        message(GateKind::Mux, 2),
        "gate 0 (MUX driving net `y`) has 2 inputs, but MUX takes exactly 3 inputs"
    );
    assert_eq!(
        message(GateKind::Tie1, 1),
        "gate 0 (TIE1 driving net `y`) has 1 input, but TIE1 takes no inputs"
    );
}

#[test]
fn every_primitive_keeps_its_inputs_in_connection_order() {
    for kind in GateKind::ALL {
        let counts = match kind.arity() {
            Arity::Exactly(count) => vec![count],
            Arity::AtLeast(count) => vec![count, count + 2],
        };
        for count in counts {
            let mut builder = NetlistBuilder::new();
            // Connected in descending net order, so no sorting by identity
            // can pass for connection order.
            let mut operands: Vec<NetId> = (0..count)
                .map(|index| {
                    let net = builder.net(&format!("i{index}"));
                    builder.add_primary_input(net);
                    net
                })
                .collect();
            operands.reverse();
            let y = builder.net("y");
            let id = builder.add_gate(kind, y, &operands);

            let netlist = build(builder);
            let gate = netlist.gate(id);
            assert_eq!(gate.kind(), kind);
            assert_eq!(gate.output(), y);
            assert_eq!(gate.inputs(), operands, "{kind}");
            assert_eq!(gate.input_pins().len(), count);
            for (position, &operand) in operands.iter().enumerate() {
                let pin = gate.input_pin(position);
                let sink = Sink::GateInput {
                    gate: id,
                    position: position as u32,
                };
                assert_eq!(netlist.pin(pin), Pin { net: operand, sink });
                assert_eq!(netlist.fanout(operand), [pin], "{kind}");
            }
        }
    }
}

#[test]
fn a_mux_reads_its_data_at_positions_0_and_1_and_its_select_at_2() {
    let mut builder = NetlistBuilder::new();
    // Created select first, so position does not follow net identity.
    let [sel, when_one, when_zero] = inputs(&mut builder, ["sel", "when_one", "when_zero"]);
    let [y] = nets(&mut builder, ["y"]);
    let id = builder.add_gate(GateKind::Mux, y, &[when_zero, when_one, sel]);

    let netlist = build(builder);
    let mux = netlist.gate(id);
    assert_eq!(mux.inputs()[GateKind::MUX_DATA0], when_zero);
    assert_eq!(mux.inputs()[GateKind::MUX_DATA1], when_one);
    assert_eq!(mux.inputs()[GateKind::MUX_SELECT], sel);
    assert_eq!(fanout(&netlist, "when_zero"), ["y.0"]);
    assert_eq!(fanout(&netlist, "when_one"), ["y.1"]);
    assert_eq!(fanout(&netlist, "sel"), ["y.2"]);
    assert_eq!(netlist.pin(mux.input_pin(GateKind::MUX_SELECT)).net, sel);
}

#[test]
fn constants_have_no_inputs_and_are_sources() {
    let mut builder = NetlistBuilder::new();
    let [a] = inputs(&mut builder, ["a"]);
    let [masked, forced, zero, one] = nets(&mut builder, ["masked", "forced", "zero", "one"]);
    builder.add_gate(GateKind::And, masked, &[a, zero]);
    builder.add_gate(GateKind::Or, forced, &[one, a]);
    let tie0 = builder.add_gate(GateKind::Tie0, zero, &[]);
    let tie1 = builder.add_gate(GateKind::Tie1, one, &[]);
    builder.add_primary_output(masked);
    builder.add_primary_output(forced);

    let netlist = build(builder);
    assert_consistent(&netlist);
    assert_levelized(&netlist);
    for (tie, kind, output) in [(tie0, GateKind::Tie0, zero), (tie1, GateKind::Tie1, one)] {
        let gate = netlist.gate(tie);
        assert_eq!(gate.kind(), kind);
        assert!(gate.inputs().is_empty());
        assert_eq!(gate.input_pins().len(), 0);
        assert_eq!(netlist.driver(output), Driver::Gate(tie));
        assert_eq!(netlist.net_level(output), 0);
    }
    // Constants are sources, but no pattern controls them.
    assert_eq!(netlist.combinational_inputs(), [a]);
    assert_eq!(order(&netlist), ["zero", "one", "masked", "forced"]);
    assert_eq!(fanout(&netlist, "zero"), ["masked.1"]);
    assert_eq!(fanout(&netlist, "one"), ["forced.0"]);
    assert_eq!(netlist.depth(), 1);
}

#[test]
fn inputs_of_one_gate_tied_to_one_net_stay_distinct_pins() {
    let mut builder = NetlistBuilder::new();
    let [enable] = inputs(&mut builder, ["enable"]);
    let [a, squared, picked] = nets(&mut builder, ["a", "squared", "picked"]);
    let and = builder.add_gate(GateKind::And, squared, &[a, a]);
    let mux = builder.add_gate(GateKind::Mux, picked, &[a, a, a]);
    // A gate drives the stem, so levelization must wait for it once per pin.
    builder.add_gate(GateKind::Not, a, &[enable]);

    let netlist = build(builder);
    assert_consistent(&netlist);
    assert_levelized(&netlist);
    assert_eq!(order(&netlist), ["a", "squared", "picked"]);
    assert_eq!(
        fanout(&netlist, "a"),
        ["squared.0", "squared.1", "picked.0", "picked.1", "picked.2"]
    );
    let branches = netlist.fanout(a);
    assert_eq!(
        branches,
        [PinId(0), PinId(1), PinId(2), PinId(3), PinId(4)],
        "five pins, none merged"
    );
    assert_eq!(
        netlist.pin(branches[1]).sink,
        Sink::GateInput {
            gate: and,
            position: 1
        }
    );
    assert_eq!(
        netlist.pin(branches[4]).sink,
        Sink::GateInput {
            gate: mux,
            position: 2
        }
    );
    assert!(branches.iter().all(|&pin| netlist.pin(pin).net == a));
    assert_eq!(netlist.gate(and).inputs(), [a, a]);
}

#[test]
fn one_stem_may_branch_to_a_gate_an_output_and_a_scan_cell() {
    let mut builder = NetlistBuilder::new();
    let [a] = inputs(&mut builder, ["a"]);
    let [stem, q, y] = nets(&mut builder, ["stem", "q", "y"]);
    builder.add_gate(GateKind::Not, stem, &[a]);
    builder.add_gate(GateKind::Xor, y, &[stem, q]);
    builder.add_primary_output(y);
    builder.add_primary_output(stem);
    builder.add_scan_cell(q, stem);

    let netlist = build(builder);
    assert_consistent(&netlist);
    assert_eq!(fanout(&netlist, "stem"), ["y.0", "PO1", "PPO0"]);
    assert_eq!(netlist.driver(stem), Driver::Gate(GateId(0)));
}

#[test]
fn problems_are_reported_in_the_documented_order() {
    // Stage `n` repairs the first `n` problems of a netlist that has all five.
    let stage = |repaired: usize| {
        let mut builder = NetlistBuilder::new();
        let [a] = inputs(&mut builder, ["a"]);
        let [narrow, twice, out, ghost, looped] =
            nets(&mut builder, ["narrow", "twice", "out", "ghost", "looped"]);
        let operands = if repaired >= 1 { &[a, a][..] } else { &[a][..] };
        builder.add_gate(GateKind::And, narrow, operands);
        builder.add_gate(GateKind::Buf, twice, &[a]);
        if repaired < 2 {
            builder.add_gate(GateKind::Not, twice, &[a]);
        }
        builder.add_gate(GateKind::Buf, out, &[a]);
        builder.add_primary_output(out);
        if repaired < 3 {
            builder.add_primary_output(out);
        }
        if repaired < 4 {
            builder.add_primary_output(ghost);
        } else {
            builder.add_primary_input(ghost);
        }
        let feedback = if repaired >= 5 { a } else { looped };
        builder.add_gate(GateKind::Not, looped, &[feedback]);
        builder.build()
    };

    assert!(matches!(stage(0), Err(NetlistError::GateArity { .. })));
    assert!(matches!(
        stage(1),
        Err(NetlistError::MultipleDrivers { .. })
    ));
    assert!(matches!(
        stage(2),
        Err(NetlistError::DuplicatePrimaryOutput { .. })
    ));
    assert!(matches!(stage(3), Err(NetlistError::UndrivenNet { .. })));
    assert!(matches!(
        stage(4),
        Err(NetlistError::CombinationalCycle { .. })
    ));
    assert!(stage(5).is_ok());
}

#[test]
#[should_panic(expected = "net 2 is out of range: this builder's net count is 2")]
fn a_builder_refuses_a_net_index_out_of_its_range() {
    let mut builder = NetlistBuilder::new();
    let [_, last] = nets(&mut builder, ["a", "b"]);
    builder.add_primary_input(last);
    builder.add_primary_input(NetId(last.0 + 1));
}

#[test]
fn an_identity_is_an_index_and_is_not_tied_to_its_graph() {
    // Two live builders give their first net the same identity.
    let mut theirs = NetlistBuilder::new();
    let mut ours = NetlistBuilder::new();
    let foreign = theirs.net("theirs");
    let local = ours.net("ours");
    assert_eq!(foreign, local);

    // Nothing tells the two apart, so `ours` takes `foreign` for its own
    // net, and so does the netlist built from it.
    ours.add_primary_input(local);
    ours.add_primary_output(foreign);
    let netlist = build(ours);
    let output = netlist.pin(netlist.primary_outputs()[0]);
    assert_eq!(netlist.net_name(output.net), "ours");
    assert_eq!(netlist.net_name(foreign), "ours");
    assert_eq!(netlist.driver(foreign), Driver::PrimaryInput(0));
}

#[test]
fn a_netlist_refuses_an_identity_out_of_its_range() {
    let netlist = build(scan_counter());
    // One past the last identity of each kind.
    let net = NetId(id(netlist.num_nets()));
    let gate = GateId(id(netlist.num_gates()));
    let pin = PinId(id(netlist.num_pins()));
    let cell = ScanCellId(id(netlist.num_scan_cells()));
    let lookups: [(&str, &dyn Fn()); 7] = [
        ("net_name", &|| {
            netlist.net_name(net);
        }),
        ("driver", &|| {
            netlist.driver(net);
        }),
        ("fanout", &|| {
            netlist.fanout(net);
        }),
        ("net_level", &|| {
            netlist.net_level(net);
        }),
        ("gate", &|| {
            netlist.gate(gate);
        }),
        ("pin", &|| {
            netlist.pin(pin);
        }),
        ("scan_cell", &|| {
            netlist.scan_cell(cell);
        }),
    ];
    for (name, lookup) in lookups {
        let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(lookup));
        assert!(outcome.is_err(), "{name} took an identity out of range");
    }
}

#[test]
#[should_panic(expected = "NOT gate has no input 1")]
fn a_gate_has_no_pin_beyond_its_inputs() {
    let mut builder = NetlistBuilder::new();
    let [a] = inputs(&mut builder, ["a"]);
    let [y] = nets(&mut builder, ["y"]);
    let not = builder.add_gate(GateKind::Not, y, &[a]);
    build(builder).gate(not).input_pin(1);
}
