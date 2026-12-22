//! A single stuck-at fault as a CNF formula that has a model exactly when
//! the fault has a test.
//!
//! # Sources
//!
//! Written from scratch from the published concepts:
//!
//! - The formula of a circuit, one variable per gate output made
//!   equivalent to its function by clauses: the transformation of G. S.
//!   Tseitin, "On the complexity of derivation in propositional calculus",
//!   in *Automation of Reasoning: Classical Papers in Computational Logic
//!   1967-1970*, Symbolic Computation, Springer, 1983, pp. 466-483.
//! - Test pattern generation as the satisfiability of the good circuit
//!   against the faulty one: T. Larrabee, "Test pattern generation using
//!   Boolean satisfiability", IEEE Transactions on Computer-Aided Design
//!   11(1), 1992.
//! - The condition for a test as a Boolean difference: F. F. Sellers Jr.,
//!   M. Y. Hsiao and L. W. Bearnson, "Analyzing errors with the Boolean
//!   difference", IEEE Transactions on Computers C-17(7), 1968.
//!
//! # The construction
//!
//! [`Miter::new`] takes a [`Netlist`] and one [`StuckAtFault`] and writes
//! two copies of the logic the fault can show through, the good circuit
//! and the faulty one, over one set of input variables. The copies form a
//! *miter*: they agree on every observation pin unless a test tells them
//! apart.
//!
//! - **The cone.** The fault changes a net only downstream of its site:
//!   the stem it is on, or the output of the gate whose pin it is on, and
//!   then the output of every gate that reads a changed net. An
//!   observation pin, a primary output or a scan cell data input, can tell
//!   the copies apart only if it reads a changed net or is the faulted pin
//!   itself. The formula holds the nets those pins depend on, each with
//!   the gate that drives it, and nothing else: a net outside this cone
//!   has no variable, its gate has no clauses, and an observation pin the
//!   fault cannot reach is not compared.
//! - **Shared inputs.** Every net of the cone a test pattern controls, a
//!   primary input or a scan cell output, is one variable that both copies
//!   read, unless the fault is on the stem of that net. An input outside
//!   the cone has no variable: no test depends on its value.
//! - **Gate relations.** Every other net of the cone is equated with the
//!   function of the gate that drives it. A net the fault cannot change is
//!   one variable that both copies read, related once; a net it can change
//!   is a variable of its own in each copy. The clauses of each
//!   [`GateKind`] make the output true in exactly the rows of the gate's
//!   truth table. A net driven by a constant gate is a fixed literal and
//!   has no variable. A parity gate of more than two inputs is a chain of
//!   two-input ones over auxiliary variables, each fixed by its own
//!   relation.
//! - **The fault.** A stem fault gives the faulty copy a variable of its
//!   own for that net, fixed to the stuck value, and leaves out the
//!   relation of the gate that drives the net: every gate input and every
//!   observation pin of the faulty copy then reads the stuck value. A
//!   branch fault changes one read alone: at that sink pin of the faulty
//!   copy the gate, the primary output or the scan cell reads the stuck
//!   value, and the other pins of the same net read the net.
//! - **The difference.** For every observation pin the fault can reach, an
//!   auxiliary variable is made equivalent to "the two copies disagree
//!   here", and one clause asks for at least one of them. That clause is
//!   empty when the fault reaches no observation pin.
//!
//! Each copy is acyclic and every relation is an equivalence, so an
//! assignment of the input variables extends to the whole formula in
//! exactly one way. A pin left out of the comparison reads one value in
//! both circuits, whatever the inputs. The formula has a model, therefore,
//! exactly when some assignment of the combinational inputs makes an
//! observation pin differ between the circuits: the Boolean-difference
//! condition for that exact fault, with the reconvergent paths of a stem
//! fault kept apart by the second copy. A model is a test, and
//! [`Miter::pattern`] reads it back. No model proves the fault redundant.
//!
//! ```
//! use dft_atpg::fault::{FaultSite, GateKind, NetlistBuilder};
//! use dft_atpg::sat::{Miter, Outcome, Solver};
//! use dft_atpg::sim::Tri;
//!
//! let mut builder = NetlistBuilder::new();
//! let (a, y) = (builder.net("a"), builder.net("y"));
//! builder.add_primary_input(a);
//! builder.add_gate(GateKind::Not, y, &[a]);
//! builder.add_primary_output(y);
//! let netlist = builder.build()?;
//!
//! // y stuck at 0 needs y = 1, which is a = 0.
//! let miter = Miter::new(&netlist, FaultSite::Stem(y).stuck_at(false));
//! let mut solver = Solver::new(miter.cnf().clone());
//! let Outcome::Sat(model) = solver.solve() else {
//!     unreachable!("the fault has a test");
//! };
//! assert_eq!(miter.pattern(&model).values(), [Tri::Zero]);
//!
//! // A stem fault on an input of a tied parity gate cannot show: the
//! // output is 0 whichever value both reads take.
//! let mut builder = NetlistBuilder::new();
//! let (a, y) = (builder.net("a"), builder.net("y"));
//! builder.add_primary_input(a);
//! builder.add_gate(GateKind::Xor, y, &[a, a]);
//! builder.add_primary_output(y);
//! let tied = builder.build()?;
//! let miter = Miter::new(&tied, FaultSite::Stem(a).stuck_at(true));
//! assert_eq!(Solver::new(miter.cnf().clone()).solve(), Outcome::Unsat);
//! # Ok::<(), dft_atpg::fault::NetlistError>(())
//! ```
//!
//! Provenance: original construction. The injection rules for a stem and
//! for a branch are the definitions of the fault universe in
//! [`crate::fault`], written as clauses.

use crate::fault::{Driver, FaultSite, GateKind, NetId, Netlist, PinId, StuckAtFault};
use crate::sim::{Pattern, Tri};

use super::{Cnf, Lit, Model, Var};

/// The variable that stands for the constant true; its negation is the
/// constant false. It is the first variable of every miter.
const TRUE: Var = Var(0);

/// A stuck-at fault as a CNF formula, with the way back from its models to
/// test patterns.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Miter {
    cnf: Cnf,
    /// One entry per combinational input, in the order of
    /// [`Netlist::combinational_inputs`]: its variable, or `None` when the
    /// input is outside the cone of the fault.
    inputs: Vec<Option<Var>>,
}

impl Miter {
    /// Encodes the miter of `fault` in `netlist`.
    ///
    /// The formula depends on nothing but the netlist and the fault, so
    /// the same fault of the same netlist always gives the same [`Cnf`].
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the netlist's fault
    /// universe.
    pub fn new(netlist: &Netlist, fault: StuckAtFault) -> Self {
        let in_range = match fault.site {
            FaultSite::Stem(net) => net.index() < netlist.num_nets(),
            FaultSite::Pin(pin) => pin.index() < netlist.num_pins(),
        };
        assert!(in_range, "site outside the fault universe");
        let mut encoder = Encoder::new(netlist, fault);
        encoder.run();
        let inputs = encoder.input_variables();
        Self {
            cnf: encoder.formula(),
            inputs,
        }
    }

    /// Returns the formula, which has a model exactly when `fault` has a
    /// test.
    pub fn cnf(&self) -> &Cnf {
        &self.cnf
    }

    /// Returns one entry per combinational input, in the order of
    /// [`Netlist::combinational_inputs`]: the variable of the input, or
    /// `None` for an input outside the cone of the fault, which the
    /// formula does not mention. Fixed to the bits of an input vector, the
    /// variables leave the rest of the formula satisfiable exactly when
    /// that vector detects the fault, whatever its other bits are.
    pub fn input_variables(&self) -> &[Option<Var>] {
        &self.inputs
    }

    /// Returns the test pattern `model` assigns to the combinational
    /// inputs, one value per input in the order of
    /// [`Netlist::combinational_inputs`]. Every value is 0 or 1: a model
    /// leaves nothing unknown, and an input outside the cone of the fault,
    /// which no test depends on, is 0.
    ///
    /// # Panics
    ///
    /// Panics if `model` does not cover the variable of every
    /// combinational input that has one.
    pub fn pattern(&self, model: &Model) -> Pattern {
        Pattern::new(
            self.inputs
                .iter()
                .map(|&input| match input {
                    None => Tri::Zero,
                    Some(var) => match model.value(var) {
                        Some(true) => Tri::One,
                        Some(false) => Tri::Zero,
                        None => panic!("the model does not cover {var:?}"),
                    },
                })
                .collect::<Vec<_>>(),
        )
    }
}

/// Writes the clauses of one miter and numbers its variables.
struct Encoder<'a> {
    netlist: &'a Netlist,
    fault: StuckAtFault,
    clauses: Vec<Vec<Lit>>,
    next_var: u32,
    /// Whether the fault can change each net: whether its value in the
    /// faulty copy can differ from its value in the good one.
    changed: Vec<bool>,
    /// Whether each net is in the cone: whether an observation pin the
    /// fault can reach depends on it.
    in_cone: Vec<bool>,
    /// The literal of every net of the cone in the good copy.
    good: Vec<Lit>,
    /// The literal of every net of the cone in the faulty copy.
    faulty: Vec<Lit>,
    /// The stuck value of the fault, as a fixed literal.
    stuck: Lit,
}

impl<'a> Encoder<'a> {
    fn new(netlist: &'a Netlist, fault: StuckAtFault) -> Self {
        let nets = netlist.num_nets();
        Self {
            netlist,
            fault,
            clauses: vec![vec![constant(true)]],
            next_var: TRUE.0 + 1,
            changed: vec![false; nets],
            in_cone: vec![false; nets],
            good: vec![constant(false); nets],
            faulty: vec![constant(false); nets],
            stuck: constant(fault.stuck_at),
        }
    }

    fn run(&mut self) {
        self.cone();
        self.literals();
        for &id in self.netlist.topological_order() {
            let gate = self.netlist.gate(id);
            if !self.in_cone[gate.output().index()] {
                continue;
            }
            let inputs: Vec<Lit> = gate
                .inputs()
                .iter()
                .map(|&net| self.good[net.index()])
                .collect();
            let output = self.good[gate.output().index()];
            self.relate(gate.kind(), output, &inputs);
        }
        for &id in self.netlist.topological_order() {
            let gate = self.netlist.gate(id);
            let output = gate.output();
            // A net the fault cannot change is the variable of the good
            // copy, whose relation is already written. The stem the fault
            // is on is fixed in the faulty copy, so the gate that drives it
            // has no relation there.
            if !self.in_cone[output.index()]
                || !self.changed[output.index()]
                || self.fault.site == FaultSite::Stem(output)
            {
                continue;
            }
            let inputs: Vec<Lit> = gate
                .input_pins()
                .zip(gate.inputs())
                .map(|(pin, &net)| self.read(pin, net))
                .collect();
            let output = self.faulty[output.index()];
            self.relate(gate.kind(), output, &inputs);
        }
        self.difference();
    }

    /// Marks the nets the fault can change, and then the cone: the nets an
    /// observation pin the fault can reach depends on.
    fn cone(&mut self) {
        let netlist = self.netlist;
        if let FaultSite::Stem(net) = self.fault.site {
            self.changed[net.index()] = true;
        }
        // Forwards: a gate passes on a change at any of its reads.
        for &id in netlist.topological_order() {
            let gate = netlist.gate(id);
            let reads_a_change = gate
                .input_pins()
                .zip(gate.inputs())
                .any(|(pin, &net)| self.differs_at(pin, net));
            if reads_a_change {
                self.changed[gate.output().index()] = true;
            }
        }
        // Backwards: what a reachable pin reads, and then every input of a
        // gate that drives a net of the cone.
        for &pin in netlist.combinational_outputs() {
            let net = netlist.pin(pin).net;
            if self.differs_at(pin, net) {
                self.in_cone[net.index()] = true;
            }
        }
        for &id in netlist.topological_order().iter().rev() {
            let gate = netlist.gate(id);
            if self.in_cone[gate.output().index()] {
                for &net in gate.inputs() {
                    self.in_cone[net.index()] = true;
                }
            }
        }
    }

    /// Returns whether the copies can read different values at `pin`,
    /// which reads `net`: the fault is on that pin, or it can change the
    /// net.
    fn differs_at(&self, pin: PinId, net: NetId) -> bool {
        self.fault.site == FaultSite::Pin(pin) || self.changed[net.index()]
    }

    /// Gives every net of the cone its literal in each copy. A net the
    /// fault cannot change is one literal for both. The stem the fault is
    /// on is a variable of its own in the faulty copy, fixed to the stuck
    /// value.
    fn literals(&mut self) {
        for net in self.netlist.nets() {
            if !self.in_cone[net.index()] {
                continue;
            }
            let good = self.constant_of(net).unwrap_or_else(|| self.fresh());
            self.good[net.index()] = good;
            let faulty = if self.fault.site == FaultSite::Stem(net) {
                let forced = self.fresh();
                self.add([if self.fault.stuck_at { forced } else { !forced }]);
                forced
            } else if self.changed[net.index()] {
                self.fresh()
            } else {
                good
            };
            self.faulty[net.index()] = faulty;
        }
    }

    /// Returns what the faulty copy reads at `pin`, which reads `net`: the
    /// stuck value when the fault is on that pin, and otherwise the net.
    fn read(&self, pin: PinId, net: NetId) -> Lit {
        if self.fault.site == FaultSite::Pin(pin) {
            self.stuck
        } else {
            self.faulty[net.index()]
        }
    }

    /// Returns the fixed literal of `net` when a constant gate drives it.
    fn constant_of(&self, net: NetId) -> Option<Lit> {
        match self.netlist.driver(net) {
            Driver::Gate(gate) => match self.netlist.gate(gate).kind() {
                GateKind::Tie0 => Some(constant(false)),
                GateKind::Tie1 => Some(constant(true)),
                _ => None,
            },
            _ => None,
        }
    }

    /// Adds the clauses that make `output` equivalent to the function of
    /// `kind` on `inputs`, in pin position order.
    fn relate(&mut self, kind: GateKind, output: Lit, inputs: &[Lit]) {
        match kind {
            GateKind::Tie0 | GateKind::Tie1 => {}
            GateKind::Buf => {
                self.add([!output, inputs[0]]);
                self.add([output, !inputs[0]]);
            }
            GateKind::Not => {
                self.add([!output, !inputs[0]]);
                self.add([output, inputs[0]]);
            }
            GateKind::And => self.conjunction(output, inputs),
            GateKind::Nand => self.conjunction(!output, inputs),
            GateKind::Or => self.disjunction(output, inputs),
            GateKind::Nor => self.disjunction(!output, inputs),
            GateKind::Xor => self.parity(output, inputs),
            GateKind::Xnor => self.parity(!output, inputs),
            GateKind::Mux => {
                // `output ↔ (select ? data1 : data0)`: the output is 1 only
                // when the selected data input is 1, and 0 only when it is
                // 0.
                let (data0, data1, select) = (inputs[0], inputs[1], inputs[2]);
                self.add([!output, select, data0]);
                self.add([!output, !select, data1]);
                self.add([output, select, !data0]);
                self.add([output, !select, !data1]);
            }
        }
    }

    /// `output ↔ every input`: an input at 0 forces the output to 0, and
    /// only an input at 0 can.
    fn conjunction(&mut self, output: Lit, inputs: &[Lit]) {
        for &input in inputs {
            self.add([!output, input]);
        }
        self.add(std::iter::once(output).chain(inputs.iter().map(|&input| !input)));
    }

    /// `output ↔ some input`: an input at 1 forces the output to 1, and
    /// only an input at 1 can.
    fn disjunction(&mut self, output: Lit, inputs: &[Lit]) {
        for &input in inputs {
            self.add([output, !input]);
        }
        self.add(std::iter::once(!output).chain(inputs.iter().copied()));
    }

    /// `output ↔ the parity of the inputs`, as a chain of two-input parity
    /// gates. Each link is fixed by its own relation, so the chain adds no
    /// assignments.
    fn parity(&mut self, output: Lit, inputs: &[Lit]) {
        let (first, rest) = inputs.split_first().expect("a parity gate has two inputs");
        let (last, middle) = rest.split_last().expect("a parity gate has two inputs");
        let mut sum = *first;
        for &input in middle {
            let link = self.fresh();
            self.differ(link, sum, input);
            sum = link;
        }
        self.differ(output, sum, *last);
    }

    /// `a ↔ (b XOR c)`, which is to say `a ↔ "b and c disagree"`.
    fn differ(&mut self, a: Lit, b: Lit, c: Lit) {
        self.add([!a, b, c]);
        self.add([!a, !b, !c]);
        self.add([a, !b, c]);
        self.add([a, b, !c]);
    }

    /// Asks for the copies to disagree at some observation pin the fault
    /// can reach.
    fn difference(&mut self) {
        let mut differ = Vec::new();
        for &pin in self.netlist.combinational_outputs() {
            let net = self.netlist.pin(pin).net;
            if !self.differs_at(pin, net) {
                continue;
            }
            let good = self.good[net.index()];
            let faulty = self.read(pin, net);
            // Two copies of one fixed literal can never disagree.
            if good != faulty {
                let at_pin = self.fresh();
                self.differ(at_pin, good, faulty);
                differ.push(at_pin);
            }
        }
        self.add(differ);
    }

    fn formula(self) -> Cnf {
        Cnf::from_clauses(self.next_var, self.clauses)
            .expect("every variable is numbered below the count")
    }

    fn input_variables(&self) -> Vec<Option<Var>> {
        self.netlist
            .combinational_inputs()
            .iter()
            .map(|&net| self.in_cone[net.index()].then(|| self.good[net.index()].var()))
            .collect()
    }

    fn fresh(&mut self) -> Lit {
        let lit = Lit::positive(Var(self.next_var));
        self.next_var += 1;
        lit
    }

    fn add(&mut self, clause: impl IntoIterator<Item = Lit>) {
        self.clauses.push(clause.into_iter().collect());
    }
}

/// Returns the fixed literal for `value`.
fn constant(value: bool) -> Lit {
    if value {
        Lit::positive(TRUE)
    } else {
        Lit::negative(TRUE)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fault::NetlistBuilder;
    use crate::sat::{Limits, Outcome, Solver};

    fn pos(index: u32) -> Lit {
        Lit::positive(Var(index))
    }

    fn neg(index: u32) -> Lit {
        Lit::negative(Var(index))
    }

    fn input(builder: &mut NetlistBuilder, name: &str) -> NetId {
        let net = builder.net(name);
        builder.add_primary_input(net);
        net
    }

    fn gate(builder: &mut NetlistBuilder, name: &str, kind: GateKind, inputs: &[NetId]) -> NetId {
        let net = builder.net(name);
        builder.add_gate(kind, net, inputs);
        net
    }

    fn build(builder: NetlistBuilder) -> Netlist {
        builder.build().expect("a valid netlist")
    }

    fn net(netlist: &Netlist, name: &str) -> NetId {
        netlist.net_id(name).expect("a named net")
    }

    /// `y = NOT a`, observed.
    fn inverter() -> Netlist {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let y = gate(&mut builder, "y", GateKind::Not, &[a]);
        builder.add_primary_output(y);
        build(builder)
    }

    /// `y = AND(a, b)`, observed.
    fn conjunction() -> Netlist {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let b = input(&mut builder, "b");
        let y = gate(&mut builder, "y", GateKind::And, &[a, b]);
        builder.add_primary_output(y);
        build(builder)
    }

    /// `y = BUF(a)`, observed, and beside it, when `beside` is set, an
    /// observed `z = NOT(a)` that no fault on `y` can change.
    fn buffer(beside: bool) -> Netlist {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let y = gate(&mut builder, "y", GateKind::Buf, &[a]);
        builder.add_primary_output(y);
        if beside {
            let z = gate(&mut builder, "z", GateKind::Not, &[a]);
            builder.add_primary_output(z);
        }
        build(builder)
    }

    #[test]
    fn an_inverter_miter_is_the_hand_worked_formula() {
        let netlist = inverter();
        let y = net(&netlist, "y");
        // y stuck at 1. Variable 0 is the constant, 1 is a, which both
        // copies read, 2 is y in the good copy and 3 the fixed y of the
        // faulty one, whose relation is left out, and 4 is the difference
        // at the output.
        let miter = Miter::new(&netlist, FaultSite::Stem(y).stuck_at(true));
        assert_eq!(miter.input_variables(), [Some(Var(1))]);
        let expected = Cnf::from_clauses(
            5,
            [
                vec![pos(0)],
                vec![pos(3)],
                vec![neg(1), neg(2)],
                vec![pos(1), pos(2)],
                vec![pos(2), pos(3), neg(4)],
                vec![neg(2), neg(3), neg(4)],
                vec![neg(2), pos(3), pos(4)],
                vec![pos(2), neg(3), pos(4)],
                vec![pos(4)],
            ],
        )
        .unwrap();
        assert_eq!(miter.cnf(), &expected);
        // y = NOT a must be 0 for the fault to show, and only a = 1 does it.
        let outcome = Solver::new(miter.cnf().clone()).solve();
        let Outcome::Sat(model) = outcome else {
            unreachable!("the fault has a test");
        };
        assert_eq!(miter.pattern(&model).values(), [Tri::One]);
    }

    #[test]
    fn the_inputs_share_a_variable_unless_their_own_stem_is_faulted() {
        let netlist = conjunction();
        let (a, y) = (net(&netlist, "a"), net(&netlist, "y"));
        // With the fault on y, a and b are variables 1 and 2 in both
        // copies, y is 3 in the good copy and 4, fixed, in the faulty one,
        // and the difference is 5.
        let miter = Miter::new(&netlist, FaultSite::Stem(y).stuck_at(false));
        assert_eq!(miter.input_variables(), [Some(Var(1)), Some(Var(2))]);
        assert_eq!(miter.cnf().num_vars(), 6);
        // A stem fault on an input gives the faulty copy a fixed variable
        // of its own for it, so b moves to 3.
        let miter = Miter::new(&netlist, FaultSite::Stem(a).stuck_at(true));
        assert_eq!(miter.input_variables(), [Some(Var(1)), Some(Var(3))]);
        assert_eq!(miter.cnf().num_vars(), 7);
        // A branch fault on a gate input fixes that one read and adds no
        // variable: y is still a variable of its own in each copy.
        let read = netlist.gate(netlist.gates().next().unwrap()).input_pin(0);
        let miter = Miter::new(&netlist, FaultSite::Pin(read).stuck_at(true));
        assert_eq!(miter.input_variables(), [Some(Var(1)), Some(Var(2))]);
        assert_eq!(miter.cnf().num_vars(), 6);
        // A branch fault on the observation pin changes no net at all, so
        // both copies read the one y: the constant, a, b, y and the
        // difference. The clauses are the constant, three for the one AND,
        // four for the difference and the demand.
        let output = netlist.primary_outputs()[0];
        let miter = Miter::new(&netlist, FaultSite::Pin(output).stuck_at(true));
        assert_eq!(miter.input_variables(), [Some(Var(1)), Some(Var(2))]);
        assert_eq!(miter.cnf().num_vars(), 5);
        assert_eq!(miter.cnf().num_clauses(), 9);
    }

    #[test]
    fn a_model_becomes_a_binary_pattern_in_input_order() {
        let netlist = conjunction();
        let y = net(&netlist, "y");
        // y stuck at 1: a = 0 and b = 1 make y = 0, which the fault turns
        // into 1.
        let miter = Miter::new(&netlist, FaultSite::Stem(y).stuck_at(true));
        let model = Model::from_values(vec![true, false, true, false, true, true]);
        assert_eq!(miter.pattern(&model).values(), [Tri::Zero, Tri::One]);
        let outcome = Solver::new(miter.cnf().clone()).solve();
        let Outcome::Sat(model) = outcome else {
            unreachable!("the fault has a test");
        };
        // Whatever model the solver finds, a and b are not both 1.
        assert_ne!(miter.pattern(&model).values(), [Tri::One, Tri::One]);
    }

    #[test]
    #[should_panic(expected = "does not cover")]
    fn a_model_that_leaves_an_input_unassigned_is_refused() {
        let netlist = conjunction();
        let y = net(&netlist, "y");
        let miter = Miter::new(&netlist, FaultSite::Stem(y).stuck_at(false));
        miter.pattern(&Model::from_values(vec![true]));
    }

    #[test]
    fn a_wide_parity_gate_is_a_chain_of_two_input_ones() {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let b = input(&mut builder, "b");
        let c = input(&mut builder, "c");
        let y = gate(&mut builder, "y", GateKind::Xor, &[a, b, c]);
        builder.add_primary_output(y);
        let netlist = build(builder);
        // With y stuck at 1 the variables are the constant, a, b and c in
        // both copies, y in the good copy, the fixed y of the faulty copy,
        // the one link of the good chain and the difference: 8. The clauses
        // are the constant, the fixed stem, eight for the chain, four for
        // the difference and the demand: 15.
        let miter = Miter::new(&netlist, FaultSite::Stem(y).stuck_at(true));
        assert_eq!(
            miter.input_variables(),
            [Some(Var(1)), Some(Var(2)), Some(Var(3))]
        );
        assert_eq!(miter.cnf().num_vars(), 8);
        assert_eq!(miter.cnf().num_clauses(), 15);
        // The parity of a, b and c must be 0 for the fault to show.
        let outcome = Solver::new(miter.cnf().clone()).solve();
        let Outcome::Sat(model) = outcome else {
            unreachable!("the fault has a test");
        };
        let ones = miter
            .pattern(&model)
            .values()
            .iter()
            .filter(|&&value| value == Tri::One)
            .count();
        assert_eq!(ones % 2, 0);
    }

    #[test]
    fn a_constant_net_is_a_fixed_literal() {
        let mut builder = NetlistBuilder::new();
        let one = builder.net("one");
        builder.add_gate(GateKind::Tie1, one, &[]);
        builder.add_primary_output(one);
        let netlist = build(builder);
        // The net has no variable: the good copy reads the constant, the
        // faulty copy its own fixed variable 1, and the difference is 2.
        // The clauses are the constant, the fixed stem, four for the
        // difference and the demand.
        let miter = Miter::new(&netlist, FaultSite::Stem(one).stuck_at(false));
        assert!(miter.input_variables().is_empty());
        assert_eq!(miter.cnf().num_vars(), 3);
        assert_eq!(miter.cnf().num_clauses(), 7);
        assert!(matches!(
            Solver::new(miter.cnf().clone()).solve(),
            Outcome::Sat(_)
        ));
    }

    #[test]
    fn a_fault_that_cannot_differ_leaves_an_empty_demand() {
        let mut builder = NetlistBuilder::new();
        let one = builder.net("one");
        builder.add_gate(GateKind::Tie1, one, &[]);
        builder.add_primary_output(one);
        let netlist = build(builder);
        // The observation pin stuck at 1 reads the constant in both copies,
        // so nothing can differ and the demand is the empty clause.
        let pin = netlist.primary_outputs()[0];
        let miter = Miter::new(&netlist, FaultSite::Pin(pin).stuck_at(true));
        assert_eq!(miter.cnf().clauses().last(), Some(&vec![]));
        assert_eq!(Solver::new(miter.cnf().clone()).solve(), Outcome::Unsat);
    }

    #[test]
    fn an_output_the_fault_cannot_reach_is_left_out() {
        let (alone, beside) = (buffer(false), buffer(true));
        let fault = |netlist: &Netlist| FaultSite::Stem(net(netlist, "y")).stuck_at(false);
        // y stuck at 0, with z = NOT a observed beside y. Variable 0 is the
        // constant, 1 is a, 2 is y in the good copy, 3 the fixed y of the
        // faulty one and 4 the difference at y. The fault cannot change z,
        // so z has no variable, its gate has no clauses and its pin is not
        // compared: the demand is the difference at y alone.
        let miter = Miter::new(&beside, fault(&beside));
        assert_eq!(miter.input_variables(), [Some(Var(1))]);
        let expected = Cnf::from_clauses(
            5,
            [
                vec![pos(0)],
                vec![neg(3)],
                vec![pos(1), neg(2)],
                vec![neg(1), pos(2)],
                vec![pos(2), pos(3), neg(4)],
                vec![neg(2), neg(3), neg(4)],
                vec![neg(2), pos(3), pos(4)],
                vec![pos(2), neg(3), pos(4)],
                vec![pos(4)],
            ],
        )
        .unwrap();
        assert_eq!(miter.cnf(), &expected);
        // It is the formula of the circuit that has no z.
        assert_eq!(miter.cnf(), Miter::new(&alone, fault(&alone)).cnf());
        // The demand is a unit clause, so the only test, a = 1, follows by
        // propagation: the solver needs no decision.
        let no_decisions = Limits {
            decisions: Some(0),
            ..Limits::none()
        };
        let mut solver = Solver::new(miter.cnf().clone()).limits(no_decisions);
        let Outcome::Sat(model) = solver.solve() else {
            unreachable!("the fault has a test that propagation finds");
        };
        assert_eq!(miter.pattern(&model).values(), [Tri::One]);
        // A fault on z leaves y out the same way.
        let on_z = Miter::new(&beside, FaultSite::Stem(net(&beside, "z")).stuck_at(true));
        assert_eq!((on_z.cnf().num_vars(), on_z.cnf().num_clauses()), (5, 9));
    }

    #[test]
    fn a_net_the_fault_cannot_change_is_one_variable_for_both_copies() {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let b = input(&mut builder, "b");
        let n = gate(&mut builder, "n", GateKind::Not, &[a]);
        let m = gate(&mut builder, "m", GateKind::Not, &[b]);
        let y = gate(&mut builder, "y", GateKind::And, &[n, m]);
        builder.add_primary_output(y);
        let netlist = build(builder);
        // n stuck at 1 changes n and y and cannot change m = NOT b, which y
        // needs in both copies. The variables are the constant, a, b, n,
        // the fixed n of the faulty copy, the one m, y in each copy and the
        // difference: 9. The clauses are the constant, the fixed stem, two
        // for each inverter of the good copy, three for each AND, four for
        // the difference and the demand: 17. The faulty copy has no
        // inverter of its own.
        let miter = Miter::new(&netlist, FaultSite::Stem(n).stuck_at(true));
        assert_eq!(miter.input_variables(), [Some(Var(1)), Some(Var(2))]);
        assert_eq!(miter.cnf().num_vars(), 9);
        assert_eq!(miter.cnf().num_clauses(), 17);
        // The fault shows only when n is 0 and m is 1: a = 1 and b = 0.
        let outcome = Solver::new(miter.cnf().clone()).solve();
        let Outcome::Sat(model) = outcome else {
            unreachable!("the fault has a test");
        };
        assert_eq!(miter.pattern(&model).values(), [Tri::One, Tri::Zero]);
    }

    #[test]
    fn an_input_outside_the_cone_has_no_variable_and_keeps_its_place() {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let b = input(&mut builder, "b");
        let c = input(&mut builder, "c");
        let y = gate(&mut builder, "y", GateKind::Buf, &[b]);
        let z = gate(&mut builder, "z", GateKind::And, &[a, c]);
        builder.add_primary_output(y);
        builder.add_primary_output(z);
        let netlist = build(builder);
        let no_decisions = Limits {
            decisions: Some(0),
            ..Limits::none()
        };
        // y = BUF b stuck at 0 shows with b = 1, whatever a and c are. The
        // formula mentions b alone, so the solver has nothing to decide,
        // and the pattern still holds one value for each of a, b and c, in
        // that order, with 0 for the two the formula does not mention.
        let miter = Miter::new(&netlist, FaultSite::Stem(y).stuck_at(false));
        assert_eq!(miter.input_variables(), [None, Some(Var(1)), None]);
        assert_eq!(miter.cnf().num_vars(), 5);
        let mut solver = Solver::new(miter.cnf().clone()).limits(no_decisions);
        let Outcome::Sat(model) = solver.solve() else {
            unreachable!("the fault has a test that propagation finds");
        };
        assert_eq!(
            miter.pattern(&model).values(),
            [Tri::Zero, Tri::One, Tri::Zero]
        );
        // z = AND(a, c) stuck at 0 shows with a = c = 1, whatever b is.
        let miter = Miter::new(&netlist, FaultSite::Stem(z).stuck_at(false));
        assert_eq!(miter.input_variables(), [Some(Var(1)), None, Some(Var(2))]);
        let mut solver = Solver::new(miter.cnf().clone()).limits(no_decisions);
        let Outcome::Sat(model) = solver.solve() else {
            unreachable!("the fault has a test that propagation finds");
        };
        assert_eq!(
            miter.pattern(&model).values(),
            [Tri::One, Tri::Zero, Tri::One]
        );
    }

    #[test]
    fn a_fault_that_reaches_no_observation_pin_has_an_empty_cone() {
        let mut builder = NetlistBuilder::new();
        let a = input(&mut builder, "a");
        let b = input(&mut builder, "b");
        let y = gate(&mut builder, "y", GateKind::Buf, &[a]);
        gate(&mut builder, "dead", GateKind::Not, &[b]);
        builder.add_primary_output(y);
        let netlist = build(builder);
        // Nothing observes `dead` or anything it drives, so a fault on its
        // input b reaches no pin: the formula is the constant and the empty
        // demand, over no input.
        let miter = Miter::new(&netlist, FaultSite::Stem(b).stuck_at(true));
        assert_eq!(miter.input_variables(), [None, None]);
        let expected = Cnf::from_clauses(1, [vec![pos(0)], vec![]]).unwrap();
        assert_eq!(miter.cnf(), &expected);
        assert_eq!(Solver::new(miter.cnf().clone()).solve(), Outcome::Unsat);
    }

    #[test]
    #[should_panic(expected = "site outside the fault universe")]
    fn a_stem_outside_the_netlist_is_refused() {
        Miter::new(&inverter(), FaultSite::Stem(NetId(2)).stuck_at(false));
    }
}
