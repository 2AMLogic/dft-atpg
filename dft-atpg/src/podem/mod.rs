//! Bounded PODEM test generation for single stuck-at faults.
//!
//! A [`Podem`] takes one [`StuckAtFault`] of a [`Netlist`] and searches for
//! values of the combinational inputs, which are the primary inputs and
//! the scan cell outputs, that make an observation pin, which is a primary
//! output or a scan cell data input, differ between the good circuit and
//! the circuit with the fault. The answer is an [`Outcome`]: a partial
//! input assignment the fault simulator confirms, or the reason the search
//! is unresolved.
//!
//! # Sources
//!
//! Written from scratch from the published algorithms:
//!
//! - PODEM, the search over input assignments with its objective,
//!   backtrace and X-path check: P. Goel, "An implicit enumeration
//!   algorithm to generate tests for combinational logic circuits", IEEE
//!   Transactions on Computers C-30(3), 1981.
//! - The values 0, 1, X, D and D̄ and the D-frontier: J. P. Roth,
//!   "Diagnosis of automata failures: a calculus and a method", IBM
//!   Journal of Research and Development 10(4), 1966.
//! - The SCOAP measures that order the choices: L. H. Goldstein,
//!   "Controllability/observability analysis of digital circuits", IEEE
//!   Transactions on Circuits and Systems CAS-26(9), 1979. [`Scoap`] has
//!   the rules.
//! - M. L. Bushnell and V. D. Agrawal, *Essentials of Electronic Testing
//!   for Digital, Memory and Mixed-Signal VLSI Circuits*, Kluwer, 2000,
//!   chapters 6 and 7, for the textbook statement of all three.
//!
//! # Values and the fault
//!
//! Every net holds one of five values. 0 and 1 are the same in both
//! circuits, D is 1 in the good circuit and 0 in the faulty one, D̄ is the
//! reverse, and X is anything not yet known in both. The gates are
//! evaluated by the simulator's three-valued kernel, once for each
//! circuit.
//!
//! The fault is injected at its site and nowhere else. A
//! [`Stem`](FaultSite::Stem) fault replaces the faulty half of the net's
//! value, so every pin of the net reads it. A [`Pin`](FaultSite::Pin)
//! fault replaces the faulty half of the one read made at that gate input
//! or observation pin, and the other pins of the same net read the net
//! unchanged.
//!
//! # The search
//!
//! Only combinational inputs are ever assigned. After each assignment its
//! consequences are implied forward through the gates, and the state is
//! then one of four:
//!
//! 1. **Detected.** An observation pin reads D or D̄.
//! 2. **Not activated.** The fault site is still X in the good circuit.
//!    The *objective* is the opposite of the stuck value on the site's
//!    net.
//! 3. **Activated.** The site reads D or D̄. The *D-frontier* is the gates
//!    with an X output and an input reading D or D̄. The gates of the
//!    frontier are taken from the most observable output and the first
//!    one with an *X-path*, a path from its output to an observation pin
//!    along nets that are all X, supplies the objective: a value on one of
//!    its X inputs.
//! 4. **Blocked.** The site holds the stuck value in the good circuit, or
//!    no gate of the D-frontier has an X-path. No extension of the
//!    assignment detects the fault.
//!
//! An objective is *backtraced* from its net to a combinational input
//! that is still X, through gates whose outputs are X, and that input is
//! assigned: a *decision*. A blocked state undoes the latest decision
//! whose other value is untried, restores every value implied since it
//! was made, and assigns the other value: a *backtrack*. Decisions that
//! have had both values are undone on the way.
//!
//! # How SCOAP guides the choices
//!
//! The measures order the candidates and nothing more. A wrong guess
//! costs a backtrack, never a test.
//!
//! - **Which D-frontier gate.** The one whose output net has the lowest
//!   observability, and among equals the lowest [`GateId`].
//! - **Which input of that gate, and to what.** Every X net the gate
//!   reads is tried at 0 and at 1. A value that puts D or D̄ on the output
//!   is preferred, and among those the one with the lowest controllability,
//!   since one is enough. Next come the values that leave the output X,
//!   and among those the highest controllability, since the others still
//!   have to follow and the hardest is the one to fail early on. A value
//!   that fixes the output to 0 or 1 comes last.
//! - **Which input a backtrace follows.** Where one input decides the
//!   output, as a 0 on an `AND` does, the X input with the lowest
//!   controllability for that value. Where every input is needed, as for
//!   a 1 on an `AND`, the X input with the highest. An `XOR` or `XNOR`
//!   follows the X input whose cheaper value costs most, and asks for the
//!   value that completes the parity when it is the last X input and for
//!   its cheaper value otherwise. A `MUX` with a known select follows the
//!   data input it selects. With an X select it follows the data input
//!   that is cheaper to bring to the value, counting the select value
//!   that picks it, and the select itself once that data input holds the
//!   value.
//!
//! Every tie goes to the lower input position of the gate, and between
//! the two values of one net to 0. Pin positions, [`GateId`]s and the
//! SCOAP measures depend only on the netlist, so the same fault of the
//! same netlist always yields the same [`Outcome`] and
//! [`Statistics`], whatever was generated before it.
//!
//! # The budget
//!
//! [`Limits`] bounds one call to [`generate`](Podem::generate), which is
//! one fault. Its units are the two events above:
//!
//! - `decisions` counts combinational inputs assigned from a backtrace.
//!   With `Some(n)` the search stops when it needs decision `n + 1`.
//! - `backtracks` counts decisions reversed to their other value. With
//!   `Some(n)` the search stops when it needs backtrack `n + 1`.
//!
//! A search stopped by either returns
//! [`Unresolved`](Outcome::Unresolved) with the limit that stopped it.
//! That says nothing about the fault. `None` is no limit.
//!
//! # What an outcome means
//!
//! [`Detected`](Outcome::Detected) carries a [`Pattern`] in the order of
//! [`Netlist::combinational_inputs`], with X on every input the search
//! never assigned. It is returned only after a fresh [`FaultSimulator`]
//! holding the target alone has simulated that pattern, X values intact,
//! and reported the fault definitely detected.
//!
//! [`Unresolved`](Outcome::Unresolved) is every other end, including
//! [`Exhausted`](Unresolved::Exhausted), where each decision was tried
//! both ways and no test was found. This module never reports a fault as
//! redundant. A fault it leaves unresolved goes to a method that can
//! prove untestability.
//!
//! ```
//! use dft_atpg::fault::{FaultSite, GateKind, NetlistBuilder};
//! use dft_atpg::podem::{Outcome, Podem};
//! use dft_atpg::sim::{FaultSimulator, Tri};
//!
//! let mut builder = NetlistBuilder::new();
//! let (a, b, y) = (builder.net("a"), builder.net("b"), builder.net("y"));
//! builder.add_primary_input(a);
//! builder.add_primary_input(b);
//! builder.add_gate(GateKind::And, y, &[a, b]);
//! builder.add_primary_output(y);
//! let netlist = builder.build()?;
//!
//! // y stuck at 1 shows when y is 0, and one 0 on the AND is enough.
//! let fault = FaultSite::Stem(y).stuck_at(true);
//! let mut podem = Podem::new(&netlist);
//! let Outcome::Detected(pattern) = podem.generate(fault) else {
//!     unreachable!("the fault is detectable");
//! };
//! assert_eq!(pattern.values(), [Tri::Zero, Tri::Unknown]);
//! assert_eq!(podem.statistics().decisions, 1);
//!
//! let mut simulator = FaultSimulator::with_faults(&netlist, [fault]);
//! simulator.simulate(&[pattern])?;
//! assert!(simulator.detected(fault));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

mod scoap;
#[cfg(test)]
mod tests;
mod value;

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::fmt;

use crate::fault::{
    Driver, FaultSite, Gate, GateId, GateKind, NetId, Netlist, PinId, Sink, StuckAtFault,
};
use crate::sim::{FaultSimulator, Logic, Pattern, Tri};
pub use scoap::Scoap;
use value::{evaluate_gate, Value};

/// The per-fault budget of a [`Podem`]: how much one call to
/// [`generate`](Podem::generate) may search before it returns
/// [`Outcome::Unresolved`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Limits {
    /// The most combinational inputs the search may assign from a
    /// backtrace.
    pub decisions: Option<u64>,
    /// The most decisions the search may reverse to their other value.
    pub backtracks: Option<u64>,
}

impl Limits {
    /// No limits: the search ends only with a test or with every decision
    /// tried both ways.
    pub const fn none() -> Self {
        Self {
            decisions: None,
            backtracks: None,
        }
    }
}

/// The result of one [`Podem::generate`] call.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// A partial input assignment, in the order of
    /// [`Netlist::combinational_inputs`], that the fault simulator
    /// confirms definitely detects the fault. The inputs the search never
    /// assigned are X.
    Detected(Pattern),
    /// No confirmed test was found. Nothing is claimed about whether the
    /// fault is testable.
    Unresolved(Unresolved),
}

/// Why a search ended without a confirmed test.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Unresolved {
    /// The search needed more decisions than [`Limits::decisions`] allows.
    DecisionLimit,
    /// The search needed more backtracks than [`Limits::backtracks`]
    /// allows.
    BacktrackLimit,
    /// Every decision was tried both ways and no test was found. This is
    /// the end of this search, not a redundancy proof.
    Exhausted,
    /// The search reached a test that the fault simulator did not confirm,
    /// so it is withheld.
    Unverified,
}

impl fmt::Display for Unresolved {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Unresolved::DecisionLimit => "decision limit reached",
            Unresolved::BacktrackLimit => "backtrack limit reached",
            Unresolved::Exhausted => "search exhausted without a test",
            Unresolved::Unverified => "test not confirmed by fault simulation",
        })
    }
}

/// Counters of one search, in the units of [`Limits`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Statistics {
    /// Combinational inputs assigned from a backtrace.
    pub decisions: u64,
    /// Decisions reversed to their other value.
    pub backtracks: u64,
}

/// A PODEM test generator for the stuck-at faults of one [`Netlist`].
pub struct Podem<'a> {
    netlist: &'a Netlist,
    scoap: Scoap,
    limits: Limits,
    statistics: Statistics,
}

impl<'a> Podem<'a> {
    /// Creates a generator for `netlist`, without limits.
    pub fn new(netlist: &'a Netlist) -> Self {
        Self {
            netlist,
            scoap: Scoap::new(netlist),
            limits: Limits::none(),
            statistics: Statistics::default(),
        }
    }

    /// Sets the budget of each later [`generate`](Podem::generate) call.
    pub fn limits(mut self, limits: Limits) -> Self {
        self.limits = limits;
        self
    }

    /// Returns the netlist tests are generated for.
    pub fn netlist(&self) -> &'a Netlist {
        self.netlist
    }

    /// Returns the SCOAP measures that order the search's choices.
    pub fn scoap(&self) -> &Scoap {
        &self.scoap
    }

    /// Returns the counters of the most recent
    /// [`generate`](Podem::generate) call, or zeros before the first.
    pub fn statistics(&self) -> Statistics {
        self.statistics
    }

    /// Searches for a test for `fault` within the [`Limits`].
    ///
    /// Each call starts from all inputs X and depends on nothing but the
    /// netlist, the fault and the limits.
    ///
    /// # Panics
    ///
    /// Panics if `fault` names a site outside the netlist's fault
    /// universe.
    pub fn generate(&mut self, fault: StuckAtFault) -> Outcome {
        let in_range = match fault.site {
            FaultSite::Stem(net) => net.index() < self.netlist.num_nets(),
            FaultSite::Pin(pin) => pin.index() < self.netlist.num_pins(),
        };
        assert!(in_range, "site outside the fault universe");
        let mut search = Search::new(self.netlist, &self.scoap, fault);
        let outcome = search.run(self.limits);
        self.statistics = search.statistics;
        outcome
    }
}

/// Returns `pattern` as a detection of `fault` if a fresh simulator that
/// holds `fault` alone definitely detects it with that pattern.
fn confirm(netlist: &Netlist, fault: StuckAtFault, pattern: Pattern) -> Outcome {
    let mut simulator = FaultSimulator::with_faults(netlist, [fault]);
    match simulator.simulate(std::slice::from_ref(&pattern)) {
        Ok(_) if simulator.detected(fault) => Outcome::Detected(pattern),
        _ => Outcome::Unresolved(Unresolved::Unverified),
    }
}

/// A netlist with one stuck-at fault injected: the rules that turn the
/// values of the nets into what a pin reads and what a driver writes.
#[derive(Clone, Copy)]
struct Circuit<'a> {
    netlist: &'a Netlist,
    fault: StuckAtFault,
}

impl Circuit<'_> {
    /// Returns `value` with its faulty half replaced by the stuck value.
    fn inject(self, value: Value) -> Value {
        let stuck = if self.fault.stuck_at {
            Tri::One
        } else {
            Tri::Zero
        };
        Value::pair(value.good(), stuck)
    }

    /// Returns what `pin` reads when its net holds `value`.
    fn read(self, pin: PinId, value: Value) -> Value {
        if self.fault.site == FaultSite::Pin(pin) {
            self.inject(value)
        } else {
            value
        }
    }

    /// Returns what `net` holds when its driver computes `value`.
    fn driven(self, net: NetId, value: Value) -> Value {
        if self.fault.site == FaultSite::Stem(net) {
            self.inject(value)
        } else {
            value
        }
    }

    /// Returns the value gate `id` drives onto its output from `values`,
    /// which holds one value per net. With `assumed`, every input that
    /// reads that net takes that value instead.
    fn evaluate(
        self,
        values: &[Value],
        id: GateId,
        assumed: Option<(NetId, bool)>,
        words: &mut Vec<Logic>,
    ) -> Value {
        let gate = self.netlist.gate(id);
        words.clear();
        words.extend(gate.input_pins().zip(gate.inputs()).map(|(pin, &net)| {
            let value = match assumed {
                Some((assumed, value)) if assumed == net => Value::known(value),
                _ => values[net.index()],
            };
            self.read(pin, value).word()
        }));
        self.driven(gate.output(), evaluate_gate(gate.kind(), words))
    }

    /// Returns the value of every net under `assignment`, which holds one
    /// value per combinational input: every gate evaluated once, in
    /// topological order.
    fn settle(self, assignment: &[Tri]) -> Vec<Value> {
        let netlist = self.netlist;
        let mut values = vec![Value::X; netlist.num_nets()];
        for (&net, &value) in netlist.combinational_inputs().iter().zip(assignment) {
            values[net.index()] = self.driven(net, Value::pair(value, value));
        }
        let mut words = Vec::new();
        for &id in netlist.topological_order() {
            let output = netlist.gate(id).output();
            values[output.index()] = self.evaluate(&values, id, None, &mut words);
        }
        values
    }
}

/// One assigned combinational input.
#[derive(Clone, Copy, Debug)]
struct Decision {
    /// The input's position in [`Netlist::combinational_inputs`].
    input: usize,
    value: bool,
    /// Whether this is the second value tried for the input.
    flipped: bool,
    /// The length of the trail before the assignment.
    mark: usize,
}

/// What the implied values say about the target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Status {
    /// An observation pin reads D or D̄.
    Detected,
    /// Setting this X net to this value is the next step towards a test.
    Objective(NetId, bool),
    /// No extension of the assignment detects the fault.
    Blocked,
}

/// The state of one search: the input assignment, the values it implies
/// and the decisions that led to it.
struct Search<'s> {
    circuit: Circuit<'s>,
    scoap: &'s Scoap,
    /// The net the fault site is, or the net its pin reads.
    site_net: NetId,
    /// The value of every net under `assignment`.
    values: Vec<Value>,
    /// The value of every combinational input.
    assignment: Vec<Tri>,
    /// The nets implication has taken from X to a value, oldest first.
    trail: Vec<NetId>,
    decisions: Vec<Decision>,
    /// The gates with a changed input, lowest output level first.
    queue: BinaryHeap<Reverse<(u32, GateId)>>,
    queued: Vec<bool>,
    words: Vec<Logic>,
    /// `marks[net] == epoch` when the current walk has visited `net`.
    marks: Vec<u64>,
    epoch: u64,
    stack: Vec<NetId>,
    frontier: Vec<GateId>,
    statistics: Statistics,
}

impl<'s> Search<'s> {
    /// Starts a search for `fault` with every input X. The constants and
    /// what they imply already hold their values.
    fn new(netlist: &'s Netlist, scoap: &'s Scoap, fault: StuckAtFault) -> Self {
        let circuit = Circuit { netlist, fault };
        let assignment = vec![Tri::Unknown; netlist.combinational_inputs().len()];
        Self {
            circuit,
            scoap,
            site_net: match fault.site {
                FaultSite::Stem(net) => net,
                FaultSite::Pin(pin) => netlist.pin(pin).net,
            },
            values: circuit.settle(&assignment),
            assignment,
            trail: Vec::new(),
            decisions: Vec::new(),
            queue: BinaryHeap::new(),
            queued: vec![false; netlist.num_gates()],
            words: Vec::new(),
            marks: vec![0; netlist.num_nets()],
            epoch: 0,
            stack: Vec::new(),
            frontier: Vec::new(),
            statistics: Statistics::default(),
        }
    }

    /// Runs the search to its end or to a limit.
    fn run(&mut self, limits: Limits) -> Outcome {
        let reached = |limit: Option<u64>, used: u64| limit.is_some_and(|limit| used >= limit);
        loop {
            #[cfg(test)]
            self.audit();
            match self.analyse() {
                Status::Detected => {
                    let pattern = Pattern::new(self.assignment.clone());
                    return confirm(self.circuit.netlist, self.circuit.fault, pattern);
                }
                Status::Objective(net, value) => {
                    if reached(limits.decisions, self.statistics.decisions) {
                        return Outcome::Unresolved(Unresolved::DecisionLimit);
                    }
                    self.statistics.decisions += 1;
                    let (input, value) = self.backtrace(net, value);
                    self.decide(input, value, false);
                }
                Status::Blocked => loop {
                    let Some(decision) = self.decisions.pop() else {
                        return Outcome::Unresolved(Unresolved::Exhausted);
                    };
                    self.undo(decision);
                    if !decision.flipped {
                        if reached(limits.backtracks, self.statistics.backtracks) {
                            return Outcome::Unresolved(Unresolved::BacktrackLimit);
                        }
                        self.statistics.backtracks += 1;
                        self.decide(decision.input, !decision.value, true);
                        break;
                    }
                },
            }
        }
    }

    /// Assigns `value` to the combinational input at `input` and implies
    /// its consequences.
    fn decide(&mut self, input: usize, value: bool, flipped: bool) {
        let net = self.circuit.netlist.combinational_inputs()[input];
        self.decisions.push(Decision {
            input,
            value,
            flipped,
            mark: self.trail.len(),
        });
        self.assignment[input] = if value { Tri::One } else { Tri::Zero };
        self.imply(net, self.circuit.driven(net, Value::known(value)));
        while let Some(Reverse((_, gate))) = self.queue.pop() {
            self.queued[gate.index()] = false;
            let value = self
                .circuit
                .evaluate(&self.values, gate, None, &mut self.words);
            self.imply(self.circuit.netlist.gate(gate).output(), value);
        }
    }

    /// Records that `net` now holds `value` and queues the gates that read
    /// it. More input values only ever take a net from X to a value, so
    /// the trail has no need of the old one.
    fn imply(&mut self, net: NetId, value: Value) {
        if self.values[net.index()] == value {
            return;
        }
        debug_assert_eq!(self.values[net.index()], Value::X, "a set value changed");
        let netlist = self.circuit.netlist;
        self.values[net.index()] = value;
        self.trail.push(net);
        for &pin in netlist.fanout(net) {
            if let Sink::GateInput { gate, .. } = netlist.pin(pin).sink {
                if !std::mem::replace(&mut self.queued[gate.index()], true) {
                    let level = netlist.net_level(netlist.gate(gate).output());
                    self.queue.push(Reverse((level, gate)));
                }
            }
        }
    }

    /// Takes back `decision`, the latest one, and everything implied since
    /// it was made.
    fn undo(&mut self, decision: Decision) {
        for net in self.trail.drain(decision.mark..) {
            self.values[net.index()] = Value::X;
        }
        self.assignment[decision.input] = Tri::Unknown;
    }

    /// Marks `net` as visited by the current walk and returns whether this
    /// is the first visit.
    fn mark(&mut self, net: NetId) -> bool {
        std::mem::replace(&mut self.marks[net.index()], self.epoch) != self.epoch
    }

    /// Classifies the implied values: detected, blocked, or the next
    /// objective.
    fn analyse(&mut self) -> Status {
        let netlist = self.circuit.netlist;
        let fault = self.circuit.fault;
        let site = self.values[self.site_net.index()];
        let site = match fault.site {
            FaultSite::Stem(_) => site,
            FaultSite::Pin(pin) => self.circuit.read(pin, site),
        };
        match site {
            Value::X => return Status::Objective(self.site_net, !fault.stuck_at),
            Value::Zero | Value::One => return Status::Blocked,
            Value::D | Value::Dbar => {}
        }

        // Follow the fault effect from the site through every net that
        // carries it. A gate it reaches and does not pass is the frontier.
        self.epoch += 1;
        self.frontier.clear();
        self.stack.clear();
        match fault.site {
            FaultSite::Stem(net) => self.stack.push(net),
            FaultSite::Pin(pin) => {
                if self.follow(pin) {
                    return Status::Detected;
                }
            }
        }
        while let Some(net) = self.stack.pop() {
            for &pin in netlist.fanout(net) {
                if self.follow(pin) {
                    return Status::Detected;
                }
            }
        }

        let scoap = self.scoap;
        let observability = |gate: GateId| {
            let output = netlist.gate(gate).output();
            scoap.observability(FaultSite::Stem(output))
        };
        self.frontier
            .sort_unstable_by_key(|&gate| (observability(gate), gate));
        self.frontier.dedup();
        // One set of marks serves every gate of the frontier: a net an
        // earlier walk left behind has no X-path.
        self.epoch += 1;
        for index in 0..self.frontier.len() {
            let gate = self.frontier[index];
            if self.x_path(netlist.gate(gate).output()) {
                let (net, value) = self.propagation_objective(gate);
                return Status::Objective(net, value);
            }
        }
        Status::Blocked
    }

    /// Takes one step from `pin`, which reads D or D̄. Returns `true` if
    /// it is an observation pin. Otherwise the gate it belongs to joins
    /// the frontier if its output is X, and its output joins the walk if
    /// that carries the fault effect too.
    fn follow(&mut self, pin: PinId) -> bool {
        let netlist = self.circuit.netlist;
        match netlist.pin(pin).sink {
            Sink::PrimaryOutput(_) | Sink::PseudoPrimaryOutput(_) => true,
            Sink::GateInput { gate, .. } => {
                let output = netlist.gate(gate).output();
                let value = self.values[output.index()];
                if value == Value::X {
                    self.frontier.push(gate);
                } else if value.is_error() && self.mark(output) {
                    self.stack.push(output);
                }
                false
            }
        }
    }

    /// Returns whether an observation pin is reachable from `start`
    /// through nets that are X and that no walk of this epoch has left
    /// behind.
    fn x_path(&mut self, start: NetId) -> bool {
        let netlist = self.circuit.netlist;
        self.stack.clear();
        if self.mark(start) {
            self.stack.push(start);
        }
        while let Some(net) = self.stack.pop() {
            for &pin in netlist.fanout(net) {
                match netlist.pin(pin).sink {
                    Sink::PrimaryOutput(_) | Sink::PseudoPrimaryOutput(_) => return true,
                    Sink::GateInput { gate, .. } => {
                        let output = netlist.gate(gate).output();
                        if self.values[output.index()] == Value::X && self.mark(output) {
                            self.stack.push(output);
                        }
                    }
                }
            }
        }
        false
    }

    /// Chooses the X net of D-frontier gate `id` to set next, and its
    /// value, by what each choice does to the gate's output.
    fn propagation_objective(&mut self, id: GateId) -> (NetId, bool) {
        let gate = self.circuit.netlist.gate(id);
        let mut best: Option<(u8, u64, NetId, bool)> = None;
        for (position, &net) in gate.inputs().iter().enumerate() {
            let tried = gate.inputs()[..position].contains(&net);
            if tried || self.values[net.index()] != Value::X {
                continue;
            }
            for value in [false, true] {
                let assumed = Some((net, value));
                let output = self
                    .circuit
                    .evaluate(&self.values, id, assumed, &mut self.words);
                let cost = self.scoap.controllability(net, value);
                // 0: the fault effect passes. 1: it still may. 2: it cannot.
                let rank = match output {
                    Value::D | Value::Dbar => 0,
                    Value::X => 1,
                    Value::Zero | Value::One => 2,
                };
                let better = best.is_none_or(|(best_rank, best_cost, ..)| {
                    rank < best_rank
                        || rank == best_rank
                            && if rank == 1 {
                                cost > best_cost
                            } else {
                                cost < best_cost
                            }
                });
                if better {
                    best = Some((rank, cost, net, value));
                }
            }
        }
        let (_, _, net, value) = best.expect("a gate with an X output reads an X net");
        (net, value)
    }

    /// Follows the objective of `value` on `net`, which is X, back to a
    /// combinational input that is X, and returns that input's position
    /// and the value to try on it.
    fn backtrace(&self, mut net: NetId, mut value: bool) -> (usize, bool) {
        let netlist = self.circuit.netlist;
        loop {
            match netlist.driver(net) {
                Driver::PrimaryInput(index) => return (index as usize, value),
                Driver::PseudoPrimaryInput(cell) => {
                    return (netlist.primary_inputs().len() + cell.index(), value);
                }
                Driver::Gate(gate) => (net, value) = self.backtrace_gate(netlist.gate(gate), value),
            }
        }
    }

    /// Chooses the X input of `gate` to follow towards `value` on its
    /// output, which is X, and the value wanted there.
    fn backtrace_gate(&self, gate: Gate<'_>, value: bool) -> (NetId, bool) {
        let scoap = self.scoap;
        let inputs = gate.inputs();
        let unknown = |net: NetId| self.values[net.index()] == Value::X;
        let good = |position: usize| {
            let value = self.values[inputs[position].index()];
            self.circuit.read(gate.input_pin(position), value).good()
        };
        // The first of the X inputs with the least `cost`.
        let least = |cost: &dyn Fn(NetId) -> u64| {
            let open = inputs.iter().copied().filter(|&net| unknown(net));
            open.min_by_key(|&net| cost(net))
                .expect("a gate with an X output reads an X net")
        };
        let cheaper = |net: NetId| {
            scoap
                .controllability(net, false)
                .min(scoap.controllability(net, true))
        };
        match gate.kind() {
            GateKind::Buf => (inputs[0], value),
            GateKind::Not => (inputs[0], !value),
            GateKind::And | GateKind::Nand | GateKind::Or | GateKind::Nor => {
                let controlling = matches!(gate.kind(), GateKind::Or | GateKind::Nor);
                let inverting = matches!(gate.kind(), GateKind::Nand | GateKind::Nor);
                // One controlling input fixes the output at this value.
                let one_decides = value == (controlling ^ inverting);
                let wanted = controlling == one_decides;
                let net = if one_decides {
                    least(&|net| scoap.controllability(net, wanted))
                } else {
                    least(&|net| u64::MAX - scoap.controllability(net, wanted))
                };
                (net, wanted)
            }
            GateKind::Xor | GateKind::Xnor => {
                // The parity the X inputs still have to supply.
                let mut parity = value ^ (gate.kind() == GateKind::Xnor);
                let mut open = 0;
                for position in 0..inputs.len() {
                    match good(position) {
                        Tri::One => parity ^= true,
                        Tri::Zero => {}
                        Tri::Unknown => open += 1,
                    }
                }
                let net = least(&|net| u64::MAX - cheaper(net));
                let wanted = if open == 1 {
                    parity
                } else {
                    scoap.controllability(net, true) < scoap.controllability(net, false)
                };
                (net, wanted)
            }
            GateKind::Mux => {
                let data = [inputs[GateKind::MUX_DATA0], inputs[GateKind::MUX_DATA1]];
                let select = inputs[GateKind::MUX_SELECT];
                let wanted = if value { Tri::One } else { Tri::Zero };
                let side = match good(GateKind::MUX_SELECT) {
                    Tri::Zero => 0,
                    Tri::One => 1,
                    Tri::Unknown => {
                        // What it costs to bring `value` through each data
                        // input, if that input can still hold it.
                        let through = |side: usize| {
                            let picked = scoap.controllability(select, side == 1);
                            match good(side) {
                                Tri::Unknown => Some(
                                    picked.saturating_add(scoap.controllability(data[side], value)),
                                ),
                                held if held == wanted => Some(picked),
                                _ => None,
                            }
                        };
                        let side = match (through(0), through(1)) {
                            (Some(zero), Some(one)) => usize::from(one < zero),
                            (None, Some(_)) => 1,
                            _ => 0,
                        };
                        if !unknown(data[side]) {
                            return (select, side == 1);
                        }
                        side
                    }
                };
                // With a known select and an X output, a data input is X.
                if unknown(data[side]) {
                    (data[side], value)
                } else {
                    (data[1 - side], value)
                }
            }
            GateKind::Tie0 | GateKind::Tie1 => unreachable!("a constant is never X"),
        }
    }

    /// Checks the incremental state against values settled from scratch.
    #[cfg(test)]
    fn audit(&self) {
        assert_eq!(
            self.values,
            self.circuit.settle(&self.assignment),
            "the implied values differ from a fresh evaluation of {:?}",
            self.assignment
        );
        let assigned = self.assignment.iter().filter(|value| value.is_known());
        assert_eq!(assigned.count(), self.decisions.len());
        assert!(self.queue.is_empty());
    }
}
