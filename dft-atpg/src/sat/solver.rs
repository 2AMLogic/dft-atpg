//! Conflict-driven clause learning (CDCL) satisfiability solver.
//!
//! Written from scratch from the published algorithms: unit propagation on
//! the two-literal watching scheme (Moskewicz, Madigan, Zhao, Zhang and
//! Malik, *Chaff: Engineering an efficient SAT solver*, DAC 2001); conflict
//! analysis with first-UIP learned clauses and non-chronological
//! backtracking (Marques-Silva and Sakallah, *GRASP: A search algorithm for
//! propositional satisfiability*, IEEE Transactions on Computers 48(5),
//! 1999); the VSIDS decision heuristic (Moskewicz et al. 2001) with phase
//! saving (Pipatsrisawat and Darwiche, SAT 2007); and Luby restarts (Luby,
//! Sinclair and Zuckerman, *Optimal speedup of Las Vegas algorithms*,
//! Information Processing Letters 47(4), 1993).

use std::fmt;

use super::cnf::{Cnf, Lit, Model, Var};

/// Configurable resource limits for each call to [`Solver::solve`]. The
/// search stops with [`Outcome::Unknown`] when a limit prevents further work.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Limits {
    /// Maximum number of conflicts analysed.
    pub conflicts: Option<u64>,
    /// Maximum number of decisions made.
    pub decisions: Option<u64>,
    /// Maximum number of trail literals processed by unit propagation.
    pub propagations: Option<u64>,
}

impl Limits {
    /// No limits: the search always reaches a `Sat` or `Unsat` verdict.
    pub const fn none() -> Self {
        Self {
            conflicts: None,
            decisions: None,
            propagations: None,
        }
    }
}

/// The resource limit that stopped a search.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResourceLimit {
    /// The conflict budget was exhausted.
    Conflicts,
    /// The decision budget was exhausted.
    Decisions,
    /// The propagation budget was exhausted.
    Propagations,
}

impl fmt::Display for ResourceLimit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            ResourceLimit::Conflicts => "conflicts",
            ResourceLimit::Decisions => "decisions",
            ResourceLimit::Propagations => "propagations",
        })
    }
}

/// The result of one [`Solver::solve`] call.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// The formula is satisfiable and the model satisfies every original
    /// clause.
    Sat(Model),
    /// The formula is unsatisfiable.
    Unsat,
    /// A resource limit was reached before a verdict. Nothing is claimed
    /// about satisfiability.
    Unknown(ResourceLimit),
}

/// Counters accumulated across searches.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Statistics {
    /// Conflicts analysed.
    pub conflicts: u64,
    /// Branching variables assigned.
    pub decisions: u64,
    /// Trail literals processed by unit propagation.
    pub propagations: u64,
    /// Clauses learned from conflicts.
    pub learned_clauses: u64,
    /// Conflicts whose learned clause jumped over at least one decision
    /// level.
    pub backjumps: u64,
    /// Restarts performed.
    pub restarts: u64,
}

/// Search heuristics.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Config {
    /// Variable activity decay per conflict. Values outside `(0, 1)` fall
    /// back to the default of `0.95`.
    pub var_decay: f64,
    /// Luby restart unit, in conflicts. `0` disables restarts.
    pub restart_conflicts: u64,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            var_decay: DEFAULT_VAR_DECAY,
            restart_conflicts: 100,
        }
    }
}

const DEFAULT_VAR_DECAY: f64 = 0.95;
const ACTIVITY_RESCALE_AT: f64 = 1e100;
const ACTIVITY_RESCALE_BY: f64 = 1e-100;

/// The `index`-th term (1-based) of the Luby sequence `1, 1, 2, 1, 1, 2, 4, ...`.
fn luby(index: u64) -> u64 {
    let mut index = index;
    loop {
        let mut k = 1;
        while (1u64 << k) - 1 < index {
            k += 1;
        }
        if (1u64 << k) - 1 == index {
            return 1u64 << (k - 1);
        }
        index -= (1u64 << (k - 1)) - 1;
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Lbool {
    Undef,
    True,
    False,
}

impl Lbool {
    fn flip(self) -> Self {
        match self {
            Lbool::True => Lbool::False,
            Lbool::False => Lbool::True,
            Lbool::Undef => Lbool::Undef,
        }
    }
}

/// Binary max-heap of variables keyed by VSIDS activity, with ties broken by
/// the lower variable index so the order is total.
#[derive(Debug)]
struct VarOrder {
    heap: Vec<Var>,
    pos: Vec<usize>,
    activity: Vec<f64>,
}

const MISSING: usize = usize::MAX;

impl VarOrder {
    fn new(num_vars: usize) -> Self {
        Self {
            heap: (0..num_vars as u32).map(Var).collect(),
            pos: (0..num_vars).collect(),
            activity: vec![0.0; num_vars],
        }
    }

    fn slot(&self, var: Var) -> usize {
        self.pos[var.0 as usize]
    }

    fn less(&self, a: Var, b: Var) -> bool {
        let (x, y) = (self.activity[a.0 as usize], self.activity[b.0 as usize]);
        x < y || (x == y && a.0 > b.0)
    }

    fn insert(&mut self, var: Var) {
        if self.slot(var) != MISSING {
            return;
        }
        self.pos[var.0 as usize] = self.heap.len();
        self.heap.push(var);
        self.sift_up(self.heap.len() - 1);
    }

    fn pop_max(&mut self) -> Option<Var> {
        let var = *self.heap.first()?;
        self.remove(var);
        Some(var)
    }

    fn remove(&mut self, var: Var) {
        let i = self.pos[var.0 as usize];
        if i == MISSING {
            return;
        }
        self.pos[var.0 as usize] = MISSING;
        let last = self
            .heap
            .pop()
            .expect("a positioned variable is in the heap");
        if i < self.heap.len() {
            self.heap[i] = last;
            self.pos[last.0 as usize] = i;
            if !self.sift_down(i) {
                self.sift_up(i);
            }
        }
    }

    fn bump(&mut self, var: Var, inc: f64) {
        self.activity[var.0 as usize] += inc;
        let i = self.pos[var.0 as usize];
        if i != MISSING {
            self.sift_up(i);
        }
    }

    fn rescale(&mut self) {
        for activity in &mut self.activity {
            *activity *= ACTIVITY_RESCALE_BY;
        }
    }

    fn sift_up(&mut self, mut i: usize) {
        while i > 0 {
            let parent = (i - 1) / 2;
            if !self.less(self.heap[parent], self.heap[i]) {
                return;
            }
            self.swap(i, parent);
            i = parent;
        }
    }

    fn sift_down(&mut self, mut i: usize) -> bool {
        let mut moved = false;
        loop {
            let (left, right) = (2 * i + 1, 2 * i + 2);
            if left >= self.heap.len() {
                return moved;
            }
            let child = if right < self.heap.len() && self.less(self.heap[left], self.heap[right]) {
                right
            } else {
                left
            };
            if !self.less(self.heap[i], self.heap[child]) {
                return moved;
            }
            self.swap(i, child);
            i = child;
            moved = true;
        }
    }

    fn swap(&mut self, i: usize, j: usize) {
        self.heap.swap(i, j);
        self.pos[self.heap[i].0 as usize] = i;
        self.pos[self.heap[j].0 as usize] = j;
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ClauseId(usize);

#[derive(Clone, Copy)]
struct Watcher {
    clause: ClauseId,
    blocker: Lit,
}

enum Propagate {
    Complete,
    Conflict(ClauseId),
    LimitReached,
}

/// A CDCL satisfiability solver for one CNF formula.
pub struct Solver {
    formula: Cnf,
    clauses: Vec<Vec<Lit>>,
    num_original: usize,
    units: Vec<Lit>,
    ok: bool,
    assigns: Vec<Lbool>,
    level: Vec<usize>,
    reason: Vec<Option<ClauseId>>,
    trail: Vec<Lit>,
    trail_lim: Vec<usize>,
    qhead: usize,
    watches: Vec<Vec<Watcher>>,
    order: VarOrder,
    saved_phase: Vec<bool>,
    seen: Vec<bool>,
    scratch: Vec<Lit>,
    var_inc: f64,
    decay: f64,
    limits: Limits,
    config: Config,
    conflicts_since_restart: u64,
    restart_index: u64,
    stats: Statistics,
    stats_at_search_start: Statistics,
    model: Option<Model>,
    #[cfg(test)]
    backjump_log: Vec<(usize, usize)>,
}

impl Solver {
    /// Creates a solver for `formula`, without limits and with the default
    /// [`Config`].
    pub fn new(formula: Cnf) -> Self {
        let num_vars = formula.num_vars() as usize;
        let mut clauses = Vec::with_capacity(formula.num_clauses());
        let mut units = Vec::new();
        let mut ok = true;
        for lits in formula.clauses() {
            match lits.as_slice() {
                [] => ok = false,
                [lit] => units.push(*lit),
                _ => {}
            }
            clauses.push(lits.clone());
        }
        let num_original = clauses.len();
        let mut solver = Self {
            ok,
            formula,
            clauses,
            num_original,
            units,
            assigns: vec![Lbool::Undef; num_vars],
            level: vec![0; num_vars],
            reason: vec![None; num_vars],
            trail: Vec::new(),
            trail_lim: Vec::new(),
            qhead: 0,
            watches: vec![Vec::new(); 2 * num_vars],
            order: VarOrder::new(num_vars),
            saved_phase: vec![false; num_vars],
            seen: vec![false; num_vars],
            scratch: Vec::new(),
            var_inc: 1.0,
            decay: DEFAULT_VAR_DECAY,
            limits: Limits::none(),
            config: Config::default(),
            conflicts_since_restart: 0,
            restart_index: 1,
            stats: Statistics::default(),
            stats_at_search_start: Statistics::default(),
            model: None,
            #[cfg(test)]
            backjump_log: Vec::new(),
        };
        for id in 0..num_original {
            if solver.clauses[id].len() >= 2 {
                solver.attach(ClauseId(id));
            }
        }
        solver
    }

    /// Sets the resource limits.
    pub fn limits(mut self, limits: Limits) -> Self {
        self.limits = limits;
        self
    }

    /// Sets the search heuristics.
    pub fn config(mut self, config: Config) -> Self {
        self.config = config;
        self
    }

    /// Searches for a model of the formula.
    ///
    /// Calling `solve` again starts a fresh search with a fresh resource
    /// budget and keeps the learned clauses. The [`Statistics`] counters
    /// accumulate across calls.
    pub fn solve(&mut self) -> Outcome {
        self.reset_search();
        self.decay = if 0.0 < self.config.var_decay && self.config.var_decay < 1.0 {
            self.config.var_decay
        } else {
            DEFAULT_VAR_DECAY
        };
        if !self.ok {
            return self.undetermined(Outcome::Unsat);
        }
        let units = self.units.clone();
        for lit in units {
            if !self.enqueue(lit, None) {
                return self.undetermined(Outcome::Unsat);
            }
        }
        loop {
            match self.propagate() {
                Propagate::Complete => {}
                Propagate::LimitReached => {
                    return self.undetermined(Outcome::Unknown(ResourceLimit::Propagations));
                }
                Propagate::Conflict(conflict) => {
                    if self.trail_lim.is_empty() {
                        return self.undetermined(Outcome::Unsat);
                    }
                    if self.reached(ResourceLimit::Conflicts) {
                        return self.undetermined(Outcome::Unknown(ResourceLimit::Conflicts));
                    }
                    self.stats.conflicts += 1;
                    self.conflicts_since_restart += 1;
                    self.learn_from(conflict);
                    continue;
                }
            }
            if !self.trail_lim.is_empty() && self.should_restart() {
                self.cancel_until(0);
                self.stats.restarts += 1;
                self.restart_index += 1;
                self.conflicts_since_restart = 0;
                continue;
            }
            let Some(var) = self.pick_branching_variable() else {
                let model = self.build_model();
                debug_assert!(self.formula.is_satisfied_by(&model));
                self.model = Some(model.clone());
                return Outcome::Sat(model);
            };
            if self.reached(ResourceLimit::Decisions) {
                return self.undetermined(Outcome::Unknown(ResourceLimit::Decisions));
            }
            self.trail_lim.push(self.trail.len());
            self.stats.decisions += 1;
            let lit = if self.saved_phase[var.0 as usize] {
                Lit::positive(var)
            } else {
                Lit::negative(var)
            };
            self.enqueue(lit, None);
        }
    }

    fn undetermined(&mut self, outcome: Outcome) -> Outcome {
        self.model = None;
        outcome
    }

    fn reset_search(&mut self) {
        self.cancel_until(0);
        self.unassign_from(0);
        self.trail_lim.clear();
        for var in (0..self.assigns.len() as u32).map(Var) {
            self.order.insert(var);
        }
        self.conflicts_since_restart = 0;
        self.restart_index = 1;
        self.model = None;
        self.stats_at_search_start = self.stats;
    }

    fn literal_value(&self, lit: Lit) -> Lbool {
        let value = self.assigns[lit.var().0 as usize];
        if lit.is_negated() {
            value.flip()
        } else {
            value
        }
    }

    /// Assigns `lit` at the current decision level; `false` if it contradicts
    /// an earlier assignment.
    fn enqueue(&mut self, lit: Lit, reason: Option<ClauseId>) -> bool {
        let slot = lit.var().0 as usize;
        match self.literal_value(lit) {
            Lbool::True => true,
            Lbool::False => false,
            Lbool::Undef => {
                self.assigns[slot] = if lit.is_negated() {
                    Lbool::False
                } else {
                    Lbool::True
                };
                self.level[slot] = self.trail_lim.len();
                self.reason[slot] = reason;
                self.trail.push(lit);
                true
            }
        }
    }

    fn attach(&mut self, id: ClauseId) {
        let (first, second) = (self.clauses[id.0][0], self.clauses[id.0][1]);
        self.watches[(!first).index()].push(Watcher {
            clause: id,
            blocker: second,
        });
        self.watches[(!second).index()].push(Watcher {
            clause: id,
            blocker: first,
        });
    }

    fn propagate(&mut self) -> Propagate {
        while self.qhead < self.trail.len() {
            if self.reached(ResourceLimit::Propagations) {
                return Propagate::LimitReached;
            }
            let true_lit = self.trail[self.qhead];
            self.qhead += 1;
            self.stats.propagations += 1;
            let false_lit = !true_lit;
            let mut watchers = std::mem::take(&mut self.watches[true_lit.index()]);
            let (mut i, mut j) = (0, 0);
            let mut conflict = None;
            while i < watchers.len() {
                let watcher = watchers[i];
                i += 1;
                let clause = watcher.clause;
                if self.literal_value(watcher.blocker) == Lbool::True {
                    watchers[j] = watcher;
                    j += 1;
                    continue;
                }
                if self.clauses[clause.0][0] == false_lit {
                    self.clauses[clause.0].swap(0, 1);
                }
                let first = self.clauses[clause.0][0];
                if self.literal_value(first) == Lbool::True {
                    watchers[j] = Watcher {
                        clause,
                        blocker: first,
                    };
                    j += 1;
                    continue;
                }
                let mut moved = false;
                for k in 2..self.clauses[clause.0].len() {
                    let candidate = self.clauses[clause.0][k];
                    if self.literal_value(candidate) != Lbool::False {
                        self.clauses[clause.0].swap(1, k);
                        let free = !self.clauses[clause.0][1];
                        self.watches[free.index()].push(Watcher {
                            clause,
                            blocker: first,
                        });
                        moved = true;
                        break;
                    }
                }
                if moved {
                    continue;
                }
                watchers[j] = Watcher {
                    clause,
                    blocker: first,
                };
                j += 1;
                if self.literal_value(first) == Lbool::False {
                    conflict = Some(clause);
                    break;
                }
                self.enqueue(first, Some(clause));
            }
            while i < watchers.len() {
                watchers[j] = watchers[i];
                i += 1;
                j += 1;
            }
            watchers.truncate(j);
            self.watches[true_lit.index()] = watchers;
            if let Some(clause) = conflict {
                self.qhead = self.trail.len();
                return Propagate::Conflict(clause);
            }
        }
        // A completed propagation pass must leave every clause satisfied or
        // with at least two unassigned literals, even after a backjump.
        #[cfg(test)]
        for (id, clause) in self.clauses.iter().enumerate() {
            assert!(
                clause
                    .iter()
                    .any(|&lit| self.literal_value(lit) == Lbool::True)
                    || clause
                        .iter()
                        .filter(|&&lit| self.literal_value(lit) == Lbool::Undef)
                        .take(2)
                        .count()
                        == 2,
                "propagation missed unit or conflicting clause {id} at level {}: {clause:?}",
                self.trail_lim.len()
            );
        }
        Propagate::Complete
    }

    /// Derives the first-UIP clause implied by the current conflict.
    fn analyze(&mut self, conflict: ClauseId) -> Vec<Lit> {
        let conflict_level = self.trail_lim.len();
        let mut learnt = Vec::new();
        let mut open = 0usize;
        let mut index = self.trail.len();
        let mut clause = conflict;
        let mut resolved: Option<Lit> = None;
        loop {
            self.scratch.clear();
            self.scratch.extend_from_slice(&self.clauses[clause.0]);
            for lit in std::mem::take(&mut self.scratch) {
                if Some(lit) == resolved {
                    continue;
                }
                let slot = lit.var().0 as usize;
                if !self.seen[slot] && self.level[slot] > 0 {
                    self.seen[slot] = true;
                    self.order.bump(lit.var(), self.var_inc);
                    if self.level[slot] == conflict_level {
                        open += 1;
                    } else {
                        learnt.push(lit);
                    }
                }
            }
            loop {
                index -= 1;
                if self.seen[self.trail[index].var().0 as usize] {
                    break;
                }
            }
            let lit = self.trail[index];
            resolved = Some(lit);
            self.seen[lit.var().0 as usize] = false;
            open -= 1;
            if open == 0 {
                break;
            }
            clause = self.reason[lit.var().0 as usize]
                .expect("a literal implied at the conflict level has an antecedent");
        }
        let uip = resolved.expect("a conflict above level zero has a UIP");
        for lit in &learnt {
            self.seen[lit.var().0 as usize] = false;
        }
        learnt.insert(0, !uip);
        learnt
    }

    fn learn(&mut self, lits: Vec<Lit>) -> Option<ClauseId> {
        let id = ClauseId(self.clauses.len());
        let unit = lits.len() == 1;
        self.clauses.push(lits);
        if unit {
            self.units.push(self.clauses[id.0][0]);
            None
        } else {
            self.attach(id);
            Some(id)
        }
    }

    fn learn_from(&mut self, conflict: ClauseId) {
        let conflict_level = self.trail_lim.len();
        let mut learnt = self.analyze(conflict);
        let backjump = learnt
            .iter()
            .enumerate()
            .skip(1)
            .map(|(index, lit)| (index, self.level[lit.var().0 as usize]))
            .max_by_key(|&(_, level)| level);
        let target = if let Some((index, level)) = backjump {
            // Keep a literal at the backjump level in the second watch
            // slot so that later backtracking preserves the watch invariant.
            learnt.swap(1, index);
            level
        } else {
            0
        };
        self.stats.learned_clauses += 1;
        if target + 2 <= conflict_level {
            self.stats.backjumps += 1;
        }
        #[cfg(test)]
        self.backjump_log.push((conflict_level, target));
        self.cancel_until(target);
        let asserting = learnt[0];
        let reason = self.learn(learnt);
        self.enqueue(asserting, reason);
        self.var_inc *= 1.0 / self.decay;
        if self.var_inc > ACTIVITY_RESCALE_AT {
            self.order.rescale();
            self.var_inc *= ACTIVITY_RESCALE_BY;
        }
    }

    fn unassign_from(&mut self, keep: usize) {
        for index in (keep..self.trail.len()).rev() {
            let var = self.trail[index].var();
            let slot = var.0 as usize;
            self.saved_phase[slot] = self.assigns[slot] == Lbool::True;
            self.assigns[slot] = Lbool::Undef;
            self.reason[slot] = None;
            self.order.insert(var);
        }
        self.trail.truncate(keep);
        self.qhead = keep;
    }

    fn cancel_until(&mut self, level: usize) {
        if self.trail_lim.len() > level {
            let keep = self.trail_lim[level];
            self.unassign_from(keep);
            self.trail_lim.truncate(level);
        }
    }

    fn pick_branching_variable(&mut self) -> Option<Var> {
        while let Some(var) = self.order.pop_max() {
            if self.assigns[var.0 as usize] == Lbool::Undef {
                return Some(var);
            }
        }
        None
    }

    fn should_restart(&self) -> bool {
        self.config.restart_conflicts > 0
            && self.conflicts_since_restart
                >= self.config.restart_conflicts * luby(self.restart_index)
    }

    fn reached(&self, resource: ResourceLimit) -> bool {
        let (used, limit) = match resource {
            ResourceLimit::Conflicts => (
                self.stats.conflicts - self.stats_at_search_start.conflicts,
                self.limits.conflicts,
            ),
            ResourceLimit::Decisions => (
                self.stats.decisions - self.stats_at_search_start.decisions,
                self.limits.decisions,
            ),
            ResourceLimit::Propagations => (
                self.stats.propagations - self.stats_at_search_start.propagations,
                self.limits.propagations,
            ),
        };
        limit.is_some_and(|limit| used >= limit)
    }

    fn build_model(&self) -> Model {
        Model::from_values(
            self.assigns
                .iter()
                .map(|value| *value == Lbool::True)
                .collect(),
        )
    }

    /// Returns the model of the last [`Outcome::Sat`], if any.
    pub fn model(&self) -> Option<&Model> {
        self.model.as_ref()
    }

    /// Returns the counters accumulated so far.
    pub fn statistics(&self) -> Statistics {
        self.stats
    }

    /// Returns the formula being solved.
    pub fn formula(&self) -> &Cnf {
        &self.formula
    }

    /// Returns the clauses learned so far, each implied by the formula.
    pub fn learnt_clauses(&self) -> impl Iterator<Item = &[Lit]> + '_ {
        self.clauses[self.num_original..].iter().map(Vec::as_slice)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pos(var: u32) -> Lit {
        Lit::positive(Var(var))
    }

    fn neg(var: u32) -> Lit {
        Lit::negative(Var(var))
    }

    fn model(values: &[bool]) -> Model {
        Model::from_values(values.to_vec())
    }

    fn all_assignments(num_vars: u32) -> impl Iterator<Item = Model> {
        (0..1usize << num_vars).map(move |mask| {
            Model::from_values(
                (0..num_vars as usize)
                    .map(|var| (mask >> var) & 1 == 1)
                    .collect(),
            )
        })
    }

    /// First-principles oracle: every satisfying assignment, by enumeration.
    fn satisfying_models(cnf: &Cnf) -> Vec<Model> {
        all_assignments(cnf.num_vars())
            .filter(|model| cnf.is_satisfied_by(model))
            .collect()
    }

    fn check_against_enumeration(cnf: &Cnf, outcome: &Outcome) {
        let expected = satisfying_models(cnf);
        match outcome {
            Outcome::Sat(model) => {
                assert!(cnf.is_satisfied_by(model));
                assert!(expected.contains(model));
            }
            Outcome::Unsat => assert!(expected.is_empty()),
            Outcome::Unknown(_) => panic!("no limits are configured"),
        }
    }

    fn and_gate(cnf: &mut Cnf, out: u32, inputs: &[u32]) {
        for &input in inputs {
            cnf.add_clause([neg(out), pos(input)]).unwrap();
        }
        let mut all_false = vec![pos(out)];
        all_false.extend(inputs.iter().map(|&input| neg(input)));
        cnf.add_clause(all_false).unwrap();
    }

    fn or_gate(cnf: &mut Cnf, out: u32, inputs: &[u32]) {
        for &input in inputs {
            cnf.add_clause([pos(out), neg(input)]).unwrap();
        }
        let mut all_false = vec![neg(out)];
        all_false.extend(inputs.iter().map(|&input| pos(input)));
        cnf.add_clause(all_false).unwrap();
    }

    fn not_gate(cnf: &mut Cnf, out: u32, input: u32) {
        cnf.add_clause([neg(out), neg(input)]).unwrap();
        cnf.add_clause([pos(out), pos(input)]).unwrap();
    }

    /// Constrains `x` and `y` to differ, the output cone of a miter.
    fn differ(cnf: &mut Cnf, x: u32, y: u32) {
        cnf.add_clause([pos(x), pos(y)]).unwrap();
        cnf.add_clause([neg(x), neg(y)]).unwrap();
    }

    /// Tseitin-encoded gate miters whose inputs reconverge, as in the
    /// redundant-fault proofs the ATPG engine needs.
    fn reconvergent_formulae() -> Vec<(&'static str, Cnf)> {
        let mut formulae = Vec::new();
        let mut add = |name, cnf| formulae.push((name, cnf));

        let mut cnf = Cnf::new(4);
        cnf.add_clause([pos(1)]).unwrap();
        and_gate(&mut cnf, 2, &[0, 0]);
        and_gate(&mut cnf, 3, &[1, 0]);
        differ(&mut cnf, 2, 3);
        add("a AND a against 1 AND a", cnf);

        let mut cnf = Cnf::new(4);
        cnf.add_clause([neg(1)]).unwrap();
        and_gate(&mut cnf, 2, &[0, 0]);
        and_gate(&mut cnf, 3, &[1, 0]);
        differ(&mut cnf, 2, 3);
        add("a AND a against 0 AND a", cnf);

        let mut cnf = Cnf::new(4);
        cnf.add_clause([neg(1)]).unwrap();
        or_gate(&mut cnf, 2, &[0, 0]);
        or_gate(&mut cnf, 3, &[1, 0]);
        differ(&mut cnf, 2, 3);
        add("a OR a against 0 OR a", cnf);

        let mut cnf = Cnf::new(4);
        cnf.add_clause([pos(1)]).unwrap();
        or_gate(&mut cnf, 2, &[0, 0]);
        or_gate(&mut cnf, 3, &[1, 0]);
        differ(&mut cnf, 2, 3);
        add("a OR a against 1 OR a", cnf);

        let mut cnf = Cnf::new(5);
        not_gate(&mut cnf, 1, 0);
        cnf.add_clause([pos(2)]).unwrap();
        or_gate(&mut cnf, 3, &[0, 1]);
        or_gate(&mut cnf, 4, &[2, 1]);
        differ(&mut cnf, 3, 4);
        add("a OR NOT a against 1 OR NOT a", cnf);

        for (second, name) in [(1, "a OR b"), (3, "a OR NOT b")] {
            let mut cnf = Cnf::new(9);
            not_gate(&mut cnf, 2, 0);
            not_gate(&mut cnf, 3, 1);
            and_gate(&mut cnf, 4, &[0, 1]);
            and_gate(&mut cnf, 5, &[0, 3]);
            and_gate(&mut cnf, 6, &[2, 1]);
            or_gate(&mut cnf, 7, &[4, 5, 6]);
            or_gate(&mut cnf, 8, &[0, second]);
            differ(&mut cnf, 7, 8);
            add(name, cnf);
        }
        formulae
    }

    fn authored_formulae() -> Vec<Cnf> {
        let mut formulae = vec![
            Cnf::new(2),
            Cnf::from_clauses(1, [[pos(0)], [neg(0)]]).unwrap(),
            Cnf::from_clauses(2, [vec![pos(0), pos(1)], vec![neg(0)], vec![neg(1)]]).unwrap(),
            Cnf::from_clauses(3, [[pos(0), pos(1)], [neg(0), pos(2)], [neg(1), neg(2)]]).unwrap(),
            Cnf::from_clauses(
                3,
                [
                    vec![pos(0), pos(1)],
                    vec![neg(0), pos(2)],
                    vec![neg(1), neg(2)],
                    vec![neg(2)],
                    vec![neg(0), neg(1)],
                ],
            )
            .unwrap(),
        ];
        let mut messy = Cnf::new(3);
        for clause in [
            [pos(0), neg(0), pos(1)],
            [pos(2), pos(2), neg(1)],
            [pos(0), pos(2), pos(2)],
            [neg(2), pos(1), pos(1)],
        ] {
            messy.add_clause(clause).unwrap();
        }
        formulae.push(messy);
        formulae.extend(reconvergent_formulae().into_iter().map(|(_, cnf)| cnf));
        formulae
    }

    /// The pigeonhole principle with `pigeons` pigeons in `holes` holes,
    /// unsatisfiable whenever `pigeons > holes`.
    fn pigeonhole(pigeons: u32, holes: u32) -> Cnf {
        let mut cnf = Cnf::new(pigeons * holes);
        let at = |pigeon: u32, hole: u32| pigeon * holes + hole;
        for pigeon in 0..pigeons {
            cnf.add_clause((0..holes).map(|hole| pos(at(pigeon, hole))))
                .unwrap();
        }
        for hole in 0..holes {
            for first in 0..pigeons {
                for second in first + 1..pigeons {
                    cnf.add_clause([neg(at(first, hole)), neg(at(second, hole))])
                        .unwrap();
                }
            }
        }
        cnf
    }

    /// Deterministic pseudo-random numbers for the test corpus.
    struct Lcg(u64);

    impl Lcg {
        fn next_u32(&mut self) -> u32 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (self.0 >> 33) as u32
        }
    }

    /// A deterministic corpus of two families over 1 to 9 variables: sparse
    /// clauses of mixed width (1 to 4 literals, some empty, tautological or
    /// with repeated literals) and dense 3-literal clauses near the
    /// satisfiable/unsatisfiable phase transition, which forces search.
    fn corpus() -> Vec<Cnf> {
        let mut rng = Lcg(0x5eed_1234);
        let mut corpus = Vec::new();
        for _ in 0..200 {
            let num_vars = 1 + rng.next_u32() % 9;
            let num_clauses = rng.next_u32() % (3 * num_vars + 3);
            let mut cnf = Cnf::new(num_vars);
            for _ in 0..num_clauses {
                let size = rng.next_u32() % 5;
                let clause: Vec<Lit> = (0..size)
                    .map(|_| {
                        let var = rng.next_u32() % num_vars;
                        if rng.next_u32() & 1 == 0 {
                            pos(var)
                        } else {
                            neg(var)
                        }
                    })
                    .collect();
                cnf.add_clause(clause).unwrap();
            }
            corpus.push(cnf);
        }
        for _ in 0..200 {
            let num_vars = 4 + rng.next_u32() % 6;
            let num_clauses = 4 * num_vars + rng.next_u32() % num_vars;
            let mut cnf = Cnf::new(num_vars);
            for _ in 0..num_clauses {
                let clause: Vec<Lit> = (0..3)
                    .map(|_| {
                        let var = rng.next_u32() % num_vars;
                        if rng.next_u32() & 1 == 0 {
                            pos(var)
                        } else {
                            neg(var)
                        }
                    })
                    .collect();
                cnf.add_clause(clause).unwrap();
            }
            corpus.push(cnf);
        }
        corpus
    }

    #[test]
    fn empty_formulae_are_satisfiable_by_a_deterministic_model() {
        let mut solver = Solver::new(Cnf::new(0));
        assert_eq!(solver.solve(), Outcome::Sat(Model::from_values(vec![])));
        let mut solver = Solver::new(Cnf::new(3));
        assert_eq!(solver.solve(), Outcome::Sat(model(&[false, false, false])));
        assert_eq!(solver.statistics().decisions, 3);
        assert_eq!(solver.model(), Some(&model(&[false, false, false])));
    }

    #[test]
    fn the_empty_clause_is_unsatisfiable_without_search() {
        let mut cnf = Cnf::new(1);
        cnf.add_clause([pos(0)]).unwrap();
        cnf.add_clause([]).unwrap();
        let mut solver = Solver::new(cnf);
        assert_eq!(solver.solve(), Outcome::Unsat);
        assert_eq!(solver.statistics(), Statistics::default());
        assert_eq!(solver.model(), None);
        assert_eq!(solver.learnt_clauses().count(), 0);
    }

    #[test]
    fn contradictory_units_are_unsatisfiable_without_learning() {
        let mut cnf = Cnf::new(2);
        cnf.add_clause([neg(0), pos(1)]).unwrap();
        cnf.add_clause([pos(0)]).unwrap();
        cnf.add_clause([neg(0)]).unwrap();
        let mut solver = Solver::new(cnf);
        assert_eq!(solver.solve(), Outcome::Unsat);
        assert_eq!(solver.statistics(), Statistics::default());
    }

    #[test]
    fn unit_propagation_assigns_every_implied_literal_without_decisions() {
        let mut cnf = Cnf::new(6);
        for (from, to) in [(0, 1), (1, 2), (2, 3), (3, 4)] {
            cnf.add_clause([neg(from), pos(to)]).unwrap();
        }
        cnf.add_clause([neg(4), neg(5)]).unwrap();
        cnf.add_clause([neg(0), neg(5)]).unwrap();
        cnf.add_clause([pos(0)]).unwrap();
        let mut solver = Solver::new(cnf);
        assert_eq!(
            solver.solve(),
            Outcome::Sat(model(&[true, true, true, true, true, false]))
        );
        let statistics = solver.statistics();
        assert_eq!((statistics.decisions, statistics.conflicts), (0, 0));
        assert_eq!(statistics.propagations, 6);
    }

    #[test]
    fn authored_formulae_agree_with_exhaustive_enumeration() {
        for cnf in authored_formulae() {
            let mut solver = Solver::new(cnf.clone());
            let outcome = solver.solve();
            check_against_enumeration(&cnf, &outcome);
        }
        for (name, cnf) in reconvergent_formulae() {
            let mut solver = Solver::new(cnf.clone());
            let outcome = solver.solve();
            check_against_enumeration(&cnf, &outcome);
            assert_eq!(
                outcome == Outcome::Unsat,
                satisfying_models(&cnf).is_empty(),
                "{name}"
            );
        }
    }

    #[test]
    fn corpus_agrees_with_exhaustive_enumeration() {
        let (mut satisfiable, mut unsatisfiable) = (0, 0);
        for cnf in corpus() {
            let mut solver = Solver::new(cnf.clone());
            let outcome = solver.solve();
            check_against_enumeration(&cnf, &outcome);
            match outcome {
                Outcome::Sat(_) => satisfiable += 1,
                Outcome::Unsat => unsatisfiable += 1,
                Outcome::Unknown(_) => unreachable!(),
            }
        }
        assert!(
            satisfiable > 100 && unsatisfiable > 20,
            "{satisfiable} / {unsatisfiable}"
        );
    }

    #[test]
    fn pigeonhole_formulae_are_unsatisfiable() {
        for (pigeons, holes) in [(2, 1), (3, 2), (4, 3), (5, 4)] {
            let cnf = pigeonhole(pigeons, holes);
            let mut solver = Solver::new(cnf.clone());
            let outcome = solver.solve();
            assert_eq!(outcome, Outcome::Unsat, "{pigeons} pigeons, {holes} holes");
            if pigeons <= 3 {
                check_against_enumeration(&cnf, &outcome);
            }
        }
        let mut solver = Solver::new(pigeonhole(3, 3));
        assert!(matches!(solver.solve(), Outcome::Sat(_)));
    }

    #[test]
    fn conflicts_produce_learned_clauses_and_non_chronological_backtracking() {
        let mut solver = Solver::new(pigeonhole(4, 3));
        assert_eq!(solver.solve(), Outcome::Unsat);
        let statistics = solver.statistics();
        assert!(statistics.conflicts > 0);
        assert_eq!(statistics.learned_clauses, statistics.conflicts);
        assert_eq!(
            solver.learnt_clauses().count() as u64,
            statistics.learned_clauses
        );
        assert!(statistics.backjumps > 0, "{statistics:?}");
        assert!(solver
            .backjump_log
            .iter()
            .all(|&(conflict_level, target)| target < conflict_level));
        assert!(solver
            .backjump_log
            .iter()
            .any(|&(conflict_level, target)| target + 2 <= conflict_level));

        let mut totals = Statistics::default();
        for cnf in corpus() {
            let mut solver = Solver::new(cnf);
            solver.solve();
            let statistics = solver.statistics();
            totals.conflicts += statistics.conflicts;
            totals.learned_clauses += statistics.learned_clauses;
            totals.backjumps += statistics.backjumps;
        }
        assert!(totals.conflicts > 100, "{totals:?}");
        assert!(
            totals.learned_clauses > 100 && totals.backjumps > 10,
            "{totals:?}"
        );
    }

    #[test]
    fn learned_clauses_are_implied_by_the_original_formula() {
        let mut exercised = 0;
        for cnf in corpus().into_iter().chain(authored_formulae()) {
            let mut solver = Solver::new(cnf.clone());
            let outcome = solver.solve();
            let learned: Vec<Vec<Lit>> = solver.learnt_clauses().map(<[Lit]>::to_vec).collect();
            if learned.is_empty() {
                continue;
            }
            let models = satisfying_models(&cnf);
            for clause in &learned {
                assert!(
                    models
                        .iter()
                        .all(|model| clause.iter().any(|&lit| model.satisfies(lit))),
                    "{clause:?} is not implied by the formula"
                );
            }
            check_against_enumeration(&cnf, &outcome);
            exercised += usize::from(!models.is_empty());
        }
        assert!(exercised > 0);
    }

    #[test]
    fn restarts_preserve_the_verdict() {
        let config = Config {
            restart_conflicts: 1,
            ..Config::default()
        };
        let mut solver = Solver::new(pigeonhole(4, 3)).config(config);
        assert_eq!(solver.solve(), Outcome::Unsat);
        assert!(solver.statistics().restarts > 0);

        let config = Config {
            restart_conflicts: 0,
            ..Config::default()
        };
        let mut solver = Solver::new(pigeonhole(4, 3)).config(config);
        assert_eq!(solver.solve(), Outcome::Unsat);
        assert_eq!(solver.statistics().restarts, 0);

        for cnf in corpus().into_iter().chain(authored_formulae()) {
            let mut solver = Solver::new(cnf.clone()).config(config);
            check_against_enumeration(&cnf, &solver.solve());
        }
    }

    #[test]
    fn repeated_solves_are_deterministic() {
        for cnf in corpus().into_iter().chain(authored_formulae()) {
            let mut first = Solver::new(cnf.clone());
            let outcome = first.solve();
            let statistics = first.statistics();
            for _ in 0..2 {
                let mut solver = Solver::new(cnf.clone());
                assert_eq!(solver.solve(), outcome);
                assert_eq!(solver.statistics(), statistics);
            }

            let mut reversed = Cnf::new(cnf.num_vars());
            for clause in cnf.clauses().iter().rev() {
                reversed.add_clause(clause.iter().rev().copied()).unwrap();
            }
            let mut solver = Solver::new(reversed);
            assert_eq!(solver.solve() == Outcome::Unsat, outcome == Outcome::Unsat);

            let mut reused = Solver::new(cnf.clone());
            for _ in 0..2 {
                match reused.solve() {
                    Outcome::Sat(model) => {
                        assert!(cnf.is_satisfied_by(&model));
                        assert_eq!(reused.model(), Some(&model));
                    }
                    other => assert_eq!(other, outcome),
                }
            }
        }
    }

    #[test]
    fn exhausted_limits_report_unknown_rather_than_a_verdict() {
        let limits = [
            Limits {
                conflicts: Some(0),
                ..Limits::none()
            },
            Limits {
                conflicts: Some(3),
                ..Limits::none()
            },
            Limits {
                decisions: Some(0),
                ..Limits::none()
            },
            Limits {
                decisions: Some(4),
                ..Limits::none()
            },
            Limits {
                propagations: Some(0),
                ..Limits::none()
            },
            Limits {
                propagations: Some(10),
                ..Limits::none()
            },
        ];
        let hard = pigeonhole(5, 4);
        for limits in limits {
            let mut solver = Solver::new(hard.clone()).limits(limits);
            let outcome = solver.solve();
            assert!(
                matches!(outcome, Outcome::Unknown(_)),
                "{limits:?} gave {outcome:?}"
            );
            assert_eq!(solver.model(), None);
        }
        assert_eq!(Solver::new(hard).solve(), Outcome::Unsat);

        let budgets = [
            Limits {
                conflicts: Some(0),
                ..Limits::none()
            },
            Limits {
                conflicts: Some(1),
                ..Limits::none()
            },
            Limits {
                decisions: Some(1),
                ..Limits::none()
            },
            Limits {
                propagations: Some(2),
                ..Limits::none()
            },
        ];
        let mut undetermined = 0;
        for cnf in corpus().into_iter().chain(authored_formulae()) {
            let satisfiable = !satisfying_models(&cnf).is_empty();
            for limits in budgets {
                let mut solver = Solver::new(cnf.clone()).limits(limits);
                match solver.solve() {
                    Outcome::Sat(model) => {
                        assert!(cnf.is_satisfied_by(&model));
                        assert!(satisfiable);
                    }
                    Outcome::Unsat => assert!(!satisfiable, "{limits:?}"),
                    Outcome::Unknown(_) => undetermined += 1,
                }
            }
        }
        assert!(undetermined > 0);
    }

    #[test]
    fn unknown_names_the_exhausted_resource() {
        let cnf = pigeonhole(5, 4);
        let mut solver = Solver::new(cnf.clone()).limits(Limits {
            conflicts: Some(4),
            ..Limits::none()
        });
        for calls in 1..=2 {
            assert_eq!(solver.solve(), Outcome::Unknown(ResourceLimit::Conflicts));
            assert_eq!(solver.statistics().conflicts, calls * 4);
        }
        assert_eq!(ResourceLimit::Conflicts.to_string(), "conflicts");

        let mut solver = Solver::new(cnf.clone()).limits(Limits {
            decisions: Some(1),
            ..Limits::none()
        });
        for calls in 1..=2 {
            assert_eq!(solver.solve(), Outcome::Unknown(ResourceLimit::Decisions));
            assert_eq!(solver.statistics().decisions, calls);
        }

        let mut solver = Solver::new(cnf).limits(Limits {
            propagations: Some(5),
            ..Limits::none()
        });
        for calls in 1..=2 {
            assert_eq!(
                solver.solve(),
                Outcome::Unknown(ResourceLimit::Propagations)
            );
            assert_eq!(solver.statistics().propagations, calls * 5);
        }
        assert_eq!(solver.model(), None);
    }

    #[test]
    fn repeated_solves_with_finite_limits_can_reach_sat() {
        let mut solver = Solver::new(Cnf::from_clauses(1, [[pos(0)]]).unwrap()).limits(Limits {
            propagations: Some(1),
            ..Limits::none()
        });
        for calls in 1..=2 {
            assert_eq!(solver.solve(), Outcome::Sat(model(&[true])));
            assert_eq!(solver.statistics().propagations, calls);
        }

        let mut solver = Solver::new(Cnf::new(1)).limits(Limits {
            decisions: Some(1),
            ..Limits::none()
        });
        for calls in 1..=2 {
            assert_eq!(solver.solve(), Outcome::Sat(model(&[false])));
            assert_eq!(solver.statistics().decisions, calls);
        }
    }

    #[test]
    fn limits_leave_results_reached_within_budget_untouched() {
        let nothing = Limits {
            conflicts: Some(0),
            decisions: Some(0),
            propagations: Some(0),
        };
        let mut solver =
            Solver::new(Cnf::from_clauses(1, [[pos(0)], [neg(0)]]).unwrap()).limits(nothing);
        assert_eq!(solver.solve(), Outcome::Unsat);

        let mut cnf = Cnf::new(2);
        cnf.add_clause([pos(0)]).unwrap();
        cnf.add_clause([neg(0), pos(1)]).unwrap();
        let mut solver = Solver::new(cnf).limits(Limits {
            conflicts: Some(0),
            decisions: Some(0),
            propagations: None,
        });
        assert_eq!(solver.solve(), Outcome::Sat(model(&[true, true])));

        let generous = Limits {
            conflicts: Some(1_000_000),
            decisions: Some(1_000_000),
            propagations: Some(1_000_000),
        };
        let mut solver = Solver::new(pigeonhole(5, 4)).limits(generous);
        assert_eq!(solver.solve(), Outcome::Unsat);
    }

    #[test]
    fn solver_exposes_its_formula_and_counts() {
        let cnf = Cnf::from_clauses(3, [[pos(0), pos(1)], [neg(2), pos(0)]]).unwrap();
        let mut solver = Solver::new(cnf.clone());
        assert_eq!(solver.formula(), &cnf);
        assert_eq!(solver.solve(), Outcome::Sat(model(&[false, true, false])));
        assert_eq!(solver.learnt_clauses().count(), 0);
    }

    #[test]
    fn var_order_heap_pops_the_most_active_variable() {
        let mut order = VarOrder::new(6);
        order.bump(Var(3), 2.0);
        order.bump(Var(1), 2.0);
        order.bump(Var(4), 1.0);
        assert_eq!(order.pop_max(), Some(Var(1)));
        assert_eq!(order.pop_max(), Some(Var(3)));
        assert_eq!(order.pop_max(), Some(Var(4)));
        assert_eq!(order.slot(Var(4)), MISSING);
        order.bump(Var(4), 5.0);
        order.insert(Var(4));
        order.insert(Var(4));
        order.remove(Var(4));
        order.remove(Var(4));
        order.insert(Var(4));
        for expected in [4, 0, 2, 5] {
            assert_eq!(order.pop_max(), Some(Var(expected)));
        }
        assert_eq!(order.pop_max(), None);

        let mut order = VarOrder::new(200);
        let mut state = 7u64;
        for step in 1..2000u64 {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let var = Var((state >> 33) as u32 % 200);
            if step % 4 == 0 {
                order.insert(var);
            } else {
                if step % 4 == 1 {
                    order.remove(var);
                }
                order.bump(var, ((state >> 40) % 7) as f64);
            }
        }
        let mut expected: Vec<Var> = (0..200u32)
            .map(Var)
            .filter(|var| order.slot(*var) != MISSING)
            .collect();
        expected.sort_by(|a, b| {
            if order.less(*b, *a) {
                std::cmp::Ordering::Less
            } else {
                std::cmp::Ordering::Greater
            }
        });
        let mut popped = Vec::new();
        while let Some(var) = order.pop_max() {
            assert_eq!(order.slot(var), MISSING);
            popped.push(var);
        }
        assert_eq!(popped, expected);
        assert!(expected
            .iter()
            .any(|var| order.activity[var.0 as usize] > 0.0));
        assert!(!expected.is_empty());
    }

    #[test]
    fn luby_sequence_matches_the_published_sequence() {
        let terms: Vec<u64> = (1..=15).map(luby).collect();
        assert_eq!(terms, [1, 1, 2, 1, 1, 2, 4, 1, 1, 2, 1, 1, 2, 4, 8]);
    }
}
