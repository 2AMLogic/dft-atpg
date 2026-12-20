//! Conjunctive normal form: variables, literals, clauses and models.
//!
//! A clause is a disjunction of literals and a formula is a conjunction of
//! clauses, the form used for the satisfiability problem by Davis, Logemann
//! and Loveland, *A machine program for theorem-proving*, Communications of
//! the ACM 5(7), 1962. Written from scratch for this crate.

use std::fmt;

/// A Boolean variable, identified by a zero-based index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Var(pub u32);

/// A literal: a variable or its negation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Lit {
    /// The variable the literal is over.
    pub var: Var,
    /// Whether the variable is negated.
    pub negated: bool,
}

impl Lit {
    /// Returns the positive literal over `var`.
    pub const fn positive(var: Var) -> Self {
        Self {
            var,
            negated: false,
        }
    }

    /// Returns the negated literal over `var`.
    pub const fn negative(var: Var) -> Self {
        Self { var, negated: true }
    }

    /// Returns the variable this literal is over.
    pub const fn var(self) -> Var {
        self.var
    }

    /// Returns `true` if the literal is negated.
    pub const fn is_negated(self) -> bool {
        self.negated
    }

    /// Returns the per-literal table slot `2 * var + negated`.
    pub(crate) const fn index(self) -> usize {
        self.var.0 as usize * 2 + self.negated as usize
    }

    /// Returns `true` if a variable set to `value` makes this literal true.
    pub const fn is_satisfied_by(self, value: bool) -> bool {
        value != self.negated
    }
}

impl std::ops::Not for Lit {
    type Output = Lit;

    fn not(self) -> Lit {
        Lit {
            var: self.var,
            negated: !self.negated,
        }
    }
}

/// A total assignment: one truth value per variable.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Model {
    values: Vec<bool>,
}

impl Model {
    /// Builds a model from the truth value of every variable, in variable order.
    pub fn from_values(values: Vec<bool>) -> Self {
        Self { values }
    }

    /// Returns the number of variables in the model.
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// Returns `true` if the model has no variables.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// Returns the value assigned to `var`, or `None` if the model does not cover it.
    pub fn value(&self, var: Var) -> Option<bool> {
        self.values.get(var.0 as usize).copied()
    }

    /// Returns every value in variable order.
    pub fn values(&self) -> &[bool] {
        &self.values
    }

    /// Returns `true` if the model makes `lit` true.
    ///
    /// # Panics
    ///
    /// Panics if the model does not cover the literal's variable.
    pub fn satisfies(&self, lit: Lit) -> bool {
        lit.is_satisfied_by(self.values[lit.var.0 as usize])
    }
}

/// An invalid clause.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum CnfError {
    /// A clause mentions a variable at or beyond the declared variable count.
    VariableOutOfRange {
        /// The offending variable.
        var: Var,
        /// The declared number of variables.
        num_vars: u32,
    },
}

impl fmt::Display for CnfError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CnfError::VariableOutOfRange { var, num_vars } => write!(
                f,
                "variable {} is outside the declared range of {num_vars} variables",
                var.0
            ),
        }
    }
}

impl std::error::Error for CnfError {}

/// What became of a clause passed to [`Cnf::add_clause`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClauseStatus {
    /// The normalised clause is part of the formula.
    Added,
    /// The clause contains a variable and its negation, so it holds in every
    /// assignment and is not part of the formula.
    Tautology,
}

/// A CNF formula: a conjunction of clauses over a fixed set of variables.
///
/// Stored clauses are normalised: literals are sorted and deduplicated, and
/// tautologies are discarded. Repeated literals and contradictory unit
/// clauses are otherwise kept verbatim; an empty clause, once added, makes
/// the formula unsatisfiable.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Cnf {
    num_vars: u32,
    clauses: Vec<Vec<Lit>>,
}

impl Cnf {
    /// Creates an empty formula over `num_vars` variables.
    pub fn new(num_vars: u32) -> Self {
        Self {
            num_vars,
            clauses: Vec::new(),
        }
    }

    /// Creates a formula from `clauses`, failing on the first invalid clause.
    pub fn from_clauses<I, J>(num_vars: u32, clauses: I) -> Result<Self, CnfError>
    where
        I: IntoIterator<Item = J>,
        J: IntoIterator<Item = Lit>,
    {
        let mut cnf = Self::new(num_vars);
        for clause in clauses {
            cnf.add_clause(clause)?;
        }
        Ok(cnf)
    }

    /// Returns the number of variables every clause is over.
    pub fn num_vars(&self) -> u32 {
        self.num_vars
    }

    /// Returns the number of stored clauses.
    pub fn num_clauses(&self) -> usize {
        self.clauses.len()
    }

    /// Returns the stored clauses in insertion order.
    pub fn clauses(&self) -> &[Vec<Lit>] {
        &self.clauses
    }

    /// Adds one clause after normalisation.
    ///
    /// An empty clause is stored and makes the formula unsatisfiable. The
    /// formula is left untouched if the clause mentions a variable at or
    /// beyond [`Cnf::num_vars`].
    pub fn add_clause<I: IntoIterator<Item = Lit>>(
        &mut self,
        clause: I,
    ) -> Result<ClauseStatus, CnfError> {
        let mut lits: Vec<Lit> = clause.into_iter().collect();
        for lit in &lits {
            if lit.var.0 >= self.num_vars {
                return Err(CnfError::VariableOutOfRange {
                    var: lit.var,
                    num_vars: self.num_vars,
                });
            }
        }
        lits.sort_unstable();
        lits.dedup();
        if lits.windows(2).any(|pair| pair[0].var == pair[1].var) {
            return Ok(ClauseStatus::Tautology);
        }
        self.clauses.push(lits);
        Ok(ClauseStatus::Added)
    }

    /// Returns `true` if `model` covers every variable and satisfies every
    /// stored clause.
    pub fn is_satisfied_by(&self, model: &Model) -> bool {
        model.values.len() == self.num_vars as usize
            && self
                .clauses
                .iter()
                .all(|clause| clause.iter().any(|lit| model.satisfies(*lit)))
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

    #[test]
    fn repeated_literals_are_removed() {
        let mut cnf = Cnf::new(2);
        let status = cnf
            .add_clause([pos(0), neg(1), pos(0), neg(1), pos(0)])
            .unwrap();
        assert_eq!(status, ClauseStatus::Added);
        assert_eq!(cnf.clauses(), &[vec![pos(0), neg(1)]]);
    }

    #[test]
    fn tautologies_are_discarded() {
        let mut cnf = Cnf::new(3);
        let status = cnf.add_clause([pos(0), neg(0), pos(2), neg(1)]).unwrap();
        assert_eq!(status, ClauseStatus::Tautology);
        let status = cnf.add_clause([pos(1), neg(1)]).unwrap();
        assert_eq!(status, ClauseStatus::Tautology);
        assert_eq!(cnf.num_clauses(), 0);
    }

    #[test]
    fn variables_beyond_the_declared_count_are_rejected_without_storing_the_clause() {
        let mut cnf = Cnf::new(2);
        cnf.add_clause([pos(1)]).unwrap();
        let error = cnf.add_clause([pos(1), pos(2)]).unwrap_err();
        assert_eq!(
            error,
            CnfError::VariableOutOfRange {
                var: Var(2),
                num_vars: 2
            }
        );
        assert_eq!(
            error.to_string(),
            "variable 2 is outside the declared range of 2 variables"
        );
        assert_eq!(cnf.num_clauses(), 1);
        assert!(Cnf::from_clauses(2, [[neg(2)]]).is_err());
    }

    #[test]
    fn the_empty_clause_is_stored() {
        let mut cnf = Cnf::new(0);
        assert_eq!(cnf.add_clause([]).unwrap(), ClauseStatus::Added);
        assert_eq!(cnf.clauses(), &[vec![]]);
        assert!(!cnf.is_satisfied_by(&Model::from_values(vec![])));
    }

    #[test]
    fn satisfaction_needs_a_covering_model_that_satisfies_every_clause() {
        let cnf = Cnf::from_clauses(2, [vec![pos(0)], vec![neg(0), pos(1)]]).unwrap();
        assert!(cnf.is_satisfied_by(&Model::from_values(vec![true, true])));
        assert!(!cnf.is_satisfied_by(&Model::from_values(vec![true, false])));
        assert!(!cnf.is_satisfied_by(&Model::from_values(vec![false, true])));
        assert!(!cnf.is_satisfied_by(&Model::from_values(vec![true])));
    }

    #[test]
    fn contradictory_units_admit_no_model() {
        let cnf = Cnf::from_clauses(1, [[pos(0)], [neg(0)]]).unwrap();
        assert!(
            !Model::from_values(vec![false]).satisfies(pos(0))
                && !Model::from_values(vec![true]).satisfies(neg(0))
        );
        assert!(!cnf.is_satisfied_by(&Model::from_values(vec![false])));
        assert!(!cnf.is_satisfied_by(&Model::from_values(vec![true])));
    }

    #[test]
    fn literals_report_their_variable_polarity_and_satisfaction() {
        assert_eq!(neg(3).var(), Var(3));
        assert!(neg(3).is_negated());
        assert_eq!(!neg(3), pos(3));
        assert_eq!(neg(3).index(), 7);
        assert!(pos(3).is_satisfied_by(true) && !pos(3).is_satisfied_by(false));
        assert!(neg(3).is_satisfied_by(false) && !neg(3).is_satisfied_by(true));
        let model = Model::from_values(vec![true]);
        assert_eq!(model.value(Var(0)), Some(true));
        assert_eq!(model.value(Var(1)), None);
        assert_eq!(model.values(), &[true]);
        assert_eq!(model.len(), 1);
        assert!(!model.is_empty());
        assert!(model.satisfies(pos(0)));
    }
}
