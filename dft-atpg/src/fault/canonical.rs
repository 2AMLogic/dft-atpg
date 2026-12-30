//! The form a cell function is expanded in.
//!
//! Three-valued simulation of a gate graph depends on how the graph is
//! built: `S & B | !S & A` gives X at `A = B = 1` with `S` unknown, though
//! both values of `S` give 1. So a cell is not expanded from the text of
//! its `function` but from its truth table, which gives two spellings of
//! one function the same gates, and gates that give 0 or 1 exactly when
//! every completion of the unknown inputs does.
//!
//! The form is the first of these that the function has: a constant; one
//! product of literals; an inverted product or a sum of literals; the
//! parity of its inputs or its inverse; and otherwise the sum of all its
//! prime implicants (the Blake canonical form). Each is exact in
//! three-valued logic: the first four read each input once, and in the
//! last, a subcube on which the function is constantly 1 lies in a prime
//! implicant, and on a subcube where it is constantly 0 every implicant
//! has a literal that is false. Written from first principles for this
//! crate.

use super::liberty::Expr;

/// The most inputs one cell function may name. The work and the number of
/// prime implicants grow as three to this power.
pub(super) const MAX_FUNCTION_INPUTS: usize = 12;

/// Returns the canonical form of `function`, whose names are all among
/// `inputs`, or `None` when it names more than [`MAX_FUNCTION_INPUTS`].
pub(super) fn canonical(function: &Expr, inputs: &[&str]) -> Option<Expr> {
    let mut names: Vec<&str> = inputs
        .iter()
        .copied()
        .filter(|name| mentions(function, name))
        .collect();
    if names.len() > MAX_FUNCTION_INPUTS {
        return None;
    }
    let mut truth: Vec<bool> = (0..1usize << names.len())
        .map(|code| {
            function.eval(&|name| {
                names
                    .iter()
                    .position(|&input| input == name)
                    .map(|bit| code >> bit & 1 == 1)
            })
        })
        .collect();

    // Drop the names the value does not depend on.
    let mut bit = 0;
    while bit < names.len() {
        if (0..truth.len()).all(|code| truth[code] == truth[code ^ 1 << bit]) {
            truth = (0..truth.len())
                .filter(|code| code >> bit & 1 == 0)
                .map(|code| truth[code])
                .collect();
            names.remove(bit);
        } else {
            bit += 1;
        }
    }
    if names.is_empty() {
        return Some(Expr::Const(truth[0]));
    }

    let literal = |bit: usize, positive: bool| {
        let variable = Expr::Var(names[bit].to_owned());
        if positive {
            variable
        } else {
            Expr::Not(Box::new(variable))
        }
    };
    let product = |cube: &[(usize, bool)]| match cube {
        &[(bit, positive)] => literal(bit, positive),
        _ => Expr::And(cube.iter().map(|&(b, p)| literal(b, p)).collect()),
    };

    let on = prime_implicants(&truth, names.len());
    if let [cube] = on.as_slice() {
        return Some(product(cube));
    }
    let inverted: Vec<bool> = truth.iter().map(|&value| !value).collect();
    let off = prime_implicants(&inverted, names.len());
    if let [cube] = off.as_slice() {
        return Some(if cube.iter().all(|&(_, positive)| positive) {
            Expr::Not(Box::new(product(cube)))
        } else {
            Expr::Or(cube.iter().map(|&(b, p)| literal(b, !p)).collect())
        });
    }
    let odd = |code: usize| code.count_ones() % 2 == 1;
    let inverse = truth[0];
    if (0..truth.len()).all(|code| truth[code] == (odd(code) != inverse)) {
        let parity = Expr::Xor((0..names.len()).map(|b| literal(b, true)).collect());
        return Some(if inverse {
            Expr::Not(Box::new(parity))
        } else {
            parity
        });
    }
    Some(Expr::Or(on.iter().map(|cube| product(cube)).collect()))
}

/// Whether `function` names `name`.
fn mentions(function: &Expr, name: &str) -> bool {
    match function {
        Expr::Const(_) => false,
        Expr::Var(variable) => variable == name,
        Expr::Not(inner) => mentions(inner, name),
        Expr::And(terms) | Expr::Or(terms) | Expr::Xor(terms) => {
            terms.iter().any(|term| mentions(term, name))
        }
    }
}

/// Every prime implicant of the function `truth` tabulates over `width`
/// inputs, as `(input, value)` literals, in a fixed order.
fn prime_implicants(truth: &[bool], width: usize) -> Vec<Vec<(usize, bool)>> {
    // A cube is a base-3 number: digit 0 or 1 fixes an input, 2 frees it.
    let weight: Vec<usize> = (0..width).map(|bit| 3usize.pow(bit as u32)).collect();
    let digit = |cube: usize, bit: usize| cube / weight[bit] % 3;
    let count = 3usize.pow(width as u32);
    let mut implicant = vec![false; count];
    for cube in 0..count {
        implicant[cube] = match (0..width).find(|&bit| digit(cube, bit) == 2) {
            Some(bit) => implicant[cube - weight[bit]] && implicant[cube - 2 * weight[bit]],
            None => truth[(0..width).map(|bit| digit(cube, bit) << bit).sum::<usize>()],
        };
    }
    (0..count)
        .filter(|&cube| {
            implicant[cube]
                && (0..width).all(|bit| {
                    let value = digit(cube, bit);
                    value == 2 || !implicant[cube + (2 - value) * weight[bit]]
                })
        })
        .map(|cube| {
            (0..width)
                .filter(|&bit| digit(cube, bit) != 2)
                .map(|bit| (bit, digit(cube, bit) == 1))
                .collect()
        })
        .collect()
}
