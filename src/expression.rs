//! Arithmetic on variables: what the value of a dimension can be instead of
//! a number.
//!
//! An [`Expr`] is made with the operators of Rust from numbers and the
//! variables of a sketch ([`crate::Sketch::add_variable`]), and given to a
//! dimension with [`crate::Sketch::set_constraint_expression`]:
//!
//! ```
//! use gcs::Expr;
//!
//! let (width, count) = (3, 4); // two variables, by their entity ids
//! let pitch = (Expr::var(width) - 2.0) / (Expr::var(count) - 1.0);
//! assert_eq!(pitch.value(&|v| if v == width { 14.0 } else { 5.0 }), 3.0);
//! ```
//!
//! It is plain data: a host writes its own formulas in whatever notation it
//! likes, with names and units, and builds this from them. Where one has no
//! value (a division by zero, the root of a negative number) it is not a
//! number, and neither is the residual of the dimension it is given to: the
//! solve fails there, like any other that cannot be met, and the geometry is
//! left as it was.

use crate::portable::Portable;
use std::ops;

use crate::entity::EntityId;

/// A function of one number. Angles are in radians.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Function {
    /// `−x`.
    Negate,
    /// `x` to a whole power.
    Power(i32),
    /// The square root.
    Sqrt,
    /// The sine.
    Sin,
    /// The cosine.
    Cos,
    /// The tangent.
    Tan,
    /// The arcsine.
    Asin,
    /// The arccosine.
    Acos,
    /// The arctangent.
    Atan,
}

impl Function {
    /// Its value at `x`, and its derivative there.
    fn at(self, x: f64) -> (f64, f64) {
        match self {
            Function::Negate => (-x, -1.0),
            Function::Power(0) => (1.0, 0.0),
            Function::Power(n) => (x.powi(n), f64::from(n) * x.powi(n - 1)),
            Function::Sqrt => (x.sqrt(), 0.5 / x.sqrt()),
            Function::Sin => (x.sine(), x.cosine()),
            Function::Cos => (x.cosine(), -x.sine()),
            Function::Tan => (x.tangent(), 1.0 + x.tangent() * x.tangent()),
            Function::Asin => (x.arc_sine(), 1.0 / (1.0 - x * x).sqrt()),
            Function::Acos => (x.arc_cosine(), -1.0 / (1.0 - x * x).sqrt()),
            Function::Atan => (x.arc_tangent(), 1.0 / (1.0 + x * x)),
        }
    }
}

/// An operation on two numbers.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Operator {
    /// `a + b`.
    Add,
    /// `a − b`.
    Subtract,
    /// `a × b`.
    Multiply,
    /// `a / b`.
    Divide,
}

impl Operator {
    /// Its value at `a` and `b`, and its derivatives over either.
    fn at(self, a: f64, b: f64) -> (f64, f64, f64) {
        match self {
            Operator::Add => (a + b, 1.0, 1.0),
            Operator::Subtract => (a - b, 1.0, -1.0),
            Operator::Multiply => (a * b, b, a),
            Operator::Divide => (a / b, 1.0 / b, -a / (b * b)),
        }
    }
}

/// A number worked out from variables (see the [module docs](self)).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub enum Expr {
    /// A number as it is.
    Number(f64),
    /// The value of a variable, by its entity id.
    Variable(EntityId),
    /// A function of an expression.
    Apply(Function, Box<Expr>),
    /// An operation on two expressions, the first on the left.
    Combine(Operator, Box<Expr>, Box<Expr>),
}

impl Expr {
    /// The value of the variable `id`.
    pub fn var(id: EntityId) -> Self {
        Expr::Variable(id)
    }

    /// `function` of it.
    pub fn apply(self, function: Function) -> Self {
        Expr::Apply(function, Box::new(self))
    }

    /// It to the power `n`.
    pub fn powi(self, n: i32) -> Self {
        self.apply(Function::Power(n))
    }

    /// Its square root.
    pub fn sqrt(self) -> Self {
        self.apply(Function::Sqrt)
    }

    /// Its sine.
    pub fn sin(self) -> Self {
        self.apply(Function::Sin)
    }

    /// Its cosine.
    pub fn cos(self) -> Self {
        self.apply(Function::Cos)
    }

    /// Its tangent.
    pub fn tan(self) -> Self {
        self.apply(Function::Tan)
    }

    /// Its arcsine.
    pub fn asin(self) -> Self {
        self.apply(Function::Asin)
    }

    /// Its arccosine.
    pub fn acos(self) -> Self {
        self.apply(Function::Acos)
    }

    /// Its arctangent.
    pub fn atan(self) -> Self {
        self.apply(Function::Atan)
    }

    /// What it comes to where each variable has the value `of` gives it.
    pub fn value(&self, of: &dyn Fn(EntityId) -> f64) -> f64 {
        match self {
            Expr::Number(v) => *v,
            Expr::Variable(id) => of(*id),
            Expr::Apply(f, x) => f.at(x.value(of)).0,
            Expr::Combine(op, a, b) => op.at(a.value(of), b.value(of)).0,
        }
    }

    /// `by` times its derivative over each variable, as often as that is in
    /// it, in the same order at every value.
    pub(crate) fn gradient(
        &self,
        of: &dyn Fn(EntityId) -> f64,
        by: f64,
        out: &mut dyn FnMut(EntityId, f64),
    ) {
        match self {
            Expr::Number(_) => {}
            Expr::Variable(id) => out(*id, by),
            Expr::Apply(f, x) => x.gradient(of, by * f.at(x.value(of)).1, out),
            Expr::Combine(op, a, b) => {
                let (_, by_a, by_b) = op.at(a.value(of), b.value(of));
                a.gradient(of, by * by_a, out);
                b.gradient(of, by * by_b, out);
            }
        }
    }

    /// The variables in it, as often as they are.
    pub fn variables(&self) -> Vec<EntityId> {
        let mut out = Vec::new();
        self.gradient(&|_| 0.0, 0.0, &mut |id, _| out.push(id));
        out
    }

    /// It with every variable `f` of that (see [`crate::Sketch::compact`]).
    pub(crate) fn renumber(&mut self, f: &mut dyn FnMut(EntityId) -> EntityId) {
        match self {
            Expr::Number(_) => {}
            Expr::Variable(id) => *id = f(*id),
            Expr::Apply(_, x) => x.renumber(f),
            Expr::Combine(_, a, b) => {
                a.renumber(f);
                b.renumber(f);
            }
        }
    }

    /// Whether every number written in it is finite.
    pub(crate) fn has_finite_values(&self) -> bool {
        match self {
            Expr::Number(v) => v.is_finite(),
            Expr::Variable(_) => true,
            Expr::Apply(_, x) => x.has_finite_values(),
            Expr::Combine(_, a, b) => a.has_finite_values() && b.has_finite_values(),
        }
    }

    /// It with the variables that `given` has a value for put in: a number,
    /// when that is all of them.
    pub(crate) fn with(&self, given: &dyn Fn(EntityId) -> Option<f64>) -> Expr {
        match self {
            Expr::Number(v) => Expr::Number(*v),
            Expr::Variable(id) => given(*id).map_or(Expr::Variable(*id), Expr::Number),
            Expr::Apply(f, x) => match x.with(given) {
                Expr::Number(x) => Expr::Number(f.at(x).0),
                x => x.apply(*f),
            },
            Expr::Combine(op, a, b) => match (a.with(given), b.with(given)) {
                (Expr::Number(a), Expr::Number(b)) => Expr::Number(op.at(a, b).0),
                (a, b) => Expr::Combine(*op, Box::new(a), Box::new(b)),
            },
        }
    }
}

impl From<f64> for Expr {
    fn from(v: f64) -> Self {
        Expr::Number(v)
    }
}

impl ops::Neg for Expr {
    type Output = Expr;

    fn neg(self) -> Expr {
        self.apply(Function::Negate)
    }
}

/// An operator between two expressions, and between one and a number on
/// either side.
macro_rules! operator {
    ($trait:ident, $method:ident, $operator:ident) => {
        impl<R: Into<Expr>> ops::$trait<R> for Expr {
            type Output = Expr;

            fn $method(self, other: R) -> Expr {
                let (a, b) = (Box::new(self), Box::new(other.into()));
                Expr::Combine(Operator::$operator, a, b)
            }
        }

        impl ops::$trait<Expr> for f64 {
            type Output = Expr;

            fn $method(self, other: Expr) -> Expr {
                ops::$trait::$method(Expr::Number(self), other)
            }
        }
    };
}

operator!(Add, add, Add);
operator!(Sub, sub, Subtract);
operator!(Mul, mul, Multiply);
operator!(Div, div, Divide);

#[cfg(test)]
mod tests {
    use super::*;

    /// Every function and operator, at values where each has a derivative.
    fn samples() -> Vec<(Expr, f64)> {
        let (a, b) = (|| Expr::var(0), || Expr::var(1));
        // At a = 0.7, b = 0.4.
        vec![
            (a() + b() * 2.0 - 1.0, 0.5),
            (3.0 / a() - -b(), 3.0 / 0.7 + 0.4),
            ((a() * b()).sqrt(), 0.28_f64.sqrt()),
            (a().powi(3) + b().powi(-2) + b().powi(0), 0.343 + 6.25 + 1.0),
            (a().sin() * b().cos(), 0.7_f64.sine() * 0.4_f64.cosine()),
            (
                a().tan() - 1.0 + a().atan(),
                0.7_f64.tangent() - 1.0 + 0.7_f64.arc_tangent(),
            ),
            (
                a().asin() / b().acos(),
                0.7_f64.arc_sine() / 0.4_f64.arc_cosine(),
            ),
        ]
    }

    #[test]
    fn it_comes_to_what_is_written() {
        for (e, want) in samples() {
            let got = e.value(&|v| [0.7, 0.4][v]);
            assert!((got - want).abs() < 1e-15, "{e:?}: {got} not {want}");
        }
    }

    #[test]
    fn its_derivatives_are_those_of_its_value() {
        for (e, _) in samples() {
            let mut slopes = [0.0; 2];
            e.gradient(&|v| [0.7, 0.4][v], 2.0, &mut |v, by| slopes[v] += by);
            for (k, slope) in slopes.into_iter().enumerate() {
                let h = 1e-6;
                let moved = |by: f64| {
                    let mut at = [0.7, 0.4];
                    at[k] += by;
                    e.value(&|v| at[v])
                };
                let fd = (moved(h) - moved(-h)) / h;
                assert!(
                    (slope - fd).abs() < 1e-8,
                    "{e:?} over {k}: {slope} not {fd}"
                );
            }
        }
    }

    #[test]
    fn given_variables_are_put_in_and_the_rest_stay() {
        for (e, want) in samples() {
            let all = e.with(&|v| Some([0.7, 0.4][v]));
            assert_eq!(all, Expr::Number(e.value(&|v| [0.7, 0.4][v])), "{want}");
            let one = e.with(&|v| (v == 0).then_some(0.7));
            assert!(!one.variables().contains(&0), "{one:?}");
            assert_eq!(one.value(&|_| 0.4), e.value(&|v| [0.7, 0.4][v]));
        }
        let e = Expr::var(5) * Expr::var(2) + Expr::var(5);
        assert_eq!(e.variables(), [5, 2, 5]);
    }
}
