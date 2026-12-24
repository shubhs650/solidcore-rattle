// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::certified` has in this crate, besides all that the crates below have under this name.


use crate::geom::vector3d::{Point3, Vec3};

/// `gamma_k = k u / (1 - k u)`: the kernel's one copy, [`crate::nurbs::math::gamma`].
pub use crate::nurbs::math::gamma;

/// The next double above and below `x`, shared with the applications: `solidcore-nurbs`.
pub use solidcore_nurbs::{next_down, next_up};

/// The answer of comparing a certified quantity with a tolerance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Proved: true for every value within the bound.
    Yes,
    /// Proved: false for every value within the bound.
    No,
    /// The tolerance lies within the bound: not decided.
    Undecided,
}

impl Verdict {
    /// Both: `No` when either is, `Yes` when both are, `Undecided` otherwise.
    #[must_use]
    pub const fn and(self, other: Self) -> Self {
        match (self, other) {
            (Self::No, _) | (_, Self::No) => Self::No,
            (Self::Yes, Self::Yes) => Self::Yes,
            _ => Self::Undecided,
        }
    }

    /// Whether it is proved true.
    #[must_use]
    pub fn is_yes(self) -> bool {
        self == Self::Yes
    }
}

/// A computed value and a bound on its distance from the exact value of the same
/// expression on the same inputs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bounded {
    /// The computed value.
    pub value: f64,
    /// `|value - exact| <= bound`.
    pub bound: f64,
}

impl Bounded {
    /// Whether the exact value is at most `tol`. `Yes` needs the rounded `value + bound`
    /// strictly below `tol`: rounding is monotone and `tol` a double, so the exact sum is then
    /// below it too (a sum that rounds down onto `tol` is `Undecided`); a bound of 0 is an
    /// exact value, compared as it is. `No` needs `value - bound` above it, by the same
    /// argument. A bound that is negative or not a number bounds nothing: `Undecided`.
    #[must_use]
    pub fn at_most(self, tol: f64) -> Verdict {
        if !(self.value.is_finite() && self.bound.is_finite() && self.bound >= 0.0) {
            Verdict::Undecided
        } else if self.value + self.bound < tol || (self.bound == 0.0 && self.value <= tol) {
            Verdict::Yes
        } else if self.value - self.bound > tol {
            Verdict::No
        } else {
            Verdict::Undecided
        }
    }

    /// Whether the exact value is above `tol`.
    #[must_use]
    pub fn above(self, tol: f64) -> Verdict {
        match self.at_most(tol) {
            Verdict::Yes => Verdict::No,
            Verdict::No => Verdict::Yes,
            Verdict::Undecided => Verdict::Undecided,
        }
    }
}
