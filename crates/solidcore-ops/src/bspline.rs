// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `bspline` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::bspline::*;

/// The plain value vector (`cad_values::Vec3`, the record's), which the evaluator takes and
/// returns.
pub use solidcore_record::Vec3;

/// The highest polynomial degree the evaluator accepts in either direction (the B-rep record's
/// own bound).
pub use solidcore::eval::plan::MAX_SPLINE_DEGREE;

/// The most knots one direction of an evaluator form may have.
pub use solidcore::eval::plan::MAX_EVAL_KNOTS;

/// The most control points one evaluator form may have.
pub use solidcore::eval::plan::MAX_EVAL_POINTS;

/// A rational B-spline curve: degree, knots and homogeneous control points. Its
/// [`EvalCurve::eval`] is the point and first derivative at a parameter; outside its domain it
/// continues as the polynomial of the end span.
pub use solidcore::eval::plan::EvalCurve;

/// A surface in the evaluator's forms: a plane, a rational tensor B-spline
/// ([`EvalSurface::nurbs`]), or a profile curve turned about an axis. Point and normal, first and
/// second derivatives, and the partials up to [`partials::MAX_PARTIAL_ORDER`].
pub use solidcore::eval::plan::EvalSurface;

/// The knot span used at `t` for degree `p` and `n` control points: the last non-empty span
/// starting at or before `t`, clamped to `p ≤ k < n` (NURBS Book A2.1).
pub use solidcore::eval::plan::span_of;

/// The non-zero basis functions of degree `p` on a span and their first derivatives (NURBS
/// Book eq. 2.7); `ders[0][j]` is `N_{span−p+j}`, `ders[1][j]` its derivative.
pub use solidcore::eval::plan::basis_ders;

pub mod basis {
    pub use ::solidcore_ops1::bspline::basis::*;
    pub use solidcore::eval::plan::basis::Side;
    pub use solidcore::eval::plan::basis::local_basis;
    pub use solidcore::eval::plan::basis::local_basis_array;
    pub use solidcore::eval::plan::basis::basis_derivatives;
    pub use solidcore::eval::plan::basis::binomial;
}

pub mod partials {
    pub use ::solidcore_ops1::bspline::partials::*;
    pub use solidcore::eval::plan::partials::MAX_PARTIAL_ORDER;
    pub use solidcore::eval::plan::partials::Partials;
    pub use solidcore::eval::plan::partials::orders;
    pub use solidcore::eval::plan::partials::tabulate;
    pub use solidcore::eval::plan::partials::trig_derivative;
}

pub mod uv {
    pub use ::solidcore_ops1::bspline::uv::*;
    pub use solidcore::eval::plan::uv::Domain;
    pub use solidcore::eval::plan::uv::domain;
    pub use solidcore::eval::plan::uv::closed;
    pub use solidcore::eval::plan::uv::closed_curve;
    pub use solidcore::eval::plan::uv::Starts;
    pub use solidcore::eval::plan::uv::project;
    pub use solidcore::eval::plan::uv::project_with;
    pub use solidcore::eval::plan::uv::unwrap;
    pub use solidcore::eval::plan::uv::collapsed;
}

#[cfg(test)]
#[path = "bspline_tests.rs"]
pub mod tests;
