// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Evaluation of curves and surfaces held as plain data, in their own parameters: points,
//! partial derivatives to the fourth order, normals, curvature and normal sections, the
//! parameters of a point on a surface, and the exact NURBS forms of the analytic kinds.
//!
//! Not upstream. This is the kernel's one evaluator for geometry given by value (the
//! [`geometry`] types: a frame and radii, a knot vector and homogeneous control points),
//! as applications built on solidcore hold it, with no [`crate::Kernel`] and no
//! [`crate::Brep`]. Cylinders, cones, spheres and tori are evaluated and inverted in
//! closed form in angle and height; planes in closed form; B-splines and NURBS through
//! the NLib evaluator ([`crate::nurbs::srf_basic::Surface::derivs`],
//! [`crate::nurbs::crv_basic::Curve::derivs`]), the one every kernel surface evaluates
//! with; revolutions turn their profile's derivatives by the rotation's own.
//!
//! References: Piegl & Tiller, *The NURBS Book* (2nd ed.), A2.1–A2.3, §4.5, A7.1 (the
//! rational quadratic arcs of [`form`]); do Carmo, *Differential Geometry of Curves and
//! Surfaces*, §3.2 (normal sections, Meusnier).
pub(crate) use ::solidcore_base::eval::*;
pub(crate) use ::solidcore_geom::eval::*;

#[cfg_attr(target_feature = "sse2", path = "eval/collapse.rustc.rs")]
pub mod collapse;
pub mod form_guide_curves;
pub mod forms_view_queries;
pub mod geometry;
pub(crate) mod pcurve {
    pub(crate) use ::solidcore_base::eval::pcurve::*;
    pub(crate) use ::solidcore_geom::eval::pcurve::*;
}
/// The plan evaluator, `solidcore-nurbs`' (it takes and gives the plain value vector,
/// `cad_values::Vec3`; the kernel's [`crate::Vec3`] converts with `From`).
pub(crate) use solidcore_nurbs::plan;
pub mod pole;
pub mod radial;
pub mod ray_spline;
pub mod ray_tensor;
#[cfg_attr(target_feature = "sse2", path = "eval/spline.rustc.rs")]
pub mod spline;
pub mod uv;
pub mod vec;

pub use collapse::{Collapse, OntoKnots};
pub use geometry::Curve;
pub use geometry::Curve2;
pub use geometry::Curve2Eval;
pub(crate) use geometry::Frame;
pub use geometry::Surface;
pub use spline::EvalCurve;
pub use spline::EvalSurface;
pub use spline::Partials;
pub(crate) use spline::MAX_EVAL_KNOTS;
pub(crate) use spline::MAX_EVAL_POINTS;
pub use spline::MAX_PARTIAL_ORDER;
pub(crate) use spline::MAX_SPLINE_DEGREE;
pub use uv::{Domain, Starts};

/// Why a curve or surface cannot be evaluated.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum EvalError {
    /// A kind or degree the evaluator does not take.
    Unsupported(String),
    /// Malformed data (a knot count that does not match, a zero axis).
    Invalid(String),
    /// More knots or control points than the evaluator takes.
    TooLarge(String),
    /// No value at the parameters asked: not finite, or a vanishing weight there.
    Unevaluable(String),
    /// A degenerate point with no limit for the quantity asked (a pole where the normal's
    /// limit from the second derivatives vanishes too).
    Degenerate(String),
    /// A pole query at parameters off a spline's knot range that the query's reach does not
    /// cover: moving them onto the range shifts the surface by as much as the reach, or more
    /// (the reason's own name in tests and logs: `OffRangeBeyondReach`), or the patch there is
    /// rational, whose extension past the range is not bounded
    /// ([`collapse::collapse_near`]).
    OffRange(String),
}

impl ::std::fmt::Display for EvalError {
    fn fmt(&self, __f: &mut ::std::fmt::Formatter<'_>) -> ::std::fmt::Result {
        match self {
            EvalError::Unsupported(__0) => write!(__f, "not supported yet: {__0}"),
            EvalError::Invalid(__0) => write!(__f, "invalid geometry: {__0}"),
            EvalError::TooLarge(__0) => write!(__f, "too large: {__0}"),
            EvalError::Unevaluable(__0) => write!(__f, "cannot be evaluated: {__0}"),
            EvalError::Degenerate(__0) => write!(__f, "degenerate: {__0}"),
            EvalError::OffRange(__0) => write!(__f, "off the surface's range: {__0}"),
        }
    }
}

impl ::std::error::Error for EvalError {}
