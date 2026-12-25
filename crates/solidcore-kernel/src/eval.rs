// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry10::eval::*;

pub mod boundary_reparam;
pub mod collapse;
pub mod folded;
pub mod form_guide_curves;
pub mod form_transform;
pub mod forms_view_queries;
pub mod normal_section;
pub mod outline;
pub mod pcurve;
/// The plan evaluator, `solidcore-nurbs`' (it takes and gives the plain value vector,
/// `cad_values::Vec3`; the kernel's [`crate::Vec3`] converts with `From`).
pub use solidcore_nurbs::plan;
pub mod planar_tensor;
pub mod pole;
pub mod projected_wall;
pub mod query;
pub mod ray_spline;
pub mod ray_tensor;
pub mod ruling;
pub mod sphere;
pub mod sweep_along;
pub mod uv;

pub use collapse::{Collapse, OntoKnots};
pub use curve::{CurveEval, CurveJet};
pub use geometry::{Curve, Curve2, Curve2Eval, Frame, Surface};
pub use spline::{
    EvalCurve, EvalSurface, Partials, MAX_EVAL_KNOTS, MAX_EVAL_POINTS, MAX_PARTIAL_ORDER,
    MAX_SPLINE_DEGREE,
};
pub use surface::{face_flux, face_flux_resolved, Axes, MatchSide, MatchSideError, SurfaceEval};
pub use uv::{Domain, Starts};

#[cfg(test)]
pub mod tests;
