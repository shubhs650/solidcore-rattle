// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::eval::*;

pub mod geometry;
pub mod pcurve;
/// The plan evaluator, `solidcore-nurbs`' (it takes and gives the plain value vector,
/// `cad_values::Vec3`; the kernel's [`crate::Vec3`] converts with `From`).
pub(crate) use solidcore_nurbs::plan;
pub mod ray_tensor;
pub mod vec;
pub use geometry::Frame;
pub(crate) use spline::MAX_EVAL_KNOTS;
pub(crate) use spline::MAX_EVAL_POINTS;
pub(crate) use spline::MAX_SPLINE_DEGREE;
