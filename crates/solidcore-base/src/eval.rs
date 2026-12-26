// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval` has in this crate, besides all that the crates below have under this name.


pub mod constraint;
pub mod form;
pub mod forms_view_queries;
pub mod pcurve;
/// The plan evaluator, `solidcore-nurbs`' (it takes and gives the plain value vector,
/// `cad_values::Vec3`; the kernel's [`crate::Vec3`] converts with `From`).
pub use solidcore_nurbs::plan;
pub mod ray_spline;
pub mod ray_tensor;
pub mod spline;
pub(crate) use spline::MAX_EVAL_KNOTS;
pub(crate) use spline::MAX_EVAL_POINTS;
pub(crate) use spline::MAX_SPLINE_DEGREE;
