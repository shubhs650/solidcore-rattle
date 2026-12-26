// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::eval::*;
pub(crate) use ::solidcore_geom::eval::*;
pub(crate) use ::solidcore_geometry1::eval::*;
pub(crate) use ::solidcore_geometry2::eval::*;
pub(crate) use ::solidcore_geometry3::eval::*;
pub(crate) use ::solidcore_geometry4::eval::*;
pub(crate) use ::solidcore_geometry5::eval::*;
pub(crate) use ::solidcore_geometry7::eval::*;

pub(crate) mod agreement {
    pub(crate) use ::solidcore_geometry5::eval::agreement::*;
    pub(crate) use ::solidcore_geometry7::eval::agreement::*;
}
pub(crate) mod constraint {
    pub(crate) use ::solidcore_base::eval::constraint::*;
    pub(crate) use ::solidcore_geometry2::eval::constraint::*;
}
pub(crate) mod form {
    pub(crate) use ::solidcore_base::eval::form::*;
    pub(crate) use ::solidcore_geometry3::eval::form::*;
}
pub(crate) mod form_guide_curves {
    pub(crate) use ::solidcore_geometry1::eval::form_guide_curves::*;
    pub(crate) use ::solidcore_geometry2::eval::form_guide_curves::*;
    pub(crate) use ::solidcore_geometry3::eval::form_guide_curves::*;
}
pub(crate) mod forms_view_queries {
    pub(crate) use ::solidcore_base::eval::forms_view_queries::*;
    pub(crate) use ::solidcore_geometry1::eval::forms_view_queries::*;
    pub(crate) use ::solidcore_geometry2::eval::forms_view_queries::*;
    pub(crate) use ::solidcore_geometry3::eval::forms_view_queries::*;
    pub(crate) use ::solidcore_geometry5::eval::forms_view_queries::*;
    pub(crate) mod native_face {
        pub(crate) use ::solidcore_geometry2::eval::forms_view_queries::native_face::*;
        pub(crate) use ::solidcore_geometry3::eval::forms_view_queries::native_face::*;
        pub(crate) use ::solidcore_geometry5::eval::forms_view_queries::native_face::*;
    }
}
pub(crate) mod geometry {
    pub(crate) use ::solidcore_geom::eval::geometry::*;
    pub(crate) use ::solidcore_geometry1::eval::geometry::*;
}
pub(crate) mod label {
    pub(crate) use ::solidcore_geometry3::eval::label::*;
    pub(crate) use ::solidcore_geometry4::eval::label::*;
}
pub(crate) mod normal_section {
    pub(crate) use ::solidcore_geometry2::eval::normal_section::*;
    pub(crate) use ::solidcore_geometry4::eval::normal_section::*;
}
pub mod outline;
pub(crate) mod pcurve {
    pub(crate) use ::solidcore_base::eval::pcurve::*;
    pub(crate) use ::solidcore_geom::eval::pcurve::*;
    pub(crate) use ::solidcore_geometry3::eval::pcurve::*;
    pub(crate) use ::solidcore_geometry7::eval::pcurve::*;
}
/// The plan evaluator, `solidcore-nurbs`' (it takes and gives the plain value vector,
/// `cad_values::Vec3`; the kernel's [`crate::Vec3`] converts with `From`).
pub(crate) use solidcore_nurbs::plan;
pub(crate) mod query {
    pub(crate) use ::solidcore_geometry3::eval::query::*;
    pub(crate) use ::solidcore_geometry4::eval::query::*;
}
pub(crate) mod ray_spline {
    pub(crate) use ::solidcore_base::eval::ray_spline::*;
    pub(crate) use ::solidcore_geometry1::eval::ray_spline::*;
}
pub(crate) mod ray_tensor {
    pub(crate) use ::solidcore_base::eval::ray_tensor::*;
    pub(crate) use ::solidcore_geom::eval::ray_tensor::*;
    pub(crate) use ::solidcore_geometry1::eval::ray_tensor::*;
}
pub mod ruling;
pub(crate) mod spline {
    pub(crate) use ::solidcore_base::eval::spline::*;
    pub(crate) use ::solidcore_geometry1::eval::spline::*;
}
pub(crate) mod vec {
    pub(crate) use ::solidcore_geom::eval::vec::*;
    pub(crate) use ::solidcore_geometry1::eval::vec::*;
}

pub(crate) use collapse::{Collapse, OntoKnots};
pub(crate) use curve::{CurveEval, CurveJet};
pub(crate) use geometry::{Curve, Curve2, Curve2Eval, Frame, Surface};
pub(crate) use spline::{
    EvalCurve, EvalSurface, Partials, MAX_EVAL_KNOTS, MAX_EVAL_POINTS, MAX_PARTIAL_ORDER,
    MAX_SPLINE_DEGREE,
};
pub(crate) use surface::{face_flux, face_flux_resolved, Axes, MatchSide, MatchSideError, SurfaceEval};
pub(crate) use uv::{Domain, Starts};
