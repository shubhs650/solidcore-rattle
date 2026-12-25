// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion::p1` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_line_closest_point, line_plane_intersect,
};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, INFINITE_PARAMETER, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, LocationType, SurfParamType,
};
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::Direction;
use crate::surface::surface::p2::{TsectCurveType, SURF_OF_EXTRUSION_TYPE};

pub const OP_GEN: &str = "surface::surf_of_extrusion::p1::SurfOfExtrusion::gen_curve";
pub const OP_COPY: &str = "surface::surf_of_extrusion::p1::SurfOfExtrusion::copy";
pub const OP_REPARAM: &str = "surface::surf_of_extrusion::p1::SurfOfExtrusion::reparameterize";
pub const OP_STEP_INV: &str = "surface::surf_of_extrusion::p1::SurfOfExtrusion::step_inversion";
pub const OP_EVAL_STEP: &str = "surface::surf_of_extrusion::p1::SurfOfExtrusion::evaluate_step";
pub const OP_DIRECTRIX: &str =
    "surface::surf_of_extrusion::p1::SurfOfExtrusion::create_directrix_from_point";
pub const OP_CONVERT: &str = "surface::surf_of_extrusion::p1::SurfOfExtrusion::convert_uv";
pub const OP_DROP: &str = "surface::surf_of_extrusion::p1::SurfOfExtrusion::drop_point_fast";
pub const OP_XFORM: &str = "surface::surf_of_extrusion::p1::SurfOfExtrusion::transform";
pub const OP_GENERATORS: &str = "surface::surf_of_extrusion::p1::intersect_generators";

/// `ANALYTIC_TOL_SCALE` (`SmConfig.h`).
pub const ANALYTIC_TOL_SCALE: f64 = 100.0;

/// `MAXDER` of NLib (`nurbsdef.h`): the highest STEP derivative order.
pub const MAX_DERIV: usize = 5;

pub const fn not_b_spline() -> SolidError {
    SolidError::invalid_input(OP_GEN, "generator is not derived from SmBSplineCurve")
}

/// The first entry of an evaluation.
pub fn first(v: &[Vec3]) -> Result<Vec3> {
    v.first().copied().ok_or_else(|| {
        SolidError::surface(
            "surface::surf_of_extrusion::p1::first",
            SurfaceFailure::Defect {
                why: "a generator's STEP evaluation returned no entry, though it always \
                      returns the point first",
            },
        )
    })
}

// ---- results ---------------------------------------------------------------------------

/// The classification of the generator relative to the extrusion vector
/// (`SmCurveOrientType`). The discriminants are the upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CurveOrientType {
    /// `SM_CO_NOT_PLANAR`: the generator is not planar.
    NotPlanar = 0,
    /// `SM_CO_PERPENDICULAR`: planar, its plane perpendicular to the extrusion vector.
    Perpendicular = 1,
    /// `SM_CO_INDEPENDENT`: planar, its plane at an angle to the extrusion vector.
    Independent = 2,
    /// `SM_CO_COPLANAR`: planar, its plane containing the extrusion vector.
    Coplanar = 3,
    /// `SM_CO_LINEAR`: the generator is a line.
    Linear = 4,
    /// `SM_CO_UNDEFINED`: not yet set.
    #[default]
    Undefined = 5,
}

/// The outputs of [`intersect_generators`] (`sm_IntersectGenerators`).
#[derive(Debug, Clone, Default)]
pub struct GeneratorIntersection {
    /// `rbNeedsMoreIntersections`: the case is too complicated, use the general
    /// surface/surface intersector.
    pub needs_more_intersections: bool,
}

// ---- sm_IntersectGenerators -------------------------------------------------------------

/// Which generator an offset boundary of a range solution comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Which {
    /// The extrusion surface's generator (`pExtrusionGenCurve`).
    This,
    /// The other surface's generator (`&rOtherGenCurve`).
    Other,
}
