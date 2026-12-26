// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::p1::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::{native_failure, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::{are_same, are_same_to_tol};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_drop_curve::SurfaceDropCurve;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::intersect::surface_tracer::tracer_surface_cache;
use crate::kernel::Kernel;
use crate::math::{
    max2, rad_to_deg, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, ControlPointForm};
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOZ;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFail, DropCurveFailArgs, DropOutcome, UNSURE,
};
use crate::surface::surface::p4::is_point_on_normal as is_point_on_normal_p4;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::p1::SurfaceCache;

/// `SM_SUCCESS` (`SmMessages.h`).
pub(crate) use crate::error::SM_SUCCESS;

/// `SM_ERR_OUTSIDE_OF_DOMAIN` (`SmMessages.h`): `CheckSeamJump` cannot snap a seam
/// jump within tolerance.
pub(crate) use crate::error::SM_ERR_OUTSIDE_OF_DOMAIN;

/// `IsMovingAlongBoundary`'s default angle limit (`dAngLimitDeg`, degrees).
pub const DEFAULT_ALONG_ANGLE_DEG: f64 = 5.0;
const OP_POP: &str = "intersect::surface_drop_lib::pop_stack";
const OP_LOOK: &str = "intersect::surface_drop_lib::stack_look";

// ---- span stack ---------------------------------------------------------------------------

/// Pushes `[t, u, v, du, dv]` (a curve parameter, a UV point and a UV tangent) onto
/// `stack` (`sm_PushPoint`).
pub fn push_point(t: f64, uv: [Point2; 2], stack: &mut Vec<f64>) {
    let [p, d] = uv;
    stack.push(t); // param
    stack.push(p.x); // U position value
    stack.push(p.y); // V position value
    stack.push(d.x); // dU tangent coordinate value
    stack.push(d.y); // dV tangent coordinate value
}

/// The top `[t, u, v, du, dv]` tuple of `stack`.
fn top_of(stack: &[f64], op: &'static str) -> Result<(f64, [Point2; 2])> {
    match stack.len().checked_sub(5).and_then(|i| stack.get(i..)) {
        Some([t, u, v, du, dv]) => Ok((*t, [Point2::new(*u, *v), Vec2::new(*du, *dv)])),
        // the caller's stack (rule 9)
        _ => Err(SolidError::intersect(op, IntersectFailure::EmptyStack)),
    }
}

/// Pops the top `[t, u, v, du, dv]` tuple of `stack` (`sm_PopStack`).
///
/// # Errors
///
/// `SM_ERR` (stack unchanged) when it holds fewer than five values.
pub fn pop_stack(stack: &mut Vec<f64>) -> Result<(f64, [Point2; 2])> {
    let r = top_of(stack, OP_POP)?;
    stack.truncate(stack.len() - 5);
    Ok(r)
}

/// The top `[t, u, v, du, dv]` tuple of `stack`, left in place (`sm_StackLook`).
///
/// # Errors
///
/// `SM_ERR` when it holds fewer than five values.
pub fn stack_look(stack: &[f64]) -> Result<(f64, [Point2; 2])> {
    top_of(stack, OP_LOOK)
}
