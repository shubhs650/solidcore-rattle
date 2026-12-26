// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p2::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p2::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p2::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::p2::*;

use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{
    ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NOT_CONVERGING, SM_ERR_NULL_POINTER,
};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    directional_derivs, is_dog_leg, line_point_distance, vec_lin_comb_two_vectors,
};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::SolutionArray;
use crate::geom::tol::scaled_zero2;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, max3, rad_to_deg, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::surface::p1::{map_to_2d_dir, zone_tol_3d};
use crate::surface::surface::p2::{drop_vectors, SurfaceKind};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p7::{approx_derivative_lengths, drop_vectors_at};
use crate::surface::surface::Surface;
use crate::topology::ObjectHandle;

use super::boundary_moves::{fix_boundary_curves_bounded, MoveBound};
use super::knot_lines::KnotLines;
use super::p1::{fix_boundary_curves, DropPt, SM_ERR_OUTSIDE_OF_DOMAIN, SM_SUCCESS};

/// `SM_ERR_INVALID_INPUT` (`SmMessages.h`).
pub(crate) use crate::error::SM_ERR_INVALID_INPUT;

/// `SM_ERR_NOT_WITHIN_TOLERANCE` (`SmMessages.h`): the curve point is not on the
/// surface normal line at its drop point.
pub(crate) use crate::error::SM_ERR_NOT_WITHIN_TOLERANCE;

/// `SM_ERR_BAD_SURFACE_POINT` (`SmMessages.h`): the span start is outside the domain.
pub(crate) use crate::error::SM_ERR_BAD_SURFACE_POINT;

/// `SM_ERR_BAD_TANGENT_DROP` (`SmMessages.h`): the curve tangent dropped to a surface
/// tangent that is not parallel to it.
pub(crate) use crate::error::SM_ERR_BAD_TANGENT_DROP;
/// `SM_SS_UNKNOWN`: singularities not yet tested.
pub const SS_UNKNOWN: u32 = 16;

/// Makes a degree 3 piecewise Bezier UV curve (knot multiplicities `[4 3 .. 3 4]`) of
/// the control polygon `ctrl_poly` and the breakpoints `knots`, adds it to `curves`
/// and empties both arrays (`sm_FlushCrv`); does nothing without knots. The polygon is
/// first fixed up against `uv_domain` ([`fix_boundary_curves`]); when that changes it,
/// `fix_bc_change` is set (`rbFixBCChange`, only ever set, also when the curve then
/// cannot be made).
///
/// # Errors
///
/// Those of [`fix_boundary_curves`] and [`BSplineCurve::create_canonical`] (the arrays
/// are then kept).
pub fn flush_curve(
    uv_domain: &Extent2d,
    ctrl_poly: &mut Vec<Point3>,
    knots: &mut Vec<f64>,
    uv_tol_x: f64,
    uv_tol_y: f64,
    curves: &mut Vec<BSplineCurve>,
    fix_bc_change: &mut bool,
) -> Result<()> {
    flush_curve_bounded(
        uv_domain,
        ctrl_poly,
        knots,
        uv_tol_x,
        uv_tol_y,
        curves,
        fix_bc_change,
        None,
    )
}

/// [`flush_curve`] with the polygon fixed up by
/// [`super::boundary_moves::fix_boundary_curves_bounded`] where `bound` is given (not
/// upstream: a B-spline surface's drop, with the kernel whose cancel token it polls), by
/// [`fix_boundary_curves`] otherwise.
///
/// # Errors
///
/// As [`flush_curve`]; those of [`super::boundary_moves::fix_boundary_curves_bounded`].
#[allow(clippy::too_many_arguments)] // `sm_FlushCrv` and the bound
pub fn flush_curve_bounded(
    uv_domain: &Extent2d,
    ctrl_poly: &mut Vec<Point3>,
    knots: &mut Vec<f64>,
    uv_tol_x: f64,
    uv_tol_y: f64,
    curves: &mut Vec<BSplineCurve>,
    fix_bc_change: &mut bool,
    bound: Option<(&Kernel, &MoveBound)>,
) -> Result<()> {
    flush_curve_with_policy(
        uv_domain,
        ctrl_poly,
        knots,
        uv_tol_x,
        uv_tol_y,
        curves,
        fix_bc_change,
        bound.map_or(BoundaryPolicy::Unbounded, |(k, b)| {
            BoundaryPolicy::Bounded(k, b)
        }),
    )
}

/// Adds the cubic Bezier UV span from `start` to `end` (the Hermite span of their UV
/// points and tangents scaled to the parameter step) to the growing control polygon
/// `ctrl_poly` and breakpoints `knots` (`sm_AddToCurve`). A span that is not
/// continuous with the growing curve (in parameter or in UV) or of zero length first
/// flushes it ([`flush_curve`]); a zero length span is then skipped. At a pole, a
/// dog-legged span is straightened along the singular boundary. A flush that changes
/// the polygon sets `fix_bc_change` (`rbFixBCChange`, only ever set).
///
/// # Errors
///
/// `SM_ERR` once the polygon has [`MAX_CTRL_POINTS`] points (the span is added);
/// those of [`flush_curve`]; [`SolidError::Unported`] for the singular direction of a
/// non-planar pole.
pub fn add_to_curve(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    start: &DropPt,
    end: &DropPt,
    ctrl_poly: &mut Vec<Point3>,
    knots: &mut Vec<f64>,
    approx_tol_3d: f64,
    uv_tol_x: f64,
    uv_tol_y: f64,
    curves: &mut Vec<BSplineCurve>,
    fix_bc_change: &mut bool,
) -> Result<()> {
    add_to_curve_bounded(
        k,
        surface,
        uv_domain,
        start,
        end,
        ctrl_poly,
        knots,
        approx_tol_3d,
        uv_tol_x,
        uv_tol_y,
        curves,
        fix_bc_change,
        None,
    )
}

/// [`add_to_curve`] whose flush fixes the polygon up as [`flush_curve_bounded`] does with
/// `bound` (not upstream). The span's own pole straightening (a span starting or ending on
/// a pole whose polygon is a dog-leg moves its pole end along the pole, upstream's code
/// below) happens before the polygon is fixed up and is not bounded: `bound` covers only
/// the boundary moves of [`super::boundary_moves::fix_boundary_curves_bounded`].
///
/// # Errors
///
/// As [`add_to_curve`].
#[allow(clippy::too_many_arguments)] // `sm_AddToCurve` and the bound
pub fn add_to_curve_bounded(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    start: &DropPt,
    end: &DropPt,
    ctrl_poly: &mut Vec<Point3>,
    knots: &mut Vec<f64>,
    approx_tol_3d: f64,
    uv_tol_x: f64,
    uv_tol_y: f64,
    curves: &mut Vec<BSplineCurve>,
    fix_bc_change: &mut bool,
    bound: Option<&MoveBound>,
) -> Result<()> {
    add_to_curve_with_policy(
        k,
        surface,
        uv_domain,
        start,
        end,
        ctrl_poly,
        knots,
        approx_tol_3d,
        uv_tol_x,
        uv_tol_y,
        curves,
        fix_bc_change,
        bound.map_or(BoundaryPolicy::Unbounded, |b| BoundaryPolicy::Bounded(k, b)),
    )
}
