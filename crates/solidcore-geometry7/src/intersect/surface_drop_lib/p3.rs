// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p3::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::topology::DropStop;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::geom::tol::approx_tol3d;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_intersector::sphere_span;
use crate::kernel::Kernel;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::plane::PlaneDropCurve;
use crate::surface::surface::p1::zone_tol_3d;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFailArgs, DropOutcome, SurfaceKind, UNSURE,
};
use crate::surface::surface::p4::FaceTest;
use crate::surface::surface::p5::within_a_pole;
use crate::surface::surface::Surface;
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;
use crate::topology::ObjectHandle;

use super::boundary_moves::{uneven_widening, MoveBound};
use super::clamped_sliver::is_clamped_sliver;
use super::clamped_sliver::is_knot_line_pole_sliver;
use super::clamped_sliver::refine_boundary_span;
use super::clamped_sliver::restored_pole;
use super::clamped_sliver::Span;
use super::knot_lines::{derivative_jumps, KnotLine, KnotLines};
use super::p1::{remove_duplicate_drop_point_solutions, DropFailRecord, DropPt};
use super::p2::flush_curve_with_policy;
use super::p2::BoundaryPolicy;
use super::p2::PointOutcome;
use super::p2::SS_NONE;

/// `SM_ERR_NOT_CONVERGING` (`SmMessages.h`).
pub(crate) use crate::error::SM_ERR_NOT_CONVERGING;

/// `SM_ERR_DEGENERATE_SURFACE` (`SmMessages.h`): the drop domain is degenerate.
pub(crate) use crate::error::SM_ERR_DEGENERATE_SURFACE;

/// `SM_ERR_BAD_FIND_DEGEN_PARAM` (`SmMessages.h`): `FindDegenParamForDirection` failed
/// for a start point on a pole (recorded only).
pub(crate) use crate::error::SM_ERR_BAD_FIND_DEGEN_PARAM;

/// The caller's face-aware solving service for a drop: the context that builds the
/// surface's cache (and classifies against its face) and the surface's handle in it.
pub struct DropSolveContext<'a, O: SolutionObject> {
    /// The operation-scoped cache and face service.
    pub solver: &'a mut dyn SurfaceSolveContext<O>,
    /// The handle naming the dropped-onto surface in its cache.
    pub handle: Option<O>,
}
