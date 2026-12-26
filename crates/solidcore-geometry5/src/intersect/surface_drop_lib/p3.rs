// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p3::*;

use crate::error::intersect::IntersectFailure;
use crate::error::topology::DropStop;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_intersector::sphere_span;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::CreateUvTrimCurvePathType;
use crate::surface::surface::p2::DropCurveFailArgs;
use crate::surface::surface::p2::DropOutcome;
use crate::surface::surface::p2::UNSURE;
use crate::surface::surface::p5::within_a_pole;
use crate::topology::ObjectHandle;

use super::boundary_moves::{uneven_widening, MoveBound};
use super::clamped_sliver::refine_boundary_span;
use super::clamped_sliver::restored_pole;
use super::knot_lines::derivative_jumps;
use super::p1::{remove_duplicate_drop_point_solutions, DropFailRecord, DropPt};
use super::p2::PointOutcome;
use super::p2::SS_NONE;

/// `SM_ERR_NOT_CONVERGING` (`SmMessages.h`).
pub(crate) use crate::error::SM_ERR_NOT_CONVERGING;

/// `SM_ERR_DEGENERATE_SURFACE` (`SmMessages.h`): the drop domain is degenerate.
pub(crate) use crate::error::SM_ERR_DEGENERATE_SURFACE;

/// `SM_ERR_BAD_FIND_DEGEN_PARAM` (`SmMessages.h`): `FindDegenParamForDirection` failed
/// for a start point on a pole (recorded only).
pub(crate) use crate::error::SM_ERR_BAD_FIND_DEGEN_PARAM;

/// Not upstream (#29195): whether the piece of the dropped curve a knot-line crossing at
/// `crossing` would split off at a span end is no longer than the pole tolerance of
/// `SmBSplineCurve::Test #15` (`ZONE_TOL_3D / 10`): a span of that length, flushed as a
/// cubic Hermite, has its four control points within the tolerance of one another and is
/// refused as `Bad Repeated CPts`. The piece is measured in the surface's (u, v): the
/// space of the 2D trim whose control points the check compares, so a surface whose
/// parameter runs slower than its 3D size is measured by what the check sees. A restored
/// end's `crv_pd` is not taken back from the span stack, and a sliver's control points
/// lie in its chord's hull, so a chord within the tolerance keeps the whole polygon
/// there.
pub fn crossing_leaves_a_sliver(start: &DropPt, end: &DropPt, crossing: &DropPt) -> bool {
    let pole_tol = ZONE_TOL_3D / 10.0;
    let at_crossing = crossing.uv_pd[0];
    [start, end]
        .iter()
        .any(|pt| at_crossing.distance(pt.uv_pd[0]) <= pole_tol)
}

/// A successful drop may still leave the surface or hit a pole in the
/// curve's interior. Initial and restored endpoints obey the same rule.
pub fn checked_endpoint_status(
    status: PointOutcome,
    end: &DropPt,
    interval: &Extent1d,
) -> PointOutcome {
    if (truthy(end.on_pole) || truthy(end.leaving_domain))
        && !interval.is_value_on_boundary(end.t, EFF_ZERO).0
    {
        PointOutcome::OutsideOfDomain
    } else {
        status
    }
}

/// Apply the same geometric rejection and approximation recovery to both an
/// initial endpoint and one restored after subdivision. A numerical normal-line
/// solve failure may be kept only under the caller's existing approximation
/// policy; an interior pole or domain exit is never recovered this way.
pub fn accepted_endpoint_status(
    status: PointOutcome,
    end: &mut DropPt,
    interval: &Extent1d,
    keep_all_drop_curves: bool,
    approx_tol_3d: f64,
) -> PointOutcome {
    let status = checked_endpoint_status(status, end, interval);
    if status.is_approximate() && keep_all_drop_curves && end.approx_dev < approx_tol_3d {
        end.good_drop = Some(true);
        PointOutcome::Success
    } else {
        status
    }
}

/// The endpoint a redrop from the actual start gives, when the redrop is accepted: the same
/// rule as the initial endpoint's, so a redrop that lands on an interior pole or leaves the
/// domain is a failed redrop (the caller keeps the saved point), however its solve ended.
pub fn accepted_redrop(
    status: PointOutcome,
    mut redrop: DropPt,
    interval: &Extent1d,
    keep_all_drop_curves: bool,
    approx_tol_3d: f64,
) -> Option<DropPt> {
    let status = accepted_endpoint_status(
        status,
        &mut redrop,
        interval,
        keep_all_drop_curves,
        approx_tol_3d,
    );
    status.is_success().then_some(redrop)
}

/// Whether a straightened pole `polygon` for the span from `start` to `end` can be emitted
/// as it is: the straightening moves its pole end along the side in UV, so a moved end may
/// only be an end of the curve. A moved start must begin a new curve (`starts_curve`), and a
/// moved end must be the interval's end (`ends_interval`). Elsewhere the next or previous
/// span would meet it off that point and split the drop into pieces that don't span the
/// interval.
pub fn pole_polygon_fits(
    polygon: &[Point2; 4],
    start: &DropPt,
    end: &DropPt,
    starts_curve: bool,
    ends_interval: bool,
) -> bool {
    (polygon[0] == start.uv_pd[0] || starts_curve) && (polygon[3] == end.uv_pd[0] || ends_interval)
}
