// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p3::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p3::*;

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

/// Which closed-surface seam directions are interior to the drop's UV domain (both sides
/// of the natural domain's seam lie on the boundary of the drop domain, so a trace exiting
/// across the seam continues from the opposite seam boundary as a new UV curve piece).
#[derive(Debug, Clone, Copy)]
pub struct SeamWrap {
    pub u: bool,
    pub v: bool,
    pub nat: Extent2d,
}

impl SeamWrap {
    pub fn new(closed_u: bool, closed_v: bool, uv_domain: &Extent2d, nat: &Extent2d) -> Self {
        let tol_u = EFF_ZERO_PARAM * (1.0 + nat.x_length());
        let tol_v = EFF_ZERO_PARAM * (1.0 + nat.y_length());
        // Require both natural seam edges to lie inside `uv_domain` (never inset from them)
        // so wrapping to the opposite natural seam edge never places a point outside the
        // working drop domain.
        Self {
            u: closed_u
                && uv_domain.min().x <= nat.min().x
                && (nat.min().x - uv_domain.min().x) <= tol_u
                && uv_domain.max().x >= nat.max().x
                && (uv_domain.max().x - nat.max().x) <= tol_u,
            v: closed_v
                && uv_domain.min().y <= nat.min().y
                && (nat.min().y - uv_domain.min().y) <= tol_v
                && uv_domain.max().y >= nat.max().y
                && (uv_domain.max().y - nat.max().y) <= tol_v,
            nat: *nat,
        }
    }

    pub const fn any(self) -> bool {
        self.u || self.v
    }

    /// Which wrappable seam axis (`U` or `V`) jumped by more than half the natural domain
    /// between `start_uv` (strictly inside the domain away from that seam) and `end_uv`.
    pub fn jumped_axis(self, start_uv: Point2, end_uv: Point2) -> Option<SurfParamType> {
        if self.u {
            let u_len = self.nat.x_length();
            let u_min = self.nat.min().x;
            let u_max = self.nat.max().x;
            let u_mid = self.nat.mid().x;
            let eps = EFF_ZERO_PARAM * (1.0 + u_len);
            if (end_uv.x - start_uv.x).abs() > u_len / 2.0
                && ((start_uv.x > u_mid && start_uv.x < u_max - eps && end_uv.x < u_mid)
                    || (start_uv.x < u_mid && start_uv.x > u_min + eps && end_uv.x > u_mid))
            {
                return Some(SurfParamType::U);
            }
        }
        if self.v {
            let v_len = self.nat.y_length();
            let v_min = self.nat.min().y;
            let v_max = self.nat.max().y;
            let v_mid = self.nat.mid().y;
            let eps = EFF_ZERO_PARAM * (1.0 + v_len);
            if (end_uv.y - start_uv.y).abs() > v_len / 2.0
                && ((start_uv.y > v_mid && start_uv.y < v_max - eps && end_uv.y < v_mid)
                    || (start_uv.y < v_mid && start_uv.y > v_min + eps && end_uv.y > v_mid))
            {
                return Some(SurfParamType::V);
            }
        }
        None
    }
}

/// Not upstream: whether `end`, the drop point of a curve knot reached from `start`, lies
/// beside a `C0` knot line of the surface, within `reach` of it (in u for a `u = knot` line,
/// in v for a `v = knot` line) but not on it (farther than the parameter zero): past the
/// line the span from `start` crosses first, or before the line its UV tangent heads for
/// ([`KnotLines::ahead_within`]). The span walk ends a span on every line it crosses
/// ([`knot_line_crossing`]) and every curve knot, so such a knot leaves a sliver span between
/// it and the line, its control points closer together than a coincident-point test allows
/// and its tangents those of a corner a fraction of the tolerance away (T-5017).
///
/// Not where `start` is within `reach` of that line too: the span then crosses it right
/// where it starts (a trace starting beside the line), and the sliver between the start and
/// the line is not the knot's to fold.
pub fn knot_beside_line(lines: &KnotLines, start: &DropPt, end: &DropPt, reach: [f64; 2]) -> bool {
    let uv = end.uv_pd[0];
    let within = |line: KnotLine, at: Point2| {
        let reach = if line.direction == SurfParamType::U {
            reach[0]
        } else {
            reach[1]
        };
        line.offset(at).abs() <= reach
    };
    let beside = |line: KnotLine| {
        within(line, uv) && !lines.is_within_zero(line, uv) && !within(line, start.uv_pd[0])
    };
    lines.crossed(start.uv_pd[0], uv).is_some_and(beside)
        || lines
            .ahead_within(uv, end.uv_pd[1], reach)
            .is_some_and(beside)
}
