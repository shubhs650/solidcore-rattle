// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p2::*;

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
use crate::math::{max2, max3, rad_to_deg, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::drop_vectors;
use crate::surface::surface::p4::NoObject;
use crate::topology::ObjectHandle;
use super::p1::SM_ERR_OUTSIDE_OF_DOMAIN;
use super::p1::SM_SUCCESS;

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

/// `SM_SS_NONE`: the surface has no singularities.
pub const SS_NONE: u32 = 0;
/// `SM_SS_UMIN`: singular on the `u = UMin` boundary.
pub const SS_UMIN: u32 = 1;
/// `SM_SS_VMIN`: singular on the `v = VMin` boundary.
pub const SS_VMIN: u32 = 2;
/// `SM_SS_UMAX`: singular on the `u = UMax` boundary.
pub const SS_UMAX: u32 = 4;
/// `SM_SS_VMAX`: singular on the `v = VMax` boundary.
pub const SS_VMAX: u32 = 8;

/// `sm_AddToCurve` fails once the control polygon reaches this many points.
pub const MAX_CTRL_POINTS: usize = 10_000;

pub const OP_SET: &str = "intersect::surface_drop_lib::DropPt::set_properties";
pub const OP_NEXT: &str = "intersect::surface_drop_lib::DropPt::get_next_point";
pub const OP_ADD: &str = "intersect::surface_drop_lib::add_to_curve";

/// `SM_DEG2RAD(a)` = `a * (SM_PI / 180.0)`.
pub fn deg_to_rad(a: f64) -> f64 {
    a * (PI / 180.0)
}

/// The upstream `bFromLeft` flag as a span side (`TRUE` is [`Side::Left`]).
pub const fn side(from_left: bool) -> Side {
    if from_left {
        Side::Left
    } else {
        Side::Right
    }
}

/// `SM_IS_BETWEEN(c, a, b)`: `c` strictly inside the open interval between `a` and
/// `b` shrunk by their scaled zero.
pub fn is_between(c: f64, a: f64, b: f64) -> bool {
    let z = scaled_zero2(&a, &b);
    ((a + z) < c && c < (b - z)) || ((b + z) < c && c < (a - z))
}

/// How dropping one curve point to the surface ended ([`DropPt::set_properties`],
/// [`DropPt::get_next_point`] and the drop loop's endpoint checks).
///
/// Each named variant is one upstream status; [`PointOutcome::Other`] keeps any other
/// status a failed callee carried (or a stale [`DropPt::drop_deriv_rtn`]), because the
/// drop records the status it gave up with in its failure record (`DropStop::Step`).
/// [`PointOutcome::from_status`] and [`PointOutcome::status`] are exact inverses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PointOutcome {
    /// The point dropped (`SM_SUCCESS`).
    Success,
    /// A general failure (`SM_ERR`).
    Failed,
    /// A callee refused its input (`SM_ERR_INVALID_INPUT`).
    InvalidInput,
    /// The start is on the boundary and leaving, an endpoint left the domain or is on
    /// an interior pole, or a seam correction is out of tolerance
    /// (`SM_ERR_OUTSIDE_OF_DOMAIN`).
    OutsideOfDomain,
    /// The curve point is not on the surface normal line within the tolerance
    /// (`SM_ERR_NOT_WITHIN_TOLERANCE`).
    NotWithinTolerance,
    /// A solve did not converge (`SM_ERR_NOT_CONVERGING`).
    NotConverging,
    /// The span start is outside the domain (`SM_ERR_BAD_SURFACE_POINT`).
    BadSurfacePoint,
    /// The curve tangent dropped to a bad surface tangent (`SM_ERR_BAD_TANGENT_DROP`).
    BadTangentDrop,
    /// Any other status, kept as its number (never one of the statuses above).
    Other(i32),
}

impl PointOutcome {
    /// The outcome an upstream status names.
    pub fn from_status(status: i32) -> Self {
        match status {
            SM_SUCCESS => Self::Success,
            SM_ERR => Self::Failed,
            SM_ERR_INVALID_INPUT => Self::InvalidInput,
            SM_ERR_OUTSIDE_OF_DOMAIN => Self::OutsideOfDomain,
            SM_ERR_NOT_WITHIN_TOLERANCE => Self::NotWithinTolerance,
            SM_ERR_NOT_CONVERGING => Self::NotConverging,
            SM_ERR_BAD_SURFACE_POINT => Self::BadSurfacePoint,
            SM_ERR_BAD_TANGENT_DROP => Self::BadTangentDrop,
            other => Self::Other(other),
        }
    }

    /// The upstream status of this outcome (the inverse of [`PointOutcome::from_status`]).
    pub fn status(self) -> i32 {
        match self {
            Self::Success => SM_SUCCESS,
            Self::Failed => SM_ERR,
            Self::InvalidInput => SM_ERR_INVALID_INPUT,
            Self::OutsideOfDomain => SM_ERR_OUTSIDE_OF_DOMAIN,
            Self::NotWithinTolerance => SM_ERR_NOT_WITHIN_TOLERANCE,
            Self::NotConverging => SM_ERR_NOT_CONVERGING,
            Self::BadSurfacePoint => SM_ERR_BAD_SURFACE_POINT,
            Self::BadTangentDrop => SM_ERR_BAD_TANGENT_DROP,
            Self::Other(status) => status,
        }
    }

    /// Whether the point dropped.
    pub fn is_success(self) -> bool {
        self == Self::Success
    }

    /// Whether the drop ended only off the normal line or unconverged: the outcomes an
    /// approximation recovery may keep.
    pub fn is_approximate(self) -> bool {
        matches!(self, Self::NotConverging | Self::NotWithinTolerance)
    }
}

/// The outcome upstream would store for a failed callee (see the module notes).
pub fn status_of(e: &SolidError) -> PointOutcome {
    if let Some(code) = e.upstream_status() {
        return PointOutcome::from_status(code);
    }
    match e {
        SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. } => {
            PointOutcome::InvalidInput
        }
        _ => PointOutcome::Failed,
    }
}

/// A cubic lies in the convex hull of its four control points. Testing every point
/// of the piecewise cubic polygon therefore proves containment of every span,
/// without snapping its endpoints or changing its tangents (#17016).
pub fn prove_uv_domain(polygon: &[Point3], domain: &Extent2d) -> Result<()> {
    let lo = domain.min();
    let hi = domain.max();
    if ![lo.x, lo.y, hi.x, hi.y].iter().all(|x| x.is_finite())
        || polygon.iter().any(|p| {
            !p.x.is_finite()
                || !p.y.is_finite()
                || !p.z.is_finite()
                || !domain.contains_point(Point2::new(p.x, p.y), 0.0)
        })
    {
        return Err(SolidError::intersect_uv_polygon_not_in_domain(OP_ADD));
    }
    Ok(())
}

#[cfg(feature = "test-support")]
thread_local! {
    pub static REFUSE_AFTER_PIECE: std::cell::Cell<Option<(usize,IntersectFailure)>> = const {std::cell::Cell::new(None)};
}

/// Line up the endpoint on the pole and its adjacent control with the controls
/// at the other end, along the varying coordinate of the pole.
pub fn straighten_pole(
    [mut p1, mut p2, mut p3, mut p4]: [Point2; 4],
    at_start: bool,
    direction: SurfParamType,
) -> [Point2; 4] {
    if direction == SurfParamType::U {
        if at_start {
            p1.x = p4.x;
            p2.x = p3.x;
        } else {
            p4.x = p1.x;
            p3.x = p2.x;
        }
    } else if at_start {
        p1.y = p4.y;
        p2.y = p3.y;
    } else {
        p4.y = p1.y;
        p3.y = p2.y;
    }
    [p1, p2, p3, p4]
}
