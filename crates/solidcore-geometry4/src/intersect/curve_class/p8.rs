// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::intersect::curve_class::p8::*;

use super::p1::EVAL_1ST;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::line::Line;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::are_parallel;
use crate::geom::tol::are_perpendicular;
use crate::geom::tol::eff_zero_param;
use crate::geom::tol::SmallTopoType;
use crate::intersect::curve_class::FoundInterval;
use crate::intersect::curve_class::IntervalPosition;
use crate::intersect::curve_class::NO_INTERVAL;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::volume::Discontinuities3d;

/// Solution-object tag: 0/2 the classification curve (and its analytic replacement),
/// 1/3 the boundary curve (and its analytic replacement), [`PLANE_TAG`] a boundary
/// plane; with the natural interval of the curve or the natural UV domain of the
/// plane (upstream's objects are the curves and the plane, whose parameter intervals
/// `IdenticalSolutions` reads).
#[derive(Clone, Copy, PartialEq)]
pub struct BoundaryObject(pub u8, pub Extent1d, pub Extent2d);
impl BoundaryObject {
    /// Curve `tag` with natural interval `ivl`.
    pub fn curve(tag: u8, ivl: Extent1d) -> Self {
        Self(tag, ivl, Extent2d::new())
    }

    /// The boundary plane with natural UV domain `domain`.
    pub fn plane(domain: Extent2d) -> Self {
        Self(PLANE_TAG, Extent1d::new(), domain)
    }
}
impl SolutionObject for BoundaryObject {
    fn kind(&self) -> ObjectKind {
        if self.0 == PLANE_TAG {
            ObjectKind::Surface
        } else {
            ObjectKind::Curve
        }
    }
    fn natural_interval(&self) -> Option<Extent1d> {
        (self.0 != PLANE_TAG).then_some(self.1)
    }
    fn natural_uv_domain(&self) -> Option<Extent2d> {
        (self.0 == PLANE_TAG).then_some(self.2)
    }
}

const PLANE_TAG: u8 = 4;

/// Native volume solution slots 4 and 5 borrow one 20-solution buffer (WR-155).
pub const BORROWED_SOLUTIONS: usize = 20;

pub const OP: &str = "intersect::curve_class::p8";

/// A defect ([`IntersectFailure::Defect`]) with the status `SM_ERR` of the `SER` it replaces.
#[track_caller]
pub fn defect(why: &'static str) -> SolidError {
    SolidError::intersect(OP, IntersectFailure::Defect { why })
}

/// Why a boundary index is past the end of the boundaries.
pub const BOUNDARY_INDEX: &str = "the boundary index is past the end of the boundaries, though \
     the indices are the first and last boundary of each direction, made one for each knot line \
     or discontinuity";
/// Why a solution slot is past the end of the slots.
pub const SOLUTION_SLOT: &str = "the boundary's solution slot is past the end of the slots, \
     though each slot number is one of them";

/// The first and last knot; an empty vector is [`IntersectFailure::NoKnots`], with the knot
/// query's error as its cause where the query failed (rule 6).
pub fn ends(knots: &[f64], query: Option<&SolidError>) -> Result<(f64, f64)> {
    if let (Some(&first), Some(&last)) = (knots.first(), knots.last()) {
        return Ok((first, last));
    }
    let failure = crate::error::Failure::new(OP, IntersectFailure::NoKnots);
    Err(match query {
        Some(e) => failure.caused_by(e.clone()),
        None => failure,
    }
    .into_error())
}

/// The knots of a knot query whose status is ignored as upstream (none on failure), and its
/// error; an unported or cancelled step passes on, as [`ignored`] does.
pub fn knots_or_error(r: Result<(Vec<f64>, Vec<usize>)>) -> Result<(Vec<f64>, Option<SolidError>)> {
    match r {
        Ok((knots, _)) => Ok((knots, None)),
        Err(e) => {
            ignored(Err::<(), _>(e.clone()))?;
            Ok((Vec::new(), Some(e)))
        }
    }
}
