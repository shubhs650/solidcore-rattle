// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::loop` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::r#loop::*;

use crate::curve::curve::p3::PointSolveOptions;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::global_solver::SolverOperation;
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::Solution;
use crate::geom::tol::zone_reach_3d;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;

/// Not upstream: the UV box that holds every point [`contains_uv_point`] evaluates on a
/// loop's trim curves, for a loop whose walk cannot fail or change the B-rep away from
/// the test point. For a test point strictly outside the box in `u` or `v` the walk's
/// answer is not [`PointContainment::Inside`] ([`WindingHull::excludes`]), so a caller
/// that only asks "inside?" need not walk; outside it by more than the walk's UV
/// tolerance, the answer is not [`PointContainment::OnBoundary`] by a trim either
/// ([`WalkExclusion`]).
///
/// Why: every point the walk evaluates (`sLastEndUV`, each step, each local solve's point)
/// is on a trim curve at a parameter of its edge's interval, widened by the local solves'
/// slack ([`with_solve_slack`]: a solve's interval is the edge's, or two steps' widened by
/// `SM_EFF_ZERO`, and its answer stays in it). A loop is given a hull only when each of its
/// trims is either
/// - a B-spline with positive weights whose evaluation cannot fail (as many control points
///   as its knots and degree call for, a degree the evaluators take, finite knots and no
///   positive knot gap short enough for their `1e-24` divisor guards, which only ever
///   divide by knot differences spanning the evaluated span), without out-of-bounds
///   evaluation (so a parameter past its domain is clamped into it) and with its edge's
///   interval, widened, in `[U[p], U[n]]` (where the convex hull property holds; an
///   unclamped curve extrapolates past it): its points lie in the box of its control
///   points; or
/// - a line, whose points over the widened interval lie between its points at the
///   widened interval's ends (a line extends past them);
///
/// so no evaluation reads an undefined point and every evaluated point lies in the box.
/// Every edge's interval is longer than `SM_EFF_ZERO`, so the walk steps along every edge
/// use and each chord it tests between edge uses joins two of those points (an edge use
/// it did not step along would hand the next chord the previous edge use's last point, or
/// the undefined point on the first).
/// With the test point outside that box in one coordinate, every evaluated point is in
/// one open half-plane through it, so the walk's quadrant numbers take two adjacent values
/// and its winding count ends at `0` or `±1`: [`PointContainment::Outside`]. Every earlier
/// return of the walk (on an edge, on a pole side, `Unknown`) is not `Inside` either.
///
/// A hull is also given only when the walk's point-independent steps cannot fail or edit
/// the B-rep: the loop, its loop use, face use and face exist; every edge use has an edge
/// with a curve that copies for evaluation, an orientation, and an existing UV trim whose
/// edge use records no drop failure (so `GetOrCreateUVTrimCurve` builds nothing and
/// succeeds), and every edge curve is a B-spline, a line or an ellipse (whose drops return
/// no [`SolidError::Unported`]: the walk gives the curve its edge's tolerance, so an
/// ellipse's NURB never asks its owner for one). The walk's point-dependent errors (the
/// drops, the trims' evaluations and local solves) are not returned, except the surface's
/// evaluation at the point, which is the caller's to have made first; a test point on a
/// side of the surface's natural domain (where the walk reads the loop's corners) is the
/// caller's to leave to the walk ([`WindingHull::excludes`] takes that side test).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WindingHull {
    pub lo: Point2,
    pub hi: Point2,
    /// The face the walk reads its zone tolerance from (the loop use's face use's).
    pub face: FaceId,
}

impl WindingHull {

    /// The UV hull's lower and upper corners `(lo, hi)`.
    #[must_use]
    pub const fn bounds(&self) -> (Point2, Point2) {
        (self.lo, self.hi)
    }

    /// Whether `uv` lies outside the hull in `u` or `v` by more than an evaluation's
    /// rounding (`1e-6` of the hull's size and of the coordinates), so that the walk of
    /// [`contains_uv_point`] from it cannot answer [`PointContainment::Inside`], given
    /// `on_domain_side`: whether `uv` lies on a side of the face's surface's natural
    /// domain at the walk's UV tolerance (`SmExtent2d::GetPointBoundaries`, the walk's
    /// first test; such a point is never excluded).
    pub fn excludes(&self, uv: Point2, on_domain_side: bool) -> bool {
        !on_domain_side && self.excludes_by(uv, 0.0)
    }

    /// The hull as a rectangle of `domain`, or `None` where it reaches out of it by more than
    /// an evaluation's rounding, or has no size in `u` or `v`.
    pub fn within(
        &self,
        domain: &crate::geom::extent2d::Extent2d,
    ) -> Option<crate::geom::extent2d::Extent2d> {
        let clamped = |lo: f64, hi: f64, min: f64, max: f64| {
            let pad = 1e-6 * (max - min);
            (lo >= min - pad && hi <= max + pad && hi - lo > 2.0 * pad)
                .then(|| (lo.max(min), hi.min(max)))
        };
        let (u0, u1) = clamped(self.lo.x, self.hi.x, domain.u_min(), domain.u_max())?;
        let (v0, v1) = clamped(self.lo.y, self.hi.y, domain.v_min(), domain.v_max())?;
        Some(crate::geom::extent2d::Extent2d::from_points(
            Point2::new(u0, v0),
            Point2::new(u1, v1),
        ))
    }

    /// Whether `uv` lies outside the hull in `u` or `v` by more than `margin` and an
    /// evaluation's rounding (`1e-6` of the hull's size and of the coordinates).
    pub fn excludes_by(&self, uv: Point2, margin: f64) -> bool {
        if !(uv.x.is_finite() && uv.y.is_finite() && margin.is_finite()) {
            return false;
        }
        let pad =
            |lo: f64, hi: f64, x: f64| 1e-6 * (1.0 + (hi - lo) + lo.abs().max(hi.abs()) + x.abs());
        let out = |lo: f64, hi: f64, x: f64| {
            let m = margin + pad(lo, hi, x);
            x < lo - m || x > hi + m
        };
        out(self.lo.x, self.hi.x, uv.x) || out(self.lo.y, self.hi.y, uv.y)
    }
}
