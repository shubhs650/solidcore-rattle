// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::loop` has in this crate, besides all that the crates below have under this name.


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

/// Upper bound of the steps along one edge use and of the re-evaluations of one step
/// (upstream's infinite-loop guards).
pub const MAX_LOOP_COUNT: u32 = 1000;

/// The result of [`contains_uv_point`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UvContainment {
    /// `SM_POC_INSIDE`, `SM_POC_OUTSIDE`, `SM_POC_ON_BOUNDARY`, or `SM_POC_UNKNOWN`
    /// on failure.
    pub containment: PointContainment,
    /// `rpOnEdge`: the edge the point lies on (only for `OnBoundary`).
    pub on_edge: Option<EdgeId>,
    /// `rdEdgeParam`: its edge parameter (only for `OnBoundary`; else `0`).
    pub edge_param: f64,
    /// `eOrientation`: [`OrientType::Same`] for a counter-clockwise loop around an
    /// inside point, [`OrientType::Opposite`] for a clockwise one (only for `Inside`;
    /// else [`OrientType::Unknown`]).
    pub orientation: OrientType,
}

impl UvContainment {
    pub const fn of(containment: PointContainment) -> Self {
        Self {
            containment,
            on_edge: None,
            edge_param: 0.0,
            orientation: OrientType::Unknown,
        }
    }

    pub const fn on(edge: EdgeId, edge_param: f64) -> Self {
        Self {
            containment: PointContainment::OnBoundary,
            on_edge: Some(edge),
            edge_param,
            orientation: OrientType::Unknown,
        }
    }
}

/// `sm_CalcQuadNum` (unit `topology.loopuse`): the quadrant of `test` in a frame
/// centred on `origin` (`1 | 0` above, `2 | 3` below).
pub fn calc_quad_num(origin: Point3, test: Point3) -> i32 {
    crate::topology::loopuse::calc_quad_num(origin, test) as i32
}

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input("query::loop::contains_uv_point", reason)
}

/// The value of a call, or `None` when it failed and the point is not classified
/// (`SM_POC_UNKNOWN`, tangency-labs/smlib 7a35f33). [`SolidError::Unported`] propagates.
pub fn or_unknown<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Err(e) if !e.is_unported_or_cancelled() => Ok(None),
        r => r.map(Some),
    }
}

/// The unit vector from `origin` to `p` (unscaled when shorter than `SM_EFF_ZERO`)
/// and the distance.
pub fn unit_from(origin: Point3, p: Point3) -> (Vec3, f64) {
    let mut v = p - origin;
    let dist = v.length();
    if dist > EFF_ZERO {
        v /= dist;
    }
    (v, dist)
}

/// Not upstream: the parameters a curve may be evaluated at by the local solves of
/// [`contains_uv_point`] and the drops it makes, for an interval `ivl` they are given: a
/// solve keeps its answer in its interval, which is the edge's or two steps' widened by
/// `SM_EFF_ZERO` (the walk's), and a drop's curve cache keeps a span whose interval lies
/// in `ivl` to `SM_EFF_ZERO` (`IsContainedBy`). So `ivl` widened by `SM_EFF_ZERO` and
/// the rounding of those sums and comparisons (a few units in the last place of the
/// interval's ends).
pub fn with_solve_slack(ivl: &Extent1d) -> Extent1d {
    let mut widened = *ivl;
    widened.expand_absolute(EFF_ZERO + 4.0 * f64::EPSILON * (1.0 + ivl.max_dimension()));
    widened
}

/// Not upstream: whether every parameter the walk or a drop may evaluate the NURB at for
/// interval `ivl` ([`with_solve_slack`], clamped into the knot range `[U[0], U[m]]` as
/// the evaluators clamp it) lies in `[U[p], U[n]]` (`n` its number of control points),
/// where the curve is a combination of its control points with nonnegative weights and
/// so lies in their box (the convex hull property). Past those knots an unclamped curve
/// extrapolates out of the box. A knot vector that decreases (a file can hold one) has
/// no such range: the property is stated for nondecreasing knots.
pub fn in_hull_domain(nurb: &crate::nurbs::crv_basic::Curve, ivl: &Extent1d) -> bool {
    let (p, knots) = (nurb.degree(), nurb.knots());
    let n = nurb.cpts().len();
    if !knots.windows(2).all(|w| matches!(w, [a, b] if a <= b)) {
        return false;
    }
    let (Some(&first), Some(&last), Some(&lo), Some(&hi)) =
        (knots.first(), knots.last(), knots.get(p), knots.get(n))
    else {
        return false;
    };
    let widened = with_solve_slack(ivl);
    widened.min().max(first) >= lo && widened.max().min(last) <= hi
}

/// Not upstream: whether a B-spline of degree `p` on `knots` (nondecreasing, as many as
/// its control points call for) evaluates at every finite parameter, points and
/// derivatives (`sm_CrvEval`, `sm_CrvDerivs`): a degree below the evaluators' scratch
/// bounds, finite knots, and every positive knot gap far above the `1e-24` (basis) and
/// `SM_EFF_ZERO_SQ` (derivative) divisor guards. Each divisor they test is a difference
/// of two knots on either side of the evaluated span (which `FindSpan` returns nonempty),
/// so it is at least that span's length less a few roundings of the knots' size.
pub fn evaluates_everywhere(knots: &[f64], p: usize) -> bool {
    let size = knots.iter().fold(0.0_f64, |m, u| m.max(u.abs()));
    let shortest = 1e-12 * (1.0 + size);
    p < crate::nurbs::knots::MAX_DEGREE
        && size.is_finite()
        && knots
            .windows(2)
            .all(|w| matches!(w, [a, b] if b == a || b - a >= shortest))
}

/// `SM_POC_INSIDE` with the loop orientation of the winding sign.
pub fn inside(accum: i32) -> UvContainment {
    UvContainment {
        containment: PointContainment::Inside,
        on_edge: None,
        edge_param: 0.0,
        orientation: if accum > 0 {
            OrientType::Same
        } else {
            OrientType::Opposite
        },
    }
}
