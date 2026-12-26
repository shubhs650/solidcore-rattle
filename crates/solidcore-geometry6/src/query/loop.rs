// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::loop` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::r#loop::*;
pub(crate) use ::solidcore_geometry5::query::r#loop::*;

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::global_solver::SolverOperation;
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::Solution;
use crate::geom::tol::zone_reach_3d;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId};

/// The edge of an edge use (`GetEdge`, dereferenced by `ContainsUVPoint`).
pub fn edge_of(b: &Brep, eu: EdgeuseId) -> Result<EdgeId> {
    eu1::edge(b, eu)?.ok_or_else(|| null("ContainsUVPoint: edge use without edge"))
}

/// Not upstream: whether the walk's drop of `point` on `edge`'s curve (`DropPoint`,
/// [`SolverOperation::Intersect`] at the edge's tolerance) cannot succeed, decided from
/// the curve's own data (not `CalculateBoundingBox`, whose Bézier refinement of a single
/// span assumes a clamped curve):
/// - a line: no box. Its drop (`DropPointFast`) measures the distance to its infinite
///   line, and keeps it when the foot's parameter, converted from STEP to NURB, lies in
///   the interval: a conversion that need not invert the evaluation's (found in review: a
///   line whose NURB domain is within `SM_EFF_ZERO` maps NURB parameters to themselves
///   but STEP parameters back with its scale, so a point far past the segment dropped at
///   distance 0). No geometric bound is taken (reviews found a direction shorter than
///   `SM_EFF_ZERO`, which `line_point_distance` takes for a point, and directions whose
///   norm underflows or overflows): the drop's distance is one of three values, its
///   `line_point_distance` or the distance to its point at either end of the interval,
///   and each is computed here with the same functions on the same inputs, bit for bit,
///   so the drop fails exactly when all three are at least the tolerance;
/// - an ellipse: it evaluates and solves through one NURB, which clamps a parameter into
///   its knot range; with positive weights and every parameter the drop can evaluate in
///   `[U[p], U[n]]` ([`in_hull_domain`]), its points lie in the box of all its control
///   points (the convex hull property), so `point` must lie farther than the tolerance
///   (and an evaluation's rounding) from that box, and from [`Vec3::UNDEF`] (where a
///   failed evaluation leaves it).
///
/// Other curves give `false`.
pub fn drop_cannot_reach(edge: &crate::topology::Edge, point: Point3) -> bool {
    use crate::curve::curve::CurveKind;
    use crate::nurbs::math::NOW;
    let Some(curve) = edge.curve.as_ref() else {
        return false;
    };
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut add = |p: Vec3| {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    };
    match curve.kind() {
        CurveKind::Line(line) => {
            // the line's drop is `Line::drop_point_fast` alone (an intersect never
            // errors there, so the global solve returns its answer), and its distance is
            // one of three values, computed here as it computes them: its
            // `line_point_distance` from the line's point and vector when the foot's
            // parameter is not clamped, else the distance to its point at the interval's
            // start or end (`clamp_value` gives an end exactly). The drop succeeds only
            // with that distance below the edge's tolerance.
            let c = line.canonical_unit();
            let (unclamped, _) = line_point_distance(c.point, c.vector, point);
            let ends = [edge.interval.min(), edge.interval.max()];
            return [unclamped]
                .into_iter()
                .chain(ends.map(|t| line.evaluate_point(t).distance(point)))
                .all(|d| d >= edge.tolerance);
        }
        CurveKind::Ellipse(e) => {
            let base = e.base();
            let Some(nurb) = base.nurb.as_ref() else {
                return false;
            };
            let positive = nurb
                .cpts()
                .iter()
                .all(|c| c.w == NOW || (c.w > 0.0 && c.w.is_finite()));
            if !positive || base.is_out_of_bounds_enabled() || !in_hull_domain(nurb, &edge.interval)
            {
                return false;
            }
            for c in nurb.cpts() {
                add(c.to_euclid());
            }
        }
        _ => return false,
    }
    let coords = [
        lo.x, lo.y, lo.z, hi.x, hi.y, hi.z, point.x, point.y, point.z,
    ];
    if !(coords.iter().all(|c| c.is_finite()) && edge.tolerance.is_finite()) {
        return false;
    }
    let size = coords.iter().fold(0.0_f64, |m, c| m.max(c.abs()));
    let reach = edge.tolerance + 1e-6 * (1.0 + (hi - lo).length() + size);
    let out = |lo: f64, hi: f64, x: f64| x < lo - reach || x > hi + reach;
    let off_box = out(lo.x, hi.x, point.x) || out(lo.y, hi.y, point.y) || out(lo.z, hi.z, point.z);
    off_box && point.distance(Vec3::UNDEF) > reach
}
