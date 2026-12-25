// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p2` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use cad_geom::interval::{box3, Ivl};

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::BooleanFailure;
use crate::error::topology::TopologyFailure;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{xsect_tol3d, zone_tol3d, ScaledZero};
use crate::intersect::curve_class::p3::curve_runs_along;
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::curve_class::{CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassObject, ClassObjectKind, MergeOutputs, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, max3, max4, min2, Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::surface::surface::exact_pieces::{common_trim_interval, trim_unsnapped};
use crate::surface::surface::p2::SurfaceKind;
use crate::topology::brep::p5::EdgeInFace;
use crate::topology::VertexId;

use super::p1::proto::can_imprint;
use super::p1::proto::find_position_from_pcs;
use super::p1::proto::seam_curve;
use super::p1::proto::topo_dimension;
use super::p1::proto::ED_TOL_FACTOR;
use super::p1::EdgeDefId;
use super::p1::ProtoEdgeId;
use super::p1::ProtoVertex;
use super::p1::ProtoVertexId;
use super::p1::SeamStraddle;
use super::p1::VertexDefId;
use super::p1::VertexDefinition;

pub const OP: &str = "topology::proto_topology::p2";
pub const OP_IMPRINT_VD: &str =
    "topology::proto_topology::p2::ProtoTopologyManager::imprint_vertex_definition";
pub const OP_IMPRINT_ED: &str =
    "topology::proto_topology::p2::ProtoTopologyManager::imprint_edge_definition";
pub const OP_ADD_VD: &str =
    "topology::proto_topology::p2::ProtoTopologyManager::add_vertex_definition_from_pcs";
pub const OP_CREATE_PE: &str = "topology::proto_topology::p2::ProtoTopologyManager::create_proto_edge";
pub const OP_UPDATE_EDGES: &str = "topology::proto_topology::p2::ProtoTopologyManager::update_edges";
pub const OP_COMBINE_VD: &str =
    "topology::proto_topology::p2::ProtoTopologyManager::can_combine_vertex_definitions";
pub const OP_RESOLVE_PE: &str =
    "topology::proto_topology::p2::ProtoTopologyManager::resolve_proto_edge";
pub const OP_RESOLVE_PV: &str =
    "topology::proto_topology::p2::ProtoTopologyManager::resolve_proto_vertex";

/// A unit direction enclosed from the definition of a straight seam. A polynomial
/// degree-one span with two control points is the same segment as an analytic line.
pub fn straight_seam_axis(curve: &Curve) -> Option<box3::Box3> {
    let direction = match curve.kind() {
        CurveKind::Line(line) => box3::boxed(line.line_vector().to_array()),
        CurveKind::BSpline(spline) => {
            let nurb = spline.nurb_ref().ok()?;
            let [a, b] = nurb.cpts() else {
                return None;
            };
            if nurb.degree() != 1 || a.w != NOW || b.w != NOW || a.z == NOZ || b.z == NOZ {
                return None;
            }
            box3::subtract(box3::boxed([b.x, b.y, b.z]), box3::boxed([a.x, a.y, a.z]))
        }
        _ => return None,
    };
    let scale = direction
        .into_iter()
        .map(|x| x.lo.abs().max(x.hi.abs()))
        .fold(0.0, f64::max);
    if !(direction.iter().all(|x| x.is_finite()) && scale.is_finite() && scale > 0.0) {
        return None;
    }
    let scaled = direction.map(|x| x.div_ulp(Ivl::from(scale)));
    let length = box3::norm(scaled);
    (length.is_finite() && length.lo > 0.0).then(|| scaled.map(|x| x.div_ulp(length)))
}

/// Twice this bound, maximised over the hull points, bounds the projected diameter.
pub fn seam_projection_offset(axis: box3::Box3, centre: Point3, point: Point3, error: f64) -> f64 {
    let delta = box3::subtract(
        box3::boxed(point.to_array()),
        box3::boxed(centre.to_array()),
    );
    // The error encloses each coordinate. Widen in the vertex's frame before projecting.
    let delta = delta.map(|x| x + Ivl::new(-error, error));
    let projection = box3::dot(delta, axis);
    projection.lo.abs().max(projection.hi.abs())
}

/// `sdTolFactor` of `CanCombineVertexDefinitions`: the distance allowed between two
/// combinable vertex definitions, in units of their summed tolerances. Upstream's, kept
/// for definitions an inexact solve placed (`exactly_placed`).
pub const VD_TOL_FACTOR: f64 = 5.0;

/// Not upstream: the distance allowed between two combinable definitions (vertex or edge)
/// that are both exactly placed (`exactly_placed`), in units of their summed tolerances.
/// Their positions are closed-form intersections of linear objects, exact to rounding, so
/// two of them are one point (one curve) exactly when their tolerance balls (tubes) meet:
/// farther apart than the sum of their tolerances they are distinct by the kernel's own
/// identity radius, the intersection tolerance (`xsect_tol_3d_from_zones`), and combining
/// them deletes a real crossing (`docs/validity-and-tolerances.md` §5.1).
pub const EXACT_TOL_FACTOR: f64 = 1.0;

/// The handle the curve point solves name (only the solution count and values are
/// used).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle(pub Extent1d);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// A dereference of a null pointer or a deleted object upstream, or a read of an
/// uninitialised value (undefined behaviour).
pub const fn dangling(reason: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation: OP,
        reason,
    }
}

/// A status upstream ignores, except the errors that cannot be ignored here: unported
/// callees and undefined behaviour upstream.
pub fn ignore_soft<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }
            | SolidError::InvalidInput { .. }
            | SolidError::PortInvariant { .. }),
        ) => Err(e),
        Err(_) => Ok(None),
    }
}

/// Whether every coordinate of `p` is finite.
pub fn finite_point(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// Not upstream (#16637): whether `x` lies within `tol` of the segment from `a` to `b`,
/// up to the rounding of placing a point on that segment and of this test.
///
/// The test computes the closest point `a + t·(b - a)` (`t` clamped to `[0, 1]`) and
/// accepts a distance `d` to it of at most `tol + γ_32·S`, with
/// `S = |x| + |a| + |b|`. The `γ_32·S` term is what makes every point the kernel places
/// on the segment pass for any `tol >= 0` (`find_position_from_pcs`: `a`, `b`, or
/// `(1 - f)·a + f·b` with `f` the first gap's share of the two, in `[0, 1]` when
/// neither gap is negative):
/// - That point is within `γ_3·(|a| + |b|)` of the segment: per coordinate, the
///   rounding of `1 - f`, two products and a sum is at most `γ_3·max(|a_i|, |b_i|)`.
/// - The computed `t` is off the exact projection's by at most `γ_13·|x - a| / |b - a|`
///   (the subtractions, the two dot products and the division), and clamping only
///   shrinks that. The computed closest point is within `γ_3·(2|a| + |b|)` of the
///   segment point at the computed `t`, and the distance has a relative error of
///   `γ_4`.
/// - So the computed `d` is at most `(1 + γ_4)·(γ_3 + γ_13 + 2γ_3)·S <= γ_26·S`, and
///   `γ_32` covers the rounding of `S`, of the product and of the sum with `tol`.
///
/// Underflow is not counted: it adds at most about 1.5e-154 (a segment whose squared
/// length underflows is measured from `a`). Accepting a little more than `tol` never
/// breaks a bound: the caller covers each accepted point by its own measured distance.
/// A non-finite distance or bound (an overflow) refuses.
pub fn within_tolerance_of_segment(x: Point3, a: Point3, b: Point3, tol: f64) -> bool {
    let ab = b - a;
    let len2 = ab.dot(ab);
    let t = if len2 > 0.0 {
        ((x - a).dot(ab) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let d = x.distance(a + t * ab);
    let bound = tol + gamma(32) * (x.length() + a.length() + b.length());
    bound.is_finite() && d <= bound
}

/// Not upstream (WR-306, #18312): whether a ball of radius `old_tol` at `before`, grown to
/// radius `grown` at `centre`, reaches a vertex at `at` with tolerance `tol` that the ball
/// before kept clear of: the two balls are certainly apart before (`old_tol + tol < D`,
/// `D` the exact distance from `before`) and may touch after (`D' <= grown + tol`, `D'`
/// from `centre`). A ball that does not grow reaches nothing new; nor does one that was
/// within a rounding of the vertex before (that overlap is not the growth's, and is left
/// as upstream leaves it).
///
/// A computed distance `d` is within `γ_4·D` of the exact one (the inputs are stored
/// points). A computed sum `s` is at least `(1 - u)` times the exact one, and the rounded
/// product `s·(1 + γ_8)` (the factor's own rounding included) is then at least `(1 + γ_4)`
/// times the exact sum. So `old·(1 + γ_8) < d` gives `old_exact < D`, and
/// `D' <= reach_exact` gives `d' <= reach·(1 + γ_8)`: the test may refuse a growth that
/// misses by a rounding, and of balls it finds apart before it never passes one that
/// reaches. A distance that overflows to infinity stands for what it proves, an exact
/// distance of at least `√MAX·(1 - γ_4)` (the squares' sum overflowed, or a difference
/// did): clear of a smaller reach, possibly reached by a larger one. A NaN distance or
/// bound reaches nothing.
pub fn grown_into(
    before: Point3,
    old_tol: f64,
    centre: Point3,
    grown: f64,
    at: Point3,
    tol: f64,
) -> bool {
    let margin = 1.0 + gamma(8);
    let overflowed = f64::MAX.sqrt() * (1.0 - gamma(4));
    let at_least = |d: f64| if d == f64::INFINITY { overflowed } else { d };
    let reach = (grown + tol) * margin;
    let after = centre.distance(at);
    grown.partial_cmp(&old_tol) == Some(core::cmp::Ordering::Greater)
        && (old_tol + tol) * margin < at_least(before.distance(at))
        && (after <= reach || (after == f64::INFINITY && overflowed <= reach))
}

/// `SM_CAST_PTR(SmTopology, obj)`.
pub fn as_topology<O: ClassObject + 'static>(o: Option<O>) -> Option<O> {
    o.filter(|o| {
        matches!(
            o.class_kind(),
            ClassObjectKind::Vertex
                | ClassObjectKind::Edge
                | ClassObjectKind::Face
                | ClassObjectKind::Loop
                | ClassObjectKind::Region
                | ClassObjectKind::Vertexuse
                | ClassObjectKind::Edgeuse
                | ClassObjectKind::Faceuse
                | ClassObjectKind::Loopuse
        )
    })
}

/// `SM_CAST_PTR(<kind>, obj)` for a topology kind.
pub fn as_kind<O: ClassObject + 'static>(o: Option<O>, kind: ClassObjectKind) -> Option<O> {
    o.filter(|o| o.class_kind() == kind)
}

/// Not upstream (WR-619, condition 3 of `collapsed_beside_sibling`): when the whole of
/// `curve` over `interval` lies within `tol` of `vertex` (the curve is a speck on that
/// vertex; a real closed curve on it leaves it), returns a certified upper bound of its
/// distance from `vertex` together with the curve's start and end points.
///
/// Decided on an enclosure, never on samples: the curve over `interval` lies in the convex
/// hull of the points `Curve::piece_hull_points` gives (a line's ends, the trimmed piece's
/// control points of a B-spline or conic), and the distance from `vertex` is convex,
/// so its largest value over those points is its largest value over the curve. Every hull
/// point must be within `tol` (the tolerance comparison itself, like every capture of an end
/// by its vertex, is on the computed distance: the ends of a speck between two corners
/// `tol` apart sit on that bound). The returned gap widens each point's distance by its
/// coordinates' error `e` (at most `2 e` farther) and by the rounding of the difference
/// (`γ_1`) and the norm (`γ_3`), so it bounds the whole curve; `ImprintIntersections` grows
/// the vertex's tolerance to cover twice it. A curve of another kind proves nothing: `None`,
/// and the definition is imprinted.
///
/// # Errors
///
/// Those of the end evaluations.
pub fn speck_on_vertex(
    k: &Kernel,
    curve: &Curve,
    interval: Extent1d,
    vertex: Point3,
    tol: f64,
) -> Result<Option<(f64, Point3, Point3)>> {
    let Some(hull) = curve.piece_hull_points(&interval) else {
        return Ok(None);
    };
    let mut max_gap = 0.0_f64;
    for (q, e) in hull {
        let dist = q.distance(vertex);
        // a NaN distance is refused too
        if dist.is_nan() || dist > tol {
            return Ok(None);
        }
        max_gap = max2(max_gap, (dist + 2.0 * e) * (1.0 + gamma(6)));
    }
    let start_pt = curve.evaluate_point(k, interval.min())?;
    let end_pt = curve.evaluate_point(k, interval.max())?;
    Ok(Some((max_gap, start_pt, end_pt)))
}

/// Not upstream: whether two parameter points of one face lie more than half the face's
/// parameter span apart in u or in v. Two points of one proto vertex (one point) so far
/// apart in the parameters of the face they are on are near each other only across the
/// face's seam, where the parameters jump a whole period. A NaN is not across.
#[must_use]
pub fn params_across_seam(a: Point2, b: Point2, domain: &Extent2d) -> bool {
    (a.x - b.x).abs() * 2.0 > domain.u_max() - domain.u_min()
        || (a.y - b.y).abs() * 2.0 > domain.v_max() - domain.v_min()
}

/// Not upstream (WR-214): whether `curve` over `interval` lies within `reach` of `centre`,
/// decided on points whose convex hull holds that piece of the curve
/// ([`Curve::piece_hull_points`], each with the error bound of its coordinates): every
/// point's distance grown by its own rounding, plus twice its coordinates' error bound
/// (the bound is per coordinate, so the Euclidean error is at most `sqrt(3)` of it), must be
/// at most `reach`. `false` when the curve has no such certain hull, or for non-finite
/// data, so an unbounded curve is never taken as near.
pub fn curve_piece_within(curve: &Curve, interval: &Extent1d, centre: Point3, reach: f64) -> bool {
    let Some(points) = curve.piece_hull_points(interval) else {
        return false;
    };
    !points.is_empty()
        && points.iter().all(|&(p, err)| {
            let d = p.distance(centre) * (1.0 + gamma(8)) + 2.0 * err;
            d.is_finite() && d <= reach
        })
}

/// Not upstream (WR-306): the vertex definition that absorbs a self-loop and the certain
/// hull points (each with the error bound of its coordinates) of its curves.
pub type AbsorbedCurve = (VertexDefId, Vec<(Point3, f64)>);

/// Not upstream (#16640): whether a definition's two curve ends, `gap` apart, both mapped to
/// one vertex of each B-rep (tolerances `vertex_tols`), are a stretch no vertex bounds rather than the
/// ends of a closed edge. The validity contract (`validity-and-tolerances.md`, Edge 16 and
/// 17) lets an edge end up to `edge_tol + vertex_tol` from its vertex, so a closed edge's
/// ends may lie twice that far apart; only a gap beyond it is a stretch.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a non-finite or negative tolerance, or a NaN gap.
pub fn ends_are_a_stretch(gap: f64, edge_tol: f64, vertex_tols: [f64; 2]) -> Result<bool> {
    let usable = |t: f64| t.is_finite() && t >= 0.0;
    if !gap.is_finite() || !usable(edge_tol) || !vertex_tols.into_iter().all(usable) {
        return Err(SolidError::invalid_input(
            OP_IMPRINT_ED,
            "a definition's end gap and tolerances must be finite and not negative",
        ));
    }
    let vertex_tol = vertex_tols[0].max(vertex_tols[1]);
    Ok(gap > 2.0 * (edge_tol + vertex_tol))
}
