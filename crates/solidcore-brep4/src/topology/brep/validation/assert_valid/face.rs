// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The face and face-use checks.
//!
//! Upstream: `source/SMLib/src/SmFace.cpp`, `SmFaceuse.cpp`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | `face` | `SmFace::AssertValid` |
//! | `faceuse` | `SmFaceuse::AssertValid` |
//! | `assert_test_face34` | `sm_AssertTestFace34` |
//! | `assert_test_face39` | `sm_AssertTestFace39` |
//!
//! Deviations: `sm_AssertTestFace39` finds a vertex shared by two loops through one
//! vertex-to-loop map instead of comparing every loop pair (same result). A face's
//! surface owner is resolved to a face through the run's identities. A face without
//! surface returns [`crate::SolidError::InvalidInput`] at test 27 (upstream
//! dereferences null). `sm_AssertTestFace34` (level 2 only) compares only the edge
//! pairs a box search over the edges' curve boxes leaves possible, in the all-pairs
//! order (#431, fork `ef9041d`): the pairs it skips are those whose boxes
//! `GlobalCoincidenceChecker` itself rejects, so the result is upstream's.
//! `sm_AssertTestFace34` does not count a range that is one point at the tolerance
//! on either edge (its tight box's diagonal is shorter than the tolerance; #18212,
//! WR-18212): two edges that leave a shared vertex at an angle stay within the
//! tolerance for a short way, and when one is split there (a hook at its start makes
//! every piece holding it half closed), `GlobalCoincidenceChecker` returned a piece
//! inside that way as a range or not depending on where the splits fell, so a
//! smaller tolerance could fail the test. A piece that misses the vertex is at most
//! about 0.4 of that way (`split_in_three` cuts at 0.375 and 0.625), and the way is
//! about `tol / sin(angle)`, so this covers edges meeting at about 24 degrees or
//! more. `GlobalCoincidenceChecker` itself keeps upstream's answer: other callers
//! rely on those ranges.
use crate::methods::*;

use std::collections::BTreeMap;

use super::{base, class, geometry_key, seams, Cx};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{EntityRef, Result};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_NONE};
use crate::geom::solution_array::SolutionType;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_DEG, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::query::face::p2::{
    face_vertices, point_classify_indexed, FaceVertexIndex, PointClassifyOptions,
};
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::p1::HealLoopHandle;
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p1::SeamProblem;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p4::HasSeamProblemOptions;
use crate::topology::{
    vertex as tv, vertexuse as tvu, Brep, FaceId, FaceuseId, VertexId, VertexuseId, VertexuseOwner,
};

pub const C: i64 = class::FACE;

/// `SM_ZONE_TOL_3D`: the tolerance of a vertex use (`SmTopology::GetTolerance`, not
/// overridden by `SmVertexuse`), its `SmTol::GetZoneTol3d`.
pub const VERTEXUSE_ZONE_TOL_3D: f64 = crate::geom::tol::ZONE_TOL_3D;

/// The face whose identity is `owner` (`SmSurface::GetFace()`): this face when the
/// identities agree, else the first face of the B-rep list with that identity.
pub fn surface_face(b: &Brep, cx: &Cx<'_>, f: FaceId) -> Result<Option<FaceId>> {
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    let Some(owner) = surface.owner() else {
        return Ok(None);
    };
    if owner.type_code != class::FACE {
        return Ok(None);
    }
    if owner == (cx.keys)(EntityRef::Face(f)) {
        return Ok(Some(f));
    }
    Ok(b.face_list()
        .iter()
        .copied()
        .find(|&x| (cx.keys)(EntityRef::Face(x)) == owner))
}

/// Not upstream (under `Kernel::memoize_curve_caches`): proves Face Test 12 (`v` classifies
/// onto planar face `f`, `pc.point_class() != Unknown`) in O(1) without calling
/// `compute_uv_point` (`local_point_solve`) or `point_classify_indexed` when `f`'s surface
/// is a `Plane` without an active trim cache, `vu`'s incident UV trims already exist (so
/// `compute_uv_point(..., ok_to_make=true)` has no trim-building side effect), and `v`'s
/// orthogonal projection onto the plane lies inside `domain` and well within half the
/// vertex classification tolerance of `v.point`.
pub fn planar_vertex_classifies_on_face(
    b: &Brep,
    f: FaceId,
    domain: &Extent2d,
    face_zone_tol: f64,
    v: VertexId,
    vu: VertexuseId,
) -> Result<bool> {
    if !(face_zone_tol.is_finite()
        && face_zone_tol >= 0.0
        && domain.min().x.is_finite()
        && domain.min().y.is_finite()
        && domain.max().x.is_finite()
        && domain.max().y.is_finite()
        && domain.min().x <= domain.max().x
        && domain.min().y <= domain.max().y)
    {
        return Ok(false);
    }
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(false);
    };
    let SurfaceKind::Plane(plane) = surface.kind() else {
        return Ok(false);
    };
    if surface.has_trim_cache() {
        return Ok(false);
    }
    let VertexuseOwner::Edgeuse(Some(eu)) = b.vertexuse(vu)?.owner else {
        return Ok(false);
    };
    let Some(prev) = b.edgeuse(eu)?.cw else {
        return Ok(false);
    };
    if eu1::uv_trim_curve(b, eu)?.0.is_none() || eu1::uv_trim_curve(b, prev)?.0.is_none() {
        return Ok(false);
    }
    let vert = b.vertex(v)?;
    let (v_pt, v_tol) = (vert.point, vert.tolerance);
    if !(v_pt.x.is_finite()
        && v_pt.y.is_finite()
        && v_pt.z.is_finite()
        && v_tol.is_finite()
        && v_tol >= 0.0)
    {
        return Ok(false);
    }
    let uv_raw = plane.project_point_to_uv_domain(v_pt);
    if !(uv_raw.x.is_finite() && uv_raw.y.is_finite() && domain.contains_point(uv_raw, 0.0)) {
        return Ok(false);
    }
    let surf_pt = plane.evaluate_point_fast(uv_raw);
    if !(surf_pt.x.is_finite() && surf_pt.y.is_finite() && surf_pt.z.is_finite()) {
        return Ok(false);
    }
    let dist = v_pt.distance(surf_pt);
    let vert_tol = face_zone_tol.max(v_tol);
    Ok(dist.is_finite()
        && dist <= v_tol + face_zone_tol
        && dist < vert_tol * 0.5
        && v_pt.closer_than(vert_tol, surf_pt))
}

/// How near a pole a vertex must be to mark it with no classification ([`pole_at_vertex`]), as
/// a share of the tolerance the classification gives that vertex: far above the rounding of a
/// vertex made at the pole, and far below the distance where the classification's own solve
/// could answer otherwise.
const POLE_AT_VERTEX: f64 = 0.01;

/// Whether the pole `pole` of face `f`'s surface is one of the face's own vertices: within
/// [`POLE_AT_VERTEX`] of the tolerance [`point_3d_classify`] gives that vertex (the largest of
/// the face's, the vertex's and `zone_tol`). A vertex further off, even within that tolerance,
/// is left to the classification, and so is one whose point is undefined: a NaN passes every
/// distance test (`closer_than` asks that no difference is past the distance), and the
/// undefined value itself lies at the origin within rounding.
///
/// # Errors
/// [`crate::error::SolidError::NotFound`] for a dangling id.
pub fn pole_at_vertex(b: &Brep, f: FaceId, pole: crate::math::Point3, zone_tol: f64) -> Result<bool> {
    let face_tol = b.face(f)?.tolerance;
    for v in face_vertices(b, f, false, None)? {
        let vertex = b.vertex(v)?;
        let tol = face_tol.max(vertex.tolerance).max(zone_tol);
        if !vertex.point.is_undef() && vertex.point.closer_than(POLE_AT_VERTEX * tol, pole) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The geometric tests of [`face`] on its shape: degenerate faces (27, 28), coincident
/// vertices and edges (32-34), the loops' nesting and overlaps (37, 38).
pub fn face_shape(
    k: &mut Kernel,
    b: &mut Brep,
    cx: &mut Cx<'_>,
    f: FaceId,
    domain: &Extent2d,
    has_surface: bool,
) -> Result<bool> {
    let this = EntityRef::Face(f);
    let mut rtn = true;
    let need = cx.rep.need(0);
    let face_tol = fp2::tolerance(b, f)?;
    let domain = *domain;

    // 27: Zero Area Face degenerates to a point location
    let ok = !need || {
        let surface = super::super::required(b.face(f)?.surface.as_ref())?;
        !surface.is_degenerate_point(k, face_tol / 4.0, Some(&domain))?
    };
    rtn &= cx
        .rep
        .this_value(b, C, this, 27, ok, face_tol / 4.0, || UNDEF_DOUBLE)?;

    // 28: Zero Area Face degenerates to a curve shape
    let ok = !need || {
        let surface = super::super::required(b.face(f)?.surface.as_ref())?;
        !surface.is_degenerate_curve(k, EFF_ZERO_DEG, Some(&domain), face_tol / 4.0)?
    };
    rtn &= cx
        .rep
        .this_value(b, C, this, 28, ok, face_tol / 4.0, || UNDEF_DOUBLE)?;

    // 32: Face has Coincident Vertices
    let ok = !cx.rep.need(2) || seams::assert_test_face32(k, b, f)?;
    rtn &= cx.rep.this_bool(b, C, this, 32, ok)?;
    // 33: Face has Coincident Edges
    let ok = !cx.rep.need(2) || seams::assert_test_face33(k, b, f)?;
    rtn &= cx.rep.this_bool(b, C, this, 33, ok)?;
    // 34: Face has Coincident Edges
    let ok = !cx.rep.need(2) || assert_test_face34(k, b, f)?;
    rtn &= cx.rep.this_bool(b, C, this, 34, ok)?;
    // 37: Face InnerLoops must nest inside the OuterLoop and outside each other
    let ok = !need || seams::assert_test_face37(k, b, f)?;
    rtn &= cx.rep.this_bool(b, C, this, 37, ok)?;
    // 38: Face Loops must be disjoint in the Face UVSpace; a Face with no Surface has
    // no UVSpace to check - AssertTest 3 reports it
    let ok = !cx.rep.need(2) || !has_surface || seams::assert_test_face38(k, b, f)?;
    rtn &= cx.rep.this_bool(b, C, this, 38, ok)?;
    Ok(rtn)
}

/// `SmFaceuse::AssertValid(SM_NO_WALK)`: the base classes and the (intrinsic) face and
/// mate contexts.
pub fn faceuse(b: &Brep, cx: &mut Cx<'_>, fu: FaceuseId) -> Result<bool> {
    const FC: i64 = class::FACEUSE;
    let this = EntityRef::Faceuse(fu);
    let mut rtn = true;
    if cx.bases() {
        rtn &= base::owning(b, cx, this)?;
    }
    if b.faceuse(fu)?.face.is_some() {
        rtn &= cx.rep.this_bool(b, FC, this, 0, true)?;
    }
    if b.faceuse(fu)?.mate.is_some() {
        rtn &= cx.rep.this_bool(b, FC, this, 1, true)?;
    }
    Ok(rtn)
}

/// `sm_AssertTestFace34`: `false` when two edges of the face are coincident over a
/// range (`GlobalCoincidenceChecker` within the larger edge tolerance).
pub fn assert_test_face34(k: &Kernel, b: &Brep, f: FaceId) -> Result<bool> {
    const EDGE_INDEX_THRESHOLD: usize = 8;
    let edges = crate::topology::face::p4::edges(b, f, None, false, None)?;

    // (#431) GlobalCoincidenceChecker finds nothing for two curves whose boxes over
    // their intervals are farther apart than the tolerance, after degeneracy tests
    // that cannot fail for these curve kinds: only the pairs a box search finds within
    // the largest edge tolerance are compared (a pair with another curve kind, a box
    // that cannot be computed or a tolerance that is not finite still is)
    let req = BoundingBoxRequest {
        normal: true,
        pseudo: false,
        polar: false,
    };
    let mut boxes = Vec::new();
    let mut max_tol = 0.0;
    let mut finite_tols = true;
    for &e in &edges {
        let edge = b.edge(e)?;
        finite_tols &= edge.tolerance.is_finite();
        if edge.tolerance > max_tol {
            max_tol = edge.tolerance;
        }
        let bbox = edge.curve.as_ref().and_then(|c| match c.kind() {
            CurveKind::BSpline(_)
            | CurveKind::Hyperbola(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Parabola(_)
            | CurveKind::Line(_) => c
                .calculate_bounding_box(k, &edge.interval, req, true)
                .ok()
                .and_then(|found| found.normal),
            _ => None,
        });
        boxes.push(bbox);
    }
    let search =
        (edges.len() > EDGE_INDEX_THRESHOLD).then(|| SpatialIndex::new(boxes.iter().copied()));

    // Compare each edge with all others
    for (ii, &e1) in edges.iter().enumerate() {
        let c1 = super::super::required(b.edge(e1)?.curve.as_ref())?;
        let i1 = b.edge(e1)?.interval;
        let t1 = b.edge(e1)?.tolerance;
        let box1 = boxes.get(ii).copied().flatten();
        if let (Some(search), Some(bbox)) = (search.as_ref(), box1.filter(|_| finite_tols)) {
            for e2 in search
                .boxes_in_box(&bbox, max_tol)
                .into_iter()
                .filter(|&jj| jj > ii)
                .filter_map(|jj| edges.get(jj).copied())
            {
                let c2 = super::super::required(b.edge(e2)?.curve.as_ref())?;
                let i2 = b.edge(e2)?.interval;
                let t2 = b.edge(e2)?.tolerance;
                let t = if t1 > t2 { t1 } else { t2 };
                if partially_coincident(k, c1, &i1, c2, &i2, t)? {
                    return Ok(false);
                }
            }
        } else {
            for (jj, &e2) in edges.iter().enumerate().skip(ii + 1) {
                if let (Some(b1), Some(b2)) = (
                    box1.filter(|_| finite_tols),
                    boxes.get(jj).copied().flatten(),
                ) {
                    if b1.are_disjoint(&b2, max_tol) {
                        continue;
                    }
                }
                let c2 = super::super::required(b.edge(e2)?.curve.as_ref())?;
                let i2 = b.edge(e2)?.interval;
                let t2 = b.edge(e2)?.tolerance;
                let t = if t1 > t2 { t1 } else { t2 };
                if partially_coincident(k, c1, &i1, c2, &i2, t)? {
                    return Ok(false);
                }
            }
        }
    }
    Ok(true)
}

/// Certified O(1), zero-allocation negative proof for `Line × Line` in [`partially_coincident`].
///
/// Returns `true` only when `GlobalCoincidenceChecker` (with `snap_to_ends = true`) followed by
/// `is_one_point_at` is mathematically guaranteed to return `false`:
/// - Case A: at most 1 of the 4 segment endpoints lies within `2 * limit` of the other segment,
///   so at most 1 endpoint drop can satisfy `distance < t` and no `RangeOfValues` is emitted.
/// - Case B: exactly 2 endpoints (one from each line, a shared corner) lie within `2 * limit`
///   of the other segment, their mutual distance is `<= 0.2 * t`, and both opposite endpoints
///   lie strictly `> 2 * limit` away; any dropped range between them stays within `0.4 * t`
///   along each line (tight-box diagonal `<= 0.4 * sqrt(3) * t < t`), so `is_one_point_at`
///   rejects it on both lines.
pub fn lines_not_partially_coincident(
    c1: &Curve,
    i1: &Extent1d,
    c2: &Curve,
    i2: &Extent1d,
    t: f64,
) -> bool {
    let (CurveKind::Line(l1), CurveKind::Line(l2)) = (c1.kind(), c2.kind()) else {
        return false;
    };
    if !(t.is_finite()
        && t > 0.0
        && i1.min().is_finite()
        && i1.max().is_finite()
        && i1.min() <= i1.max()
        && i2.min().is_finite()
        && i2.max().is_finite()
        && i2.min() <= i2.max())
    {
        return false;
    }
    if l1.is_bounded() {
        let nat = l1.natural_interval();
        if !(nat.min() <= i1.min() && i1.max() <= nat.max()) {
            return false;
        }
    }
    if l2.is_bounded() {
        let nat = l2.natural_interval();
        if !(nat.min() <= i2.min() && i2.max() <= nat.max()) {
            return false;
        }
    }
    let a0 = l1.evaluate_point(i1.min());
    let a1 = l1.evaluate_point(i1.max());
    let b0 = l2.evaluate_point(i2.min());
    let b1 = l2.evaluate_point(i2.max());
    let finite_bounded = |p: crate::math::Point3| {
        p.x.is_finite()
            && p.y.is_finite()
            && p.z.is_finite()
            && p.x.abs() < 1.0e140
            && p.y.abs() < 1.0e140
            && p.z.abs() < 1.0e140
    };
    if !(finite_bounded(a0) && finite_bounded(a1) && finite_bounded(b0) && finite_bounded(b1)) {
        return false;
    }
    let max_coord = a0
        .max_dimension()
        .max(a1.max_dimension())
        .max(b0.max_dimension())
        .max(b1.max_dimension());
    let limit = t * (1.0 + 1.0e-6) + 1.0e-12 * (1.0 + max_coord);
    if !limit.is_finite() {
        return false;
    }
    let da = a1 - a0;
    let db = b1 - b0;
    let la_sq = da.dot(da);
    let lb_sq = db.dot(db);
    let la = la_sq.sqrt();
    let lb = lb_sq.sqrt();
    if !(la.is_finite()
        && lb.is_finite()
        && la_sq > 0.0
        && lb_sq > 0.0
        && la > 4.0 * limit
        && lb > 4.0 * limit)
    {
        return false;
    }
    let pt_seg_dist = |p: crate::math::Point3,
                       s0: crate::math::Point3,
                       ds: crate::math::Vec3,
                       len_sq: f64|
     -> f64 {
        let raw = (p - s0).dot(ds) / len_sq;
        #[allow(clippy::manual_clamp)]
        let u = if raw < 0.0 {
            0.0
        } else if raw > 1.0 {
            1.0
        } else {
            raw
        };
        p.distance(s0 + ds * u)
    };
    let da0 = pt_seg_dist(a0, b0, db, lb_sq);
    let da1 = pt_seg_dist(a1, b0, db, lb_sq);
    let db0 = pt_seg_dist(b0, a0, da, la_sq);
    let db1 = pt_seg_dist(b1, a0, da, la_sq);
    let thresh = 2.0 * limit;
    let near_a0 = da0 <= thresh;
    let near_a1 = da1 <= thresh;
    let near_b0 = db0 <= thresh;
    let near_b1 = db1 <= thresh;
    let count_a = u8::from(near_a0) + u8::from(near_a1);
    let count_b = u8::from(near_b0) + u8::from(near_b1);
    if count_a + count_b <= 1 {
        return true;
    }
    if count_a == 1 && count_b == 1 {
        let a_hit = if near_a0 { a0 } else { a1 };
        let b_hit = if near_b0 { b0 } else { b1 };
        if a_hit.distance(b_hit) <= 0.2 * t {
            return true;
        }
    }
    false
}

/// Test 34's verdict for one edge pair: whether `GlobalCoincidenceChecker` (with
/// `snap_to_ends`) finds the curves over `i1` and `i2` coincident over a range at `t`
/// that is longer than a point at `t` on both (not upstream, #18212). A failed check
/// counts as no range (its status is ignored).
pub fn partially_coincident(
    k: &Kernel,
    c1: &Curve,
    i1: &Extent1d,
    c2: &Curve,
    i2: &Extent1d,
    t: f64,
) -> Result<bool> {
    if k.memoize_curve_caches && lines_not_partially_coincident(c1, i1, c2, i2, t) {
        k.check_cancelled("topology::brep::validation::assert_valid::face::partially_coincident")?;
        return Ok(false);
    }
    let Some(found) = crate::error::ignored(
        c1.global_coincidence_checker::<crate::topology::ObjectHandle>(
            k,
            i1,
            c2,
            i2,
            t,
            true,
            [None, None],
        ),
    )?
    else {
        return Ok(false);
    };
    // Check solutions for range intersections
    for s in &found.solutions {
        if s.solution_type != SolutionType::RangeOfValues {
            continue;
        }
        // Not upstream (#18212): a range that is one point at t on either curve is a
        // touch, not a stretch the edges share; one that cannot be measured counts
        let point = |c: &Curve, a: f64, b: f64| -> Result<bool> {
            Ok(crate::error::ignored(is_one_point_at(k, c, a, b, t))?.unwrap_or(false))
        };
        if !point(c1, s.start.param(0)?, s.end.param(0)?)?
            && !point(c2, s.start.param(1)?, s.end.param(1)?)?
        {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether `c` between the parameters `a` and `b` (either order) is one point at `t`:
/// its ends are closer than `t` and its tight box (the ends, the tangent
/// discontinuous knots and the turning points) has a diagonal shorter than `t`, so
/// every two of its points are closer than `t`.
pub fn is_one_point_at(k: &Kernel, c: &Curve, a: f64, b: f64, t: f64) -> Result<bool> {
    let end = c.evaluate_point(k, b)?;
    if c.evaluate_point(k, a)?.distance(end) >= t {
        return Ok(false);
    }
    let stretch = Extent1d::from_min_max(a.min(b), a.max(b));
    let tight = c.calculate_tight_bounding_box(k, &stretch)?;
    Ok(!tight.has_negative_volume() && tight.size().length() < t)
}

/// `sm_AssertTestFace39`: `false` when a vertex is used by two loops of the face.
pub fn assert_test_face39(b: &Brep, f: FaceId) -> Result<bool> {
    let loops = fp2::loops(b, f, false, None)?;

    // no work - a Face with fewer than 2 Loops has no Loop pair to share a Vertex
    if loops.len() < 2 {
        return Ok(true);
    }

    // any Vertex two Loops both use connects Loops that must be disjoint
    let mut owner: BTreeMap<VertexId, usize> = BTreeMap::new();
    for (i, &l) in loops.iter().enumerate() {
        for v in crate::topology::loopuse::loop_vertices(b, l)?
            .into_iter()
            .flatten()
        {
            match owner.get(&v) {
                Some(&j) if j != i => return Ok(false),
                Some(_) => {}
                None => {
                    owner.insert(v, i);
                }
            }
        }
    }

    // arrive here when no Vertex is shared by two Face Loops
    Ok(true)
}
