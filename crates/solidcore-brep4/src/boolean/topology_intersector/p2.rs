// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p2::*;
use crate::methods::*;

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{SolutionObject, SolutionType};
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::intersect::topology_solver::p1::CurveRef;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, max3, min2, Point3, BIG_DOUBLE, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::gamma;
use crate::surface::surface::p2::TsectCurveType;
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::proto_topology::p3::Mates;
use crate::topology::proto_topology::ProtoEdge;
use crate::topology::proto_topology::ProtoEdgeId;
use crate::topology::proto_topology::ProtoVertex;
use crate::topology::proto_topology::ProtoVertexId;
use crate::EntityRef;
use super::p1::add_unique;
use super::p1::can_imprint;
use super::p1::contains;
use super::p1::find_common_elements;
use super::p1::ignore_soft;
use super::p1::new_curve_classification;
use super::p1::split_soft;
use super::p1::FaceIntersectOutputs;
use super::p1::IntersectionCurves;
use super::p1::IntersectionResults;

pub const OP_REGISTER: &str = "boolean::topology_intersector::p2::register_existing_ssi";
pub const OP_SQUEEZE: &str = "boolean::topology_intersector::p2::check_for_squeeze_vertices";
pub const OP_FIX_GAPS: &str = "boolean::topology_intersector::p2::fix_gaps";
pub const OP_REMOVE: &str = "boolean::topology_intersector::p2::remove_relationship";
pub const OP_CLASS_MATES: &str = "boolean::topology_intersector::p2::fixup_class_mates";
pub const OP_SPLIT_PAIR: &str = "boolean::topology_intersector::p2::fixup_split_vertex_pair";
pub const OP_EDGE_EDGE: &str = "boolean::topology_intersector::p2::edge_edge_intersect";
pub const OP_EDGE_FACE_COIN: &str = "boolean::topology_intersector::p2::edge_face_coincidence";
pub const OP_DELETE_FACES: &str = "boolean::topology_intersector::p2::delete_faces";
pub const OP_INSERT_RELATE: &str = "boolean::topology_intersector::p2::intersect_insert_relate";
pub const OP_INTERSECT_TOPOLOGY: &str = "boolean::topology_intersector::p2::intersect_topology";
pub const OP_SET_RELS: &str = "boolean::topology_intersector::p2::set_relationships";
pub const OP_CLOSE_LOOP: &str = "boolean::topology_intersector::p2::close_intersection_loop";
pub const OP_IIR_EDGE: &str = "boolean::topology_intersector::p2::iir_edge_brep";
pub const OP: &str = "boolean::topology_intersector::p2";

/// Most edges the working lists of [`TopologyIntersector::edge_edge_intersect`] may
/// hold (the inputs plus every split edge appended again); a bound of the port.
pub const MAX_EDGE_LIST: usize = 1 << 16;

/// `GetOtherMate` and `RemoveRelationship` over an intersector's mate maps, for
/// [`ProtoTopologyManager::glue_coincident_brep_vertices`] (the manager's `m_pTI`).
/// The maps are moved out of the intersector while the manager runs (the manager is
/// itself a member of the intersector) and moved back afterwards.
#[derive(Debug)]
pub struct MapMates<O> {
    /// `m_pBToO`.
    pub b_to_o: Option<std::collections::BTreeMap<O, Option<O>>>,
    /// `m_pOToB`.
    pub o_to_b: Option<std::collections::BTreeMap<Option<O>, O>>,
}

impl<O: Ord + Copy> MapMates<O> {
    /// `GetOtherMate`.
    fn other(&self, brep_entity: Option<O>) -> Option<O> {
        self.b_to_o.as_ref()?.get(&brep_entity?).copied().flatten()
    }

    /// `RemoveRelationship`: `SM_ERR` unless the two are a mated pair.
    fn remove(&mut self, brep_entity: Option<O>, other_entity: Option<O>) -> Result<()> {
        let (Some(b), Some(o)) = (brep_entity, other_entity) else {
            return Err(SolidError::boolean(
                OP_REMOVE,
                BooleanFailure::NotRelatedPair,
            ));
        };
        if self.other(Some(b)) != Some(o) {
            return Err(SolidError::boolean(
                OP_REMOVE,
                BooleanFailure::NotRelatedPair,
            ));
        }
        if let Some(m) = self.b_to_o.as_mut() {
            m.remove(&b);
        }
        if let Some(m) = self.o_to_b.as_mut() {
            m.remove(&Some(o));
        }
        Ok(())
    }
}

impl<O: Ord + Copy> Mates<O> for MapMates<O> {
    fn other_mate(&self, brep_entity: O) -> Option<O> {
        self.other(Some(brep_entity))
    }

    fn remove_relationship(&mut self, brep_entity: O, other_entity: O) -> Result<()> {
        self.remove(Some(brep_entity), Some(other_entity))
    }
}

/// What [`TopologyIntersector::iir_edge_brep`] returns: what its `MergeCurveClasses`
/// deleted.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeletedTopology<O> {
    /// `bDeletedTopology` (`rbTopologyWasDeleted` of `MergeCurveClasses`).
    pub topology_deleted: bool,
    /// `paDeletedEdges`.
    pub deleted_edges: Vec<O>,
    /// `paDeletedVerts`.
    pub deleted_vertices: Vec<O>,
}

impl<O> DeletedTopology<O> {
    /// Nothing deleted.
    pub const fn none() -> Self {
        Self {
            topology_deleted: false,
            deleted_edges: Vec::new(),
            deleted_vertices: Vec::new(),
        }
    }
}

/// What [`TopologyIntersector::fix_gaps`] returns.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FixGaps<O> {
    /// `rbModifiedTopology`.
    pub modified_topology: bool,
    /// `rDeletedVertices`.
    pub deleted_vertices: Vec<O>,
    /// `rDeletedEdges` (a null entry when a combination deleted no edge, as upstream).
    pub deleted_edges: Vec<Option<O>>,
}

impl<O> Default for FixGaps<O> {
    fn default() -> Self {
        Self {
            modified_topology: false,
            deleted_vertices: Vec::new(),
            deleted_edges: Vec::new(),
        }
    }
}

/// What [`TopologyIntersector::edge_edge_intersect`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeEdgeIntersect<O> {
    /// `rSplitEdges1`.
    pub split_edges1: Vec<O>,
    /// `rNewEdges1` (a null entry where `MakeVertexSplitEdge` returned no edge, as
    /// upstream's list).
    pub new_edges1: Vec<Option<O>>,
    /// `rSplitEdges2`.
    pub split_edges2: Vec<O>,
    /// `rNewEdges2` (null entries as in `new_edges1`).
    pub new_edges2: Vec<Option<O>>,
    /// `rNewVerts`.
    pub new_verts: Vec<O>,
    /// `rdMaxEdgeGap`.
    pub max_edge_gap: f64,
    /// `rdMinUnstitchedEdgeGap`.
    pub min_unstitched_edge_gap: f64,
}

/// What [`TopologyIntersector::edge_face_coincidence`] returns.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeFaceCoincidence<O> {
    /// `rImprintedEdges`.
    pub imprinted_edges: Vec<O>,
    /// `rProcessedFaces`.
    pub processed_faces: Vec<O>,
    /// `rNewFaces`.
    pub new_faces: Vec<O>,
    /// `rSplitFaces` (in step with `new_faces`).
    pub split_faces: Vec<O>,
    /// `dMaxEdgeGap` (never set upstream: 0).
    pub max_edge_gap: f64,
    /// `dThisMinUnstitched` (never set upstream: `SM_BIG_DOUBLE`).
    pub this_min_unstitched: f64,
}

/// The curve behind a handle (a null dereference upstream for none).
pub fn curve_of<O: Copy>(geometry: &impl ClassGeometry<O>, curve: Option<O>) -> Result<&Curve> {
    // Not a closure: its proof can't show that `geometry` lives as long as the result.
    match curve {
        Some(c) => geometry.curve(c),
        None => None,
    }
    .ok_or(invalid(OP, "curve handle cannot be resolved"))
}

/// The failure of [`TopologyIntersector::edge_face_coincidence`] where the glue of a new
/// edge to the edge it was made from fails (status `SM_ERR`, upstream
/// `return SE(SM_ERR)`), keeping the glue's error as its cause (#13790).
pub fn coincidence_unresolved(cause: SolidError) -> SolidError {
    Failure::new(OP_EDGE_FACE_COIN, BooleanFailure::CoincidenceUnresolved)
        .caused_by(cause)
        .into_error()
}

/// Which faces of each side the boxes `boxes1` and `boxes2` pair with a face of the other
/// side (their boxes within `tol`), as the face-pair loop of `intersect_topology` pairs them.
pub fn loosely_paired(boxes1: &[Extent3d], boxes2: &[Extent3d], tol: f64) -> (Vec<bool>, Vec<bool>) {
    let search = SpatialIndex::new(boxes2.iter().copied().map(Some));
    let mut paired1 = vec![false; boxes1.len()];
    let mut paired2 = vec![false; boxes2.len()];
    for (box1, p1) in boxes1.iter().zip(paired1.iter_mut()) {
        for jj in search.boxes_in_box(box1, tol) {
            if let (Some(box2), Some(p2)) = (boxes2.get(jj), paired2.get_mut(jj)) {
                if !box1.are_disjoint(box2, tol) {
                    *p1 = true;
                    *p2 = true;
                }
            }
        }
    }
    (paired1, paired2)
}

/// The most span boxes [`net_span_boxes`] gives a surface.
const MAX_SPAN_BOXES: usize = 4096;

/// Not upstream: boxes around the knot spans of the control net of `surface` (a B-spline
/// or a surface of extrusion with its NURB): over each span the surface lies in the
/// convex hull of the control points acting there (rows `a - p ..= a`, columns
/// `b - q ..= b` of span `(a, b)`), so in their box. The whole surface's spans, so a face
/// on it lies in their union whatever its trim. `None` for another kind, a missing NURB,
/// a weight that is not positive, a point that is not finite, more than
/// [`MAX_SPAN_BOXES`] spans, or a face domain `face_domain` reaching past the natural
/// domain of the NURB.
pub fn net_span_boxes(
    surface: &crate::surface::surface::p2::Surface,
    face_domain: &crate::geom::extent2d::Extent2d,
) -> Option<Vec<Extent3d>> {
    use crate::surface::surface::p2::SurfaceKind;
    let nurb = match surface.kind() {
        SurfaceKind::BSpline(b) => b.gw_nurb()?,
        SurfaceKind::SurfOfExtrusion(e) => e.base().gw_nurb()?,
        _ => return None,
    };
    let (n, m, p, q) = (nurb.n(), nurb.m(), nurb.p(), nurb.q());
    let (u, v) = (nurb.u_knots(), nurb.v_knots());
    // the hull holds the surface over its natural domain only: a face reaching past it
    // (an extended surface) gets no boxes
    let natural = crate::geom::extent2d::Extent2d::from_points(
        crate::math::Point2::new(*u.get(p)?, *v.get(q)?),
        crate::math::Point2::new(*u.get(n + 1)?, *v.get(m + 1)?),
    );
    if !face_domain.is_contained_by(&natural, 0.0) {
        return None;
    }
    let spans = |knots: &[f64], last: usize, degree: usize| -> Option<Vec<usize>> {
        let mut out = Vec::new();
        for a in degree..=last {
            if knots.get(a)? < knots.get(a + 1)? {
                out.push(a);
            }
        }
        Some(out)
    };
    let (us, vs) = (spans(u, n, p)?, spans(v, m, q)?);
    if us.is_empty() || vs.is_empty() || us.len().saturating_mul(vs.len()) > MAX_SPAN_BOXES {
        return None;
    }
    let point = |i: usize, j: usize| -> Option<Point3> {
        let c = nurb.cpt(i, j).ok()?;
        let w = if c.w == crate::nurbs::math::NOW {
            1.0
        } else {
            c.w
        };
        if w.is_nan() || w <= 0.0 {
            return None;
        }
        let pt = Point3::new(c.x / w, c.y / w, c.z / w);
        (pt.x.is_finite() && pt.y.is_finite() && pt.z.is_finite()).then_some(pt)
    };
    let mut out = Vec::new();
    for &a in &us {
        for &b in &vs {
            let mut bx: Option<Extent3d> = None;
            for i in a.checked_sub(p)?..=a {
                for j in b.checked_sub(q)?..=b {
                    let pt = point(i, j)?;
                    match &mut bx {
                        Some(x) => x.add_point(pt),
                        None => bx = Some(Extent3d::from_points(pt, pt)),
                    }
                }
            }
            out.push(bx?);
        }
    }
    Some(out)
}

/// Not upstream: whether two faces, the first within the union of the boxes `parts1` and
/// its box `box1`, the second within `parts2` and `box2`, on surfaces of which `planes`
/// gives each that is a plane, cannot come within `tol` of each other: no part of the
/// one, within `tol` of a part of the other and inside both face boxes, lies within
/// `margin` of each plane ([`pair_apart_off_planes`] part by part).
pub fn spans_apart(
    parts1: &[Extent3d],
    parts2: &[Extent3d],
    box1: &Extent3d,
    box2: &Extent3d,
    planes: [Option<(Point3, Point3)>; 2],
    tol: f64,
    margin: f64,
) -> bool {
    let near = |parts: &[Extent3d], other: &Extent3d| -> Vec<Extent3d> {
        parts
            .iter()
            .filter(|b| !b.are_disjoint(other, tol))
            .copied()
            .collect()
    };
    let (near1, near2) = (near(parts1, box2), near(parts2, box1));
    for a in &near1 {
        for b in &near2 {
            if !pair_apart_off_planes(a, b, planes, tol, margin) {
                return false;
            }
        }
    }
    true
}

/// How many pieces [`edge_piece_boxes`] cuts each edge's interval into.
pub const EDGE_PIECES: usize = 16;

/// Minimum proto-edge count before building a [`SpatialIndex`] in Step 1 (PE×PE) and
/// Step 2 (PV×PE) so tiny cuts (e.g. single-cylinder sequential cuts) pay zero index cost.
pub const PE_SPATIAL_THRESHOLD: usize = 16;

/// Rebuild the Step 1 PE [`SpatialIndex`] once this many split children / box-grown PEs
/// have accumulated outside the current index.
pub const PE_SPATIAL_REBUILD_EXTRA: usize = 64;

pub type PeBoxCache = std::collections::BTreeMap<ProtoEdgeId, (u64, u64, Option<Extent3d>)>;

pub fn box_contains_box(outer: &Extent3d, inner: &Extent3d) -> bool {
    (0..3).all(|axis| {
        let (omin, omax) = (outer.min_at(axis), outer.max_at(axis));
        let (imin, imax) = (inner.min_at(axis), inner.max_at(axis));
        omin.is_finite()
            && omax.is_finite()
            && imin.is_finite()
            && imax.is_finite()
            && omin <= imin
            && imax <= omax
    })
}

pub fn padded_pe_box_for_point_solve(
    k: &Kernel,
    edge: &ProtoEdge,
    bbox: Option<Extent3d>,
) -> Option<Extent3d> {
    let mut b = bbox?;
    let edge_zone_tol = edge.tolerance(k);
    let xsect_tol = xsect_tol3d(k, edge_zone_tol + edge_zone_tol);
    if !(xsect_tol.is_finite() && xsect_tol >= 0.0) {
        return None;
    }
    let mut max_coord = 0.0_f64;
    for axis in 0..3 {
        let lo = b.min_at(axis);
        let hi = b.max_at(axis);
        if !(lo.is_finite() && hi.is_finite() && lo <= hi) {
            return None;
        }
        max_coord = max_coord.max(lo.abs()).max(hi.abs());
    }
    let dim = b.max_dimension();
    if !dim.is_finite() {
        return None;
    }
    let pad = xsect_tol + 1e-6 * (1.0 + dim + max_coord + xsect_tol);
    if !(pad.is_finite() && pad >= 0.0) {
        return None;
    }
    b.expand_absolute(pad);
    let still_finite = (0..3).all(|axis| {
        b.min_at(axis).is_finite() && b.max_at(axis).is_finite() && b.min_at(axis) <= b.max_at(axis)
    });
    still_finite.then_some(b)
}

/// Not upstream: whether two planar faces with the edge piece boxes `edges1` and `edges2`
/// ([`edge_piece_boxes`]) on the crossing planes `plane1` and `plane2` cannot come within
/// `tol` of each other. A point of the first face within `margin` of the second plane lies
/// on a segment of the face parallel to the planes' line, at that distance all along,
/// whose ends lie on the face's edges: so it lies in the box of the edge pieces' parts
/// within `margin` of the second plane, and the same holds the other way round. Where
/// one of those parts is empty, or the two boxes lie farther than `tol` apart, the faces
/// do not meet.
pub fn chords_apart(
    edges1: &[Extent3d],
    edges2: &[Extent3d],
    plane1: (Point3, Point3),
    plane2: (Point3, Point3),
    tol: f64,
    margin: f64,
) -> bool {
    let near = |edges: &[Extent3d], plane| {
        let mut out: Option<Extent3d> = None;
        for b in edges {
            if let Some(part) = clip_to_slab(b, plane, margin) {
                out = Some(out.map_or(part, |o| o.union(&part)));
            }
        }
        out
    };
    let (Some(near1), Some(near2)) = (near(edges1, plane2), near(edges2, plane1)) else {
        return true;
    };
    near1.are_disjoint(&near2, tol)
}

/// The point and unit normal of `surface` when it is a plane with a finite normal.
pub fn plane_of(surface: &crate::surface::surface::p2::Surface) -> Option<(Point3, Point3)> {
    let crate::surface::surface::p2::SurfaceKind::Plane(plane) = surface.kind() else {
        return None;
    };
    let (origin, normal, _) = plane.is_planar();
    let (_, n) = normal.length_and_unit()?;
    let finite = |v: Point3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
    (finite(origin) && finite(n)).then_some((origin, n))
}

/// The box around the part of `b` within `margin` of the plane through `origin` with unit
/// normal `n`: the corners of `b` inside that slab and the points where the edges of `b`
/// cross its two sides. `None` when no part of `b` is in the slab.
pub fn clip_to_slab(b: &Extent3d, (origin, n): (Point3, Point3), margin: f64) -> Option<Extent3d> {
    let corner = |c: usize| {
        let at = |axis: usize| {
            if c >> axis & 1 == 0 {
                b.min_at(axis)
            } else {
                b.max_at(axis)
            }
        };
        Point3::new(at(0), at(1), at(2))
    };
    let corners: [(Point3, f64); 8] = core::array::from_fn(|c| {
        let p = corner(c);
        (p, (p - origin).dot(n))
    });
    let mut all_above = true;
    let mut all_below = true;
    let mut all_inside = true;
    for &(p, d) in &corners {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite() && d.is_finite()) {
            return Some(*b);
        }
        all_above &= d > margin;
        all_below &= d < -margin;
        all_inside &= d.abs() <= margin;
    }
    if margin >= 0.0 {
        if all_above || all_below {
            return None;
        }
        if all_inside
            && b.min_at(0) <= b.max_at(0)
            && b.min_at(1) <= b.max_at(1)
            && b.min_at(2) <= b.max_at(2)
        {
            return Some(*b);
        }
    }
    let mut out: Option<Extent3d> = None;
    let mut add = |p: Point3| match &mut out {
        Some(o) => o.add_point(p),
        None => out = Some(Extent3d::from_points(p, p)),
    };
    for &(p, d) in &corners {
        if d.abs() <= margin {
            add(p);
        }
    }
    for (i, &(pi, di)) in corners.iter().enumerate() {
        for axis in 0..3 {
            if i >> axis & 1 == 1 {
                continue;
            }
            let Some(&(pj, dj)) = corners.get(i | 1 << axis) else {
                continue;
            };
            for side in [margin, -margin] {
                if (di - side) * (dj - side) < 0.0 {
                    add(pi + (pj - pi) * ((side - di) / (dj - di)));
                }
            }
        }
    }
    out
}

/// Not upstream: whether two faces in the boxes `box1` and `box2`, on surfaces of which
/// `planes` gives each one that is a plane, cannot come within `tol` of each other. A
/// point where they meet lies in `box1`, within `tol` of `box2`, and within `margin` (the
/// intersection tolerance and both faces' tolerances) of each such plane: when no part of
/// the boxes' overlap lies within `margin` of each plane in turn, there is no such point,
/// and the intersection would find nothing.
///
/// Before it each pair whose boxes met was intersected: the faces of long flat strips
/// across a large body have boxes that meet most of its faces. In a union of 2,036 faces
/// with 108, 47,113 pairs were intersected and 3,580 of them met.
pub fn pair_apart_off_planes(
    box1: &Extent3d,
    box2: &Extent3d,
    planes: [Option<(Point3, Point3)>; 2],
    tol: f64,
    margin: f64,
) -> bool {
    let mut grown = *box1;
    grown.expand_absolute(tol);
    // boxes farther apart than `tol` hold nothing that meets
    let Ok(mut overlap) = grown.intersect(box2) else {
        return true;
    };
    for plane in planes.into_iter().flatten() {
        match clip_to_slab(&overlap, plane, margin) {
            Some(part) => overlap = part,
            None => return true,
        }
    }
    false
}

/// The smallest distance between two distinct vertices of `b` (by their points);
/// infinite with fewer than two vertices. The points are swept along x, so a pair is
/// compared only while its x gap is below the best distance found so far.
///
/// # Errors
///
/// Those of the vertex list and the vertex records.
pub fn nearest_vertex_pair_distance(b: &crate::topology::Brep) -> Result<f64> {
    let mut points = Vec::new();
    for v in crate::topology::brep::p1::vertices(b, None)? {
        points.push(crate::topology::vertex::point(b, v)?);
    }
    points.sort_by(|p, q| p.x.total_cmp(&q.x));
    let mut nearest = f64::INFINITY;
    for (i, p) in points.iter().enumerate() {
        for q in points.iter().skip(i + 1) {
            if q.x - p.x >= nearest {
                break;
            }
            nearest = nearest.min(p.distance(*q));
        }
    }
    Ok(nearest)
}
