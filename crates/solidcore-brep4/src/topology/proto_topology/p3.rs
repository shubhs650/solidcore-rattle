// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p3` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use crate::curve::curve::p2::Curve;
use crate::curve::curve::p6::is_measurable_box;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::CurveKind;
use crate::error::boolean::BooleanFailure;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{circle_coplanar_circle_intersect_in_contact, CircleCircle};
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{
    coincidence_reach_3d, contact_tol_3d, xsect_tol3d, xsect_tol_3d_from_zones, zone_tol3d,
    USE_DEFAULT,
};
use crate::intersect::curve_class::p5::ExtractOptions;
use crate::intersect::curve_class::{ClassificationInit, CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    periodic_trim_witness, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::knots::Side;
use crate::query::face::p2 as face_p2;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::surface::p6::COINCIDENT_TANGENT_SINE;

use super::p1::proto::{are_connected, can_imprint, find_position_from_pcs, topo_dimension};
use super::p1::DeclaredContact;
use super::p1::EdgeDefId;
use super::p1::ProtoEdgeId;
use super::p1::ProtoFaceId;
use super::p1::ProtoVertexId;
use super::p1::VertexDefId;

const OP: &str = "topology::proto_topology::p3";
pub const OP_RESOLVE_OVERLAPPING: &str =
    "topology::proto_topology::p3::resolve_overlapping_proto_edges";
/// Overlapping proto edge groups one
/// [`ProtoTopologyManager::resolve_overlapping_proto_edges`] may replace beyond
/// [`OVERLAP_GROUPS_PER_PROTO_EDGE`] per proto edge it starts with (not upstream; see
/// the module deviations, HANG-51).
pub const MAX_OVERLAP_GROUPS_BASE: usize = 64;

/// Overlapping proto edge groups one
/// [`ProtoTopologyManager::resolve_overlapping_proto_edges`] may replace per proto edge
/// it starts with, on top of [`MAX_OVERLAP_GROUPS_BASE`] (each group holds at least two
/// proto edges, so a call that does not cycle replaces groups in proportion to its
/// proto edges).
pub const OVERLAP_GROUPS_PER_PROTO_EDGE: usize = 4;
pub const OP_ED_SPLIT: &str = "topology::proto_topology::p3::edge_definition_split";
pub const OP_SPLIT_INT: &str = "topology::proto_topology::p3::split_intersecting_proto_edges";

/// The handle the curve intersections name (only the solution values are used).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveHandle(Extent1d);

impl SolutionObject for CurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.0)
    }
}

/// A dereference of a null pointer or a deleted object upstream (undefined behaviour).
pub const fn dangling(reason: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation: OP,
        reason,
    }
}

/// The outcome of a status upstream ignores: the value, `None` for a failure other than
/// the errors that cannot be ignored here (unported callees, undefined behaviour).
pub fn ignore_soft<T>(r: Result<T>) -> Result<Option<T>> {
    Ok(split_soft(r)?.ok())
}

/// [`ignore_soft`] that keeps the status it would ignore: the errors that cannot be
/// ignored propagate, any other comes back as the inner `Err`.
pub fn split_soft<T>(r: Result<T>) -> Result<core::result::Result<T, SolidError>> {
    match r {
        Ok(v) => Ok(Ok(v)),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }
            | SolidError::InvalidInput { .. }
            | SolidError::PortInvariant { .. }),
        ) => Err(e),
        Err(e) => Ok(Err(e)),
    }
}

/// `SM_CAST_PTR(<kind>, obj)` for a topology kind.
pub fn as_kind<O: ClassObject + 'static>(o: Option<O>, kind: ClassObjectKind) -> Option<O> {
    o.filter(|o| o.class_kind() == kind)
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

/// The curve behind `o` (a `NULL` dereference upstream for none).
pub fn curve_of<O: Copy>(geometry: &impl ClassGeometry<O>, o: Option<O>) -> Result<&Curve> {
    // Rattle port: a `match` in place of a closure, whose proof would need a bound on the lifetime of `geometry`.
    let curve = match o {
        Some(o) => geometry.curve(o),
        None => None,
    };
    curve.ok_or(dangling("curve handle is null or unknown"))
}

/// A provably enclosing axis-aligned bounding box of `curve` over `dom`, or `None` when
/// the curve kind has no certified box or the box is undefined/non-finite (not upstream).
pub fn curve_conservative_box(k: &Kernel, curve: &Curve, dom: &Extent1d) -> Result<Option<Extent3d>> {
    let Some(Some(b)) = ignore_soft(curve.certified_bounding_box(k, dom))? else {
        return Ok(None);
    };
    let finite = |p: Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    if b.is_defined() && !b.has_negative_volume() && finite(b.min()) && finite(b.max()) {
        Ok(Some(b))
    } else {
        Ok(None)
    }
}

/// `FindOrCreateProtoEdge`'s quits once both end proto vertices are made: the interval's
/// middle does not classify to imprintable topology in both B-reps, or classifies to a
/// vertex in either (the source faces meet at a single vertex), or the interval is
/// degenerate within `tol` ([B488]). Such an interval makes no proto edge.
pub fn interval_makes_no_edge<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    cc_curve: Option<O>,
    tol: f64,
    this_ivl: &Extent1d,
    ci1: &CurveInterval<O>,
    ci2: &CurveInterval<O>,
) -> Result<bool> {
    if !can_imprint(ci1.mid.point_class()) || !can_imprint(ci2.mid.point_class()) {
        return Ok(true);
    }
    if ci1.mid.point_class() == PointClassType::Vertex
        || ci2.mid.point_class() == PointClassType::Vertex
    {
        return Ok(true);
    }
    curve_of(geometry, cc_curve)?.is_degenerate(k, tol, Some(this_ivl))
}

// ---- callees not ported yet ----------------------------------------------------------

/// `SmCurveClassification(pCurve, interval, NULL, tol)` (the remaining arguments default:
/// no interval storage, the curve not owned and current, no surfaces).
pub fn new_curve_classification<O: ClassObject + 'static>(
    k: &Kernel,
    curve: O,
    interval: Extent1d,
    tol: f64,
) -> Result<CurveClassification<O>> {
    CurveClassification::with_curve(
        k,
        &ClassificationInit {
            curve: Some(curve),
            interval,
            uv_curve: None,
            src_zone_tol_3d: zone_tol3d(k, tol),
            opt_data_size: 0,
            is_curve_owned: false,
            is_curve_current: true,
            surface1: None,
            surface2: None,
            uv_curve2: None,
            ti: None,
        },
    )
}

/// The B-rep edit [`ProtoTopologyManager::glue_coincident_brep_vertices`] (and the
/// topology intersector) make on the B-reps behind the handles, implemented by their
/// owner with the mutable arenas (`topology::brep::p5`).
pub trait BrepGlue<O> {
    /// `SmBrep::GlueVertices(pV1, pV2, pOptWireEdgesInBrep)` of `brep`;
    /// `opt_wire_edges_in_brep` is `pOptWireEdgesInBrep` (`NULL` by default: every
    /// shell edge is checked).
    ///
    /// # Errors
    ///
    /// Those of `topology::brep::p5::glue_vertices`; [`SolidError::InvalidInput`] for
    /// handles that name no vertex (or edge) of `brep`.
    fn glue_vertices(
        &mut self,
        k: &mut Kernel,
        brep: O,
        v1: O,
        v2: O,
        opt_wire_edges_in_brep: Option<&[O]>,
    ) -> Result<()>;
    /// `SmBrep::DeleteEdge(pEdge)` of `brep` (`pOptSurfaceToKeep = NULL`;
    /// `topology::brep::p4::delete_edge`).
    ///
    /// # Errors
    ///
    /// Those of `topology::brep::p4::delete_edge`; [`SolidError::InvalidInput`] for a
    /// handle that names no edge of `brep`.
    fn delete_edge(&mut self, k: &mut Kernel, brep: O, edge: O) -> Result<()>;
}

/// What the manager's topology intersector (`m_pTI`) provides to
/// [`ProtoTopologyManager::glue_coincident_brep_vertices`]: `GetOtherMate` and
/// `RemoveRelationship` (implemented by
/// `boolean::topology_intersector::p2::MapMates` over the intersector's maps).
pub trait Mates<O> {
    /// `SmTopologyIntersector::GetOtherMate(pBrepEntity)`.
    fn other_mate(&self, brep_entity: O) -> Option<O>;
    /// `SmTopologyIntersector::RemoveRelationship(pBrepEntity, pOtherEntity)`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the two are not a mated pair.
    fn remove_relationship(&mut self, brep_entity: O, other_entity: O) -> Result<()>;
}

/// An intersector without relationships: no object has a mate.
#[derive(Debug, Clone, Copy, Default)]
pub struct NoMates;

impl<O> Mates<O> for NoMates {
    fn other_mate(&self, _brep_entity: O) -> Option<O> {
        None
    }

    fn remove_relationship(&mut self, _brep_entity: O, _other_entity: O) -> Result<()> {
        Err(SolidError::topology(
            "topology::proto_topology::p3::remove_relationship",
            TopologyFailure::NotAMatedPair,
        ))
    }
}

/// The dimension `sm_TopoDimension` returns, as the `ULONG` upstream stores it
/// (`-1` wraps to a huge value).
pub fn dimension<O: ClassObject + 'static>(topo: Option<O>) -> Result<u64> {
    let t = topo.ok_or(dangling("source topology is null"))?;
    let d = topo_dimension(t);
    Ok(u64::try_from(d).unwrap_or(u64::MAX))
}

/// Not upstream: whether the vertex handle `v` names a vertex that ends a seam edge
/// ([`crate::topology::vertex::ends_seam_edge`]); `false` for a handle the adapter cannot
/// resolve.
///
/// # Errors
///
/// Those of [`crate::topology::vertex::ends_seam_edge`].
pub fn ends_seam<O: Copy>(brep: &impl ClassGeometry<O>, v: O) -> Result<bool> {
    match brep.topology_entity(v) {
        Some((b, EntityRef::Vertex(id))) => crate::topology::vertex::ends_seam_edge(b, id),
        _ => Ok(false),
    }
}

/// `sDeletedVertices[jj] = vertex`.
pub fn set_slot<O: Copy>(list: &mut [Option<O>], index: usize, vertex: O) {
    if let Some(slot) = list.get_mut(index) {
        *slot = Some(vertex);
    }
}

/// Most times [`edge_piece_in_face_band`] halves a part of an edge piece to prove it inside a
/// face's band (parts down to 1/1024 of the piece); a bound of the port.
pub const MAX_CROSSING_HALVINGS: u32 = 10;

/// The most a local tolerance may be, in zone tolerances of its body: the ratio the pointer
/// check holds an edge's and a face's tolerance to (`topology/brep/validation/pointers.rs`;
/// `docs/validity-and-tolerances.md` §5.1).
pub const LOCAL_TOLERANCE_RATIO: f64 = 1000.0;

/// Not upstream: moves `pc1` and `pc2`, a point classified onto an edge of each B-rep, to
/// where those two edges touch when they are circles in one plane that the contact rule
/// takes for touching (`circle_coplanar_circle_intersect_in_contact` at `contact_tol_3d`,
/// as the edge/curve intersections of the boolean read them), or (#15049) a circle and a
/// line in its plane a hair inside it ([`line_touch`]) or meeting it at one point near which
/// the surface intersection put its touch ([`meeting_beside`], only with `beside`: a point
/// with no curve through it), and the touching point lies on both edges within their
/// intersection tolerance. Any other pair is left as it is.
///
/// # Errors
///
/// Those of the circles' intersection; an unported or cancelled drop of the touching point.
pub fn touch_of_edges<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    pc1: &mut PointClassification<O>,
    pc2: &mut PointClassification<O>,
    beside: bool,
) -> Result<()> {
    if pc1.point_class() != PointClassType::Edge || pc2.point_class() != PointClassType::Edge {
        return Ok(());
    }
    // an edge's curve and interval
    let edge_curve = |pc: &PointClassification<O>| -> Result<Option<(&Curve, Extent1d)>> {
        let Some((b, EntityRef::Edge(e))) = pc.object().and_then(|o| geometry.topology_entity(o))
        else {
            return Ok(None);
        };
        let rec = b.edge(e)?;
        Ok(rec.curve.as_ref().map(|c| (c, rec.interval)))
    };
    let (Some((curve1, ivl1)), Some((curve2, ivl2))) = (edge_curve(pc1)?, edge_curve(pc2)?) else {
        return Ok(());
    };
    let tol = xsect_tol_3d_from_zones(
        k,
        pc1.obj_zone_tol_3d(k, geometry)?,
        pc2.obj_zone_tol_3d(k, geometry)?,
    );
    let touch = match (curve1.kind(), curve2.kind()) {
        (CurveKind::Ellipse(a), CurveKind::Ellipse(b)) if a.is_circle() && b.is_circle() => {
            let (pa, pb) = (a.position(), b.position());
            let (c1, n1, r1) = (pa.origin(), pa.z_axis(), a.x_radius());
            let (c2, n2, r2) = (pb.origin(), pb.z_axis(), b.x_radius());
            // one plane: parallel normals (the angle test of the circles' own intersection)
            // and the second centre on the first plane within the tolerance
            if n1.cross(n2).length() > EFF_ZERO_SQRT || (c2 - c1).dot(n1).abs() > tol {
                return Ok(());
            }
            let CircleCircle::Tangent(touch) = circle_coplanar_circle_intersect_in_contact(
                n1,
                c1,
                r1,
                c2,
                r2,
                tol,
                contact_tol_3d(k),
            )?
            else {
                return Ok(());
            };
            touch
        }
        // Not upstream (#15049): a circle and a line in its plane, the line a hair inside
        // the circle, touch at one point (`Ellipse::intersect_with_line` at the contact
        // tolerance, the point moved to an end of either on the stretch between upstream's
        // two crossings), as the edge/curve intersections of the boolean read them.
        (CurveKind::Ellipse(c), CurveKind::Line(l)) if c.is_circle() => {
            match line_touch(k, (curve1, c, &ivl1), (l, &ivl2), tol)? {
                Some(p) => p,
                None if !beside => return Ok(()),
                None => match meeting_beside(
                    k,
                    geometry,
                    pc1,
                    (curve1, c, &ivl1),
                    (curve2, l, &ivl2),
                    tol,
                )? {
                    Some(p) => p,
                    None => return Ok(()),
                },
            }
        }
        (CurveKind::Line(l), CurveKind::Ellipse(c)) if c.is_circle() => {
            match line_touch(k, (curve2, c, &ivl2), (l, &ivl1), tol)? {
                Some(p) => p,
                None if !beside => return Ok(()),
                None => match meeting_beside(
                    k,
                    geometry,
                    pc1,
                    (curve2, c, &ivl2),
                    (curve1, l, &ivl1),
                    tol,
                )? {
                    Some(p) => p,
                    None => return Ok(()),
                },
            }
        }
        _ => return Ok(()),
    };
    // the touching point on both edges' arcs: dropped onto each edge's interval within
    // their tolerance (a drop that fails leaves the point where it was)
    let (mut q1, mut q2) = (*pc1, *pc2);
    for q in [&mut q1, &mut q2] {
        match q.compute_point_parameters(k, geometry, touch) {
            Ok(()) if q.deviation() <= tol => {}
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Ok(()) | Err(_) => return Ok(()),
        }
    }
    *pc1 = q1;
    *pc2 = q2;
    Ok(())
}

/// Not upstream (#15049): where the arc of `circle` over `circle_ivl` and the line `line`
/// over `line_ivl` touch by the contact rule: their one meeting at [`contact_tol_3d`]
/// (`Ellipse::intersect_with_line`, which takes a line a hair inside the circle for a touch
/// and moves it to an end of the arc or the line on the stretch between the two crossings),
/// where at zero contact they do not meet at that point (the contact rule made it). `None`
/// for a plain crossing, a line out of the circle's plane, or anything but one meeting.
///
/// # Errors
///
/// Those of the intersections and the evaluation.
fn line_touch(
    k: &Kernel,
    (circle_curve, circle, circle_ivl): (&Curve, &crate::curve::ellipse::Ellipse, &Extent1d),
    (line, line_ivl): (&crate::curve::line::Line, &Extent1d),
    tol: f64,
) -> Result<Option<Point3>> {
    let in_contact = circle.intersect_with_line::<()>(
        k,
        circle_ivl,
        line,
        line_ivl,
        tol,
        contact_tol_3d(k),
        None,
        None,
    )?;
    let [touch] = in_contact.solutions[..] else {
        return Ok(None);
    };
    if touch.solution_type != SolutionType::SingleValue {
        return Ok(None);
    }
    // the contact rule made it: at zero contact the two cross elsewhere, twice or not at all
    let point = circle_curve.evaluate_point(k, touch.start.param(0)?)?;
    let plain =
        circle.intersect_with_line::<()>(k, circle_ivl, line, line_ivl, tol, 0.0, None, None)?;
    if let [crossing] = plain.solutions[..] {
        if circle_curve
            .evaluate_point(k, crossing.start.param(0)?)?
            .distance(point)
            <= tol
        {
            return Ok(None);
        }
    }
    Ok(Some(point))
}

/// Not upstream (#15049): where a point `pc` classified onto a circle edge and onto a line
/// edge in its plane stands for their one meeting. The surface intersection of two faces
/// tangent at a corner finds their touch wherever the rounding of the faces puts it inside
/// the band in which the two edges at that corner lie within the tolerance of each other
/// (√(2rτ) long for the circle's radius r: a cusp's arc running tangentially into its line,
/// swept onto the line's face, touched it 1.5e-4 from the corner, and the line edge was split
/// there while the arc was not). Where the two edges meet at one point by the contact rule
/// ([`Ellipse::intersect_with_line`](crate::curve::ellipse::Ellipse::intersect_with_line) at
/// [`contact_tol_3d`], as [`line_touch`] reads it), that meeting lies farther than `tol` from
/// the point, but within a thousand times it, and the point and the meeting both lie within `tol` of both edges and the whole straight
/// stretch between them lies within `tol` of both (the edges within the tolerance of each
/// other all along it, as the cap rule reads a band, docs/booleans.md §6), the point is that
/// meeting. The stretch is enclosed, not sampled: the distance to a line is convex, so its two
/// ends bound it; for the circle [`stretch_within_circle`] bounds the out-of-plane and the
/// radial deviation over the stretch in outward-rounded intervals. `None` otherwise, or when a point cannot be read or dropped.
///
/// # Errors
///
/// Those of the intersection; an unported or cancelled evaluation or drop.
fn meeting_beside<O: ClassObject + 'static>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    pc: &PointClassification<O>,
    (circle_curve, circle, circle_ivl): (&Curve, &crate::curve::ellipse::Ellipse, &Extent1d),
    (line_curve, line, line_ivl): (&Curve, &crate::curve::line::Line, &Extent1d),
    tol: f64,
) -> Result<Option<Point3>> {
    let at = match pc.find_obj_point_3d(k, geometry) {
        Ok(p) => p,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    let meetings = circle.intersect_with_line::<()>(
        k,
        circle_ivl,
        line,
        line_ivl,
        tol,
        contact_tol_3d(k),
        None,
        None,
    )?;
    let [meeting] = meetings.solutions[..] else {
        return Ok(None);
    };
    if meeting.solution_type != SolutionType::SingleValue {
        return Ok(None);
    }
    let meeting = circle_curve.evaluate_point(k, meeting.start.param(0)?)?;
    let apart = meeting.distance(at);
    // (a NaN distance refuses: every comparison below is false for it)
    let within = apart > tol && apart <= 1000.0 * tol;
    if !within {
        return Ok(None);
    }
    for point in [at, meeting] {
        for (curve, interval) in [(circle_curve, circle_ivl), (line_curve, line_ivl)] {
            let near = match curve.drop_point(
                k,
                interval,
                point,
                None,
                0.0,
                None,
                SolverOperation::Minimize,
            ) {
                Ok(near) => near,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(None),
            };
            let on = near.success && near.distance <= tol;
            if !on {
                return Ok(None);
            }
        }
    }
    if !stretch_within_circle(circle, meeting, at, tol) {
        return Ok(None);
    }
    Ok(Some(meeting))
}

/// Not upstream (#15049): whether every point of the straight stretch from `from` to `to`
/// lies within `tol` of the full circle `circle`, by enclosure: the out-of-plane distance is
/// linear along the stretch and the in-plane distance from the centre convex, so over the
/// stretch the out-of-plane distance is at most that at an end, the radius exceeds the
/// radius of the circle at most as at an end, and falls short of it at most by the least
/// in-plane distance from the centre to the stretch's line (taken only where the foot of
/// the perpendicular may lie on the stretch). The distance to the circle is then at most
/// the hypotenuse of the two worst deviations. All in outward-rounded intervals; `false` for
/// anything not finite or a stretch with no in-plane extent.
pub fn stretch_within_circle(
    circle: &crate::curve::ellipse::Ellipse,
    from: Point3,
    to: Point3,
    tol: f64,
) -> bool {
    use crate::blend::fillet_section::interval::Ivl;
    use crate::geom::interval_vector::{dot, norm, square, unit};
    let xyz = |p: Point3| [Ivl::from(p.x), Ivl::from(p.y), Ivl::from(p.z)];
    let sub = |[ax, ay, az]: [Ivl; 3], [bx, by, bz]: [Ivl; 3]| [ax - bx, ay - by, az - bz];
    let position = circle.position();
    let Some(axis) = unit(xyz(position.z_axis())) else {
        return false;
    };
    let centre = xyz(position.origin());
    let radius = Ivl::from(circle.x_radius());
    // an end's out-of-plane height, in-plane vector from the centre and its length
    let end = |p: Point3| {
        let w = sub(xyz(p), centre);
        let height = dot(w, axis);
        let flat = sub(w, axis.map(|v| v * height));
        (height, flat, norm(flat))
    };
    let (height_from, flat_from, rho_from) = end(from);
    let (height_to, flat_to, rho_to) = end(to);
    let run = sub(flat_to, flat_from);
    let run_sq = dot(run, run);
    if !run_sq.is_finite() || run_sq.lo <= 0.0 {
        return false;
    }
    let along = dot(flat_from, run);
    let foot = (Ivl::from(0.0) - along) / run_sq;
    let mut least = rho_from.lo.min(rho_to.lo);
    if foot.hi > 0.0 && foot.lo < 1.0 {
        let nearest = (dot(flat_from, flat_from) - along * along / run_sq).sqrt();
        least = least.min(nearest.lo);
    }
    let over = (rho_from - radius).hi.max((rho_to - radius).hi).max(0.0);
    let under = (radius - Ivl::from(least)).hi.max(0.0);
    let rise = Ivl::from(height_from.mag().max(height_to.mag()));
    let dev = Ivl::from(over.max(under));
    let worst = square(rise) + square(dev);
    let limit = Ivl::from(tol) * Ivl::from(tol);
    worst.is_finite() && limit.is_finite() && worst.hi <= limit.lo
}
