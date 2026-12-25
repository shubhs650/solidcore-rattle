// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::nx1_end` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
pub mod reach;

use std::collections::BTreeMap;

use super::shape_not_built;
use crate::blend::fillet_cliff_overflow::continued_surface;
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_executive::session::FilletBody;
use crate::blend::fillet_executive::session::FilletObject;
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletGeomId, FilletVertex,
    FilletVertexType,
};
use crate::blend::fillet_tangent_rollover::planar_section;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, CornerInput, CornerShape, CornerStep};
use crate::error::{EntityRef, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{BrepFaceServices, FaceCaches};
use crate::surface::implicit::{lies_on, Implicit};
use crate::surface::procedural_blend::exact::revolved_circle_torus;
use crate::surface::side::BoxSide;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge;
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, Vertex, VertexId};

pub const OP: &str = "blend::fillet_corner::topology::make_nx1_corner_topology";

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Where a chamfer that runs on into its end face cannot end there, at `step`
/// ([`BlendFailure::CornerUnbuildable`]).
#[track_caller]
pub fn run_into(step: CornerStep) -> SolidError {
    SolidError::blend(OP, BlendFailure::CornerUnbuildable(step))
}

/// The edge `edge` has no vertex at an end ([`CornerInput::EdgeWithoutVertex`]).
#[track_caller]
pub fn without_vertex(edge: EdgeId) -> SolidError {
    super::corner_input(
        OP,
        CornerInput::EdgeWithoutVertex,
        Some(EntityRef::Edge(edge)),
        SM_ERR_NULL_POINTER,
    )
}

/// The edge of the edge use `edgeuse` ([`BlendFailure::EdgeUseWithoutEdge`] where it has none).
pub fn edge_of(b: &Brep, edgeuse: EdgeuseId) -> Result<EdgeId> {
    eu1::edge(b, edgeuse)?.ok_or_else(|| {
        SolidError::blend_at(
            OP,
            BlendFailure::EdgeUseWithoutEdge,
            EntityRef::Edgeuse(edgeuse),
        )
    })
}

pub fn need<T>(value: Option<T>, reason: &'static str) -> Result<T> {
    value.ok_or_else(|| invalid(reason))
}

/// A cylindrical wall keeps its circular sections when an end cap extends it.
/// Recognise rational cylinders too, but certify the entire net before choosing
/// natural continuation. Keep the original parametrisation for the cap's trims.
pub fn cylindrical_end_wall(k: &Kernel, surface: &Surface) -> Result<bool> {
    optional_cylinder_proof(cylindrical_end_wall_proof(k, surface))
}

pub fn optional_cylinder_proof(proof: Result<bool>) -> Result<bool> {
    match proof {
        Err(error) if error.is_cancelled() => Err(error),
        // Recognition is optional evidence for Natural, not a new refusal.
        Err(_) => Ok(false),
        answer => answer,
    }
}

fn cylindrical_end_wall_proof(k: &Kernel, surface: &Surface) -> Result<bool> {
    match surface.kind() {
        SurfaceKind::Cone(cone) => Ok(cone.is_cylinder()),
        SurfaceKind::BSpline(net) => {
            let Some(analytic) = net.recognised_analytic(k)? else {
                return Ok(false);
            };
            let SurfaceKind::Cone(cone) = analytic.kind() else {
                return Ok(false);
            };
            if !cone.is_cylinder() {
                return Ok(false);
            }
            let frame = cone.rev().position();
            lies_on(
                net,
                &Implicit::Cone {
                    origin: frame.origin(),
                    axis: frame.z_axis(),
                    radius: cone.radius(0.0),
                    tan_angle: 0.0,
                },
            )
        }
        _ => Ok(false),
    }
}

/// A tangent end's rail can cross a natural boundary beyond the seam's trim.
/// Continue parallel to that boundary, on which the rib starts.
pub fn tangent_end_extension_sides(
    k: &Kernel,
    target: &Brep,
    surface: &Surface,
    face: FaceId,
    seam: EdgeId,
) -> Result<&'static [BoxSide]> {
    let Some(use_) = edge::edgeuse_of_face(target, seam, Some(face))? else {
        return Ok(&BoxSide::ALL);
    };
    let Some(trim) = eu1::uv_trim_curve_pointer(target, use_)? else {
        return Ok(&BoxSide::ALL);
    };
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let along: &[BoxSide] = match constant_trim_coordinates(trim)? {
        (None, Some(v)) if v == domain.min().y || v == domain.max().y => {
            &[BoxSide::UMin, BoxSide::UMax]
        }
        (Some(u), None) if u == domain.min().x || u == domain.max().x => {
            &[BoxSide::VMin, BoxSide::VMax]
        }
        _ => return Ok(&BoxSide::ALL),
    };
    let Some((centre, axis, major, minor)) = revolved_circle_torus(surface)? else {
        return Ok(&BoxSide::ALL);
    };
    let Some(net) = crate::blend::fillet_section::station::as_b_spline(k, surface)? else {
        return Ok(&BoxSide::ALL);
    };
    if lies_on(
        &net,
        &Implicit::Torus {
            centre,
            axis,
            major,
            minor,
        },
    )? {
        Ok(along)
    } else {
        Ok(&BoxSide::ALL)
    }
}

pub fn constant_trim_coordinates(trim: &Curve) -> Result<(Option<f64>, Option<f64>)> {
    // A coordinate is constant only when its affine coefficient vanishes or
    // both poles of a polynomial segment store that same coordinate.
    Ok(match trim.kind() {
        CurveKind::Line(line) => {
            let p = line.line_point();
            let d = line.line_vector();
            let scale = line.line_scale();
            if ![p.x, p.y, d.x, d.y, scale].into_iter().all(f64::is_finite) || scale == 0.0 {
                return Ok((None, None));
            }
            ((d.x == 0.0).then_some(p.x), (d.y == 0.0).then_some(p.y))
        }
        CurveKind::BSpline(curve) if curve.degree()? == 1 => {
            let [a, b] = curve.control_points()? else {
                return Ok((None, None));
            };
            if a.w != crate::nurbs::math::NOW
                || b.w != crate::nurbs::math::NOW
                || ![a.x, a.y, b.x, b.y].into_iter().all(f64::is_finite)
            {
                return Ok((None, None));
            }
            ((a.x == b.x).then_some(a.x), (a.y == b.y).then_some(a.y))
        }
        _ => (None, None),
    })
}

/// A sharp planar cap at the band's other end provides its own end surface.
/// Both side edges must lead directly to that plane at a three-face vertex.
pub fn opposite_end_has_own_plane(
    k: &Kernel,
    target: &mut Brep,
    filleted: EdgeuseId,
    vertex: VertexId,
    angle: f64,
) -> Result<bool> {
    let Some(edge) = eu1::edge(target, filleted)? else {
        return Ok(false);
    };
    let far = match edge::start_end_vertices(target, edge)? {
        (Some(a), Some(b)) if a == vertex && b != vertex => b,
        (Some(a), Some(b)) if b == vertex && a != vertex => a,
        _ => return Ok(false),
    };
    let Some(across) = eu1::radial(target, filleted)? else {
        return Ok(false);
    };
    let (Some(a), Some(b)) = (
        eu1::corner_mate_edgeuse(target, filleted, Some(far))?,
        eu1::corner_mate_edgeuse(target, across, Some(far))?,
    ) else {
        return Ok(false);
    };
    let Some(cap) = face_by_two_edgeuses(target, Some(a), Some(b), None)? else {
        return Ok(false);
    };
    if eu1::face(target, filleted)? == Some(cap)
        || eu1::face(target, across)? == Some(cap)
        || !target
            .face(cap)?
            .surface
            .as_ref()
            .is_some_and(|s| matches!(s.kind(), SurfaceKind::Plane(_)))
    {
        return Ok(false);
    }
    Ok(
        !super::check_tangential_edgeuse_at_vertex(k, target, a, far, angle)?
            && !super::check_tangential_edgeuse_at_vertex(k, target, b, far, angle)?,
    )
}

/// Whether the surface of `side`'s face holds the whole edge of `other` within `tol_3d`
/// (the surface's coincidence check, as the gap check runs it on the end face's extension).
///
/// # Errors
/// [`SolidError::InvalidInput`] for an edge use without face, surface, edge or curve; those
/// of the coincidence check.
pub fn face_holds_edge(
    k: &Kernel,
    target: &mut Brep,
    side: EdgeuseId,
    other: EdgeuseId,
    tol_3d: f64,
) -> Result<bool> {
    let face = need(eu1::face(target, side)?, "side edge use without face")?;
    let surface = need(
        crate::topology::face::p2::surface(target, face)?,
        "side face without surface",
    )?
    .clone_for_evaluation()?;
    let other_edge = need(eu1::edge(target, other)?, "side edge use without edge")?;
    let curve = need(edge::curve(target, other_edge)?, "side edge without curve")?
        .clone_for_evaluation()?;
    let interval = edge::interval(target, other_edge)?;
    // the face's own surface: its trimmed-surface services come from the B-rep
    let mut services = BrepFaceServices::with_caches(target, FaceCaches::new());
    Ok(surface
        .simple_coincidence_checker_with_context(
            k,
            &surface.natural_uv_domain_with_nurb(k)?,
            &curve,
            &interval,
            tol_3d,
            false,
            [
                Some(CacheObject::Curve(other_edge)),
                Some(CacheObject::Surface(face)),
            ],
            None,
            &mut services,
        )?
        .is_some())
}

/// Whether the surface of `side`'s face, continued as itself as far as the edge of `other`
/// reaches ([`continued_surface`]: over its own domain where that holds the edge, a cylinder,
/// cone, sphere or torus continued exactly), holds that whole edge within `tol_3d` (the
/// surface's coincidence check, as [`face_holds_edge`] runs it on the face's own domain). A
/// surface that does not continue exactly as far as the edge does not hold it.
///
/// # Errors
/// [`SolidError::InvalidInput`] for an edge use without face, edge or curve; those of the
/// continuation and of the coincidence check.
pub(super) fn continued_face_holds_edge(
    k: &Kernel,
    target: &Brep,
    side: EdgeuseId,
    other: EdgeuseId,
    tol_3d: f64,
) -> Result<bool> {
    let face = need(eu1::face(target, side)?, "side edge use without face")?;
    let other_edge = need(eu1::edge(target, other)?, "side edge use without edge")?;
    let curve = need(edge::curve(target, other_edge)?, "side edge without curve")?
        .clone_for_evaluation()?;
    let interval = edge::interval(target, other_edge)?;
    // the continuation reaches the edge's ends and middle; the check below is over all of it
    let mut reach = Vec::new();
    for at in [0.0, 0.5, 1.0] {
        reach.push(curve.evaluate_point(k, interval.evaluate(at))?);
    }
    let continued = continued_surface(k, target, face, &reach, tol_3d)?;
    if !continued.exact || continued.gap > tol_3d {
        return Ok(false);
    }
    let surface = continued.surface;
    Ok(surface
        .simple_coincidence_checker::<crate::surface::surface::p4::NoObject>(
            k,
            &surface.natural_uv_domain_with_nurb(k)?,
            &curve,
            &interval,
            tol_3d,
            false,
            [None, None],
        )?
        .is_some())
}

/// Whether the edge of `other` leaves `vertex` in the tangent plane of `side`'s face there:
/// square to that face's normal at the vertex (read on `side` at its edge's end there) within
/// `ang_tol_deg`. The end cap's edge along `other` runs from the vertex to the rail's end on
/// it, so the cap can lie on that face's surface only if this holds. An edge that does not end
/// at the vertex, a zero tangent and a failed evaluation answer `false`; of a closed edge, the
/// tangent and the face's normal are read at its start. The normal is read without building a
/// UV trim curve (`use_3d_only`), so the test leaves `target` as it was.
///
/// # Errors
/// `Unported` and a cancellation; any other failure answers `false`.
pub fn edge_leaves_in_face(
    k: &Kernel,
    target: &mut Brep,
    side: EdgeuseId,
    other: EdgeuseId,
    vertex: VertexId,
    ang_tol_deg: f64,
) -> Result<bool> {
    super::or_false((|| {
        let side_edge = need(eu1::edge(target, side)?, "side edge use without edge")?;
        let other_edge = need(eu1::edge(target, other)?, "side edge use without edge")?;
        let Some(leaving) = tangent_leaving(k, target, other_edge, vertex)? else {
            return Ok(false);
        };
        let interval = edge::interval(target, side_edge)?;
        let t = if edge::start_vertex(target, side_edge)? == Some(vertex) {
            interval.min()
        } else if edge::end_vertex(target, side_edge)? == Some(vertex) {
            interval.max()
        } else {
            return Ok(false);
        };
        let options = eu3::BinormalOptions::default();
        let normal = eu3::evaluate_binormal(k, target, side, t, true, &options)?.face_normal;
        Ok(normal.is_perpendicular_to(leaving, ang_tol_deg))
    })())
}

/// Not upstream (solidcore-native, [`crate::blend::fillet_tangent_rollover`]): where a rail
/// rolled over a smooth edge T of its face S onto the face X beyond ends, when the side edge E
/// at the corner's vertex (between S and the end face P) reaches T's vertex and the edge N there
/// between X and P turns back along E (a boss standing taller than the end face, whose foot runs
/// round the boss away from the rail). The end face's surface meets X along N's curve continued
/// back past that vertex, and the rail ends there, inside X: the cap's edge runs from the rail's
/// end along that continuation to the vertex, then along E.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TurnedBack {
    /// T's vertex at E's far end, where N starts.
    pub far: VertexId,
    /// N, the edge between X and the end face that turns back at `far`.
    pub edge: EdgeId,
    /// X, the face the rail rolled onto.
    pub face: FaceId,
}

/// [`TurnedBack`] for the rail rolled onto `rolled` whose corner side edge use is `side` at the
/// corner's vertex `vertex`: `None` unless E's far vertex holds a smooth edge (within
/// `tangency_tol_rad`) between E's other face and `rolled`, and an edge between `rolled` and
/// the face of E it shares whose tangent leaving that vertex points back along E's arriving
/// tangent, nearer antiparallel to it than square (`turns_back`; at an exactly tangent T the
/// two are antiparallel, at one tangent only within the tolerance they are near it).
///
/// # Errors
/// Those of the topology walks, the evaluations and the tangency test.
pub fn rolled_rail_turns_back(
    k: &Kernel,
    target: &mut Brep,
    side: EdgeuseId,
    vertex: VertexId,
    rolled: FaceId,
    tangency_tol_rad: f64,
) -> Result<Option<TurnedBack>> {
    let Some(e) = eu1::edge(target, side)? else {
        return Ok(None);
    };
    if edge::is_closed(target, e)? {
        return Ok(None);
    }
    let (start, end) = (edge::start_vertex(target, e)?, edge::end_vertex(target, e)?);
    let (far, e_arrives_at_end) = if start == Some(vertex) {
        (end, true)
    } else if end == Some(vertex) {
        (start, false)
    } else {
        return Ok(None);
    };
    let Some(far) = far else {
        return Ok(None);
    };
    let e_faces = edge::faces(target, e, None)?;
    if e_faces.len() != 2 || e_faces.contains(&rolled) {
        return Ok(None);
    }
    let edges = crate::topology::vertex::edges(target, far, None)?;
    // T: between a face of E and `rolled`, smooth
    let mut rolled_off = None;
    for &t in &edges {
        if t == e {
            continue;
        }
        let t_faces = edge::faces(target, t, None)?;
        let Some(&s) = t_faces.iter().find(|f| e_faces.contains(f)) else {
            continue;
        };
        if !t_faces.contains(&rolled) {
            continue;
        }
        if crate::blend::fillet_solver::p1::test_manifold_tangent_rollover(
            k,
            target,
            t,
            tangency_tol_rad,
        )?
        .0
        {
            rolled_off = Some(s);
            break;
        }
    }
    let Some(s) = rolled_off else {
        return Ok(None);
    };
    let Some(&p) = e_faces.iter().find(|&&f| f != s) else {
        return Ok(None);
    };
    let tangent = |edge_id: EdgeId, at_end: bool| -> Result<Vec3> {
        crate::topology::vertex::edge_end_tangent(k, target, edge_id, !at_end)
    };
    // E's tangent arriving at `far`
    let te = if e_arrives_at_end {
        tangent(e, true)?
    } else {
        -tangent(e, false)?
    };
    for &n in &edges {
        if n == e || edge::is_closed(target, n)? {
            continue;
        }
        let n_faces = edge::faces(target, n, None)?;
        if !(n_faces.contains(&rolled) && n_faces.contains(&p)) {
            continue;
        }
        // N's tangent leaving `far`
        let Some(tn) = tangent_leaving(k, target, n, far)? else {
            continue;
        };
        if turns_back(te, tn) {
            return Ok(Some(TurnedBack {
                far,
                edge: n,
                face: rolled,
            }));
        }
    }
    Ok(None)
}

/// The open segment from W to R on S's plane, in its own frame: `along` from W towards R,
/// `across` square to it in the plane, `length` its length, `tol` the body's tolerance.
pub struct SegmentFrame {
    pub w: Point3,
    pub along: Vec3,
    pub across: Vec3,
    pub length: f64,
    pub tol: f64,
}

impl SegmentFrame {
    /// `p` in the frame: along and across the segment from W.
    fn coords(&self, p: Point3) -> (f64, f64) {
        let v = p - self.w;
        (v.dot(self.along), v.dot(self.across))
    }
}

/// Whether the boundary edge `edge_id` of S is proved not to cross the open segment of
/// `frame` (from W, the vertex `far`, to R), with the points in `frame`'s coordinates (a
/// along, h across) and `err` the rounding of each coordinate: `gamma(16)` of the largest
/// coordinate involved (the subtraction, the three-term dot product, and the quotient by a
/// weight), plus, for a B-spline whose edge is a part of its NURB, the extraction's: its knot
/// insertions leave each homogeneous coefficient within `gamma(16 (p + 1))` of the NURB's
/// largest (as [`crate::query::distance_bound`] counts them), carried through the quotient by
/// the smallest weight less that error.
/// - An edge with no end at W must keep clear by more than the tolerance plus `err`: its
///   points (a line's ends, a B-spline's Euclidean control points, which hold its curve in
///   their hull where the weights are positive) all lie before W, all past R, or all on one
///   side of the segment's line, each by more than that.
/// - An edge with an end at W must lie in one closed half-plane of the segment's line,
///   within `err` (every point's `h >= -err`, or every point's `h <= err`): it then never
///   reaches the other side by more than `err`, so it does not cross the segment. It may
///   touch the line h = 0 (within `err`) anywhere along the segment, not only at W; touching
///   is not crossing, and that is all this proves. A line from W running along the segment's
///   line toward R (its far end within the tolerance of the line, ahead of W) lies on the
///   segment and is not clear.
///
/// A circle or another conic is checked on its exact spline form, over the same parameters. A
/// curve of another kind, a 2D or non-finite net, or a weight not proved positive is not
/// proved.
///
/// # Errors
/// Those of the topology queries, the recogniser, the extraction and the evaluations.
pub fn edge_clear_of_segment(
    k: &Kernel,
    target: &Brep,
    edge_id: EdgeId,
    far: VertexId,
    frame: &SegmentFrame,
) -> Result<bool> {
    use crate::nurbs::math::{gamma, NOW, NOZ};
    let Some(curve) = edge::curve(target, edge_id)?.cloned() else {
        return Ok(false);
    };
    let ivl = edge::interval(target, edge_id)?;
    let at_w = edge::start_vertex(target, edge_id)? == Some(far)
        || edge::end_vertex(target, edge_id)? == Some(far);
    // the extraction's error on the homogeneous coefficients, and the smallest weight
    let mut extract_err = 0.0_f64;
    let mut w_min = f64::INFINITY;
    let points: Vec<Point3> = if curve.is_line(k, 3, CURVE_TOL)?.is_some() {
        vec![
            curve.evaluate_point(k, ivl.min())?,
            curve.evaluate_point(k, ivl.max())?,
        ]
    } else {
        // a circle or another conic is checked on its exact spline form, over the same parameters
        let Some(nurb) = curve.b_spline_base().and_then(|base| base.nurb.as_ref()) else {
            return Ok(false);
        };
        let (Some(&first), Some(&last)) = (nurb.knots().first(), nurb.knots().last()) else {
            return Ok(false);
        };
        let (lo, hi) = (ivl.min(), ivl.max());
        if !(first <= lo && lo < hi && hi <= last) {
            return Ok(false);
        }
        let segment = if first < lo || hi < last {
            let largest = nurb
                .cpts()
                .iter()
                .flat_map(|c| {
                    let wt = if c.w == NOW { 1.0 } else { c.w };
                    [c.x.abs(), c.y.abs(), c.z.abs(), wt.abs()]
                })
                .fold(0.0_f64, f64::max);
            extract_err = gamma(16 * (nurb.degree() + 1)) * largest;
            nurb.extract_seg(lo, hi)?
        } else {
            nurb.clone()
        };
        let mut out = Vec::new();
        for c in segment.cpts() {
            if c.z == NOZ {
                return Ok(false);
            }
            let wt = if c.w == NOW { 1.0 } else { c.w };
            // weights proved positive keep the curve in the hull
            let finite = c.x.is_finite() && c.y.is_finite() && c.z.is_finite();
            if !(finite && crate::geom::certified::above(wt - extract_err, 0.0)) {
                return Ok(false);
            }
            w_min = w_min.min(wt);
            out.push(Point3::new(c.x / wt, c.y / wt, c.z / wt));
        }
        out
    };
    let Some(&last_point) = points.last() else {
        return Ok(false);
    };
    let size = points
        .iter()
        .chain(std::iter::once(&frame.w))
        .flat_map(|p| [p.x.abs(), p.y.abs(), p.z.abs()])
        .fold(frame.length.abs(), f64::max);
    if !size.is_finite() {
        return Ok(false);
    }
    // the extraction's error carried through the quotient by a weight (as
    // `RailPiece::ball` widens it), then the frame's own rounding
    let carried = if extract_err > 0.0 {
        extract_err * (1.0 + size) / (w_min - extract_err)
    } else {
        0.0
    };
    let err = gamma(16) * size + carried;
    if !err.is_finite() {
        return Ok(false);
    }
    let coords: Vec<(f64, f64)> = points.iter().map(|&p| frame.coords(p)).collect();
    let clear = frame.tol + err;
    if at_w {
        if curve.is_line(k, 3, CURVE_TOL)?.is_some() {
            // the line's end away from W
            let first_point = points.first().copied().unwrap_or(last_point);
            let away = if first_point.distance(frame.w) > last_point.distance(frame.w) {
                first_point
            } else {
                last_point
            };
            let (a, h) = frame.coords(away);
            if !(a.is_finite() && h.is_finite()) {
                return Ok(false);
            }
            // along the segment's line, ahead of W: on the segment
            if h.abs() <= clear && a > 0.0 {
                return Ok(false);
            }
            return Ok(true);
        }
        let above = coords.iter().all(|&(_, h)| h >= -err);
        let below = coords.iter().all(|&(_, h)| h <= err);
        return Ok(above || below);
    }
    let all = |f: &dyn Fn(f64, f64) -> bool| coords.iter().all(|&(a, h)| f(a, h));
    Ok(all(&|a, _| a < -clear)
        || all(&|a, _| a > frame.length + clear)
        || all(&|_, h| h > clear)
        || all(&|_, h| h < -clear))
}

/// The tolerance [`rail_passes_side_edge_end`] recognises a side edge's curve as a line
/// within, as [`crate::blend::fillet_tangent_rollover`] recognises the filleted edge's.
pub const CURVE_TOL: f64 = 1.0e-8;

/// The sine squared below which [`rail_passes_side_edge_end`] takes the rail and the side edge
/// as parallel (no crossing).
pub const DIR_TOL: f64 = 1.0e-9;

/// Not upstream (solidcore-native, [`TurnedBack`]): whether N's tangent `tn` leaving T's vertex
/// points back along E's tangent `te` arriving there: within 45 degrees of antiparallel
/// ([`TURNED_BACK_COS`]), `te·tn <= -cos(45°) |te| |tn|`, and at a negative dot product. A
/// tangent only past square to E is not turned back. A zero vector, and NaN, do not turn back:
/// every comparison with NaN fails.
///
/// Why 45 degrees, and not the tangency tolerance: E and N lie on P∩S and P∩X, so they run
/// along `nP × nS` and `nP × nX` (n the surfaces' normals at the vertex). T is smooth when nX
/// lies within δ (the tangency tolerance) of nS, and the angle β between the two lines in P is
/// then the angle between the projections of nS and nX onto P. With φ the angle between nP
/// and nS, the worst direction of the offset (part square to the nP, nS plane, part tilted
/// towards nP, which also shrinks the projection) gives
/// `tan β = sin δ / sqrt(sin²φ cos²δ - cos²φ sin²δ)`, so β can exceed δ many times over where
/// P meets S at a shallow angle (δ 0.02, φ 20°: β 0.0585). A turned-back N lies at β from
/// antiparallel and a continuing one at β from parallel, so the classes divide at square;
/// 45 degrees is the line midway between antiparallel and square, which every
/// tolerance-tangent input with `sin φ >= tan δ sqrt(1 + cos²φ)` (about `√2 tan δ`: φ above
/// 2.43° at δ 0.03) meets (`β <= 45°`), with the edge curves' own fitting error taken out of
/// the remaining margin. Below that, a T counted smooth may be classed not turned back: the
/// vertex then takes the type it had before the turned-back case was recognised. Rounding of
/// the dot product and the lengths (a few ulps relative) moves the decision only within
/// ~1e-15 rad of 45 degrees.
pub fn turns_back(te: Vec3, tn: Vec3) -> bool {
    let d = te.dot(tn);
    d < 0.0 && d <= -(TURNED_BACK_COS * te.length() * tn.length())
}

/// The cosine of the largest angle from antiparallel, 45 degrees (midway between antiparallel
/// and square), at which N's tangent counts as turned back along E's ([`turns_back`]).
const TURNED_BACK_COS: f64 = std::f64::consts::FRAC_1_SQRT_2;

/// Not upstream (solidcore-native, [`rail_passes_side_edge_end`]): whether N's tangent `tn`
/// leaving W does not run on along E's tangent `te` arriving there: more than 45 degrees from
/// parallel ([`TURNED_BACK_COS`]), `te·tn < cos(45°) |te| |tn|`, so turned back, square to E
/// or between. The counterpart of [`turns_back`], divided at the same 45 degrees: here only a
/// margin between an N that runs on along E (P continuing past W) and one that does not; a
/// boss's bottom edge square to E lies 45 degrees from either side of it. A zero vector, and
/// NaN, do not leave off E: the comparison fails.
pub fn leaves_off_e(te: Vec3, tn: Vec3) -> bool {
    te.dot(tn) < TURNED_BACK_COS * te.length() * tn.length()
}

/// A cylinder's axis, through `origin` along the unit `axis`, and its `radius`
/// ([`cylinder_of`]).
pub struct Cylinder {
    pub origin: Point3,
    pub axis: Vec3,
    pub radius: f64,
}

impl Cylinder {
    /// Whether every point of the segment from `a` to `b` lies on the cylinder within `tol`,
    /// in closed form: with `p` and `q` the parts of `a - origin` and `b - a` square to the
    /// axis, a point's distance from the axis is `|p + t q|` for `t` in [0, 1], convex in `t`,
    /// so it is largest at an end and smallest at the segment's nearest point to the axis
    /// (`t = -p·q / q·q`, clamped; `a` where `q` is zero, a ruling). Those three distances
    /// must lie within `tol` of the radius, less the rounding of the projections taken in the
    /// cylinder's frame (`gamma`). NaN does not: the comparisons fail.
    pub fn holds_segment(&self, a: Point3, b: Point3, tol: f64) -> bool {
        use crate::nurbs::math::gamma;
        let square = |v: Vec3| v - self.axis * v.dot(self.axis);
        let (p, q) = (square(a - self.origin), square(b - a));
        let qq = q.dot(q);
        let t = if qq > 0.0 {
            (-p.dot(q) / qq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let size = (a - self.origin).length() + (b - a).length() + self.radius;
        let slack = tol - gamma(16) * size;
        p.length() - self.radius <= slack
            && (p + q).length() - self.radius <= slack
            && self.radius - (p + q * t).length() <= slack
    }
}

/// The cylinder `surface` is (a cone of no semi-angle, `Cone::is_cylinder`), unbounded along
/// its axis; `None` for any other surface, or an axis or radius that is not a finite, nonzero
/// one.
pub fn cylinder_of(surface: &Surface) -> Option<Cylinder> {
    let SurfaceKind::Cone(cone) = surface.kind() else {
        return None;
    };
    if !cone.is_cylinder() {
        return None;
    }
    let place = cone.rev().position();
    let axis = place.z_axis().unitize().ok()?;
    let radius = cone.radius(0.0);
    (radius.is_finite() && radius > 0.0).then(|| Cylinder {
        origin: place.origin(),
        axis,
        radius,
    })
}

/// Not upstream (solidcore-native, [`TurnedBack`]): the tangent of the edge `edge` leaving its
/// end `vertex`, along its curve away from it (the curve's tangent at its start, reversed at
/// its end); `None` where `vertex` is neither end. For an open edge: a closed one leaves its
/// vertex both ways.
///
/// # Errors
/// Those of the topology walks and the evaluation.
pub fn tangent_leaving(
    k: &Kernel,
    target: &Brep,
    edge: EdgeId,
    vertex: VertexId,
) -> Result<Option<Vec3>> {
    if edge::start_vertex(target, edge)? == Some(vertex) {
        Ok(Some(crate::topology::vertex::edge_end_tangent(
            k, target, edge, true,
        )?))
    } else if edge::end_vertex(target, edge)? == Some(vertex) {
        Ok(Some(-crate::topology::vertex::edge_end_tangent(
            k, target, edge, false,
        )?))
    } else {
        Ok(None)
    }
}

/// A fillet vertex on the original vertex `tb.far` (`SM_FV_ON_VERTEX`), for a [`TurnedBack`]
/// cap edge.
pub fn turned_back_vertex(
    k: &Kernel,
    pseudo: &mut FilletBrep,
    corner: FilletCornerId,
    tb: TurnedBack,
) -> Result<VertexId> {
    let fv = pseudo.brep_mut().add_unlinked_vertex_record(Vertex {
        point: Point3::ZERO,
        tolerance: 0.0,
        ..Vertex::default()
    })?;
    pseudo.insert_fillet_vertex(fv, FilletVertex::new(k, Some(corner)));
    let record = pseudo.fillet_vertex_mut(fv)?;
    record.set_point_class(PointClassType::Vertex, Some(EntityRef::Vertex(tb.far)));
    record.set_fillet_vertex_type(FilletVertexType::OnVertex);
    Ok(fv)
}

/// Whether the native cap boundary already connects the two supports at the event.
pub fn cap_boundary_vertex_exists(
    target: &Brep,
    rolled: FaceId,
    end_face: FaceId,
    point: Point3,
    tol: f64,
) -> Result<bool> {
    for boundary in crate::topology::face::p4::edges(target, rolled, None, false, None)? {
        if !edge::faces(target, boundary, None)?.contains(&end_face) {
            continue;
        }
        let (start, end) = edge::start_end_vertices(target, boundary)?;
        for vertex in [start, end].into_iter().flatten() {
            if target.vertex(vertex)?.point.distance(point) <= tol {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Two cap edges sharing the seam event. Each is intersected on its own support;
/// the original side edge identifies the end face for both requests.
#[allow(clippy::too_many_arguments)]
pub fn split_rolled_cap(
    k: &Kernel,
    pseudo: &mut FilletBrep,
    corner: FilletCornerId,
    original: EdgeId,
    ends: [VertexId; 2],
    split: (Point3, FaceId, FaceId),
    rail_at_start: bool,
) -> Result<[EdgeId; 2]> {
    let (point, old, rolled) = split;
    let middle = pseudo.brep_mut().add_unlinked_vertex_record(Vertex {
        point,
        tolerance: 0.0,
        ..Vertex::default()
    })?;
    pseudo.insert_fillet_vertex(middle, FilletVertex::new(k, Some(corner)));
    let record = pseudo.fillet_vertex_mut(middle)?;
    record.set_point_class(PointClassType::Face, Some(EntityRef::Face(old)));
    record.set_fillet_vertex_type(FilletVertexType::Precomputed);
    record.set_status(FilStatus::Processed);
    let [start, end] = ends;
    let first = pseudo.make_fillet_edge(Some(start), Some(middle), Some(corner))?;
    let second = pseudo.make_fillet_edge(Some(middle), Some(end), Some(corner))?;
    let faces = if rail_at_start {
        [rolled, old]
    } else {
        [old, rolled]
    };
    for (edge, face) in [first, second].into_iter().zip(faces) {
        let record = pseudo.fillet_edge_mut(edge)?;
        record.set_fillet_edge_type(FilletEdgeType::OnExtendEdge);
        record.set_original_edge(Some(original));
        record.set_original_face(Some(face));
    }
    Ok([first, second])
}

/// A candidate end face of an `NByOne` corner: the face across side edge use `side` (0 or 1
/// of the pair passed) from the blend.
pub struct AcrossFace {
    pub side: usize,
    pub face: FaceId,
}

/// The unit tangent of `e`'s curve at its end on `vertex`, pointing away from it.
///
/// # Errors
/// [`SolidError::InvalidInput`] for an edge without a curve; those of the evaluation.
pub fn tangent_leaving_vertex(k: &Kernel, target: &Brep, e: EdgeId, vertex: VertexId) -> Result<Vec3> {
    let curve = need(edge::curve(target, e)?, "side edge without curve")?;
    let ivl = edge::interval(target, e)?;
    let at_start = edge::start_vertex(target, e)? == Some(vertex);
    let t = if at_start { ivl.min() } else { ivl.max() };
    let d = need(
        curve.evaluate(k, t, 1, true, true)?.get(1).copied(),
        "edge without derivative",
    )?;
    let d = if at_start { d } else { -d };
    d.unitize()
}

/// Of the faces across the two side edge uses `sides` from the blend on `filleted`, at a
/// corner of four edges, the one the blended edge crosses most squarely at `vertex`. Each
/// such face holds its side edge and the corner's fourth edge (the edge between the two
/// faces), so its normal there is the cross product of their tangents. `None` where the
/// corner has not four edges, a face is missing, or a normal cannot be found.
///
/// # Errors
/// Those of the topology lookups and curve evaluations.
pub fn squarest_end_face(
    k: &Kernel,
    target: &Brep,
    filleted: EdgeuseId,
    sides: [EdgeuseId; 2],
    vertex: VertexId,
) -> Result<Option<AcrossFace>> {
    let blended = need(
        eu1::edge(target, filleted)?,
        "filleted edge use without edge",
    )?;
    let mut side_edges = [blended; 2];
    for (slot, &side) in side_edges.iter_mut().zip(sides.iter()) {
        *slot = need(eu1::edge(target, side)?, "side edge use without edge")?;
    }
    let at_vertex = crate::topology::vertex::edges(target, vertex, None)?;
    let mut rest = at_vertex
        .iter()
        .copied()
        .filter(|&e| e != blended && !side_edges.contains(&e));
    let (Some(middle), None) = (rest.next(), rest.next()) else {
        return Ok(None);
    };
    if at_vertex.len() != 4 {
        return Ok(None);
    }
    let along = tangent_leaving_vertex(k, target, blended, vertex)?;
    let t_mid = tangent_leaving_vertex(k, target, middle, vertex)?;
    let mut best: Option<(f64, AcrossFace)> = None;
    for (i, (&side, &e)) in sides.iter().zip(side_edges.iter()).enumerate() {
        let near = eu1::face(target, side)?;
        let face = if super::is_fillet_side_face(target, filleted, near)? {
            eu1::face(target, super::radial(target, side)?)?
        } else {
            near
        };
        let Some(face) = face else {
            return Ok(None);
        };
        let t_side = tangent_leaving_vertex(k, target, e, vertex)?;
        let Ok(normal) = t_side.cross(t_mid).unitize() else {
            return Ok(None);
        };
        let square = along.dot(normal).abs();
        if square.is_nan() {
            return Ok(None);
        }
        if best.as_ref().is_none_or(|(b, _)| square > *b) {
            best = Some((square, AcrossFace { side: i, face }));
        }
    }
    Ok(best.map(|(_, a)| a))
}

/// Not upstream: at a multi-neighbour end, the rail on side `pair[1]` (the other side
/// edge use) that ends where it crosses its side edge is made to end on `end_face`'s
/// extended surface instead ([`FilletVertexType::RailXExtendedEdgeuse`]) when that edge
/// leaves `vertex` off the end face's surface: its crossing is then off the end face, which
/// the cap lies on. `pair[0]` is the picked side edge use, whose edge the end face holds.
/// `vertices` holds the two rail-end vertices first, in the order of `sides`.
///
/// # Errors
/// Those of the topology lookups.
#[allow(clippy::too_many_arguments)]
pub fn rail_ends_on_end_face(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &mut FilletBrep,
    vertices: &[VertexId],
    sides: &mut [EdgeuseId; 2],
    turned_back: [Option<TurnedBack>; 2],
    pair: [EdgeuseId; 2],
    end_face: Option<FaceId>,
    filleted: EdgeuseId,
    vertex: VertexId,
    tangency_tol_radians: f64,
) -> Result<()> {
    let [pick, other] = pair;
    let Some(rail) = sides.iter().position(|&s| s == other) else {
        return Ok(());
    };
    if turned_back.get(rail).copied().flatten().is_some() {
        return Ok(());
    }
    let Some(&fv) = vertices.get(rail) else {
        return Ok(());
    };
    if pseudo.fillet_vertex(fv)?.fillet_vertex_type() != FilletVertexType::RailXEdgeuse {
        return Ok(());
    }
    // the picked edge's use on the end face, whose normal at the vertex is the end face's
    let on_end = if eu1::face(target, pick)? == end_face {
        pick
    } else {
        let across = super::radial(target, pick)?;
        if eu1::face(target, across)? != end_face {
            return Ok(());
        }
        across
    };
    let tol_deg = crate::math::rad_to_deg(tangency_tol_radians);
    if edge_leaves_in_face(k, target, on_end, other, vertex, tol_deg)? {
        return Ok(());
    }
    pseudo
        .fillet_vertex_mut(fv)?
        .set_fillet_vertex_type(FilletVertexType::RailXExtendedEdgeuse);
    // the cap's edge from the rail's end runs on the rail's face, as at a side of the
    // blend's convexity: the side's use on the blend's face
    if !super::is_fillet_side_face(target, filleted, eu1::face(target, other)?)? {
        if let Some(slot) = sides.get_mut(rail) {
            *slot = super::radial(target, other)?;
        }
    }
    Ok(())
}

/// The gap checks `SmFilletNx1Corner::MakeCornerTopology` ends with when the end face
/// of a mixed-convexity corner connects to more than the fillet surface and one other
/// face: `CalcCornerVertGeom`, `CalcCornerEdgeGeom` of the two new side edges (statuses
/// ignored) and, when the end face's extended surface was kept, its
/// `SimpleCoincidenceChecker` against the other side edge, clearing
/// `m_bExtendedSurfacePatch` when they are not coincident (not upstream: only where a cap
/// edge runs along the other side edge; the cap meets it only at the vertex otherwise,
/// solidcore#3330). The caller runs them right
/// after the topology returns, before anything else.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Nx1GapCheck {
    /// `pNewFilletEdge1` (rail-1 vertex side, along `pEU[0]`).
    pub edge1: EdgeId,
    /// `pNewFilletEdge2` (rail-2 vertex side, along `pEU[1]`).
    pub edge2: EdgeId,
    /// The end face whose new extended surface stayed in the extended-surface map
    /// (`pNewExtendSurface` not NULL), if any.
    pub extended_face: Option<FaceId>,
    /// `pOtherSideEdgeuse`.
    pub other_side_edgeuse: Option<EdgeuseId>,
}

/// Not upstream: an End at a vertex of four edges where one side edge is a tangent seam
/// between the blend's face G and a wall W, the other side edge lies between the blend's
/// other face F and an end face E, and the fourth edge is E's edge on W. So a chamfer on an
/// arc that runs on tangent into a straight wall ends, where an earlier chamfer took the
/// wall's top edge off exactly up to the arc: that chamfer's face is E, its top edge F's side
/// edge. The end face is E (the rail on F ends on it, where F's side edge crosses the rail),
/// not F, which the side edge's use there lies on: taken as the end face, the rail lay in it
/// and its end was found at the rail's own start, off the part. The rail on G ends on the
/// seam. Past the seam the blend meets W only at that rail end, so the rib and the cap are
/// not on E's surface: the End is square, on the plane through the vertex and both rail ends
/// (every edge of the cap lies on it: the rib, F's side edge and the seam), and the cap is
/// that plane's.
#[derive(Debug, Clone, Copy)]
pub struct SquareEndPastSeam {
    /// E.
    pub end_face: FaceId,
    /// The side edge use on F (whose radial is on E).
    pub pick: EdgeuseId,
    /// W.
    pub wall: FaceId,
    /// E's edge on W, the fourth edge at the vertex.
    pub middle: EdgeId,
}

/// The [`SquareEndPastSeam`] at `vertex`, `None` wherever the corner is not that one.
///
/// # Errors
/// Those of the topology lookups.
#[allow(clippy::too_many_arguments)] // the corner's end as `finish_nx1_end` holds it
pub fn square_end_past_seam(
    target: &Brep,
    filleted: EdgeuseId,
    vertex: VertexId,
    mixed: bool,
    total: usize,
    end_face: Option<FaceId>,
    seam_side: [bool; 2],
    sides: [EdgeuseId; 2],
) -> Result<Option<SquareEndPastSeam>> {
    if !mixed || total != 4 || end_face.is_some() || seam_side[0] == seam_side[1] {
        return Ok(None);
    }
    let [first, second] = sides;
    if face_by_two_edgeuses(target, Some(first), Some(second), None)?.is_some() {
        return Ok(None);
    }
    let (pick, seam) = if seam_side[1] {
        (first, second)
    } else {
        (second, first)
    };
    // F's side edge: its use on F, the end face E across it
    if !super::is_fillet_side_face(target, filleted, eu1::face(target, pick)?)? {
        return Ok(None);
    }
    let Some(e_face) = eu1::face(target, super::radial(target, pick)?)? else {
        return Ok(None);
    };
    // the seam: G on one side, W on the other
    let near = eu1::face(target, seam)?;
    let w_face = if super::is_fillet_side_face(target, filleted, near)? {
        eu1::face(target, super::radial(target, seam)?)?
    } else {
        near
    };
    let Some(w_face) = w_face else {
        return Ok(None);
    };
    if w_face == e_face || super::is_fillet_side_face(target, filleted, Some(w_face))? {
        return Ok(None);
    }
    // the fourth edge is E's edge on W
    let blended = edge_of(target, filleted)?;
    let side_edges = [edge_of(target, first)?, edge_of(target, second)?];
    let at_vertex = crate::topology::vertex::edges(target, vertex, None)?;
    let mut rest = at_vertex
        .iter()
        .copied()
        .filter(|&e| e != blended && !side_edges.contains(&e));
    let (Some(middle), None) = (rest.next(), rest.next()) else {
        return Ok(None);
    };
    let faces = edge::faces(target, middle, None)?;
    if faces.len() != 2 || !faces.contains(&e_face) || !faces.contains(&w_face) {
        return Ok(None);
    }
    Ok(Some(SquareEndPastSeam {
        end_face: e_face,
        pick,
        wall: w_face,
        middle,
    }))
}

/// Not upstream: the End past a tangent seam ([`SquareEndPastSeam`]) of a chamfer (a linear
/// section) whose end face E and wall W are planes runs on into E. The chamfer's face is
/// continued past its rib along the blended edge's direction at the vertex (which lies in W,
/// tangent to the rail's face across the seam) until it meets E: the cap is the triangle of
/// that continuation between the rib, W and E. Its corner `on_edge` is where the line from
/// the rail's end on the seam (`wall_end`) along that direction meets E, on E's edge on W;
/// the cap's edges from there are straight, `on_wall` in W, `on_end_face` in E. So the
/// earlier chamfer's face is met along one edge, with no step where the chamfer stops.
#[derive(Debug, Clone, Copy)]
pub struct RunsIntoEndFace {
    /// E.
    pub end_face: FaceId,
    /// E's edge on W, which `on_edge` lies on.
    pub middle: EdgeId,
    /// The unit direction the chamfer runs on in, past the vertex.
    pub outward: Vec3,
    /// The rail's end on the seam.
    pub wall_end: VertexId,
    /// The cap's corner on `middle`.
    pub on_edge: VertexId,
    /// The cap's edge in W, between `wall_end` and `on_edge`.
    pub on_wall: EdgeId,
    /// The cap's edge in E, between `on_edge` and the other rail's end.
    pub on_end_face: EdgeId,
}

pub fn pseudo_edge(edge: EdgeId) -> FilletObject {
    FilletObject::Topology(FilletBody::Pseudo, EntityRef::Edge(edge))
}
