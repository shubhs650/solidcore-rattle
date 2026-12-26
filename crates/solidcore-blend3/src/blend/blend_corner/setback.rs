// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::setback` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::blend_corner::setback::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::sync::Arc;

use crate::blend::blend_corner::ball::{
    bad_input, bad_setup, corner_input, defect, edge_use_without_edge, face_without_surface,
    missing_defect, solver_input, solver_of_edgeuse_or_mate, unbuildable, unbuildable_missing,
    BallSolvers,
};
use crate::blend::blend_corner::on_face::{self, Clearance};
use crate::blend::blend_corner::piece::{
    restrict, section_trace, CornerPiece, Decision, OtherEdge,
};
use crate::blend::blend_corner::swept::fmt_g;
use crate::blend::blend_corner::{BlendCorner, BlendCornerEvent};
use crate::blend::blend_refusal::{
    BlendRefusal, SetbackTooLongWhy, SetbackTooShortWhy, SetbackUncertifiedWhy,
};
use crate::blend::blend_setback::{
    bisect_thousandths, certified_scale, containment_kept, distances, fill_hole_counted,
    fill_hole_probe, fill_hole_probe_with_spring_lifts, fill_hole_with_spring_lifts,
    model_end_reversal, model_rounds, past_crossing, same_nurb_form, spring_curve, unequal_radii,
    Edge, Face, FaceKind, FacePlane, Fill, FillStats, Probe, Round, SpringCurve,
};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, test_g1_continuity};
use crate::blend::fillet_corner::p3::{CornerPatchEnv, FilletCorner, FilletCornerKind};
use crate::blend::fillet_corner::topology::new_corner_vertex;
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletErrorType,
    FilletGeomId, FilletVertexType,
};
use crate::blend::fillet_geom::p2::{set_back_frame, set_back_params};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolverType, FilletSurfaceGeneratorType};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerStep, EaseStop, FilletSetUp, SolverFailure,
};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR};

use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector3d::sqrt;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::procedural_blend::corner::{CornerDefinition, SetbackFill};
use crate::surface::side::Bracket;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::face::p4 as face4;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// The blend corner's Setback of fill order `order` at `corner`'s vertex, on its edge uses
/// (`SmFilletCorner::Create`'s N x N case taking the Setback, smlib#104 61547af), its setback
/// and ease the ones set on `corner`.
#[must_use]
pub fn setback_corner_of(corner: &FilletCorner, order: usize) -> FilletCorner {
    let mut setback = FilletCorner::new(
        FilletCornerKind::NByTwo,
        corner.vertex,
        corner.solver_eus.clone(),
        corner.all_eus.clone(),
        corner.approx_tol_3d,
        corner.tangency_tol_radians,
    );
    setback.blend = Some(BlendCorner {
        event: BlendCornerEvent::Setback,
        turn: crate::blend::blend_corner::BlendTurn::Mitre,
        end: crate::blend::blend_corner::BlendEnd::OnEndFace,
    });
    setback.setback = Some(SetbackCorner::with_order(order));
    setback.set_back_dist = corner.set_back_dist;
    setback.ease_dist = corner.ease_dist;
    setback
}

impl FilletCorner {
    /// `SmBlendCorner::IsSetBackOpen` (the fork's ef57570): an open G1 setback corner, its
    /// hole bounded by its sections and spring curves, no patches.
    #[must_use]
    pub fn is_setback_open(&self) -> bool {
        self.blend.is_some_and(BlendCorner::is_setback)
            && self.setback.as_ref().is_some_and(|sb| sb.open)
    }
}

/// Whether `corner` builds a setback it is given with `SetSetBackDist`: the blend corner's
/// Setback (its setbacks, [`SetbackCorner::setbacks`]), or an N x N corner of one convexity
/// that no blend corner took (`SmFilletConvexNxNCorner`'s setback corner, to which
/// `SmFilletConcaveNxNCorner` hands its own). The fork's dc757a6 deletes the N x N setback
/// paths; solidcore keeps them (WR-697 addendum `setback-asked-not-built-refused`), as the
/// Setback does not build every corner they do: one [`classify_setback`] does not take
/// (variable rounds, mixed convexity, edges tangent at the vertex, an ease or an open hole
/// beside a curved face). Three equal rounds of one convexity, convex or concave, which a
/// set-back vertex keeps from the Ball, are the Setback once a setback is set on their corner
/// (solidcore#2933, classified when the corners are filleted), beside a curved face as
/// between planes.
#[must_use]
pub fn builds_setback(corner: &FilletCorner) -> bool {
    match corner.blend {
        Some(blend) => blend.is_setback(),
        None => matches!(
            corner.kind,
            FilletCornerKind::ConvexNByN | FilletCornerKind::ConcaveNByN
        ),
    }
}

/// Not the fork's (solidcore-native, WR-697 addendum `setback-asked-not-built-refused`; the
/// fork refuses this only in its capi): whether a setback set on the made `corner`
/// (`SetSetBackDist`, its [`FilletCorner::set_back_dist`]) would be dropped, the corner
/// building none ([`builds_setback`]). The session refuses it ([`SETBACK_NOT_BUILT`], `CornerUnsupported`) instead of building the corner
/// without it, and refuses a `SetSetBackFill` request at such a corner when the corners are
/// made. An N x N corner is never refused, as before the port: it builds the setback set on
/// it, and ignores a `SetSetBackFill` request (which only the Setback reads).
#[must_use]
pub fn asked_setback_not_built(corner: &FilletCorner) -> bool {
    corner.set_back_dist > 0.0 && !builds_setback(corner)
}

/// The setback asked at `vertex`: its fill's ([`set_back_fill_of`]), else the setback set on
/// its corner ([`FilletCorner::set_back_dist`]); `0` for none.
fn asked_at(corners: &[FilletCorner], fills: &[SetBackFill], vertex: VertexId) -> f64 {
    if let Some(f) = set_back_fill_of(fills, vertex) {
        return f.setback;
    }
    corners
        .iter()
        .find(|c| c.filleted_vertex() == Some(vertex))
        .map_or(0.0, |c| c.set_back_dist.max(0.0))
}

/// Not the fork's (#3145): the setbacks asked at the made `corners` (their fills or their
/// set setbacks, [`asked_at`]) that overlap on an edge, refused
/// ([`SetbackTooLongWhy::Overlap`]) before the blends are traced, at every set-back corner
/// but the Setback (below). On each edge at the corner the setback, its ease
/// and the far end's claim (its fill's setback and ease, or the setback set on its corner; 0
/// where it has none) must leave the edge some length: a setback at `length - ease - far`
/// would leave the edge's round none, so that bound is open, and the refusal names the least
/// of it over the corner's edges less the fit margin, a thousand of the edge's tolerances
/// (docs/generic-blend.md section 3.5). The length is certified, a bracket
/// ([`Curve::length_bound`], #3184): the named `largest` is taken from its lower side, so it
/// is certified to fit, and a setback above it is refused, so none is built that is not
/// certified to fit (one up to the bracket's width, the corner's tolerance, above it may fit
/// and is refused all the same). This check is necessary, not sufficient:
/// the corner's later tests (the Setback's room, [`SetbackTooLongWhy::Room`]: its claim is never more than the far
/// claim here, so where the fit margin is at least its tolerance, the corner's, it refuses
/// nothing this passes; and where a far corner cuts a rail, [`SetbackTooLongWhy::PastRails`])
/// still run, after the Setback's overlap on its unclaimed edges (below).
///
/// The length is the edge curve's over its interval, certified to a bracket as wide as the
/// corner's tolerance ([`Curve::length_bound`], asked as the Setback's room asks it: the room
/// is held to that tolerance already, `fits` failing within it).
/// An edge at the corner with no curve is refused (a null pointer), never skipped. The first
/// refused corner, with its vertex.
///
/// At the Setback only its edges whose far end makes a claim are tested here (#13649): on an
/// edge whose far end makes none, a far corner may cut the edge's round short of its length,
/// which is not known before the far corners are placed, so that overlap is decided by
/// [`make_setback_topology`] and refused by [`build_setback_fill`], naming the lesser bound.
///
/// # Errors
/// Those of the topology queries and of the length brackets (a curve kind with no certified
/// length, or a bracket that cannot be as narrow as asked, each named); `NullPointer` for an
/// edge with no curve.
pub fn overlapping_setbacks(
    k: &Kernel,
    b: &Brep,
    corners: &[FilletCorner],
    fills: &[SetBackFill],
) -> Result<Option<(VertexId, SetbackRefusal)>> {
    for corner in corners {
        let Some(vtx) = corner.filleted_vertex() else {
            continue;
        };
        let d = asked_at(corners, fills, vtx);
        if !d.is_finite() || d <= 0.0 {
            continue;
        }
        let (largest, claimed) = overlap_largest(k, b, corners, fills, vtx, corner.approx_tol_3d)?;
        // at the Setback, refused here on an edge whose far end makes a claim, naming the
        // least over every edge
        let test = if corner.blend.is_some_and(BlendCorner::is_setback) {
            claimed
        } else {
            largest
        };
        // refused past what is certified to fit; built only where certified
        if d > test {
            return Ok(Some((vtx, overlap_refusal(vtx, d, largest))));
        }
    }
    Ok(None)
}

/// The largest setback asked at `vtx` that leaves every edge there some length past the far
/// end's claim ([`overlapping_setbacks`]), certified: the least over the edges of
/// `length - ease - far` less the fit margin, the length from its lower side, a bracket
/// `tol` wide. `corners` give the far ends' set setbacks where they have no fill (none read
/// where empty). With it, the least over the edges whose far end makes a claim
/// (`BIG_DOUBLE` where none does).
pub fn overlap_largest(
    k: &Kernel,
    b: &Brep,
    corners: &[FilletCorner],
    fills: &[SetBackFill],
    vtx: VertexId,
    tol: f64,
) -> Result<(f64, f64)> {
    let ease = ease_at(fills, vtx);
    let mut largest = BIG_DOUBLE;
    let mut claimed = BIG_DOUBLE;
    // the largest setback certified to fit: from the length's lower side (#3184)
    for e in vertex::edges(b, vtx, None)? {
        let curve =
            edge::evaluation_curve(b, e)?.ok_or_else(|| edge_without_curve(OP_TOPOLOGY, e))?;
        // a bracket as wide as the corner's tolerance, as the Setback's room asks it
        // (`set_backs`)
        let length = curve.length_bound(k, &edge::interval(b, e)?, tol)?;
        let far = match edge::other_vertex(b, e, Some(vtx))?.filter(|&f| f != vtx) {
            Some(f) => asked_at(corners, fills, f) + ease_at(fills, f),
            None => 0.0,
        };
        // the fit margin: a thousand of the edge's tolerances (the bound is open)
        let margin = 1000.0 * edge::tolerance(b, e)?;
        let fits = length.lower - ease - far - margin;
        largest = smin(largest, fits);
        if far > 0.0 {
            claimed = smin(claimed, fits);
        }
    }
    Ok((largest, claimed))
}

/// The corner's lookup for the pseudo B-rep's rail edge uses.
pub fn lookup(corner: FilletCornerId, this: &FilletCorner) -> CornerLookup<'_> {
    CornerLookup {
        this: Some((Some(corner), this)),
        ..Default::default()
    }
}

/// [`rail_direction`] at the round along `edge_id`, turned toward the corner's vertex: the
/// side the edge runs on to the vertex at its setback (as `gather_ends` takes the corner's
/// side of an end section). `None` where the direction is not found, or it runs square to
/// the edge there.
#[allow(clippy::too_many_arguments)]
fn rail_toward_vertex(
    k: &Kernel,
    target: &Brep,
    corner: &FilletCorner,
    edge_id: EdgeId,
    face: &Face,
    p: Point3,
    other: &Face,
    q: Point3,
    r: f64,
    sign: f64,
) -> Result<Option<Vec3>> {
    let vtx = corner
        .vertex
        .ok_or_else(|| missing_defect(OP_FILL, WHY_CHECKED))?;
    let Some(t) = rail_direction(face, p, other, q, r, sign) else {
        return Ok(None);
    };
    let setback = corner.set_back_dist_along(target, edge_id)?;
    let (_, edge_dir) = set_back_frame(k, target, edge_id, Some(vtx), setback, OP_FILL)?;
    let from_start = edge::start_vertex(target, edge_id)? == Some(vtx);
    let side = t.dot(if from_start { -edge_dir } else { edge_dir });
    if !side.is_finite() || side.abs() <= 0.0 {
        return Ok(None);
    }
    Ok(Some(if side > 0.0 { t } else { -t }))
}

/// The corner's spring curves, one per face, at the setbacks its vertices are placed at, as
/// the fill makes them ([`spring_curve`]): on face `F_i`, from `S_i`, the end of the blend
/// after `F_i`, leaving its rail toward the vertex, to `M_i`, the end of the blend before,
/// tangent to both rails ([`rail_toward_vertex`], each with the blend's other end, on its
/// other face, the mate of its end on `F_i`). [`Springs::Leave`] where a rail's direction is
/// not found (not shown to stay on its face); [`Springs::Unmade`] where [`spring_curve`]
/// refuses the rails' ends.
fn corner_springs(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    planes: &CornerPlanes,
) -> Result<core::result::Result<Vec<SpringCurve>, Springs>> {
    let nul = || missing_defect(OP_FILL, WHY_PER_EDGE);
    let checked = || missing_defect(OP_FILL, WHY_CHECKED);
    let all = corner.all_eus.as_ref().ok_or_else(checked)?;
    let sign = if corner.setback.as_ref().ok_or_else(checked)?.convex {
        1.0
    } else {
        -1.0
    };
    // one plane per face, as `corner_planes` and `corner_quadrics` make them
    let n = planes.planes.len();
    let point = |i: usize| -> Result<Point3> {
        pseudo.vertex_point(
            *corner
                .vertices
                .get(i)
                .ok_or_else(|| missing_defect(OP_FILL, WHY_VERTICES_CHECKED))?,
        )
    };
    let mut springs = Vec::new();
    // (`n` is at least one inside the loop over the planes)
    for (f, plane) in planes.planes.iter().enumerate() {
        let before = (f + n - 1) % n;
        let after = (f + 1) % n;
        let mut ends = [(Point3::ZERO, None); 2];
        // S_f with its mate M_(f+1) on F_(f+1); M_f with its mate S_(f-1) on F_(f-1)
        for (slot, (blend, at, mate, other)) in ends.iter_mut().zip([
            (f, 3 * f + 2, 3 * after, after),
            (before, 3 * f, 3 * before + 2, before),
        ]) {
            let eu = *all.get(blend).ok_or_else(nul)?;
            let e = eu1::edge(target, eu)?.ok_or_else(|| edge_use_without_edge(OP_FILL, eu))?;
            let p = point(at)?;
            let tangent = rail_toward_vertex(
                k,
                target,
                corner,
                e,
                plane,
                p,
                planes.planes.get(other).ok_or_else(nul)?,
                point(mate)?,
                planes.edges.get(blend).ok_or_else(nul)?.radius,
                sign,
            )?;
            *slot = (p, tangent);
        }
        let [(p, Some(tp)), (q, Some(tq))] = ends else {
            return Ok(Err(Springs::Leave));
        };
        let Ok(spring) = spring_curve(plane, p, tp, q, -tq) else {
            return Ok(Err(Springs::Unmade));
        };
        springs.push(spring);
    }
    Ok(Ok(springs))
}

/// solidcore#2343 (d), the owner's ruling B there: whether the corner's spring curves
/// ([`corner_springs`]) stay inside their trimmed faces. Each starts inside its face and
/// keeps clear of the trim edges by both tolerances. The rail construction supplies clearance
/// at the two blended edges at the vertex for unshifted springs. Check those edges too when
/// the cylinder's spring can move axially. A trim without a Bézier enclosure has no clearance
/// certificate.
pub fn springs_on_faces(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    planes: &CornerPlanes,
    tol: f64,
    lift_cylindrical: bool,
) -> Result<Springs> {
    let vtx = corner
        .vertex
        .ok_or_else(|| missing_defect(OP_FILL, WHY_CHECKED))?;
    let mut springs = match corner_springs(k, target, pseudo, corner, planes)? {
        Ok(springs) => springs,
        Err(verdict) => return Ok(verdict),
    };
    let mut lifts = Vec::new();
    for (f, ((&face, plane), spring)) in planes
        .faces
        .iter()
        .zip(&planes.planes)
        .zip(&mut springs)
        .enumerate()
    {
        let use_chord = lift_cylindrical && uses_cylindrical_chord(planes, f);
        let Some(trims) = spring_trims(k, target, face, vtx, tol, use_chord)? else {
            return Ok(Springs::Leave);
        };
        if use_chord {
            // Clearance must spend at least one pair per piece, whatever the lift.
            if trims
                .iter()
                .any(|(pieces, _)| pieces.len() > on_face::PAIRS)
            {
                return Ok(Springs::Leave);
            }
            let bounds = || crate::query::face::p1::proved_bounding_box(k, target, face, &mut None);
            let mut holds = false;
            let clear_piece = |trial: &SpringCurve, extra: f64| -> Result<bool> {
                let halves = spring_halves(trial);
                if !spring_clear(k, halves, &trims, extra)? {
                    return Ok(false);
                }
                let fitted = std::iter::once((f, halves));
                let fits =
                    pieces_hold(k, target, pseudo, corner, planes, fitted, tol)? == Decision::Clear;
                holds |= !fits;
                Ok(fits)
            };
            let Some((fitted, lift)) =
                on_face::fit_cylindrical_spring(k, spring, plane.axis, bounds, clear_piece)?
            else {
                return Ok(if holds {
                    Springs::Holds
                } else {
                    Springs::Leave
                });
            };
            *spring = fitted;
            lifts.push(lift);
        } else {
            if !spring_clear(k, spring_halves(spring), &trims, 0.0)? {
                return Ok(Springs::Leave);
            }
            if lift_cylindrical {
                lifts.push(0.0);
            }
        }
    }
    // The cylindrical coefficient search already checked its own removed pieces.
    let remaining = springs
        .iter()
        .enumerate()
        .filter(|&(f, _)| !lift_cylindrical || !uses_cylindrical_chord(planes, f))
        .map(|(f, spring)| (f, spring_halves(spring)));
    Ok(
        match pieces_hold(k, target, pseudo, corner, planes, remaining, tol)? {
            Decision::Clear => Springs::Clear(FittedSprings {
                curves: springs,
                lifts,
            }),
            Decision::Blocked | Decision::Undecided => Springs::Holds,
        },
    )
}

/// Try the lifted spring before falling back to the unshifted spring and its trim check.
pub fn springs_at_setback(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    planes: &CornerPlanes,
    tol: f64,
) -> Result<Springs> {
    let lift = (0..planes.planes.len()).any(|f| uses_cylindrical_chord(planes, f));
    let springs = springs_on_faces(k, target, pseudo, corner, planes, tol, lift)?;
    if lift && matches!(springs, Springs::Leave | Springs::Holds) {
        if let Springs::Clear(fit) =
            springs_on_faces(k, target, pseudo, corner, planes, tol, false)?
        {
            return Ok(Springs::Clear(fit));
        }
    }
    Ok(springs)
}

/// Blended edge `e`'s curve from the corner's vertex `vtx` to its setback point, as the rational
/// Bezier pieces of its B-spline restricted there ([`restrict`]), each with its rounding, and
/// the setback point and the edge's tangent there ([`set_back_frame`]'s, which the end section
/// is square to). `None` where the curve has no hull ([`on_face::bezier_spans`]) or its
/// pieces do not run from the vertex to the setback point within the edge's tolerance and
/// `tol` (a curve whose parameter is not its B-spline's).
fn edge_to_setback(
    k: &Kernel,
    target: &Brep,
    corner: &FilletCorner,
    vtx: VertexId,
    e: EdgeId,
    tol: f64,
) -> Result<Option<EdgeRun>> {
    let setback = corner.set_back_dist_along(target, e)?;
    let (curve, from, to) = set_back_params(k, target, e, Some(vtx), setback, OP_FILL)?;
    let (at, along) = set_back_frame(k, target, e, Some(vtx), setback, OP_FILL)?;
    let Some(spans) = on_face::bezier_spans(k, curve)? else {
        return Ok(None);
    };
    let parts = restrict(&spans, from, to);
    let near = tol + edge::tolerance(target, e)?;
    let euclid = |h: &on_face::Hom| Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]);
    let (Some(first), Some(last)) = (
        parts.first().and_then(|(p, _)| p.first()),
        parts.last().and_then(|(p, _)| p.last()),
    ) else {
        return Ok(None);
    };
    let vpoint = vertex::point(target, vtx)?;
    let from_vertex = euclid(first).distance(vpoint) <= near && euclid(last).distance(at) <= near;
    if !from_vertex {
        return Ok(None);
    }
    Ok(Some((parts, at, along)))
}

/// solidcore#2343 (d), condition 2: whether the corner's piece of each face
/// ([`CornerPiece`]) holds another edge or loop of the face, at the setbacks its vertices are
/// placed at, its spring curves `springs` ([`corner_springs`]). On face `F_f` the piece runs
/// from the vertex along the blended edge after `F_f` to its setback point, along that
/// blend's end section on the face to its rail end `S_f` ([`section_trace`]), along the
/// spring curve to `M_f`, along the end section of the blend before `F_f` to its setback
/// point, and back along that blend's edge to the vertex; each other edge of the face (not at
/// the vertex, its seam edges once) is decided against it ([`CornerPiece::decide`]), with the
/// gap the spring curves keep ([`springs_on_faces`]). [`Decision::Undecided`] where a side is
/// not made or the plane does not map it.
#[allow(clippy::too_many_arguments)]
fn pieces_hold<'a>(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    planes: &CornerPlanes,
    springs: impl IntoIterator<Item = (usize, [&'a [on_face::Hom]; 2])>,
    tol: f64,
) -> Result<Decision> {
    let nul = || missing_defect(OP_FILL, WHY_PER_EDGE);
    let checked = || missing_defect(OP_FILL, WHY_CHECKED);
    let vtx = corner.vertex.ok_or_else(checked)?;
    let all = corner.all_eus.as_ref().ok_or_else(checked)?;
    let n = planes.faces.len();
    let point = |i: usize| -> Result<Point3> {
        pseudo.vertex_point(
            *corner
                .vertices
                .get(i)
                .ok_or_else(|| missing_defect(OP_FILL, WHY_VERTICES_CHECKED))?,
        )
    };
    for (f, [from_p, from_q]) in springs {
        k.check_cancelled(OP_FILL)?;
        let (Some(&face_id), Some(face)) = (planes.faces.get(f), planes.planes.get(f)) else {
            return Ok(Decision::Undecided);
        };
        let before = (f + n - 1) % n;
        let (s_f, m_f) = (point(3 * f + 2)?, point(3 * f)?);
        let Ok(plane) = FacePlane::new(face, s_f, m_f) else {
            return Ok(Decision::Undecided);
        };
        let ring_edge = |at: usize| -> Result<EdgeId> {
            let eu = *all.get(at).ok_or_else(nul)?;
            eu1::edge(target, eu)?.ok_or_else(|| edge_use_without_edge(OP_FILL, eu))
        };
        let (after_edge, before_edge) = (ring_edge(f)?, ring_edge(before)?);
        let (Some((after, e_after, along_after)), Some((before_parts, e_before, along_before))) = (
            edge_to_setback(k, target, corner, vtx, after_edge, tol)?,
            edge_to_setback(k, target, corner, vtx, before_edge, tol)?,
        ) else {
            return Ok(Decision::Undecided);
        };
        let (Some(section_after), Some(section_before)) = (
            section_trace(face, along_after, e_after, s_f, tol),
            section_trace(face, along_before, e_before, m_f, tol),
        ) else {
            return Ok(Decision::Undecided);
        };
        let mut piece = CornerPiece::new(plane);
        let mut made = true;
        for (part, off) in after {
            made &= piece.push(part, off, false);
        }
        made &= piece.push(section_after.0, section_after.1, false);
        made &= piece.push(from_p.to_vec(), 0.0, true);
        let mut from_q = from_q.to_vec();
        from_q.reverse();
        made &= piece.push(from_q, 0.0, true);
        let (mut back, off) = section_before;
        back.reverse();
        made &= piece.push(back, off, false);
        for (mut part, off) in before_parts.into_iter().rev() {
            part.reverse();
            made &= piece.push(part, off, false);
        }
        if !made {
            return Ok(Decision::Undecided);
        }
        let mut others = Vec::new();
        let mut seen = Vec::new();
        k.check_cancelled(OP_FILL)?;
        for e in face4::edges(target, face_id, None, false, None)? {
            k.check_cancelled(OP_FILL)?;
            if seen.contains(&e) {
                continue;
            }
            seen.push(e);
            // an edge at the vertex is left out, as condition 1 leaves it out: at a Setback
            // corner the face meets the vertex between its two blended edges only, which
            // bound the piece themselves (the piece's sides along them stop at their
            // setbacks, and (a) checks the rest of the face's edges against those sides). A
            // seam ending at the vertex, or a third edge of the face's loop there, is not
            // expected at a Setback corner and is not checked.
            if edge::start_vertex(target, e)? == Some(vtx)
                || edge::end_vertex(target, e)? == Some(vtx)
            {
                continue;
            }
            let Some(curve) = edge::curve(target, e)? else {
                return Ok(Decision::Undecided);
            };
            let Some(spans) = on_face::bezier_spans(k, curve)? else {
                return Ok(Decision::Undecided);
            };
            let ivl = edge::interval(target, e)?;
            let mut points = Vec::new();
            for t in [ivl.min(), ivl.mid(), ivl.max()] {
                points.push(curve.evaluate_point(k, t)?);
            }
            let edge_tol = edge::tolerance(target, e)?;
            let (pieces, off) = edge_pieces(&spans, ivl.min(), ivl.max(), &points, tol + edge_tol);
            others.push(OtherEdge {
                pieces,
                gap: tol + edge_tol + off,
                points,
            });
        }
        match piece.decide(k, &others)? {
            Decision::Clear => {}
            other => return Ok(other),
        }
    }
    Ok(Decision::Clear)
}

/// The refusal of a setback `asked` at `vtx` that overlaps on an edge, `over` the largest
/// that does not ([`SetbackCorner::asked_overlap`]), once the blends' ends are `gathered`
/// (#13649): where a far corner cuts a round's rail so near the vertex that a setback at
/// `over` with its ease is past that cut by more than `tol` (refused there,
/// [`Gathered::PastRails`]), it names the rails' reach less the ease ([`past_rails`]), else
/// `over` ([`overlap_refusal`]). Ends not gathered, or far vertices not placed, show no cut:
/// `over`, which the rails test may then refuse when asked, as on main before #13649.
pub fn overlap_or_past_rails(
    asked: SetBackFill,
    vtx: VertexId,
    over: f64,
    gathered: &Gathered,
    tol: f64,
) -> SetbackRefusal {
    let reach = match gathered {
        Gathered::Ends(_, _, reaches) => reaches.iter().fold(BIG_DOUBLE, |m, &r| smin(m, r)),
        Gathered::PastRails { reach } => *reach,
        Gathered::Refused(_) | Gathered::Unplaced => BIG_DOUBLE,
    };
    if over + asked.ease > reach + tol {
        past_rails(Some(asked), vtx, reach)
    } else {
        overlap_refusal(vtx, asked.setback, over)
    }
}

/// Verify the fill and its extracted spring curves before changing the corner.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn finish_setback_fill(
    k: &Kernel,
    target: &Brep,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    planes: &CornerPlanes,
    rounds: &[Round<'_>],
    fitted_springs: FittedSprings,
    fill: Fill,
    open: bool,
    certified: bool,
) -> Result<core::result::Result<(), SetbackRefusal>> {
    let sb = corner
        .setback
        .as_ref()
        .ok_or_else(|| defect(OP_FILL, WHY_CHECKED))?;
    let (convex, order) = (sb.convex, sb.fill_order);
    let n = planes.faces.len();
    let tol = corner.approx_tol_3d;
    let vtx = corner
        .vertex
        .ok_or_else(|| bad_setup(OP_FILL, FilletSetUp::CornerVertex, None))?;

    if fill.patches.len() != 2 * n || fill.face.len() != n {
        return Err(defect(OP_FILL, WHY_FILL_SHAPE));
    }
    let shape = || missing_defect(OP_FILL, WHY_FILL_SHAPE);
    let three = || missing_defect(OP_FILL, WHY_VERTICES_CHECKED);
    // (an open corner keeps no fill: no containment, and no definition of its patches)
    let worst = if open {
        None
    } else {
        let worst = containment_kept(k, &fill, &planes.planes, tol)?;
        if worst == f64::INFINITY {
            return Ok(Err(SetbackRefusal::not_built(
                "Fillet Error: the setback corner's fill is not certified to stay on the material's side of its curved faces, or off the kept part of a face where a convex and a concave round meet",
            )));
        }
        if worst > tol {
            return Ok(Err(SetbackRefusal::not_built(format!(
                "Fillet Error: the setback corner's fill stands {} past a face it meets",
                fmt_g(worst)
            ))));
        }
        Some(worst)
    };

    // the base points: interior part q's corner (1, 1) on its face
    let mut bases = vec![None; n];
    for q in 0..n {
        let f = *fill.face.get(q).ok_or_else(shape)?;
        if f >= n {
            return Err(defect(OP_FILL, WHY_FILL_SHAPE));
        }
        let part = fill.patches.get(n + q).ok_or_else(shape)?;
        let base = part.evaluate_point(part.natural_uv_domain().max())?;
        let bv = *corner.vertices.get(3 * f + 1).ok_or_else(three)?;
        *bases.get_mut(f).ok_or_else(shape)? = Some((bv, base));
    }

    // the spring curves' halves: of the setback patches' sides on the faces (v = 0, 1, u
    // from the blend's end to the base point), the one from that rail end to that base point
    let spring_uncertified = || {
        SetbackRefusal::not_built(
        "Fillet Error: the built cylindrical spring cannot be certified inside its trimmed face",
    )
    };
    let mut curves = Vec::new();
    for (f, base) in bases.iter().enumerate() {
        let (_, base_pt) = (*base).ok_or_else(shape)?;
        let certify_trim = !fitted_springs.lifts.is_empty() && uses_cylindrical_chord(planes, f);
        let mut actual = [Vec::new(), Vec::new()];
        for kk in 0..2 {
            let e = *corner.edges.get(3 * f + kk).ok_or_else(three)?;
            let rail_end = *corner
                .vertices
                .get(3 * f + if kk == 0 { 0 } else { 2 })
                .ok_or_else(three)?;
            if !pseudo.fillet_vertex(rail_end)?.is_processed() {
                return Err(bad_input(
                    OP_FILL,
                    CornerInput::VertexNotProcessed,
                    Some(EntityRef::Vertex(rail_end)),
                ));
            }
            let rail_pt = pseudo.vertex_point(rail_end)?;
            let mut best = None;
            let mut best_off = BIG_DOUBLE;
            for m in 0..n {
                let next = if m + 1 == n { 0 } else { m + 1 };
                for (ee, face_index) in [m, next].into_iter().enumerate() {
                    if fill.face.get(face_index).copied() != Some(f) {
                        continue;
                    }
                    let patch = fill.patches.get(m).ok_or_else(shape)?;
                    let dom = patch.natural_uv_domain();
                    let v = if ee == 0 { dom.min().y } else { dom.max().y };
                    let at_end = patch.evaluate_point(Point2::new(dom.min().x, v))?;
                    let inner = patch.evaluate_point(Point2::new(dom.max().x, v))?;
                    let off = smax(at_end.distance(rail_pt), inner.distance(base_pt));
                    if off >= best_off {
                        continue;
                    }
                    let iso = patch.create_iso_parametric_curve(
                        k,
                        SurfParamType::V,
                        v,
                        IsoCurveOptions {
                            domain: Some(dom),
                            uv_iso_curve: false,
                        },
                    )?;
                    best = Some(iso.curve);
                    best_off = off;
                }
            }
            // no side within reach of the rail end and base point at all
            let mut best = best.ok_or_else(|| {
                unbuildable_missing(OP_FILL, CornerStep::SetbackSpringSideOffRailEnd)
            })?;
            if best_off > tol {
                // the fill's spring side ends where the blend's section meets the face
                return Err(unbuildable(
                    OP_FILL,
                    CornerStep::SetbackSpringSideOffRailEnd,
                ));
            }
            if kk == 1 {
                // B-S: from the base point to the rail end
                let ivl = best.natural_interval();
                best.reverse_parameterization(&ivl)?;
            }
            // a side whose weights are all one weight is the polynomial it is (the fill's
            // face curves on planar faces: one polynomial span, which a caller's polynomial
            // patch holds exactly; the fork's ef57570)
            one_weight_polynomial(&mut best)?;
            let best = Curve::from(best);
            if certify_trim {
                let Some(spans) = on_face::bezier_pieces(k, &best)? else {
                    return Ok(Err(spring_uncertified()));
                };
                let Ok([mut half]) = <[_; 1]>::try_from(spans) else {
                    return Ok(Err(spring_uncertified()));
                };
                let [from_p, from_q] = &mut actual;
                if kk == 0 {
                    *from_q = half;
                } else {
                    half.reverse(); // the proof reads each half from its rail end
                    *from_p = half;
                }
            }
            curves.push((e, best));
        }
        if certify_trim {
            // The analytic rail tangents guide the coefficient search. Certify the
            // actual iso-curves too, using the nets extracted from the built patches.
            let face = *planes.faces.get(f).ok_or_else(shape)?;
            let Some(trims) = spring_trims(k, target, face, vtx, tol, true)? else {
                return Ok(Err(spring_uncertified()));
            };
            let halves = actual.each_ref().map(Vec::as_slice);
            if !spring_clear(k, halves, &trims, 0.0)?
                || pieces_hold(k, target, pseudo, corner, planes, [(f, halves)], tol)?
                    != Decision::Clear
            {
                return Ok(Err(spring_uncertified()));
            }
        }
    }
    let FittedSprings {
        curves: springs,
        mut lifts,
    } = fitted_springs;
    if lifts.iter().all(|&lift| lift == 0.0) {
        lifts.clear();
    }
    let definition = match worst {
        Some(worst) => Some(keep_definition(
            k,
            &planes.planes,
            rounds,
            order,
            tol,
            convex,
            worst,
            &fill,
            certified,
            lifts,
        )?),
        _ => None,
    };
    for (vertex, point) in bases.into_iter().flatten() {
        pseudo.set_vertex_point(vertex, point)?;
        pseudo
            .fillet_vertex_mut(vertex)?
            .set_status(FilStatus::Processed);
    }
    for (edge, curve) in curves {
        set_edge_curve(pseudo.brep_mut(), edge, Some(curve))?;
    }
    if let Some(sb) = corner.setback.as_mut() {
        sb.fill = Some(fill);
        sb.definition = definition;
        sb.springs = springs;
    }
    Ok(Ok(()))
}

/// `SmBlendCorner::OpenSetBackSprings` (the fork's ef57570): an open G1 setback corner's
/// face curves, no fill. On face `f`, `P` is the rail end of the blend before it (`M_f`),
/// `Q` the blend after's (`S_f`), each rail a line parallel to its edge, `X` where they
/// cross (least squares). The parabola `(P, X, Q)`, a quadratic Bezier, is tangent to the
/// rails at `P` and `Q`; halved at `t = 1/2` it is `(P, (P + X) / 2, B)` and
/// `(B, (X + Q) / 2, Q)`, `B = (P + 2 X + Q) / 4` the base point. Each half is certified on
/// the face's plane (its control points) and tangent to its rail at its rail end (its first
/// leg along the rail), else refused.
pub fn open_setback_springs(
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    planes: &[Face],
    edges: &[Edge],
) -> Result<core::result::Result<(), SetbackRefusal>> {
    let n = corner
        .all_eus
        .as_ref()
        .ok_or_else(|| missing_defect(OP_FILL, WHY_CHECKED))?
        .len();
    if corner.vertices.len() != 3 * n
        || corner.edges.len() != 3 * n
        || planes.len() != n
        || edges.len() != n
    {
        return Err(defect(
            OP_FILL,
            "the setback fill checked three corner vertices and edges per edge, and found a plane and an edge per ring edge use",
        ));
    }
    let nul = || missing_defect(OP_FILL, WHY_PER_EDGE);
    let three = || missing_defect(OP_FILL, WHY_VERTICES_CHECKED);
    let tol = corner.approx_tol_3d;
    for f in 0..n {
        let fv_m = *corner.vertices.get(3 * f).ok_or_else(three)?;
        let fv_b = *corner.vertices.get(3 * f + 1).ok_or_else(three)?;
        let fv_s = *corner.vertices.get(3 * f + 2).ok_or_else(three)?;
        for fv in [fv_m, fv_s] {
            if !pseudo.fillet_vertex(fv)?.is_processed() {
                return Err(bad_input(
                    OP_FILL,
                    CornerInput::VertexNotProcessed,
                    Some(EntityRef::Vertex(fv)),
                ));
            }
        }
        let p = pseudo.vertex_point(fv_m)?;
        let q = pseudo.vertex_point(fv_s)?;
        let dp = edges.get((f + n - 1) % n).ok_or_else(nul)?.away;
        let dq = edges.get(f).ok_or_else(nul)?.away;
        // X = P + a dP = Q + b dQ, by least squares on (dP, -dQ)
        let qp = q - p;
        let d11 = dp.dot(dp);
        let d12 = -dp.dot(dq);
        let d22 = dq.dot(dq);
        let r1 = dp.dot(qp);
        let r2 = -dq.dot(qp);
        let det = d11 * d22 - d12 * d12;
        #[allow(clippy::neg_cmp_op_on_partial_ord)] // the fork's `!( |det| > zero )`: NaN fails
        if !(det.abs() > EFF_ZERO) {
            // rails along one line: ClassifySetBack takes no two edges G1
            return Err(unbuildable(OP_FILL, CornerStep::OpenSetbackRailsParallel));
        }
        let a = (r1 * d22 - r2 * d12) / det;
        let x = p + dp * a;
        let base = (p + x * 2.0 + q) * 0.25;
        pseudo.set_vertex_point(fv_b, base)?;
        pseudo
            .fillet_vertex_mut(fv_b)?
            .set_status(FilStatus::Processed);
        let plane = planes.get(f).ok_or_else(nul)?;
        for kk in 0..2 {
            let e = *corner.edges.get(3 * f + kk).ok_or_else(three)?;
            // M-B: P to B; B-S: B to Q
            let points = if kk == 0 {
                [p, (p + x) * 0.5, base]
            } else {
                [base, (x + q) * 0.5, q]
            };
            let half = BSplineCurve::create_canonical(&CanonicalData {
                dim: 3,
                degree: 2,
                control_points: &points,
                form: BSplineCurveForm::Unspecified,
                knot_multiplicities: &[3, 3],
                knots: &[0.0, 1.0],
                knot_type: KnotType::Unspecified,
                weights: None,
                trim: None,
            })?;
            // certified: on the face's plane, tangent to its rail at its rail end
            let mut off: f64 = 0.0;
            for &pt in &points {
                off = smax(off, plane.normal.dot(pt - plane.point).abs());
            }
            let [p0, p1, p2] = points;
            let (leg, rail) = if kk == 0 {
                (p1 - p0, dp)
            } else {
                (p2 - p1, dq)
            };
            let leg_len = leg.length();
            let turn = if leg_len > 0.0 {
                leg.cross(rail).length() / (leg_len * rail.length())
            } else {
                1.0
            };
            if off > tol || turn > EFF_ZERO_SQRT {
                return Ok(Err(SetbackRefusal::not_built(format!(
                    "Fillet Error: an open setback corner's face curve leaves its face (by {}) or its rail's tangent (by {})",
                    fmt_g(off),
                    fmt_g(turn)
                ))));
            }
            set_edge_curve(pseudo.brep_mut(), e, Some(Curve::from(half)))?;
        }
    }
    if let Some(sb) = corner.setback.as_mut() {
        sb.open = true;
    }
    Ok(Ok(()))
}
