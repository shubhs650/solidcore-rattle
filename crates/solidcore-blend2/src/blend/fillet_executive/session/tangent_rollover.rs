// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A round rolls over a smooth far edge of its face, the whole length (not upstream;
//! solidcore-native), and a chamfer the same way (#3465: its linear section joins the feet of
//! the point a fixed offset from each face, so it rolls as the ball does): before its trace, a
//! round's solver rolls its ball on the face beyond on
//! each side where the ball's contact lies past the face's smooth far edge all along the
//! round's edge. A lone round is decided in closed form, along a straight edge between faces
//! each a plane or a circular cylinder parallel to it only
//! ([`crate::blend::fillet_tangent_rollover::tangent_rollover_supports`]), and so is a round of
//! several along such an edge that no other round meets (#18411), another round's edge on
//! the face it rolls onto counting only at the rolled edge's ends or where that round rolls
//! over the same edge (#18830: the two sides of a slot beside a hole's seam; the bands' check
//! then compares the two rounds on that face, #19242); any other round of
//! several, such as one of a chain, from its ball's sections along its edge
//! (`rails_wholly_past`, upstream's unimplemented tangent case of
//! `SmFilletSolver::ProcessFullRollOver`).
//!
//! | Rust                                     | Upstream |
//! |------------------------------------------|----------|
//! | `FilletSession::roll_over_tangent_edges`, `round_apart`, `rounds_ends`, `face_vertices` (private) | none |
//! | `rails_wholly_past`, `sides_wholly_off`, `carried` (private) | none (the tangent case `ProcessFullRollOver` refuses as "Unimplemented Tangent Rollover Case") |
//! | `is_ball_at`, `contact_at`, `offset_proved_regular`, `nurb_offset_unfolded` (private) | none |
//! | `SessionObjects::rolled_rails_on_their_faces`, `rail_within_face`, `rail_clear_of` (private) | none |
//!
//! The sections only propose such a rollover: it is accepted after the trace, once each rolled
//! rail, as trimmed, is proved on the face beyond (`rail_within_face`: a point of it on the
//! face, and the whole rail farther than the solver's fit tolerance and twice the face's
//! largest edge tolerance (each at least the body's tolerance) from every other face across an
//! edge of the face, by the certified distance bounds of [`crate::query::distance_bound`] on
//! the rail's Bézier pieces), or the blend is refused. The proposal's "the face beyond's offset
//! by the ball does not fold" is a bound too (`nurb_offset_unfolded`: `I - d II` positive
//! definite at every point of the face's parameter box, by rounded interval arithmetic).
//!
//! Deviations: none of upstream's; there is no recursion (the rail's pieces wait on a stack, at
//! most `RAIL_PIECES` of them for each face, each halved at most `RAIL_DEPTH` times; the fold
//! bound's boxes likewise, at most `FOLD_BOXES`, each halved at most `FOLD_DEPTH` times).
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;
use super::FilletObject;
use crate::blend::edge_support::{
    edge_support, EdgeSupport, FanParameter, CURVE_TOL, LINE_SAMPLES,
};
use crate::blend::fillet_custom_solver::{OffsetSurface, SurfaceId};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletSolverId, FilletVertexType};
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover;
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p1::OffsetSurfaceSlot;
use crate::blend::fillet_solver::p1::RolledEdge;
use crate::blend::fillet_solver::p1::RolloverProof;
use crate::blend::fillet_solver::p1::SeamDomain;
use crate::blend::fillet_solver::p5::{edge_bounds_material, is_concave_edge};
use crate::blend::fillet_tangent_rollover::{tangent_rollover_supports, Rollover};
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ANG_TOL_RAD;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::knots::Side as KnotSide;
use crate::query::api_queries::face_normal_at_uv;
use crate::surface::offset_surface::SS_UNKNOWN;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p1 as face_p1;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, Brep, EdgeId, FaceId, VertexId};

pub const OP: &str = "blend::fillet_executive::session::tangent_rollover";

/// A reviewed defect of the roll-over ([`BlendFailure::Defect`]), `why` saying why, with
/// `status` (`SM_ERR`, or `SM_ERR_NULL_POINTER` for upstream's `NER`). Its origin is the
/// caller's line.
#[track_caller]
pub fn defect(why: &'static str, status: i32) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(status)
        .into_error()
}

/// Why a constant round's solver has both offset surfaces: the solver is set up with one on
/// each side, and a roll-over replaces one, never removes it.
pub const SOLVER_OFFSETS: &str = "a round's solver has no offset surface on a side: the solver is set \
     up with one on each side, and a roll-over replaces one, never removes it";

/// Whether `edge` is geometrically curved along its interval (rather than a straight line
/// segment, regardless of curve kind or parameterization speed), so the closed-form straight-edge
/// rollover [`tangent_rollover_supports`] does not cover it.
///
/// # Errors
/// Those of the curve lookup, interval lookup, and evaluations.
pub fn edge_is_curved(k: &Kernel, target: &Brep, edge: EdgeId) -> Result<bool> {
    let Some(curve) = edge::evaluation_curve(target, edge)? else {
        return Ok(false);
    };
    if probe(curve.is_line(k, LINE_SAMPLES, CURVE_TOL))?
        .flatten()
        .is_some()
    {
        return Ok(false);
    }
    let ivl = edge::interval(target, edge)?;
    let (t0, t1) = (ivl.min(), ivl.max());
    if !t0.is_finite() || !t1.is_finite() || t0 >= t1 {
        return Ok(false);
    }
    let p0 = curve.evaluate_point(k, t0)?;
    let p1 = curve.evaluate_point(k, t1)?;
    let chord = p1 - p0;
    let len = chord.length();
    let tol = target.tolerance().max(1.0e-6);
    if !len.is_finite() || len <= tol {
        for frac in [0.25, 0.5, 0.75] {
            let pt = curve.evaluate_point(k, ivl.evaluate(frac))?;
            if pt.distance(p0) > tol {
                return Ok(true);
            }
        }
        return Ok(false);
    }
    let dir = chord * (1.0 / len);
    for i in 1..10_u32 {
        let t = ivl.evaluate(f64::from(i) / 10.0);
        let pt = curve.evaluate_point(k, t)?;
        let v = pt - p0;
        let off_line = (v - dir * v.dot(dir)).length();
        if off_line > tol {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The vertices of the edges of `face`.
///
/// # Errors
/// Those of the topology queries.
pub fn face_vertices(target: &Brep, face: FaceId) -> Result<Vec<VertexId>> {
    let mut out = Vec::new();
    for e in face_p4::edges(target, face, None, false, None)? {
        out.extend(edge::vertices(target, e, None)?.into_iter().flatten());
    }
    Ok(out)
}

/// A round's closed-form decision ([`tangent_rollover_supports`]): the face it rolls onto on
/// each side, or `None` for a round outside the sections it decides.
pub type Decision = Option<[Option<Rollover>; 2]>;

/// Whether a round of several is apart from the others ([`FilletSession::round_apart`]).
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Apart {
    /// Another round meets it where its rollover would not be checked: decided by its ball's
    /// sections.
    No,
    /// No other round's edge has a vertex on a face it may roll off, nor on a face it may
    /// roll onto other than away from the edge it rolls over (where the bands' check compares
    /// that round's band with this round's rolled rail).
    Clear,
}

/// The intervals a round's edge is cut into to tell where its ball's contacts lie: the ball's
/// section is solved at each cut, the edge's ends among them.
pub const SAMPLES: u32 = 16;

/// What a solver rolls over with: its filleted edge, the face of each rail's edge use, each
/// rail's signed offset and the tangency tolerance.
pub struct Inputs {
    pub edge: EdgeId,
    pub faces: [FaceId; 2],
    pub offsets: [f64; 2],
    pub tangency: f64,
    /// A chamfer's linear section: it rolls over a smooth far edge only, never onto a sharp
    /// one, where a concave chamfer keeps the cliff edge and ends flush with the wall continued
    /// (docs/generic-blend.md §3.4).
    pub chamfer: bool,
    /// The session builds the pieces of edges split where their ball's contact crosses a
    /// tangent seam (`FilletSession::set_seam_split`): only then does a piece's end on that
    /// seam roll over as such (the section walk, [`end_contact_beside`], [`end_on_far_edge`],
    /// the second hop and the other side's trial in [`rails_wholly_past`], and
    /// [`seam_section_end`]); every other round rolls over as before.
    pub seam_split: bool,
}

/// Halvings of the step from one section to the next where the ball's centre leaves the
/// previous one's neighbourhood ([`section_walked`]).
pub const WALK_HALVINGS: u32 = 4;

/// A rail's contact: its offset surface's base point at `uv`, read past the base's domain as
/// the offset is extended. Where the rail may roll onto a sharp far edge (`onto_edge`) every
/// way: a ball held past the sharp end of its face touches the base's extension there.
/// Otherwise only round a periodic direction (`OffsetSurface::is_periodic`), which the
/// extension wraps, so past the seam the base is itself; in any other direction `uv` is held to
/// the domain, so a contact past the surface's end is read at the end and a ball touching the
/// extension there misses it ([`is_ball_at`]). A closed surface whose seam is only C0 is not
/// periodic: the extension does not wrap it but runs on past the seam, as past an open end.
/// That extension is no face of the body: a round of a chain can touch an open round's
/// extension a hair past the smooth edge it ends at, where the next round of the chain crosses
/// back onto the round itself; rolled onto the face beyond, its rail would end at that round,
/// which the acceptance ([`rail_within_face`]) refuses, while the trace on the extension builds
/// it (#26014). A piece of an edge split at a tangent seam reads a plane's, cone's, sphere's or
/// torus's contact unclamped too ([`read_past`]).
///
/// # Errors
/// Those of the domain and the evaluation.
pub fn contact_at(
    k: &Kernel,
    offset: &crate::surface::offset_surface::OffsetSurface,
    uv: Point2,
    onto_edge: bool,
) -> Result<Point3> {
    let mut at = uv;
    if !onto_edge {
        let domain = offset.base_surface().natural_uv_domain_with_nurb(k)?;
        let [periodic_u, periodic_v] = offset.is_periodic();
        if periodic_u == 0 {
            at.x = at.x.max(domain.min().x).min(domain.max().x);
        }
        if periodic_v == 0 {
            at.y = at.y.max(domain.min().y).min(domain.max().y);
        }
    }
    offset.base_point_extending_for_call(k, at)
}

/// Whether a point of `face` (of the face as trimmed, not only of its surface) lies within
/// `want` of `p`. The certified lower bound of the distance over the surface's box
/// ([`crate::query::distance_bound::face_distance_lower_bound`]) only rejects: a contact over
/// a hole in the face, or past its trims, can bound zero there. A point is near only with a
/// witness on the face itself: the surface's foot from `p` within `want` of it and classified
/// in the face or on its boundary ([`point_on_face`]), or the nearest point of one of the
/// face's edges within `want`.
///
/// # Errors
/// Those of the bound, the lookups, the drop, the classification and the edge solves.
pub fn face_within(k: &Kernel, target: &mut Brep, face: FaceId, p: Point3, want: f64) -> Result<bool> {
    let lower = crate::query::distance_bound::face_distance_lower_bound(k, target, face, p, want)?;
    if lower.is_nan() || lower > want {
        return Ok(false);
    }
    if let Some(surface) = crate::topology::face::p2::surface(target, face)? {
        let surface = surface.clone_for_evaluation()?;
        let face_domain = crate::topology::face::p2::uv_domain(target, face)?;
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let tolerance = target.tolerance();
        if point_on_face(
            k,
            target,
            face,
            &surface,
            &face_domain,
            &domain,
            p,
            want,
            tolerance,
            false,
        )? {
            return Ok(true);
        }
    }
    for e in crate::topology::face::p4::edges(target, face, None, false, None)? {
        if crate::query::edge::closest_point(k, target, e, p)?.is_some_and(|c| c.distance <= want) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether `surface` continues past its box as itself, exactly: a plane, cone, sphere or torus
/// (definitions-and-certificates.md §6.4).
pub fn extends_as_itself(surface: &Surface) -> bool {
    matches!(
        surface.kind(),
        SurfaceKind::Plane(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
    )
}

/// How `uv` on `face`'s surface classifies against the face, within `tolerance`: in it, on its
/// boundary, or off it (`Unknown` or `Nothing`).
pub fn classify(
    k: &Kernel,
    target: &mut Brep,
    face: FaceId,
    uv: Point2,
    tolerance: f64,
) -> Result<PointClassType> {
    let mut class = PointClassification::<EntityRef>::new(tolerance);
    crate::query::face::p2::point_classify(
        k,
        target,
        face,
        uv,
        &mut class,
        crate::query::face::p2::PointClassifyOptions {
            src_zone_tol_3d: tolerance,
            do_boundary_intersections: true,
            use_uv_classification: true,
            ..crate::query::face::p2::PointClassifyOptions::default()
        },
    )?;
    Ok(class.point_class())
}

/// The section side of rail `rail` (0 the first).
pub fn side_of(rail: usize) -> SrfIndex {
    if rail == 0 {
        SrfIndex::First
    } else {
        SrfIndex::Second
    }
}

/// Whether a point classified `class` lies off the face.
pub fn off(class: PointClassType) -> bool {
    matches!(class, PointClassType::Unknown | PointClassType::Nothing)
}

/// A probe's result: a failure (a solve, a classification or a query that errs) finds nothing,
/// and only [`SolidError::Unported`] and a cancellation are passed on.
pub fn probe<T>(result: Result<T>) -> Result<Option<T>> {
    match result {
        Ok(value) => Ok(Some(value)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// Each edge's tangency test ([`test_manifold_tangent_rollover`], probed) at a tangency
/// tolerance (its bits), kept for one pass of [`FilletSession::roll_over_tangent_edges`]: the
/// body does not change in that pass, while every round's tests ask it again of each edge of
/// the faces beside it (408 rims in one face: each of the face's 1632 edges, once a round, in
/// two tests: #6478).
///
/// With them, each face's smooth edges at a tolerance ([`smooth_edges`]): a round beside a face of
/// many edges reads the few the rail may roll over, not all of them each round (#6478).
#[derive(Default)]
pub struct Tangency {
    tests: BTreeMap<(EdgeId, u64), Option<(bool, bool)>>,
    smooth: BTreeMap<(FaceId, u64), Vec<(EdgeId, bool)>>,
}

/// The edges of `face`, in its edge order, counted as listed ([`Kernel`]'s
/// `rollover_edge_visits`).
///
/// # Errors
/// Those of listing the face's edges.
pub fn listed(k: &Kernel, target: &Brep, face: FaceId) -> Result<Vec<EdgeId>> {
    let edges = face_p4::edges(target, face, None, false, None)?;
    k.work_counters
        .add_rollover_edge_visits(u64::try_from(edges.len()).unwrap_or(u64::MAX));
    Ok(edges)
}

/// The edges of `face`, in its edge order, whose probed tangency test at `tol` ([`tangency_of`])
/// finds the faces beside them meeting tangentially, each with the test's opposite-normals
/// answer: listed once in the pass, as the tests are kept for it.
///
/// # Errors
/// Those of listing the face's edges; [`SolidError::Unported`] and a cancellation from the tests.
pub fn smooth_edges(
    k: &Kernel,
    target: &mut Brep,
    face: FaceId,
    tol: f64,
    known: &mut Tangency,
) -> Result<Vec<(EdgeId, bool)>> {
    let key = (face, tol.to_bits());
    if let Some(made) = known.smooth.get(&key) {
        return Ok(made.clone());
    }
    let mut made = Vec::new();
    for e in listed(k, target, face)? {
        if let Some((true, opposite)) = tangency_of(k, target, e, tol, known)? {
            made.push((e, opposite));
        }
    }
    known.smooth.insert(key, made.clone());
    Ok(made)
}

/// The probed tangency test of `e` at `tol`, from `known` when it was made in this pass.
///
/// # Errors
/// [`SolidError::Unported`] and a cancellation from the test.
pub fn tangency_of(
    k: &Kernel,
    target: &mut Brep,
    e: EdgeId,
    tol: f64,
    known: &mut Tangency,
) -> Result<Option<(bool, bool)>> {
    let key = (e, tol.to_bits());
    if let Some(&made) = known.tests.get(&key) {
        return Ok(made);
    }
    let made = probe(test_manifold_tangent_rollover(k, target, e, tol))?;
    known.tests.insert(key, made);
    Ok(made)
}

/// The bisection steps of [`rolled_end_unbuilt`] on the ball's radius.
pub const LIMIT_BISECTIONS: usize = 40;

/// The sides of a round whose ball's contact lies off its face at every section, with each
/// side's candidate edges to roll over.
pub struct Sides {
    /// The filleted edge's curve.
    pub curve: Curve,
    /// The edge parameters of the sections.
    pub ts: Vec<f64>,
    /// Each side's edges of its face but the filleted one, tangent to the face beyond within
    /// the tangency tolerance, in the face's edge order.
    pub candidates: [Vec<Rollover>; 2],
    /// Whether each side's contact lies off its face at every section.
    pub wholly_off: [bool; 2],
    /// Whether only rolls onto an edge were looked for: a lone round the closed form leaves
    /// unrolled, with a sharp far edge ([`sharp_far_edge`]).
    pub onto_edge_only: bool,
    /// Whether each side may roll onto a sharp far edge, so its contact is read past its
    /// base's domain ([`is_ball_at`]).
    pub onto: [bool; 2],
}

/// Whether the non-tangent edge `e` is convex on its material side, so the round may roll onto it.
///
/// # Errors
/// Those of the concavity test.
pub fn convex_far_edge(k: &Kernel, target: &mut Brep, e: EdgeId) -> Result<bool> {
    Ok(edge_bounds_material(target, e)? && !is_concave_edge(k, target, e)?)
}

/// `copy`, made from `target` at its first use.
///
/// # Errors
/// Those of the geometry copies.
pub fn copy_of<'c>(copy: &'c mut Option<Brep>, target: &Brep) -> Result<&'c mut Brep> {
    match copy {
        Some(b) => Ok(b),
        slot @ None => Ok(slot.insert(target.clone_standing_for_self()?)),
    }
}

/// Whether the round's own edge is concave on its material side; only then may it roll onto an edge.
///
/// # Errors
/// Those of the concavity test.
pub fn own_edge_concave(k: &Kernel, target: &mut Brep, inputs: &Inputs) -> Result<bool> {
    Ok(edge_bounds_material(target, inputs.edge)? && is_concave_edge(k, target, inputs.edge)?)
}

/// Whether a face of `inputs` has a sharp convex far edge the round may roll onto: a
/// non-tangent edge with a face beyond, convex as seen from the round ([`convex_far_edge`]),
/// for a concave round only.
///
/// # Errors
/// Those of the topology queries and the tangency and convexity tests.
pub fn sharp_far_edge(k: &Kernel, target: &Brep, inputs: &Inputs) -> Result<bool> {
    // its tests build edge uses' UV trims, which a round that does not roll leaves as they were
    let mut copy = target.clone_standing_for_self()?;
    let target = &mut copy;
    if !own_edge_concave(k, target, inputs)? {
        return Ok(false);
    }
    for &face in &inputs.faces {
        for e in face_p4::edges(target, face, None, false, None)? {
            if e == inputs.edge {
                continue;
            }
            let Some((tangent, _)) = probe(test_manifold_tangent_rollover(
                k,
                target,
                e,
                inputs.tangency,
            ))?
            else {
                continue;
            };
            let has_beyond = edge::faces(target, e, None)?.iter().any(|&f| f != face);
            if !tangent && has_beyond && convex_far_edge(k, target, e)? {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// The support a rail rolls onto an edge on, with the rollover it takes (its sign from the
/// support's offset), or `None` where the edge's pipe has none ([`edge_pipe_support`]).
///
/// # Errors
/// Those of [`edge_pipe_support`].
pub fn onto_edge_roll(
    k: &Kernel,
    target: &Brep,
    inputs: &Inputs,
    rail: usize,
    rollover: Rollover,
) -> Result<Option<(Surface, FanParameter, Rollover, bool)>> {
    let Some(support) = edge_pipe_support(k, target, inputs, rail, rollover)? else {
        return Ok(None);
    };
    let Some(&offset) = inputs.offsets.get(rail) else {
        return Ok(None);
    };
    let opposite_normals = support.offset * offset < 0.0;
    let swept = support.swept();
    Ok(Some((
        support.surface,
        support.fan,
        Rollover {
            opposite_normals,
            ..rollover
        },
        swept,
    )))
}

/// The outward unit normal of `face` at the point of its surface nearest `point`, on the side of
/// its void region; `None` where the face has no surface, the drop fails or no use of it faces
/// a void.
///
/// # Errors
/// Those of the drop, the topology queries and the normal's evaluation.
pub fn outward_normal_near(
    k: &Kernel,
    target: &Brep,
    face: FaceId,
    point: Point3,
) -> Result<Option<Vec3>> {
    let Some(surface) = crate::topology::face::p2::surface(target, face)? else {
        return Ok(None);
    };
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let dropped =
        surface.drop_point::<NoObject>(k, point, &domain, &DropPointOptions::default())?;
    if !dropped.success {
        return Ok(None);
    }
    let Some(away) = crate::blend::contact_crossings::void_faceuse(target, face)? else {
        return Ok(None);
    };
    Ok(Some(
        face_normal_at_uv(k, target, face, dropped.result_uv, away)?.value,
    ))
}

/// The pipe about `rollover.edge` as `rail`'s support: its fan runs from the faces' outward
/// normals at the edge's middle, the rolled-off face `inputs.faces[rail]` and `rollover.face`
/// (`None` where a face has no surface or the drop fails), with those normals.
fn edge_pipe_support(
    k: &Kernel,
    target: &Brep,
    inputs: &Inputs,
    rail: usize,
    rollover: Rollover,
) -> Result<Option<EdgeSupport>> {
    let Some(curve) = edge::evaluation_curve(target, rollover.edge)? else {
        return Ok(None);
    };
    let ivl = edge::interval(target, rollover.edge)?;
    let at = ivl.evaluate(0.5);
    let middle = curve.evaluate_point(k, at)?;
    let (Some(&offset), Some(&rolled_off)) = (inputs.offsets.get(rail), inputs.faces.get(rail))
    else {
        return Ok(None);
    };
    let mut normals = [Vec3::UNDEF; 2];
    for (normal, face) in normals.iter_mut().zip([rolled_off, rollover.face]) {
        let Some(n) = outward_normal_near(k, target, face, middle)? else {
            return Ok(None);
        };
        *normal = n;
    }
    // a pipe swept about a curve that is neither a line nor a circle is asked to lie within a
    // hundredth of the body's tolerance of the exact one ([`PIPE_FIT`])
    let fit = target.tolerance() * PIPE_FIT;
    let Some(support) = edge_support(k, &curve, ivl, normals, at, offset.abs(), fit)? else {
        return Ok(None);
    };
    // a swept pipe is not clipped where it folds, as a torus is: the tube of the ball's radius
    // over the faces' outward fan is proved regular all along the edge, or it is no support.
    // The proof runs on a standing copy, as the trial that first builds this support does, so
    // the trial and the roll it decides take the same answer.
    if support.swept() {
        let mut copy = target.clone_standing_for_self()?;
        let Some(eu) = crate::topology::edgeuse::p1::primary_edgeuse(&copy, rollover.edge)? else {
            return Ok(None);
        };
        let regular = probe(crate::query::tangent_edge::tube_regularity(
            k,
            &mut copy,
            eu,
            offset.abs(),
            true,
        ))?;
        if regular != Some(crate::query::tangent_edge::TubeRegularity::Regular) {
            return Ok(None);
        }
    }
    Ok(Some(support))
}

/// The share of the body's tolerance the sweep is asked to keep a pipe about a sharp edge's
/// curve within the exact pipe ([`edge_support`]): a hundredth, so the rail traced on it is
/// left nearly all of the bound [`rail_on_edge`] checks it on the edge by (the solver's fit and
/// twice the edge's zone, each at least the body's tolerance). It is the sweep's asked fit, not
/// a proved one: the rail is checked on the edge after the trace, and each section's ball in
/// the faces' own fan ([`carried_rolled`]).
const PIPE_FIT: f64 = 0.01;

/// Whether the direction `to` lies in the fan between the unit normals `n0` and `n1`, each
/// at least `tol` radians from it.
///
/// # Errors
/// Those of the unit direction of `to` (a zero vector).
pub fn in_fan(to: Vec3, n0: Vec3, n1: Vec3, tol: f64) -> Result<bool> {
    let d = to.unitize()?;
    let angle = |a: Vec3, b: Vec3| crate::math::det::acos(a.dot(b).clamp(-1.0, 1.0));
    let (a0, a1, a01) = (angle(d, n0), angle(d, n1), angle(n0, n1));
    Ok(a0 >= tol && a1 >= tol && (a0 + a1 - a01).abs() <= tol)
}

/// A side rolled onto an edge, as [`carried_rolled`] tests its balls: the edge's support, the
/// parameter that runs over its fan and that parameter's range, and whether the support is
/// swept about a curve that is neither a line nor a circle ([`EdgeSupport::swept`]).
pub type RolledFan = (Surface, FanParameter, f64, f64, bool);

/// The most boxes [`nurb_offset_unfolded`] encloses for one face.
const FOLD_BOXES: usize = 131_072;

/// The most times one of [`nurb_offset_unfolded`]'s boxes is halved.
const FOLD_DEPTH: u32 = 32;

/// Whether the offset of `face`'s surface by `offset` (along the surface's normal, as
/// [`crate::blend::fillet_tangent_rollover`]'s fold test takes it) is proved regular and not
/// inside out at every point of the face's parameter box ([`nurb_offset_unfolded`]). Only a
/// surface whose NURB is the surface (a B-spline, a plane, a cone, a sphere, a torus, a surface
/// of revolution or of extrusion; not a net standing in for a definition) is judged. The
/// offset is taken along the NURB's normal `Su x Sv`: the surface's normal is that or its
/// reverse over the whole surface, read at `at`, a point of the face, where the two must agree
/// to within 60 degrees. Anything else is not proved.
///
/// # Errors
/// Those of the evaluations, the NURB and the bound; a cancellation.
pub fn offset_proved_regular(
    k: &Kernel,
    target: &Brep,
    face: FaceId,
    offset: f64,
    at: Point2,
) -> Result<bool> {
    use crate::surface::surface::SurfaceKind;
    let Some(surface) = crate::topology::face::p2::surface(target, face)? else {
        return Ok(false);
    };
    let exact = matches!(
        surface.kind(),
        SurfaceKind::BSpline(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
    );
    if !exact || !offset.is_finite() {
        return Ok(false);
    }
    let Some(with) = crate::topology::brep::p3::with_nurb(k, surface)? else {
        return Ok(false);
    };
    let Some(nurb) = with.gw_nurb() else {
        return Ok(false);
    };
    let [_, du, dv, _, _, _] = surface.evaluate_2nd_derivatives(k, at, true, true)?;
    let n = surface.evaluate_normal(
        k,
        at,
        crate::nurbs::knots::Side::Left,
        crate::nurbs::knots::Side::Left,
    )?;
    let cross = du.cross(dv);
    let (facing, length) = (cross.dot(n), cross.length());
    if facing.is_nan() || length.is_nan() || facing.abs() <= 0.5 * length {
        return Ok(false);
    }
    let d = if facing > 0.0 { offset } else { -offset };
    let domain = crate::topology::face::p2::uv_domain(target, face)?;
    let uv_box = [domain.min.x, domain.max.x, domain.min.y, domain.max.y];
    nurb_offset_unfolded_once(k, nurb, d, uv_box)
}

/// [`nurb_offset_unfolded`], answered from the kernel's certificates where it was asked of the
/// same net, distance and box before (`Proof::OffsetUnfolded`): its answer is a fact about those
/// numbers, read by no setting of the kernel's, so it is kept as proved.
///
/// # Errors
/// A cancellation, which keeps nothing.
pub fn nurb_offset_unfolded_once(
    k: &Kernel,
    nurb: &crate::nurbs::srf_basic::Surface,
    d: f64,
    uv_box: [f64; 4],
) -> Result<bool> {
    use crate::geom::certificates::{key_of_content, proved_once, Proof, Rigor};
    let [u0, u1, v0, v1] = uv_box;
    let key = key_of_content(k, Proof::OffsetUnfolded, &[nurb], &[d, u0, u1, v0, v1]);
    let verdict = proved_once(k, key, Rigor::Proved, || {
        Ok(f64::from(u8::from(nurb_offset_unfolded(
            k, nurb, d, uv_box,
        )?)))
    })?;
    Ok(verdict > 0.5)
}

/// Whether the offset of the NURB surface `nurb` by `d` along its normal `Su x Sv` is proved
/// regular and not inside out at every point of the parameter box `uv_box` (`[u0, u1, v0,
/// v1]`, within the knots' range): both factors `1 - k_i d` positive, `k_i` the principal
/// curvatures along that normal. That holds at a point exactly where `I - d II` is positive
/// definite (`II v = k I v` gives `v.(I - d II) v = (1 - k d) v.I v`), and with `X = |Su x
/// Sv|` (`II` is the unnormalised form over `X`) where `A = X I - d II'` is: `A11 > 0` and
/// `det A > 0`. Both are proved on boxes by rounded interval arithmetic
/// ([`crate::blend::fillet_section::interval`]) over the partials' enclosures
/// ([`nurbs_partials_over_box`]), each box within one polynomial piece (the box is first cut
/// at the knot lines inside it), at every point of the box: no point is sampled and no sign is
/// carried across a knot, where a C1 surface's curvature can jump. A box neither proved nor
/// refused is halved across `u` or `v`, whichever halving leaves it nearer to proved; a box
/// where `A11` or `det A` is proved negative refuses. At most [`FOLD_BOXES`] boxes are
/// enclosed, each halved at most [`FOLD_DEPTH`] times, on an explicit stack; past either, or
/// for a non-finite value anywhere in the net, its knots or `d`, nothing is proved.
///
/// Past [`FOLD_ALONE`] halved boxes the open ones are halved a batch at a time on the kernel's
/// workers ([`solidcore_kernel::work_out_beside`]). The answer is the same in any order: which
/// boxes are enclosed follows from each box alone, and it is `true` only where every one of them
/// is proved within both limits.
///
/// # Errors
/// A cancellation.
pub fn nurb_offset_unfolded(
    k: &Kernel,
    nurb: &crate::nurbs::srf_basic::Surface,
    d: f64,
    uv_box: [f64; 4],
) -> Result<bool> {
    Ok(nurb_offset_unfolded_counted(k, nurb, d, uv_box, FOLD_ALONE)?.is_some())
}

/// [`nurb_offset_unfolded`], its first `alone` halvings one by one: how many boxes it enclosed
/// where every one of them is proved, else `None`.
pub fn nurb_offset_unfolded_counted(
    k: &Kernel,
    nurb: &crate::nurbs::srf_basic::Surface,
    d: f64,
    uv_box: [f64; 4],
    alone: usize,
) -> Result<Option<usize>> {
    if !d.is_finite() {
        return Ok(None);
    }
    // the enclosures' min and max folds drop a NaN: none may reach them
    let finite_knots = nurb
        .u_knots()
        .iter()
        .chain(nurb.v_knots())
        .all(|x| x.is_finite());
    let finite_net = nurb
        .cpts()
        .iter()
        .flatten()
        .all(|c| c.x.is_finite() && c.y.is_finite() && c.z.is_finite() && c.w.is_finite());
    if !finite_knots || !finite_net {
        return Ok(None);
    }
    let [u0, u1, v0, v1] = uv_box;
    let (Some(&ku0), Some(&ku1), Some(&kv0), Some(&kv1)) = (
        nurb.u_knots().first(),
        nurb.u_knots().last(),
        nurb.v_knots().first(),
        nurb.v_knots().last(),
    ) else {
        return Ok(None);
    };
    let within = ku0 <= u0 && u0 < u1 && u1 <= ku1 && kv0 <= v0 && v0 < v1 && v1 <= kv1;
    if !within {
        return Ok(None);
    }
    let Ok(net) = crate::offset::construction::sheets::witness_net(nurb) else {
        return Ok(None);
    };
    // the box cut at the knot lines inside it: each cell on one polynomial piece
    let cuts = |knots: &[f64], lo: f64, hi: f64| {
        let mut at = vec![lo];
        for &x in knots {
            if x > lo && x < hi && at.last() != Some(&x) {
                at.push(x);
            }
        }
        at.push(hi);
        at
    };
    let (us, vs) = (cuts(nurb.u_knots(), u0, u1), cuts(nurb.v_knots(), v0, v1));
    let mut examined = 0usize;
    let mut stack: Vec<OpenBox> = Vec::new();
    for (&a, &b) in us.iter().zip(us.iter().skip(1)) {
        for (&c, &e) in vs.iter().zip(vs.iter().skip(1)) {
            k.check_cancelled(OP)?;
            examined += 1;
            if examined > FOLD_BOXES {
                return Ok(None);
            }
            let cell = [a, b, c, e];
            match unfolded_on(&net, d, cell) {
                Unfolded::Proved => {}
                Unfolded::Refused => return Ok(None),
                Unfolded::Open(open) => stack.push((cell, 0, open)),
            }
        }
    }
    let mut halved = 0usize;
    while !stack.is_empty() {
        k.check_cancelled(OP)?;
        let batch = if halved < alone || solidcore_kernel::works_alone(k) {
            1
        } else {
            FOLD_BATCH
        };
        let mut shares: Vec<Vec<OpenBox>> = Vec::new();
        let mut taken = 0usize;
        while taken < batch {
            let most = FOLD_SHARE.min(batch - taken);
            let share: Vec<OpenBox> = std::iter::from_fn(|| stack.pop()).take(most).collect();
            if share.is_empty() {
                break;
            }
            taken += share.len();
            shares.push(share);
        }
        halved += taken;
        examined += 4 * taken;
        let too_deep = |&(_, depth, _): &OpenBox| depth >= FOLD_DEPTH;
        if examined > FOLD_BOXES || shares.iter().flatten().any(too_deep) {
            return Ok(None);
        }
        let halve_all = |share: &[OpenBox]| -> Option<Vec<OpenBox>> {
            let mut left = Vec::new();
            for &item in share {
                left.extend(halve_open(&net, d, item)?);
            }
            Some(left)
        };
        let beside = if shares.len() > 1 {
            solidcore_kernel::work_out_beside(k, shares.len(), |wk, i| {
                wk.check_cancelled(OP)?;
                Ok(shares.get(i).and_then(|share| halve_all(share)))
            })
        } else {
            None
        };
        let answers: Vec<Result<Option<Vec<OpenBox>>>> = match beside {
            Some(made) => made.into_iter().map(|answer| answer.take(k)).collect(),
            None => shares.iter().map(|share| Ok(halve_all(share))).collect(),
        };
        for answer in answers {
            match answer? {
                Some(left) => stack.extend(left),
                None => return Ok(None),
            }
        }
    }
    Ok(Some(examined))
}

/// How many boxes [`nurb_offset_unfolded`] halves one by one before it hands batches of them to
/// the kernel's workers: most faces are proved, or refused, within a few.
const FOLD_ALONE: usize = 128;

/// The most open boxes of one batch.
pub const FOLD_BATCH: usize = 256;

/// The boxes of a batch one worker takes at a time (some tenths of a millisecond).
const FOLD_SHARE: usize = 16;

/// A box [`nurb_offset_unfolded`] has yet to prove: its sides, how often it was halved, and what
/// chooses how to halve it.
pub type OpenBox = ([f64; 4], u32, Open);

/// The halves of the open box `(cell, depth, open)` still open: it is halved across `u` or across
/// `v`, whichever leaves its halves the nearer to proved (the larger of the two halvings' least
/// lower bound; on a tie, across its larger extent). `None` where a half is refused, either way.
fn halve_open(
    net: &crate::blend::fillet_section::station::Nurbs,
    d: f64,
    (cell, depth, open): OpenBox,
) -> Option<Vec<OpenBox>> {
    let [a, b, c, e] = cell;
    let (mu, mv) = (0.5 * (a + b), 0.5 * (c + e));
    let mut best: Option<((f64, f64), Halving)> = None;
    let across = [
        ([[a, mu, c, e], [mu, b, c, e]], open.u_extent),
        ([[a, b, c, mv], [a, b, mv, e]], open.v_extent),
    ];
    for (halves, extent) in across {
        let judged = halves.map(|half| (half, unfolded_on(net, d, half)));
        let mut least = f64::INFINITY;
        for (_, verdict) in &judged {
            match verdict {
                Unfolded::Proved => {}
                Unfolded::Refused => return None,
                Unfolded::Open(o) => least = least.min(o.score),
            }
        }
        let better = best.as_ref().is_none_or(|((score, longest), _)| {
            least > *score || (least == *score && extent > *longest)
        });
        if better {
            best = Some(((least, extent), judged));
        }
    }
    let mut left = Vec::new();
    for (half, verdict) in best.map(|(_, judged)| judged).into_iter().flatten() {
        if let Unfolded::Open(o) = verdict {
            left.push((half, depth + 1, o));
        }
    }
    Some(left)
}

/// A box halved, each half with [`unfolded_on`]'s answer.
type Halving = [([f64; 4], Unfolded); 2];

/// [`unfolded_on`]'s answer for one box.
pub enum Unfolded {
    /// Regular and not inside out at every point of the box.
    Proved,
    /// Proved to fold or turn inside out somewhere in the box, or not enclosed.
    Refused,
    /// Neither, with what chooses how to halve the box.
    Open(Open),
}

/// An open box of [`nurb_offset_unfolded`]: what chooses how to halve it.
#[derive(Debug, Clone, Copy)]
pub struct Open {
    /// The lesser of the two lower bounds (`A11`, `det A`; minus infinity where the normal is
    /// not proved non-zero).
    score: f64,
    /// Its extent across `u`: its side times the largest magnitude of `Su` over it.
    u_extent: f64,
    /// Its extent across `v`.
    v_extent: f64,
}

/// [`nurb_offset_unfolded`]'s test on the box `[ua, ub] x [va, vb]` of the net `net`.
fn unfolded_on(
    net: &crate::blend::fillet_section::station::Nurbs,
    d: f64,
    [ua, ub, va, vb]: [f64; 4],
) -> Unfolded {
    use crate::blend::fillet_section::interval::Ivl;
    use crate::blend::fillet_section::series::V3;
    let dot = |a: V3<Ivl>, b: V3<Ivl>| a.x * b.x + a.y * b.y + a.z * b.z;
    let Ok(p) = crate::blend::fillet_section::certificate::nurbs_partials_over_box(
        net, ua, ub, va, vb, 2, 0,
    ) else {
        return Unfolded::Refused;
    };
    let (su, sv) = (p.at(1, 0), p.at(0, 1));
    let size = |a: V3<Ivl>| a.x.mag().max(a.y.mag()).max(a.z.mag());
    let open = |score: f64| {
        Unfolded::Open(Open {
            score,
            u_extent: (ub - ua) * size(su),
            v_extent: (vb - va) * size(sv),
        })
    };
    let normal = V3 {
        x: su.y * sv.z - su.z * sv.y,
        y: su.z * sv.x - su.x * sv.z,
        z: su.x * sv.y - su.y * sv.x,
    };
    let x2 = dot(normal, normal);
    if !x2.is_positive() {
        return open(f64::NEG_INFINITY);
    }
    let x = x2.sqrt();
    let di = Ivl::from(d);
    let a11 = x * dot(su, su) - di * dot(p.at(2, 0), normal);
    let a12 = x * dot(su, sv) - di * dot(p.at(1, 1), normal);
    let a22 = x * dot(sv, sv) - di * dot(p.at(0, 2), normal);
    let det = a11 * a22 - a12 * a12;
    if a11.hi < 0.0 || det.hi < 0.0 {
        return Unfolded::Refused;
    }
    if a11.is_positive() && det.is_positive() {
        Unfolded::Proved
    } else if a11.lo.is_nan() || det.lo.is_nan() {
        open(f64::NEG_INFINITY)
    } else {
        open(a11.lo.min(det.lo))
    }
}

/// The most pieces one rolled rail is cut into for one face's bound ([`rail_clear_of`]).
const RAIL_PIECES: usize = 512;

/// The most times one rolled rail's piece is halved ([`rail_clear_of`]).
const RAIL_DEPTH: u32 = 24;

/// The curve of rail `rail` of the fillet B-rep `pseudo` and its trimmed span `[lo, hi]`, or `None`
/// where the span is empty or not finite.
///
/// # Errors
/// Those of the curve and interval lookups.
fn rail_span(pseudo: &FilletBrep, rail: EdgeId) -> Result<Option<(Curve, f64, f64)>> {
    let fillets = pseudo.brep();
    let Some(curve) = edge::curve(fillets, rail)?.cloned() else {
        return Ok(None);
    };
    // `trim_rail_and_uv_curves` trims `curve` in place without rewriting `edge::interval`:
    // intersect the edge interval with the curve's natural interval so we always inspect the
    // trimmed rail span.
    let nat = curve.natural_interval();
    let edge_ivl = edge::interval(fillets, rail)?;
    let (lo, hi) = if edge_ivl.min().is_finite()
        && edge_ivl.max().is_finite()
        && edge_ivl.min() < edge_ivl.max()
    {
        let ilo = edge_ivl.min().max(nat.min());
        let ihi = edge_ivl.max().min(nat.max());
        if ilo < ihi {
            (ilo, ihi)
        } else {
            (nat.min(), nat.max())
        }
    } else {
        (nat.min(), nat.max())
    };
    if !lo.is_finite() || !hi.is_finite() || lo >= hi {
        return Ok(None);
    }
    Ok(Some((curve, lo, hi)))
}

/// Whether rail `rail` of the fillet B-rep `pseudo` lies on the sharp edge `edge_id` it rolled
/// onto: its middle and its trimmed ends drop onto that edge's curve within its interval and
/// within the bound [`rail_within_face`] uses for a face (`fit` and the edge's zone). The fan is
/// proved at the carry's sections, not here.
///
/// # Errors
/// Those of the lookups, the drop and the evaluations.
pub fn rail_on_edge(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    rail: EdgeId,
    edge_id: EdgeId,
    fit: f64,
) -> Result<bool> {
    let Some((curve, lo, hi)) = rail_span(pseudo, rail)? else {
        return Ok(false);
    };
    let Some(edge_curve) = edge::curve(target, edge_id)?.cloned() else {
        return Ok(false);
    };
    let edge_ivl = edge::interval(target, edge_id)?;
    let tolerance = target.tolerance();
    let zone = tolerance.max(edge::tolerance(target, edge_id)?);
    if !fit.is_finite() || !zone.is_finite() {
        return Ok(false);
    }
    let surface_tol = fit.max(tolerance);
    // rounded up: the sum and the product, gamma_2
    let gap = (surface_tol + 2.0 * zone) * (1.0 + crate::nurbs::math::gamma(2));
    for t in [0.5 * (lo + hi), lo, hi] {
        let p = curve.evaluate_point(k, t)?;
        let on = edge_curve.drop_point(
            k,
            &edge_ivl,
            p,
            None,
            crate::math::BIG_DOUBLE,
            None,
            crate::geom::global_solver::SolverOperation::Minimize,
        )?;
        if !on.success || on.parameter < edge_ivl.min() || on.parameter > edge_ivl.max() {
            return Ok(false);
        }
        let q = edge_curve.evaluate_point(k, on.parameter)?;
        if (p - q).length() > gap {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Whether the rail edge `rail` of the fillet B-rep `pseudo` lies on face `face` of `target`:
/// a point of it (its middle, dropped on the face's surface) classifies on the face, its trimmed
/// ends lie on the face (or its boundary), and the rail is farther than `fit + 2 zone` from every
/// other face across an edge of the face ([`rail_clear_of`]). Where a trimmed end terminates on an
/// adjacent face `other` (other than `orig_face`, the narrow face the rail rolled off of), the
/// rail must leave `other` strictly into `face`'s interior within a small end inset and stay
/// farther than `fit + 2 zone` from `other` over the entire interior between insets
/// ([`rail_clear_with_end_touches`]).
///
/// `fit` is the solver's fit tolerance, how far the traced rail may lie from the face's surface;
/// `zone` the largest tolerance of the face's edges, how far an edge's curve may lie from either
/// face it bounds; each is at least `target`'s tolerance. A rail without a curve or whose curve
/// has no B-spline form this proof reads, a face without a surface or with an edge that has no
/// face across and is no seam, a point farther than the fit from the face's surface, or a rail
/// that leaves the face in its interior is not proved.
///
/// # Errors
/// Those of the lookups, the evaluations, the drop, the classification and the bounds.
#[allow(clippy::too_many_arguments)]
pub fn rail_within_face(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    rail: EdgeId,
    face: FaceId,
    orig_face: Option<FaceId>,
    transferred: Option<EdgeId>,
    fit: f64,
    seam_split: bool,
) -> Result<bool> {
    let Some((curve, lo, hi)) = rail_span(pseudo, rail)? else {
        return Ok(false);
    };
    let tolerance = target.tolerance();
    if !fit.is_finite() {
        return Ok(false);
    }
    let surface_tol = fit.max(tolerance);
    let Some(surface) = crate::topology::face::p2::surface(target, face)? else {
        return Ok(false);
    };
    let surface = surface.clone_for_evaluation()?;
    let face_domain = crate::topology::face::p2::uv_domain(target, face)?;
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let middle = curve.evaluate_point(k, 0.5 * (lo + hi))?;
    if !point_on_face(
        k,
        target,
        face,
        &surface,
        &face_domain,
        &domain,
        middle,
        surface_tol,
        tolerance,
        true,
    )? {
        return Ok(false);
    }
    let Some(pieces) = rail_pieces_with_kernel(Some(k), &curve, lo, hi)? else {
        return Ok(false);
    };
    let mut others: Vec<FaceId> = Vec::new();
    let mut zone = tolerance;
    for e in face_p4::edges(target, face, None, false, None)? {
        let edge_zone = edge::tolerance(target, e)?;
        if !edge_zone.is_finite() {
            return Ok(false);
        }
        zone = zone.max(edge_zone);
        // an edge with no face across (a sheet's or a laminar edge) leaves nothing to measure
        // the crossing against; a seam (the face on both sides) bounds nothing
        let (mut across, mut uses_here) = (false, 0usize);
        for eu in edge::edgeuses(target, e, None, None)? {
            match eu1::face(target, eu)? {
                Some(f) if f == face => uses_here += 1,
                Some(f) => {
                    across = true;
                    if !others.contains(&f) {
                        others.push(f);
                    }
                }
                None => {}
            }
        }
        if !across && uses_here < 2 {
            return Ok(false);
        }
    }
    // rounded up: the sum and the product, gamma_2
    let gap = (surface_tol + 2.0 * zone) * (1.0 + crate::nurbs::math::gamma(2));
    let ctx = RailEndCheck {
        rail,
        face,
        orig_face,
        transferred,
        surface: &surface,
        face_domain: &face_domain,
        domain: &domain,
        curve: &curve,
        lo,
        hi,
        surface_tol,
        tolerance,
        gap,
        seam_split,
    };
    for other in others {
        let bound_box = trimmed_box(k, target, other)?;
        if rail_clear_of_within(k, target, other, bound_box.as_ref(), &pieces, gap)? {
            continue;
        }
        if rail_clear_of_shared_edges(target, face, other, &curve, gap)? {
            continue;
        }
        if !rail_clear_with_end_touches(k, target, pseudo, &ctx, other)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Parameters shared by [`rail_clear_with_end_touches`] and [`end_inset_clear_of`].
pub struct RailEndCheck<'a> {
    rail: EdgeId,
    face: FaceId,
    orig_face: Option<FaceId>,
    transferred: Option<EdgeId>,
    surface: &'a Surface,
    face_domain: &'a Extent2d,
    domain: &'a Extent2d,
    curve: &'a Curve,
    lo: f64,
    hi: f64,
    surface_tol: f64,
    tolerance: f64,
    gap: f64,
    /// The rail is a piece's of an edge split at a tangent seam (`FilletSolver::seam_split`):
    /// its end may touch a face across that seam ([`seam_section_end`]).
    seam_split: bool,
}

/// Whether `point` drops onto `surface` within `surface_tol` and classifies on `face` (strictly
/// interior when `interior_only`, else interior or boundary). Tries `face_domain` first so points
/// on a periodic seam land in the face's own period, falling back to `natural_domain`.
///
/// # Errors
/// Those of the drop, evaluation and classification.
#[allow(clippy::too_many_arguments)]
fn point_on_face(
    k: &Kernel,
    target: &mut Brep,
    face: FaceId,
    surface: &Surface,
    face_domain: &Extent2d,
    natural_domain: &Extent2d,
    point: Point3,
    surface_tol: f64,
    tolerance: f64,
    interior_only: bool,
) -> Result<bool> {
    for search in [face_domain, natural_domain] {
        let dropped =
            surface.drop_point::<NoObject>(k, point, search, &DropPointOptions::default())?;
        if !dropped.success {
            continue;
        }
        let foot = surface.evaluate_point(k, dropped.result_uv)?;
        let off_surface = (foot - point).length();
        if off_surface.is_nan() || off_surface > surface_tol {
            continue;
        }
        let class = classify(k, target, face, dropped.result_uv, tolerance)?;
        let on = if interior_only {
            class == PointClassType::Face
        } else {
            !off(class)
        };
        if on {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether the fillet vertex `vertex` in `pseudo` is an end of a Join's shared section
/// classified on a face other than `face` that shares an edge with it: the section where an
/// edge split at a tangent seam its ball's contact crosses ([`crate::blend::contact_crossings`])
/// passes from one round to the next, the seam between the face it is classified on and `face`.
///
/// # Errors
/// Those of the topology lookups.
fn seam_section_end(
    target: &Brep,
    pseudo: &FilletBrep,
    vertex: VertexId,
    face: FaceId,
) -> Result<bool> {
    let fv = pseudo.fillet_vertex(vertex)?;
    if !matches!(
        fv.fillet_vertex_type(),
        FilletVertexType::JoinSection | FilletVertexType::Mate
    ) {
        return Ok(false);
    }
    let Some(EntityRef::Face(f)) = fv.point_class_object() else {
        return Ok(false);
    };
    if f == face {
        return Ok(false);
    }
    rail_end_touches_face(target, pseudo, vertex, face, true)
}

/// Whether the fillet vertex `vertex` in `pseudo` classifies on a target entity incident to
/// `face` (an edge or edgeuse bounding `face`, a vertex of `face`, or `face` itself), or, with
/// `beside` (a piece of an edge split at a tangent seam), on a face that shares an edge with
/// `face`: a Join's section at a vertex where an edge was split
/// because its ball's contact crosses a tangent seam ([`crate::blend::contact_crossings`]) ends
/// on that seam, and is classified on the face on one side of it
/// (`fillet_corner::topology::join`). The caller holds the end within the gap of `face` too.
///
/// # Errors
/// Those of the topology lookups.
fn rail_end_touches_face(
    target: &Brep,
    pseudo: &FilletBrep,
    vertex: VertexId,
    face: FaceId,
    beside: bool,
) -> Result<bool> {
    let Some(entity) = pseudo.fillet_vertex(vertex)?.point_class_object() else {
        return Ok(false);
    };
    match entity {
        EntityRef::Face(f) => {
            if f == face {
                return Ok(true);
            }
            if !beside {
                return Ok(false);
            }
            for e in face_p4::edges(target, f, None, false, None)? {
                if edge::faces(target, e, None)?.contains(&face) {
                    return Ok(true);
                }
            }
            Ok(false)
        }
        EntityRef::Edge(e) => Ok(edge::faces(target, e, None)?.contains(&face)),
        EntityRef::Edgeuse(eu) => match eu1::edge(target, eu)? {
            Some(e) => Ok(edge::faces(target, e, None)?.contains(&face)),
            None => Ok(false),
        },
        EntityRef::Vertex(v) => Ok(crate::topology::vertex::faces(target, v)?.contains(&face)),
        _ => Ok(false),
    }
}

/// Finds a small parameter inset from `ctx.lo` (`at_start`) or `ctx.hi` where `ctx.curve` has
/// moved strictly clear of `other` (certified lower bound `> 1.5 * ctx.gap`) while staying
/// strictly inside `ctx.face` along the departure stub. Returns `None` if no inset up to 5% of
/// the rail's parameter span clears `other` cleanly inside `ctx.face`.
///
/// # Errors
/// Those of the evaluations, distance bounds, drops and classifications.
fn end_inset_clear_of(
    k: &Kernel,
    target: &mut Brep,
    ctx: &RailEndCheck<'_>,
    other: FaceId,
    at_start: bool,
) -> Result<Option<f64>> {
    const FRACTIONS: [f64; 7] = [1e-5, 1e-4, 1e-3, 5e-3, 1e-2, 2.5e-2, 5e-2];
    const STUB_STEPS: [f64; 3] = [0.25, 0.5, 0.75];
    let span = ctx.hi - ctx.lo;
    if !span.is_finite() || span <= 0.0 {
        return Ok(None);
    }
    let clear_want = 1.5 * ctx.gap;
    let bound_want = 2.0 * ctx.gap;
    for frac in FRACTIONS {
        let delta = frac * span;
        let t_in = if at_start {
            ctx.lo + delta
        } else {
            ctx.hi - delta
        };
        let q = ctx.curve.evaluate_point(k, t_in)?;
        // The old plane continues under a transferred rail. Measure
        // clearance from its trimmed boundary, as for the interior.
        if let Some(seam) = ctx.transferred.filter(|_| ctx.orig_face == Some(other)) {
            let point = RailPiece {
                h: vec![[q.x, q.y, q.z, 1.]],
                err: 0.,
                depth: 0,
            };
            if !clear_of_seam(k, target, seam, &[point], clear_want)? {
                continue;
            }
        } else {
            let lower = crate::query::distance_bound::face_distance_lower_bound(
                k, target, other, q, bound_want,
            )?;
            if lower.is_nan() || lower <= clear_want {
                continue;
            }
        }
        if !point_on_face(
            k,
            target,
            ctx.face,
            ctx.surface,
            ctx.face_domain,
            ctx.domain,
            q,
            ctx.surface_tol,
            ctx.tolerance,
            true,
        )? {
            continue;
        }
        if let Some(seam) = ctx.transferred.filter(|_| ctx.orig_face == Some(other)) {
            let Some(curve) = edge::curve(target, seam)? else {
                return Ok(None);
            };
            let Some((a, b)) =
                super::straight_seam(k, curve, &edge::interval(target, seam)?, CURVE_TOL)?
            else {
                return Ok(None);
            };
            let Some(normal) =
                crate::blend::carried_face::plane_normal(k, target, other, ctx.tolerance)?
            else {
                return Ok(None);
            };
            let Ok(mut inward) = normal.cross(b - a).unitize() else {
                return Ok(None);
            };
            // Orient the seam's transverse direction by the classified interior point.
            let side = (q - a).dot(inward);
            if !side.is_finite() || side.abs() <= ctx.gap {
                continue;
            }
            if side < 0.0 {
                inward = -inward;
            }
            let (lo, hi) = if at_start {
                (ctx.lo, t_in)
            } else {
                (t_in, ctx.hi)
            };
            let Some(stub) = rail_pieces_with_kernel(Some(k), ctx.curve, lo, hi)? else {
                return Ok(None);
            };
            if !stub_on_inward_side(&stub, [a, b], inward, ctx.gap) {
                return Ok(None);
            }
        }
        for step in STUB_STEPS {
            let t = if at_start {
                ctx.lo + step * delta
            } else {
                ctx.hi - step * delta
            };
            let pt = ctx.curve.evaluate_point(k, t)?;
            if !point_on_face(
                k,
                target,
                ctx.face,
                ctx.surface,
                ctx.face_domain,
                ctx.domain,
                pt,
                ctx.surface_tol,
                ctx.gap,
                false,
            )? {
                return Ok(None);
            }
        }
        return Ok(Some(t_in));
    }
    Ok(None)
}

/// A transferred rail can double back across the seam between the face
/// samples. Bound its whole departure in the tangent plane. With positive
/// weights the signed distance is bounded by the projected control points.
/// Compare against both ends of the chord to cover rounding in its normal,
/// reserving the seam's own deviation out of the existing boundary zone.
pub fn stub_on_inward_side(stub: &[RailPiece], ends: [Point3; 2], inward: Vec3, gap: f64) -> bool {
    use crate::blend::fillet_section::interval::Ivl;
    let margin = Ivl::from(gap) - Ivl::from(CURVE_TOL);
    !stub.is_empty()
        && stub.iter().all(|piece| {
            let error = Ivl::new(-piece.err, piece.err);
            !piece.h.is_empty()
                && piece.h.iter().all(|&[x, y, z, w]| {
                    let w = Ivl::from(w) + error;
                    w.is_positive()
                        && ends.iter().all(|p| {
                            let offset = |v, origin| Ivl::from(v) + error - Ivl::from(origin) * w;
                            let distance = offset(x, p.x) * Ivl::from(inward.x)
                                + offset(y, p.y) * Ivl::from(inward.y)
                                + offset(z, p.z) * Ivl::from(inward.z);
                            (distance + margin * w).is_positive()
                        })
                })
        })
}

/// Certifies that `ctx.rail` stays clear of `other` everywhere except at trimmed end(s) that
/// explicitly terminate on `other` (an End face, Join seam neighbour, or Turn side face).
/// A rail can touch the face it rolled off at a shared section of a split edge
/// ([`seam_section_end`]) or at the seam of a transferred contact. For the latter
/// the trimmed seam bounds the departure and the interior of the rail.
///
/// # Errors
/// Those of the topology lookups, evaluations, distance bounds and curve decomposition.
fn rail_clear_with_end_touches(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    ctx: &RailEndCheck<'_>,
    other: FaceId,
) -> Result<bool> {
    let own = ctx.orig_face == Some(other);
    if own && !ctx.seam_split && ctx.transferred.is_none() {
        return Ok(false);
    }
    let p_lo = ctx.curve.evaluate_point(k, ctx.lo)?;
    let p_hi = ctx.curve.evaluate_point(k, ctx.hi)?;
    for pt in [p_lo, p_hi] {
        if !point_on_face(
            k,
            target,
            ctx.face,
            ctx.surface,
            ctx.face_domain,
            ctx.domain,
            pt,
            ctx.surface_tol,
            ctx.gap,
            false,
        )? {
            return Ok(false);
        }
    }
    let fillets = pseudo.brep();
    let v_start = edge::start_vertex(fillets, ctx.rail)?;
    let v_end = edge::end_vertex(fillets, ctx.rail)?;
    let (v_lo, v_hi) = match (v_start, v_end) {
        (Some(vs), Some(ve)) => {
            let ps = crate::topology::vertex::point(fillets, vs)?;
            if ps.distance(p_lo) <= ps.distance(p_hi) {
                (Some(vs), Some(ve))
            } else {
                (Some(ve), Some(vs))
            }
        }
        other_pair => other_pair,
    };
    let near_other = |target: &Brep, pt: Point3| -> Result<bool> {
        let lower = crate::query::distance_bound::face_distance_lower_bound(
            k,
            target,
            other,
            pt,
            2.0 * ctx.gap,
        )?;
        Ok(lower <= 2.0 * ctx.gap)
    };
    let touches = |target: &Brep, v: VertexId, pt: Point3| -> Result<bool> {
        let at_end = if own && ctx.seam_split {
            seam_section_end(target, pseudo, v, other)?
        } else {
            rail_end_touches_face(target, pseudo, v, other, ctx.seam_split)?
        };
        Ok(at_end && near_other(target, pt)?)
    };
    let touch_lo = match v_lo {
        Some(v) => touches(target, v, p_lo)?,
        None => false,
    };
    let touch_hi = match v_hi {
        Some(v) => touches(target, v, p_hi)?,
        None => false,
    };
    if !touch_lo && !touch_hi {
        return Ok(false);
    }
    let lo_in = if touch_lo {
        let Some(t) = end_inset_clear_of(k, target, ctx, other, true)? else {
            return Ok(false);
        };
        t
    } else {
        ctx.lo
    };
    let hi_in = if touch_hi {
        let Some(t) = end_inset_clear_of(k, target, ctx, other, false)? else {
            return Ok(false);
        };
        t
    } else {
        ctx.hi
    };
    if lo_in.is_nan() || hi_in.is_nan() || lo_in >= hi_in {
        return Ok(false);
    }
    let Some(interior) = rail_pieces_with_kernel(Some(k), ctx.curve, lo_in, hi_in)? else {
        return Ok(false);
    };
    if let Some(seam) = ctx.transferred.filter(|_| ctx.orig_face == Some(other)) {
        for e in face_p4::edges(target, ctx.face, None, false, None)? {
            if e != seam && edge::faces(target, e, None)?.contains(&other) {
                return Ok(false);
            }
        }
        return clear_of_seam(k, target, seam, &interior, ctx.gap);
    }
    rail_clear_of(k, target, other, &interior, ctx.gap)
}

/// A Bézier piece of a rail: its control points in homogeneous coordinates `(w x, w y, w z,
/// w)`, each coordinate within `err` of the exact curve's, and how often it was halved.
#[derive(Debug, Clone)]
pub struct RailPiece {
    /// The homogeneous control points.
    pub h: Vec<[f64; 4]>,
    /// The bound on every coordinate's error.
    pub err: f64,
    /// How often it was halved.
    pub depth: u32,
}

/// The Bézier pieces of `curve` between its parameters `lo` and `hi`: a degree-1 segment for a
/// line, or the NURB's segment extracted and decomposed by knot insertion for a B-spline or
/// conic (whose parameter is its NURB's). Each NURB coefficient goes through at most `p`
/// insertions at each end of its piece, each `alpha P + (1 - alpha) Q` within `8 u M` of exact
/// for `|P|, |Q| <= M` (as [`crate::query::distance_bound`] counts them), so every coordinate is
/// within `gamma_16(p + 1)` of the NURB's largest. `None` for a curve of another kind, without
/// its NURB, in 2D, or over an interval outside its knots.
///
/// # Errors
/// Those of making the NURB, the extraction and the decomposition.
pub fn rail_pieces_with_kernel(
    k: Option<&Kernel>,
    curve: &Curve,
    lo: f64,
    hi: f64,
) -> Result<Option<Vec<RailPiece>>> {
    use crate::curve::curve::CurveKind;
    use std::borrow::Cow;
    if !lo.is_finite() || !hi.is_finite() || lo >= hi {
        return Ok(None);
    }
    if let CurveKind::Line(line) = curve.kind() {
        let p0 = line.evaluate_point(lo);
        let p1 = line.evaluate_point(hi);
        let anchor = line.line_point().length();
        let scale = anchor + p0.length().max(p1.length());
        let h0 = [p0.x, p0.y, p0.z, 1.0];
        let h1 = [p1.x, p1.y, p1.z, 1.0];
        if !scale.is_finite()
            || !h0.iter().all(|v| v.is_finite())
            || !h1.iter().all(|v| v.is_finite())
        {
            return Ok(None);
        }
        let err = 4.0 * crate::nurbs::math::gamma(16) * scale;
        return Ok(Some(vec![RailPiece {
            h: vec![h0, h1],
            err,
            depth: 0,
        }]));
    }
    let base: Cow<'_, crate::nurbs::b_spline_curve::BSplineCurve> = match curve.kind() {
        CurveKind::BSpline(c) => Cow::Borrowed(c),
        CurveKind::Ellipse(c) if c.base().nurb.is_none() => {
            let Some(k) = k else {
                return Ok(None);
            };
            let mut copy = c.clone();
            if probe(copy.make_nurb(k))?.is_none() {
                return Ok(None);
            }
            Cow::Owned(copy.base().clone())
        }
        CurveKind::Ellipse(c) => Cow::Borrowed(c.base()),
        CurveKind::Hyperbola(c) => Cow::Borrowed(&c.base),
        CurveKind::Parabola(c) => Cow::Borrowed(c.base()),
        _ => return Ok(None),
    };
    let Some(nurb) = base.nurb.as_ref() else {
        return Ok(None);
    };
    let (Some(&first), Some(&last)) = (nurb.knots().first(), nurb.knots().last()) else {
        return Ok(None);
    };
    if !(first <= lo && lo < hi && hi <= last) {
        return Ok(None);
    }
    let segment = if first < lo || hi < last {
        nurb.extract_seg(lo, hi)?
    } else {
        nurb.clone()
    };
    // a NaN would be dropped by the folds below (`f64::max`); the `NOZ` and `NOW` markers are
    // finite
    let finite = nurb
        .cpts()
        .iter()
        .all(|c| c.x.is_finite() && c.y.is_finite() && c.z.is_finite() && c.w.is_finite());
    if !finite {
        return Ok(None);
    }
    let largest = nurb
        .cpts()
        .iter()
        .flat_map(|c| {
            let w = if c.w == crate::nurbs::math::NOW {
                1.0
            } else {
                c.w
            };
            [c.x.abs(), c.y.abs(), c.z.abs(), w.abs()]
        })
        .fold(0.0_f64, f64::max);
    let err = crate::nurbs::math::gamma(16 * (nurb.degree() + 1)) * largest;
    let mut pieces = Vec::new();
    for bezier in segment.decompose_bez()? {
        let mut h = Vec::new();
        for c in bezier.cpts() {
            if c.z == crate::nurbs::math::NOZ {
                return Ok(None);
            }
            let w = if c.w == crate::nurbs::math::NOW {
                1.0
            } else {
                c.w
            };
            let point = [c.x, c.y, c.z, w];
            if !point.iter().all(|v| v.is_finite()) {
                return Ok(None);
            }
            h.push(point);
        }
        pieces.push(RailPiece { h, err, depth: 0 });
    }
    Ok(Some(pieces))
}

impl RailPiece {
    /// A ball holding the piece: a centre, and a radius at least the distance of every point of
    /// the piece from it. With positive weights the piece lies in the hull of its Euclidean
    /// control points; each computed point is within `widen` of the exact one in each
    /// coordinate (the quotient of coefficients within `err`, and its own rounding, as
    /// [`crate::query::distance_bound`] widens its boxes), so within `2 widen` in length. The
    /// centre is the middle of the points' box, the radius their farthest distance from it,
    /// rounded up, plus that. `None` where the weights are not proved positive or a value is
    /// not finite.
    pub fn ball(&self) -> Option<(Point3, f64)> {
        use crate::nurbs::math::gamma;
        // the folds below drop a NaN (`f64::min`, `f64::max`): none may reach them
        if !self.err.is_finite() || !self.h.iter().flatten().all(|v| v.is_finite()) {
            return None;
        }
        let w_min = self.h.iter().map(|c| c[3]).fold(f64::INFINITY, f64::min);
        if !crate::geom::certified::above(w_min - self.err, 0.0) {
            return None;
        }
        let points: Vec<[f64; 3]> = self
            .h
            .iter()
            .map(|c| [c[0] / c[3], c[1] / c[3], c[2] / c[3]])
            .collect();
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut size = 0.0_f64;
        for e in &points {
            for (axis, &v) in e.iter().enumerate() {
                size = size.max(v.abs());
                if let (Some(l), Some(u)) = (lo.get_mut(axis), hi.get_mut(axis)) {
                    *l = l.min(v);
                    *u = u.max(v);
                }
            }
        }
        let centre = Point3::new(
            0.5 * (lo[0] + hi[0]),
            0.5 * (lo[1] + hi[1]),
            0.5 * (lo[2] + hi[2]),
        );
        let mut far = 0.0_f64;
        for e in &points {
            let d = [e[0] - centre.x, e[1] - centre.y, e[2] - centre.z];
            far = far.max((d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt());
        }
        let widen = self.err * (1.0 + size) / (w_min - self.err) + gamma(2) * size;
        // the differences, squares, sum and root: within gamma_5 of the size, twice
        let radius = far * (1.0 + gamma(5)) + gamma(5) * 2.0 * size + 2.0 * widen;
        let finite = radius.is_finite() && centre.x.is_finite() && centre.y.is_finite();
        (finite && centre.z.is_finite()).then_some((centre, radius))
    }

    /// Its halves, by one de Casteljau level at the middle: each coordinate one more convex
    /// combination of its neighbours per level, within `gamma` of twice the degree plus two of
    /// the largest (as [`crate::query::distance_bound`] counts a subdivision).
    fn halves(&self) -> (Self, Self) {
        let degree = self.h.len().saturating_sub(1);
        let largest = self
            .h
            .iter()
            .flat_map(|c| c.iter().map(|v| v.abs()))
            .fold(0.0_f64, f64::max);
        let err = self.err + crate::nurbs::math::gamma(2 * degree + 2) * (largest + self.err);
        let mut work = self.h.clone();
        let mut left = Vec::new();
        let mut right = Vec::new();
        if let Some(&first) = work.first() {
            left.push(first);
        }
        if let Some(&last) = work.last() {
            right.push(last);
        }
        for level in 1..=degree {
            for i in 0..=(degree - level) {
                if let (Some(&a), Some(&b)) = (work.get(i), work.get(i + 1)) {
                    if let Some(slot) = work.get_mut(i) {
                        *slot = [
                            0.5 * (a[0] + b[0]),
                            0.5 * (a[1] + b[1]),
                            0.5 * (a[2] + b[2]),
                            0.5 * (a[3] + b[3]),
                        ];
                    }
                }
            }
            if let Some(&first) = work.first() {
                left.push(first);
            }
            if let Some(&last) = work.get(degree - level) {
                right.push(last);
            }
        }
        right.reverse();
        let depth = self.depth + 1;
        (
            Self {
                h: left,
                err,
                depth,
            },
            Self {
                h: right,
                err,
                depth,
            },
        )
    }
}

/// Whether every point of the rail's `pieces` is farther than `gap` from face `face` of
/// `target`: for a piece in the ball of centre `c` and radius `r` ([`RailPiece::ball`]), the
/// face's certified lower bound of its distance from `c`
/// ([`crate::query::distance_bound::face_distance_lower_bound`]) less `r`, rounded down, is
/// over `gap`, or the piece's halves are. At most [`RAIL_PIECES`] pieces are bounded and a
/// piece is halved at most [`RAIL_DEPTH`] times; past either the rail is not proved clear.
///
/// # Errors
/// Those of the bound; a cancellation.
fn rail_clear_of(
    k: &Kernel,
    target: &Brep,
    face: FaceId,
    pieces: &[RailPiece],
    gap: f64,
) -> Result<bool> {
    rail_clear_of_within(k, target, face, None, pieces, gap)
}

/// The UV box of `face`'s trims where the face lies on a plane or a circular cylinder: its
/// points lie inside that box there, as neither surface has a singular point a face could hold
/// inside its loops without an edge, and a face that wraps round a cylinder has its seam's
/// edge (or its two rims) span the whole period. `None` for any other surface, for trims whose
/// box is not inside the face's UV domain, or for trims that cannot be read: the face's UV
/// domain bounds it then. A face split from a larger one keeps that face's domain (each piece
/// of a cylinder split along a rim keeps the whole height, #3465), and a bound over that domain
/// is the distance to the whole surface there, the other piece's points included.
///
/// # Errors
/// Those of the face lookup; a cancellation.
fn trimmed_box(k: &Kernel, target: &mut Brep, face: FaceId) -> Result<Option<Extent2d>> {
    let record = target.face(face)?;
    let simple = match record.surface.as_ref().map(Surface::kind) {
        Some(SurfaceKind::Plane(_)) => true,
        Some(SurfaceKind::Cone(c)) => c.is_cylinder(),
        _ => false,
    };
    if !simple {
        return Ok(None);
    }
    let domain = record.uv_domain;
    let Some(found) = probe(face_p1::calculate_uv_domain_from_uv_trim_curves(
        k, target, face, false, false, false,
    ))?
    else {
        return Ok(None);
    };
    let (lo, hi) = (found.domain.min(), found.domain.max());
    let inside = lo.x <= hi.x
        && lo.y <= hi.y
        && lo.x >= domain.min().x
        && lo.y >= domain.min().y
        && hi.x <= domain.max().x
        && hi.y <= domain.max().y;
    Ok(inside.then_some(found.domain))
}

/// [`rail_clear_of`] with `face` bounded over `uv_box`, or over its own UV domain where `None`.
///
/// # Errors
/// Those of the bound; a cancellation.
fn rail_clear_of_within(
    k: &Kernel,
    target: &Brep,
    face: FaceId,
    uv_box: Option<&Extent2d>,
    pieces: &[RailPiece],
    gap: f64,
) -> Result<bool> {
    use crate::nurbs::math::gamma;
    let mut stack: Vec<RailPiece> = pieces.iter().rev().cloned().collect();
    let mut bounded = 0;
    while let Some(piece) = stack.pop() {
        k.check_cancelled(OP)?;
        bounded += 1;
        if bounded > RAIL_PIECES {
            return Ok(false);
        }
        let Some((centre, radius)) = piece.ball() else {
            return Ok(false);
        };
        let want = (radius + gap) * (1.0 + gamma(2));
        let lower = match uv_box {
            Some(uv_box) => {
                let surface =
                    crate::topology::face::p2::surface(target, face)?.ok_or_else(|| {
                        Failure::new(OP, BlendFailure::FaceHasNoSurface)
                            .with_status(SM_ERR_NULL_POINTER)
                            .at(EntityRef::Face(face))
                            .into_error()
                    })?;
                crate::query::distance_bound::surface_distance_lower_bound(
                    k,
                    surface,
                    Some(uv_box),
                    centre,
                    want,
                )?
            }
            None => crate::query::distance_bound::face_distance_lower_bound(
                k, target, face, centre, want,
            )?,
        };
        let clear = (lower - radius) * (1.0 - gamma(1));
        if clear > gap {
            continue;
        }
        if piece.depth >= RAIL_DEPTH {
            return Ok(false);
        }
        let (left, right) = piece.halves();
        stack.push(right);
        stack.push(left);
    }
    Ok(true)
}

/// Whether `curve` is certified farther than `gap` from every boundary edge shared by `face` and
/// `other`: used when [`rail_clear_of_within`] cannot prove clearance from `other`'s untrimmed UV
/// box (for example an annular plane whose UV box covers its inner hole beneath a tangent torus,
/// or a full-circle rail whose 3D ball subdivision would exceed `RAIL_PIECES`). Since `curve` is
/// connected on `face` and starts strictly inside `face`, staying farther than `gap` from every
/// boundary edge between `face` and `other` proves it never crosses into `other`.
///
/// # Errors
/// Those of the topology lookups.
fn rail_clear_of_shared_edges(
    target: &Brep,
    face: FaceId,
    other: FaceId,
    curve: &Curve,
    gap: f64,
) -> Result<bool> {
    if !gap.is_finite() || gap < 0.0 {
        return Ok(false);
    }
    let mut found = false;
    for e in face_p4::edges(target, face, None, false, None)? {
        if !edge::faces(target, e, None)?.contains(&other) {
            continue;
        }
        found = true;
        let Some(edge_curve) = edge::curve(target, e)? else {
            return Ok(false);
        };
        let Some(lower) = coaxial_ellipse_distance_lower_bound(curve, edge_curve) else {
            return Ok(false);
        };
        if lower.is_nan() || lower <= gap {
            return Ok(false);
        }
    }
    Ok(found)
}

/// A 3D ellipse's certified geometric frame for [`coaxial_ellipse_distance_lower_bound`].
pub struct EllipseFrame {
    origin: Point3,
    axis: Vec3,
    mid_radius: f64,
    half_eccentricity: f64,
}

impl EllipseFrame {
    /// Extracts an orthonormal frame and radial band `[mid_radius - half_eccentricity,
    /// mid_radius + half_eccentricity]` for a 3D analytic [`CurveKind::Ellipse`].
    fn of(curve: &Curve) -> Option<Self> {
        use crate::curve::curve::CurveKind;
        use crate::nurbs::math::gamma;
        let CurveKind::Ellipse(ellipse) = curve.kind() else {
            return None;
        };
        if curve.dim() != 3 {
            return None;
        }
        let pos = ellipse.position();
        let (x, y) = (pos.x_axis(), pos.y_axis());
        if ![x.dot(x) - 1.0, y.dot(y) - 1.0, x.dot(y)]
            .iter()
            .all(|v| v.is_finite() && v.abs() <= gamma(4))
        {
            return None;
        }
        let axis = x.cross(y).unitize().ok()?;
        let (rx, ry) = (ellipse.x_radius().abs(), ellipse.y_radius().abs());
        let origin = pos.origin();
        if ![origin.x, origin.y, origin.z, axis.x, axis.y, axis.z, rx, ry]
            .iter()
            .all(|v| v.is_finite())
        {
            return None;
        }
        let (lo, hi) = (rx.min(ry), rx.max(ry));
        Some(Self {
            origin,
            axis,
            mid_radius: 0.5 * (lo + hi),
            half_eccentricity: 0.5 * (hi - lo),
        })
    }
}

/// A certified lower bound on `inf_{p in a, q in b} ||p - q||` for two 3D analytic ellipses (or
/// arcs thereof, since an arc is a subset of its full ellipse) whose axes are nearly coaxial.
///
/// Decomposing `b`'s centre relative to `a`'s axis as `dz * axis_a + d_perp` and tilting `b`'s
/// circle of radius `R_b` onto `axis_a` shifts every point by at most
/// `||d_perp|| + sqrt(2) * R_b * ||axis_a - s * axis_b||` (since for any unit vector `u` orthogonal
/// to `axis_b` with `c = |u . axis_a| <= tilt <= 1`, the distance to its unit projection orthogonal
/// to `axis_a` is `sqrt(2 (1 - sqrt(1 - c^2))) <= sqrt(2) c`). For the resulting coaxial circles,
/// Pythagoras and the reverse triangle inequality give `sqrt(dz^2 + (R_a - R_b)^2)`, minus both
/// eccentricity half-widths and conservative rounding (`gamma(32)` at the coordinates' scale).
pub fn coaxial_ellipse_distance_lower_bound(a: &Curve, b: &Curve) -> Option<f64> {
    use crate::nurbs::math::gamma;
    let fa = EllipseFrame::of(a)?;
    let fb = EllipseFrame::of(b)?;
    // Tilt the smaller circle onto the larger circle's axis for the tighter perturbation bound.
    let (primary, secondary) = if fa.mid_radius >= fb.mid_radius {
        (fa, fb)
    } else {
        (fb, fa)
    };
    let sign = if primary.axis.dot(secondary.axis) >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let tilt = (primary.axis - secondary.axis * sign).length();
    if !tilt.is_finite() || tilt > 1.0 {
        return None;
    }
    let delta = secondary.origin - primary.origin;
    let dz = delta.dot(primary.axis);
    let d_perp = (delta - primary.axis * dz).length();
    let dr = (primary.mid_radius - secondary.mid_radius).abs();
    let ideal = crate::math::det::hypot(dz, dr);
    let scale = primary.origin.length()
        + secondary.origin.length()
        + primary.mid_radius
        + secondary.mid_radius;
    let rounding = gamma(32) * (1.0 + scale);
    let slack = primary.half_eccentricity
        + secondary.half_eccentricity
        + d_perp
        + std::f64::consts::SQRT_2 * secondary.mid_radius * tilt
        + rounding;
    let lower = ideal - slack;
    lower.is_finite().then_some(lower.max(0.0))
}

/// At a short straight link the two planar contacts may reach their respective
/// smooth seams in reverse order. Between these stations both contacts lie
/// on the neighbouring supports. The trace still has to pass the rail checks.
pub fn crossed_contacts(
    k: &Kernel,
    b: &mut Brep,
    link: &Inputs,
    picks: &[Option<Inputs>],
) -> Result<Option<[Rollover; 2]>> {
    let radius = link.offsets[0].abs();
    if link.chamfer
        || !radius.is_finite()
        || radius != link.offsets[1].abs()
        || radius <= b.tolerance()
    {
        return Ok(None);
    }
    let (Some(a), Some(z)) = (
        edge::start_vertex(b, link.edge)?,
        edge::end_vertex(b, link.edge)?,
    ) else {
        return Ok(None);
    };
    let Some(section) = crate::blend::fillet_tangent_rollover::planar_section(
        k,
        b,
        link.edge,
        link.faces,
        link.offsets,
    )?
    else {
        return Ok(None);
    };
    let mut plan = [None, None];
    let mut stations = [0.; 2];
    for (station, v) in stations.iter_mut().zip([a, z]) {
        let incident = crate::topology::vertex::edges(b, v, None)?;
        if incident.len() != 3 {
            return Ok(None);
        }
        let mut neighbors = picks
            .iter()
            .flatten()
            .filter(|p| p.edge != link.edge && incident.contains(&p.edge));
        let Some(next) = neighbors.next() else {
            return Ok(None);
        };
        if neighbors.next().is_some()
            || next.chamfer
            || next.offsets.iter().any(|x| x.abs() != radius)
        {
            return Ok(None);
        }
        let Some(seam) = incident
            .into_iter()
            .find(|&e| e != next.edge && e != link.edge)
        else {
            return Ok(None);
        };
        let rail = match link.faces.map(|face| next.faces.contains(&face)) {
            [false, true] => 0,
            [true, false] => 1,
            _ => return Ok(None),
        };
        let (Some(slot), Some(&offset)) = (plan.get_mut(rail), link.offsets.get(rail)) else {
            return Ok(None);
        };
        if slot.is_some() {
            return Ok(None);
        }
        let Some(face) = next.faces.iter().copied().find(|f| !link.faces.contains(f)) else {
            return Ok(None);
        };
        let Some((true, opposite_normals)) =
            probe(test_manifold_tangent_rollover(k, b, seam, link.tangency))?
        else {
            return Ok(None);
        };

        let Some(contact) = section.contact(rail, offset) else {
            return Ok(None);
        };
        let Ok(dir) = (contact - section.m).unitize() else {
            return Ok(None);
        };
        let Some(curve) = edge::curve(b, seam)? else {
            return Ok(None);
        };
        // On a straight seam the transverse displacement is affine in
        // distance. Intersect its trimmed chord with the contact line.
        let Some((start, end)) =
            super::straight_seam(k, curve, &edge::interval(b, seam)?, CURVE_TOL)?
        else {
            return Ok(None);
        };
        let u = (start - contact).dot(dir);
        let w = (end - contact).dot(dir);
        if !(u.min(w) < -b.tolerance() && u.max(w) > b.tolerance()) {
            return Ok(None);
        }
        let point = start + (end - start) * (u / (u - w));
        *station = (point - section.m).dot(section.d);

        let Some(surface) = crate::topology::face::p2::surface(b, face)? else {
            return Ok(None);
        };
        let signed = if opposite_normals { -offset } else { offset };
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let drop =
            surface.drop_point::<NoObject>(k, point, &domain, &DropPointOptions::default())?;
        if !drop.success || !offset_proved_regular(k, b, face, signed, drop.result_uv)? {
            return Ok(None);
        }
        *slot = Some(Rollover {
            edge: seam,
            face,
            opposite_normals,
            prismatic_beyond: false,
            onto_edge: false,
        });
    }
    let [Some(left), Some(right)] = plan else {
        return Ok(None);
    };
    let along = (section.ends[1] - section.ends[0]).dot(section.d).signum();
    if left.face != right.face && (stations[0] - stations[1]) * along > b.tolerance() {
        return Ok(Some([left, right]));
    }
    Ok(None)
}

/// Bound the distance to the actual trim, since the unbounded tangent
/// support stays within the fit zone long after the rail leaves the seam.
fn clear_of_seam(
    k: &Kernel,
    b: &Brep,
    seam: EdgeId,
    interior: &[RailPiece],
    gap: f64,
) -> Result<bool> {
    let Some(curve) = edge::curve(b, seam)? else {
        return Ok(false);
    };
    let iv = edge::interval(b, seam)?;
    let Some(trim) = rail_pieces_with_kernel(Some(k), curve, iv.min(), iv.max())? else {
        return Ok(false);
    };
    if interior.is_empty() || trim.is_empty() {
        return Ok(false);
    }
    let mut budget = RAIL_PIECES;
    for a in interior {
        for c in &trim {
            let mut stack = vec![(a.clone(), c.clone())];
            while let Some((p, q)) = stack.pop() {
                k.check_cancelled(OP)?;
                if budget == 0 {
                    return Ok(false);
                }
                budget -= 1;
                let (Some((x, r)), Some((y, s))) = (p.ball(), q.ball()) else {
                    return Ok(false);
                };
                if x.distance(y) * (1. - crate::nurbs::math::gamma(16)) > r + s + gap {
                    continue;
                }
                if p.depth >= RAIL_DEPTH || q.depth >= RAIL_DEPTH {
                    return Ok(false);
                }
                let (big, small) = if r > s { (p, q) } else { (q, p) };
                let (left, right) = big.halves();
                stack.push((left, small.clone()));
                stack.push((right, small));
            }
        }
    }
    Ok(true)
}
