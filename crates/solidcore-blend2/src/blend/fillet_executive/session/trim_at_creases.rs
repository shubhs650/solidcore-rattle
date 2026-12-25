// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The cliff overflow trimmed at its creases on the live session (not upstream): the
//! fork's `SmFilletExecutive::TrimAtCreases` (`source/SMLib/src/SmFilletOverflow.cpp`,
//! tangency-labs/smlib#79 step 6 at 5e8c9c1: 99e57b8, 668fe9f, bacd0bb, 2d4b154, bc8c44d,
//! de5df14, 8832ead; WR-695, unconditional since `fillet_overflow_trim_at_creases` was
//! removed). The geometry steps
//! are in [`crate::blend::fillet_overflow`].
//!
//! | Rust                                | Fork                                 |
//! |-------------------------------------|--------------------------------------|
//! | `FilletSession::trim_at_creases`    | `SmFilletExecutive::TrimAtCreases`   |
//! | `is_tangent_edge` (private)         | `SmFilletSolver::IsTangentEdge` (bacd0bb) |
//! | `FilletSession::has_open_setback`   | `SmFilletExecutive::HasOpenSetBack` (ef57570) |
//! | `open_setback_springs` (private)    | `TrimAtCreases`' open setback corners' spring curves and hole edges (ef57570) |
//!
//! Deviations:
//! - **Bounded sheets before sewing.** Open ends are cut and capped before the first
//!   stitch, so independent sheets never sew their coincident continuations together.
//! - **The sheet leaves the session.** As in the removed `subtract_removal_region`, the
//!   sheet (the intermediate body) is taken out of the session first and edited on its own; the
//!   target is edited in place through the session's notifications, as the fork edits
//!   it, and put back as it was when the trim fails (the fork leaves whatever it reached).
//! - **Sets.** The fork's pointer-keyed `std::set` / `std::map` are `BTreeSet` /
//!   `BTreeMap` keyed by ids, for membership; every loop follows a vector in the bodies'
//!   own orders. The faces taken off are deleted in the order they were reached (the
//!   fork's in address order).
//! - **Fit sizes.** The three refusals step 5 sizes (`NoteFitOnFace` after the tangent
//!   edge and the extension, `NoteFitRadius` from `sm_CornerTakesPerRadius` after the
//!   whole edge; tangency-labs/smlib a3d6d81, 49f393d) note them (WR-696, #2278).
//! - **Section ends (not the fork's).** A round with WR-674's section ends is trimmed here
//!   (WR-706, #2223): each such end is cut by its section's plane and closed by the
//!   section's flat face, and a side of that face that lies along an edge of the body is
//!   sewn to the edge's piece the rail's imprint cuts off, not imprinted.
//! - **Creases along an edge (not the fork's).** (WR-717, #2385; once the flag
//!   `fillet_overflow_crease_along_edge`) A crease that runs along an edge of the face it
//!   crosses, within the trim's tolerance, is that edge: the sheet is split along it, and
//!   the edge stands as its imprint, so the material taken off stops there and the sheet
//!   is sewn to it. The fork drops such a crease as not inside the face, leaves the
//!   sheet's piece past the face, and refuses at the sewing (a disc 2 high rounded 2.001:
//!   the crease runs 2.5e-7 inside the bottom edge).
//! - **A strip below resolution (not the fork's, #2404).** A body edge that runs along the
//!   kept sheet, just off it, leaves a strip whose sides the trim's tolerances cannot tell
//!   apart: refused (`NoRoomReason::StripBelowResolution`), not left to fail at the sewing or
//!   to fall in two.
//! - **Open setbacks and each round's side (the fork's ef57570, ce748fa; smlib#125).** An
//!   open G1 setback corner's spring curves are imprinted with the sheet's boundary and its
//!   hole's `3 n` edges stay free; a concave round's sheet lies in the void it fills.
//! - **The Roll-over's certified creases (not the fork's, #10876).** In the blend corner's
//!   Roll-over second pass (`FilletSession::set_roll_over_pass`), a crease of an exact torus
//!   with a cliff face parallel to its axis (a plane, or a cylinder touching the convex
//!   round) is the certified graph over the face's profile
//!   ([`crate::blend::blend_corner::rollover::geometry::torus_creases`]), within the body's
//!   tolerance of the torus, not the general intersection.
//! - **Split imprint edges (not the fork's, #12342).** The fork takes the imprint as the
//!   edges `MergeCurvesOnSurface` names; a later imprint that splits one of them keeps only
//!   one piece named. Here every piece of a face's edges along one of its imprint curves is
//!   the imprint, whichever way the edge runs.
//! - **A bore only just past a rail (not the fork's, #32233).** Where a hole square to a
//!   round reaches so little past its rail that the round is still within the trim's
//!   tolerance of the hole's end plane, the crease is the closed form
//!   ([`crate::blend::fillet_overflow::shallow_bore_creases`]): the general intersection
//!   follows only part of it, and the sheet was not cut at the hole's wall. The piece of the
//!   sheet inside the hole is told by its edges, not by a probe, which lies nearer the
//!   hole's rim than the classification tells apart.
//! - **A shallow crossing ends on the meet.** A crease that meets a boundary edge at a
//!   shallow angle is classified short of that meet, by more than the trim's tolerance,
//!   and the two edges there do not sew. Each curve lies in a tube of that tolerance, so
//!   the meet can sit `2 tol / sin(theta)` past the classified end. The end moves onto
//!   the crossing the edge's curve makes with the face.
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use super::cliff_overflow::SOLVER_EDGE;
use super::invalid;
use super::FilletBody;
use super::FilletObject;
use crate::blend::fillet_cliff_overflow::{
    continued_surface, cut_fillet_at_open_end, section_edge, section_end, section_end_face,
    Refusal, SectionEnd,
};
use crate::blend::fillet_executive::p3::NoRoomReason;
use crate::blend::fillet_geom::p1::{
    FilletEdgeType, FilletErrorType, FilletGeomId, FilletSurfaceStorage,
};
use crate::blend::fillet_overflow::{
    continued_cone_covering, creases, creases_with_surface, edge_curve, edge_on_continued_wall,
    edge_on_surface, extend, in_material, make_extension_face, plane_of, shallow_bore_creases,
    ContinuedWall, ExtendOutcome, Extension, Rail,
};
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::blend::{BlendFailure, CliffInput, CreaseTrimStop, CrossingInput, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ids;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve::{BSplineCurve, ControlPointForm};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::iges::clamp_curve;
use crate::nurbs::knots::Side;
use crate::nurbs::nurbs_crv::is_clamped;
use crate::query::brep::BrepIdentity;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::NetScope;
use crate::surface::recognise::analytic_of;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p3::{self, delete_face, with_kernel_callbacks, DeleteFaceOptions};
use crate::topology::brep::trim_extend::is_straight;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::NotifyEnv;
use crate::topology::topology_traverser::Marks;
use crate::topology::{edge, edgeuse::p1 as eu1, face, vertex, Brep, BrepId, EdgeId, FaceId};

pub const OP: &str = "blend::fillet_executive::session::trim_at_creases";

/// A face or edge the trim reads lacks `input` ([`BlendFailure::OverflowInputMissing`], the
/// cause of the overflows' helpers, which read the same bodies): the faces and edges read are
/// the caller's body's and the sheet's alike, so the failure names no entity.
pub fn input_missing(input: OverflowInput) -> SolidError {
    SolidError::blend(OP, BlendFailure::OverflowInputMissing(input))
}

/// Whether a face of `gone` (faces of `target` the trim takes off) reaches past the box round
/// `sheet`'s edges and `bounds`, the curves of the blended edges and of the loops that
/// continue a wall into the void (where the wall leans in, its rim stands outside the sheet),
/// by more than `tol` (T-5609).
/// The box is the curves' own (their extreme points), and each face is sampled along its
/// edges, so a sample outside it is outside the material the blend takes off.
/// The faces of `cut` (those that hold a blended edge or that the sheet's boundary is imprinted
/// on) are not sampled: the blend cuts them, so what of them it takes off is the blend's own,
/// and a face it rolls past whole reaches past the box with its far edge (the side of a thin
/// disc tilted off the axes, #32370). A part standing on the band is reached through them and
/// touches neither, so its faces are still sampled.
pub fn takes_off_past_the_sheet<'a>(
    k: &Kernel,
    target: &Brep,
    sheet: &Brep,
    bounds: impl Iterator<Item = &'a Curve>,
    gone: &[FaceId],
    cut: &BTreeSet<FaceId>,
    tol: f64,
) -> Result<bool> {
    let mut reach = crate::geom::extent3d::Extent3d::new();
    for c in bounds {
        reach = reach.union(&c.calculate_tight_bounding_box(k, &c.natural_interval())?);
    }
    for e in crate::topology::brep::p1::edges(sheet, None)? {
        if let Some(c) = edge::curve(sheet, e)? {
            reach = reach.union(&c.calculate_tight_bounding_box(k, &edge::interval(sheet, e)?)?);
        }
    }
    if !reach.is_defined() {
        return Ok(false);
    }
    for &f in gone.iter().filter(|f| !cut.contains(f)) {
        for e in face::p4::edges(target, f, None, false, None)? {
            let Some(c) = edge::curve(target, e)? else {
                continue;
            };
            let ivl = edge::interval(target, e)?;
            for i in 0..=4_u32 {
                let p = c.evaluate_point(k, ivl.evaluate(f64::from(i) / 4.0))?;
                if !reach.contains_point(p, tol) {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

/// A step the executive's own construction guarantees, failed ([`BlendFailure::Defect`],
/// status `SM_ERR`), `why` saying why it is the kernel's fault.
pub fn defect(why: &'static str) -> SolidError {
    SolidError::blend(OP, BlendFailure::Defect { why })
}

/// A missing thing the executive built ([`BlendFailure::Defect`] keeping the upstream `NER`
/// status `SM_ERR_NULL_POINTER`), `why` saying why it is always there.
pub fn null_defect(why: &'static str) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// A trim refused for a blend too large, `reason` ([`BlendFailure::NoRoom`]), as noted.
pub fn no_room(reason: NoRoomReason) -> SolidError {
    SolidError::blend(OP, BlendFailure::NoRoom(reason))
}

/// Why a section end's solver still rolls on an edge use with an edge when the trim reads it.
pub const SECTION_END_SOLVER: &str = "a section end's solver has no edge use, or its edge use no \
     edge: the bound of the open ends built and capped this end from the same solver's edge \
     before sewing";

/// Why the session's intermediate body is there when the trim runs.
pub const INTERMEDIATE: &str = "the session has no intermediate body when the blend is trimmed at \
     its creases: the trim runs on the fillet body the executive has just made (its open ends \
     bounded), before anything else takes it";

/// Why each solver's rolling offset surface is there.
pub const SOLVER_OFFSET: &str = "a solver that rolls a ball has no offset surface: the solver \
     set-up gives each rail the offset of its face's surface before the solver is loaded";

/// `smos_Max` of two doubles.
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min` of two doubles.
pub fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `SmFilletSolver::IsTangentEdge` (the fork's bacd0bb): whether the two faces at the
/// manifold edge `e` meet tangentially there (`sm_TestManifoldTangentRollover`).
fn is_tangent_edge(
    k: &Kernel,
    b: &mut Brep,
    e: EdgeId,
    parameter: f64,
    tangency_tol_rad: f64,
) -> Result<bool> {
    if !edge::is_manifold(b, e)? {
        return Ok(false);
    }
    Ok(
        crate::blend::fillet_solver::p1::test_manifold_tangent_rollover_at(
            k,
            b,
            e,
            parameter,
            tangency_tol_rad,
        )?
        .0,
    )
}

/// The key of entity `e` of `b` in a notification (its issued identity, or the default
/// scheme's).
pub fn notify_key(b: &Brep, e: EntityRef) -> ObjectRef {
    match b.notify_serial() {
        Some(s) => p3::topology_ref(s, e),
        None => crate::topology::loopuse::notify_ref(e),
    }
}

/// `MergeCurvesOnSurface(*face->GetSurface(), tol, curves, NULL, rNewFaces, rEdges, FALSE,
/// intersection)` on `b`, notified through `env`: the new faces and the curves' edges.
pub fn merge_curves(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    f: FaceId,
    tol: f64,
    mut curves: Vec<Curve>,
    intersection: Option<Surface>,
) -> Result<(Vec<FaceId>, Vec<EdgeId>)> {
    let key_of = env.key_of;
    let curve_ref = |e: EdgeId, kind: i64| ObjectRef {
        key: key_of(EntityRef::Edge(e)).key,
        type_code: kind,
    };
    match intersection {
        Some(surface) => crate::topology::brep::p10::merge_curves_on_surface_through_surface(
            k,
            b,
            env,
            &curve_ref,
            f,
            tol,
            &mut curves,
            None,
            Some(surface),
        ),
        None => crate::topology::brep::p10::merge_curves_on_surface(
            k, b, env, &curve_ref, f, tol, &curves, None, false,
        ),
    }
}

/// `DeleteFace(f, TRUE)` on `b`, notified through `env`.
pub fn delete(k: &mut Kernel, b: &mut Brep, env: &mut NotifyEnv<'_>, f: FaceId) -> Result<()> {
    let mut marks = Marks::default();
    delete_face(
        k,
        b,
        env,
        &mut marks,
        f,
        DeleteFaceOptions {
            delete_edges_vertices: true,
            ..DeleteFaceOptions::default()
        },
    )
    .map(drop)
}

/// The drop of `point` onto `curve` over `interval`: `Some(parameter, distance)` when it
/// succeeds.
pub fn drop_on(
    k: &Kernel,
    curve: &Curve,
    interval: &crate::geom::extent1d::Extent1d,
    point: Point3,
) -> Result<Option<(f64, f64)>> {
    let d = curve.drop_point(
        k,
        interval,
        point,
        None,
        BIG_DOUBLE,
        None,
        SolverOperation::Minimize,
    )?;
    Ok(d.success.then_some((d.parameter, d.distance)))
}

/// The point where `crease` meets `other`, solved from `start` by Gauss-Newton on the
/// pair (the parameters `(t, u)` minimising `|crease(t) - other(u)|`, each kept within its
/// curve's natural interval: the crease's piece and the edge's trimmed curve, neither run
/// on past its ends), which converges quadratically wherever the curves cross, however
/// shallow the crossing. Accepted only on the solved residual: the point on the crease
/// when the two points lie within `tol * 1e-6` of each other (iterated on while that
/// still halves the residual). `None` when a drop or an evaluation fails, the curves are
/// parallel there to rounding (the system is singular), or no step within 32 reaches the
/// residual (curves that pass apart, or a meet past either curve's end).
fn crease_meets(
    k: &Kernel,
    crease: &Curve,
    other: &Curve,
    start: Point3,
    tol: f64,
) -> Result<Option<Point3>> {
    let (ci, oi) = (crease.natural_interval(), other.natural_interval());
    let (Some((mut t, _)), Some((mut u, _))) = (
        drop_on(k, crease, &ci, start)?,
        drop_on(k, other, &oi, start)?,
    ) else {
        return Ok(None);
    };
    let accept = tol * 1e-6;
    let mut found: Option<(f64, Point3)> = None;
    for _ in 0..32 {
        let dc = crease.evaluate(k, t, 1, false, false)?;
        let d_o = other.evaluate(k, u, 1, false, false)?;
        let (Some(&p), Some(&a), Some(&q), Some(&b)) =
            (dc.first(), dc.get(1), d_o.first(), d_o.get(1))
        else {
            return Ok(None);
        };
        let r = p - q;
        let gap = r.length();
        // NaN fails every comparison and so is never accepted
        if gap <= accept {
            match found {
                Some((best, _)) if gap > 0.5 * best => break,
                _ => found = Some((gap, p)),
            }
            if gap == 0.0 {
                break;
            }
        }
        // the least-squares step of r + a dt - b du = 0
        let (aa, ab, bb) = (a.dot(a), a.dot(b), b.dot(b));
        let (ar, br) = (a.dot(r), b.dot(r));
        let det = ab * ab - aa * bb;
        let solvable = det.abs() > 64.0 * f64::EPSILON * aa * bb;
        if !solvable {
            break;
        }
        let dt = (ar * bb - ab * br) / det;
        let du = (ab * ar - aa * br) / det;
        t = smos_min(smos_max(t + dt, ci.min()), ci.max());
        u = smos_min(smos_max(u + du, oi.min()), oi.max());
    }
    Ok(found.map(|(_, p)| p))
}

/// The piece of `curve` that runs from `from` to `to` (each dropped onto it), reversed
/// when they run against its parameter. `None` when either does not drop onto it, or
/// both drop to one parameter (no piece between them).
fn piece_between(k: &Kernel, curve: &Curve, from: Point3, to: Point3) -> Result<Option<Curve>> {
    let natural = curve.natural_interval();
    let (Some((t0, _)), Some((t1, _))) = (
        drop_on(k, curve, &natural, from)?,
        drop_on(k, curve, &natural, to)?,
    ) else {
        return Ok(None);
    };
    let distinct = t0 < t1 || t1 < t0;
    if !distinct {
        return Ok(None);
    }
    let mut piece = curve.copy(k)?;
    let (lo, hi) = if t0 < t1 { (t0, t1) } else { (t1, t0) };
    let mut ivl = crate::geom::extent1d::Extent1d::from_min_max(lo, hi);
    if ivl != piece.natural_interval() {
        piece.trim(
            k,
            &mut ivl,
            crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
        )?;
    }
    if t0 > t1 {
        let old = piece.natural_interval();
        piece.reverse_parameterization(k, &old)?;
    }
    Ok(Some(piece))
}

/// `piece` as the edge's new 3D curve with its UV trims cleared (`SmBrep::ReplaceCurve`'s
/// edit on the notification environment).
fn replace_edge_curve(
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    e: EdgeId,
    piece: Curve,
) -> Result<()> {
    edge::replace_3d_curve(b, e, Some(piece), env)?;
    for eu in edge::edgeuses(b, e, None, None)? {
        let _ = eu1::set_uv_trim_curve(b, eu, eu1::UvTrimCurveArg::Null, 0.0, true, None)?;
    }
    Ok(())
}

/// The Euclidean control points of a B-spline kind (a line's or a conic's own
/// `SmBSplineCurve` included) whose weights are all positive, with the largest coordinate
/// among them: `None` for another kind, a base without its NURB, or a weight that is not
/// positive (NaN included). Such a curve lies in their convex hull.
fn hull_points(curve: &Curve) -> Option<(Vec<Point3>, f64)> {
    let spline = match curve.kind() {
        CurveKind::BSpline(c) => c,
        CurveKind::Line(c) => c.base(),
        CurveKind::Ellipse(c) => c.base(),
        CurveKind::Parabola(c) => c.base(),
        CurveKind::Hyperbola(c) => c.base(),
        _ => return None,
    };
    let n = spline.number_control_points().ok()?;
    let mut points = Vec::new();
    let mut scale = 0.0_f64;
    for i in 0..n {
        let (p, w) = spline
            .control_point(ControlPointForm::EuclideanRational, i)
            .ok()?;
        let positive = w > 0.0;
        if !positive && w != crate::nurbs::math::NOW {
            return None;
        }
        scale = smos_max(scale, smos_max(p.x.abs(), smos_max(p.y.abs(), p.z.abs())));
        points.push(p);
    }
    Some((points, scale))
}

/// The largest coordinate of `p`.
fn coordinate_scale(p: Point3) -> f64 {
    smos_max(p.x.abs(), smos_max(p.y.abs(), p.z.abs()))
}

/// An enclosed bound on the distance from every point of `crease` to the line through
/// `a` and `b` (`None` when it cannot be bounded: see [`hull_points`], or `a` and `b` one
/// point). A B-spline with positive weights lies in its control points' convex hull, and
/// the distance to a line is convex, so its greatest value over the curve is at most the
/// greatest over the control points. Each distance is computed in the line's own frame
/// and counted up for its rounding by `64 eps s (1 + D / L)`, with `s` the largest
/// coordinate, `L = |b - a|` and `D` the largest `|p - a|`: `b - a` and `p - a` take one
/// rounding per coordinate on `s`, so the unit direction is off by about `eps s / L`,
/// which moves the perpendicular of a point `D` away by `eps s D / L`; `along` and
/// `d - dir along` take about eight roundings on `D` (at most `2 sqrt 3 s`), and a
/// rational point one more for its weight. 64 of each covers them with room to spare.
/// Whether sheet face `s` meets target face `f` across, not tangentially, along the sheet's rail
/// edge `e` that `f` holds: at the rail's middle, the two faces' normals are further apart than
/// the tangency tolerance `tangency_tol` (radians). A chamfer's sheet meets the faces it ends on
/// across; a round's touches them, and a crease of such a face near the rail is no crossing.
pub fn meets_across_at_rail(
    k: &Kernel,
    sheet: &Brep,
    s: FaceId,
    e: EdgeId,
    target: &Brep,
    f: FaceId,
    tangency_tol: f64,
) -> Result<bool> {
    let curve = edge_curve(k, sheet, e)?;
    let p = curve.evaluate_point(k, edge::interval(sheet, e)?.evaluate(0.5))?;
    let mut normals = [Vec3::default(); 2];
    for (normal, (b, face)) in normals.iter_mut().zip([(sheet, s), (target, f)]) {
        let surface =
            face::p2::surface(b, face)?.ok_or_else(|| input_missing(OverflowInput::FaceSurface))?;
        let domain = face::p2::uv_domain(b, face)?;
        let dropped =
            surface.drop_point::<NoObject>(k, p, &domain, &DropPointOptions::default())?;
        if !dropped.success {
            return Ok(false);
        }
        *normal = surface.evaluate_normal(k, dropped.result_uv, Side::Left, Side::Left)?;
    }
    let [a, b] = normals;
    Ok(a.cross(b).length() > tangency_tol)
}

/// Whether the crease piece `crease` never enters sheet face `s`: the face's classification of it
/// ([`face::p2::classify_free_curve_on_face`]) runs over its whole interval, every run along an
/// edge of the face or off the face. A run along an edge is classified so through its two ends
/// (on an edge or a vertex of the face), not by the classifier's one point inside a run whose
/// ends it could not classify. Such a piece is the sheet's own boundary (the rail a face
/// holds), carried on past the sheet's corner where the target face is larger than the sheet
/// (tangency-labs/solidcraft#37609), and crosses nothing. A crossing taken for such a piece is
/// dropped, and the trim is then refused as taking off the body past the sheet
/// (`takes_off_past_the_sheet`): never a wrong body.
pub fn stays_out_of_sheet_face(
    k: &Kernel,
    sheet: &mut Brep,
    s: FaceId,
    crease: &Curve,
    tol: f64,
) -> Result<bool> {
    let natural = crease.natural_interval();
    let runs = face::p2::classify_free_curve_on_face(k, sheet, s, crease, natural, tol, true)?;
    let covers = runs
        .first()
        .is_some_and(|r| r.interval.min() <= natural.min())
        && runs
            .last()
            .is_some_and(|r| r.interval.max() >= natural.max());
    let on_boundary = |c: PointClassType| {
        matches!(
            c,
            PointClassType::Edge | PointClassType::Edgeuse | PointClassType::Vertex
        )
    };
    Ok(covers
        && runs.iter().all(|r| match r.mid {
            PointClassType::Edge => on_boundary(r.start.0) && on_boundary(r.end.0),
            PointClassType::Unknown => true,
            _ => false,
        }))
}

pub fn distance_to_line_bound(crease: &Curve, a: Point3, b: Point3) -> Option<f64> {
    let (points, hull_scale) = hull_points(crease)?;
    let axis = b - a;
    let len = axis.length();
    let has_length = len > 0.0;
    if !has_length {
        return None;
    }
    let dir = axis / len;
    let scale = smos_max(
        hull_scale,
        smos_max(coordinate_scale(a), coordinate_scale(b)),
    );
    let (mut bound, mut reach) = (0.0_f64, 0.0_f64);
    for p in points {
        let d = p - a;
        let along = d.dot(dir);
        let off = (d - dir * along).length();
        if !off.is_finite() {
            return None;
        }
        bound = smos_max(bound, off);
        reach = smos_max(reach, d.length());
    }
    Some(bound + 64.0 * f64::EPSILON * scale * (1.0 + reach / len))
}

/// An enclosed bound on the distance from every point of `crease` to the plane through
/// `at` with unit normal `normal` (`None` when it cannot be bounded, see [`hull_points`]):
/// the distance to a plane is convex, so the control points' greatest bounds the curve's;
/// each is counted up by `64 eps` of the largest coordinate for its rounding (one per
/// coordinate of `p - at` and three for the dot product, on that size).
fn distance_to_plane_bound(crease: &Curve, at: Point3, normal: Vec3) -> Option<f64> {
    let (points, hull_scale) = hull_points(crease)?;
    let scale = smos_max(hull_scale, coordinate_scale(at));
    let mut bound = 0.0_f64;
    for p in points {
        let off = (p - at).dot(normal).abs();
        if !off.is_finite() {
            return None;
        }
        bound = smos_max(bound, off);
    }
    Some(bound + 64.0 * f64::EPSILON * scale)
}

/// The trimmed endpoints when the seam can be replaced by its chord.
pub fn straight_seam(
    k: &Kernel,
    curve: &Curve,
    iv: &crate::geom::extent1d::Extent1d,
    tol: f64,
) -> Result<Option<(Point3, Point3)>> {
    let a = curve.evaluate_point(k, iv.min())?;
    let b = curve.evaluate_point(k, iv.max())?;
    let length = (b - a).length();
    if !length.is_finite() || length <= tol {
        return Ok(None);
    }
    // A sample test can miss a bow even when all the sampled tangents
    // agree. Bound the entire spline against the actual trim's line.
    let straight = match curve.kind() {
        CurveKind::Line(_) => true,
        CurveKind::BSpline(_) => distance_to_line_bound(curve, a, b).is_some_and(|d| d <= tol),
        _ => false,
    };
    Ok(straight.then_some((a, b)))
}

/// Whether `curve` is straight: a line, or a B-spline whose control points all lie on the
/// line through its ends to rounding. Its ends are returned, with the enclosed bound on
/// its distance from the line through them (0 for a line).
pub fn straight_ends(k: &Kernel, curve: &Curve) -> Result<Option<(Point3, Point3, f64)>> {
    let ivl = curve.natural_interval();
    let (a, b) = (
        curve.evaluate_point(k, ivl.min())?,
        curve.evaluate_point(k, ivl.max())?,
    );
    let deviation = match curve.kind() {
        CurveKind::Line(_) => Some(0.0),
        CurveKind::BSpline(_) => {
            let scale = smos_max(
                smos_max(a.x.abs(), smos_max(a.y.abs(), a.z.abs())),
                smos_max(b.x.abs(), smos_max(b.y.abs(), b.z.abs())),
            );
            distance_to_line_bound(curve, a, b).filter(|&d| d <= 128.0 * f64::EPSILON * scale)
        }
        _ => None,
    };
    Ok(deviation.map(|d| (a, b, d)))
}

/// What a move of an edge onto its crease leaves to the trim: geometry that no longer
/// meets where it did, which the faces the trim deletes must take away (else the trim
/// is refused, never accommodated by a larger tolerance).
#[derive(Debug, Default)]
pub struct MovedEdges {
    /// The edges moved onto their creases.
    pub moved: BTreeSet<EdgeId>,
    /// The moved vertices: an edge through one whose curve misses its new point is off it.
    pub vertices: Vec<crate::topology::VertexId>,
    /// The crease pieces the edges took.
    pub pieces: Vec<Curve>,
}

/// WR-717 (#17633): moves the body edge `e` of face `f`, which `crease` runs along, onto
/// the crease, so that the sheet's boundary is imprinted and sewn where it is instead of
/// being drawn to the edge. Each end vertex goes to where the crease meets one of the
/// vertex's other edges on `f`, within that edge's curve (so the edge keeps its geometry
/// and is only trimmed to it); the edge takes the crease's piece between them. Edges at a
/// moved vertex whose curve passes through its new point are trimmed to it; the others,
/// and the moved edge against its other faces, are recorded in `record` for the trim to
/// take away. Nothing moves (the imprint then draws the section to the edge, as before)
/// when: the edge is not straight, or the crease's piece is not enclosed within `tol` of
/// its line (a bound over the whole piece, [`distance_to_line_bound`]); either end has no
/// meet within `on_tol`; or a move would leave an edge already moved off its new vertex.
#[allow(clippy::too_many_arguments)]
pub fn move_edge_onto_crease(
    k: &Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    f: FaceId,
    e: EdgeId,
    crease: &Curve,
    tol: f64,
    on_tol: f64,
    record: &mut MovedEdges,
) -> Result<bool> {
    let (Some(sv), Some(ev)) = edge::start_end_vertices(b, e)? else {
        return Ok(false);
    };
    if sv == ev {
        return Ok(false);
    }
    let Some((ea, eb, straightness)) = straight_ends(k, &edge_curve(k, b, e)?)? else {
        return Ok(false);
    };
    // the trim checks the moved edge's faces against their planes (below, after the
    // faces past the creases are deleted): a crease on a curved face is not moved
    let planar = match face::p2::surface(b, f)? {
        Some(surface) => plane_of(k, surface)?.is_some(),
        None => false,
    };
    if !planar {
        return Ok(false);
    }
    let mut ends = Vec::with_capacity(2);
    for v in [sv, ev] {
        let p = vertex::point(b, v)?;
        let mut q = None;
        for e2 in vertex::edges(b, v, Some(f))? {
            if e2 == e {
                continue;
            }
            let other = edge_curve(k, b, e2)?;
            q = crease_meets(k, crease, &other, p, tol)?;
            if q.is_some() {
                break;
            }
        }
        let Some(q) = q else {
            return Ok(false);
        };
        let near = q.distance(p) <= on_tol;
        if !near {
            return Ok(false);
        }
        ends.push((v, p, q));
    }
    if ends.iter().all(|&(_, p, q)| p.distance(q) <= tol * 1e-6) {
        return Ok(false);
    }
    let (Some(&(_, _, qs)), Some(&(_, _, qe))) = (ends.first(), ends.get(1)) else {
        return Ok(false);
    };
    let Some(piece) = piece_between(k, crease, qs, qe)? else {
        return Ok(false);
    };
    // the crease's piece within `tol` of the edge over its whole length (its distance to the
    // edge's line, and the edge's own from that line)
    if !matches!(distance_to_line_bound(&piece, ea, eb), Some(d) if d + straightness <= tol) {
        return Ok(false);
    }
    // what each moved vertex does to the edges through it, decided before anything moves
    let mut trims: Vec<(EdgeId, Curve, Point3, Point3)> = Vec::new();
    for &(v, _, q) in &ends {
        for e2 in vertex::edges(b, v, None)? {
            if e2 == e {
                continue;
            }
            let curve = edge_curve(k, b, e2)?;
            let through = matches!(
                drop_on(k, &curve, &curve.natural_interval(), q)?,
                Some((_, dist)) if dist <= tol * 1e-6
            );
            if !through {
                if record.moved.contains(&e2) {
                    // an edge already on its crease would be left off its own vertex
                    return Ok(false);
                }
                // left for the trim to take off (checked once it has)
                continue;
            }
            let (Some(a), Some(z)) = edge::start_end_vertices(b, e2)? else {
                continue;
            };
            if a == z || trims.iter().any(|(t, _, _, _)| *t == e2) {
                // a closed edge through the vertex: its curve already runs through it; an
                // edge between both moved vertices is trimmed once
                continue;
            }
            let at = |x: crate::topology::VertexId| -> Result<Point3> {
                Ok(ends
                    .iter()
                    .find(|&&(w, _, _)| w == x)
                    .map_or(vertex::point(b, x)?, |&(_, _, q)| q))
            };
            trims.push((e2, curve, at(a)?, at(z)?));
        }
    }
    let mut pieces = Vec::new();
    for (e2, curve, pa, pz) in trims {
        let Some(p) = piece_between(k, &curve, pa, pz)? else {
            return Ok(false);
        };
        pieces.push((e2, p));
    }
    // the move
    record.pieces.push(piece.copy(k)?);
    replace_edge_curve(b, env, e, piece)?;
    for &(v, _, q) in &ends {
        let this = (env.key_of)(EntityRef::Vertex(v));
        let key_of = env.key_of;
        let vu_ref = |vu: crate::topology::VertexuseId| key_of(EntityRef::Vertexuse(vu));
        vertex::set_point(
            b,
            v,
            q,
            &mut *env.records,
            &mut *env.attributes,
            env.context.as_deref_mut(),
            this,
            &vu_ref,
        )?;
    }
    for (e2, p) in pieces {
        replace_edge_curve(b, env, e2, p)?;
    }
    record.vertices.extend(ends.iter().map(|&(v, _, _)| v));
    record.moved.insert(e);
    Ok(true)
}

/// #17633: whether the trim kept geometry that an edge's move onto its crease left off
/// (checked once the faces past the creases are deleted; a `true` is refused). Checked on
/// the geometry, not on ids, so an edge or face the imprint split is still found: an edge
/// still at a moved vertex that does not run through it (within `tol * 1e-6`), or an edge
/// along a crease piece (picked by its midpoint) that does not lie, by the enclosed bound
/// of its control points, on the plane of every face it bounds (a face that is not planar
/// fails).
pub fn move_leftovers_kept(k: &Kernel, target: &Brep, moves: &MovedEdges, tol: f64) -> Result<bool> {
    let on = tol * 1e-6;
    for &v in &moves.vertices {
        if target.vertex(v).is_err() {
            continue;
        }
        let p = vertex::point(target, v)?;
        for e in vertex::edges(target, v, None)? {
            let curve = edge_curve(k, target, e)?;
            let through = matches!(
                drop_on(k, &curve, &curve.natural_interval(), p)?,
                Some((_, dist)) if dist <= on
            );
            if !through {
                return Ok(true);
            }
        }
    }
    if moves.pieces.is_empty() {
        return Ok(false);
    }
    for e in crate::topology::brep::p1::edges(target, None)? {
        let curve = edge_curve(k, target, e)?;
        let mid = curve.evaluate_point(k, curve.natural_interval().evaluate(0.5))?;
        // picks the edges along a piece (the acceptance below is a bound)
        let mut along = false;
        for piece in &moves.pieces {
            along = matches!(
                drop_on(k, piece, &piece.natural_interval(), mid)?,
                Some((_, dist)) if dist <= on
            );
            if along {
                break;
            }
        }
        if !along {
            continue;
        }
        for g in edge::faces(target, e, None)? {
            let plane = match face::p2::surface(target, g)? {
                Some(surface) => plane_of(k, surface)?,
                None => None,
            };
            let on_plane = plane.is_some_and(|(at, normal)| {
                matches!(distance_to_plane_bound(&curve, at, normal), Some(d) if d <= on)
            });
            if !on_plane {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// The fraction of the body's tolerance the creases and the open ends' sections are
/// fitted to (#17673). Each becomes an edge between the sheet and a planar face of the
/// body, whose area (and the body's volume) follows the edge's curve while the sheet's
/// side follows its surface: a curve fitted to the body's tolerance (1e-5) lies up to
/// ~3e-6 off the sheet, which moves a box's variable round 1.3e-7 of its volume. A
/// thousandth keeps them within ~1e-8, the sheet surface's own accuracy.
pub const SECTION_FIT: f64 = 1e-3;

/// The point where `curve` crosses face `f` of `b`'s surface, solved from `start` by
/// Newton's method on the curve's parameter: each step zeroes the distance to the
/// surface's tangent plane at the foot of the current point (the plane itself for a
/// planar face), so it converges quadratically wherever the curve crosses the surface,
/// however shallow the crossing. Accepted only on the solved residual: the point on
/// `curve` when its distance along the normal to the tangent plane at its foot is within
/// `tol * 1e-6`, or within 64 eps of its own coordinates where those ulps are larger
/// (iterated on while that still halves the residual). `None` when the face has no
/// surface, a drop or an evaluation fails, the curve runs along the tangent plane to
/// rounding, or no step within 32 reaches the residual (a crossing past the curve's end,
/// or none): no crossing, so the caller leaves the piece where it ends. The crossing comes
/// with its parameter on `curve`: the point is `curve` evaluated there.
fn crosses_surface(
    k: &Kernel,
    curve: &Curve,
    b: &Brep,
    f: FaceId,
    start: Point3,
    tol: f64,
) -> Result<Option<(f64, Point3)>> {
    let Some(surface) = face::p2::surface(b, f)? else {
        return Ok(None);
    };
    let plane = plane_of(k, surface)?;
    let domain = if plane.is_none() {
        Some(surface.natural_uv_domain_with_nurb(k)?)
    } else {
        None
    };
    let interval = curve.natural_interval();
    let Some((mut t, _)) = drop_on(k, curve, &interval, start)? else {
        return Ok(None);
    };
    // (the residual, the parameter, the point)
    let mut found: Option<(f64, f64, Point3)> = None;
    for _ in 0..32 {
        let d = curve.evaluate(k, t, 1, false, false)?;
        let (Some(&p), Some(&dp)) = (d.first(), d.get(1)) else {
            return Ok(None);
        };
        // the foot of `p` on the surface and the unit normal there
        let (foot, normal) = match (plane, &domain) {
            (Some((at, n)), _) => (p - n * (p - at).dot(n), n),
            (None, Some(domain)) => {
                let dropped =
                    surface.drop_point::<NoObject>(k, p, domain, &DropPointOptions::default())?;
                if !dropped.success {
                    return Ok(None);
                }
                let e = surface.evaluate(k, dropped.result_uv, 1, 1, EvaluateFlags::default())?;
                let (Some(&foot), Some(&su), Some(&sv)) = (
                    e.first().and_then(|r| r.first()),
                    e.get(1).and_then(|r| r.first()),
                    e.first().and_then(|r| r.get(1)),
                ) else {
                    return Ok(None);
                };
                let Ok(n) = su.cross(sv).unitize() else {
                    return Ok(None);
                };
                (foot, n)
            }
            (None, None) => return Ok(None),
        };
        // the residual along the normal (a drop's tangential error is not the crossing's);
        // accepted at `tol * 1e-6`, or at the rounding of `p`'s own coordinates where
        // those are so large that their ulps exceed it
        let gap = normal.dot(p - foot).abs();
        let accept = smos_max(
            tol * 1e-6,
            64.0 * f64::EPSILON * smos_max(p.x.abs(), smos_max(p.y.abs(), p.z.abs())),
        );
        // NaN fails every comparison and so is never accepted
        if gap <= accept {
            match found {
                Some((best, _, _)) if gap > 0.5 * best => break,
                _ => found = Some((gap, t, p)),
            }
            if gap == 0.0 {
                break;
            }
        }
        let slope = normal.dot(dp);
        let solvable = slope.abs() > 64.0 * f64::EPSILON * dp.length();
        if !solvable {
            break;
        }
        t = smos_min(
            smos_max(t - normal.dot(p - foot) / slope, interval.min()),
            interval.max(),
        );
    }
    Ok(found.map(|(_, t, p)| (t, p)))
}

/// The refusal of a crease piece (its kind `kind`) whose first end with a meet (the start
/// at `start.0` where it has one, else the end at `end.0`) has no construction to put it on
/// its meet: a curve kind with no control polygon, or a B-spline not clamped there, whose
/// end is not its classified end (#17673; never a piece left short of its meet).
fn piece_end_unbuildable(
    kind: &'static str,
    start: (f64, Option<Point3>),
    end: (f64, Option<Point3>),
) -> SolidError {
    let (at_end, t) = match start.1 {
        Some(_) => (false, start.0),
        None => (true, end.0),
    };
    SolidError::blend(
        OP,
        BlendFailure::CreasePieceEndUnbuildable { kind, at_end, t },
    )
}

/// `crease` with each B-spline clamped at both ends: an unclamped one as the same curve
/// over its domain ([`clamped_spline`]), whose natural ends are its real ends; any other
/// as it is. The trim classifies, meets and ends its pieces on this curve, so an end it
/// records is the piece's end (#17673 review: an unclamped crease's natural end is its end
/// control point, off the curve, and the kernel cannot evaluate it inside its domain).
pub fn crease_as_clamped(crease: &Curve) -> Result<std::borrow::Cow<'_, Curve>> {
    Ok(match crease.kind() {
        CurveKind::BSpline(spline) if !spline_clamped(spline)? => {
            std::borrow::Cow::Owned(Curve::from(clamped_spline(spline)?))
        }
        _ => std::borrow::Cow::Borrowed(crease),
    })
}

/// An invariant of the crease piece's end construction that did not hold (a B-spline
/// with too few knots or control points, or one not clamped where its end is moved):
/// `Unsupported`, never a piece left short of its meet.
const fn piece_end_unsupported(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason,
    }
}

/// Whether `spline`'s knots are clamped at both ends (the first and the last `p + 1`
/// equal), so that each end of the curve is its end control point.
pub fn spline_clamped(spline: &BSplineCurve) -> Result<bool> {
    let nurb = spline.nurb_ref()?;
    Ok(is_clamped(nurb.knots(), nurb.degree()))
}

/// `spline` as a B-spline clamped at both ends: a clamped one as it is
/// ([`BSplineCurve::clone_exact`]). An unclamped one (its first or last `p + 1` knots not
/// all equal) is a curve over its domain `[U_p, U_{m-p}]` only: the kernel's B-spline is
/// clamped by contract, its canonical constructor
/// ([`BSplineCurve::create_canonical`]) reads unclamped knots so, and its evaluation
/// gives the end control point at a natural end `U0` or `Um` but the end span's
/// polynomial just inside it, two different points. Such a curve is clamped to its
/// domain by knot insertion ([`clamp_curve`], `N_IgesClampCrv`, as the canonical
/// constructor does), which leaves every point of the domain where it is, so its ends
/// are the domain's end points and its end control points.
pub fn clamped_spline(spline: &BSplineCurve) -> Result<BSplineCurve> {
    if spline_clamped(spline)? {
        return Ok(spline.clone_exact());
    }
    let nurb = spline.nurb_ref()?;
    let p = nurb.degree();
    let u = nurb.knots();
    let at = |i: Option<usize>| {
        i.and_then(|i| u.get(i))
            .copied()
            .ok_or_else(|| piece_end_unsupported("a crease piece's B-spline with too few knots"))
    };
    let domain = [at(Some(p))?, at(u.len().checked_sub(p + 1))?];
    let mut clamped = nurb.clone();
    clamp_curve(&mut clamped, domain)?;
    Ok(BSplineCurve::from_gw_nurb(spline.dim(), &clamped))
}

/// `spline`'s end (`at_end`: the last; else the first) put at `q` by moving its end
/// control point, with its weight. A clamped end is that control point, whose rational
/// basis function lies in `[0, 1]` and vanishes past the end span, so the end lands on
/// `q` and no point of the curve moves farther than `|q - end|`, and only the end span
/// moves. `Unsupported` for a B-spline not clamped at both ends (never one from
/// [`clamped_spline`]).
fn move_spline_end(spline: &mut BSplineCurve, at_end: bool, q: Point3) -> Result<()> {
    if !spline_clamped(spline)? {
        return Err(piece_end_unsupported(
            "a crease piece's B-spline end that is not its control point",
        ));
    }
    let idx = if at_end {
        spline
            .number_control_points()?
            .checked_sub(1)
            .ok_or_else(|| {
                piece_end_unsupported("a crease piece's B-spline with no control point")
            })?
    } else {
        0
    };
    let (_, w) = spline.control_point(ControlPointForm::EuclideanRational, idx)?;
    spline.set_control_point(ControlPointForm::EuclideanRational, idx, q, w)?;
    Ok(())
}

/// #17673: [`crate::blend::fillet_overflow::pieces_in_face`] for a crease on target face
/// `f`, each piece run on to the crease's own end (start or end) when every run between
/// the piece and that end is classified along an edge of the face (within `tol` of it).
/// A crease of a sheet tangent to the face beside `f` (a round rolling on it) meets `f`'s
/// edge there at a shallow angle: it comes within `tol` of that edge a run before its
/// end, which lies on the edge (the sheet's rail end). Clipped where it comes within
/// `tol`, the piece stops short of the corner by that run, and the sheet's boundary no
/// longer closes there.
///
/// The run-on is not limited to that approach: any stretch from a piece to the crease's
/// end that lies along the face's edges is taken into the piece, whether it is a shallow
/// approach or a crease that runs along an edge to its end. Either way the sheet is split
/// along the same stretch as the piece and its along-edge runs together (WR-717), now as
/// one curve. A stretch along an edge followed by another run inside the face, or a
/// crease that ends off the face's boundary, is not run on: those pieces are clipped as
/// before.
///
/// The crease's along-edge runs ([`crate::blend::fillet_overflow::pieces_along_edges`],
/// from the same classification) are appended to `along`, each marked whether a piece was
/// run on over it, so that the caller splits the sheet along each stretch once.
pub fn pieces_in_face_to_ends(
    k: &Kernel,
    crease: &Curve,
    b: &mut Brep,
    f: FaceId,
    tol: f64,
    pieces: &mut Vec<Curve>,
    along: &mut Vec<(Curve, bool)>,
) -> Result<Vec<(EdgeId, f64)>> {
    let natural = crease.natural_interval();
    let runs = face::p2::classify_free_curve_on_face(k, b, f, crease, natural, tol, true)?;
    // which runs a piece was run on over
    let mut taken = vec![false; runs.len()];
    for (i, run) in runs.iter().enumerate() {
        if run.mid != PointClassType::Face {
            continue;
        }
        let (mut lo, mut hi) = (run.interval.min(), run.interval.max());
        let (mut on_before, mut on_after) = (false, false);
        // the runs before it, all along an edge, reaching the crease's start
        let before = runs.get(..i).unwrap_or_default();
        if !before.is_empty()
            && before.iter().all(|r| r.mid == PointClassType::Edge)
            && before
                .first()
                .is_some_and(|r| r.interval.min() <= natural.min())
        {
            lo = natural.min();
            on_before = true;
        }
        let after = runs.get(i + 1..).unwrap_or_default();
        if !after.is_empty()
            && after.iter().all(|r| r.mid == PointClassType::Edge)
            && after
                .last()
                .is_some_and(|r| r.interval.max() >= natural.max())
        {
            hi = natural.max();
            on_after = true;
        }
        let a = crease.evaluate_point(k, lo)?;
        let z = crease.evaluate_point(k, hi)?;
        if a.distance(z) <= tol && !crease.is_closed(k, &natural, tol)? {
            continue;
        }
        let mut piece = crease.copy(k)?;
        let ivl = crate::geom::extent1d::Extent1d::from_min_max(lo, hi);
        if ivl != piece.natural_interval() {
            let mut trim = ivl;
            piece.trim(
                k,
                &mut trim,
                crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
            )?;
        }
        pieces.push(piece);
        if on_before {
            taken.iter_mut().take(i).for_each(|t| *t = true);
        }
        if on_after {
            taken.iter_mut().skip(i + 1).for_each(|t| *t = true);
        }
    }
    // `pieces_along_edges`, step for step, on the same runs
    for (run, &taken) in runs.iter().zip(&taken) {
        if run.mid != PointClassType::Edge {
            continue;
        }
        let ivl = run.interval;
        let a = crease.evaluate_point(k, ivl.min())?;
        let z = crease.evaluate_point(k, ivl.max())?;
        if a.distance(z) <= tol && !crease.is_closed(k, &natural, tol)? {
            continue;
        }
        let mut piece = crease.copy(k)?;
        if ivl != piece.natural_interval() {
            let mut trim = ivl;
            piece.trim(
                k,
                &mut trim,
                crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
            )?;
        }
        along.push((piece, taken));
    }
    let mut events: Vec<(EdgeId, f64)> = runs
        .iter()
        .flat_map(|run| {
            [
                run.start.1.zip(run.start_edge_param),
                run.end.1.zip(run.end_edge_param),
            ]
            .into_iter()
            .flatten()
        })
        .collect();
    // A run end classified at a vertex names no edge, yet the crease leaves the face there
    // across each of the face's own edges that meet it: each is an event, at the parameter
    // of the vertex on it. Edges at the vertex that bound other faces only (a seam of the
    // face next door, between two uses of that one face) separate no face from this one,
    // so the crease crosses none of them out of this face (#2385's disc: a crease along
    // the bottom edge through the vertex at the foot of the side face's seam).
    for v in runs
        .iter()
        .flat_map(|run| [run.start_vertex, run.end_vertex])
        .flatten()
    {
        for e in vertex::edges(b, v, Some(f))? {
            let at_start = edge::start_vertex(b, e)? == Some(v);
            let range = edge::interval(b, e)?;
            let parameter = if at_start { range.min() } else { range.max() };
            if !events.contains(&(e, parameter)) {
                events.push((e, parameter));
            }
        }
    }
    Ok(events)
}

/// Deletes detached pieces of a split round face that lie strictly in an extension beyond
/// the blended edge's ends, separated from the real round by a deleted obstacle or gap piece.
///
/// When an extended fillet sheet passes completely through an adjoining wall or boss (for an
/// adding blend) or across a gap into another wall (for a taking blend), the tail that
/// re-emerges on the far side has the same in/out material class as the real fillet and would
/// otherwise survive crease trimming as an unsewn island.
#[allow(clippy::too_many_arguments)]
pub fn prune_detached_extension_pieces(
    k: &mut Kernel,
    sheet: &mut Brep,
    orig_domain: &crate::geom::extent2d::Extent2d,
    kept_of_s: &[(FaceId, crate::geom::extent2d::Extent2d)],
    blended_edge: EdgeId,
    blended_curve: &Curve,
    target: &Brep,
    piece_round: &mut BTreeMap<FaceId, usize>,
) -> Result<()> {
    if kept_of_s.len() <= 1 || edge::is_closed(target, blended_edge)? {
        return Ok(());
    }
    let Some(&(first_piece, _)) = kept_of_s.first() else {
        return Ok(());
    };
    let surface = face::p2::surface(sheet, first_piece)?
        .ok_or_else(|| input_missing(OverflowInput::FaceSurface))?
        .clone_for_evaluation()?;
    let ivl = blended_curve.natural_interval();
    let p_start = blended_curve.evaluate_point(k, ivl.min())?;
    let p_mid = blended_curve.evaluate_point(k, ivl.evaluate(0.5))?;
    let p_end = blended_curve.evaluate_point(k, ivl.max())?;
    let d_start =
        surface.drop_point::<NoObject>(k, p_start, orig_domain, &DropPointOptions::default())?;
    let d_mid =
        surface.drop_point::<NoObject>(k, p_mid, orig_domain, &DropPointOptions::default())?;
    let d_end =
        surface.drop_point::<NoObject>(k, p_end, orig_domain, &DropPointOptions::default())?;
    if !(d_start.success && d_mid.success && d_end.success) {
        return Ok(());
    }
    let du_span = (orig_domain.max().x - orig_domain.min().x).abs();
    let dv_span = (orig_domain.max().y - orig_domain.min().y).abs();
    if !(du_span > 0.0 && dv_span > 0.0) {
        return Ok(());
    }
    let u_travel = ((d_start.result_uv.x - d_mid.result_uv.x).abs()
        + (d_mid.result_uv.x - d_end.result_uv.x).abs())
        / du_span;
    let v_travel = ((d_start.result_uv.y - d_mid.result_uv.y).abs()
        + (d_mid.result_uv.y - d_end.result_uv.y).abs())
        / dv_span;
    let spine_is_u = u_travel >= v_travel;
    let (s_start, s_mid, s_end) = if spine_is_u {
        (d_start.result_uv.x, d_mid.result_uv.x, d_end.result_uv.x)
    } else {
        (d_start.result_uv.y, d_mid.result_uv.y, d_end.result_uv.y)
    };
    let (spine_lo, spine_hi) = (smos_min(s_start, s_end), smos_max(s_start, s_end));
    let spine_len = spine_hi - spine_lo;
    if !(spine_len > 0.0 && s_mid > spine_lo && s_mid < spine_hi) {
        return Ok(());
    }
    let pad = 1.0e-6 * spine_len;
    let mut keep: BTreeSet<FaceId> = BTreeSet::new();
    for &(p, dom) in kept_of_s {
        let (p_lo, p_hi) = if spine_is_u {
            (dom.min().x, dom.max().x)
        } else {
            (dom.min().y, dom.max().y)
        };
        if p_hi >= spine_lo - pad && p_lo <= spine_hi + pad {
            keep.insert(p);
        }
    }
    if keep.is_empty() || keep.len() == kept_of_s.len() {
        return Ok(());
    }
    // Retain any piece still edge-connected in `sheet` to a piece covering the blended edge.
    let candidates: BTreeSet<FaceId> = kept_of_s.iter().map(|&(p, _)| p).collect();
    let mut front: Vec<FaceId> = keep.iter().copied().collect();
    while let Some(f) = front.pop() {
        for e in face::p4::edges(sheet, f, None, false, None)? {
            for nb in edge::faces(sheet, e, None)? {
                if candidates.contains(&nb) && keep.insert(nb) {
                    front.push(nb);
                }
            }
        }
    }
    for &(p, _) in kept_of_s {
        if !keep.contains(&p) {
            with_kernel_callbacks(k, sheet, |k, b, env| delete(k, b, env, p))?;
            piece_round.remove(&p);
        }
    }
    Ok(())
}

/// #19696: the material class of sheet piece `p` (`in_material`'s `(in, on_boundary)`)
/// from a probe at least `clearance` from every edge of the piece, when its first probe
/// `inner` (classified on the target's boundary) lies within `clearance` of one; `None`
/// when `inner` is clear of them (its class stands) or no probe of the piece is, and the
/// farthest lies on the boundary.
///
/// The piece's edges are its creases and rails: each lies on a face of the target, within
/// the trim's tolerance. A probe within the target's zone tolerance and the trim's `on_tol`
/// of one of them can classify on the target's boundary because it is beside that edge,
/// whatever the piece does away from it. `CalculateAnInternalPoint` puts its point at a
/// fixed fraction of the piece's first interior UV interval, so how far it lies from the
/// piece's edges scales with the part, while `clearance` does not: on a small enough part
/// the same piece's probe came within it of a crease (a sliver of a round past a 1.2 mm
/// slab, at 1.7e-5 from its crease with the wall at half the size it built at). The probe
/// taken instead is the sample of `face::p2::interior_line_samples` (at the middle of each
/// interior interval of the same UV lines) farthest from the piece's edges, by the exact
/// closest point on each edge's curve: a sample that far from every edge and still on the
/// boundary is the piece itself lying on it, away from its creases. A piece with no sample
/// that far takes its farthest sample's class when that sample is off the boundary
/// (solidcore#3496), and `None` otherwise.
pub fn classify_clear_of_piece_edges(
    k: &Kernel,
    sheet: &mut Brep,
    p: FaceId,
    target: &mut Brep,
    inner: Point3,
    clearance: f64,
) -> Result<Option<(bool, bool)>> {
    let edges = face::p4::edges(sheet, p, None, false, None)?;
    // the distance from `q` to the nearest edge of the piece; none when an edge gives no
    // closest point (unmeasured: taken as no clearance)
    let gap = |q: Point3, sheet: &Brep| -> Result<Option<f64>> {
        let mut nearest = f64::INFINITY;
        for &e in &edges {
            match crate::query::edge::closest_point(k, sheet, e, q)? {
                Some(c) => nearest = nearest.min(c.distance),
                None => return Ok(None),
            }
        }
        Ok(Some(nearest))
    };
    if gap(inner, sheet)?.is_some_and(|d| d > clearance) {
        return Ok(None);
    }
    let mut best: Option<(f64, Point3)> = None;
    for q in face::p2::interior_line_samples(k, sheet, p, 0.5)? {
        if let Some(d) = gap(q, sheet)? {
            if best.is_none_or(|(b, _)| d > b) {
                best = Some((d, q));
            }
        }
    }
    let Some((d, q)) = best else {
        return Ok(None);
    };
    let class = in_material(k, target, q)?;
    // solidcore#3496: a piece too small for any sample to clear `clearance` (on an imported
    // part's 0.01 tolerance it is 0.2: a 0.39 x 0.55 corner of a chamfer past a bevel) is
    // still classified by its sample farthest from its edges when that lies off the
    // boundary: a piece lying on the boundary lies on it everywhere, not only beside its
    // edges. One on the boundary there is no evidence either way.
    if d > clearance || !class.1 {
        Ok(Some(class))
    } else {
        Ok(None)
    }
}

/// Whether `q`, the crossing of `edge_curve` with the face, is the meet this crease stops
/// short of. The classification ends the piece where it is still `tol` from the edge, and
/// a shallow crossing (angle `theta` between the two tangents) is up to `2 tol / sin(theta)`
/// further on: each curve lies in a tube of radius `tol`, and those tubes meet that far
/// along the edge. The closest point of the crease to `q` is this end, so the curve does
/// not already pass the crossing, and the gap is shorter than the piece, so the meet is
/// not the crossing at the piece's other end.
#[allow(clippy::too_many_arguments)]
fn short_of_shallow_crossing(
    k: &Kernel,
    crease: &Curve,
    edge_curve: &Curve,
    t: f64,
    end: Point3,
    q: Point3,
    tq: f64,
    tol: f64,
    other: Point3,
) -> Result<bool> {
    let foot = crease.evaluate_point(k, tq)?;
    if foot.distance(end) > tol {
        return Ok(false);
    }
    let gap = q.distance(end);
    if gap <= tol || gap >= end.distance(other) {
        return Ok(false);
    }
    let c_der = crease.evaluate(k, t, 1, false, false)?;
    let Some(c_tan) = c_der.get(1).copied() else {
        return Ok(false);
    };
    let Some((et, _)) = drop_on(k, edge_curve, &edge_curve.natural_interval(), end)? else {
        return Ok(false);
    };
    let e_der = edge_curve.evaluate(k, et, 1, false, false)?;
    let Some(e_tan) = e_der.get(1).copied() else {
        return Ok(false);
    };
    let (c_len, e_len) = (c_tan.length(), e_tan.length());
    if c_len <= 0.0 || e_len <= 0.0 {
        return Ok(false);
    }
    let sin_theta = c_tan.cross(e_tan).length() / (c_len * e_len);
    Ok(sin_theta > 0.0 && gap * sin_theta <= 2.0 * tol)
}

/// #17673: the pieces of the crease `crease` (on face `f` of `target`) that lie inside the
/// sheet face `s` (its runs classified in the face, as [`crate::blend::fillet_overflow::pieces_in_face`]), each end that
/// the classification puts on a boundary edge of the sheet face (one no other sheet face
/// shares) ended where that edge's curve crosses `f`'s surface ([`crosses_surface`]):
/// the merge then joins the two at a point both curves pass through, and the edge is split
/// on its own curve (it was split where the piece's end dropped onto it, up to `tol` off,
/// and kept its curve short of its new vertex).
///
/// The meet is taken when it lies on the crease (within `tol`) at a parameter between the
/// end and the far end of the runs beyond it that the classification puts along that same
/// edge, `tol` past those, or within `tol` of the end. Where the crease runs into the edge
/// at a shallow angle (a sheet tangent to the face the edge lies on), the classification
/// ends the piece where the crease comes within `tol` of the edge, short of their meet by
/// up to the length of that run. The piece is trimmed to the meet's parameter and ends
/// exactly on the meet ([`piece_ending_at`], by a construction chosen from its geometry;
/// a typed refusal for a curve kind it has none for). An end with no such meet is left as
/// classified. Where the two meets come out of order (each past the other), the piece
/// keeps both its classified ends (as before #17673).
///
/// Each meet taken is also appended to `splits`: the sheet edge and the parameter of the
/// meet on its curve. The caller splits the edge there ([`split_sheet_edges_at_meets`])
/// before the merge, so that the edge's two halves end exactly on the meet. Left to the
/// merge, the edge was split where its own curve/curve intersection put the piece's end,
/// up to ~1e-12 off the meet (a variable round past a box's top, 2 to 50: its rail on the
/// box's side was split 9.7e-13 from the vertex the bottom's crease ended on).
pub fn pieces_ending_at_meets(
    k: &Kernel,
    crease: &Curve,
    sheet: &mut Brep,
    s: FaceId,
    target: &Brep,
    f: FaceId,
    tol: f64,
    pieces: &mut Vec<Curve>,
    splits: &mut Vec<(EdgeId, f64)>,
) -> Result<()> {
    // classified, met and ended on the crease clamped, so every recorded end is its piece's
    let clamped = crease_as_clamped(crease)?;
    let crease: &Curve = &clamped;
    let natural = crease.natural_interval();
    let runs = face::p2::classify_free_curve_on_face(k, sheet, s, crease, natural, tol, true)?;
    for (i, run) in runs.iter().enumerate() {
        if run.mid != PointClassType::Face {
            continue;
        }
        let ivl = run.interval;
        let a = crease.evaluate_point(k, ivl.min())?;
        let z = crease.evaluate_point(k, ivl.max())?;
        if a.distance(z) <= tol && !crease.is_closed(k, &natural, tol)? {
            continue;
        }
        // each end: its parameter, the boundary edge it lies on, and the parameter the
        // runs beyond it along that edge reach
        let mut ends: [(f64, Option<Point3>); 2] = [(ivl.min(), None), (ivl.max(), None)];
        // the sheet edge and the parameter on it of each end's meet
        let mut on_sheet: [Option<(EdgeId, f64)>; 2] = [None, None];
        for (side, (slot, split)) in ends.iter_mut().zip(on_sheet.iter_mut()).enumerate() {
            let (t, (_, on_edge)) = if side == 0 {
                (ivl.min(), run.start)
            } else {
                (ivl.max(), run.end)
            };
            let Some(e) = on_edge else {
                continue;
            };
            if !edge::is_lamina(sheet, e)? {
                continue;
            }
            // the runs beyond this end along the same edge
            let mut reach = t;
            let mut j = i;
            loop {
                let next = if side == 0 {
                    j.checked_sub(1)
                } else {
                    Some(j + 1)
                };
                let Some(n) = next else { break };
                let Some(r) = runs.get(n) else { break };
                let along = r.mid == PointClassType::Edge
                    && (if side == 0 { r.end.1 } else { r.start.1 }) == Some(e);
                if !along {
                    break;
                }
                reach = if side == 0 {
                    r.interval.min()
                } else {
                    r.interval.max()
                };
                j = n;
            }
            let end = crease.evaluate_point(k, t)?;
            let edge_curve = edge_curve(k, sheet, e)?;
            let Some((te, q)) = crosses_surface(k, &edge_curve, target, f, end, tol)? else {
                continue;
            };
            let Some((tq, d)) = drop_on(k, crease, &natural, q)? else {
                continue;
            };
            let on_crease = d <= tol;
            let (lo, hi) = if t <= reach { (t, reach) } else { (reach, t) };
            let within = (tq >= lo && tq <= hi) || q.distance(end) <= tol || {
                let past = crease.evaluate_point(k, tq)?;
                let at_reach = crease.evaluate_point(k, reach)?;
                past.distance(at_reach) <= tol
            };
            if on_crease && within {
                *slot = (tq, Some(q));
                *split = Some((e, te));
            } else if short_of_shallow_crossing(
                k,
                crease,
                &edge_curve,
                t,
                end,
                q,
                tq,
                tol,
                crease.evaluate_point(k, if side == 0 { ivl.max() } else { ivl.min() })?,
            )? {
                // the classified parameter: the curve's domain stops at this end, and
                // moving that control point lands it on the crossing
                *slot = (t, Some(q));
                *split = Some((e, te));
            }
        }
        let [start, end] = ends;
        let classified = ((ivl.min(), None), (ivl.max(), None));
        // two meets out of order (each end's meet past the other's): the ends as
        // classified
        let (start, end) = if start.0 < end.0 {
            splits.extend(on_sheet.into_iter().flatten());
            (start, end)
        } else {
            classified
        };
        pieces.push(piece_ending_at(k, crease, start, end, tol)?);
    }
    Ok(())
}

/// Splits each sheet edge of `splits` at its parameter (a crease piece's meet,
/// [`pieces_ending_at_meets`]), before the merge joins the pieces to the sheet: the new
/// vertex is the edge's curve there, the point the piece ends on, and both halves keep the
/// edge's curve, so each ends exactly on it. An edge split before at another meet is
/// split again in the half whose interval holds the parameter. A meet within `tol` of an
/// end of that edge (half), whose vertex is already there, or one the split refuses, is
/// left to the merge, as before.
pub fn split_sheet_edges_at_meets(
    k: &mut Kernel,
    sheet: &mut Brep,
    splits: &[(EdgeId, f64)],
    tol: f64,
) -> Result<()> {
    // each split edge's current pieces
    let mut halves: BTreeMap<EdgeId, Vec<EdgeId>> = BTreeMap::new();
    for &(e, t) in splits {
        let current = halves.get(&e).cloned().unwrap_or_else(|| vec![e]);
        let mut target = None;
        for c in current {
            let ivl = edge::interval(sheet, c)?;
            if ivl.min() < t && t < ivl.max() {
                target = Some(c);
                break;
            }
        }
        let Some(c) = target else {
            continue;
        };
        let curve =
            edge::curve(sheet, c)?.ok_or_else(|| input_missing(OverflowInput::EdgeCurve))?;
        let at = curve.evaluate_point(k, t)?;
        let near_end = match edge::start_end_vertices(sheet, c)? {
            (Some(sv), Some(ev)) => {
                vertex::point(sheet, sv)?.distance(at) <= tol
                    || vertex::point(sheet, ev)?.distance(at) <= tol
            }
            _ => true,
        };
        if near_end {
            continue;
        }
        let split = with_kernel_callbacks(k, sheet, |k, b, env| {
            let key_of = env.key_of;
            let curve_ref = |e: EdgeId, kind: i64| ObjectRef {
                key: key_of(EntityRef::Edge(e)).key,
                type_code: kind,
            };
            crate::topology::brep::p9::make_vertex_split_edge(k, b, c, t, env, &curve_ref)
        })?;
        if let (true, Some([e1, e2])) = (split.split, split.edges) {
            let list = halves.entry(e).or_insert_with(|| vec![e]);
            list.retain(|&x| x != c);
            list.push(e1);
            list.push(e2);
        }
    }
    Ok(())
}

/// `crease` trimmed to `start.0 .. end.0`, each end that has a meet ending exactly on it,
/// by a construction chosen from the piece's geometry:
/// - a line: the line between its two ends, each meet in place of its end (a line still,
///   every point within `|q - end|` of where it was); `Degenerate` where the two are within
///   `tol` of each other;
/// - a B-spline, or a conic (an ellipse or circle, hyperbola or parabola, taken as its
///   exact rational B-spline, the kernel's own NURB of it), clamped at both ends: each
///   end's control point moved onto its meet ([`move_spline_end`]). One not clamped (its
///   natural end a control point off the curve, not the end the caller classified) is
///   refused ([`BlendFailure::CreasePieceEndUnbuildable`]); the trim's creases are clamped
///   before they are classified ([`crease_as_clamped`]);
/// - any other kind (a curve with no control polygon):
///   [`BlendFailure::CreasePieceEndUnbuildable`], naming the kind and the first end with a
///   meet, never a piece left ending short of its meet.
///
/// Both meets are applied, or none and the error: a meet taken at one end is never
/// dropped because of the other. A piece with no meet is the trimmed crease as it is.
pub fn piece_ending_at(
    k: &Kernel,
    crease: &Curve,
    start: (f64, Option<Point3>),
    end: (f64, Option<Point3>),
    tol: f64,
) -> Result<Curve> {
    let mut piece = crease_piece(k, crease, start.0, end.0)?;
    if start.1.is_none() && end.1.is_none() {
        return Ok(piece);
    }
    match piece.kind() {
        CurveKind::Line(_) => {
            let ivl = piece.natural_interval();
            let a = match start.1 {
                Some(q) => q,
                None => piece.evaluate_point(k, ivl.min())?,
            };
            let z = match end.1 {
                Some(q) => q,
                None => piece.evaluate_point(k, ivl.max())?,
            };
            // the meets within `tol` of each other: no line between them
            if a.distance(z) <= tol {
                return Err(SolidError::Degenerate {
                    operation: OP,
                    entity: None,
                });
            }
            let mut line = Line::from_points(a, z, piece.dim());
            line.make_nurb()?;
            Ok(Curve::from(line))
        }
        CurveKind::BSpline(_)
        | CurveKind::Ellipse(_)
        | CurveKind::Hyperbola(_)
        | CurveKind::Parabola(_) => {
            // a B-spline is edited in place; a conic is replaced by its exact NURB. Either
            // must be clamped at both ends: an unclamped one's ends are not its classified
            // ends ([`crease_as_clamped`] clamps the trim's creases first)
            let replacement = {
                let base = piece.b_spline_base().ok_or_else(|| {
                    piece_end_unsupported("a crease piece with no B-spline of its own")
                })?;
                if !spline_clamped(base)? {
                    let kind = match piece.kind() {
                        CurveKind::BSpline(_) => "unclamped B-spline",
                        _ => "conic with an unclamped NURB",
                    };
                    return Err(piece_end_unbuildable(kind, start, end));
                }
                match piece.kind() {
                    CurveKind::BSpline(_) => None,
                    _ => Some(base.clone_exact()),
                }
            };
            if let Some(nurb) = replacement {
                piece = Curve::from(nurb);
            }
            let CurveKind::BSpline(spline) = piece.kind_mut() else {
                return Err(piece_end_unsupported(
                    "a crease piece with no B-spline of its own",
                ));
            };
            if let Some(q) = start.1 {
                move_spline_end(spline, false, q)?;
            }
            if let Some(q) = end.1 {
                move_spline_end(spline, true, q)?;
            }
            Ok(piece)
        }
        CurveKind::Hermite(_)
        | CurveKind::Projected(_)
        | CurveKind::Iso(_)
        | CurveKind::Offset(_)
        | CurveKind::Conic(_)
        | CurveKind::CrvInVolume(_)
        | CurveKind::CrvOnSurf(_)
        | CurveKind::TangentField(_)
        | CurveKind::Composite(_) => Err(piece_end_unbuildable(piece.kind().name(), start, end)),
    }
}

/// `crease` trimmed to `t0 .. t1`.
pub fn crease_piece(k: &Kernel, crease: &Curve, t0: f64, t1: f64) -> Result<Curve> {
    let mut piece = crease.copy(k)?;
    let trim_to = crate::geom::extent1d::Extent1d::from_min_max(t0, t1);
    if trim_to != piece.natural_interval() {
        let mut trim = trim_to;
        piece.trim(
            k,
            &mut trim,
            crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
        )?;
    }
    Ok(piece)
}

/// The refusal of a crease on the target face `f` whose rail leaves a face it rolls on (one
/// of `rolled_supports`) across a tangent edge, with that face; `None` when no such edge is
/// crossed. A face past a cliff meets the face the rail leaves at a sharp edge; one that
/// runs on from it tangentially (a round already on the face) is no cliff: the rail would
/// roll over onto it, and the ball does not fit between.
///
/// The edges the crease crosses (`seam_events`, each with the parameter it crosses at,
/// each edge of `f` at a vertex it crosses through included) are judged where it crosses them,
/// against the round's section budget `tangent_budget` (a spline seam's tangency varies
/// along it). The face's other edges are judged as ever: at a fixed point of the edge,
/// against the solvers' tangency tolerance `face_tangency`.
pub fn crease_across_tangent_edge(
    k: &Kernel,
    target: &mut Brep,
    f: FaceId,
    seam_events: &[(EdgeId, f64)],
    rolled_supports: &BTreeSet<FaceId>,
    tangent_budget: f64,
    face_tangency: f64,
) -> Result<Option<(FaceId, Refusal)>> {
    let mut judged: Vec<(EdgeId, f64, f64)> = seam_events
        .iter()
        .map(|&(e, parameter)| (e, parameter, tangent_budget))
        .collect();
    for e in face::p4::edges(target, f, None, false, None)? {
        if !seam_events.iter().any(|&(crossed, _)| crossed == e) {
            let parameter = edge::interval(target, e)?.evaluate(0.34);
            judged.push((e, parameter, face_tangency));
        }
    }
    for (e, parameter, budget) in judged {
        for g in edge::faces(target, e, None)? {
            if g != f
                && rolled_supports.contains(&g)
                && is_tangent_edge(k, target, e, parameter, budget)?
            {
                return Ok(Some((
                    g,
                    refusal(
                        FilletErrorType::NoRoom,
                        Some(NoRoomReason::CreaseAcrossTangentEdge),
                        "Fillet Error: a rail leaves the face it rolls on across a tangent edge, onto a face it would cut (the blend is larger than the face allows)",
                    ),
                )));
            }
        }
    }
    Ok(None)
}

/// A refusal with its fillet error and typed reason.
pub const fn refusal(
    code: FilletErrorType,
    reason: Option<NoRoomReason>,
    comment: &'static str,
) -> Refusal {
    Refusal {
        code,
        reason,
        comment,
    }
}

/// Operands of a rail curve intersected with a planar end face in [`narrow_end_cap_section`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CapSectionOperand {
    Curve(crate::geom::extent1d::Extent1d),
    Plane(crate::geom::extent2d::Extent2d),
}

impl SolutionObject for CapSectionOperand {
    fn kind(&self) -> ObjectKind {
        match self {
            Self::Curve(_) => ObjectKind::Curve,
            Self::Plane(_) => ObjectKind::Surface,
        }
    }

    fn natural_interval(&self) -> Option<crate::geom::extent1d::Extent1d> {
        match self {
            Self::Curve(ivl) => Some(*ivl),
            Self::Plane(_) => None,
        }
    }

    fn natural_uv_domain(&self) -> Option<crate::geom::extent2d::Extent2d> {
        match self {
            Self::Plane(domain) => Some(*domain),
            Self::Curve(_) => None,
        }
    }
}

/// Unit tangent of `e` leaving vertex `v`, or `None` if the curve is missing or degenerate.
fn edge_unit_dir_leaving(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    v: crate::topology::VertexId,
) -> Result<Option<Vec3>> {
    let Some(curve) = edge::curve(b, e)? else {
        return Ok(None);
    };
    let (sv, ev) = edge::start_end_vertices(b, e)?;
    let ivl = edge::interval(b, e)?;
    let (t, sign) = if sv == Some(v) {
        (ivl.min(), 1.0)
    } else if ev == Some(v) {
        (ivl.max(), -1.0)
    } else {
        return Ok(None);
    };
    let derivs = curve.evaluate(k, t, 1, true, true)?;
    let Some(&d) = derivs.get(1) else {
        return Ok(None);
    };
    let d = d * sign;
    let len = d.length();
    if !(len.is_finite() && len > crate::math::EFF_ZERO) {
        return Ok(None);
    }
    Ok(Some(d * (1.0 / len)))
}

/// Crossing of `curve` with the plane `(plane_origin, plane_unit_normal)` nearest `anchor`,
/// or `None` if they do not meet.
#[allow(clippy::too_many_arguments)]
fn curve_plane_crossing(
    k: &Kernel,
    curve: &Curve,
    plane: &Surface,
    plane_domain: &crate::geom::extent2d::Extent2d,
    plane_origin: Point3,
    plane_unit_normal: Vec3,
    anchor: Point3,
    tol: f64,
) -> Result<Option<Point3>> {
    let ivl = curve.natural_interval();
    let solutions = plane.global_curve_intersect(
        k,
        [
            CapSectionOperand::Curve(ivl),
            CapSectionOperand::Plane(*plane_domain),
        ],
        plane_domain,
        curve,
        &ivl,
        tol,
    )?;
    let mut best: Option<(f64, Point3)> = None;
    let consider = |best: &mut Option<(f64, Point3)>, p: Point3| {
        let d = p.distance(anchor);
        if d.is_finite() && best.is_none_or(|(b, _)| d < b) {
            *best = Some((d, p));
        }
    };
    for sol in solutions.as_slice() {
        let mut ts = vec![sol.start.param(0)?];
        if sol.solution_type == SolutionType::RangeOfValues {
            ts.push(sol.end.param(0)?);
        }
        for t in ts {
            consider(&mut best, curve.evaluate_point(k, t)?);
        }
    }
    // `global_curve_intersect` can drop a crossing that falls right on (or within floating-point
    // roundoff of) a trimmed rail edge's endpoint—for example at the split vertex where the
    // original rail meets its cliff-overflow extension on `end_plane`. Check the endpoints
    // directly against the plane, and bisect any straddling sign change if no crossing was found.
    let p0 = curve.evaluate_point(k, ivl.min())?;
    let p1 = curve.evaluate_point(k, ivl.max())?;
    let d0 = (p0 - plane_origin).dot(plane_unit_normal);
    let d1 = (p1 - plane_origin).dot(plane_unit_normal);
    for (p, sd) in [(p0, d0), (p1, d1)] {
        if sd.is_finite() && sd.abs() <= tol {
            consider(&mut best, p);
        }
    }
    if best.is_none()
        && d0.is_finite()
        && d1.is_finite()
        && ((d0 < 0.0 && d1 > 0.0) || (d0 > 0.0 && d1 < 0.0))
    {
        let (mut lo, mut hi) = (ivl.min(), ivl.max());
        let mut f_lo = d0;
        for _ in 0..64 {
            let mid = 0.5 * (lo + hi);
            if mid == lo || mid == hi {
                break;
            }
            let pm = curve.evaluate_point(k, mid)?;
            let fm = (pm - plane_origin).dot(plane_unit_normal);
            if !fm.is_finite() {
                break;
            }
            if fm == 0.0 {
                lo = mid;
                hi = mid;
                break;
            }
            if (f_lo < 0.0) == (fm < 0.0) {
                lo = mid;
                f_lo = fm;
            } else {
                hi = mid;
            }
        }
        let pm = curve.evaluate_point(k, 0.5 * (lo + hi))?;
        let fm = (pm - plane_origin).dot(plane_unit_normal);
        if fm.is_finite() && fm.abs() <= tol {
            consider(&mut best, pm);
        }
    }
    Ok(best.map(|(_, p)| p))
}

/// Along-`away` extent from `p_v` of the uncut sheet rails on `support_face`, together with
/// their crossing with `end_plane` nearest `p_v`.
#[allow(clippy::too_many_arguments)]
fn sheet_rail_reach_on_face(
    k: &Kernel,
    sheet: &Brep,
    sheet_faces: &[FaceId],
    target: &Brep,
    support_face: FaceId,
    end_plane: &Surface,
    end_domain: &crate::geom::extent2d::Extent2d,
    end_origin: Point3,
    end_unit_normal: Vec3,
    p_v: Point3,
    away: Vec3,
    tol: f64,
) -> Result<Option<(f64, f64, Option<Point3>)>> {
    let on_tol = 10.0 * tol;
    let mut seen: BTreeSet<EdgeId> = BTreeSet::new();
    let mut min_along = f64::INFINITY;
    let mut max_along = f64::NEG_INFINITY;
    let mut best_crossing: Option<(f64, Point3)> = None;
    for &sf in sheet_faces {
        for e in face::p4::edges(sheet, sf, None, false, None)? {
            if !seen.insert(e) || !edge::is_lamina(sheet, e)? {
                continue;
            }
            if !edge_on_surface(k, sheet, e, target, support_face, on_tol)? {
                continue;
            }
            let (Some(sv), Some(ev)) = edge::start_end_vertices(sheet, e)? else {
                continue;
            };
            for pt in [vertex::point(sheet, sv)?, vertex::point(sheet, ev)?] {
                let along = (pt - p_v).dot(away);
                if along.is_finite() {
                    min_along = smos_min(min_along, along);
                    max_along = smos_max(max_along, along);
                }
            }
            let curve = edge_curve(k, sheet, e)?;
            if let Some(hit) = curve_plane_crossing(
                k,
                &curve,
                end_plane,
                end_domain,
                end_origin,
                end_unit_normal,
                p_v,
                tol,
            )? {
                let d = hit.distance(p_v);
                if d.is_finite() && best_crossing.is_none_or(|(b, _)| d < b) {
                    best_crossing = Some((d, hit));
                }
            }
        }
    }
    if !(min_along.is_finite() && max_along.is_finite()) {
        return Ok(None);
    }
    Ok(Some((min_along, max_along, best_crossing.map(|(_, p)| p))))
}

/// Whether edge `e` (between faces `f_a` and `f_b`) is straight: always true when both faces
/// are non-parallel planes, or when its curve (or its B-spline base) is straight within `tol`.
fn edge_is_straight(
    k: &Kernel,
    target: &Brep,
    e: EdgeId,
    f_a: FaceId,
    f_b: FaceId,
    tol: f64,
    ang_tol: f64,
) -> Result<bool> {
    if let (Some(sa), Some(sb)) = (
        face::p2::surface(target, f_a)?,
        face::p2::surface(target, f_b)?,
    ) {
        if let (Some((_, na)), Some((_, nb))) = (plane_of(k, sa)?, plane_of(k, sb)?) {
            if na.cross(nb).length() > ang_tol {
                return Ok(true);
            }
        }
    }
    let Some(curve) = edge::curve(target, e)? else {
        return Ok(false);
    };
    if is_straight(curve, tol)? {
        return Ok(true);
    }
    if let Some(bs) = curve.b_spline_base() {
        let (points, _) = bs.control_polygon()?;
        if let (Some(&first), Some(&last)) = (points.first(), points.last()) {
            if let Ok(u) = (last - first).unitize() {
                return Ok(points.iter().all(|&p| {
                    let d = p - first;
                    (d - u * d.dot(u)).length() <= tol
                }));
            }
        }
    }
    Ok(false)
}

/// For a convex blend's open end on a planar `end_face` that slopes past the blended edge's
/// end vertex `v` (`(p_far - p_v) · away > tol`) and ends at a straight concave boundary edge
/// lying in the cross-section plane square to the blended edge through `p_far`: returns that
/// cross-section plane ([`SectionEnd`]) when the blend runs past `p_far` along `away` and the
/// face beyond the concave edge extends onto the `away` side of the plane.
///
/// Cutting and capping the blend sheet on that cross-section plane stops the blend at the
/// narrow end face's far edge instead of extending `end_face`'s oblique plane past it into
/// the material beyond the concave edge.
#[allow(clippy::too_many_arguments)]
pub fn narrow_end_cap_section(
    k: &Kernel,
    target: &mut Brep,
    fil_edge: EdgeId,
    v: crate::topology::VertexId,
    end_face: FaceId,
    sheet: &Brep,
    sheet_faces: &[FaceId],
    tol: f64,
    ang_tol: f64,
    tangency_tol: f64,
) -> Result<Option<SectionEnd>> {
    if !(tol.is_finite() && tol > 0.0 && ang_tol.is_finite() && ang_tol > 0.0) {
        return Ok(None);
    }
    if is_concave_edge(k, target, fil_edge)? {
        return Ok(None);
    }
    let fil_faces = edge::faces(target, fil_edge, None)?;
    let &[f0, f1] = fil_faces.as_slice() else {
        return Ok(None);
    };
    if f0 == f1 || f0 == end_face || f1 == end_face {
        return Ok(None);
    }
    for &f in &[f0, f1] {
        let Some(s) = face::p2::surface(target, f)? else {
            return Ok(None);
        };
        if plane_of(k, s)?.is_none() {
            return Ok(None);
        }
    }
    if !edge_is_straight(k, target, fil_edge, f0, f1, tol, ang_tol)? {
        return Ok(None);
    }
    let Some(onto) = edge_unit_dir_leaving(k, target, fil_edge, v)? else {
        return Ok(None);
    };
    let away = onto * -1.0;

    let Some(end_surf) = face::p2::surface(target, end_face)? else {
        return Ok(None);
    };
    let Some((end_origin, end_normal)) = plane_of(k, end_surf)? else {
        return Ok(None);
    };
    let Ok(end_unit_normal) = end_normal.unitize() else {
        return Ok(None);
    };
    let end_plane = Surface::from(Plane::from_normal(end_origin, end_unit_normal));
    let end_domain = end_plane.natural_uv_domain_with_nurb(k)?;

    // Both side edges of `end_face` at `v` must be sharp convex edges (same convexity as
    // `fil_edge`, one per support face).
    let vertex_edges = vertex::edges(target, v, None)?;
    let mut sides: [Option<EdgeId>; 2] = [None, None];
    for &e in &vertex_edges {
        if e == fil_edge {
            continue;
        }
        let faces = edge::faces(target, e, None)?;
        if faces.len() != 2 || !faces.contains(&end_face) {
            continue;
        }
        for (slot, &sf) in sides.iter_mut().zip(&[f0, f1]) {
            if faces.contains(&sf) {
                if slot.is_some() {
                    return Ok(None);
                }
                *slot = Some(e);
            }
        }
    }
    let [Some(side0), Some(side1)] = sides else {
        return Ok(None);
    };
    for &se in &[side0, side1] {
        if is_concave_edge(k, target, se)?
            || test_manifold_tangent_rollover(k, target, se, tangency_tol)?.0
        {
            return Ok(None);
        }
    }

    let p_v = vertex::point(target, v)?;
    let side_pairs = [(f0, side0, f1), (f1, side1, f0)];
    let mut found: Option<SectionEnd> = None;

    for &(f_side, side_e, f_other) in &side_pairs {
        let (sv, ev) = edge::start_end_vertices(target, side_e)?;
        let Some(v_far) = (if sv == Some(v) {
            ev
        } else if ev == Some(v) {
            sv
        } else {
            None
        }) else {
            continue;
        };
        let p_far = vertex::point(target, v_far)?;
        let advance = (p_far - p_v).dot(away);
        if !(advance.is_finite() && advance > tol) {
            continue;
        }

        // Look for a sharp straight concave edge of `end_face` at `v_far` lying in the
        // cross-section plane `(p - p_far) · away = 0`, whose face beyond `end_face` extends
        // onto the `away` side of that plane.
        let mut concave_in_plane = false;
        for e_conc in vertex::edges(target, v_far, None)? {
            if e_conc == side_e {
                continue;
            }
            let faces = edge::faces(target, e_conc, None)?;
            if faces.len() != 2 || !faces.contains(&end_face) {
                continue;
            }
            let Some(&beyond_face) = faces.iter().find(|&&f| f != end_face) else {
                continue;
            };
            if beyond_face == f0 || beyond_face == f1 {
                continue;
            }
            if !is_concave_edge(k, target, e_conc)?
                || test_manifold_tangent_rollover(k, target, e_conc, tangency_tol)?.0
            {
                continue;
            }
            if !edge_is_straight(k, target, e_conc, end_face, beyond_face, tol, ang_tol)? {
                continue;
            }
            let Some(conc_dir) = edge_unit_dir_leaving(k, target, e_conc, v_far)? else {
                continue;
            };
            if conc_dir.dot(away).abs() > ang_tol {
                continue;
            }
            // Confirm `beyond_face` runs onto the `away` side of the section plane along
            // `f_side`, so capping at `p_far` leaves `beyond_face` intact.
            let mut extends_away = false;
            for e_beyond in vertex::edges(target, v_far, None)? {
                if e_beyond == side_e || e_beyond == e_conc {
                    continue;
                }
                let bf = edge::faces(target, e_beyond, None)?;
                if bf.contains(&beyond_face) && bf.contains(&f_side) {
                    if let Some(dir) = edge_unit_dir_leaving(k, target, e_beyond, v_far)? {
                        if dir.dot(away) > ang_tol {
                            extends_away = true;
                            break;
                        }
                    }
                }
            }
            if extends_away {
                concave_in_plane = true;
                break;
            }
        }
        if !concave_in_plane {
            continue;
        }

        // Verify the uncut sheet spans across `advance` on `f_side`, the rail on `f_side`
        // crosses `end_face`'s plane strictly past `p_far`, and the other rail stays on the
        // keep side of the cap plane where it meets `end_face`.
        let Some((min_side, max_side, Some(hit_side))) = sheet_rail_reach_on_face(
            k,
            sheet,
            sheet_faces,
            target,
            f_side,
            &end_plane,
            &end_domain,
            end_origin,
            end_unit_normal,
            p_v,
            away,
            tol,
        )?
        else {
            continue;
        };
        if !(min_side < advance - tol
            && max_side > advance + tol
            && (hit_side - p_far).dot(away) > tol)
        {
            continue;
        }
        let other_reach = sheet_rail_reach_on_face(
            k,
            sheet,
            sheet_faces,
            target,
            f_other,
            &end_plane,
            &end_domain,
            end_origin,
            end_unit_normal,
            p_v,
            away,
            tol,
        )?;
        let Some((_, max_other, hit_other)) = other_reach else {
            continue;
        };
        if let Some(hit_other) = hit_other {
            if (hit_other - p_far).dot(away) > tol {
                continue;
            }
        } else if max_other > advance + tol {
            continue;
        }

        if found.is_some() {
            return Ok(None);
        }
        // If `f_other`'s rail was already trimmed before the cap plane (e.g. at `p_v`), the
        // cut across `sheet` at `advance` runs directly from the concave edge to `f_side`'s
        // rail, so `p_far` closes the exact solid triangle; otherwise the full section spans
        // between both rails and `p_v + away * advance` closes the full section triangle.
        let cap_at = if max_other <= advance + tol {
            p_far
        } else {
            p_v + away * advance
        };
        found = Some(SectionEnd {
            vertex: v_far,
            at: cap_at,
            normal: away,
        });
    }

    Ok(found)
}

/// Whether the blend's `faces` of `sheet`, cut at `cap`, end there at one section edge that takes
/// a flat face, tried on a copy of `sheet`. An end that does not, or a check that fails, keeps the
/// end face's own plane; only a cancel is an error.
#[allow(clippy::too_many_arguments)]
pub fn cap_section_closes(
    k: &mut Kernel,
    sheet: &Brep,
    faces: &[(FilletGeomId, Option<FaceId>)],
    cap: &SectionEnd,
    several: bool,
    edge_mid: Point3,
    tol: f64,
    fit_tol: f64,
    on_tol: f64,
) -> Result<bool> {
    let mut attempt = || -> Result<bool> {
        let mut trial = sheet.clone_for_trial_keeping_definitions()?;
        let mut faces: Vec<Option<FaceId>> = faces.iter().map(|&(_, f)| f).collect();
        cut_fillet_at_open_end(
            k,
            &mut trial,
            &mut faces,
            &Surface::from(Plane::from_normal(cap.at, cap.normal)),
            false,
            several,
            cap.at,
            edge_mid,
            tol,
            fit_tol,
            &mut None,
        )?;
        let faces: Vec<FaceId> = faces.into_iter().flatten().collect();
        let Some(section) = section_edge(k, &trial, cap, &faces, on_tol)? else {
            return Ok(false);
        };
        section_end_face(k, &mut trial, cap, section, on_tol)?;
        Ok(true)
    };
    match attempt() {
        Err(e) if !e.is_cancelled() => Ok(false),
        tried => tried,
    }
}

/// Curved faces of `target` that bound a convex planar chamfer sheet face `s` as solid
/// obstacles: where a lamina edge of `s` lies on a rolled support face `f_sup`, runs off `f_sup`
/// into the material across a concave edge `rim` into a curved face `wall`, and enters `wall`'s
/// inward (solid) side (`v_out · n_wall < -1e-6`). Continuing `wall`'s surface into the body
/// trims the chamfer at its exact crease with `wall` and extends `wall` onto that crease,
/// instead of tunnelling past `rim` into `wall`.
#[allow(clippy::too_many_arguments)]
pub fn curved_obstacle_walls_for_sheet_face(
    k: &Kernel,
    sheet: &Brep,
    s: FaceId,
    sheet_edges: &[EdgeId],
    target: &mut Brep,
    supports: &BTreeSet<FaceId>,
    rolled_on: &BTreeSet<FaceId>,
    blended_edges: &[EdgeId],
    tol: f64,
    on_tol: f64,
) -> Result<BTreeSet<FaceId>> {
    let mut walls = BTreeSet::new();
    let Some(s_surf) = face::p2::surface(sheet, s)? else {
        return Ok(walls);
    };
    if plane_of(k, s_surf)?.is_none() {
        return Ok(walls);
    }
    let rolled_supports: Vec<FaceId> = supports.intersection(rolled_on).copied().collect();
    if rolled_supports.is_empty() {
        return Ok(walls);
    }
    for &e in sheet_edges {
        if !edge::is_lamina(sheet, e)? {
            continue;
        }
        let curve = edge_curve(k, sheet, e)?;
        let all = curve.natural_interval();
        for &f_sup in &rolled_supports {
            if !edge_on_surface(k, sheet, e, target, f_sup, on_tol)? {
                continue;
            }
            let classes =
                face::p2::classify_free_curve_on_face(k, target, f_sup, &curve, all, tol, true)?;
            let on_mid = classes
                .iter()
                .find(|c| c.mid == PointClassType::Face && c.interval.length() > tol)
                .map(|c| curve.evaluate_point(k, c.interval.evaluate(0.5)))
                .transpose()?;
            let Some(on_mid) = on_mid else {
                continue;
            };
            for class in classes {
                if class.mid != PointClassType::Unknown {
                    continue;
                }
                let run = class.interval;
                let a = curve.evaluate_point(k, run.min())?;
                let bb = curve.evaluate_point(k, run.max())?;
                if a.distance(bb) <= tol {
                    continue;
                }
                let mid = curve.evaluate_point(k, run.evaluate(0.5))?;
                if !in_material(k, target, mid)?.0 {
                    continue;
                }
                for (p_cross, (pc, cross)) in [(a, class.start), (bb, class.end)] {
                    let (PointClassType::Edge, Some(rim)) = (pc, cross) else {
                        continue;
                    };
                    if blended_edges.contains(&rim) || !is_concave_edge(k, target, rim)? {
                        continue;
                    }
                    let faces = edge::faces(target, rim, None)?;
                    let wall = match faces.as_slice() {
                        [fa, fb] if *fa == f_sup => *fb,
                        [fa, fb] if *fb == f_sup => *fa,
                        _ => continue,
                    };
                    if supports.contains(&wall) {
                        continue;
                    }
                    let Some(wall_surf) = face::p2::surface(target, wall)? else {
                        continue;
                    };
                    if plane_of(k, wall_surf)?.is_some() {
                        continue;
                    }
                    let Ok(v_out) = (mid - p_cross).unitize() else {
                        continue;
                    };
                    let Some(n_wall) = crate::blend::carried_face::face_normal_at(
                        k, target, wall, p_cross, on_tol,
                    )?
                    else {
                        continue;
                    };
                    // Require the rail to cross from the wall's outward side (where the kept
                    // on-face stretch lies) into the wall's inward/solid side. This excludes
                    // concave bores whose outward normals face inward toward the axis.
                    if v_out.dot(n_wall) < -1e-6
                        && outward_face_side(k, target, wall, on_mid, tol)?
                            == Some(crate::query::continuity::FaceSide::Front)
                    {
                        walls.insert(wall);
                    }
                }
            }
        }
    }
    Ok(walls)
}

/// #32233: the closed-form creases of sheet face `s` with target face `f`, and the bore `f`
/// is, where `s` is a round's cylinder and `f` a hole square to it that reaches only just past
/// its rail ([`shallow_bore_creases`]); `None` for any other pair.
#[allow(clippy::too_many_arguments)]
pub fn creases_with_shallow_bore(
    k: &Kernel,
    sheet: &Brep,
    s: FaceId,
    sheet_edges: &[EdgeId],
    target: &Brep,
    f: FaceId,
    tol: f64,
    fit: f64,
) -> Result<Option<(Vec<Curve>, ContinuedWall)>> {
    let Some(wall) = ContinuedWall::of(k, target, f)? else {
        return Ok(None);
    };
    let ContinuedWall::Cone {
        tan_angle: 0.0,
        material_inside: false,
        ..
    } = wall
    else {
        return Ok(None);
    };
    let (Some(round), Some(bore)) = (face::p2::surface(sheet, s)?, face::p2::surface(target, f)?)
    else {
        return Ok(None);
    };
    // the round's own cylinder, proved on its net to rounding
    let round = match analytic_of(k, round, 0.0)? {
        Some(found) if found.exact => found.implicit,
        _ => return Ok(None),
    };
    let mut edge_points = Vec::new();
    for &e in sheet_edges {
        edge_points.push(edge_midpoint(k, sheet, e)?);
    }
    let seam = bore.evaluate_point(k, face::p2::uv_domain(target, f)?.evaluate(0.0, 0.5))?;
    let creases = shallow_bore_creases(&round, &edge_points, &wall, seam, tol, fit)?;
    Ok(creases.map(|curves| (curves, wall)))
}

/// #32233: whether sheet piece `p` lies inside one of the holes `bores`: each of its edges
/// inside the hole's cylinder or on it, within `tol`, and one of them inside by more.
pub fn piece_in_a_bore(
    k: &Kernel,
    sheet: &Brep,
    p: FaceId,
    bores: &[ContinuedWall],
    tol: f64,
) -> Result<bool> {
    if bores.is_empty() {
        return Ok(false);
    }
    let mut points = Vec::new();
    for e in face::p4::edges(sheet, p, None, false, None)? {
        points.push(edge_midpoint(k, sheet, e)?);
    }
    Ok(bores.iter().any(|bore| {
        let inside = |q: &Point3| bore.signed_outward_distance(*q);
        points.iter().all(|q| inside(q) >= -tol) && points.iter().any(|q| inside(q) > tol)
    }))
}

/// The middle of edge `e`'s curve over its interval.
fn edge_midpoint(k: &Kernel, b: &Brep, e: EdgeId) -> Result<Point3> {
    let curve = edge_curve(k, b, e)?;
    curve.evaluate_point(k, curve.natural_interval().evaluate(0.5))
}

/// Side of `point` relative to `wall`'s outward faceuse (`Front` = air/outward, `Back` =
/// solid/inward), delegating the surface drop and normal query to
/// [`crate::query::continuity::point_side`] and accounting for faces whose outer faceuse is
/// opposite to their upward faceuse.
pub fn outward_face_side(
    k: &Kernel,
    b: &Brep,
    wall: FaceId,
    point: Point3,
    tol: f64,
) -> Result<Option<crate::query::continuity::FaceSide>> {
    use crate::query::continuity::FaceSide;

    let Some(outer) = face::p2::outer_faceuse(b, wall)? else {
        return Ok(None);
    };
    let Some(upward) = face::p2::upward_faceuse(b, wall)? else {
        return Ok(None);
    };
    let side = crate::query::continuity::point_side(k, b, wall, point, tol)?;
    let flipped = b.faceuse(outer)?.orientation != b.faceuse(upward)?.orientation;
    Ok(if flipped {
        side.map(|s| match s {
            FaceSide::Front => FaceSide::Back,
            FaceSide::Back => FaceSide::Front,
            FaceSide::On => FaceSide::On,
        })
    } else {
        side
    })
}

/// Nearest blended edge to an unstitched lamina edge after a failed crease-trim stitch,
/// preferring lamina edges on `copies` (the merged sheet and extension faces). Returns the
/// target edge id and its curve midpoint so the caller can report which edge failed to sew.
pub fn failing_blended_edge(
    k: &Kernel,
    b: &Brep,
    copies: &[FaceId],
    blended_edges: &[EdgeId],
    blended_curves: &[Curve],
) -> Result<Option<(EdgeId, Point3)>> {
    let mut probe: Option<Point3> = None;
    'copies: for &f in copies {
        if b.face(f).is_err() {
            continue;
        }
        for e in face::p4::edges(b, f, None, false, None)? {
            if !edge::is_lamina(b, e)? {
                continue;
            }
            if let Some(curve) = edge::curve(b, e)? {
                probe = Some(curve.evaluate_point(k, edge::interval(b, e)?.evaluate(0.5))?);
                break 'copies;
            }
        }
    }
    if probe.is_none() {
        for e in crate::topology::brep::p1::edges(b, None)? {
            if !edge::is_lamina(b, e)? {
                continue;
            }
            if let Some(curve) = edge::curve(b, e)? {
                probe = Some(curve.evaluate_point(k, edge::interval(b, e)?.evaluate(0.5))?);
                break;
            }
        }
    }
    let Some(p) = probe else {
        return Ok(None);
    };
    let mut best: Option<(f64, EdgeId, Point3)> = None;
    for (&edge_id, curve) in blended_edges.iter().zip(blended_curves) {
        let ivl = curve.natural_interval();
        if let Some((_, dist)) = drop_on(k, curve, &ivl, p)? {
            if best.is_none_or(|(d, _, _)| dist < d) {
                let mid = curve.evaluate_point(k, ivl.evaluate(0.5))?;
                best = Some((dist, edge_id, mid));
            }
        }
    }
    Ok(best.map(|(_, edge_id, mid)| (edge_id, mid)))
}
