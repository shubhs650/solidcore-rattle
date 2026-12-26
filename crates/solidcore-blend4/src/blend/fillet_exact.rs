// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Which constant rounds are exact (opt-in, not upstream): a blend's faces as the natural
//! quadrics they lie on, the one classification of the curve the rolling ball's centre runs
//! on (the spine) from their kinds and placement, and the dispatch of a classified round to
//! its exact builder.
//!
//! Not in the pinned upstream: the SolidCraft fork's `source/SMLib/src/SmFilletExact.cpp`
//! and `source/SMLib/inc/SmFilletExact.h` (tangency-labs/smlib@b5f2867, in its final form at
//! tangency-labs/smlib@7ac037e), behind
//! [`UpstreamFixes::fillet_exact_round_classes`](crate::kernel::UpstreamFixes::fillet_exact_round_classes)
//! (WR-669).
//!
//! | Rust                               | Fork                                       |
//! |------------------------------------|--------------------------------------------|
//! | [`QuadricKind`]                    | `SmBlendQuadric::Kind`                     |
//! | [`BlendQuadric`]                   | `SmBlendQuadric`                           |
//! | [`BlendQuadric::from_surface`]     | `SmBlendQuadric::FromSurface`              |
//! | `quadric_of_surface` (private)     | `sm_QuadricOfSurface`                      |
//! | [`BlendQuadric::offset`]           | `SmBlendQuadric::Offset`                   |
//! | [`BlendQuadric::normal`]           | `SmBlendQuadric::Normal`                   |
//! | [`BlendQuadric::distance`]         | `SmBlendQuadric::Distance`                 |
//! | [`BlendQuadric::implicit`]         | `SmBlendQuadric::Implicit`                 |
//! | [`BlendQuadric::is_revolved`]      | `SmBlendQuadric::IsRevolved`               |
//! | [`BlendSpine`]                     | `SmBlendSpine`                             |
//! | [`ExactBlend`]                     | `SmExactBlend`                             |
//! | [`classify_blend_spine`]           | `sm_ClassifyBlendSpine`                    |
//! | `line_spine` (private), [`BlendQuadric::foot`] | none (#2405): the line spine's line and the faces' feet of it |
//! | [`classify_exact_blend`]           | `SmFilletSolver::ClassifyExactBlend`       |
//! | [`calc_exact_fillet_geom`]         | `SmFilletSolver::CalcExactFilletGeom`      |
//! | [`ball_zone_open_at_an_end`], [`CollapsedOffset`] | not the fork's (#2401): a collapsed offset's zone open at an end |
//! | `bending_toward_ball`, `focal_offset`, `edge_match`, `EdgeMatch` (private) | none (solidcore #2652) |
//! | `across`, `lines_meet`, `coaxial`, `inscribed_radius`, `pair_plane`, `points_with_contact`, `directions_with_dots`, `touching_point` (private) | `sm_Across`, `sm_LinesMeet`, `sm_Coaxial`, `sm_InscribedRadius`, `sm_PairPlane`, `sm_PointsWithContact`, `sm_DirectionsWithDots`, `sm_TouchingPoint` |
//! | [`classify_ball_on_collapsed_offset`], `curve_crosses_quadric` (private) | none (solidcore #2403) |
//! | `curves_cross` (private) | none (solidcore #3650): two collapsed offsets crossing |
//! | `ball_on_face_along_arc` (private) | none (solidcore #2652) |
//! | [`ball_past_an_end`], [`PastAnEnd`], `ball_on_line`, `past_end` (private) | not the fork's (#14846): a round with no section between its edge's ends, certified over the face it rolls on |
//!
//! Failures (#15034): absent caller-supplied solver slots, topology and geometry report
//! [`BlendFailure::InputMissing`]; a support's quadric that misses its point or normal
//! reports [`BlendFailure::QuadricReadbackMismatch`] with the measurements. The exact
//! build succeeding without storing its fillet surface is a [`BlendFailure::Defect`],
//! because that build just stored one. Three repeated support lookups are deleted: the
//! classification and ball-zone loops keep their slot across its offset's extension,
//! and the ball-zone end loop uses the base surface saved with its focal offset.
//!
//! Deviations:
//! - **A round of the ball's radius as a face (solidcore #2403, not in the fork).** A
//!   torus is read too ([`QuadricKind::Torus`]), so that one moved in by its tube
//!   radius is its tube-centre circle
//!   ([`QuadricKind::Circle`]), as a cylinder so moved is its axis. An offset collapsed
//!   onto such a curve that the other offset crosses is a point spine
//!   ([`classify_ball_on_collapsed_offset`]): the round along an earlier round's end curve,
//!   where that round has the ball's radius, is a piece of the ball.
//! - **Coaxial torus supports (#19182).** A torus shares the circular-spine
//!   construction of the other surfaces of revolution: intersect its circular meridian
//!   with the other offset's meridian, then revolve the ball's exact section. Noncoaxial
//!   tori stay traced; a torus collapsed onto its centre circle keeps its point-spine rule.
//! - **An offset collapsed by its geometry (solidcore #2652, not in the fork).** With
//!   a constant ball, a round on a face of no natural quadric (a
//!   B-spline, as a round of the ball's radius built by a trace) and a surface quadric is
//!   the ball's piece ([`BlendSpine::Point`]) where the geometry says the face is as wide as
//!   the ball: the ball's centre is the same at every point of the round and the ball lies
//!   on the face along its contact arc, within the solver's tolerance
//!   (`ball_on_face_along_arc`, decided where it is built); otherwise it is traced. Where
//!   the edge's points find the zone open, the face is read again where the ball touches it
//!   (solidcraft #23594): its radius at the edge itself is not where the ball rolls, and the
//!   round takes that strip away.
//! - **Out-params.** `FromSurface`, `ClassifyExactBlend` and `CalcExactFilletGeom` return
//!   their results (`rQuadric`, `rBlend`, `rbBuilt`); `Implicit` returns `(A, b, c)`.
//! - **Rational classes.** The conic, conic-pair and nodal-quartic classes are built
//!   exactly by [`spine_geom::calc_rational_spine_fillet_geom`] (tangency-labs/smlib@0061c41,
//!   1b5f1e7, dda3b5d); a nodal-quartic round whose trace ends at the node stays traced,
//!   as the fork's.
//! - **A chamfer round a circle** (a linear section, class circle) is traced unless
//!   `fillet_chamfer_cone_on_arc` (WR-421) is on as well: the fork revolves it
//!   unconditionally; here that revolution stays behind its own flag.
//! - **A point spine with a noncircular section (#2905).** The spherical builders
//!   require a circular section; other sections stay with their own traced generator.
//! - **Recognisers' statuses.** `SmSphere::IsNurbSurfaceSphere` returning `TRUE` without a
//!   sphere (its `SER`s) is "no sphere", as the fork's `&& pNurbSphere != NULL` reads it:
//!   [`Sphere::is_nurb_surface_sphere`]'s non-`Unported` errors.
//! - **The line spine's line (not the fork, #2405).** [`classify_blend_spine`] also gives a
//!   line spine its line, `O1 ∩ O2` in closed form (`line_spine`): two planes meet along
//!   `n1 x n2`, a plane parallel to a cylinder's axis and two cylinders with parallel axes
//!   along the axis through their sections' crossing nearest the classified centre. The
//!   line class's cylinder is built on it, its rails on the faces' feet of it
//!   ([`BlendQuadric::foot`]), where the fork takes the solved stations' centres and feet
//!   (2e-12 off the spine on the fork's oblique Ball).
//! - No recursion: `FromSurface` of an offset surface reads its base once, and a base that
//!   is itself an offset surface is read once more and no further (the solver's offset
//!   surfaces are at most two levels deep, as `CalcFilletGeom`'s cast of the base assumes);
//!   a deeper one is a surface of no kind.
pub(crate) use ::solidcore_blend1::blend::fillet_exact::*;
pub(crate) use ::solidcore_blend2::blend::fillet_exact::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_exact::class::{
    across, circle_offset_meridian, classify_faces, coaxial, curve_crosses_quadric, curves_cross,
    inscribed_radius, lines_meet, meet, meridians_cross, pair_plane_form, point_and_normal, OP,
};
pub(crate) use crate::blend::fillet_exact::class::{
    arc_section_implicit, chord_implicit, circle_chord_feet, circle_chord_implicit, class_surface,
    classify_ball_on_collapsed_offset, classify_blend_spine, classify_supports, BlendQuadric,
    BlendSpine, ClassInputs, ExactBlend, QuadricKind,
};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletGeomId};
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverOps, FilletSurfaceGeneratorType};
use crate::error::blend::{BlendFailure, BlendInput};
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::knots::Side;
use crate::surface::procedural_blend::exact::{ExactClass, ExactRound};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::{Brep, EdgeId, FaceId};

pub(crate) use solidcore_kernel::blend::fillet_exact::class;
pub(crate) use solidcore_kernel::blend::fillet_exact::rational;
pub mod spine_geom;

/// `SmFilletSolver::ClassifyExactBlend(rTsectPnt, rBlend)`: the exact class of the
/// solver's constant round from its faces' kinds and placement at `tsect`. The faces are
/// the offset surfaces' bases; each face's offset there is the ball's radius along its
/// normal, either way. A section other than the circle (or the chamfer's line), a face of
/// no natural quadric, or no surface generator is [`BlendSpine::Traced`]; so is a rational
/// spine other than a line, circle or point for a solver whose offsets may vary along the
/// edge. Placements are decided within the target B-rep's tolerance.
///
/// # Errors
///
/// Those of `CanMakeAnalytic`, `SetupOffsetValues`, the evaluations and
/// [`BlendQuadric::from_surface`]; [`BlendFailure::InputMissing`] for a missing edge use,
/// edge or offset surface (status `SM_ERR_NULL_POINTER`, upstream: `NER`).
pub fn classify_exact_blend(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &Brep,
    tsect: &TsectPnt,
) -> Result<ExactBlend> {
    let blend = ExactBlend::default();
    if !ops.can_make_analytic()? {
        return Ok(blend);
    }
    let Some(fsg) = ops.solver().fsg.as_ref() else {
        return Ok(blend);
    };
    let section = fsg.fillet_surface_generator_type();
    if !matches!(
        section,
        FilletSurfaceGeneratorType::Circular
            | FilletSurfaceGeneratorType::Linear
            | FilletSurfaceGeneratorType::Conic
    ) {
        return Ok(blend);
    }

    // placements are decided within the body's tolerance (the filleted edge's B-rep)
    let eu0 = ops.solver().edgeuse(0)?.ok_or_else(|| {
        SolidError::blend(
            OP,
            BlendFailure::InputMissing(BlendInput::SolverEdgeuse { rail: 0 }),
        )
    })?;
    let e = eu::edge(b, eu0)?.ok_or_else(|| {
        SolidError::blend(
            OP,
            BlendFailure::InputMissing(BlendInput::EdgeuseEdge { edgeuse: eu0 }),
        )
    })?;
    let tol = b.tolerance();

    let mut radius = 0.0;
    ops.setup_offset_values(tsect, Some(&mut radius))?;
    // Not the fork (solidcore #2652): with a constant ball, a face of no natural quadric is
    // read on (`classify_faces`: the ball's piece where its centre stays put)
    let any_faces = !ops.offset_radii_can_change()?;
    let mut faces = [BlendQuadric::default(); 2];
    let mut uvs = [Point2::new(0.0, 0.0); 2];
    let mut offs = [0.0; 2];
    let mut centre = Point3::ZERO;
    for i in 0..2 {
        let uv = tsect.uv_pos(if i == 0 {
            SrfIndex::First
        } else {
            SrfIndex::Second
        });
        let slot = ops.solver_mut().surface_mut(i)?.ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::InputMissing(BlendInput::SupportSurface { rail: i }),
            )
        })?;
        let face = BlendQuadric::from_surface(k, slot.surface.base_surface(), uv, tol)?;
        if face.kind == QuadricKind::None && !any_faces {
            return Ok(blend);
        }
        let q = slot.surface.surface.evaluate_point_extending(k, uv)?;
        // A station past the face's edge is read where its offset was: on the extension
        // just made, which a base surface does not reach (its point there clamps to the
        // edge, and `q - p` is no offset). Not the fork (SolidCraft #19679): and at the
        // point the offset read, which past a periodic seam (a sphere's or cone's section
        // beside its seam) is `uv` wrapped across it; read at `uv` itself the base clamps
        // to the seam, and `q - p` was the offset only to 1.7e-8 (a 0.22 round 0.0036 of a
        // turn past it): the class built from it put its spine that far off the face's
        // offset, and the section's arc failed.
        let at = slot.surface.surface.evaluated_uv(k, uv)?;
        let base = slot.surface.base_surface();
        let (p, n) = slot
            .surface
            .surface
            .with_extended_base_surface(|ext| point_and_normal(k, ext.unwrap_or(base), at))?;
        if let (Some(f), Some(u), Some(o)) = (faces.get_mut(i), uvs.get_mut(i), offs.get_mut(i)) {
            *f = face;
            *u = uv;
            *o = (q - p).dot(n);
        }
        if i == 0 {
            centre = q;
        }
    }
    let radii_can_change = ops.offset_radii_can_change()?;
    let inputs = ClassInputs {
        uv: uvs,
        offsets: offs,
        centre,
        tol,
        ball_on_collapsed: !radii_can_change,
        radii_can_change,
    };
    let mut blend = classify_faces(faces, &inputs);
    if blend.spine == BlendSpine::ConicPair {
        use crate::topology::edge;
        if let Some(curve) = edge::curve(b, e)? {
            let mid = curve.evaluate_point(k, edge::interval(b, e)?.evaluate(0.5))?;
            pair_plane_of_edge(&mut blend, mid, tol);
        }
    }
    Ok(blend)
}

/// Not the fork's (#2401, #17379): for a constant ball of
/// `radius` (`None`: the solver's own) whose offset of one of its faces collapses (the face
/// a cylinder, sphere or torus as wide as the ball, the ball inside it: its offset is the axis,
/// the centre or the tube's circle, [`QuadricKind::Line`], [`QuadricKind::Point`] or
/// [`QuadricKind::Circle`]), the radius of that face
/// where the zone the ball sweeps is open at an end of the edge; `None` where no offset
/// collapses, the edge is closed, or each end closes it.
///
/// The ball's centre then lies on the collapsed offset and the other face's offset at once:
/// it does not move along the edge, and every section of the round is a section of that one
/// ball. The zone it sweeps ends at an end of the edge only where the plane through that end
/// square to the edge holds the centre: the next round's section there (the tray's seam, a
/// cornered block's rim) or its End's plane. Otherwise the zone has no section at that end
/// (the ball touches the other face at one point off it, as at the tangent ends of the
/// middle edge of an arc's tangent chain) and no round ends there. Judged where the
/// collapsed axis crosses that plane (or lies in it): the centre is there if that point lies
/// on the other face's offset, within the solver's tolerance.
///
/// Not the fork's (#18190): an end where the edge ends on a side face it crosses (not tangent
/// to it, [`side_faces_crossed`]) is where the round ends in that face. Where the other face's
/// offset is a plane, sphere, cylinder or cone, the ball touches that face at one point, the
/// foot of its fixed centre ([`fixed_centre`]), and every section of the round runs to it.
/// Where that side face holds the touch point, the round's end runs down to it on the other
/// face's edge with the side face: its rail on the other face is that one point on the face's
/// boundary, and it takes the whole of the face there, so the zone is open at that end. A
/// notch's floor rounded at the notch's radius, its edge ending on a curved side through the
/// notch's axis, is that (before, judged by the plane square to the edge, which holds the
/// axis, it was built and the intersection of the round with the side failed). Where the side
/// face misses the touch point the end is judged by the plane square to the edge, as before.
///
/// An end at a vertex of one of `joined` (the session's other blended edges) is where the
/// chain runs on into the next round: the Join places that
/// round's section through the fixed centre and the piece is built as the ball's triangle
/// between the two sections (`classify_ball_on_collapsed_offset`, #2403), so that end
/// closes the zone whatever the plane square to the edge. The caller passes `joined` only
/// under that flag; without it such a piece is traced and is judged by the plane alone.
///
/// Not the fork (solidcore #2652; the rule of hub #2243): a face of no natural quadric (a
/// B-spline) is judged by its geometry along the edge (`edge_match`). As wide as the ball
/// along the whole edge (its larger radius of curvature toward the ball the ball's, within
/// the body's tolerance, at every station), its offset collapses as a cylinder's does, onto
/// its focal curve (`focal_offset`), read again at each end's own foot to judge that end.
/// As wide as the ball along part of the edge only, it is refused
/// ([`CollapsedOffset::partial`]), naming the face's least radius of curvature toward the
/// ball along the edge: open, as below it the ball no longer matches the face anywhere.
/// (solidcraft #23594) Its geometry is read where the ball touches it: `contacts` holds the
/// ball's section's contacts on the two faces at each of the edge's [`EDGE_STATIONS`]` + 1`
/// stations (`None` where no section is found; empty where neither face needs them).
///
/// # Errors
///
/// Those of the drops, the evaluations and the topology lookups; `SM_ERR_NULL_POINTER` for
/// a solver without its edge use, offset surfaces or edge curve.
pub fn ball_zone_open_at_an_end(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &Brep,
    radius: Option<f64>,
    joined: &[EdgeId],
    contacts: &[Option<[Point2; 2]>],
) -> Result<Option<CollapsedOffset>> {
    Ok(
        match ball_zone_state(ops, k, b, radius, joined, contacts)? {
            CollapsedBallZone::Open(open) => Some(open),
            CollapsedBallZone::Unclassified | CollapsedBallZone::ClosedPointBall => None,
        },
    )
}

/// Classifies a collapsed-offset edge into open zone, closed point-ball (`#2403`), or
/// unclassified. See [`ball_zone_open_at_an_end`].
///
/// # Errors
///
/// Same as [`ball_zone_open_at_an_end`].
pub fn ball_zone_state(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &Brep,
    radius: Option<f64>,
    joined: &[EdgeId],
    contacts: &[Option<[Point2; 2]>],
) -> Result<CollapsedBallZone> {
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    use crate::topology::edge;
    let eu0 = ops.solver().edgeuse(0)?.ok_or_else(|| {
        SolidError::blend(
            OP,
            BlendFailure::InputMissing(BlendInput::SolverEdgeuse { rail: 0 }),
        )
    })?;
    let e = eu::edge(b, eu0)?.ok_or_else(|| {
        SolidError::blend(
            OP,
            BlendFailure::InputMissing(BlendInput::EdgeuseEdge { edgeuse: eu0 }),
        )
    })?;
    if edge::is_closed(b, e)? {
        return Ok(CollapsedBallZone::Unclassified);
    }
    let curve = edge::evaluation_curve(b, e)?
        .ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::InputMissing(BlendInput::EdgeCurve { edge: e }),
            )
        })?
        .clone();
    let ivl = edge::interval(b, e)?;
    let tol = b.tolerance();
    let approx = ops.solver().approx_tol_3d;
    let mid = curve.evaluate_point(k, ivl.evaluate(0.5))?;

    // each face's quadric there and its offset by the ball; (solidcore #2652) a face of no
    // natural quadric as wide as the ball along the whole edge, its offset collapsed by its
    // geometry (`edge_match`, `focal_offset`)
    let mut faces = [BlendQuadric::default(); 2];
    let mut offsets = [BlendQuadric::default(); 2];
    let mut focal = [None, None];
    for i in 0..2 {
        let slot = ops.solver_mut().surface_mut(i)?.ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::InputMissing(BlendInput::SupportSurface { rail: i }),
            )
        })?;
        let (face, n, uv) = {
            let base = slot.surface.base_surface();
            let domain = base.natural_uv_domain_with_nurb(k)?;
            let dropped =
                base.drop_point::<NoObject>(k, mid, &domain, &DropPointOptions::default())?;
            if !dropped.success {
                return Ok(CollapsedBallZone::Unclassified);
            }
            let uv = dropped.result_uv;
            let face = BlendQuadric::from_surface(k, base, uv, tol)?;
            let (_, n) = point_and_normal(k, base, uv)?;
            (face, n, uv)
        };
        let mut off = slot
            .surface
            .surface
            .signed_offset_along_extending(k, uv, n)?;
        if let Some(r) = radius {
            off = if off < 0.0 { -r } else { r };
        }
        let offset = if face.kind == QuadricKind::None {
            let base = slot.surface.base_surface();
            match edge_match(k, base, &curve, ivl, off, tol, contacts, i)? {
                // as wide as the ball along part of the edge only: refused, naming the face's
                // least radius there (hub #2243)
                EdgeMatch::Partial(least) => {
                    return Ok(CollapsedBallZone::Open(CollapsedOffset {
                        radius: least,
                        partial: true,
                    }))
                }
                EdgeMatch::None => face.offset(off, tol),
                EdgeMatch::Full => {
                    // (solidcraft #23594) read where the ball touches the face in the edge's
                    // middle and at its ends, as `edge_match` read it, where it was solved
                    let mid_station = (EDGE_STATIONS / 2) as usize;
                    let ends = [
                        contact_uv(contacts, 0, i),
                        contact_uv(contacts, EDGE_STATIONS as usize, i),
                    ];
                    // a contact that reads nothing is read at the edge's point, as
                    // `edge_match` reads it
                    let at_contact = match contact_uv(contacts, mid_station, i) {
                        Some(at) => focal_at(k, base, at, off, tol)?,
                        None => None,
                    };
                    let read = match at_contact {
                        Some(read) => Some(read),
                        None => focal_at(k, base, uv, off, tol)?,
                    };
                    let Some((collapsed, Bending { k_max, .. })) = read else {
                        return Ok(CollapsedBallZone::Unclassified);
                    };
                    // the face's radius there, the one named
                    if let Some(slot) = focal.get_mut(i) {
                        *slot = Some((off, 1.0 / k_max, base.clone(), ends));
                    }
                    collapsed
                }
            }
        } else {
            face.offset(off, tol)
        };
        if let (Some(f), Some(o)) = (faces.get_mut(i), offsets.get_mut(i)) {
            *f = face;
            *o = offset;
        }
    }
    let collapsed = |q: &BlendQuadric| {
        matches!(
            q.kind,
            QuadricKind::Line | QuadricKind::Point | QuadricKind::Circle
        )
    };
    let Some(c) = offsets.iter().position(collapsed) else {
        return Ok(CollapsedBallZone::Unclassified);
    };
    let (Some(&axis), Some(&other), Some(face), Some(focal)) = (
        offsets.get(c),
        offsets.get(1 - c),
        faces.get(c),
        focal.get(c),
    ) else {
        return Ok(CollapsedBallZone::Unclassified);
    };
    // the other face's offset must be read to judge the ends
    if other.kind == QuadricKind::None {
        return Ok(CollapsedBallZone::Unclassified);
    }
    let face_radius = focal.as_ref().map_or(
        if face.kind == QuadricKind::Torus {
            face.tube
        } else {
            face.radius
        },
        |(_, rho, _, _)| *rho,
    );

    // each end of the edge: does the plane through it square to the edge hold the centre?
    for (end, t) in [ivl.min(), ivl.max()].into_iter().enumerate() {
        let pv = curve.evaluate(k, t, 1, true, false)?;
        let (Some(&v), Some(&d)) = (pv.first(), pv.get(1)) else {
            return Ok(CollapsedBallZone::Unclassified);
        };
        let Ok(along) = d.unitize() else {
            return Ok(CollapsedBallZone::Unclassified);
        };
        if end_runs_on(b, e, v, tol, joined)? {
            continue;
        }
        // the collapsed offset as it is at this end: (solidcore #2652) a focal curve read again
        // at the end's own foot, (solidcraft #23594) or where the ball touches the face there
        let here = if let Some((off, _, base, ends)) = focal.as_ref() {
            let at = if let Some(uv) = ends.get(end).copied().flatten() {
                uv
            } else {
                let domain = base.natural_uv_domain_with_nurb(k)?;
                let dropped =
                    base.drop_point::<NoObject>(k, v, &domain, &DropPointOptions::default())?;
                if !dropped.success {
                    return Ok(CollapsedBallZone::Unclassified);
                }
                dropped.result_uv
            };
            let Some(at_end) = focal_offset(k, base, at, *off, tol)? else {
                return Ok(CollapsedBallZone::Unclassified);
            };
            at_end
        } else {
            axis
        };
        // (#18190) the edge ends on a side face it crosses, which holds the ball's one touch
        // point on the other face: the round ends in that face, its end running down to the
        // touch point on the other face's edge with it, so its rail on the other face is that
        // one point on the face's boundary and it takes the whole of the face there
        // (a face not judged, its drop failing, is not taken to hold it)
        let side_holds_touch = match (touches_at_one_point(&other), faces.get(usize::from(c == 0)))
        {
            (true, Some(other_face)) => {
                let crossed = side_faces_crossed(k, b, e, v, along, tol)?.unwrap_or_default();
                match fixed_centre(&here, &other, v, approx)
                    .and_then(|centre| other_face.foot(centre))
                {
                    Some(touch) if !crossed.is_empty() => {
                        faces_hold(k, b, &crossed, touch, approx)? == Some(true)
                    }
                    _ => false,
                }
            }
            _ => false,
        };
        let closes = if side_holds_touch {
            false
        } else if focal.is_some() {
            // (solidcore #2652) the focal curve at the end crosses the plane square to the
            // edge (the face's normal there is square to the edge), or (along it) lies in it
            here.kind == QuadricKind::Point
                || here.dir.dot(along).abs() <= EFF_ZERO_SQRT
                || other.distance(here.point) <= approx
        } else if axis.kind == QuadricKind::Point {
            (axis.point - v).dot(along).abs() <= approx
        } else if axis.kind == QuadricKind::Circle {
            // a collapsed torus's centre circle crossing the plane through v square to the edge
            let w = across(along, axis.dir);
            let w_len = w.length();
            if w_len <= EFF_ZERO_SQRT {
                (axis.point - v).dot(along).abs() <= approx
            } else if axis.radius <= EFF_ZERO {
                false
            } else {
                let denom = axis.radius * w_len;
                let d = (v - axis.point).dot(along) / denom;
                if d.abs() > 1.0 + approx / denom {
                    false
                } else {
                    let cos_t = d.clamp(-1.0, 1.0);
                    let sin_t = (1.0 - cos_t * cos_t).sqrt();
                    let e1 = w * (1.0 / w_len);
                    let e2 = axis.dir.cross(e1);
                    let p0 = axis.point + (e1 * cos_t + e2 * sin_t) * axis.radius;
                    let p1 = axis.point + (e1 * cos_t - e2 * sin_t) * axis.radius;
                    let nearest = if p0.distance(v) <= p1.distance(v) {
                        p0
                    } else {
                        p1
                    };
                    other.distance(nearest) <= approx
                }
            }
        } else {
            let across_plane = axis.dir.dot(along);
            if across_plane.abs() <= EFF_ZERO_SQRT {
                // the axis lies in the plane (or misses it)
                (axis.point - v).dot(along).abs() <= approx
            } else {
                let x = axis.point + axis.dir * ((v - axis.point).dot(along) / across_plane);
                other.distance(x) <= approx
            }
        };
        if !closes {
            return Ok(CollapsedBallZone::Open(CollapsedOffset {
                radius: face_radius,
                partial: false,
            }));
        }
    }
    // (solidcore #3650) or both collapsed onto curves that cross: lines (#17379), or a line
    // or circle and a circle
    let curve = |q: &BlendQuadric| matches!(q.kind, QuadricKind::Line | QuadricKind::Circle);
    if focal.is_none()
        && (touches_at_one_point(&other) || (curve(&axis) && curve(&other)))
        && fixed_centre(&axis, &other, mid, approx).is_some()
    {
        return Ok(CollapsedBallZone::ClosedPointBall);
    }
    Ok(CollapsedBallZone::Unclassified)
}

/// The solver's two faces as its edge's middle finds them, for the judgements read from a
/// face's definition: `judge` is given each face's base surface, the middle's foot on it,
/// the centre's signed offset along the face's normal of a ball of `radius` on the side the
/// solver's offset of the face is on (as [`ball_zone_open_at_an_end`] reads it) and the
/// body's tolerance; it returns `true` to stop. The faces stop being judged at one the edge's
/// middle does not drop onto, and none is judged for a solver without its edge use, its
/// edge's curve or an offset surface.
///
/// # Errors
///
/// Those of the drops, the evaluations, the topology lookups and `judge`.
fn judge_faces_at_the_edge_middle(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &Brep,
    radius: f64,
    mut judge: impl FnMut(&Surface, Point2, f64, f64) -> Result<bool>,
) -> Result<()> {
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    use crate::topology::edge;
    // (a solver without its edge use or its edge's curve proves nothing: not judged)
    let Some(eu0) = ops.solver().edgeuse(0)? else {
        return Ok(());
    };
    let Some(e) = eu::edge(b, eu0)? else {
        return Ok(());
    };
    let Some(curve) = edge::evaluation_curve(b, e)? else {
        return Ok(());
    };
    let ivl = edge::interval(b, e)?;
    let tol = b.tolerance();
    let mid = curve.evaluate_point(k, ivl.evaluate(0.5))?;
    for i in 0..2 {
        let (base, n, uv) = {
            let Some(off) = ops.solver().surface(i)? else {
                return Ok(());
            };
            let base = off.surface.base_surface().clone();
            let domain = base.natural_uv_domain_with_nurb(k)?;
            let dropped =
                base.drop_point::<NoObject>(k, mid, &domain, &DropPointOptions::default())?;
            if !dropped.success {
                return Ok(());
            }
            let uv = dropped.result_uv;
            let (_, n) = point_and_normal(k, &base, uv)?;
            (base, n, uv)
        };
        // the ball's side of the face: its centre's signed offset along the face's normal
        let Some(slot) = ops.solver_mut().surface_mut(i)? else {
            return Ok(());
        };
        let signed = slot
            .surface
            .surface
            .signed_offset_along_extending(k, uv, n)?;
        let off = if signed < 0.0 { -radius } else { radius };
        if judge(&base, uv, off, tol)? {
            return Ok(());
        }
    }
    Ok(())
}

/// Not the fork's (#16768): whether a constant ball of `radius` is as wide as one of the
/// solver's two faces, so that the face's offset by the ball, the surface its centre rolls
/// on, collapses ([`offset_collapses_by_definition`]: decided from the face's definition).
/// The side the ball is on is read from the solver's offset of the face at the edge's
/// middle, as [`ball_zone_open_at_an_end`] reads it. `false` where the edge's middle does not
/// drop onto a face.
///
/// `false` too for a solver without its edge use, its edge's curve or an offset surface.
///
/// # Errors
///
/// Those of the drops, the evaluations and the topology lookups.
pub fn ball_as_wide_as_a_face_along_the_edge(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &Brep,
    radius: f64,
) -> Result<bool> {
    let mut collapses = false;
    judge_faces_at_the_edge_middle(ops, k, b, radius, |base, uv, off, tol| {
        collapses = offset_collapses_by_definition(k, base, uv, off, tol)?;
        Ok(collapses)
    })?;
    Ok(collapses)
}

/// Not the fork's: where a constant ball of `radius` is wider than one of the solver's two
/// faces by the face's definition ([`narrower_than_the_ball_by_definition`]), that face's
/// radius, the lesser where both are: no ball of `radius` rolls on such a face, and one of a
/// radius below the face's does not cut into it. The faces are found as
/// [`ball_as_wide_as_a_face_along_the_edge`] finds them. `None` where neither face is such a
/// face.
///
/// # Errors
///
/// Those of the drops, the evaluations and the topology lookups.
pub fn ball_wider_than_a_face_along_the_edge(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &Brep,
    radius: f64,
) -> Result<Option<f64>> {
    let mut least: Option<f64> = None;
    judge_faces_at_the_edge_middle(ops, k, b, radius, |base, uv, off, tol| {
        if let Some(width) = narrower_than_the_ball_by_definition(k, base, uv, off, tol)? {
            least = Some(least.map_or(width, |l| l.min(width)));
        }
        Ok(false)
    })?;
    Ok(least)
}

/// Not the fork's (#14846): for a constant ball of `radius` (`None`: the solver's own),
/// whether every ball touching the edge's two faces lies past the plane through an end of the
/// edge square to it, so that the round has no section between the edge's ends: its rail on
/// one face leaves that face before either end and the ball rolls on the faces beyond.
/// Returns that end and the largest radius whose round has a section between the ends;
/// `None` where it has one, where the edge is closed, and where this is not judged.
///
/// Judged where one face F of the edge is a plane or a cylinder that ends at both of the
/// edge's ends in a straight edge tangent to the face beyond (the R3 round of a block's rim
/// between two of its planes, the edge the round's crease with a pocket), and the other face
/// is a plane, a sphere, a cylinder or a cone. A ball touching F along one of those edges T
/// has its centre on the line T moved by the ball along F's normal (constant along T), and on
/// the other face's offset: the two meet in closed form (a quadratic along the line), the
/// point whose foot lies on T nearest the blended edge. Where both of those balls lie past
/// one end's plane by more than the solver's approximation tolerance (a quick test), the end
/// is refused only once every ball touching F at a foot within F and the other face's
/// quadric is PROVEN to lie past that plane by more than that tolerance: an outward-rounded
/// enclosure of all of their centres, over a bound of F's feet taken from enclosures of F's
/// boundary edges (`past_end::every_ball_on_face_past_plane`, which documents the argument).
/// Nothing is assumed of how the balls are ordered across F. Where that is not proven (an
/// edge of F whose curve has no enclosure, the subdivision's budget spent, or a ball
/// somewhere on F on the span's side), the end is not judged and the round is built as it
/// would be without this refusal. An end where the chain runs on into one of `joined` (the
/// next round) is not an End and is not judged.
///
/// The radius named is computed from the same closed form, never by building: the root,
/// bisected to rounding on `(0, radius)`, of the signed distance from that end's plane of the
/// ball on F's far tangent edge (at radius 0 that ball is the far end's vertex, inside the
/// span).
///
/// # Errors
///
/// Those of the drops, the evaluations, the topology lookups and the tangency test;
/// [`SolidError::PortInvariant`] for a solver without its edge use, its edge's curve or its
/// offset surfaces.
pub fn ball_past_an_end(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &mut Brep,
    radius: Option<f64>,
    joined: &[EdgeId],
) -> Result<Option<PastAnEnd>> {
    use crate::curve::curve::CurveKind;
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    use crate::topology::{edge, vertex};
    let eu0 = ops
        .solver()
        .edgeuse(0)?
        .ok_or_else(|| SolidError::port_invariant(OP, "the solver's edge use"))?;
    let e =
        eu::edge(b, eu0)?.ok_or_else(|| SolidError::port_invariant(OP, "the edge use's edge"))?;
    if edge::is_closed(b, e)? {
        return Ok(None);
    }
    let curve = edge::evaluation_curve(b, e)?
        .ok_or_else(|| SolidError::port_invariant(OP, "the edge's evaluation curve"))?
        .clone();
    let ivl = edge::interval(b, e)?;
    let tol = b.tolerance();
    let approx = ops.solver().approx_tol_3d;
    let tangency = ops.solver().tangency_tolerance;
    let mid = curve.evaluate_point(k, ivl.evaluate(0.5))?;

    // each face's quadric and the ball's signed offset of it (the solver's, as
    // `ball_zone_open_at_an_end` reads them)
    let mut faces = [BlendQuadric::default(); 2];
    let mut offs = [0.0; 2];
    for i in 0..2 {
        let slot = ops
            .solver_mut()
            .surface_mut(i)?
            .ok_or_else(|| SolidError::port_invariant(OP, "the solver's support surface"))?;
        let (face, n, uv) = {
            let base = slot.surface.base_surface();
            let domain = base.natural_uv_domain_with_nurb(k)?;
            let dropped =
                base.drop_point::<NoObject>(k, mid, &domain, &DropPointOptions::default())?;
            if !dropped.success {
                return Ok(None);
            }
            let uv = dropped.result_uv;
            let face = BlendQuadric::from_surface(k, base, uv, tol)?;
            let (_, n) = point_and_normal(k, base, uv)?;
            (face, n, uv)
        };
        let mut off = slot
            .surface
            .surface
            .signed_offset_along_extending(k, uv, n)?;
        if let Some(r) = radius {
            off = if off < 0.0 { -r } else { r };
        }
        if let (Some(f), Some(o)) = (faces.get_mut(i), offs.get_mut(i)) {
            *f = face;
            *o = off;
        }
    }
    let r = offs[0].abs();
    if r.is_nan() || r <= 0.0 || (offs[1].abs() - r).abs() > tol {
        return Ok(None);
    }

    // the edge's two ends: their points and the unit tangents into the span
    let ends = {
        let first = curve.evaluate(k, ivl.min(), 1, true, false)?;
        let last = curve.evaluate(k, ivl.max(), 1, true, false)?;
        let (Some(&p0), Some(&d0), Some(&p1), Some(&d1)) =
            (first.first(), first.get(1), last.first(), last.get(1))
        else {
            return Ok(None);
        };
        let (Ok(d0), Ok(d1)) = (d0.unitize(), d1.unitize()) else {
            return Ok(None);
        };
        [(p0, d0), (p1, -d1)]
    };
    let (start, end) = edge::start_end_vertices(b, e)?;
    let vertices = [start, end];

    for f in 0..2 {
        let (Some(&face), Some(&other), Some(&off), Some(&off_other)) =
            (faces.get(f), faces.get(1 - f), offs.get(f), offs.get(1 - f))
        else {
            return Ok(None);
        };
        if !matches!(face.kind, QuadricKind::Plane | QuadricKind::Cylinder)
            || matches!(other.kind, QuadricKind::None | QuadricKind::Torus)
        {
            continue;
        }
        let Some(eu_f) = ops.solver().edgeuse(f)? else {
            continue;
        };
        let Some(topo_face) = eu::face(b, eu_f)? else {
            continue;
        };
        // F's straight edges at the blended edge's two ends, each tangent to the face beyond
        let mut lines = Vec::new();
        for &(at, _) in &ends {
            let Some(v) = vertices
                .iter()
                .flatten()
                .copied()
                .find(|&v| vertex::point(b, v).is_ok_and(|p| p.distance(at) <= tol))
            else {
                return Ok(None);
            };
            let mut others = vertex::edges(b, v, Some(topo_face))?
                .into_iter()
                .filter(|&x| x != e);
            let (Some(side), None) = (others.next(), others.next()) else {
                break;
            };
            let is_line =
                edge::curve(b, side)?.is_some_and(|c| matches!(c.kind(), CurveKind::Line(_)));
            if !is_line
                || !crate::blend::fillet_solver::p1::test_manifold_tangent_rollover(
                    k, b, side, tangency,
                )?
                .0
            {
                break;
            }
            let Some(far) = edge::other_vertex(b, side, Some(v))? else {
                break;
            };
            let near = vertex::point(b, v)?;
            let along = vertex::point(b, far)? - near;
            let length = along.length();
            let Ok(dir) = along.unitize() else {
                break;
            };
            lines.push(TangentLine {
                vertex: near,
                dir,
                length,
            });
        }
        let (Some(&ta), Some(&tb), 2) = (lines.first(), lines.get(1), lines.len()) else {
            continue;
        };
        // F's normal along each line (constant along a plane's or a cylinder's straight edge),
        // as the surface's at the line's vertex
        let normal_at =
            |k: &Kernel, ops: &dyn FilletSolverOps, p: Point3| -> Result<Option<Vec3>> {
                let off = ops.solver().surface(f)?.ok_or_else(|| {
                    SolidError::port_invariant(OP, "the solver's support surface")
                })?;
                let base = off.surface.base_surface();
                let domain = base.natural_uv_domain_with_nurb(k)?;
                let dropped =
                    base.drop_point::<NoObject>(k, p, &domain, &DropPointOptions::default())?;
                if !dropped.success || dropped.gap > tol {
                    return Ok(None);
                }
                Ok(point_and_normal(k, base, dropped.result_uv)?
                    .1
                    .unitize()
                    .ok())
            };
        let (Some(na), Some(nb)) = (normal_at(k, ops, ta.vertex)?, normal_at(k, ops, tb.vertex)?)
        else {
            continue;
        };
        let lines = [(ta, na), (tb, nb)];
        let sign = |x: f64| if x < 0.0 { -1.0 } else { 1.0 };
        // F as a chart of its feet, with the centres of the balls of radius r on them
        let chart = if face.kind == QuadricKind::Plane {
            past_end::FaceChart::plane(&face, na, sign(off) * r)
        } else {
            past_end::FaceChart::cylinder(&face, ta.vertex, na, sign(off) * r)
        };
        // the signed distances from end `a`'s plane of the balls of radius `s` on the two
        // lines (`None`: one has no ball, not judged)
        let beyond = |s: f64, a: usize| -> Option<[f64; 2]> {
            let (pa, da) = *ends.get(a)?;
            let other = other.offset(sign(off_other) * s, tol);
            let mut out = [0.0; 2];
            for (slot, (line, n)) in out.iter_mut().zip(lines) {
                let centre = ball_on_line(line, n * (sign(off) * s), &other, tol)?;
                *slot = (centre - pa).dot(da);
            }
            Some(out)
        };
        for (a, &(at, along)) in ends.iter().enumerate() {
            if end_runs_on(b, e, at, tol, joined)? {
                continue;
            }
            let Some(sigma) = beyond(r, a) else {
                continue;
            };
            if !sigma.iter().all(|&d| d < -approx) {
                continue;
            }
            // every ball on F past the plane, not only those on its tangent edges
            let proven = match &chart {
                Some(chart) => past_end::every_ball_on_face_past_plane(
                    k,
                    b,
                    topo_face,
                    chart,
                    &other,
                    sign(off_other) * r,
                    (at, along),
                    approx,
                    tol,
                )?,
                None => false,
            };
            if !proven {
                continue;
            }
            // the largest radius whose far ball is on the span's side: the far line's ball at
            // radius 0 is the far end's vertex, inside the span
            let far = |s: f64| beyond(s, a).map(|d| d[0].max(d[1]));
            let (mut lo, mut hi) = (0.0, r);
            for _ in 0..64 {
                let m = 0.5 * (lo + hi);
                if !(m > lo && m < hi) {
                    break;
                }
                match far(m) {
                    Some(d) if d >= 0.0 => lo = m,
                    Some(_) => hi = m,
                    None => return Ok(None),
                }
            }
            return Ok(Some(PastAnEnd { at, radius: lo }));
        }
    }
    Ok(None)
}

/// Not the fork's (#2546, WR-739): a
/// constant ball's round or chamfer along an arc whose faces are coaxial quadrics that
/// trace lines in the meridian half-plane (a plane square to the axis, a cylinder, a
/// cone) has its spine on a circle about the axis, and each rail is the circle of the
/// ball's contact with a face: an arc similar to the edge, of radius `r_i` where the
/// edge's is `R_e`, so its ends are `C_e |r_i| / R_e` apart for the edge's chord `C_e`.
/// The rail whose ends come within the resolution (two of the solver's approximation
/// tolerances, `2 tol`: its two end vertices would be one) without closing to a point
/// cannot be represented: it is reported with the size that builds, unless the part's own
/// tolerance makes its ends one vertex and the round puts it on the axis (below). The spine
/// point is where the faces' offsets by the ball meet in that half-plane, and the rail
/// point its foot on the face, in closed form; each moves linearly with the ball's
/// radius `t`, so
/// `r_i(t) = R_e + t (r_i - R_e) / d` for the solver's radius `d`, and the rail closes
/// to a point at `t0 = -R_e / g` (`g` that slope) and leaves the resolution at
/// `r_i(t) = 2 tol R_e / C_e`. A rail at a point to rounding (`|r_i| <= EFF_ZERO (1 +
/// R_e) + PLACEMENT_ROUNDING_ULPS u S`, `u` the unit roundoff and `S` the largest
/// coordinate of the edge's ends, middle and the axis point: the ball's centre on the
/// axis, a chamfer as wide as the round it runs round, an equal round meeting a cylinder
/// whose radius carries the rounding of coordinates far from the origin) is not refused:
/// it builds as the cone's apex. Nor is the rail of a round of circular
/// section whose ends the part's own tolerance `t_p` makes one vertex (`C_e |r_i| / R_e <=
/// 2 t_p`) and which the generator puts on the axis (`|r_i| < tol`): it builds as that point,
/// the ball's pole (#31946). A rail on the far side of the axis from
/// the edge (`r_i < 0`: the ball's section runs through the axis, a chamfer wider than the
/// round it runs round) is no blend of the edge whatever its length: it is reported
/// `past_axis`, with `t0` as its fit, the largest size that keeps the rail on the edge's
/// side.
/// `None` for a closed edge, faces of other kinds or placements, and rails on the edge's
/// side longer than the resolution.
///
/// # Errors
///
/// Those of the drops and the evaluations; `SM_ERR_NULL_POINTER` for a solver without
/// its edge use, offset surfaces or edge curve.
pub fn rail_below_resolution(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &Brep,
) -> Result<Option<RailBelowResolution>> {
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    use crate::topology::edge;
    let eu0 = ops.solver().edgeuse(0)?.ok_or_else(|| {
        SolidError::blend(
            OP,
            BlendFailure::InputMissing(BlendInput::SolverEdgeuse { rail: 0 }),
        )
    })?;
    let e = eu::edge(b, eu0)?.ok_or_else(|| {
        SolidError::blend(
            OP,
            BlendFailure::InputMissing(BlendInput::EdgeuseEdge { edgeuse: eu0 }),
        )
    })?;
    if edge::is_closed(b, e)? {
        return Ok(None);
    }
    let curve = edge::evaluation_curve(b, e)?
        .ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::InputMissing(BlendInput::EdgeCurve { edge: e }),
            )
        })?
        .clone();
    let ivl = edge::interval(b, e)?;
    let tol = b.tolerance();
    let approx = ops.solver().approx_tol_3d;
    let resolution = 2.0 * approx;
    let circular = ops.solver().chamfer.is_none()
        && ops.solver().fsg.as_ref().is_some_and(|fsg| {
            fsg.fillet_surface_generator_type() == FilletSurfaceGeneratorType::Circular
        });
    let start = curve.evaluate_point(k, ivl.min())?;
    let mid = curve.evaluate_point(k, ivl.evaluate(0.5))?;
    let end = curve.evaluate_point(k, ivl.max())?;

    // each face's quadric there, and its signed offset by the ball
    let mut faces = [BlendQuadric::default(); 2];
    let mut offs = [0.0; 2];
    for i in 0..2 {
        let slot = ops.solver_mut().surface_mut(i)?.ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::InputMissing(BlendInput::SupportSurface { rail: i }),
            )
        })?;
        let (face, n, uv) = {
            let base = slot.surface.base_surface();
            let domain = base.natural_uv_domain_with_nurb(k)?;
            let dropped =
                base.drop_point::<NoObject>(k, mid, &domain, &DropPointOptions::default())?;
            if !dropped.success {
                return Ok(None);
            }
            let uv = dropped.result_uv;
            let face = BlendQuadric::from_surface(k, base, uv, tol)?;
            if face.kind == QuadricKind::None {
                return Ok(None);
            }
            let (_, n) = point_and_normal(k, base, uv)?;
            (face, n, uv)
        };
        let off = slot
            .surface
            .surface
            .signed_offset_along_extending(k, uv, n)?;
        if let (Some(f), Some(o)) = (faces.get_mut(i), offs.get_mut(i)) {
            *f = face;
            *o = off;
        }
    }
    let [fa, fb] = faces;
    let [oa, ob] = offs;
    let d = oa.abs();
    if d <= tol {
        return Ok(None);
    }

    // the common axis, and the meridian half-plane through the edge's middle
    let reach = tol
        .max(d)
        .max(mid.distance(fa.point))
        .max(mid.distance(fb.point));
    let Some((axis_point, axis)) = coaxial(&fa, &fb, tol, reach) else {
        return Ok(None);
    };
    let ang_tol = tol / reach.max(tol);
    let edge_radius = across(mid - axis_point, axis).length();
    let edge_chord = across(end - start, axis).length();
    if edge_radius <= tol || edge_chord <= tol {
        return Ok(None);
    }
    let lines = |q: &BlendQuadric, off: f64| meridian_line(q, off, axis_point, axis, ang_tol);
    let (Some(face_a), Some(face_b), Some(off_a), Some(off_b)) = (
        lines(&fa, 0.0),
        lines(&fb, 0.0),
        lines(&fa, oa),
        lines(&fb, ob),
    ) else {
        return Ok(None);
    };
    let Some(centre) = meet(off_a, off_b) else {
        return Ok(None);
    };

    // `r` is a face's radius less the ball's, and a face's radius is known only to the
    // rounding of the world coordinates it was placed or found in: a round's cylinder read
    // back from its NURBS form 2.2e5 from the origin came back up to 5.8e-11 off the radius it
    // was written with (two units in the last place of those coordinates), so an equal round's
    // rail there was a 1e-11 arc or past the axis and refused (#35336). Below that rounding
    // the sign and length of `r` are not resolved: the rail is a point.
    let size = [start, mid, end, axis_point]
        .iter()
        .fold(0.0_f64, |m, p| m.max(p.max_dimension()));
    let point_zero = EFF_ZERO * (1.0 + edge_radius) + PLACEMENT_ROUNDING_ULPS * f64::EPSILON * size;
    let mut worst: Option<RailBelowResolution> = None;
    for face in [face_a, face_b] {
        let r = foot_on(face, centre)[0];
        let chord = edge_chord * r.abs() / edge_radius;
        let past_axis = r < 0.0;
        if r.abs() <= point_zero || (!past_axis && chord > resolution) {
            continue;
        }
        // (#31946) one vertex to the part, and put on the axis by the generator
        if circular && !past_axis && chord <= 2.0 * tol && r < approx {
            continue;
        }
        let slope = (r - edge_radius) / d;
        if slope.abs() <= EFF_ZERO {
            continue;
        }
        let point_size = -edge_radius / slope;
        // on the edge's side: where the rail's ends come to the resolution, short of t0
        let fit = if past_axis {
            point_size
        } else {
            (resolution * edge_radius / edge_chord - edge_radius) / slope
        };
        let rail = RailBelowResolution {
            chord,
            resolution,
            fit: fit.max(0.0),
            point_size,
            past_axis,
        };
        if worst.is_none_or(|w| rail.fit < w.fit) {
            worst = Some(rail);
        }
    }
    Ok(worst)
}

/// Not the fork (solidcore #2652): whether the ball about `blend.point` lies on face `ring`
/// (one of no natural quadric) along an arc, so that its offset by the ball collapses there
/// and the round is the ball's piece ([`classify_faces`]); returns that arc's unit axis.
/// Decided from the geometry, within the solver's tolerance: the ball's centre is
/// `blend.point` at every point of `tsects` (it does not move along the edge), and the
/// ball's great circle through the first and last points' feet on the face lies on the face
/// between them, the face's normal through the centre at each of 16 steps (the ball touches
/// it there, it does not cross it). `None` where any of that fails, or the feet are one
/// point or opposite (no one great circle).
///
/// # Errors
///
/// Those of `SetupOffsetValues`, the evaluations and the drops;
/// `SM_ERR_NULL_POINTER` for a solver without its offset surface.
fn ball_on_face_along_arc(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    blend: &ExactBlend,
    ring: usize,
    tsects: &[TsectPnt],
) -> Result<Option<Vec3>> {
    use crate::blend::fillet_solver::p2::eval_offset;
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    const STEPS: u32 = 16;
    let (Some(first), Some(last)) = (tsects.first(), tsects.last()) else {
        return Ok(None);
    };
    let tol = ops.solver().approx_tol_3d;
    let (centre, radius) = (blend.point, blend.radius);
    for t in tsects {
        ops.setup_offset_values(t, None)?;
        let c = eval_offset(k, ops.solver_mut(), 0, t.uv_pos(SrfIndex::First))?;
        if c.distance(centre) > tol {
            return Ok(None);
        }
    }
    let index = if ring == 0 {
        SrfIndex::First
    } else {
        SrfIndex::Second
    };
    let surface = ops
        .solver()
        .surface(ring)?
        .ok_or_else(|| {
            SolidError::blend(
                OP,
                BlendFailure::InputMissing(BlendInput::SupportSurface { rail: ring }),
            )
        })?
        .surface
        .base_surface();
    let mut feet = [Vec3::ZERO; 2];
    for (foot, t) in feet.iter_mut().zip([first, last]) {
        *foot = surface.evaluate_point(k, t.uv_pos(index))? - centre;
        if (foot.length() - radius).abs() > tol {
            return Ok(None);
        }
    }
    let [e0, e1] = feet;
    // One point or opposite within the tolerance (the cross product is the radius squared
    // times the sine of their angle, a chord of the radius times that angle): a round along
    // a whole closed edge starts and ends at its seam, its feet there a rounding apart, and
    // the arc between them is no evidence of a ball lying on the face (#20411)
    let normal = e0.cross(e1);
    if normal.length() <= radius * tol {
        return Ok(None);
    }
    let Ok(axis) = normal.unitize() else {
        return Ok(None);
    };
    let (Ok(x), Ok(y)) = (e0.unitize(), axis.cross(e0).unitize()) else {
        return Ok(None);
    };
    let turn = det::atan2(e1.dot(y), e1.dot(x));
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    for i in 1..STEPS {
        let a = turn * f64::from(i) / f64::from(STEPS);
        let p = centre + (x * det::cos(a) + y * det::sin(a)) * radius;
        let dropped =
            surface.drop_point::<NoObject>(k, p, &domain, &DropPointOptions::default())?;
        if !dropped.success {
            return Ok(None);
        }
        let (q, n) = point_and_normal(k, surface, dropped.result_uv)?;
        if q.distance(p) > tol || n.dot(p - centre).abs() < radius * (1.0 - EFF_ZERO_SQRT) {
            return Ok(None);
        }
    }
    Ok(Some(axis))
}

/// `SmFilletSolver::CalcExactFilletGeom(crBlend, rTsectPnts, pFG, bRecalc, rbBuilt)`: the
/// exact surface of a constant round by its class, stored in `fillet_geom` (`None`: the
/// solver's first fillet geometry) of `pseudo` with its rails; `recalc` is the surface
/// rebuilt through refined points (`SmFilletGeom::ReCalcFilletGeom`). Returns whether it
/// was built (`false`: the round is traced).
///
/// A line spine is the cylinder about it (a chamfer on one, or one whose trace ends at one
/// centre, is traced); a circle the section turned about the common axis; a point the
/// ball's piece between two contact circles (not rebuilt on a recalc), or with one face's
/// offset collapsed and the other's not, the ball's triangle (solidcore #2403, rebuilt).
///
/// A geometry built here is marked [`FilletGeom::exact_class`](crate::blend::fillet_geom::p1::FilletGeom::exact_class)
/// (not upstream, #2489).
///
/// # Errors
///
/// Those of the builders (a failure in them is an error, not a trace), of
/// `SetupOffsetValues` and the evaluations.
#[allow(clippy::too_many_arguments)]
pub fn calc_exact_fillet_geom(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &Brep,
    pseudo: &mut FilletBrep,
    blend: &ExactBlend,
    tsects: &[TsectPnt],
    fillet_geom: Option<FilletGeomId>,
    recalc: bool,
) -> Result<bool> {
    let built = exact_fillet_geom_of_class(ops, k, b, pseudo, blend, tsects, fillet_geom, recalc)?;
    if built {
        let g = match fillet_geom {
            Some(g) => g,
            None => ops.solver().first_fillet_geom()?,
        };
        pseudo.geom_mut(g)?.exact_class = true;
        keep_definition(ops, k, pseudo, blend, fillet_geom)?;
    }
    Ok(built)
}

/// Not the fork (#2485): the round just built by its
/// exact class keeps its definition on its surface ([`ExactRound`]): its supports (the
/// faces the class was read off), the ball's radius, the ball's circle as its section and
/// the centre line as its leader. Its net is its exact surface, re-certified at once
/// ([`ExactRound::recertify`]: the class read again from the supports, the net on the
/// class's surface). A chamfer of the circle class keeps the chord ([`keep_circle_chord`]);
/// another chamfer keeps none here.
///
/// # Errors
///
/// Those of the re-certification (a class's surface not exact is refused, not kept with a
/// bound it does not have); `SM_ERR_NULL_POINTER` for a solver without its offset surfaces;
/// those of copying the supports.
fn keep_definition(
    ops: &dyn FilletSolverOps,
    k: &Kernel,
    pseudo: &mut FilletBrep,
    blend: &ExactBlend,
    fillet_geom: Option<FilletGeomId>,
) -> Result<()> {
    use crate::curve::curve::CurveKind;
    let (Some(class), Some(inputs)) = (ExactClass::of_spine(blend.spine), blend.inputs) else {
        return Ok(());
    };
    let s = ops.solver();
    let generator = s.fsg.as_ref().map(
        crate::blend::fillet_solver::p1::FilletSurfaceGenerator::fillet_surface_generator_type,
    );
    if generator == Some(FilletSurfaceGeneratorType::Linear) && class == ExactClass::Circle {
        return keep_circle_chord(ops, k, pseudo, blend, inputs, fillet_geom);
    }
    if generator != Some(FilletSurfaceGeneratorType::Circular) {
        return Ok(());
    }
    let g = match fillet_geom {
        Some(g) => g,
        None => s.first_fillet_geom()?,
    };
    let leader = match pseudo
        .geom(g)?
        .center_line_curve
        .as_ref()
        .map(crate::curve::curve::Curve::kind)
    {
        Some(CurveKind::BSpline(c)) => Some(c),
        Some(CurveKind::Line(c)) => Some(c.base()),
        Some(CurveKind::Ellipse(c)) => Some(c.base()),
        _ => None,
    };
    let round = ExactRound::create(
        k,
        class,
        [
            s.surface(0)?
                .ok_or_else(|| {
                    SolidError::blend(
                        OP,
                        BlendFailure::InputMissing(BlendInput::SupportSurface { rail: 0 }),
                    )
                })?
                .surface
                .base_surface(),
            s.surface(1)?
                .ok_or_else(|| {
                    SolidError::blend(
                        OP,
                        BlendFailure::InputMissing(BlendInput::SupportSurface { rail: 1 }),
                    )
                })?
                .surface
                .base_surface(),
        ],
        blend.radius,
        leader,
        inputs,
    )?;
    let Some(surface) = pseudo.geom_mut(g)?.fillet_surface_mut(None)? else {
        return Err(Failure::new(
            OP,
            BlendFailure::Defect {
                why: "the fillet geometry has no surface though the exact build that just \
                      succeeded stored one in it",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error());
    };
    // The round keeps its definition only where it is proved; a net the certificate refuses
    // refuses the fillet (definitions-and-certificates.md §7.1, §7.4), never kept bare.
    round.recertify(k, surface)?;
    surface.set_exact_round(Some(round));
    Ok(())
}

/// Not the fork (#17875): a chamfer of the circle class keeps its definition, the chord
/// ([`ExactRound::chord`], order 0) of the solver's sizes on the faces the class was read
/// off, on the net [`FilletSolver::calc_circle_spine_fillet_geom`] turned: a cone (to its
/// apex for a cylinder chamfered by its radius), a cylinder for feet at one radius, an
/// annulus for feet at one height. The sizes are the solver's, which must give the class's
/// offsets; a solver without sizes takes the offsets' own at the wedge between the faces'
/// normals at the feet ([`circle_chord_feet`]). As a round's, the definition is kept only
/// where proved: a net the certificate refuses refuses the fillet, never kept bare.
///
/// # Errors
///
/// `InvalidInput` for a class with no feet or no wedge at them, and for the solver's sizes
/// that do not give its offsets; `SM_ERR_NULL_POINTER` for a solver without its offset
/// surfaces or a fillet geometry without the surface the build stored; those of reading the
/// fillet geometry, copying the supports, the sizes and the re-certification.
fn keep_circle_chord(
    ops: &dyn FilletSolverOps,
    k: &Kernel,
    pseudo: &mut FilletBrep,
    blend: &ExactBlend,
    inputs: ClassInputs,
    fillet_geom: Option<FilletGeomId>,
) -> Result<()> {
    use crate::surface::procedural_blend::chamfer::ChamferDefinition;
    let refused = |why| SolidError::invalid_input(OP_CIRCLE_CHORD, why);
    let (spine, feet) =
        circle_chord_feet(blend).ok_or_else(|| refused("the class gives the chamfer no feet"))?;
    let mut inputs = inputs;
    let offsets = inputs.offsets.map(f64::abs);
    let feet_wedge = || -> Result<f64> {
        // each face's unit normal at its foot towards the spine, in the half-plane
        let mut inward = [Point2::new(0.0, 0.0); 2];
        for (n, f) in inward.iter_mut().zip(feet) {
            let (x, y) = (spine.x - f.x, spine.y - f.y);
            let l = det::hypot(x, y);
            if l.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
                return Err(refused("a foot is the spine: no wedge"));
            }
            *n = Point2::new(x / l, y / l);
        }
        let [n0, n1] = inward;
        Ok(core::f64::consts::PI - det::acos((n0.x * n1.x + n0.y * n1.y).clamp(-1.0, 1.0)))
    };
    let s = ops.solver();
    let chamfer = match s.chamfer {
        Some(c) if c.station_setbacks().is_some() => {
            // A station-wise chamfer (equal setbacks or two) solves its offsets at the feet's
            // own tangent-plane wedge, which on curved supports differs from the edge's
            // reference wedge stored on `c`. Re-evaluate `c.size` at the circle's constant
            // feet wedge and verify the solved offsets match it within tolerance.
            let local = ChamferDefinition::new(c.size, feet_wedge()?)?.at_every_station()?;
            if !local.holds(offsets) {
                let own = local.offsets()?;
                if own.iter().zip(offsets).any(|(a, b)| {
                    !matches!(
                        (a - b).abs().partial_cmp(&inputs.tol),
                        Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
                    )
                }) {
                    return Err(refused("the chamfer's sizes are not its solver's offsets"));
                }
                for (o, a) in inputs.offsets.iter_mut().zip(own) {
                    *o = o.signum() * a;
                }
            }
            local
        }
        Some(c) if c.holds(offsets) => c,
        // (the class's offsets are measured on the offset faces, to the solver's tolerance,
        // not to rounding: sizes within the class's tolerance of them are the solver's, and
        // the definition is read with their own offsets)
        Some(c) => {
            let own = c.offsets()?;
            if own.iter().zip(offsets).any(|(a, b)| {
                !matches!(
                    (a - b).abs().partial_cmp(&inputs.tol),
                    Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
                )
            }) {
                return Err(refused("the chamfer's sizes are not its solver's offsets"));
            }
            for (o, a) in inputs.offsets.iter_mut().zip(own) {
                *o = o.signum() * a;
            }
            c
        }
        None => ChamferDefinition::of_offsets(offsets, feet_wedge()?)?,
    };
    let support = |rail: usize| -> Result<&Surface> {
        Ok(s.surface(rail)?
            .ok_or_else(|| {
                SolidError::blend(
                    OP,
                    BlendFailure::InputMissing(BlendInput::SupportSurface { rail }),
                )
            })?
            .surface
            .base_surface())
    };
    let round = ExactRound::chord(k, [support(0)?, support(1)?], chamfer, None, inputs)?;
    let g = match fillet_geom {
        Some(g) => g,
        None => s.first_fillet_geom()?,
    };
    let Some(surface) = pseudo.geom_mut(g)?.fillet_surface_mut(None)? else {
        return Err(Failure::new(
            OP,
            BlendFailure::Defect {
                why: "the fillet geometry has no surface though the exact build that just \
                      succeeded stored one in it",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error());
    };
    round.recertify(k, surface)?;
    surface.set_exact_round(Some(round));
    Ok(())
}

/// `m_pFSG->GetFilletSurfaceGeneratorType()`: the solver's surface generator's type, `None`
/// with no generator (read only by the line, circle and point arms; a classified round has
/// one).
fn generator_type(ops: &dyn FilletSolverOps) -> Option<FilletSurfaceGeneratorType> {
    ops.solver()
        .fsg
        .as_ref()
        .map(crate::blend::fillet_solver::p1::FilletSurfaceGenerator::fillet_surface_generator_type)
}

/// [`calc_exact_fillet_geom`]'s build by the class (`CalcExactFilletGeom`), without the
/// definition kept.
#[allow(clippy::too_many_arguments)]
fn exact_fillet_geom_of_class(
    ops: &mut dyn FilletSolverOps,
    k: &Kernel,
    b: &Brep,
    pseudo: &mut FilletBrep,
    blend: &ExactBlend,
    tsects: &[TsectPnt],
    fillet_geom: Option<FilletGeomId>,
    recalc: bool,
) -> Result<bool> {
    use crate::blend::fillet_solver::p2::eval_offset;
    let (Some(first), Some(last)) = (tsects.first(), tsects.last()) else {
        return Ok(false);
    };
    let conic = generator_type(ops) == Some(FilletSurfaceGeneratorType::Conic);
    if conic {
        // Setbacks along the faces and along their section rays coincide when both supports
        // are straight in the section plane: two planes on a line, and on a circle a plane
        // with a cylinder or a cone around the circle's axis (#15243). On a circle a sphere
        // about a point of the axis bends in the section (its meridian), but its section is
        // still exact all along the edge: where the preparation's offsets are those whose feet
        // are the sizes asked along its curve (`chamfer_section`, `chamfer_on_curves`), the
        // conic from rail to rail, tangent to each face at its foot, is the one asked there
        // too. Offsets read on the straight section (a chain that keeps its straight sections)
        // would make another conic: those keep the gate as it was.
        let supports = blend.faces.map(|face| face.kind);
        let straight = matches!(
            (blend.spine, supports),
            (BlendSpine::Line, [QuadricKind::Plane, QuadricKind::Plane])
                | (
                    BlendSpine::Circle,
                    [
                        QuadricKind::Plane,
                        QuadricKind::Cylinder | QuadricKind::Cone
                    ] | [
                        QuadricKind::Cylinder | QuadricKind::Cone,
                        QuadricKind::Plane
                    ]
                )
        );
        let on_a_turn = |kind: QuadricKind| {
            matches!(
                kind,
                QuadricKind::Plane
                    | QuadricKind::Cylinder
                    | QuadricKind::Cone
                    | QuadricKind::Sphere
            )
        };
        let on_curves = blend.spine == BlendSpine::Circle
            && supports.contains(&QuadricKind::Sphere)
            && supports.iter().all(|&kind| on_a_turn(kind))
            && ops.solver().chamfer_on_curves;
        let supported = straight || on_curves;
        if !supported {
            return Ok(false);
        }
    }
    match blend.spine {
        BlendSpine::Line => {
            let generator = generator_type(ops).ok_or_else(|| {
                SolidError::blend(OP, BlendFailure::InputMissing(BlendInput::SurfaceGenerator))
            })?;
            if generator != FilletSurfaceGeneratorType::Circular
                && generator != FilletSurfaceGeneratorType::Linear
                && !conic
            {
                return Ok(false);
            }
            // the trace's ends at one centre (the corners at its ends take the whole edge):
            // there is no cylinder along it, and the trace's handling of such a round stands
            let mut c = [Point3::ZERO; 2];
            for (ci, t) in c.iter_mut().zip([first, last]) {
                ops.setup_offset_values(t, None)?;
                *ci = eval_offset(k, ops.solver_mut(), 0, t.uv_pos(SrfIndex::First))?;
            }
            if c[0].distance(c[1]) <= EFF_ZERO_SQRT * 1.0_f64.max(blend.radius) {
                return Ok(false);
            }
            if generator == FilletSurfaceGeneratorType::Linear || conic {
                // a two-offset blend on a straight spine: its rails are lines along the spine, so
                // the section from rail to rail sweeps a plane, built exactly from the
                // stations at the trace's ends and run on as far as the round's cylinder
                // (#22797: no trace, whose domains end short of a mitre past a short edge)
                return FilletSolver::calc_line_spine_two_offset_geom(
                    ops,
                    k,
                    b,
                    pseudo,
                    blend,
                    tsects,
                    fillet_geom,
                );
            }
            FilletSolver::calc_line_spine_fillet_geom(
                ops,
                k,
                b,
                pseudo,
                blend,
                tsects,
                fillet_geom,
            )?;
            Ok(true)
        }
        BlendSpine::Circle => {
            // not the fork: a linear section's revolution stays behind WR-421's flag
            if generator_type(ops).ok_or_else(|| {
                SolidError::blend(OP, BlendFailure::InputMissing(BlendInput::SurfaceGenerator))
            })? == FilletSurfaceGeneratorType::Linear
                && !k.fixes.fillet_chamfer_cone_on_arc
            {
                return Ok(false);
            }
            FilletSolver::calc_circle_spine_fillet_geom(
                ops,
                k,
                b,
                pseudo,
                blend,
                tsects,
                fillet_geom,
            )?;
            Ok(true)
        }
        BlendSpine::Point => {
            // A point class describes the rolling ball, not a straight section between
            // its contacts. The spherical builders cannot construct that chamfer.
            if generator_type(ops).ok_or_else(|| {
                SolidError::blend(OP, BlendFailure::InputMissing(BlendInput::SurfaceGenerator))
            })? != FilletSurfaceGeneratorType::Circular
            {
                return Ok(false);
            }
            // (solidcore #2403) one face's offset collapsed onto a line or circle, the other a
            // surface: the ball touches the one along a circle and the other at a point, and
            // its piece is the ball's triangle, rebuilt on a recalc from its new ends
            let collapsed =
                |q: &BlendQuadric| matches!(q.kind, QuadricKind::Line | QuadricKind::Circle);
            if collapsed(&blend.offsets[0]) != collapsed(&blend.offsets[1]) {
                // (solidcore #2652) a face of no natural quadric: the ball's piece only where
                // its geometry says so, its contact arc's axis then the collapsed offset's
                let mut blend = *blend;
                if let Some(ring) = blend.faces.iter().position(|f| f.kind == QuadricKind::None) {
                    let Some(axis) = ball_on_face_along_arc(ops, k, &blend, ring, tsects)? else {
                        return Ok(false);
                    };
                    if let Some(o) = blend.offsets.get_mut(ring) {
                        o.dir = axis;
                    }
                }
                FilletSolver::calc_ball_triangle_fillet_geom(
                    ops,
                    k,
                    pseudo,
                    &blend,
                    tsects,
                    fillet_geom,
                )?;
                return Ok(true);
            }
            if recalc {
                return Ok(false);
            }
            FilletSolver::calc_sphere_fillet_geom(
                ops,
                k,
                b,
                pseudo,
                tsects,
                fillet_geom,
                Some(blend.point),
            )?;
            Ok(true)
        }
        // tangency-labs/smlib@0061c41 (conic) and 1b5f1e7 (conic pair): the exact
        // rational surface of the ball's arcs
        BlendSpine::Conic | BlendSpine::ConicPair => {
            spine_geom::calc_rational_spine_fillet_geom(
                ops,
                k,
                b,
                pseudo,
                blend,
                tsects,
                fillet_geom,
            )?;
            Ok(true)
        }
        // tangency-labs/smlib@dda3b5d: faces touching at one point, exact on their nodal
        // quartic
        BlendSpine::NodalQuartic => {
            // A round that runs into the node ends there tangentially: its contacts merge,
            // the end event of the trace (the tangent end), which takes the traced round
            // only. Such a round is traced until that event takes the exact one.
            let tol = b.tolerance();
            for t in [first, last] {
                ops.setup_offset_values(t, None)?;
                let centre = eval_offset(k, ops.solver_mut(), 0, t.uv_pos(SrfIndex::First))?;
                if centre.distance(blend.point) <= tol {
                    return Ok(false);
                }
            }
            spine_geom::calc_rational_spine_fillet_geom(
                ops,
                k,
                b,
                pseudo,
                blend,
                tsects,
                fillet_geom,
            )?;
            Ok(true)
        }
        BlendSpine::Traced => Ok(false),
    }
}
