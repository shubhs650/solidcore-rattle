// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The blend corner's Ball: `n >= 3` constant rounds of one radius `r` and one convexity
//! at a vertex of `n` faces that one ball touches (three faces each a plane or a natural
//! quadric: a sphere, a cylinder or a cone; or four or more planes whose offsets by `r`
//! meet in one point) end on great circles of that ball, and the corner's faces are the
//! ball's spherical n-gon between the contacts, fanned from contact 0 into `n - 2`
//! triangles, each one rational patch exactly on the sphere, G1 to every round.
//!
//! Upstream: none (pinned SMLib builds such a vertex as a 3x3 corner's Coons patch). The
//! fork's `source/SMLib/src/SmBlendCornerBall.cpp`, `source/SMLib/inc/SmBlendCorner.h`
//! (tangency-labs/smlib 79d4763, a6243fa, f8e6709, 4241a1b; smlib#79 step 4c; the curved
//! faces 7048946, smlib#110; four or more rounds 278bf77, smlib#125, merged at 18e96f1). From the fork's file head: the ball of
//! radius `r` touching the three faces `F_i` is centred at `C`, where the faces' offsets by
//! `r` meet on the side the rounds' balls roll (the triple offset point); it touches `F_i`
//! at `P_i = C - s_i r n_i`, `n_i` the offset's normal at `C`. The round between `F_i` and
//! `F_j` ends on its section through `C`, from `P_i` to `P_j`, in the plane of `n_i` and
//! `n_j` whatever the faces: all three end sections are great circles of the sphere about
//! `C`. Where two faces or more are planes, `C` is in closed form (the offset planes' line
//! meets the third offset); otherwise Newton's method, the root taken only where a
//! Krawczyk test proves it the one root within rounding of the part's size.
//!
//! | Rust                         | Fork                                                  |
//! |------------------------------|-------------------------------------------------------|
//! | [`BallCorner`]               | `SmBlendCorner`'s `m_vBallSurfaces`, `m_vBallLoops`, `m_vBall3d`, `m_vBallUV`, `m_vBallOrients` |
//! | [`BallSolvers`]              | `SmFilletExecutive::GetFilletSolverOfEdgeuse` and the solvers' queries |
//! | [`classify_ball`]            | `SmBlendCorner::ClassifyBall`                         |
//! | [`place_ball_contacts`]      | `SmBlendCorner::PlaceBallContacts` (`CalcCornerVertGeom`'s Ball part) |
//! | [`ball_corner_edge_geom`]    | `SmBlendCorner::BuildBallSurface` (`CalcCornerEdgeGeom`'s Ball part) |
//! | [`create_ball_patch`]        | `SmBlendCorner::CreateBallPatch`                      |
//! | [`ball_triangle_face`]       | — (not the fork's: the one-patch corner for a caller that knows the ball) |
//! | `ball_centre` (private)      | `SmBlendCorner::BallCentre`                           |
//! | `ball_face_quadric` (private) | `sm_BallFaceQuadric`                                 |
//! | `BallImplicit`, `ball_inverse`, `ball_certified_root` (private) | `SmBallImplicit`, `sm_BallInverse`, `sm_BallCertifiedRoot` |
//! | `ball_triangle_patch` (private) | `sm_BallTrianglePatch`                             |
//! | `ring_faces` (private)       | `sm_BallRingFaces`                                    |
//! | `planes_meet` (private)      | `sm_BallPlanesMeet`                                   |
//! | `BallPoly`, `choose`, `times`, `sum` (private) | `SmBallPoly`, `sm_Choose`, `sm_BallTimes`, `sm_BallSum` |
//! | `MakeBallTopology`           | `FilletCorner::make_ball_topology` (`fillet_corner::topology`) |
//!
//! Deviations: the face is, as the fork's f8e6709 makes it, an
//! [`crate::surface::ball_patch::BallPatch`] (`SmBallPatch`): the rational patch carrying
//! its sphere as its definition (its own type, exact offset and database IO). The patch
//! and its loop are kept in [`BallCorner`] from the edge geometry until the patch takes them.
//! The patch also keeps its corner
//! definition (#2357, not the fork's): its sphere and its loop, certified on it
//! ([`crate::surface::procedural_blend::corner::BallDefinition`]). The fork's
//! `SmFilletExecutive::IsSetBackVertex` is the caller's `set_back` argument (WR-697). No
//! recursion; the certified root's Newton
//! loop is bounded at 50 steps, as the fork's.
pub(crate) use ::solidcore_blend1::blend::blend_corner::ball::*;
pub(crate) use ::solidcore_blend2::blend::blend_corner::ball::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_corner::BlendCornerEvent;
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_corner::p1::nurbs_curve;
use crate::blend::fillet_corner::p3::{CornerPatchEnv, FilletCorner};
use crate::blend::fillet_custom_solver::{offset_local_point_solve, offset_natural_uv_domain};
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletEdgeType, FilletSolverId};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverType, FilletSurfaceGeneratorType};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::krawczyk::{contraction, k_operator};
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::KnotType;
use crate::nurbs::b_spline_surface::p1::{BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::ball_patch::BallPatch;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{vertex, Brep, EdgeuseId, FaceId, VertexId};

/// The solvers as the Ball reads them.
pub trait BallSolvers {
    /// `GetFilletSolverOfEdgeuse(eu)`: the solver of a blended edge use, `None` where it
    /// has none.
    ///
    /// # Errors
    ///
    /// Where the lookup is not available.
    fn solver_of_edgeuse(&self, eu: EdgeuseId) -> Result<Option<FilletSolverId>>;
    /// The solver `id`.
    ///
    /// # Errors
    ///
    /// Where it is not live.
    fn solver(&self, id: FilletSolverId) -> Result<&FilletSolver>;
    /// `GetSolverType()` of the solver `id`.
    ///
    /// # Errors
    ///
    /// Where it is not live.
    fn solver_type(&self, id: FilletSolverId) -> Result<FilletSolverType>;
    /// `OffsetRadiiCanChange()` of the solver `id`.
    ///
    /// # Errors
    ///
    /// Where it is not live.
    fn offset_radii_can_change(&self, id: FilletSolverId) -> Result<bool>;
}

/// `GetFilletSolverOfEdgeuse(pEU)`, else of its mate.
pub fn solver_of_edgeuse_or_mate(
    b: &Brep,
    eu: EdgeuseId,
    solvers: &dyn BallSolvers,
) -> Result<Option<FilletSolverId>> {
    if let Some(id) = solvers.solver_of_edgeuse(eu)? {
        return Ok(Some(id));
    }
    match eu1::mate(b, eu)? {
        Some(mate) => solvers.solver_of_edgeuse(mate),
        None => Ok(None),
    }
}

/// `SmBlendCorner::ClassifyBall` (the fork's 79d4763, a6243fa, 7048946, 278bf77): whether
/// the filleted `vertex` is a Ball. Every edge there is blended (`n >= 3` solver edge uses,
/// `all_eus` the corner's ring of `n`), each a constant circular round of the same radius
/// (within the rounds' least tolerance), all convex or all concave, the `n` faces
/// distinct: for three, each a plane or a natural quadric (a cylinder or sphere wider than
/// the ball); for four or more, all planes or all spheres whose offsets pass through the
/// point where the first three offsets meet, within the tolerance. The first
/// three faces' normals at the vertex are independent, and the vertex is not set back
/// (`set_back`, the fork's `IsSetBackVertex`). [`BlendCornerEvent::Ball`] where it is, else
/// [`BlendCornerEvent::None`] (the corner hierarchy builds it).
///
/// # Errors
///
/// [`SolidError::null_pointer`] for a missing edge or face surface the fork
/// dereferences (`NER`); those of the solver lookups, the convexity test and the
/// quadric recognition.
pub fn classify_ball(
    k: &Kernel,
    b: &mut Brep,
    vertex: VertexId,
    solver_eus: &[EdgeuseId],
    all_eus: &[EdgeuseId],
    set_back: bool,
    solvers: &dyn BallSolvers,
) -> Result<BlendCornerEvent> {
    let none = Ok(BlendCornerEvent::None);
    let n = all_eus.len();
    if n < 3 || solver_eus.len() != n || set_back {
        return none;
    }

    // constant circular rounds of one radius, of one convexity
    let mut radius = -1.0;
    let mut tol = BIG_DOUBLE;
    let mut concave0 = false;
    let mut ids = Vec::new();
    for (ii, &eu) in all_eus.iter().enumerate() {
        let Some(id) = solver_of_edgeuse_or_mate(b, eu, solvers)? else {
            return none;
        };
        ids.push(id);
        let fs = solvers.solver(id)?;
        // `GetSurface(rail)->GetOffsetDistance()`, absolute, of the two rails just found
        let (Some(fsg), Some(s0), Some(s1)) = (fs.fsg.as_ref(), fs.surface(0)?, fs.surface(1)?)
        else {
            return none;
        };
        if fsg.fillet_surface_generator_type() != FilletSurfaceGeneratorType::Circular
            || solvers.solver_type(id)? != FilletSolverType::ConstRadius
            || solvers.offset_radii_can_change(id)?
        {
            return none;
        }
        tol = min(tol, fs.approx_tol_3d);
        let r0 = s0.surface.offset_distance().abs();
        let r1 = s1.surface.offset_distance().abs();
        if (r0 - r1).abs() > tol || (radius >= 0.0 && (r0 - radius).abs() > tol) {
            return none;
        }
        radius = r0;
        let e = eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, eu))?;
        let concave = is_concave_edge(k, b, e)?;
        if ii == 0 {
            concave0 = concave;
        } else if concave != concave0 {
            return none;
        }
    }
    // !(radius > tol), NaN included
    if radius.partial_cmp(&tol) != Some(std::cmp::Ordering::Greater) {
        return none;
    }

    // n distinct faces: for three, each a plane or a natural quadric (a cylinder or sphere
    // wider than the ball); for four or more, planes or spheres; the first three's normals at the
    // vertex independent
    let faces = ring_faces(b, all_eus)?;
    let at = vertex::point(b, vertex)?;
    let mut normals = vec![Vec3::default(); n];
    let mut spheres = Vec::new();
    for (ii, (face, normal)) in faces.iter().zip(normals.iter_mut()).enumerate() {
        let Some(face) = *face else {
            return none;
        };
        if faces.iter().take(ii).any(|f| *f == Some(face)) {
            return none;
        }
        let quadric = ball_face_quadric(k, b, face, tol)?;
        if quadric.kind == QuadricKind::None {
            return none;
        }
        if n > 3 {
            match quadric.kind {
                QuadricKind::Sphere => spheres.push(quadric),
                QuadricKind::Plane => (),
                _ => return none,
            }
        }
        let Ok(n) = quadric.normal(at).unitize() else {
            return none; // a cone's apex
        };
        *normal = n;
        if matches!(quadric.kind, QuadricKind::Sphere | QuadricKind::Cylinder)
            && quadric.radius.partial_cmp(&(radius + tol)) != Some(std::cmp::Ordering::Greater)
        {
            return none; // a ball as wide as the cylinder or sphere: its offset is its axis or centre
        }
    }
    let (Some(&n0), Some(&n1), Some(&n2)) = (normals.first(), normals.get(1), normals.get(2))
    else {
        return none;
    };
    if n0.dot(n1.cross(n2)).abs() <= EFF_ZERO_SQRT {
        return none;
    }
    if n > 3 {
        if !spheres.is_empty() && spheres.len() != n {
            return none;
        }
        // The offset of each support comes from its own round, including its direction.
        let mut on = Vec::with_capacity(n);
        let mut off_normal = Vec::with_capacity(n);
        for (i, (&id, face)) in ids.iter().zip(faces.iter()).enumerate() {
            let fs = solvers.solver(id)?;
            let rail = fs.find_index_of_rail_on_face(b, *face)?;
            // both rails' offset surfaces were found above, for every round
            let (Some(s0), Some(s1)) = (fs.surface(0)?, fs.surface(1)?) else {
                return none;
            };
            let off = match rail {
                0 => &s0.surface,
                1 => &s1.surface,
                _ => return none,
            };
            let uv = off.surface.natural_uv_domain().evaluate(0.5, 0.5);
            if let Some(sphere) = spheres.get_mut(i) {
                k.check_cancelled(OP_CLASSIFY)?;
                let foot = off.surface.base_surface().evaluate_point(k, uv)?;
                let dist = off
                    .surface
                    .signed_offset_along(k, uv, sphere.normal(foot))?;
                let offset = sphere.offset(dist, tol);
                if offset.kind != sphere.kind || offset.side != sphere.side {
                    return none;
                }
                *sphere = offset;
                continue;
            }
            on.push(off.surface.evaluate_point(k, uv)?);
            off_normal.push(
                off.surface
                    .evaluate_normal(k, uv, Side::Left, Side::Left)?
                    .unitize()?,
            );
        }
        if !spheres.is_empty() {
            return if spherical_offsets_meet(k, b, at, &faces, &spheres, tol)? {
                Ok(BlendCornerEvent::Ball)
            } else {
                none
            };
        }
        let (Some(&o0), Some(&o1), Some(&o2), Some(&m0), Some(&m1), Some(&m2)) = (
            on.first(),
            on.get(1),
            on.get(2),
            off_normal.first(),
            off_normal.get(1),
            off_normal.get(2),
        ) else {
            return none;
        };
        let c = planes_meet(&[o0, o1, o2], &[m0, m1, m2])?;
        for (m, o) in off_normal.iter().zip(on.iter()).skip(3) {
            if m.dot(c - *o).abs() > tol {
                return none; // no common ball: a Setback
            }
        }
    }
    Ok(BlendCornerEvent::Ball)
}

/// `SmBlendCorner::BallCentre` (the fork's 4241a1b, 7048946, 278bf77): the ball's centre,
/// where the first three faces' offsets by the radius meet (in closed form where two or
/// three are planes, else the certified root), held for four or more supports to the others'
/// offsets; its radius and the contacts `P_i` with the `n` faces; checked to be the ball of
/// round 0's section at vertex 0 and the contacts to be the corner's vertices.
fn ball_centre(
    k: &Kernel,
    target: &Brep,
    pseudo: &FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn BallSolvers,
) -> Result<(Point3, f64, Vec<Point3>)> {
    let all_eus = corner
        .all_eus
        .as_deref()
        .ok_or_else(|| bad_input(OP_CENTRE, CornerInput::RingNotSet, None))?;
    let n = all_eus.len();
    let (true, Some(&v0), Some(&e0)) = (
        n >= 3 && corner.vertices.len() == n && corner.edges.len() == n,
        corner.vertices.first(),
        corner.edges.first(),
    ) else {
        return Err(bad_input(OP_CENTRE, CornerInput::TopologyMismatch, None));
    };
    let tol = corner.approx_tol_3d;

    // a ball of the rounds at the contacts: round 0's offset surfaces at vertex 0
    let section0 = eu1::primary_edgeuse(pseudo.brep(), e0)?.ok_or_else(|| {
        bad_setup(
            OP_CENTRE,
            FilletSetUp::PrimaryEdgeUse,
            Some(EntityRef::Edge(e0)),
        )
    })?;
    let g0 = pseudo
        .fillet_edgeuse(section0)?
        .fillet_geom()
        .ok_or_else(|| {
            bad_setup(
                OP_CENTRE,
                FilletSetUp::CrossSectionGeom,
                Some(EntityRef::Edgeuse(section0)),
            )
        })?;
    let vu = pseudo
        .vu_at_rail_end(v0, Some(g0), None, None)?
        .ok_or_else(|| {
            bad_setup(
                OP_CENTRE,
                FilletSetUp::RailEndVertexUse,
                Some(EntityRef::Vertex(v0)),
            )
        })?;
    let tsect = pseudo.fillet_vertexuse(vu)?.tsect_pnt().clone();
    let solver_id = pseudo.geom(g0)?.fillet_solver().ok_or_else(|| {
        solver_input(
            OP_CENTRE,
            SolverFailure::FilletGeomWithoutSolver { fillet_geom: g0 },
            None,
        )
    })?;
    let solver = solvers.solver(solver_id)?;
    let mut on = [Point3::default(); 2];
    for (p, side) in on.iter_mut().zip([SrfIndex::First, SrfIndex::Second]) {
        let rail = usize::from(side == SrfIndex::Second);
        let offset = pseudo
            .geom(g0)?
            .offset_surface(rail, Some(solver))?
            .ok_or_else(|| bad_setup(OP_CENTRE, FilletSetUp::RailOffsetSurface, None))?;
        *p = offset.surface.evaluate_point(k, tsect.uv_pos(side))?;
    }
    if on[0].distance(on[1]) > tol {
        return Err(unbuildable(OP_CENTRE, CornerStep::RoundSectionOffsetsApart));
    }
    let ball = on[0];
    let radius = pseudo
        .geom(g0)?
        .offset_surface(0, Some(solver))?
        .ok_or_else(|| bad_setup(OP_CENTRE, FilletSetUp::RailOffsetSurface, None))?
        .surface
        .offset_distance()
        .abs();

    // each face's quadric offset by r on the ball's side (the side of it the rounds' ball is
    // on, seen from vertex i, the contact on it)
    let faces = ring_faces(target, all_eus)?;
    let vertices = corner.vertices.as_slice();
    let mut offsets = vec![BlendQuadric::default(); n];
    let mut side = vec![0.0; n];
    let mut planes = 0usize; // of the first three
    let mut face_ids = Vec::new();
    for (ii, ((face, &v), (offset, sd))) in faces
        .iter()
        .zip(vertices.iter())
        .zip(offsets.iter_mut().zip(side.iter_mut()))
        .enumerate()
    {
        let face = face.ok_or_else(|| {
            solver_input(
                OP_CENTRE,
                SolverFailure::EdgeUseWithoutFace,
                all_eus.get(ii).copied().map(EntityRef::Edgeuse),
            )
        })?;
        face_ids.push(face);
        let quadric = ball_face_quadric(k, target, face, tol)?;
        if quadric.kind == QuadricKind::None {
            return Err(bad_input(
                OP_CENTRE,
                CornerInput::FaceNotAsClassified,
                Some(EntityRef::Face(face)),
            ));
        }
        let on = pseudo.vertex_point(v)?;
        *sd = if quadric.normal(on).dot(ball - on) >= 0.0 {
            1.0
        } else {
            -1.0
        };
        *offset = quadric.offset(*sd * radius, tol);
        if offset.kind != quadric.kind || offset.side != quadric.side {
            return Err(bad_input(
                OP_CENTRE,
                CornerInput::FaceNotAsClassified,
                Some(EntityRef::Face(face)),
            ));
        }
        if ii < 3 && offset.kind == QuadricKind::Plane {
            planes += 1;
        }
        if ii >= 3 && !matches!(offset.kind, QuadricKind::Plane | QuadricKind::Sphere) {
            return Err(bad_input(
                OP_CENTRE,
                CornerInput::FaceNotAsClassified,
                Some(EntityRef::Face(face)),
            ));
        }
    }

    // C: where the first three offsets meet, about the rounds' ball (each quadric's implicit
    // form there)
    let first3 = offsets.iter().take(3);
    let planes_first = first3
        .clone()
        .filter(|o| o.kind == QuadricKind::Plane)
        .chain(first3.filter(|o| o.kind != QuadricKind::Plane)); // the planes first
    let mut f = [BallImplicit::default(); 3];
    for (fi, o) in f.iter_mut().zip(planes_first) {
        *fi = BallImplicit::new(o, ball);
    }
    let [f0, f1, f2] = f;
    let mut x = [0.0; 3];
    let mut certified = None;
    if planes >= 2 {
        // the two offset planes' line, n_0 . x = -c_0 / 2 and n_1 . x = -c_1 / 2 (2 b = n)
        let n0 = Vec3::new(2.0 * f0.b[0], 2.0 * f0.b[1], 2.0 * f0.b[2]);
        let n1 = Vec3::new(2.0 * f1.b[0], 2.0 * f1.b[1], 2.0 * f1.b[2]);
        let dv = n0.cross(n1);
        let dd = dv.dot(dv);
        if dd <= EFF_ZERO {
            return Err(unbuildable(
                OP_CENTRE,
                CornerStep::BallOffsetPlanesDegenerate,
            ));
        }
        // its point nearest the origin: (h_0 (n_1 x d) + h_1 (d x n_0)) / |d|^2, h_i = -c_i
        let p0v = (n1.cross(dv) * (-f0.c) + dv.cross(n0) * (-f1.c)) * (1.0 / dd);
        let p0 = [p0v.x, p0v.y, p0v.z];
        let d = [dv.x, dv.y, dv.z];
        if planes == 3 {
            // the third plane: n_2 . (p0 + t d) = -c_2
            let den = 2.0 * (f2.b[0] * d[0] + f2.b[1] * d[1] + f2.b[2] * d[2]);
            if den.abs() <= EFF_ZERO {
                return Err(unbuildable(
                    OP_CENTRE,
                    CornerStep::BallOffsetPlanesDegenerate,
                ));
            }
            let t = -f2.value(&p0).0 / den;
            for ((xk, pk), dk) in x.iter_mut().zip(p0.iter()).zip(d.iter()) {
                *xk = pk + t * dk;
            }
        } else {
            // the quadric along the line: q2 t^2 + 2 q1 t + q0 = 0, the root nearest the
            // rounds' ball
            let mut qa = 0.0;
            let mut qb = 0.0;
            for ((row, dk), bk) in f2.a.iter().zip(d.iter()).zip(f2.b.iter()) {
                let mut ad = 0.0;
                let mut ap = 0.0;
                for ((akm, dm), pm) in row.iter().zip(d.iter()).zip(p0.iter()) {
                    ad += akm * dm;
                    ap += akm * pm;
                }
                qa += dk * ad;
                qb += dk * (ap + bk);
            }
            let qc = f2.value(&p0).0;
            let disc = qb * qb - qa * qc;
            if disc < 0.0 || (qa.abs() <= EFF_ZERO * dd && qb.abs() <= EFF_ZERO * dd) {
                // the rounds' ball is on all three offsets, so the line meets the quadric
                // but for rounding: where the line is tangent to the offset, or in it,
                // the computed discriminant can fall below zero
                return Err(SolidError::blend(
                    OP_CENTRE,
                    BlendFailure::CornerUnbuildable(CornerStep::BallCentreLineMissesOffset),
                ));
            }
            let mut roots = [0.0; 2];
            let count;
            if qa.abs() <= EFF_ZERO * dd {
                roots[0] = -qc / (2.0 * qb);
                count = 1;
            } else {
                // without cancellation: q = -(b + sign(b) sqrt(disc)), t = q / a and c / q
                let sign = if qb >= 0.0 { 1.0 } else { -1.0 };
                let q = -(qb + sign * disc.sqrt());
                roots[0] = q / qa;
                if q == 0.0 {
                    count = 1;
                } else {
                    roots[1] = qc / q;
                    count = 2;
                }
            }
            // the root nearest the origin (the rounds' ball): |p0 + t d|, p0 square to d
            let mut best = roots[0];
            for &t in roots.iter().take(count).skip(1) {
                if t.abs() < best.abs() {
                    best = t;
                }
            }
            for ((xk, pk), dk) in x.iter_mut().zip(p0.iter()).zip(d.iter()) {
                *xk = pk + best * dk;
            }
        }
    } else {
        // no closed form: the root certified within rounding of the part's size
        let half = ball_root_half(k, target, face_ids.iter().take(3).copied())?;
        k.work_counters.add_ball_certified_root();
        let (root, proved) = ball_certified_root(&f, half);
        if !proved {
            // classify_ball checked the normals' independence at the vertex, not at the
            // ball, and only to EFF_ZERO_SQRT: nearly dependent normals leave the box too
            // small for the proof, though a root is there
            return Err(SolidError::blend(
                OP_CENTRE,
                BlendFailure::CornerUnbuildable(CornerStep::BallCentreNotProved),
            ));
        }
        x = root;
        certified = (n > 3).then(|| ball_root_box(root, half));
    }
    let centre = Point3::new(ball.x + x[0], ball.y + x[1], ball.z + x[2]);
    if centre.distance(ball) > tol {
        return Err(unbuildable(OP_CENTRE, CornerStep::BallCentreOffRound));
    }
    // Four or more supports: the other offsets also pass through this centre.
    for o in offsets.iter().skip(3) {
        if o.kind == QuadricKind::Sphere {
            k.check_cancelled(OP_CENTRE)?;
            let Some([x, y, z]) = certified else {
                return Err(unbuildable(OP_CENTRE, CornerStep::BallCentreNotProved));
            };
            // The coordinates written to the result are also subject to the gap bound.
            let bounds = [
                x.hull(Ivl::from(centre.x) - Ivl::from(ball.x)),
                y.hull(Ivl::from(centre.y) - Ivl::from(ball.y)),
                z.hull(Ivl::from(centre.z) - Ivl::from(ball.z)),
            ];
            if !sphere_offset_contains_root(o, ball, bounds, tol) {
                return Err(unbuildable(OP_CENTRE, CornerStep::BallContactOffOffset));
            }
            continue;
        }
        let fo = BallImplicit::new(o, centre);
        let x0 = [0.0; 3];
        let dn = 2.0 * (fo.b[0] * fo.b[0] + fo.b[1] * fo.b[1] + fo.b[2] * fo.b[2]).sqrt();
        if dn.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
            || fo.value(&x0).0.abs() > tol * dn
        {
            return Err(unbuildable(OP_CENTRE, CornerStep::BallPlaneOffCentre));
        }
    }
    // the contacts: the centre moved back along the offset's normal there (the face's at the
    // contact)
    let mut contacts = vec![Point3::default(); n];
    for (((&v, contact), o), &s) in vertices
        .iter()
        .zip(contacts.iter_mut())
        .zip(offsets.iter())
        .zip(side.iter())
    {
        let n = o.normal(centre).unitize()?;
        *contact = centre - n * (s * radius);
        if contact.distance(pseudo.vertex_point(v)?) > tol {
            return Err(unbuildable(OP_CENTRE, CornerStep::BallContactOffVertex));
        }
    }
    Ok((centre, radius, contacts))
}

/// `SmBlendCorner::PlaceBallContacts` (the fork's 4241a1b; `CalcCornerVertGeom` runs it
/// after the base's vertex geometry on a Ball): the contacts as they are in closed form,
/// not as the rails' crossings were solved. Each vertex is set at its contact, and each
/// round's section there (the tsect point of each vertex use of a round's rail, which the
/// round's trace ends on) at the ball's centre on both its offset surfaces, so the exact
/// round runs its span to that section and its end circle is the ball's.
///
/// # Errors
///
/// `SM_ERR` where the corner is not as the Ball topology made it, the ball's centre does
/// not hold, or a section's offset point cannot be solved onto the centre;
/// [`SolidError::null_pointer`] for missing topology or geometry the fork dereferences;
/// those of the evaluations and the point solves.
pub fn place_ball_contacts(
    k: &Kernel,
    target: &Brep,
    pseudo: &mut FilletBrep,
    corner: &FilletCorner,
    solvers: &dyn BallSolvers,
) -> Result<()> {
    let (centre, _radius, contacts) = ball_centre(k, target, pseudo, corner, solvers)?;
    let tol = corner.approx_tol_3d;
    for (&fv, &contact) in corner.vertices.iter().zip(contacts.iter()) {
        pseudo.set_vertex_point(fv, contact)?;
        // every round's section there: the tsect point of each vertexuse of a round's rail
        for vu in vertex::vertexuses(pseudo.brep(), fv)? {
            let Some(eu) = eu1::vertexuse_edgeuse(pseudo.brep(), vu)? else {
                continue;
            };
            let Some(g) = pseudo.fillet_edgeuse(eu)?.fillet_geom() else {
                continue;
            };
            let e = pseudo
                .brep()
                .edgeuse(eu)?
                .edge
                .ok_or_else(|| edge_use_without_edge(OP_PLACE, eu))?;
            if pseudo.fillet_edge(e)?.fillet_edge_type() != FilletEdgeType::Rail {
                continue;
            }
            let solver_id = pseudo.geom(g)?.fillet_solver().ok_or_else(|| {
                solver_input(
                    OP_PLACE,
                    SolverFailure::FilletGeomWithoutSolver { fillet_geom: g },
                    None,
                )
            })?;
            let solver = solvers.solver(solver_id)?;
            for side in [SrfIndex::First, SrfIndex::Second] {
                let rail = usize::from(side == SrfIndex::Second);
                let guess = pseudo.fillet_vertexuse(vu)?.tsect_pnt().uv_pos(side);
                let offset = pseudo
                    .geom(g)?
                    .offset_surface(rail, Some(solver))?
                    .ok_or_else(|| bad_setup(OP_PLACE, FilletSetUp::RailOffsetSurface, None))?;
                let domain = offset_natural_uv_domain(offset);
                let solved = offset_local_point_solve(k, offset, &domain, centre, guess)?;
                let Some((uv, _)) = solved else {
                    return Err(unbuildable(OP_PLACE, CornerStep::BallContactFootNotFound));
                };
                let at = offset.surface.evaluate_point(k, uv)?;
                if at.distance(centre) > tol {
                    return Err(unbuildable(OP_PLACE, CornerStep::BallContactOffOffset));
                }
                *pseudo
                    .fillet_vertexuse_mut(vu)?
                    .tsect_pnt_mut()
                    .uv_pos_mut(side) = uv;
            }
        }
    }
    Ok(())
}

/// `SmBlendCorner::BuildBallSurface` (the fork's 79d4763, a6243fa, f8e6709, 278bf77; run by
/// `CalcCornerEdgeGeom` on a Ball before the edges' own kinds compute their curves): the
/// sphere's n-gon between the rounds' end sections, fanned from contact 0 into the `n - 2`
/// triangles `(0, k, k + 1)`, each one rational patch on the ball's sphere with the pole at
/// contact 0 and its normal out of the material (towards the centre where the rounds add
/// material, away from it where they remove it), its corners at the contacts, and its loop
/// (its natural boundary, the pole left out: round `k`'s section, and through the pole
/// round 0's and round `n - 1`'s sections for the first and last triangles, else the great
/// circles from contact 0 that the neighbouring patches share), kept in
/// [`FilletCorner::ball`].
///
/// # Errors
///
/// `SM_ERR` where the corner is not as the Ball topology made it, the ball does not hold,
/// the patch's corners are not the corner's vertices, or its loop is other than three
/// curves; [`SolidError::null_pointer`] for missing topology or geometry the fork
/// dereferences; those of the evaluations, the convexity test and the patch.
pub fn ball_corner_edge_geom(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
    solvers: &dyn BallSolvers,
) -> Result<()> {
    let Some(slot) = corner.ball.as_mut() else {
        return Err(bad_input(OP_BUILD, CornerInput::EventNotSet, None));
    };
    slot.delete_surface();
    let (centre, radius, contacts) = ball_centre(k, target, pseudo, corner, solvers)?;
    let tol = corner.approx_tol_3d;

    // The face's normal is its surface's (SmBrep::OrientTrimmedSurfaces turns a face the
    // other way by swapping its surface's parameters): out of the material, towards the
    // centre where the rounds add material (concave), away from it where they remove it.
    let first = corner
        .all_eus
        .as_deref()
        .and_then(<[EdgeuseId]>::first)
        .copied()
        .ok_or_else(|| bad_input(OP_BUILD, CornerInput::RingNotSet, None))?;
    let first_edge =
        eu1::edge(target, first)?.ok_or_else(|| edge_use_without_edge(OP_BUILD, first))?;
    let adds_material = is_concave_edge(k, target, first_edge)?;

    // each contact's direction from the centre and its corner vertex's point (ball_centre
    // checked one vertex per contact)
    let n = contacts.len();
    let mut dirs = Vec::with_capacity(n);
    for (&contact, &v) in contacts.iter().zip(corner.vertices.iter()) {
        dirs.push(((contact - centre).unitize()?, pseudo.vertex_point(v)?));
    }
    // the triangles, each with the pole first, and the corner's vertex's point at each of
    // its corners (none at a fan's centre)
    let mut triangles: Vec<([Vec3; 3], [Option<Point3>; 3])> = Vec::new();
    if let Some(&(d0, p0)) = dirs.first() {
        for pair in dirs.windows(2).skip(1) {
            // the triangle (0, k, k + 1): the pole at contact 0
            if let &[(dk, pk), (dk1, pk1)] = pair {
                triangles.push(([d0, dk, dk1], [Some(p0), Some(pk), Some(pk1)]));
            }
        }
    }
    // Not the fork's (SolidCraft #19583): three contacts whose triangle is not one patch (a
    // side too long, at a corner as sharp as a regular tetrahedron's or sharper) are fanned
    // about the point of the ball equally far from the three, which faces the vertex: the
    // three triangles (centre, i, i + 1), on the same sphere, each far side a shorter arc.
    // Only where that point lies inside the triangle (`fan_centre`): otherwise the triangle
    // stays one, and its patch refuses it as before
    if let ([first], &[(d0, p0), (d1, p1), (d2, p2)]) = (triangles.as_slice(), dirs.as_slice()) {
        if far_side(&first.0, 0)?.is_some_and(|far| !far.is_one_arc()) {
            if let Some(mid) = fan_centre(&[d0, d1, d2]) {
                let fan = [(d0, d1, p0, p1), (d1, d2, p1, p2), (d2, d0, p2, p0)];
                triangles = fan
                    .iter()
                    .map(|&(a, b, i, j)| ([mid, a, b], [None, Some(i), Some(j)]))
                    .collect();
            }
        }
    }
    let mut ball = BallCorner::default();
    for (tri, index) in triangles {
        // the pole first, its normal turned as the face's
        let pole = 0;
        let mut from = 0;
        let mut to = 0;
        let mut chosen: Option<Surface> = None;
        for turn in 0..2 {
            if chosen.is_some() {
                break;
            }
            let (net, f, t) = ball_triangle_patch(centre, radius, &tri, pole, turn == 1)?;
            from = f;
            to = t;
            let patch = Surface::from(net.clone());
            let mid = patch.natural_uv_domain_with_nurb(k)?.evaluate(0.5, 0.5);
            let at = patch.evaluate_point(k, mid)?;
            let normal = patch.evaluate_normal(k, mid, Side::Left, Side::Left)?;
            if (normal.dot(at - centre) < 0.0) == adds_material {
                // the face's surface carries its sphere as its definition (its offset is
                // exact; the fork's SmBallPatch::Create)
                chosen = Some(Surface::from(BallPatch::create(&net, centre, radius)?));
            }
        }
        // the two turns of s give the patch opposite normals, so one of them faces the
        // material's way unless its normal is square to the radius
        let surface = chosen
            .ok_or_else(|| unbuildable_missing(OP_BUILD, CornerStep::BallPatchNormalUndecided))?;

        // its corners are the contacts: the pole at v = vmin, the others at v = vmax
        let nurb_domain = surface.natural_uv_domain_with_nurb(k)?;
        let (lo, hi) = (nurb_domain.min(), nurb_domain.max());
        let corners_uv = [
            Point2::new(lo.x, hi.y),
            Point2::new(hi.x, hi.y),
            Point2::new(lo.x, lo.y),
        ];
        for (&uv, at) in corners_uv.iter().zip([from, to, pole]) {
            // a contact is the corner's vertex; a fan's centre is its point of the sphere
            let want = match of3(&index, at) {
                Some(vertex_point) => vertex_point,
                None => centre + of3(&tri, at) * radius,
            };
            if surface.evaluate_point(k, uv)?.distance(want) > tol {
                return Err(unbuildable(OP_BUILD, CornerStep::BallPatchOffVertex));
            }
        }

        // its loop: three sides, the side at the pole a point
        let trims =
            surface.create_natural_uv_trim_curves(k, &nurb_domain, SurfParamType::V, true)?;
        let count = trims.curves_3d.len();
        // each patch keeps its definition (#2357): the ball's sphere and the patch's own loop,
        // certified on it
        let mut surface = surface;
        let boundary = trims
            .curves_3d
            .iter()
            .map(|c| nurbs_curve(c).cloned())
            .collect::<Result<_>>()?;
        let definition = CornerDefinition::ball(centre, radius, boundary)?;
        definition.recertify(k, &surface)?;
        surface.set_corner_definition(definition);
        ball.curves_3d.extend(trims.curves_3d);
        ball.uv_curves
            .extend(trims.uv_curves.iter().cloned().map(Curve::from));
        ball.orients.extend(trims.orients.iter().copied());
        if count != 3 || trims.uv_curves.len() != 3 || trims.orients.len() != 3 {
            return Err(defect(
                OP_BUILD,
                "the ball's triangular patch's natural loop is not three curves, though the patch's side at the pole is a point, left out of its loop",
            ));
        }
        ball.surfaces.push(surface);
        ball.loops.push(3);
    }
    if let Some(slot) = corner.ball.as_mut() {
        *slot = ball; // there since the start
    }
    Ok(())
}

/// `SmBlendCorner::CreateBallPatch` (the fork's 79d4763, 278bf77): the corner's faces, each
/// patch bounded by its natural loop (`MakeFaceWithCurves` in the fillet B-rep's infinite
/// region, its natural UV domain, `SM_OT_SAME`); the surface joins `corner.surfaces` and
/// the face `corner.surface_faces` (the corner's patch face for the stitch). Its edges
/// and the rounds' meet in the stitch and the merge.
///
/// # Errors
///
/// [`SolidError::null_pointer`] without the patch, the fillet B-rep or a new face
/// (`NER`); those of the face construction.
pub fn create_ball_patch(
    corner: &mut FilletCorner,
    env: &mut CornerPatchEnv<'_, '_>,
) -> Result<()> {
    let ball = corner
        .ball
        .as_mut()
        .ok_or_else(|| bad_input(OP_PATCH, CornerInput::EventNotSet, None))?;
    if ball.surfaces.is_empty() || ball.loops.len() != ball.surfaces.len() {
        return Err(bad_input(OP_PATCH, CornerInput::EventMalformed, None));
    }
    let surfaces = std::mem::take(&mut ball.surfaces);
    let loops = std::mem::take(&mut ball.loops);
    let mut curves_3d = std::mem::take(&mut ball.curves_3d).into_iter();
    let mut uv_curves = std::mem::take(&mut ball.uv_curves).into_iter();
    let mut orients = std::mem::take(&mut ball.orients).into_iter();
    for (surface, count) in surfaces.into_iter().zip(loops) {
        // the face takes the surface and its loop's curves
        let mut c3 = Vec::new();
        let mut uv = Vec::new();
        let mut or = Vec::new();
        for _ in 0..count {
            let (Some(c), Some(u), Some(o)) = (curves_3d.next(), uv_curves.next(), orients.next())
            else {
                return Err(bad_input(OP_PATCH, CornerInput::EventMalformed, None));
            };
            c3.push(Some(c));
            uv.push(u);
            or.push(o);
        }
        let fillet = env
            .fillet
            .as_mut()
            .ok_or_else(|| bad_input(OP_PATCH, CornerInput::FilletBrepNotGiven, None))?;
        let input = FaceCurvesInput {
            loops: vec![count],
            curves_3d: Some(c3),
            uv_curves: Some(uv),
            orientations: or,
            loop_points: Vec::new(),
        };
        let uv_domain = surface.natural_uv_domain_with_nurb(env.k)?;
        let region = fillet.brep.infinite_region();
        let key_of = fillet.notify.key_of;
        let face_ref = |f| key_of(EntityRef::Face(f));
        let made = make_face_with_curves(
            env.k,
            fillet.brep,
            region,
            input,
            surface.clone(),
            &uv_domain,
            OrientType::Same,
            None,
            &face_ref,
            &mut fillet.notify,
        )?;
        let face = made.face.ok_or_else(|| {
            missing_defect(
                OP_PATCH,
                "making a ball patch's face returned no face, though the face construction succeeded",
            )
        })?;
        // the corner's patch faces (SmFilletCorner::GetPatchFaces, the stitch)
        corner.surfaces.push(surface);
        corner.surface_faces.push(face);
    }
    if let Some(ball) = corner.ball.as_mut() {
        ball.delete_surface();
    }
    Ok(())
}
