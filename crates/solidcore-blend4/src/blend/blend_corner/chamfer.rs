// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::chamfer` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::blend_corner::chamfer::*;
pub(crate) use ::solidcore_blend3::blend::blend_corner::chamfer::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{foot_on_surface, foot_step, swept::fmt_g, BlendChamferCorner};
use crate::blend::fillet_corner::p1::{
    check_face_complimentary_corner_concavity, face_by_two_edgeuses,
};
use crate::blend::fillet_corner::p3::{CornerPatchEnv, FilletCorner};
use crate::blend::fillet_executive::FitKind;
use crate::blend::fillet_geom::p1::{FilStatus, FilletBrep, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::FilletSolver;
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::{BlendFailure, CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::extend::Continuity;
use crate::surface::plane::Plane;
use crate::surface::side::BoxSide;
use crate::surface::surface::Surface;
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// The solvers as the chamfer event reads them.
pub trait ChamferSolvers {
    /// The live solver of the blended edge use `eu` (else of its mate), with what sets its
    /// chamfer's width: `None` for no solver, `Some((solver, None))` for a chamfer whose
    /// width can vary along its edge.
    ///
    /// # Errors
    ///
    /// Where the lookup is not available.
    fn chamfer_solver(
        &self,
        b: &Brep,
        eu: EdgeuseId,
    ) -> Result<Option<(&FilletSolver, Option<ChamferSizeKind>)>>;
}

/// Classify: whether the chamfer corner at `vertex` (every edge there chamfered: the
/// edge uses `all_eus` in ring order, each blended with a linear section) is the chamfer
/// event, and of type `asked` (the Mitre where the caller asked none). It is where every edge is a straight line and every face a
/// plane, the faces distinct, the chamfers of one convexity or three of both convexities
/// ([`MitreForms`]: one face's angle at V reflex), each of constant width
/// (a constant ball or a constant chord), and at three chamfers the faces' normals
/// independent; else it declines, naming why, and the corner is the pinned one. Three
/// chamfers of both convexities are a Mitre (a Facet asked there is refused), and where
/// their mitre point is outside the corner they are refused with the fit whether a type was
/// asked or not: the pinned corner builds nothing there. The event
/// is refused where its type does not exist: a mitre point outside the corner (with the
/// too wide chamfer's fit), a facet whose crossings are not in one plane or that would cut
/// the chamfers; and it is refused where the chamfer
/// planes are so nearly coplanar that the points where they meet are not determined to the
/// part's rounding ([`solve3_error`] above the gate). Where the caller asked no type, a
/// refusal of the type is no refusal: at four or more chamfers whose crossings lie in one
/// plane the corner is the Facet, as it is where the mitre is asked (the mitre of four or
/// more is not built: their corner is the patch through the crossings whichever type was
/// asked, tangency-labs/solidcore#2345, flat there), and where no event
/// closes the corner (three chamfers' mitre point outside the corner, overlapping ends
/// at four or more, a facet that would cut the chamfers) it declines to the pinned
/// corner, as before the event. Only the nearly coplanar planes stay refused. The event's
/// corner keeps its [`ChamferCornerDefinition`].
///
/// # Errors
///
/// [`SolidError::null_pointer`] for missing topology or geometry; those of the queries.
#[allow(clippy::too_many_lines)] // one classification
pub fn classify_chamfer(
    k: &Kernel,
    b: &mut Brep,
    vertex: VertexId,
    all_eus: &[EdgeuseId],
    asked: Option<BlendChamferCorner>,
    tol: f64,
    solvers: &dyn ChamferSolvers,
) -> Result<ChamferClass> {
    let mut kind = asked.unwrap_or(BlendChamferCorner::Mitre);
    let n = all_eus.len();
    if !(3..=MAX_CHAMFERS).contains(&n) {
        return Ok(ChamferClass::Declined(
            "fewer than three or too many chamfers",
        ));
    }
    let v = vertex::point(b, vertex)?;

    // the edges: straight lines leaving V
    let mut t = Vec::new();
    let mut edges = Vec::new();
    let mut concave0 = None;
    let mut mixed = false;
    let mut concave = Vec::new();
    for &eu in all_eus {
        let e = eu1::edge(b, eu)?.ok_or_else(|| edge_use_without_edge(OP_CLASSIFY, eu))?;
        let curve = edge::curve(b, e)?.ok_or_else(|| edge_without_curve(OP_CLASSIFY, e))?;
        let Some((_, dir)) = curve.is_line(k, 10, tol)? else {
            return Ok(ChamferClass::Declined(
                "an edge at the vertex is not a straight line",
            ));
        };
        let Ok(mut dir) = dir.unitize() else {
            return Ok(ChamferClass::Declined(
                "an edge at the vertex has no direction",
            ));
        };
        let start = edge::vertex(b, e)?.ok_or_else(|| {
            bad_input(
                OP_CLASSIFY,
                CornerInput::EdgeWithoutVertex,
                Some(EntityRef::Edge(e)),
            )
        })?;
        let other = if start == vertex {
            edge::other_vertex(b, e, Some(start))?.ok_or_else(|| {
                bad_input(
                    OP_CLASSIFY,
                    CornerInput::EdgeWithoutVertex,
                    Some(EntityRef::Edge(e)),
                )
            })?
        } else {
            start
        };
        if dir.dot(vertex::point(b, other)? - v) < 0.0 {
            dir = -dir;
        }
        let this_concave = is_concave_edge(k, b, e)?;
        mixed |= concave0.is_some_and(|c| c != this_concave);
        concave0 = Some(this_concave);
        concave.push(this_concave);
        t.push(dir);
        edges.push(e);
    }

    // the faces: distinct planes, each normal positive on the blend's side
    let faces = ring_faces(b, all_eus)?;
    let mut mu = Vec::new();
    for (i, face) in faces.iter().enumerate() {
        let Some(face) = *face else {
            return Ok(ChamferClass::Declined(
                "two edges at the vertex share no face",
            ));
        };
        if faces.iter().filter(|f| **f == Some(face)).count() > 1 {
            return Ok(ChamferClass::Declined("a face meets the vertex twice"));
        }
        let surface =
            face2::surface(b, face)?.ok_or_else(|| face_without_surface(OP_CLASSIFY, face))?;
        let planar = surface.is_planar(k, tol)?;
        if !planar.is_planar {
            return Ok(ChamferClass::Declined(
                "a face at the vertex is not a plane",
            ));
        }
        let Ok(mut m) = planar.normal.unitize() else {
            return Ok(ChamferClass::Declined("a face at the vertex has no normal"));
        };
        // the edges not in it point to the blend's side
        let mut side = Vec3::default();
        for (j, tj) in t.iter().enumerate() {
            if j != i && j != (i + n - 1) % n {
                side += *tj;
            }
        }
        if m.dot(side) < 0.0 {
            m = -m;
        }
        mu.push(m);
    }
    if let (3, Some(&m0), Some(&m1), Some(&m2)) = (n, mu.first(), mu.get(1), mu.get(2)) {
        if m0.dot(m1.cross(m2)).abs() <= EFF_ZERO_SQRT {
            return Ok(ChamferClass::Declined(
                "the three faces do not meet at one point",
            ));
        }
    }

    // the chamfers: constant widths
    let mut widths = Vec::new();
    for (i, &eu) in all_eus.iter().enumerate() {
        let Some((solver, Some(size))) = solvers.chamfer_solver(b, eu)? else {
            return Ok(ChamferClass::Declined(
                "a chamfer's width varies along its edge",
            ));
        };
        widths.push(match size {
            ChamferSizeKind::Chord(d) => ChamferWidth::Chord(d),
            ChamferSizeKind::Offsets => {
                let face = faces.get(i).copied().flatten();
                let rail = solver.find_index_of_rail_on_face(b, face)?;
                let offset = |r: usize| -> Result<f64> {
                    Ok(solver
                        .surface(r)?
                        .ok_or_else(|| {
                            bad_setup(OP_CLASSIFY, FilletSetUp::SolverOffsetSurface, None)
                        })?
                        .surface
                        .offset_distance()
                        .abs())
                };
                ChamferWidth::Offsets {
                    prev: offset(rail)?,
                    next: offset(1 - rail.min(1))?,
                }
            }
        });
    }
    // chamfers of both convexities: three, whose mitre is built (four or more are declined:
    // their planes meet in one point only by coincidence, as at one convexity)
    if mixed && n != 3 {
        return Ok(ChamferClass::Declined(
            "chamfers of both convexities meet at the vertex",
        ));
    }
    // at a vertex of three of both convexities, the face between the two chamfers of one
    // convexity has a reflex angle at V, the others not
    let mut reflex = vec![false; n];
    if mixed {
        for (i, slot) in reflex.iter_mut().enumerate() {
            let (Some(&prev), Some(&this)) = (all_eus.get(before(i, n)), all_eus.get(i)) else {
                return Ok(ChamferClass::Declined("the ring is incomplete"));
            };
            *slot = check_face_complimentary_corner_concavity(k, b, vertex, prev, this, None)?;
        }
        if reflex.iter().filter(|&&r| r).count() != 1 {
            return Ok(ChamferClass::Declined(
                "chamfers of both convexities meet at a vertex whose faces' angles are not one reflex and two below a half turn",
            ));
        }
        // a Facet of both convexities is not designed: the mitre closes the corner
        if asked == Some(BlendChamferCorner::Facet) {
            return Ok(unsupported(
                "Fillet Error: a facet of chamfers of convex and of concave edges is not built; the mitre (the default corner) closes them"
                    .to_owned(),
            ));
        }
    }
    let planes = match chamfer_planes_at(&t, &widths, &reflex) {
        Ok(planes) => planes,
        Err(why) => return Ok(ChamferClass::Declined(why)),
    };
    let setback = planes
        .iter()
        .flat_map(|(_, s, _)| s.iter().copied())
        .fold(0.0_f64, f64::max);
    let forms = if mixed {
        match mixed_forms(&mu, &planes, &concave, &reflex) {
            Some(forms) => forms,
            None => {
                return Ok(ChamferClass::Declined(
                    "a chamfer's rail lies in the plane of a face it does not touch",
                ))
            }
        }
    } else {
        MitreForms::one_convexity()
    };
    let planes: Vec<ChamferPlane> = planes.into_iter().map(|(p, _, _)| p).collect();
    let gate = GATE * (1.0 + v.max_dimension() + setback);
    let ones = vec![1.0; n];
    let Some(xs) = crossings(&mu, &planes, &ones) else {
        return Ok(ChamferClass::Declined(
            "a face and its two chamfers do not meet at one point",
        ));
    };
    // The chamfer planes nearly coplanar (a very flat corner: the faces' normals
    // independent, but only just): the points where they meet are not determined to the
    // part's rounding, so the sign tests below, at that rounding, would decide nothing
    let error = points_error(&mu, &planes, &xs, setback);
    if error > gate {
        return Ok(unsupported(format!(
            "Fillet Error: the chamfer planes at the vertex are nearly coplanar, so the points where they meet are not determined to the part's rounding (to {} where {} is needed)",
            fmt_g(error),
            fmt_g(gate)
        )));
    }

    if n == 3 {
        let Some(tests) = mitre_tests_of(&mu, &planes, &forms, &ones) else {
            return Ok(ChamferClass::Declined(
                "the three chamfers do not meet at one point",
            ));
        };
        if tests.iter().any(|&g| g <= gate) {
            // no type asked: neither exists (the facet would cut the chamfers there,
            // `a_mitre_point_outside_the_corner_is_refused_with_its_fit`), and the pinned
            // corner closes the body; at both convexities the pinned corner builds nothing,
            // so the mitre is refused with its fit whether a type was asked or not
            if asked.is_none() && !mixed {
                return Ok(ChamferClass::Declined(
                    "the mitre point is outside the corner and no corner type was asked",
                ));
            }
            let edge_of = too_wide_of(&mu, &planes, &forms)
                .and_then(|(i, hi, lo)| Some(((*edges.get(i)?, *widths.get(i)?), hi, lo)));
            let (hi, lo) = edge_of.map_or((0.0, f64::NEG_INFINITY), |(_, hi, lo)| (hi, lo));
            return Ok(ChamferClass::Refused(too_wide_refusal(
                b,
                kind,
                edge_of.map(|(e, _, _)| e),
                hi,
                lo,
            )?));
        }
    } else if spread(&xs).is_none_or(|s| s > gate) {
        // four or more whose crossings are not in one plane: the corner patch
        let convex = concave0 != Some(true);
        let patch = corner_patch(kind, v, &planes, xs, &edges, &widths, convex, gate);
        // no type asked: chamfer ends that overlap leave the corner to the pinned one
        if asked.is_none() && matches!(patch, ChamferClass::Refused(_)) {
            return Ok(ChamferClass::Declined(
                "the chamfers' ends overlap and no corner type was asked",
            ));
        }
        return Ok(patch);
    } else if kind == BlendChamferCorner::Mitre {
        // the crossings lie in one plane, so the facet is the corner whichever type was asked:
        // four or more chamfers close in the patch through their crossings whatever the ask
        // (tangency-labs/solidcore#2345, the owner's answer), and through crossings in one
        // plane that patch is flat, the facet (the mitre of four or more is not designed)
        kind = BlendChamferCorner::Facet;
    }

    let mut facet_normal = None;
    if kind == BlendChamferCorner::Facet {
        let fails = match facet_plane(&xs, gate) {
            None => Some("cuts"),
            Some(plane) => {
                let fails = facet_fails(&mu, &planes, &xs, plane, gate);
                // out of the material: towards V at a convex corner (the chamfers remove
                // material), away from it at a concave one (they add it)
                facet_normal = Some(if concave0 == Some(true) {
                    plane.0
                } else {
                    -plane.0
                });
                fails
            }
        };
        if fails.is_some() && asked.is_none() {
            // no type asked (the facet taken for a mitre of four or more): the pinned corner
            return Ok(ChamferClass::Declined(
                "the facet would cut the chamfers and no corner type was asked",
            ));
        }
        if fails.is_some() {
            return Ok(unsupported(
                "Fillet Error: the facet through the chamfers' rail crossings would cut the chamfers instead of closing them"
                    .to_owned(),
            ));
        }
    }
    let mitre = if n == 3 && kind == BlendChamferCorner::Mitre {
        mitre_point(&planes, &ones).map(|m| v + m)
    } else {
        None
    };
    Ok(ChamferClass::Event(Box::new(ChamferCorner {
        definition: ChamferCornerDefinition {
            kind,
            vertex: v,
            chamfers: corner_chamfers(v, &edges, &widths, &planes),
            crossings: xs.into_iter().map(|x| v + x).collect(),
            mitre,
            facet_normal,
            patch: None,
        },
        faces: Vec::new(),
    })))
}

/// The corner's faces: the facet's plane, or the corner patch's bilinear faces, each bounded
/// by its loop (`MakeFaceWithCurves` in the fillet B-rep's infinite region, its surface's
/// natural UV domain, `SM_OT_SAME`); the surfaces join `corner.surfaces` and the faces
/// `corner.surface_faces` (the corner's patch faces for the stitch, which glues them to
/// each other and to the chamfers' end sections, split at the patch's vertices on them).
///
/// # Errors
///
/// [`SolidError::null_pointer`] without a face, the fillet B-rep or a new face; those of the
/// face construction.
pub fn create_chamfer_patch(
    corner: &mut FilletCorner,
    env: &mut CornerPatchEnv<'_, '_>,
) -> Result<()> {
    let event = corner
        .chamfer_corner
        .as_mut()
        .ok_or_else(|| bad_input(OP_PATCH, CornerInput::EventNotSet, None))?;
    let faces = std::mem::take(&mut event.faces);
    if faces.is_empty() {
        return Err(bad_input(OP_PATCH, CornerInput::FacesNotBuilt, None));
    }
    let fillet = env
        .fillet
        .as_mut()
        .ok_or_else(|| bad_input(OP_PATCH, CornerInput::FilletBrepNotGiven, None))?;
    for face in faces {
        let input = FaceCurvesInput {
            loops: vec![face.curves_3d.len()],
            curves_3d: Some(face.curves_3d.into_iter().map(Some).collect()),
            uv_curves: Some(face.uv_curves),
            orientations: face.orients,
            loop_points: Vec::new(),
        };
        let uv_domain = face.surface.natural_uv_domain_with_nurb(env.k)?;
        let region = fillet.brep.infinite_region();
        let key_of = fillet.notify.key_of;
        let face_ref = |f| key_of(EntityRef::Face(f));
        let made = make_face_with_curves(
            env.k,
            fillet.brep,
            region,
            input,
            face.surface.clone(),
            &uv_domain,
            OrientType::Same,
            None,
            &face_ref,
            &mut fillet.notify,
        )?;
        let made = made.face.ok_or_else(|| {
            missing_defect(
                OP_PATCH,
                "making a chamfer corner face returned no face, though the face construction succeeded",
            )
        })?;
        corner.surfaces.push(face.surface);
        corner.surface_faces.push(made);
    }
    Ok(())
}
