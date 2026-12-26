// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The end of an `NByOne` corner: the end rib and, at a mixed-convexity corner, the
//! surface extension and the cap topology around the original vertex.
//!
//! Upstream: `source/SMLib/src/SmFilletCorner.cpp` (606–667, 6177–6443).
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`find_surface_extension_dist_at_corner`] | `sm_FindSurfaceExtensionDistAtCorner` |
//! | `finish_nx1_end` (crate) | tail of `SmFilletNx1Corner::MakeCornerTopology` |
//! | `rolled_rail_turns_back`, `rail_passes_side_edge_end` (crate) | none (solidcore-native) |
//!
//! Deviations: the solver is the caller's concrete solver object instead of a
//! `GetSolverType` cast. A failed variable-radius law evaluation is returned as its
//! error, where upstream's `SER` inside the `double` `SmVariableRadiusFS::GetFilletRadius`
//! yields its status code (1001, 1007) as the radius (#21908). The gap checks of a multi-neighbour end
//! face (vertex and side-edge geometry, extended-surface coincidence), the last statements of
//! `MakeCornerTopology`, are returned as an [`Nx1GapCheck`] for the caller, which
//! holds the corner table and solver store they need, to run before anything else; the
//! coincidence is tested only where a cap edge runs along the other side edge.
//! The end face at a tangent side is extended `CInfinity` and that side's cap edge is
//! `OnExtendEdge` (WR-600, the fork's tangency-labs/smlib@856b54e). At a multi-neighbour
//! end face whose side edges are both cliff edges, the end face is the side face whose
//! surface holds the other side edge or, where neither surface holds it and only one tangent
//! plane at the vertex holds the other side edge's direction there, that plane's face (WR-783);
//! otherwise, as upstream, the first side's, whatever its surface. There is no recursion.
pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::nx1_end::*;
pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::nx1_end::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod foot;
pub(crate) mod reach {
    pub(crate) use ::solidcore_blend2::blend::fillet_corner::topology::nx1_end::reach::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_corner::topology::nx1_end::reach::*;
}

use std::collections::BTreeMap;

use super::shape_not_built;
use crate::blend::blend_corner::rollover::SeamEnd;
use crate::blend::fillet_cliff_overflow::continued_surface;
use crate::blend::fillet_corner::p1::face_by_two_edgeuses;
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_executive::session::{FilletBody, FilletObject, SolverObject};
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletGeomId, FilletVertex,
    FilletVertexType,
};
use crate::blend::fillet_solver::edge_section::edge_section;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverOps};
use crate::blend::fillet_standard_solver::p1::VariableRadiusFs;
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

/// `sm_FindSurfaceExtensionDistAtCorner`: an extension distance for the end surface of
/// an Nx1 or 3x2 mixed-convexity corner, `7.5` times the largest fillet radius of a
/// constant-radius solver, the distance of a constant-distance solver or the radius a
/// variable-radius solver has at the corner end of `fillet_edgeuse` (`0` for any other
/// solver, whose `SE(SM_ERR)` is only reported).
///
/// # Errors
/// [`SolidError::InvalidInput`] for an edge use without vertex use or edge (upstream
/// dereferences them); those of the variable-radius law evaluation
/// ([`variable_radius_at_vertex`]).
pub fn find_surface_extension_dist_at_corner(
    target: &Brep,
    fillet_edgeuse: EdgeuseId,
    solver: &mut SolverObject,
    corner_vertex: VertexId,
) -> Result<f64> {
    let mut ext_dist = 0.0;
    match solver {
        // return largest fillet radius
        SolverObject::ConstantRadius(cr) => {
            for i in 0..2 {
                let rad = cr.fillet_radius(i)?;
                if rad > ext_dist {
                    ext_dist = rad;
                }
            }
        }
        // return constant distance
        SolverObject::ConstantDistance(cd) => ext_dist = cd.distance(),
        // return radius at vertex
        SolverObject::VariableRadius(vr) => {
            ext_dist = variable_radius_at_vertex(target, fillet_edgeuse, vr, corner_vertex)?;
        }
        // SE(SM_ERR): reported only
        SolverObject::SurfaceSurface(_) => {}
    }

    // In prog_test, Fillet test my_test_suite_0 iter: 2 will create a surface
    // with a slight crease for extension values greater than about 7.5.
    let rad_factor = 7.5;
    Ok(rad_factor * ext_dist)
}

/// `SmVariableRadiusFS::GetFilletRadius` at the corner end of `fillet_edgeuse`: the law's
/// radius at the end of the filleted edge that lies on `corner_vertex`, by
/// [`FilletLaw::fillet_radius`](crate::blend::fillet_executive::p1::FilletLaw).
///
/// # Errors
/// [`SolidError::InvalidInput`] for an edge use without vertex use or edge (upstream
/// dereferences them); those of [`FilletLaw::fillet_radius`], among them the refusal of a
/// law continued past its curve to an unusable radius (the corner may have narrowed the
/// law to its setback, so the edge's end can be past the law's curve).
///
/// [`FilletLaw::fillet_radius`]: crate::blend::fillet_executive::p1::FilletLaw::fillet_radius
pub fn variable_radius_at_vertex(
    target: &Brep,
    fillet_edgeuse: EdgeuseId,
    vr: &VariableRadiusFs,
    corner_vertex: VertexId,
) -> Result<f64> {
    let e = need(eu1::edge(target, fillet_edgeuse)?, "edge use without edge")?;
    let ivl = edge::interval(target, e)?;
    let vu = need(
        eu1::vertexuse(target, fillet_edgeuse)?,
        "edge use without vertex use",
    )?;
    let vert = target.vertexuse(vu)?.vertex;
    let orient = eu1::orientation(target, fillet_edgeuse)?;
    let parameter = if (vert == Some(corner_vertex) && orient == OrientType::Opposite)
        || (vert != Some(corner_vertex) && orient == OrientType::Same)
    {
        ivl.max()
    } else {
        ivl.min()
    };
    // a copy: the evaluation may build the law's extension (`m_pExtendedLaw`), the solver's
    // own law keeps building it when it evaluates
    vr.law
        .clone()
        .fillet_radius(parameter, &vr.law_interval, vr.law_orientation)
}

/// Not upstream (solidcore-native, [`TurnedBack`]): where a rail that did not roll ends past
/// its side edge's far end. The rail of solver `solver`'s rail `rail` lies on the face S of
/// the side edge E (`side`, at the corner's vertex `vertex`); E's other face is the end face
/// P. The rail ends where it crosses P's surface, on E's curve continued past E's far vertex
/// W, when all of these hold:
/// - the blend is a constant round or chamfer (`constant`, circular or linear section) between
///   two planes along a straight edge, and E is a line: the rail is then the line along the edge
///   through the section's contact on S, in closed form ([`planar_section`]), and it crosses E's
///   line at R;
/// - R lies past W along E, by more than the body's tolerance;
/// - at W, an open edge N with a tangent there, between P and a face other than S, leaves W,
///   and every such N leaves it more than 45 degrees from running on along E's arriving
///   tangent (turned back, square to it or between, [`leaves_off_e`]): P's boundary stops at
///   W, so P does not reach R (a foot round's contact circle turning back on P, or a boss's
///   bottom edge square to E);
/// - R lies inside S (classified in S's interior, not on its boundary, within the body's
///   tolerance), and no boundary edge of S crosses the open segment from W to R, the cap
///   edge's place on S's plane ([`edge_clear_of_segment`]).
/// - P is a plane, or a cylinder that holds E's line from W to R (every point of the segment
///   within the body's tolerance of it, [`Cylinder::holds_segment`], so the segment is one of
///   its rulings to that tolerance), so R, on E's line, lies on P's surface: of the rail's
///   crossings with P's surface (two on a cylinder), the one on E's line.
///
/// The cap's edge then runs from the rail's end along E's continuation on S to W, then along
/// E: [`TurnedBack`] with E as its edge (whose continuation past W leaves W against E's own
/// tangent leaving W) and S as its face, together with how far past W along E the rail meets
/// P's surface (`past > tol`, so the end face can be extended to cover R). `None` otherwise
/// (the corner is as before).
///
/// # Errors
/// Those of the topology walks, the closed form's evaluations and drops, the curve's
/// recogniser and the classification.
#[allow(clippy::too_many_lines)] // one decision, its conditions in order
pub(crate) fn rail_passes_side_edge_end(
    k: &Kernel,
    target: &mut Brep,
    solver: &FilletSolver,
    constant: bool,
    rail: usize,
    side: EdgeuseId,
    vertex: VertexId,
) -> Result<Option<(TurnedBack, f64)>> {
    use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
    let constant_section = matches!(
        solver.fsg.as_ref().map(
            crate::blend::fillet_solver::p1::FilletSurfaceGenerator::fillet_surface_generator_type,
        ),
        Some(FilletSurfaceGeneratorType::Circular | FilletSurfaceGeneratorType::Linear)
    );
    if !constant || !constant_section || rail > 1 {
        return Ok(None);
    }
    let tol = target.tolerance();
    // the solver's edge, its faces and offsets
    let [Some(u0), Some(u1)] = solver.edgeuses else {
        return Ok(None);
    };
    let Some(filleted) = eu1::edge(target, u0)? else {
        return Ok(None);
    };
    let (Some(f0), Some(f1)) = (eu1::face(target, u0)?, eu1::face(target, u1)?) else {
        return Ok(None);
    };
    let faces = [f0, f1];
    let mut offsets = [0.0; 2];
    for (offset, i) in offsets.iter_mut().zip(0..2) {
        let Some(slot) = solver.surface(i)? else {
            return Ok(None);
        };
        *offset = slot.surface.offset_distance();
    }
    let (Some(&s_face), Some(&offset)) = (faces.get(rail), offsets.get(rail)) else {
        return Ok(None);
    };
    // E: from the corner's vertex to W, between S and P
    let Some(e) = eu1::edge(target, side)? else {
        return Ok(None);
    };
    if e == filleted || edge::is_closed(target, e)? {
        return Ok(None);
    }
    let (start, end) = (edge::start_vertex(target, e)?, edge::end_vertex(target, e)?);
    let far = if start == Some(vertex) {
        end
    } else if end == Some(vertex) {
        start
    } else {
        None
    };
    let Some(far) = far else {
        return Ok(None);
    };
    let e_faces = edge::faces(target, e, None)?;
    if e_faces.len() != 2 || !e_faces.contains(&s_face) {
        return Ok(None);
    }
    let Some(&p_face) = e_faces.iter().find(|&&f| f != s_face) else {
        return Ok(None);
    };
    // P a plane too, or a cylinder holding E's line (checked at R below): R, on E's line, is
    // then where the rail meets P's surface
    let p_cylinder = match target.face(p_face)?.surface.as_ref() {
        Some(surface) if surface.is_planar(k, tol)?.is_planar => None,
        Some(surface) => match cylinder_of(surface) {
            Some(cylinder) => Some(cylinder),
            None => return Ok(None),
        },
        None => return Ok(None),
    };
    // the rail in closed form, and E's line
    let Some(section) = planar_section(k, target, filleted, faces, offsets)? else {
        return Ok(None);
    };
    let Some(contact) = section.contact(rail, offset) else {
        return Ok(None);
    };
    let Some(e_curve) = edge::curve(target, e)?.cloned() else {
        return Ok(None);
    };
    if e_curve.is_line(k, 3, CURVE_TOL)?.is_none() {
        return Ok(None);
    }
    let origin = crate::topology::vertex::point(target, vertex)?;
    let w = crate::topology::vertex::point(target, far)?;
    let Ok(u) = (w - origin).unitize() else {
        return Ok(None);
    };
    // R: where the rail's line, contact + s d, crosses E's line, origin + l u (both on S's
    // plane); the two lines' nearest points, which must meet
    let d = section.d;
    let (a, b) = (d.dot(u), contact - origin);
    let det = 1.0 - a * a;
    if det.is_nan() || det <= DIR_TOL {
        return Ok(None);
    }
    let l = (b.dot(u) - a * b.dot(d)) / det;
    let s = (a * b.dot(u) - b.dot(d)) / det;
    let r = origin + u * l;
    let miss = (contact + d * s - r).length();
    if miss.is_nan() || miss > tol {
        return Ok(None);
    }
    let past = l - (w - origin).dot(u);
    if past.is_nan() || past <= tol {
        return Ok(None);
    }
    // a cylindrical P holds E's line from W to R: every point of the segment on it
    if let Some(cylinder) = p_cylinder {
        if !cylinder.holds_segment(w, r, tol) {
            return Ok(None);
        }
    }
    // N at W: between P and a face other than S, one at least, none running on along E
    let mut stops = false;
    for n in crate::topology::vertex::edges(target, far, None)? {
        if n == e || edge::is_closed(target, n)? {
            continue;
        }
        let n_faces = edge::faces(target, n, None)?;
        if !n_faces.contains(&p_face) || n_faces.contains(&s_face) {
            continue;
        }
        let Some(tn) = tangent_leaving(k, target, n, far)? else {
            continue;
        };
        if !leaves_off_e(u, tn) {
            return Ok(None);
        }
        stops = true;
    }
    if !stops {
        return Ok(None);
    }
    // R on S
    let surface = need(
        target.face(s_face)?.surface.as_ref(),
        "side face without surface",
    )?
    .clone_for_evaluation()?;
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let dropped = surface.drop_point::<crate::surface::surface::p4::NoObject>(
        k,
        r,
        &domain,
        &crate::surface::surface::p5::DropPointOptions::default(),
    )?;
    if !dropped.success {
        return Ok(None);
    }
    let mut class = crate::intersect::point_class::PointClassification::<EntityRef>::new(tol);
    crate::query::face::p2::point_classify(
        k,
        target,
        s_face,
        dropped.result_uv,
        &mut class,
        crate::query::face::p2::PointClassifyOptions {
            src_zone_tol_3d: tol,
            do_boundary_intersections: true,
            use_uv_classification: true,
            ..crate::query::face::p2::PointClassifyOptions::default()
        },
    )?;
    if class.point_class() != PointClassType::Face {
        return Ok(None);
    }
    // the cap edge from R to W on S: no boundary edge of S crosses it
    let normal = surface.evaluate_normal(
        k,
        dropped.result_uv,
        crate::nurbs::knots::Side::Left,
        crate::nurbs::knots::Side::Left,
    )?;
    let Ok(across) = normal.cross(u).unitize() else {
        return Ok(None);
    };
    let frame = SegmentFrame {
        w,
        along: u,
        across,
        length: (r - w).dot(u),
        tol,
    };
    for edge_id in crate::topology::face::p4::edges(target, s_face, None, false, None)? {
        if !edge_clear_of_segment(k, target, edge_id, far, &frame)? {
            return Ok(None);
        }
    }
    Ok(Some((
        TurnedBack {
            far,
            edge: e,
            face: s_face,
        },
        past,
    )))
}

/// A rolled cap crosses the common seam of its old and new supports. For a planar
/// end and a straight seam the crossing is a line/plane event, including a crossing
/// in the interior of the seam (there need not be a target vertex there).
fn rolled_cap_split(
    k: &Kernel,
    target: &mut Brep,
    pseudo: &FilletBrep,
    solver: &FilletSolver,
    rail_vertex: VertexId,
    end_face: FaceId,
    vertex: VertexId,
) -> Result<Option<(Point3, FaceId, FaceId)>> {
    let Some(EntityRef::Edgeuse(side)) = pseudo.fillet_vertex(rail_vertex)?.point_class_object()
    else {
        return Ok(None);
    };
    let rail = solver.find_index_of_rail_x_side_edgeuse(target, side)?;
    let Some(rolled) = solver.rolled_faces.get(rail).copied().flatten() else {
        return Ok(None);
    };
    if solver.rolled_edges.get(rail).is_some_and(Option::is_some) {
        return Ok(None);
    }
    let Some(old) = eu1::face(target, side)? else {
        return Ok(None);
    };
    let surface = need(
        target.face(end_face)?.surface.as_ref(),
        "cap end has no surface",
    )?
    .clone_for_evaluation()?;
    let tol = target.tolerance();
    if !surface.is_planar(k, tol)?.is_planar {
        return Ok(None);
    }
    let uv = surface.natural_uv_domain_with_nurb(k)?.mid();
    let p = surface.evaluate_point(k, uv)?;
    let n = surface.evaluate_normal(
        k,
        uv,
        crate::nurbs::knots::Side::Left,
        crate::nurbs::knots::Side::Left,
    )?;
    let at = target.vertex(vertex)?.point;
    let mut nearest: Option<(Point3, f64)> = None;
    for seam in crate::topology::face::p4::edges(target, old, None, false, None)? {
        if !edge::faces(target, seam, None)?.contains(&rolled) {
            continue;
        }
        if !crate::blend::fillet_solver::p1::test_manifold_tangent_rollover(
            k,
            target,
            seam,
            solver.tangency_tolerance,
        )?
        .0
        {
            continue;
        }
        let Some(curve) = edge::curve(target, seam)? else {
            continue;
        };
        let Some((origin, direction)) = curve.is_line(k, 3, tol)? else {
            continue;
        };
        let denominator = n.dot(direction);
        if !denominator.is_finite() || denominator.abs() <= EFF_ZERO {
            continue;
        }
        let point = origin + direction * (n.dot(p - origin) / denominator);
        let interval = edge::interval(target, seam)?;
        let a = curve.evaluate_point(k, interval.min())?;
        let b = curve.evaluate_point(k, interval.max())?;
        if (point - a).dot(point - b) > tol * tol {
            continue;
        }
        // Split only if the old cap vertex is genuinely off the new support.
        // In particular, two patches of the same cylinder need no split, even
        // when the vertex is outside the new patch's angular trim interval.
        if crate::blend::fillet_tangent_rollover::prismatic_support_contains_point(
            k, target, rolled, point, direction, at,
        )? != Some(false)
        {
            continue;
        }
        // A real boundary vertex here already connects the old side edge to
        // the rolled face's edge on the end face. Its native cap chain needs no
        // synthetic split vertex (for example, a boss's existing foot rim).
        if cap_boundary_vertex_exists(target, rolled, end_face, point, tol)? {
            continue;
        }
        let distance = point.distance(at);
        if distance > tol && nearest.is_none_or(|(_, d)| distance < d) {
            nearest = Some((point, distance));
        }
    }
    Ok(nearest.map(|(point, _)| (point, old, rolled)))
}

/// Not upstream (#34108): an End whose two side edges lie on two end faces F0 and F1 (the faces
/// across them from the blend) that meet at the vertex along a third edge N, a straight notch
/// edge leaving the vertex away from the blend: a step's wall that turns from a plane into a
/// groove (or a bulge) right at the end of a round's edge. Neither face holds the other side
/// edge, so no one end face takes the cap: the rib runs on F0 from rail 0 to S, where it
/// crosses N's line continued past the vertex, and on F1 from S to rail 1; the cap is split
/// along N's line from S to the vertex ([`SeamEnd`] with the vertex as its seam point, F1 as
/// its wall). S is where the round's surface meets that line: the ball's section through
/// it, solved along the filleted edge ([`edge_section`]), with S on the section's arc between
/// its contacts. Constant radius only; `None` wherever the geometry is not this one (the
/// caller's picks then decide, as before).
///
/// # Errors
/// Those of the topology walks, the evaluations and the section solves.
#[allow(clippy::too_many_lines)] // one solve: topology, then a two-unknown Newton step
fn notch_split(
    k: &Kernel,
    target: &mut Brep,
    solver: &mut SolverObject,
    filleted: EdgeuseId,
    vertex: VertexId,
    sides: [EdgeuseId; 2],
    tol: f64,
) -> Result<Option<(SeamEnd, FaceId, EdgeId)>> {
    let SolverObject::ConstantRadius(cr) = solver else {
        return Ok(None);
    };
    let (a, b) = (cr.fillet_radius(0)?, cr.fillet_radius(1)?);
    let r = a;
    if a.to_bits() != b.to_bits() || !(r > tol && r.is_finite() && tol > 0.0) {
        return Ok(None);
    }
    let (Some(f0), Some(f1)) = (eu1::face(target, sides[0])?, eu1::face(target, sides[1])?) else {
        return Ok(None);
    };
    let (Some(e0), Some(e1), Some(ef)) = (
        eu1::edge(target, sides[0])?,
        eu1::edge(target, sides[1])?,
        eu1::edge(target, filleted)?,
    ) else {
        return Ok(None);
    };
    // a concave round's End there keeps its cap on one face, extended: the material it adds
    // under an overhang ends on that face, a valid closed solid (#3330)
    if f0 == f1 || crate::blend::fillet_solver::p5::is_concave_edge(k, target, ef)? {
        return Ok(None);
    }
    // N: the one other edge at the vertex between F0 and F1
    let mut notch = None;
    for x in crate::topology::vertex::edges(target, vertex, None)? {
        if x == e0 || x == e1 || x == ef || edge::is_closed(target, x)? {
            continue;
        }
        let faces = edge::faces(target, x, None)?;
        let between =
            matches!(faces.as_slice(), [p, q] if (*p == f0 && *q == f1) || (*p == f1 && *q == f0));
        if between {
            if notch.is_some() {
                return Ok(None);
            }
            notch = Some(x);
        }
    }
    let Some(notch) = notch else {
        return Ok(None);
    };
    let straight = matches!(
        edge::curve(target, notch)?.map(Curve::kind),
        Some(CurveKind::Line(_))
    );
    if !straight {
        return Ok(None);
    }
    let far = if edge::start_vertex(target, notch)? == Some(vertex) {
        edge::end_vertex(target, notch)?
    } else {
        edge::start_vertex(target, notch)?
    };
    let Some(far) = far.filter(|&f| f != vertex) else {
        return Ok(None);
    };
    let at = target.vertex(vertex)?.point;
    let Ok(out) = (at - target.vertex(far)?.point).unitize() else {
        return Ok(None);
    };
    // the filleted edge's parameter at the vertex
    let interval = edge::interval(target, ef)?;
    let t_v = if edge::start_vertex(target, ef)? == Some(vertex) {
        interval.min()
    } else if edge::end_vertex(target, ef)? == Some(vertex) {
        interval.max()
    } else {
        return Ok(None);
    };
    let Some(curve) = edge::curve(target, ef)?.cloned() else {
        return Ok(None);
    };
    let ops: &mut dyn FilletSolverOps = cr.as_mut();
    let (Some(first), Some(second)) = (ops.solver().surface(0)?, ops.solver().surface(1)?) else {
        return Ok(None);
    };
    let domains = [
        first
            .surface
            .base_surface()
            .natural_uv_domain_with_nurb(k)?,
        second
            .surface
            .base_surface()
            .natural_uv_domain_with_nurb(k)?,
    ];
    // the ball's section at the edge's parameter t: its centre and its two contacts
    let mut section_at = |t: f64| -> Result<Option<[Point3; 3]>> {
        let Some(section) = edge_section(&mut *ops, k, target, &curve, t, &domains)? else {
            return Ok(None);
        };
        let (Some(s0), Some(s1)) = (ops.solver().surface(0)?, ops.solver().surface(1)?) else {
            return Ok(None);
        };
        let (uv0, uv1) = (
            section.uv_pos(SrfIndex::First),
            section.uv_pos(SrfIndex::Second),
        );
        let c = s0.surface.surface.evaluate_point(k, uv0)?;
        let p0 = s0.surface.base_surface().evaluate_point(k, uv0)?;
        let p1 = s1.surface.base_surface().evaluate_point(k, uv1)?;
        let ball = (c.distance(p0) - r).abs() <= tol && (c.distance(p1) - r).abs() <= tol;
        Ok(ball.then_some([c, p0, p1]))
    };
    // the start: u where N's line meets the ball of the vertex's section
    let Some([c, _, _]) = section_at(t_v)? else {
        return Ok(None);
    };
    let w = at - c;
    let (half_b, cc) = (w.dot(out), w.dot(w) - r * r);
    let disc = half_b * half_b - cc;
    if disc < 0.0 {
        return Ok(None);
    }
    let roots = [-half_b - disc.sqrt(), -half_b + disc.sqrt()];
    let Some(mut u) = roots.into_iter().filter(|&u| u > 0.0).reduce(f64::min) else {
        return Ok(None);
    };
    // F(t, u): N's point at u past the vertex in the section's plane at t, at r from its centre
    let residual = |[c, p0, p1]: [Point3; 3], u: f64| -> Option<[f64; 2]> {
        let m = (p0 - c).cross(p1 - c).unitize().ok()?;
        let q = at + out * u;
        Some([(q - c).dot(m), q.distance(c) - r])
    };
    let mut residual_at = |t: f64, u: f64| -> Result<Option<[f64; 2]>> {
        Ok(section_at(t)?.and_then(|ball| residual(ball, u)))
    };
    let mut t = t_v;
    let scale = interval.max() - interval.min();
    let (dt, du) = (scale.abs().max(r) * 1e-7, r * 1e-7);
    let mut converged = false;
    for _ in 0..30 {
        let Some(f) = residual_at(t, u)? else {
            return Ok(None);
        };
        if f[0].abs() <= 1e-13 * r && f[1].abs() <= 1e-13 * r {
            converged = true;
            break;
        }
        let (Some(ft), Some(fu)) = (residual_at(t + dt, u)?, residual_at(t, u + du)?) else {
            return Ok(None);
        };
        let j = [
            [(ft[0] - f[0]) / dt, (fu[0] - f[0]) / du],
            [(ft[1] - f[1]) / dt, (fu[1] - f[1]) / du],
        ];
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if det.abs() <= EFF_ZERO {
            return Ok(None);
        }
        t -= (f[0] * j[1][1] - f[1] * j[0][1]) / det;
        u -= (j[0][0] * f[1] - j[1][0] * f[0]) / det;
        if !(t.is_finite() && u.is_finite()) {
            return Ok(None);
        }
    }
    let Some([c, p0, p1]) = section_at(t)? else {
        return Ok(None);
    };
    let split = at + out * u;
    // past the vertex, within the ball's reach, on the arc strictly between the contacts: at
    // a contact N's line runs on the round's own face (a rib's slope meeting a block's front,
    // the Roll-over's notch), which is no crossing of two end faces
    let (a0, a1, q) = (p0 - c, p1 - c, split - c);
    let n = a0.cross(a1);
    let on_arc = a0.cross(q).dot(n) > 0.0
        && q.cross(a1).dot(n) > 0.0
        && split.distance(p0) > tol
        && split.distance(p1) > tol;
    if !(converged && u > tol && u < 4.0 * r && on_arc) {
        return Ok(None);
    }
    Ok(Some((
        SeamEnd {
            vertex,
            at,
            wall: f1,
            split,
        },
        f0,
        e0,
    )))
}

/// The live objects of the end of `SmFilletNx1Corner::MakeCornerTopology`.
pub struct Nx1End<'a> {
    pub k: &'a Kernel,
    pub target: &'a mut Brep,
    pub pseudo: &'a mut FilletBrep,
    pub corner: FilletCornerId,
    pub solver: &'a mut SolverObject,
    pub extended_surfaces: &'a mut BTreeMap<FaceId, Surface>,
    pub topo_edges: &'a mut Vec<Option<FilletObject>>,
    pub geometry: FilletGeomId,
    pub filleted: EdgeuseId,
    pub vertex: VertexId,
    pub total: usize,
    pub mixed: bool,
    pub same: [bool; 2],
    /// Each side edge that is a tangent seam separated from the other side edge by a face
    /// between them (#2843): the end face is picked from the other side edge.
    pub seam_side: [bool; 2],
    /// `bTangentSide` (the fork's tangency-labs/smlib@856b54e): each side edge that is a
    /// tangent seam the rail on its side crosses; `false` without WR-600's fix.
    pub tangent_side: [bool; 2],
    pub sides: [EdgeuseId; 2],
    pub end_face: Option<FaceId>,
    pub extend_edge: Option<EdgeId>,
    /// Not upstream: each rail rolled onto a face whose foot edge turns back at the rolled-over
    /// edge's vertex ([`TurnedBack`]); `None` for every other rail.
    pub turned_back: [Option<TurnedBack>; 2],
    /// Largest distance past its side edge's far vertex reached by a [`TurnedBack`] rail from
    /// [`rail_passes_side_edge_end`] (`0.0` when none).
    pub turned_back_past: f64,
}

/// Methods of [`FilletCorner`] that need more than its own crate has.
pub trait FilletCornerInBlend4Part17: Sized {
    #[allow(clippy::too_many_arguments)]
    fn roll_over_seam_end(
        &self,
        k: &Kernel,
        target: &mut Brep,
        solver: &SolverObject,
        vertex: VertexId,
        mixed: bool,
        tangent_side: [bool; 2],
        sides: [EdgeuseId; 2],
        end_face: Option<FaceId>,
        extend_edge: Option<EdgeId>,
        turned_back: [Option<TurnedBack>; 2],
    ) -> Result<Option<SeamEnd>>;
    #[allow(clippy::too_many_lines)]
    fn finish_nx1_end(&mut self, env: Nx1End<'_>) -> Result<Option<Nx1GapCheck>>;
}

impl FilletCornerInBlend4Part17 for FilletCorner {
    /// Not upstream (#10876): the Roll-over's End across the cliff's tangent seam
    /// ([`crate::blend::blend_corner::rollover::seam_end`]) for the second pass's corner at V
    /// (`self.roll_over`): a mixed corner, one side a tangent seam the rail on B1 crosses (its
    /// end face the cliff's face across that seam), the other side's edge F's edge on E, and
    /// a constant-radius round. `None` for every other corner, and where the geometry is not
    /// the Roll-over's.
    ///
    /// # Errors
    /// Those of [`crate::blend::blend_corner::rollover::seam_end`] and the topology lookups.
    #[allow(clippy::too_many_arguments)] // the end's topology, as `finish_nx1_end` holds it
    fn roll_over_seam_end(
        &self,
        k: &Kernel,
        target: &mut Brep,
        solver: &SolverObject,
        vertex: VertexId,
        mixed: bool,
        tangent_side: [bool; 2],
        sides: [EdgeuseId; 2],
        end_face: Option<FaceId>,
        extend_edge: Option<EdgeId>,
        turned_back: [Option<TurnedBack>; 2],
    ) -> Result<Option<SeamEnd>> {
        let one_tangent = tangent_side[0] != tangent_side[1];
        if !(self.roll_over && mixed && one_tangent && turned_back.iter().all(Option::is_none)) {
            return Ok(None);
        }
        let (Some(end_face), Some(tangent_seam)) = (end_face, extend_edge) else {
            return Ok(None);
        };
        let r2 = match solver {
            SolverObject::ConstantRadius(cr) => {
                let (a, b) = (cr.fillet_radius(0)?, cr.fillet_radius(1)?);
                if a.to_bits() != b.to_bits() {
                    return Ok(None);
                }
                a
            }
            _ => return Ok(None),
        };
        let other = usize::from(tangent_side[0]);
        let side = *need(sides.get(other), "side index")?;
        let Some(side_edge) = eu1::edge(target, side)? else {
            return Ok(None);
        };
        crate::blend::blend_corner::rollover::seam_end(
            k,
            target,
            vertex,
            end_face,
            side_edge,
            tangent_seam,
            r2,
            self.approx_tol_3d,
        )
    }

    /// From the extension distance on: the end rib, its end face, the extended end
    /// surface and, at a mixed-convexity corner, the vertex on the original vertex and
    /// the two side edges joining it to the rail vertices; the gap checks of a
    /// multi-neighbour end face are returned for the caller.
    #[allow(clippy::too_many_lines)] // one upstream routine
    fn finish_nx1_end(&mut self, env: Nx1End<'_>) -> Result<Option<Nx1GapCheck>> {
        let Nx1End {
            k,
            target,
            pseudo,
            corner,
            solver,
            extended_surfaces,
            topo_edges,
            geometry,
            filleted,
            vertex,
            total,
            mixed,
            same,
            seam_side,
            tangent_side,
            mut sides,
            mut end_face,
            mut extend_edge,
            turned_back,
            turned_back_past,
        } = env;

        // compute how much to extend the endSurface to make sure it covers the 'hole'
        let mut ext_dist = if mixed {
            find_surface_extension_dist_at_corner(target, filleted, solver, vertex)?
        } else {
            0.0
        };

        // Not upstream (#10876): the Roll-over's second pass's End whose rib runs across the
        // cliff's tangent seam, from the tangent end on the end face to the rail's end on the
        // wall's rim (`rollover::seam_end`)
        let seam = self.roll_over_seam_end(
            k,
            target,
            &*solver,
            vertex,
            mixed,
            tangent_side,
            sides,
            end_face,
            extend_edge,
            turned_back,
        )?;
        // Not upstream (#34108): the End's side edges on two faces meeting at the vertex along
        // a notch edge: the rib is split where it crosses the notch's line, its cap along it
        let seam = match seam {
            Some(se) => Some(se),
            None if self.split_at_notch
                && mixed
                && end_face.is_none()
                && !self.roll_over
                && total > 3
                && !tangent_side.contains(&true)
                && !seam_side.contains(&true)
                && !same.contains(&true)
                && turned_back.iter().all(Option::is_none) =>
            {
                match notch_split(
                    k,
                    target,
                    solver,
                    filleted,
                    vertex,
                    sides,
                    self.approx_tol_3d,
                )? {
                    Some((se, face, edge)) => {
                        end_face = Some(face);
                        extend_edge = Some(edge);
                        Some(se)
                    }
                    None => None,
                }
            }
            None => None,
        };

        // Not upstream: the End past a tangent seam into an end face that meets the wall
        // beyond the seam at the vertex (`square_end_past_seam`) ends on the plane through the
        // vertex and the rail ends. Only a chamfer (a linear section) between planes E and W:
        // a round, or a chamfer between curved faces, keeps the End it had.
        let linear = solver.base().fillet_surface_generator().map(
            crate::blend::fillet_solver::p1::FilletSurfaceGenerator::fillet_surface_generator_type,
        ) == Some(crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType::Linear);
        let planar = |f: FaceId| -> Result<bool> {
            Ok(target
                .face(f)?
                .surface
                .as_ref()
                .is_some_and(|s| matches!(s.kind(), SurfaceKind::Plane(_))))
        };
        let square_end = if seam.is_none() && linear {
            match square_end_past_seam(
                target, filleted, vertex, mixed, total, end_face, seam_side, sides,
            )? {
                Some(se) if planar(se.end_face)? && planar(se.wall)? => Some(se),
                _ => None,
            }
        } else {
            None
        };
        let mut square_rail = 0;
        if let Some(se) = square_end {
            end_face = Some(se.end_face);
            extend_edge = eu1::edge(target, se.pick)?;
            // F's rail ends where it crosses F's side edge itself (the rail meets the side
            // edge inside it: E's top edge, on E's surface), so the cap's edge from the vertex
            // runs along that edge: not on its continuation, where it would be a second edge
            // over the side edge's own
            let rail = usize::from(se.pick == sides[1]);
            square_rail = rail;
            if let Some(&fv) = self.vertices.get(rail) {
                pseudo
                    .fillet_vertex_mut(fv)?
                    .set_fillet_vertex_type(FilletVertexType::RailXEdgeuse);
            }
        }

        let start = self.vertices.first().copied();
        let end = self.vertices.get(1).copied();
        // the rib, or its two pieces through S (the piece at the tangent end on the end face,
        // the other on the wall)
        let mut split_vertex = None;
        let pieces = match seam {
            Some(se) => {
                let fs = pseudo.brep_mut().add_unlinked_vertex_record(Vertex {
                    point: se.split,
                    tolerance: 0.0,
                    ..Vertex::default()
                })?;
                pseudo.insert_fillet_vertex(fs, FilletVertex::new(k, Some(corner)));
                let record = pseudo.fillet_vertex_mut(fs)?;
                record.set_point_class(PointClassType::Face, Some(EntityRef::Face(se.wall)));
                record.set_fillet_vertex_type(FilletVertexType::Precomputed);
                record.set_status(FilStatus::Processed);
                split_vertex = Some(fs);
                // tangent_side[1]: the rib's end is the tangent end, its start on the wall
                let (first_face, second_face) = if tangent_side[1] {
                    (Some(se.wall), end_face)
                } else {
                    (end_face, Some(se.wall))
                };
                vec![(start, Some(fs), first_face), (Some(fs), end, second_face)]
            }
            None => vec![(start, end, None)],
        };
        let mut ribs = Vec::new();
        for (from, to, face) in pieces {
            let rib = pseudo.make_fillet_edge(from, to, Some(corner))?;
            pseudo
                .fillet_edge_mut(rib)?
                .set_fillet_edge_type(FilletEdgeType::FilletXSideFace);
            let primary = need(
                eu1::primary_edgeuse(pseudo.brep(), rib)?,
                "end rib without primary edge use",
            )?;
            pseudo.set_edgeuse_fillet_geom(primary, Some(geometry))?;
            self.edges.push(rib);
            ribs.push((rib, face));
        }

        // In the mixed-cvxty case, pEndFace will be NULL when we arrive here
        // if both side edges have opposite convexity to the filleted edge, or
        // when the side edges lie on different faces at a multi-edge vertex.
        let mut multi_neighbor_end_face = false;
        let mut other_side_edgeuse = None;
        if end_face.is_none() {
            let [first, second] = sides;
            end_face = face_by_two_edgeuses(target, Some(first), Some(second), None)?;
            if end_face.is_none() {
                if total > 3 {
                    if seam_side[0] || seam_side[1] {
                        multi_neighbor_end_face = true;
                        // Pick the end face from the side edge that is not the seam (#2843).
                        let (pick, other) = if seam_side[0] {
                            (second, first)
                        } else {
                            (first, second)
                        };
                        end_face = eu1::face(target, pick)?;
                        extend_edge = eu1::edge(target, pick)?;
                        other_side_edgeuse = Some(other);
                    } else if same[0] || same[1] {
                        // A cusp side edge leaves the vertex along the filleted edge's tangent:
                        // the face between them narrows to a point there and the cliff face
                        // behind the cusp meets the other blend face tangentially, so there is
                        // no valid cap to build (#13156, #14134). Leave the caller's cusp
                        // handler to report NoRoom.
                        if super::cusp_side_edge(k, target, self)?.is_some() {
                            return Err(shape_not_built(OP, CornerShape::EndSideEdgesShareNoFace));
                        }
                        // Use the side edge that is a cliff edge (same == false): its edge use
                        // lies on the end face P, while the same-convexity side's edge use lies
                        // on the fillet's own side face S and its cap edge is OnExtendEdge along
                        // S ∩ P. Setting extend_edge to the cliff edge makes
                        // calc_edge_on_extended_edge intersect S with corner.end_face (P). No
                        // early gap check is run: the extended cap edge lies on extended P by
                        // construction and its rail vertex is computed after the trace.
                        let pick = if same[0] { second } else { first };
                        end_face = eu1::face(target, pick)?;
                        extend_edge = eu1::edge(target, pick)?;
                    } else {
                        multi_neighbor_end_face = true;
                        // Both are cliff edges. The cap lies on the end face's surface
                        // between the end rib and both side edges, so the end face is the
                        // one whose surface holds the other side edge (the gap check asks
                        // that of its extension). Upstream picks the first, which made an
                        // End beside two faces meeting tangentially (a bore's flat wall
                        // and its round bottom) depend on which of them came first round
                        // the vertex: the mirror image built and the part did not (#15768).
                        let (pick, other) =
                            if face_holds_edge(k, target, first, second, self.approx_tol_3d)? {
                                (first, second)
                            } else if face_holds_edge(k, target, second, first, self.approx_tol_3d)?
                            {
                                (second, first)
                            } else {
                                // Neither surface holds the whole other side edge (a wall whose
                                // slanted end overhangs a plate: the plate's corner edge runs on
                                // past the wall's end face, the wall's edge leaves the plate's end
                                // plane). The cap's edge along it, from the vertex to the rail's
                                // end, lies on the end face's surface only if the edge leaves the
                                // vertex in it: on the first face's surface, picked whatever, the
                                // cap was left off the result, refused as no closed solid (#17617,
                                // WR-783). Where both or neither leave so, the first, as upstream.
                                let tol_deg = crate::math::rad_to_deg(self.tangency_tol_radians);
                                if !edge_leaves_in_face(k, target, first, second, vertex, tol_deg)?
                                    && edge_leaves_in_face(
                                        k, target, second, first, vertex, tol_deg,
                                    )?
                                {
                                    (second, first)
                                } else {
                                    (first, second)
                                }
                            };
                        let (mut pick, mut other) = (pick, other);
                        end_face = eu1::face(target, pick)?;
                        // (not upstream) The end face lies across a side edge from the blend.
                        // Where the picked edge use runs on the blend's own face instead (the
                        // rail's face: a slanted side whose top edge meets an upright standing on
                        // the part), the rail lay in the end face's surface, its end was found far
                        // off along it and the corner was refused. The end face is then the face
                        // across one of the two side edges: the one the blended edge crosses most
                        // squarely at the vertex, which closes the blend's section. The face
                        // across the other side can run almost along the blended edge (the
                        // upright's back face, nearly flush with the slanted side), so the rail
                        // would meet it far off.
                        if super::is_fillet_side_face(target, filleted, end_face)? {
                            if let Some(across) =
                                squarest_end_face(k, target, filleted, [pick, other], vertex)?
                            {
                                if across.side == 1 {
                                    core::mem::swap(&mut pick, &mut other);
                                }
                                end_face = Some(across.face);
                            } else {
                                end_face = eu1::face(target, super::radial(target, pick)?)?;
                            }
                        }
                        extend_edge = eu1::edge(target, pick)?;
                        // (not upstream) The rail on the other side ends where it crosses that
                        // side's edge. Where the edge leaves the vertex off the end face's
                        // surface (a slanted side's top edge under an upright standing on the
                        // part, the end face the upright's side), that crossing lies off the end
                        // face, and the cap through it, the vertex and the other rail's end was
                        // left open: the result was refused as not a closed solid. The rail then
                        // ends on the end face's extended surface, as one beside a side edge of
                        // the blend's convexity does.
                        rail_ends_on_end_face(
                            k,
                            target,
                            pseudo,
                            &self.vertices,
                            &mut sides,
                            turned_back,
                            [pick, other],
                            end_face,
                            filleted,
                            vertex,
                            self.tangency_tol_radians,
                        )?;
                        other_side_edgeuse = Some(other);
                    }
                } else {
                    // Invalid brep topology (upstream): at most three edges, whose side edges
                    // share no face, as where an edge meeting the vertex twice is in the ring
                    // once
                    return Err(shape_not_built(OP, CornerShape::EndSideEdgesShareNoFace));
                }
            }
        }
        self.end_face = end_face;
        for &(piece, face) in &ribs {
            pseudo
                .fillet_edge_mut(piece)?
                .set_original_face(face.or(end_face));
        }
        if square_end.is_some() {
            // its rib and cap are on that plane, not on the end face's surface continued: the
            // rib has no face of the target to be inserted on
            self.extended_surface_patch = false;
            for &(piece, _) in &ribs {
                pseudo.fillet_edge_mut(piece)?.set_original_face(None);
            }
        }

        // compute how much to extend the sideSurface to make sure it covers the 'hole'
        let has_turned_back = turned_back.iter().any(Option::is_some);
        let mut do_extend = extend_edge.is_some() || has_turned_back;
        if ext_dist > EFF_ZERO && !do_extend && matches!(solver, SolverObject::ConstantRadius(_)) {
            ext_dist *= 0.1; // use only a small extension
            do_extend = true; // for constant radius only
        }
        if has_turned_back && turned_back_past > EFF_ZERO {
            let needed = 2.0 * turned_back_past;
            if needed > ext_dist {
                ext_dist = needed;
            }
        }

        // When a surface extension is needed to define the endFace shape,
        // build and save it.
        let mut new_extend_face = None;
        if do_extend {
            let face = need(end_face, "extended end face is null")?;
            // create an extended surface large enough to fill in the endCap requirements
            // At a tangent end the end face is continued as itself: the end rib's shape
            // there depends on how its curvature differs from the rail's face across the
            // seam, which a linear (G1) extension would not keep (tangency-labs/smlib@856b54e).
            let tangent_end = mixed && (tangent_side[0] || tangent_side[1]);
            // A cylindrical end wall is trimmed, not reshaped. This includes an
            // unlabelled rational cylinder: mirroring its circular boundary span
            // would move the neighbouring wall off its original cylinder.
            let end_surface = need(
                target.face(face)?.surface.as_ref(),
                "end face without surface",
            )?;
            let extension = if tangent_end || cylindrical_end_wall(k, end_surface)? {
                crate::surface::extend::Continuity::Natural
            } else {
                crate::surface::extend::Continuity::Tangent
            };
            let tangent_seam = match extend_edge {
                Some(edge)
                    if tangent_end
                        && tangent_side[0] != tangent_side[1]
                        && !has_turned_back
                        && !self.roll_over
                        && seam.is_none()
                        && total == 3
                        && pseudo.geoms().len() == 1
                        && matches!(solver, SolverObject::ConstantRadius(_)) =>
                {
                    let (eu, other) = if tangent_side[0] {
                        (sides[0], sides[1])
                    } else {
                        (sides[1], sides[0])
                    };
                    let other_on_end = match eu1::edge(target, other)? {
                        Some(other) => edge::edgeuse_of_face(target, other, Some(face))?.is_some(),
                        None => false,
                    };
                    other_on_end.then_some((edge, eu))
                }
                _ => None,
            };
            // If the tangent seam is a foot of a previous rolling ball,
            // both the rail solve and the cap need the very same continuation.
            let continued = match (tangent_seam, &mut *solver) {
                (Some((edge, eu)), SolverObject::ConstantRadius(cr))
                    if eu1::edge(target, eu)? == Some(edge) =>
                {
                    foot::continuation(
                        k,
                        target,
                        cr.as_mut(),
                        face,
                        eu,
                        edge,
                        vertex,
                        self.this_approx_tol_3d(),
                    )?
                }
                _ => None,
            };
            self.continued_foot = None;
            let new_surface = if let (Some((edge, eu)), Some(foot)) = (tangent_seam, continued) {
                solver.base_mut().foot_trims.insert(eu, foot.trim);
                self.continued_foot = Some(Box::new((edge, foot.curve)));
                foot.surface
            } else {
                let angle = crate::math::rad_to_deg(self.tangency_tol_radians);
                // The other rail can also end inside a circular section
                // with a separate plane at the opposite end.
                let along = match tangent_seam {
                    Some((edge, _))
                        if opposite_end_has_own_plane(k, target, filleted, vertex, angle)? =>
                    {
                        Some(edge)
                    }
                    _ => None,
                };
                let surface = need(
                    target.face(face)?.surface.as_ref(),
                    "end face without surface",
                )?;
                let extension_sides = match along {
                    Some(edge) => tangent_end_extension_sides(k, target, surface, face, edge)?,
                    _ => &BoxSide::ALL,
                };
                self.end_extension = Some(reach::EndExtension {
                    face,
                    sides: extension_sides,
                    how: extension,
                    distance: ext_dist,
                });
                surface
                    .extended_sides(k, extension_sides, extension, ext_dist)?
                    .surface
            };
            // Copy pNewSurface, when possible as an analytic surface
            let new_extend_surface = new_surface.copy_and_add_analytics(k)?;
            // If AddExtendedOriginalSurface() deleted pNewExtendSurface, then
            // pEndFace already had an extended surface, and we don't have to
            // deal with it anymore.
            if Self::add_extended_original_surface_with_map(
                extended_surfaces,
                face,
                new_extend_surface,
            ) {
                new_extend_face = Some(face);
            }
        }

        // Not upstream (#10876): across the cliff's tangent seam the wall is continued as
        // itself, whether or not the end face is, so that it holds the rib's piece and the
        // cap's past its own boundary (S is on its continuation, r2 - h past W)
        if let Some(se) = seam {
            let surface = need(
                target.face(se.wall)?.surface.as_ref(),
                "the wall without surface",
            )?;
            let new_surface = surface
                .extended_sides(
                    k,
                    &BoxSide::ALL,
                    crate::surface::extend::Continuity::Natural,
                    ext_dist,
                )?
                .surface
                .copy_and_add_analytics(k)?;
            Self::add_extended_original_surface_with_map(extended_surfaces, se.wall, new_surface);
        }

        // When adding an endSurface to fill the 'hole',
        // set up the topology for the end cap.
        if mixed {
            // add a filletVertex at the origVertex location
            let fv = pseudo.brep_mut().add_unlinked_vertex_record(Vertex {
                point: Point3::ZERO,
                tolerance: 0.0,
                ..Vertex::default()
            })?;
            pseudo.insert_fillet_vertex(fv, FilletVertex::new(k, Some(corner)));
            pseudo
                .fillet_vertex_mut(fv)?
                .set_point_class(PointClassType::Vertex, Some(EntityRef::Vertex(vertex)));
            pseudo
                .fillet_vertex_mut(fv)?
                .set_fillet_vertex_type(FilletVertexType::OnVertex);
            self.vertices.push(fv);

            let v = |i: usize| -> Result<VertexId> {
                need(self.vertices.get(i).copied(), "corner vertex index")
            };
            let (v0, v1, v2) = (v(0)?, v(1)?, v(2)?);

            let rib_index = self.edges.len().saturating_sub(1);
            // Not upstream: a rail rolled onto a face whose foot edge turns back at the rolled-over
            // edge's vertex ends inside that face; the cap's edge from it runs along the foot
            // edge's continuation to that vertex, then along the side edge (`TurnedBack`)
            self.turned_back_arcs = [None, None];
            let cap_splits = if let Some(end) = end_face {
                [
                    if turned_back[0].is_none() {
                        rolled_cap_split(k, target, pseudo, solver.base(), v0, end, vertex)?
                    } else {
                        None
                    },
                    if turned_back[1].is_none() {
                        rolled_cap_split(k, target, pseudo, solver.base(), v1, end, vertex)?
                    } else {
                        None
                    },
                ]
            } else {
                [None, None]
            };
            let edge2 = if let Some(split) = cap_splits[1] {
                let original = need(eu1::edge(target, sides[1])?, "cap side without edge")?;
                let pieces = split_rolled_cap(k, pseudo, corner, original, [v1, v2], split, true)?;
                self.edges.extend(pieces);
                need(pieces.last().copied(), "split cap without edge")?
            } else if let Some(tb) = turned_back[1] {
                let f = turned_back_vertex(k, pseudo, corner, tb)?;
                self.vertices.push(f);
                let arc = pseudo.make_fillet_edge(Some(v1), Some(f), Some(corner))?;
                let fe = pseudo.fillet_edge_mut(arc)?;
                fe.set_fillet_edge_type(FilletEdgeType::OnExtendEdge);
                fe.set_original_edge(Some(tb.edge));
                fe.set_original_face(Some(tb.face));
                self.edges.push(arc);
                *need(self.turned_back_arcs.get_mut(1), "rail index")? = Some(arc);
                let line = pseudo.make_fillet_edge(Some(f), Some(v2), Some(corner))?;
                pseudo
                    .fillet_edge_mut(line)?
                    .set_fillet_edge_type(FilletEdgeType::OnEdge);
                if total <= 3 {
                    topo_edges.push(Some(pseudo_edge(line)));
                }
                let original = eu1::edge(target, sides[1])?;
                pseudo.fillet_edge_mut(line)?.set_original_edge(original);
                let face1 = eu1::face(target, sides[1])?;
                pseudo.fillet_edge_mut(line)?.set_original_face(face1);
                self.edges.push(line);
                line
            } else {
                // Add 1st fillet edge from expected rail2/sideEdge2 intersection to origVertex
                let edge2 = pseudo.make_fillet_edge(Some(v1), Some(v2), Some(corner))?;
                if pseudo.fillet_vertex(v1)?.fillet_vertex_type()
                    == FilletVertexType::RailXExtendedEdgeuse
                    || tangent_side[1]
                {
                    let fe = pseudo.fillet_edge_mut(edge2)?;
                    fe.set_fillet_edge_type(FilletEdgeType::OnExtendEdge);
                    fe.set_original_edge(extend_edge);
                } else {
                    pseudo
                        .fillet_edge_mut(edge2)?
                        .set_fillet_edge_type(FilletEdgeType::OnEdge);
                    if total <= 3 {
                        // Register this edge and process it later
                        // when removing topological vertices
                        topo_edges.push(Some(pseudo_edge(edge2)));
                    }
                    let original = eu1::edge(target, sides[1])?;
                    pseudo.fillet_edge_mut(edge2)?.set_original_edge(original);
                }
                let face1 = eu1::face(target, sides[1])?;
                pseudo.fillet_edge_mut(edge2)?.set_original_face(face1);
                self.edges.push(edge2);
                edge2
            };

            let edge1 = if let Some(split) = cap_splits[0] {
                let original = need(eu1::edge(target, sides[0])?, "cap side without edge")?;
                let pieces = split_rolled_cap(k, pseudo, corner, original, [v2, v0], split, false)?;
                self.edges.extend(pieces);
                need(pieces.first().copied(), "split cap without edge")?
            } else if let Some(tb) = turned_back[0] {
                let f = turned_back_vertex(k, pseudo, corner, tb)?;
                self.vertices.push(f);
                let line = pseudo.make_fillet_edge(Some(v2), Some(f), Some(corner))?;
                pseudo
                    .fillet_edge_mut(line)?
                    .set_fillet_edge_type(FilletEdgeType::OnEdge);
                if total <= 3 {
                    topo_edges.push(Some(pseudo_edge(line)));
                }
                let original = eu1::edge(target, sides[0])?;
                pseudo.fillet_edge_mut(line)?.set_original_edge(original);
                let face0 = eu1::face(target, sides[0])?;
                pseudo.fillet_edge_mut(line)?.set_original_face(face0);
                self.edges.push(line);
                let arc = pseudo.make_fillet_edge(Some(f), Some(v0), Some(corner))?;
                let fe = pseudo.fillet_edge_mut(arc)?;
                fe.set_fillet_edge_type(FilletEdgeType::OnExtendEdge);
                fe.set_original_edge(Some(tb.edge));
                fe.set_original_face(Some(tb.face));
                self.edges.push(arc);
                *need(self.turned_back_arcs.get_mut(0), "rail index")? = Some(arc);
                line
            } else {
                // Add 2nd fillet edge from origVertex to other expected rail1/sideEdge intersection
                let edge1 = pseudo.make_fillet_edge(Some(v2), Some(v0), Some(corner))?;
                if pseudo.fillet_vertex(v0)?.fillet_vertex_type()
                    == FilletVertexType::RailXExtendedEdgeuse
                    || tangent_side[0]
                {
                    let fe = pseudo.fillet_edge_mut(edge1)?;
                    fe.set_fillet_edge_type(FilletEdgeType::OnExtendEdge);
                    fe.set_original_edge(extend_edge);
                } else {
                    pseudo
                        .fillet_edge_mut(edge1)?
                        .set_fillet_edge_type(FilletEdgeType::OnEdge);
                    if total <= 3 {
                        topo_edges.push(Some(pseudo_edge(edge1)));
                    }
                    let original = eu1::edge(target, sides[0])?;
                    pseudo.fillet_edge_mut(edge1)?.set_original_edge(original);
                }
                let face0 = eu1::face(target, sides[0])?;
                pseudo.fillet_edge_mut(edge1)?.set_original_face(face0);
                self.edges.push(edge1);
                edge1
            };
            // The cap's face is oriented at the corner's vertex from the edges before and after
            // it (`MakeFaceBrep` reads the second and third edges): with a turned-back rail 2,
            // the loop starts after the end rib.
            if turned_back[1].is_some() || cap_splits[1].is_some() {
                // the edges from the end rib on, the rib moved to their end
                let rotated: Vec<EdgeId> = self
                    .edges
                    .iter()
                    .take(rib_index)
                    .chain(self.edges.iter().skip(rib_index.saturating_add(1)))
                    .chain(self.edges.get(rib_index))
                    .copied()
                    .collect();
                self.edges = rotated;
            }

            // Not upstream: a chamfer into a plane E past the seam in a plane W runs on into E
            // (`RunsIntoEndFace`): the cap's corner leaves the vertex for E's edge on W, its
            // edges from there run in W and E
            // (`square_end` is only ever a linear chamfer's between planes: see above)
            if let Some(se) = square_end {
                let blended = edge_of(target, filleted)?;
                let into = tangent_leaving_vertex(k, target, blended, vertex)?;
                {
                    let outward = (-into)
                        .unitize()
                        .map_err(|_| run_into(CornerStep::EndFaceRunIntoNoDirection))?;
                    // edge1 runs v2 -> v0 (rail 0's side), edge2 v1 -> v2 (rail 1's)
                    let (on_end_face, on_wall, wall_end) = if square_rail == 0 {
                        (edge1, edge2, v1)
                    } else {
                        (edge2, edge1, v0)
                    };
                    for (e, face) in [(on_end_face, se.end_face), (on_wall, se.wall)] {
                        let fe = pseudo.fillet_edge_mut(e)?;
                        fe.set_fillet_edge_type(FilletEdgeType::Precomputed);
                        fe.set_original_edge(None);
                        fe.set_original_face(Some(face));
                    }
                    let record = pseudo.fillet_vertex_mut(v2)?;
                    record.set_point_class(PointClassType::Edge, Some(EntityRef::Edge(se.middle)));
                    record.set_fillet_vertex_type(FilletVertexType::Precomputed);
                    self.runs_into_end_face = Some(RunsIntoEndFace {
                        end_face: se.end_face,
                        middle: se.middle,
                        outward,
                        wall_end,
                        on_edge: v2,
                        on_wall,
                        on_end_face,
                    });
                }
            }

            // When endFace connects to more than the filletSurface and 1 other Face,
            // check for gaps
            // Not upstream (#10876): the End across the cliff's tangent seam keeps S, and
            // its cap is split there
            if let Some(se) = seam {
                let fs = need(split_vertex, "the seam's split vertex")?;
                let end_face = need(end_face, "the seam cap's end face")?;
                self.vertices.push(fs);
                let tangent_at_end = tangent_side[1];
                self.seam_cap = Some(crate::blend::fillet_corner::p3::SeamCap {
                    split_vertex: fs,
                    rail_vertex: if tangent_at_end { v0 } else { v1 },
                    end_face,
                    wall: se.wall,
                    seam_point: se.at,
                });
            }

            if multi_neighbor_end_face {
                return Ok(Some(Nx1GapCheck {
                    edge1,
                    edge2,
                    extended_face: new_extend_face,
                    other_side_edgeuse,
                }));
            }
        }
        Ok(None)
    }
}
