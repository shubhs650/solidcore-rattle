// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::chamfer` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::blend_corner::chamfer::*;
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

// ---- the corner's geometry ---------------------------------------------------------------

/// The corner's vertices at their exact points (after the base's vertex geometry): the
/// crossings `X_i` (`corner.vertices[i]`, on face i), each solved as its rails' crossing
/// and required within the corner's tolerance of its exact point (the solver and the
/// closed form build the same chamfers); and at a mitre M (the bevel topology's centre,
/// after them), which nothing else computes (the pinned corner finds it while marching
/// the mitres), set and processed.
///
/// # Errors
///
/// `SM_ERR` where the corner is not as its topology made it or a solved crossing is not
/// at its exact point; [`SolidError::null_pointer`] without the event.
pub fn place_chamfer_vertices(pseudo: &mut FilletBrep, corner: &FilletCorner) -> Result<()> {
    let event = &corner
        .chamfer_corner
        .as_ref()
        .ok_or_else(|| bad_input(OP_PLACE, CornerInput::EventNotSet, None))?
        .definition;
    let count = event.crossings.len();
    if corner.vertices.len() != count + usize::from(event.mitre.is_some()) {
        return Err(bad_input(OP_PLACE, CornerInput::TopologyMismatch, None));
    }
    for (&fv, &x) in corner.vertices.iter().zip(&event.crossings) {
        if !pseudo.fillet_vertex(fv)?.is_processed() {
            return Err(bad_input(
                OP_PLACE,
                CornerInput::VertexNotProcessed,
                Some(EntityRef::Vertex(fv)),
            ));
        }
        if pseudo.vertex_point(fv)?.distance(x) > corner.approx_tol_3d {
            return Err(unbuildable(OP_PLACE, CornerStep::ChamferCrossingOffExact));
        }
        pseudo.set_vertex_point(fv, x)?;
    }
    if let (Some(m), Some(&fv)) = (event.mitre, corner.vertices.get(count)) {
        pseudo.set_vertex_point(fv, m)?;
        pseudo
            .fillet_vertex_mut(fv)?
            .set_status(FilStatus::Processed);
    }
    Ok(())
}

/// Continue the chamfers' surfaces that end at a rail short of the corner's mitre point
/// ([`FilletCorner::chamfer_reach`], noted by [`chamfer_corner_edge_geom`]) so that each holds
/// its point ([`reaching`]): after the rails are trimmed, before the faces are made. A surface
/// two corners continue is continued by each in turn, on the same parameters.
///
/// # Errors
///
/// Those of [`reaching`] and of the fillet geometry's lookups.
pub fn continue_chamfer_surfaces(
    k: &Kernel,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
) -> Result<()> {
    let tol = corner.approx_tol_3d;
    for (g, point) in std::mem::take(&mut corner.chamfer_reach) {
        let Some(surface) = pseudo.geom(g)?.fillet_surface(None)?.cloned() else {
            continue;
        };
        if let Some(longer) = reaching(k, &surface, point, tol)? {
            if let Some(slot) = pseudo.geom_mut(g)?.fillet_surface_mut(None)? {
                *slot = longer;
            }
        }
    }
    Ok(())
}

/// The corner's edges as exact lines (before the edges' own kinds compute theirs): each
/// edge of the corner (the mitres X_i-M, or the facet's sides X_i-X_(i+1)) is the line
/// between its exact vertices, its UV curve on each chamfer it bounds the exact line in
/// that chamfer's plane, and it is precomputed. At a facet its plane, oriented out of the
/// material, and its loop are kept in [`FilletCorner::chamfer_corner`] for the patch.
///
/// # Errors
///
/// `SM_ERR` where the corner is not as its topology made it or a chamfer's surface is not
/// affine in its parameters along an edge; [`SolidError::null_pointer`] for missing
/// topology or geometry; those of the curve and surface constructions.
#[allow(clippy::too_many_lines)] // one construction
pub fn chamfer_corner_edge_geom(
    k: &Kernel,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
) -> Result<()> {
    let Some(event) = corner.chamfer_corner.as_mut() else {
        return Err(bad_input(OP_EDGES, CornerInput::EventNotSet, None));
    };
    let mitre = event.definition.is_mitre();
    let mut size = 1.0_f64;
    for p in event
        .definition
        .crossings
        .iter()
        .chain(event.definition.mitre.iter())
    {
        size = size.max(1.0 + p.max_dimension());
    }
    // the facet's plane is ours, exact to rounding; a chamfer's surface is the solver's,
    // which holds its plane to the corner's tolerance (as its crossings, which
    // place_chamfer_vertices holds to the same)
    let exact = GATE * size;
    let solved = corner.approx_tol_3d.max(exact);
    let mut reach = Vec::new();
    let edge_type = if mitre {
        FilletEdgeType::FilletXFillet
    } else {
        FilletEdgeType::CrossSection
    };
    for &e in &corner.edges {
        if pseudo.fillet_edge(e)?.fillet_edge_type() != edge_type {
            return Err(bad_input(
                OP_EDGES,
                CornerInput::TopologyMismatch,
                Some(EntityRef::Edge(e)),
            ));
        }
        let start = edge::vertex(pseudo.brep(), e)?.ok_or_else(|| {
            bad_setup(
                OP_EDGES,
                FilletSetUp::EdgeVertices,
                Some(EntityRef::Edge(e)),
            )
        })?;
        let end = edge::other_vertex(pseudo.brep(), e, Some(start))?.ok_or_else(|| {
            bad_setup(
                OP_EDGES,
                FilletSetUp::EdgeVertices,
                Some(EntityRef::Edge(e)),
            )
        })?;
        let (p, q) = (pseudo.vertex_point(start)?, pseudo.vertex_point(end)?);
        let line = Curve::from(Line::create_line_segment(3, p, q, None)?);
        let ivl = line.natural_interval();
        let span = [ivl.min(), ivl.max()];
        let prim = eu1::primary_edgeuse(pseudo.brep(), e)?.ok_or_else(|| {
            bad_setup(
                OP_EDGES,
                FilletSetUp::PrimaryEdgeUse,
                Some(EntityRef::Edge(e)),
            )
        })?;
        let mate = eu1::mate(pseudo.brep(), prim)?.ok_or_else(|| {
            bad_setup(
                OP_EDGES,
                FilletSetUp::PrimaryEdgeUseMate,
                Some(EntityRef::Edgeuse(prim)),
            )
        })?;
        for eu in [prim, mate] {
            let Some(g) = pseudo.fillet_edgeuse(eu)?.fillet_geom() else {
                continue; // the facet's side of a facet edge: the patch's own loop
            };
            let surface = pseudo
                .geom(g)?
                .fillet_surface(None)?
                .ok_or_else(|| {
                    solver_input(
                        OP_EDGES,
                        SolverFailure::FilletGeomWithoutSurface { fillet_geom: g },
                        None,
                    )
                })?
                .clone();
            // a mitre line of chamfers of both convexities ends past the surface's rail:
            // its UV line is taken on the surface continued, which keeps its parameters,
            // and the chamfer's own surface is continued once its rails are trimmed
            // ([`continue_chamfer_surfaces`])
            let mut surface = surface;
            for end in [p, q] {
                if let Some(longer) = reaching(k, &surface, end, solved)? {
                    reach.push((g, end));
                    surface = longer;
                }
            }
            // the chamfer's surface is its solver's; its feet are searches and its
            // parameters need not be affine along the line
            let uv = uv_line(k, &surface, p, q, span, solved)?.ok_or_else(|| {
                SolidError::blend(
                    OP_EDGES,
                    BlendFailure::CornerUnbuildable(CornerStep::ChamferSurfaceOffEdgeLine),
                )
            })?;
            pseudo.set_edgeuse_uv_curve(eu, Some(uv), true, true)?;
            pseudo.geom_mut(g)?.add_side_fillet_edgeuse(eu);
        }
        set_edge_curve(pseudo.brep_mut(), e, Some(line))?;
        pseudo
            .fillet_edge_mut(e)?
            .set_fillet_edge_type(FilletEdgeType::Precomputed);
    }
    corner.chamfer_reach = reach;
    if mitre {
        return Ok(());
    }
    if let Some(patch) = event.definition.patch.clone() {
        return patch_faces(event, &patch);
    }

    // the facet: its plane through the crossings, its normal out of the material, the
    // loop counterclockwise about it
    let xs = &event.definition.crossings;
    // classify_chamfer gives a facet event (neither a mitre nor a patch) its unit normal
    let normal = event
        .definition
        .facet_normal
        // the site reports a missing facet normal as a failed check, `SM_ERR`
        .ok_or_else(|| bad_input_status(OP_EDGES, CornerInput::FacetNormalNotSet, SM_ERR))?
        .unitize()
        .map_err(|cause| bad_input_caused(OP_EDGES, CornerInput::EventMalformed, None, cause))?;
    let count = xs.len();
    let mut centre = Vec3::default();
    for x in xs {
        centre += *x;
    }
    let centre = centre * (1.0 / count as f64);
    let first = xs
        .first()
        .copied()
        .ok_or_else(|| bad_input(OP_EDGES, CornerInput::EventMalformed, None))?;
    let x_axis = (first - centre - normal * (first - centre).dot(normal))
        .unitize()
        .map_err(|cause| bad_input_caused(OP_EDGES, CornerInput::EventMalformed, None, cause))?;
    let y_axis = normal.cross(x_axis);
    let uv_of = |p: Point3| Point2::new((p - centre).dot(x_axis), (p - centre).dot(y_axis));
    let (mut lo, mut hi) = (
        Point2::new(f64::MAX, f64::MAX),
        Point2::new(f64::MIN, f64::MIN),
    );
    for x in xs {
        let w = uv_of(*x);
        lo = Point2::new(lo.x.min(w.x), lo.y.min(w.y));
        hi = Point2::new(hi.x.max(w.x), hi.y.max(w.y));
    }
    let pad = 0.1 * (hi.x - lo.x).max(hi.y - lo.y);
    let domain = Extent2d::from_bounds(lo.x - pad, lo.y - pad, hi.x + pad, hi.y + pad);
    let mut plane = Plane::new(centre, x_axis, y_axis, Vec2::new(1.0, 1.0), &domain);
    plane.make_nurb()?;
    let surface = Surface::from(plane);

    // the loop: the facet's sides in ring order, turned counterclockwise about the normal
    let mut area = 0.0;
    for (x, y) in xs.iter().zip(xs.iter().cycle().skip(1)) {
        let (a, b) = (uv_of(*x), uv_of(*y));
        area += a.x * b.y - b.x * a.y;
    }
    let mut order: Vec<Point3> = xs.clone();
    if area < 0.0 {
        order.reverse();
    }
    let mut curves_3d = Vec::new();
    let mut uv_curves = Vec::new();
    let mut orients = Vec::new();
    for (&p, &q) in order.iter().zip(order.iter().cycle().skip(1)) {
        // the side's line, as the corner's edge from p to q, run as the loop runs
        let curve = Curve::from(Line::create_line_segment(3, p, q, None)?);
        let ivl = curve.natural_interval();
        let uv = uv_line(k, &surface, p, q, [ivl.min(), ivl.max()], exact)?
            .ok_or_else(|| unbuildable(OP_EDGES, CornerStep::ChamferFacetOffPlane))?;
        curves_3d.push(curve);
        uv_curves.push(uv);
        orients.push(OrientType::Same);
    }
    event.faces = vec![CornerFace {
        surface,
        curves_3d,
        uv_curves,
        orients,
    }];
    Ok(())
}
