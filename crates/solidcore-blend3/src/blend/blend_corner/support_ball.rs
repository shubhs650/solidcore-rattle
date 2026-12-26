// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::support_ball` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::blend_corner::support_ball::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_corner::ball::{
    bad_input, bad_setup, ball_triangle_face, defect, edge_use_without_edge, face_without_surface,
    missing_defect, solver_input, solver_of_edgeuse_or_mate, unbuildable, unbuildable_missing,
    BallSolvers,
};
use crate::blend::blend_corner::{BlendCorner, BlendCornerEvent, BlendEnd, BlendTurn};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, nurbs_curve};
use crate::blend::fillet_corner::p3::{CornerPatchEnv, FilletCorner, FilletCornerKind};
use crate::blend::fillet_corner::topology::{find_side_edgeuse, new_corner_vertex};
use crate::blend::fillet_custom_solver::{offset_local_point_solve, offset_natural_uv_domain};
use crate::blend::fillet_exact::{BlendQuadric, QuadricKind};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilStatus, FilletBrep, FilletCornerId, FilletEdgeType, FilletGeomId,
    FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_geom::p4::set_edge_curve;
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverType, FilletSurfaceGeneratorType};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::curve::curve::Curve;
use crate::error::blend::{CornerInput, CornerStep, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Result};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::SrfIndex;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::Surface;
use crate::surface::torus::{Torus, TorusOptions};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face2;
use crate::topology::{vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

/// The blend corner that builds the support change `ring`, `geometry` at `corner`'s vertex,
/// on its edge uses.
#[must_use]
pub fn support_ball_corner_of(
    corner: &FilletCorner,
    ring: SupportRing,
    geometry: &SupportGeometry,
) -> FilletCorner {
    let mut made = FilletCorner::new(
        FilletCornerKind::NByTwo,
        corner.vertex,
        corner.solver_eus.clone(),
        corner.all_eus.clone(),
        corner.approx_tol_3d,
        corner.tangency_tol_radians,
    );
    made.blend = Some(BlendCorner {
        event: BlendCornerEvent::SupportBall,
        turn: BlendTurn::Mitre,
        end: BlendEnd::OnEndFace,
    });
    made.support_ball = Some(SupportBall {
        ring,
        geometry: *geometry,
        patches: Vec::new(),
    });
    made
}

/// The support change's two faces and the curves of its edges on them (`Vb-Pb` on G,
/// `Py-Vs` on Y, `Pb-Py`), before the edges' own kinds compute the end sections: the torus
/// about Y's axis from C0's section to C's, its contacts with G and Y, keeping its
/// definition (the section revolved about the axis on G, [`CornerDefinition::swept`]); and
/// the sphere's patch on C's ball between its contacts, keeping the Ball's definition.
///
/// # Errors
///
/// `SM_ERR` where the corner is not as its topology made it, a face's corner is farther
/// than the tolerance from its vertex, an edge's curve is not one of the torus's sides, or
/// the sphere's patch is not one triangle; those of the surfaces, their definitions and
/// their loops.
#[allow(clippy::too_many_lines)] // the two faces in turn
pub fn support_ball_edge_geom(
    k: &Kernel,
    target: &Brep,
    pseudo: &mut FilletBrep,
    corner: &mut FilletCorner,
) -> Result<()> {
    let tol = corner.approx_tol_3d;
    let (geo, ring) = {
        let sb = corner
            .support_ball
            .as_mut()
            .ok_or_else(|| bad_input(OP_BUILD, CornerInput::EventNotSet, None))?;
        sb.patches.clear();
        (sb.geometry, sb.ring)
    };
    let &[_, pb, py, vs, vb] = corner.vertices.as_slice() else {
        return Err(bad_input(OP_BUILD, CornerInput::TopologyMismatch, None));
    };
    let &[_, on_floor, _, _, on_cyl, inner] = corner.edges.as_slice() else {
        return Err(bad_input(OP_BUILD, CornerInput::TopologyMismatch, None));
    };
    let (p_vb, p_vs, p_pb, p_py) = (
        pseudo.vertex_point(vb)?,
        pseudo.vertex_point(vs)?,
        pseudo.vertex_point(pb)?,
        pseudo.vertex_point(py)?,
    );
    let r = geo.radius;

    // the torus: u about the axis from C0 to C, v round the tube from its contact with Y to
    // its contact with G (or back)
    let x = (geo.seam_centre - geo.origin).unitize()?;
    let to_c = geo.centre - geo.origin;
    let y = (to_c - x * to_c.dot(x)).unitize()?;
    let z = x.cross(y);
    let turn_deg = rad_to_deg(det::atan2(to_c.dot(y), to_c.dot(x)));
    if turn_deg <= 0.0 {
        return Err(unbuildable(OP_BUILD, CornerStep::SweptTorusOffVertex));
    }
    let v_floor = if geo.floor_out.dot(z) < 0.0 {
        270.0
    } else {
        90.0
    };
    let v_cyl = if geo.cylinder_out < 0.0 {
        180.0
    } else if v_floor > 180.0 {
        360.0
    } else {
        0.0
    };
    let domain = Extent2d::from_bounds(
        0.0,
        smin(v_floor, v_cyl),
        turn_deg,
        if v_floor > v_cyl { v_floor } else { v_cyl },
    );
    let mut frame = Axis2Placement::default();
    frame.set_canonical(geo.origin, x, y)?;
    // the rounds take material off: the torus's normal out of its tube is out of the
    // material
    let torus = Torus::create_canonical(
        k,
        &frame,
        geo.major,
        r,
        TorusOptions {
            swap_uv: false,
            inside_out: false,
            circle_nurb: None,
        },
        Some(&domain),
    )?;
    for (uv, want) in [
        (Point2::new(0.0, v_floor), p_vb),
        (Point2::new(0.0, v_cyl), p_vs),
        (Point2::new(turn_deg, v_floor), p_pb),
        (Point2::new(turn_deg, v_cyl), p_py),
    ] {
        if torus.evaluate_step_point(uv)?.distance(want) > tol {
            return Err(unbuildable(OP_BUILD, CornerStep::SweptTorusOffVertex));
        }
    }
    let mut surface = Surface::from(torus);
    let floor_surface = face2::surface(target, ring.floor)?
        .ok_or_else(|| face_without_surface(OP_BUILD, ring.floor))?;
    let definition = CornerDefinition::swept(
        k,
        floor_surface,
        geo.origin,
        z,
        [geo.seam_centre, geo.centre],
        r,
        tol,
    )?;
    definition.recertify(k, &surface)?;
    surface.set_corner_definition(definition);
    let torus_face = natural_loop(k, surface)?;
    if torus_face.curves_3d.len() != 4 {
        return Err(defect(
            OP_BUILD,
            "the torus's natural loop is not four curves, though its domain is a quarter of \
             its tube over a turn of less than half its circle",
        ));
    }
    for (e, a, b) in [
        (on_floor, p_vb, p_pb),
        (on_cyl, p_py, p_vs),
        (inner, p_pb, p_py),
    ] {
        let curve = curve_between(k, &torus_face.curves_3d, a, b, tol)?
            .ok_or_else(|| unbuildable_missing(OP_BUILD, CornerStep::SweptArcNotFound))?;
        set_edge_curve(pseudo.brep_mut(), e, Some(curve))?;
    }

    // the sphere's patch: C's ball between its contacts with H, G and Y
    let dirs = [
        (geo.on_between - geo.centre).unitize()?,
        (geo.on_floor - geo.centre).unitize()?,
        (geo.on_cylinder - geo.centre).unitize()?,
    ];
    let mut ball = None;
    for turn in 0..3 {
        let d = |i: usize| dirs.get((i + turn) % 3).copied().unwrap_or(Vec3::ZERO);
        if let Some(s) = ball_triangle_face(k, geo.centre, r, &[d(0), d(1), d(2)], false)? {
            ball = Some(s);
            break;
        }
    }
    let ball =
        ball.ok_or_else(|| unbuildable_missing(OP_BUILD, CornerStep::BallPatchNormalUndecided))?;
    let mut ball_face = natural_loop(k, ball)?;
    if ball_face.curves_3d.len() != 3 {
        return Err(defect(
            OP_BUILD,
            "the sphere's triangular patch's natural loop is not three curves, though the \
             patch's side at its pole is a point, left out of its loop",
        ));
    }
    let boundary = ball_face
        .curves_3d
        .iter()
        .map(|c| nurbs_curve(c).cloned())
        .collect::<Result<_>>()?;
    let definition = CornerDefinition::ball(geo.centre, r, boundary)?;
    definition.recertify(k, &ball_face.surface)?;
    ball_face.surface.set_corner_definition(definition);

    if let Some(sb) = corner.support_ball.as_mut() {
        sb.patches = vec![torus_face, ball_face];
    }
    Ok(())
}
