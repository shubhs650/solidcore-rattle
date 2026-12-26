// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_cliff_overflow` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::blend::fillet_cliff_overflow::*;
pub(crate) use ::solidcore_brep5::blend::fillet_cliff_overflow::*;
use crate::methods::*;

use std::collections::BTreeSet;

use crate::blend::fillet_overflow::{PLANAR_NORMAL, PLANE_AXIS};
use crate::blend::ids::FilletErrorType;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::NoRoomReason;
use crate::error::blend::{BlendFailure, OverflowDrop, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::BrepFaceServices;
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::plane::Plane;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::{SurfaceKind, TsectCurveType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p3::{delete_face, with_kernel_callbacks, DeleteFaceOptions};
use crate::topology::brep::p7::{make_face_with_curves, FaceCurvesInput};
use crate::topology::brep::planar_section::face_planar_section_curves;
use crate::topology::brep_cache::CacheObject;
use crate::topology::topology_traverser::Marks;
use crate::topology::{edge, face, vertex, Brep, EdgeId, FaceId, VertexId};

/// The face over the loop `lp` on `surface`, anticlockwise
/// by the loop's signed area in the surface's parameters, made in `region`'s infinite
/// region.
///
/// # Errors
/// [`BlendFailure::OverflowPointDoesNotDrop`] (`SM_ERR`) for a failed drop; those of the
/// samples and the face construction.
pub fn face_of_loop(
    k: &mut Kernel,
    region: &mut Brep,
    surface: Surface,
    lp: Vec<LoopCurve>,
) -> Result<FaceId> {
    // anticlockwise on the surface: the loop's points in its parameters, by their signed
    // area
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let mut uvs: Vec<Point2> = Vec::new();
    for c in &lp {
        let mut along = Vec::new();
        samples(k, &c.curve, 8, &mut along)?;
        if c.orient == OrientType::Opposite {
            along.reverse();
        }
        let count = along.len().saturating_sub(1);
        for &p in along.iter().take(count) {
            let dropped =
                surface.drop_point::<NoObject>(k, p, &domain, &DropPointOptions::default())?;
            if !dropped.success {
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::OverflowPointDoesNotDrop(OverflowDrop::LoopSampleOntoSurface),
                ));
            }
            uvs.push(dropped.result_uv);
        }
    }
    let made = face_over_uv_loop(k, region, surface, lp, &uvs, &domain)?;
    made.ok_or_else(|| {
        null_defect(
            "making a section end's face from its loop succeeded without a face: \
             `MakeFaceWithCurves` hands back the face its face construction made, which \
             fails where it makes none",
        )
    })
}

/// The face over the loop `lp` on `surface`, made in `region`'s infinite region over the
/// parameter domain `domain`: the loop turned round first where `uvs` (its points in the
/// surface's parameters, in the loop's order) run clockwise by their signed area, so the face
/// lies to the loop's left. [`face_of_loop`]'s construction, shared with the foot blend's
/// strips (`foot_blend::strip_face`), which find the points and the domain their own way
/// (#23931). `None` where the construction succeeds without a face.
///
/// # Errors
/// Those of the face construction.
pub(crate) fn face_over_uv_loop(
    k: &mut Kernel,
    region: &mut Brep,
    surface: Surface,
    mut lp: Vec<LoopCurve>,
    uvs: &[Point2],
    domain: &Extent2d,
) -> Result<Option<FaceId>> {
    let mut area = 0.0;
    // each point and its successor, the last point's the first
    for (a, b) in uvs.iter().zip(uvs.iter().cycle().skip(1)) {
        area += a.x * b.y - b.x * a.y;
    }
    if area < 0.0 {
        lp.reverse();
        for c in &mut lp {
            c.orient = if c.orient == OrientType::Same {
                OrientType::Opposite
            } else {
                OrientType::Same
            };
        }
    }

    let input = FaceCurvesInput {
        loops: vec![lp.len()],
        curves_3d: Some(lp.iter().map(|c| Some(c.curve.clone())).collect()),
        uv_curves: None,
        orientations: lp.iter().map(|c| c.orient).collect(),
        loop_points: Vec::new(),
    };
    let made = with_kernel_callbacks(k, region, |k, b, env| {
        let region_id = b.infinite_region();
        let key_of = env.key_of;
        let face_ref = |f: FaceId| key_of(EntityRef::Face(f));
        make_face_with_curves(
            k,
            b,
            region_id,
            input,
            surface,
            domain,
            OrientType::Same,
            None,
            &face_ref,
            env,
        )
    })?;
    Ok(made.face)
}
