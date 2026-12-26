// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::trimming_tools` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::topology::trimming_tools::*;
pub(crate) use ::solidcore_brep2::topology::trimming_tools::*;


use crate::math::det;
use std::borrow::Cow;

use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR_INVALID_INPUT, SM_ERR_NULL_POINTER,
};
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::point_set::{PointContainment, PointSequence};
use crate::geom::tol::{self, SmallTopoType, ZONE_TOL_3D};
use crate::geom::tools::find_first_point_within_tol_to_pnt;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::{BSplineCurve, CanonicalData};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::p2::IsoCurveOptions;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as fp2;
use crate::topology::loopuse as lu1;
use crate::topology::vertexuse as vu1;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, RegionId};

/// `SmBrep::MakeFaceWithCurves(region, loops, 3d curves, NULL, ...)` (unit
/// `topology.brep_p7`). The new face owns the surface under the caller's face identity.
pub fn make_face_with_curves(
    k: &mut Kernel,
    b: &mut Brep,
    region: RegionId,
    input: TrimInput,
    env: &mut crate::topology::edge::NotifyEnv<'_>,
) -> Result<FaceId> {
    let TrimInput {
        loop_counts,
        curves,
        orientations,
        loop_points,
        surface,
        uv_domain,
        surface_orientation,
    } = input;
    let curves_input = crate::topology::brep::p7::FaceCurvesInput {
        loops: loop_counts,
        curves_3d: Some(curves.into_iter().map(Some).collect()),
        uv_curves: None,
        orientations,
        loop_points,
    };
    let key_of = env.key_of;
    let face_ref = |f: FaceId| key_of(EntityRef::Face(f));
    let made = crate::topology::brep::p7::make_face_with_curves(
        k,
        b,
        Some(region),
        curves_input,
        surface,
        &uv_domain,
        surface_orientation,
        None,
        &face_ref,
        env,
    )?;
    // (upstream adds the new face pointer as is)
    made.face
        .ok_or_else(|| SolidError::invalid_input(OP, "MakeFaceWithCurves made no face"))
}

use crate::topology::brep::p1::HealLoopHandle;

/// `SmFace::HasSeamProblem(rCrvClassU, rCrvClassV, eCrossed, eMissing, eNearMiss)` (unit
/// `topology.face_p4`).
fn face_has_seam_problem(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
) -> Result<(
    bool,
    crate::intersect::curve_class::p1::CurveClassification<HealLoopHandle>,
    crate::intersect::curve_class::p1::CurveClassification<HealLoopHandle>,
    crate::topology::face::p1::SeamProblem,
)> {
    let check = crate::topology::face::p4::has_seam_problem_in_brep_mut(
        k,
        b,
        f,
        crate::topology::face::p4::HasSeamProblemOptions::default(),
    )?;
    Ok((
        check.has_problem,
        check.class_u,
        check.class_v,
        check.problem,
    ))
}

/// `SmFace::HasSeamProblem` and, when it reports one, `SmFace::SplitAtSeam` (unit
/// `topology.face_p1`) appending the new faces.
fn face_split_at_seam_problem(k: &mut Kernel, b: &mut Brep, f: FaceId) -> Result<Vec<FaceId>> {
    let (has, mut cu, mut cv, problem) = face_has_seam_problem(k, b, f)?;
    if !has {
        return Ok(Vec::new());
    }
    let split = crate::topology::face::p1::split_at_seam(
        k,
        b,
        f,
        &mut cu,
        &mut cv,
        problem,
        None,
        &|o: HealLoopHandle| match o {
            HealLoopHandle::Topo(EntityRef::Vertex(v)) => Some(EntityRef::Vertex(v)),
            _ => None,
        },
    )?;
    Ok(split.faces)
}

/// `SplitAtSeams(SmFace*)`: when the face has a seam problem, splits it at the seam;
/// returns the new faces.
///
/// # Errors
///
/// [`SolidError::Unported`] (`SmFace::HasSeamProblem`, `topology.face_p4`;
/// `SmFace::SplitAtSeam`, `topology.face_p1`).
pub fn split_at_seams(k: &mut Kernel, b: &mut Brep, f: FaceId) -> Result<Vec<FaceId>> {
    face_split_at_seam_problem(k, b, f)
}
