// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::api_queries` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::api_queries::*;
pub(crate) use ::solidcore_geometry8::query::api_queries::*;
pub(crate) use ::solidcore_brep1::query::api_queries::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, segment_point_distance, CircleCircle,
};
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{BrepStore, FaceKey, ObjectRef, Shape, ShapeMember};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{brep_zone_tol_3d, context_xsect_tol_3d, SmallTopoType};
use crate::geom::tools::{self, EdgePick};
use crate::heal::gap::GapFunction;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::topology_solver::p1::CurveRef;
use crate::intersect::topology_solver::p1::TopologyObjects;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::MODEL_TOL;
use crate::query::brep::{self as qbrep, BoundingBoxOptions, LazyBrep};
use crate::query::normal::{certify as certify_normal, Sense, UnitVector};
use crate::surface::surface::p1::zone_tol_3d;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p3::{evaluate_binormal, evaluate_binormal_in, BinormalOptions};
use crate::topology::{
    edge, edgeuse::p1 as eu, face::p2 as face, Brep, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId,
    VertexId,
};

/// Trim-aware UV classification (`SmApiFaceClassifyUV`), preserving the face
/// classifier's vertex tests, loop containment and default classification tolerance.
pub fn face_classify_uv(
    k: &Kernel,
    brep: &mut Brep,
    face: FaceId,
    uv: Point2,
) -> Result<PointClassType> {
    let source_tolerance = brep.face(face)?.tolerance;
    let tolerance = crate::geom::tol::zone_tol3d(k, crate::geom::tol::USE_DEFAULT);
    let mut classification = PointClassification::new(tolerance);
    crate::query::face::p2::point_classify(
        k,
        brep,
        face,
        uv,
        &mut classification,
        crate::query::face::p2::PointClassifyOptions {
            src_zone_tol_3d: source_tolerance,
            use_uv_classification: true,
            ..crate::query::face::p2::PointClassifyOptions::default()
        },
    )?;
    Ok(classification.point_class())
}

/// A face's unit normal at its surface parameters, in the chosen face use's sense.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a use of another face, a missing surface or a zero
/// normal; [`SolidError::Unsupported`] for an unknown face-use orientation; those of
/// surface evaluation and [`crate::query::normal::certify`].
pub fn face_normal_at_uv(
    k: &Kernel,
    brep: &Brep,
    f: FaceId,
    uv: Point2,
    faceuse: FaceuseId,
) -> Result<UnitVector> {
    let use_ = brep.faceuse(faceuse)?;
    if use_.face != Some(f) {
        return Err(SolidError::invalid_input(OP, "a faceuse of another face"));
    }
    let (sign, sense) = match use_.orientation {
        OrientType::Same => (1.0, Sense::Surface),
        OrientType::Opposite => (-1.0, Sense::Reversed),
        OrientType::Unknown => {
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: "a faceuse whose orientation is unknown has no proved sense",
            });
        }
    };
    let surface = brep
        .face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| SolidError::invalid_input(OP, "face without a surface"))?;
    let n = qbrep::evaluate_surface_normal(k, Some(surface), uv)?;
    let len = n.length();
    if !(len > 0.0 && len.is_finite()) {
        return Err(SolidError::invalid_input(OP, "zero normal"));
    }
    certify_normal(k, surface, uv, n * (sign / len), sense)
}
