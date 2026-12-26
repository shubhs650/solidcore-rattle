// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::api_queries` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::query::api_queries::*;
pub(crate) use ::solidcore_geometry8::query::api_queries::*;
pub(crate) use ::solidcore_brep1::query::api_queries::*;
pub(crate) use ::solidcore_brep3::query::api_queries::*;
pub(crate) use ::solidcore_brep4::query::api_queries::*;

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

/// Loose or tight B-rep box (`SmApiBrepBoundingBox`); missing queries are `Unported`.
pub fn brep_bounding_box(k: &Kernel, brep: &Brep, tight: bool) -> Result<Extent3d> {
    if tight {
        crate::query::brep::calculate_tight_bounding_box(k, brep)
    } else {
        qbrep::calculate_bounding_box(k, brep, BoundingBoxOptions::default())
    }
}

/// Not upstream: a box every point of the B-rep lies in, without a solved extremum: the loose
/// box ([`brep_bounding_box`] not tight) widened by the surface box of each face that is linear
/// in one direction ([`crate::query::face::p1::linear_face_surface_box`]), which the loose box
/// holds only by its edges and so can miss where such a face bulges between interior knots. For
/// culling rays, where a box that misses part of a face drops its hits (#30729).
///
/// # Errors
///
/// Those of [`brep_bounding_box`] and of the faces' surface boxes.
pub fn brep_ray_box(k: &Kernel, brep: &Brep) -> Result<Extent3d> {
    let mut bb = brep_bounding_box(k, brep, false)?;
    for &f in brep.face_list() {
        if let Some(face_box) = crate::query::face::p1::linear_face_surface_box(k, brep, f)? {
            bb = bb.union(&face_box);
        }
    }
    Ok(bb)
}
