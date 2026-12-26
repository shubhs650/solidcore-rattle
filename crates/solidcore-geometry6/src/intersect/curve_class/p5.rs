// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::curve_class::p5::*;

use super::p1::missing_defect;
use super::p1::EDGE_NO_VERTEX;
use super::p1::EVAL_1ST;
use super::p2::RefineCci;
use super::p6::ReadOnly as ReadOnlyImprint;
use super::src_zone_tol_3d_of;
use super::CurveClassification;
use super::CurveInterval;
use crate::curve::contact::NativeSupport;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::xsect_tol3d;
use crate::geom::tol::xsect_tol_3d_from_zones;
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::tol::USE_DEFAULT;
use crate::intersect::point_class::object_zone_tol_3d;
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::intersect::point_class::PointClassification;
use crate::kernel::Kernel;
use crate::math::{max3, Point2, Point3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::math::NOW;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::Brep;
use crate::EntityRef;

/// Not upstream: whether `vertex` is a pole of `face`, the face around it on every side
/// ([`crate::topology::vertex::inside_face`]); `false` where the adapter resolves either
/// to no topology or the two lie in different B-reps.
pub fn pole_of_face<O: ClassObject + 'static>(
    geometry: &impl ClassGeometry<O>,
    vertex: O,
    face: Option<O>,
) -> Result<bool> {
    let Some(face) = face else {
        return Ok(false);
    };
    match (
        geometry.topology_entity(vertex),
        geometry.topology_entity(face),
    ) {
        (Some((b, EntityRef::Vertex(v))), Some((fb, EntityRef::Face(f))))
            if std::ptr::eq(core::ptr::from_ref(b), core::ptr::from_ref(fb)) =>
        {
            crate::topology::vertex::inside_face(b, v, f)
        }
        _ => Ok(false),
    }
}

impl<O: ClassObject + 'static> CurveClassification<O> {

    // Thin wrappers over the part-2/6/7 members.
    pub fn p5_point_class_by_index(
        classification: &Self,
        index: usize,
    ) -> Result<(&PointClassification<O>, f64)> {
        classification.point_class_by_index(index)
    }
}

/// The edge curve of an edge target (`pEdge->GetCurve()`), or the target curve.
pub fn target_curve<O: ClassObject + 'static, G: ClassGeometry<O>>(
    geometry: &G,
    edge: Option<O>,
    object: O,
) -> Result<Option<&Curve>> {
    match edge {
        Some(e) => Ok(Some(
            super::p3::edge_curve(geometry, e)?
                .ok_or(SolidError::invalid_input(OP, "edge without a curve"))?,
        )),
        None => Ok(geometry.curve(object)),
    }
}
