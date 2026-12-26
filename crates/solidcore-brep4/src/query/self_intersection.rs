// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::self_intersection` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::query::self_intersection::*;

use crate::curve::curve::Curve;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::tol::{brep_zone_tol_3d, SmallTopoType};
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::nurbs::knots::Side;
use crate::query::api_queries::{face_bounding_box, face_classify_uv};
use crate::query::edge as query_edge;
use crate::query::face::p1::linear_face_surface_box;
use crate::surface::surface::p11::LocalSurfaceIntersectOptions;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p6::COINCIDENT_TANGENT_SINE;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::face;
use crate::topology::face::p3::FaceBreps;
use crate::topology::face::p3::FaceIntersectCaches;
use crate::topology::face::p3::FaceIntersectOptions;
use crate::topology::{Brep, EdgeId, FaceId};
use crate::Result;

/// Loose 3D bounding boxes of `brep`'s faces (up to `max_face_slot` when set), for building
/// [`SelfIntersectionProbeOptions::with_focus_boxes`] from the other Boolean operand.
///
/// # Errors
///
/// [`crate::SolidError::Cancelled`] or [`crate::SolidError::OutOfFuel`] when stopped.
pub fn face_boxes(
    k: &Kernel,
    brep: &Brep,
    max_face_slot: Option<u32>,
    max_boxes: usize,
) -> Result<Vec<Extent3d>> {
    let mut boxes = Vec::new();
    for &f in brep.face_list() {
        if boxes.len() >= max_boxes {
            break;
        }
        if max_face_slot.is_some_and(|limit| f.index() >= limit) {
            continue;
        }
        k.check_cancelled(OP)?;
        match probe_face_box(k, brep, f) {
            Ok(bb) if is_finite_extent(&bb) => boxes.push(bb),
            Err(e) if e.is_cancelled() => return Err(e),
            Ok(_) | Err(_) => {}
        }
    }
    Ok(boxes)
}

pub fn probe_face_box(k: &Kernel, brep: &Brep, f: FaceId) -> Result<Extent3d> {
    // A degree-one direction can contain interior knots. Its edges alone may miss a bulge.
    let bounds = match face::surface(brep, f)? {
        Some(surface) if !matches!(surface.kind(), SurfaceKind::Plane(_)) => {
            linear_face_surface_box(k, brep, f)?
        }
        _ => None,
    };
    bounds.map_or_else(|| face_bounding_box(k, brep, f, false), Ok)
}
