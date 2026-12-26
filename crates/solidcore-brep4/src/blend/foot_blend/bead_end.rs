// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::foot_blend::bead_end` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::blend::foot_blend::bead_end::*;
pub(crate) use ::solidcore_brep3::blend::foot_blend::bead_end::*;

use crate::error::blend::BlendFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_RAD};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId};

/// `surface`, the surface of `face` of `body`, as the support a foot is solved on. A plane
/// carries on past a split of its face only as far as its own domain, which a split can leave
/// at the edge of the piece: a plane with faces that continue it ([`continuing_faces`], within
/// `tol` inside `region`) is given its domain grown to hold the corners of each such face's
/// bounding box, projected into the plane's parameters: as far as a toe can lie on the joined
/// faces, as a split-free plate's domain holds its one face. The plane is the same (its origin,
/// axes and scales, so its parameters, unchanged; the domain grown in place as
/// [`super::FootBlend::carried_past`] grows a support's), so a foot past the piece is found on it,
/// and a foot past every piece is not, as on a plate in one face. Any other surface, or a plane
/// with no such faces, is returned as it is. `body` is only read.
///
/// # Errors
///
/// Those of [`continuing_faces`], of the faces' bounding boxes and of growing the domain.
pub fn reaching_support(
    k: &Kernel,
    body: &Brep,
    face: FaceId,
    mut surface: Surface,
    tol: f64,
    region: &crate::geom::extent3d::Extent3d,
) -> Result<Surface> {
    if !matches!(
        surface.kind(),
        crate::surface::surface::SurfaceKind::Plane(_)
    ) {
        return Ok(surface);
    }
    let onward = continuing_faces(body, face, tol, region)?;
    if onward.is_empty() {
        return Ok(surface);
    }
    let mut corners = Vec::new();
    for g in onward {
        corners.extend(crate::query::api_queries::face_bounding_box(k, body, g, false)?.corners());
    }
    if let crate::surface::surface::p2::SurfaceKind::Plane(plane) = surface.kind_mut() {
        let mut domain = plane.step_uv_domain();
        for p in corners {
            domain.add_point(plane.project_point_to_uv_domain(p));
        }
        plane.adjust_step_uv_domain(&domain)?;
    }
    Ok(surface)
}
