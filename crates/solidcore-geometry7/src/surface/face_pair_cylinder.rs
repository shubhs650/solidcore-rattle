// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::face_pair_cylinder` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::surface::face_pair_cylinder::*;

use crate::error::{Result, SolidError};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;

/// Whether `a` and `b` face each other across material, and if so across how much. `Ok(None)` is
/// an answer, not a failure: the axes differ, or the material lies the same way on both, or the
/// radii are within the zone tolerance of each other.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a point, axis or radius that is not finite, a radius that is
/// not positive, or an axis of zero length.
pub fn facing_cylinders(
    kernel: &Kernel,
    a: &CylinderFace,
    b: &CylinderFace,
) -> Result<Option<FacingCylinders>> {
    let bad = |reason| SolidError::InvalidInput {
        operation: OP,
        reason,
    };
    for c in [a, b] {
        if !(finite(c.axis_point) && finite(c.axis) && c.radius.is_finite()) {
            return Err(bad("a cylinder's point, axis and radius must be finite"));
        }
        if c.radius <= 0.0 {
            return Err(bad("a cylinder's radius must be positive"));
        }
    }
    let (ua, ub) = (a.axis.unitize()?, b.axis.unitize()?);
    let tol = kernel.tolerances;
    // One axis: parallel within the angular tolerance, and the second axis line through the first
    // axis's point (the shared axis reported), whichever point represents the second axis.
    if ua.cross(ub).length() > det::sin(tol.ang_tol_rad()) {
        return Ok(None);
    }
    if (a.axis_point - b.axis_point).cross(ub).length() > tol.zone_tol_3d {
        return Ok(None);
    }
    // The material lies between them when the outer has it toward the axis and the inner away.
    let (outer, inner) = match (a.material_toward_axis, b.material_toward_axis) {
        (true, false) => (a, b),
        (false, true) => (b, a),
        _ => return Ok(None),
    };
    let thickness = outer.radius - inner.radius;
    if thickness <= tol.zone_tol_3d {
        return Ok(None);
    }
    Ok(Some(FacingCylinders {
        thickness,
        mid_radius: inner.radius + (thickness * 0.5),
        axis_point: a.axis_point,
        axis: ua,
    }))
}
