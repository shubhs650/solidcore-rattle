// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::face_pair` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::geom::tol::leans_within;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;

/// A planar face's plane: a point on it and the face's outward normal (any nonzero length).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutwardPlane {
    /// A point on the plane.
    pub point: Point3,
    /// The face's outward normal, as its shell has the face's side.
    pub outward: Vec3,
}

/// `n`'s unit direction: as [`Vec3::unitize`] gives it for a normal of ordinary length, and
/// scaled before it is measured otherwise, so a finite normal whose squared length is past the
/// representable range (or below it) still gives its direction; one of zero length is refused.
pub fn unit_normal(op: &'static str, n: Vec3) -> Result<Vec3> {
    let squared = n.length_squared();
    if squared.is_finite() && squared >= crate::math::EFF_ZERO_SQ {
        return n.unitize();
    }
    n.length_and_unit()
        .map(|(_, u)| u)
        .ok_or(SolidError::InvalidInput {
            operation: op,
            reason: "a normal must not be of zero length",
        })
}
