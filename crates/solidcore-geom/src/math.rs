// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `math` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::math::*;

/// The transcendental functions, called through one module: cad-geom's, so a kernel and an
/// application without one get the same bits.
pub(crate) use cad_geom::det;

pub(crate) use crate::geom::vector2d::{Point2, Vec2};
pub(crate) use crate::geom::vector3d::{Point3, Vec3};

/// Methods of [`Transform`] that need more than its own crate has.
pub trait TransformInGeom: Sized {
    #[must_use]
    fn of_placement(p: &crate::geom::axis2_placement::Axis2Placement) -> Self;
}

impl TransformInGeom for Transform {
    /// The rigid placement `p` as a transform: its axes' images and its origin (the
    /// z axis as the placement derives it).
    #[must_use]
    fn of_placement(p: &crate::geom::axis2_placement::Axis2Placement) -> Self {
        Self::from_axes(p.x_axis(), p.y_axis(), p.z_axis(), p.origin())
    }
}

/// Not upstream: how far a body's box `min`..`max` (in the body's own frame), placed in the outer
/// frame by `placement`, reaches along the outer direction `axis` (any length): the box's
/// [`crate::geom::extent3d::Extent3d::span_along`] along the unit direction that `axis` is in the
/// body's own frame, high less low. Tight when `axis` runs along one of the body's own axes
/// ([`axis_along_own_axes`]).
///
/// # Errors
/// [`AxisRefusal`]: a number not finite (also the box's, or an extent not finite), a zero
/// `axis`, or a `placement` that flattens space.
pub fn box_extent_along(
    min: Point3,
    max: Point3,
    placement: &Transform,
    axis: Vec3,
) -> Result<f64, AxisRefusal> {
    let own = own_direction(placement, axis)?;
    if !finite3(min) || !finite3(max) {
        return Err(AxisRefusal::NotFinite);
    }
    let [low, high] =
        crate::geom::extent3d::Extent3d::from_bounds(min.x, min.y, min.z, max.x, max.y, max.z)
            .span_along(Point3::ZERO, own);
    let extent = high - low;
    if extent.is_finite() {
        Ok(extent)
    } else {
        Err(AxisRefusal::NotFinite)
    }
}
