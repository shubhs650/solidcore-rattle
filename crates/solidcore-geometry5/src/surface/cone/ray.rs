// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::ray` has in this crate, besides all that the crates below have under this name.


use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{det, PI};

/// What [`Cone::ray_crossings`] found.
#[derive(Debug, Clone, PartialEq)]
pub enum CylinderRay {
    /// The crossings ahead of the ray's start inside the parameter box, nearest first,
    /// each `(t, uv)`: the line parameter and the cylinder's NURB parameters.
    Crossings(Vec<(f64, Point2)>),
    /// Rounding could change the answer here (or the surface is not a cylinder the closed
    /// form covers): the caller runs the general solve.
    Undecided,
}

/// The margin, in model units, inside which a crossing near the ray's start or a side of
/// the parameter box, or a line near tangency, is left to the general solve: far above
/// the closed form's rounding and above the solve's own tolerance band.
pub fn margin(distance_tolerance: f64, size: f64) -> f64 {
    16.0 * distance_tolerance + 1.0e-9 * size
}
