// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::bead` has in this crate, besides all that the crates below have under this name.


use crate::error::blend::BlendFailure;
use crate::error::blend::NoRoomReason;
use crate::error::{Bound, Failure, Fit, FitMeasure, Result, SolidError};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::PI;

/// A bead's face between the feet: `solidcore-weld-values`' plain value, so an application's
/// kernel interface names it without naming solidcore.
pub use solidcore_weld_values::BeadFace;
