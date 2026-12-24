// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::api_curves` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use core::f64::consts::TAU;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{ignore_status, Failure, Result, SolidError};
use crate::geom::vector3d::{is_valid_double, Point3, Vec3};
use crate::limits::try_reserve_total;
use crate::math::{BIG_DOUBLE, EFF_ZERO, PI};

/// Upstream `SmStatus` value `SM_ERR_NOT_WITHIN_TOLERANCE`, the comparison status of
/// [`PrimitiveFailure::HelixDeviates`].
pub use crate::error::SM_ERR_NOT_WITHIN_TOLERANCE;
