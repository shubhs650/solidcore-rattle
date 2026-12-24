// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::datum` has in this crate, besides all that the crates below have under this name.


pub use crate::error::datum::DatumFailure;
use crate::geom::vector3d::{Point3, Vec3};

// ---- the free constructions ------------------------------------------------------------

use crate::error::{Result, SolidError};
use crate::math::det;
