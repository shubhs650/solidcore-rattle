// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::distance_bound` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::distance_bound::*;

use crate::math::Point3;
use crate::topology::FaceId;
use crate::{Result, SolidError};

pub use crate::surface::distance_bound::plane_distance_lower_bound;
pub use crate::surface::distance_bound::plane_side_distance_lower_bound;
pub(crate) use crate::surface::distance_bound::quotient_error;
pub(crate) use crate::surface::distance_bound::sphere_distance_lower_bound;
pub use crate::surface::distance_bound::BezierPatches;
pub(crate) use crate::surface::distance_bound::Piece;
pub(crate) use crate::surface::distance_bound::MAX_PATCHES;
