// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::distance_bound` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::distance_bound::*;
pub(crate) use ::solidcore_geometry5::query::distance_bound::*;
pub(crate) use ::solidcore_geometry8::query::distance_bound::*;

use crate::kernel::Kernel;
use crate::math::Point3;
use crate::topology::{Brep, FaceId};
use crate::{Result, SolidError};

pub use crate::surface::distance_bound::bspline_curve_distance_lower_bound;
pub use crate::surface::distance_bound::measurable;
pub use crate::surface::distance_bound::pieces_about;
pub(crate) use crate::surface::distance_bound::plane_distance_lower_bound;
pub(crate) use crate::surface::distance_bound::plane_side_distance_lower_bound;
pub(crate) use crate::surface::distance_bound::quotient_error;
pub(crate) use crate::surface::distance_bound::sphere_distance_lower_bound;
pub(crate) use crate::surface::distance_bound::surface_distance_lower_bound;
pub(crate) use crate::surface::distance_bound::surface_solve_distance_lower_bound;
pub(crate) use crate::surface::distance_bound::BezierPatches;
pub(crate) use crate::surface::distance_bound::Piece;
pub(crate) use crate::surface::distance_bound::MAX_PATCHES;
