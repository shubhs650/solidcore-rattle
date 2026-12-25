// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::distance_bound` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry8::query::distance_bound::*;

use crate::kernel::Kernel;
use crate::math::Point3;
use crate::topology::{Brep, FaceId};
use crate::{Result, SolidError};

pub use crate::surface::distance_bound::{
    bspline_curve_distance_lower_bound, measurable, pieces_about, plane_distance_lower_bound,
    plane_side_distance_lower_bound, quotient_error, sphere_distance_lower_bound,
    surface_distance_lower_bound, surface_solve_distance_lower_bound, BezierPatches, Piece,
    MAX_PATCHES,
};
