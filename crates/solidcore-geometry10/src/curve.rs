// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry9::curve::*;

pub mod arc;
pub mod arc_of;
pub mod blend;
pub mod conic_projection;
pub mod fit_projection;
pub mod from_parameters;
pub mod geodesic_offset;
pub mod path;
pub mod spline_projection;
pub mod step_edge;

use crate::error::{Result, SolidError};
