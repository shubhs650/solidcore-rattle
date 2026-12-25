// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry6::curve::*;

pub mod blend;
#[allow(clippy::module_inception)]
pub mod curve;
pub mod from_parameters;
pub mod geodesic_offset;
pub mod length_bound;
pub mod path;
pub mod proximity;
pub mod step_edge;

use crate::error::{Result, SolidError};
