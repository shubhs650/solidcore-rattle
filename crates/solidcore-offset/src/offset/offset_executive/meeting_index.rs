// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::meeting_index` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset2::offset::offset_executive::meeting_index::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use super::p2::PlanarWall;
use crate::math::{Point3, Vec3};
use crate::topology::EdgeId;

#[cfg(test)]
#[path = "meeting_index_reference.rs"]
pub mod reference;
#[cfg(test)]
#[path = "meeting_index_tests.rs"]
pub mod tests;
