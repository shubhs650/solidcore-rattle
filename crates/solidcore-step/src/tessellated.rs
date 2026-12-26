// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `tessellated` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_step3::tessellated::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::{HashMap, HashSet};

use solidcore_record::Vec3;

use crate::p21::{Entity, Exchange, Param};
use crate::read::R;
use crate::topology;

#[cfg(test)]
#[path = "tessellated_tests.rs"]
pub mod tests;
