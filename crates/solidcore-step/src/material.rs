// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `material` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_step3::material::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::BTreeMap;

use solidcore::math::det;

use crate::p21::{Exchange, Param};
use crate::topology;
use crate::units;

#[cfg(test)]
#[path = "material_tests.rs"]
pub mod tests;
