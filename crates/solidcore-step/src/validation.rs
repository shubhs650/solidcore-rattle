// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `validation` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_step3::validation::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use solidcore::geom::vector3d::Vec3;
use solidcore::math::det;

use crate::p21::{Exchange, Param};
use crate::topology;
use crate::units::{self, UnitKind};

#[cfg(test)]
#[path = "validation_tests.rs"]
pub mod tests;
