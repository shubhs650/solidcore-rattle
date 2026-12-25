// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fit_search` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fit_search::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeSet;

use crate::math::det;

#[cfg(test)]
#[path = "fit_search_tests.rs"]
pub mod tests;
