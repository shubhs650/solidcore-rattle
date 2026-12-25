// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::query::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::eval::query as k;
pub use solidcore::eval::query::AxialExtent;
use solidcore_convert::{record_vec3, vec3};
use solidcore_record::brep::{Brep, Loop, Shell};
use solidcore_record::Vec3;

#[cfg(test)]
pub mod tests;
