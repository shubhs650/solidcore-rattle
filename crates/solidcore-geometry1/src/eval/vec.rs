// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::vec` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::eval::vec::*;

use crate::math::Vec3;
use solidcore_nurbs::plan::vec::VecExt as Plain;

/// `[x, y, z]` as a [`Vec3`].
#[must_use]
pub fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}
