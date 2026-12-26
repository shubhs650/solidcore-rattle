// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `affine` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::geom::affine_fit;
use solidcore::geom::certified::Verdict;
use solidcore::geom::extent3d::Extent3d;
use solidcore::math::AxisRefusal;
use solidcore::{Transform, Vec3};
use solidcore_convert::{record_vec3, vec3 as kernel_vec3};
use solidcore_record::Vec3 as RecordVec3;

use crate::body::REGULAR_RATIO;
use crate::{Error, Result};

/// How far `point` stands from `origin` along `direction`: the dot product of `point - origin`
/// with `direction`, which is as many lengths as `direction` is long (a unit direction gives
/// the distance itself). Negative behind `origin`.
pub fn distance_along(origin: [f64; 3], direction: [f64; 3], point: [f64; 3]) -> f64 {
    cad_geom::affine::distance_along(origin, direction, point)
}
