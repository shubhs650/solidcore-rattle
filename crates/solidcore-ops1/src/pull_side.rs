// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `pull_side` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::query::face_normal_angle::NormalPast as KernelPast;
use solidcore::query::pull_side::{self as ps, Face};
pub(crate) use solidcore::query::pull_side::{Catch, FaceFacts, InPlane, Lie, Shape, Tangent};
use solidcore::Vec3;
use crate::order::{self, Order};
use crate::Result;
