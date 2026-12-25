// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::continued` has in this crate, besides all that the crates below have under this name.


use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::math::det;
use crate::nurbs::math::gamma;
use crate::surface::continued::{at_most_a_turn, step_rows, widen};
use crate::surface::extend::ExtendRefusal;
use crate::surface::side::BoxSide;

pub const OP: &str = "surface::cone::Cone::continued";
