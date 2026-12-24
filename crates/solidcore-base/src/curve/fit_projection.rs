// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::fit_projection` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use crate::math::Vec2;
use crate::{Result, SolidError};

/// Reverse explicit spline metadata by reflecting the knot domain about zero (the neutral
/// `solidcore-nurbs`', moved there unchanged).
pub use solidcore_nurbs::reversed_metadata;
