// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::spline_space` has in this crate, besides all that the crates below have under this name.

use crate::error::nurbs::NurbsFailure;
use crate::math::Vec3;
use crate::{Result, SolidError};
use solidcore_nurbs::spline_space as moved;

pub use solidcore_nurbs::spline_space::{
    contract, Cond, Linear, Refusal, MAX_END_FACTOR, MAX_SPACE_DIMENSION,
};

/// Points carried by the spline space, as its raw components `[x, y, z, 0]`.
impl Linear for Vec3 {
    fn zero() -> Self {
        Vec3::ZERO
    }
    fn plus(self, other: Self) -> Self {
        self + other
    }
    fn times(self, scalar: f64) -> Self {
        self * scalar
    }
    fn to_h(self) -> [f64; 4] {
        [self.x, self.y, self.z, 0.0]
    }
    fn from_h([x, y, z, _]: [f64; 4]) -> Self {
        Vec3::new(x, y, z)
    }
    fn finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}
