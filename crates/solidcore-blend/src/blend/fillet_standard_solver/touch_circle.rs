// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_standard_solver::touch_circle` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_standard_solver::touch_circle::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::error::blend::trace::defect;
use crate::error::Result;
use crate::math::{Vec3, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn corner_angle_is_the_smaller() {
        assert_eq!(corner_angle(1.0), 0.5 * (crate::math::PI / 180.0));
        assert_eq!(corner_angle(1e-3), 1e-3);
    }
}
