// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::continuation` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry1::blend::fillet_section::continuation::*;

use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Result, SolidError};
use crate::math::det;
use crate::nurbs::math::{gamma, NOW};
use crate::nurbs::srf_basic::Surface as Net;
use crate::surface::extend::ExtendRefusal;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn a_weight_not_proved_positive_is_a_typed_failure() {
        // A(t) is inf - inf at t = 1e200: the weight's bound is not finite
        let error = gn_weight_range(2, [1e200, 1e200], [0.5, 0.5], [0.5, 0.5]).unwrap_err();
        assert_eq!(
            error,
            SolidError::blend(
                OP,
                BlendFailure::SectionNotProved(SectionProof::SectionWeightPositive)
            )
        );
        assert_eq!(error.upstream_status(), Some(crate::error::SM_ERR));
    }
}
