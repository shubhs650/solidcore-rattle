// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p2::rotational` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep8::primitive::primitive_creation::p2::rotational::*;

use super::PrimitiveCreationAccess;
use crate::curve::curve::Curve;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::math::{EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurve, NurbCircleParam};
use crate::primitive::primitive_creation::{p1::PrimitiveCreation, p3::RepeatedSweepOptions};
use crate::topology::BrepId;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn a_full_turn_is_within_360_times_the_effective_zero() {
        assert!(full_rotation(360.0));
        assert!(full_rotation(360.0 + 3.5e-10));
        assert!(full_rotation(360.0 - 3.5e-10));
        assert!(!full_rotation(360.0 + 3.7e-10));
        assert!(!full_rotation(359.9));
        assert!(!full_rotation(-360.0));
    }

    #[test]
    fn one_revolution_is_capped_unless_it_is_a_full_turn() {
        let partial = sweep_options(false);
        assert_eq!(
            (
                partial.repetitions,
                partial.cap_ends,
                partial.test_continuity
            ),
            (1, true, true)
        );
        assert!(!sweep_options(true).cap_ends);
    }
}
