// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `error::datum` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::error::datum::*;

use super::{ErrorKind, Failure, Reason, SM_ERR, SM_ERR_INVALID_INPUT};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::SolidError;

    #[test]
    fn a_datum_failure_reads_back_with_its_kind() {
        let e = SolidError::datum("geom::datum::test", DatumFailure::ParallelPlanes);
        assert_eq!(e.datum_failure(), Some(&DatumFailure::ParallelPlanes));
        assert_eq!(e.kind(), ErrorKind::Degenerate);
        let past = SolidError::datum("geom::datum::test", DatumFailure::PastEnd { fraction: 1.5 });
        assert_eq!(past.kind(), ErrorKind::OutsideDomain);
        assert_eq!(
            SolidError::datum("geom::datum::test", DatumFailure::NotStraight).kind(),
            ErrorKind::InvalidInput
        );
    }

    #[test]
    fn a_reference_along_the_axis_a_point_behind_the_apex_and_an_unsolved_length_are_degenerate() {
        for failure in [
            DatumFailure::ReferenceAlongAxis,
            DatumFailure::BehindApex,
            DatumFailure::ArcLengthNotSolved,
        ] {
            let e = SolidError::datum("geom::datum::test", failure);
            assert_eq!(e.datum_failure(), Some(&failure));
            assert_eq!(e.kind(), ErrorKind::Degenerate);
            assert_eq!(failure.comparison_status(), SM_ERR);
        }
    }
}
