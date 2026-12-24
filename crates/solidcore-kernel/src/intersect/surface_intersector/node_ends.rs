// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector::node_ends` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_intersect::intersect::surface_intersector::node_ends::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::assert_array::ObjectKey;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::Surface;

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::error::SolidError;

    /// #35763 review: the cleanup gives way on every error but a cancellation. An unported
    /// evaluation, a preparation a read-only solve asks for, or any other status leaves the
    /// traced curves (`None`), so the step never fails an intersection main completed; a
    /// cancellation (or a spent work budget) still goes up.
    #[test]
    fn the_node_end_step_gives_way_on_every_error_but_a_cancellation() {
        let unported = SolidError::Unported {
            upstream: "SmCurve::Evaluate",
            unit: "geom.curve",
        };
        let preparation = SolidError::PreparationRequired {
            operation: "a read-only solve",
        };
        let invalid = SolidError::invalid_input("intersect::node_ends", "a bad curve");
        for e in [unported, preparation, invalid] {
            let what = e.to_string();
            assert!(matches!(soft::<u8>(Err(e)), Ok(None)), "{what}");
        }
        assert!(matches!(soft(Ok(7_u8)), Ok(Some(7))));
        assert!(soft::<u8>(Err(SolidError::cancelled("a stop"))).is_err());
    }

    /// #35763 review: a check that cannot run does not verify a curve, so the new curve is not
    /// taken on it (`false`); a check that ran gives its own answer, and a cancellation goes up.
    #[test]
    fn a_check_that_cannot_run_does_not_pass_a_curve() {
        let unported = SolidError::Unported {
            upstream: "SmBSplineCurve::AssertValid",
            unit: "nurbs.b_spline_curve",
        };
        assert!(!verified(Err(unported)).unwrap());
        assert!(!verified(Err(SolidError::PreparationRequired {
            operation: "a check"
        }))
        .unwrap());
        assert!(verified(Ok(true)).unwrap());
        assert!(!verified(Ok(false)).unwrap());
        assert!(verified(Err(SolidError::cancelled("a stop"))).is_err());
    }
}
