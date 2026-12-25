// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::p3` has in this crate, besides all that the crates below have under this name.


use crate::error::nurbs::BSplineFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::{labels, AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, plane_point_distance, point_project_to_plane,
    segment_point_distance,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::solution_array::{ObjectKind, SolutionEnd, SolutionObject, SolutionType};
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::tol3d;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{max2, max3, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::geom::dist_cpt_cpt;
use crate::nurbs::nurbs_crv::to_euclid;

#[cfg(feature = "test-support")]
pub mod tests {

    use super::*;
    use crate::nurbs::math::{CPoint, NOW};
    use crate::nurbs::nurbs_crv::allocate_nurb_curve;
    use std::f64::consts::PI;

    /// With `Kernel::memoize_curve_caches` off every search runs in full: the check of a
    /// circle's trim, whose bounds clear both tolerances, runs no search with it on and
    /// both with it off (`nurbs::b_spline_curve::property_analysis`).
    #[cfg(feature = "profile")]
    #[test]
    #[allow(clippy::field_reassign_with_default)] // a kernel differing in one switch
    fn the_memo_off_switch_runs_every_search() {
        let (trim, plane) = circle_trim_on_plane((50.0, 50.0, 1.5), (100.0, 100.0));
        let runs = |memo: bool| {
            let mut k = Kernel::default();
            k.memoize_curve_caches = memo;
            let _ = k.take_profile();
            assert!(failed_tests(&k, &trim, Some(&plane)).is_empty());
            k.take_profile()
                .summary
                .iter()
                .filter(|s| s.name == "nurbs::b_spline_curve::property_analysis")
                .map(|s| s.count)
                .sum::<u64>()
        };
        assert_eq!(runs(true), 0);
        assert_eq!(runs(false), 2);
    }
}
