// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface_n_lib::approx` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::approx::*;

use crate::error::nurbs::BSplineFailure;
use crate::error::{Result, SolidError};
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::srf_fit::lst_sq_approx;

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::error::nurbs::NurbsFailure;
    use crate::math::det;

    fn grid(rows: usize, cols: usize) -> Vec<Point3> {
        let mut v = Vec::new();
        for i in 0..rows {
            for j in 0..cols {
                let (x, y) = (i as f64, j as f64);
                v.push(Vec3::new(x, y, det::sin(x * 0.3) + det::cos(y * 0.2)));
            }
        }
        v
    }

    #[test]
    fn a_grid_is_fitted_with_one_control_point_per_sample() {
        let s = BSplineSurface::approximate_points(&grid(5, 7), 5, 7, 3, 3).unwrap();
        let nurb = s.gw_nurb().unwrap();
        let ix = nurb.indices();
        assert_eq!((ix.n, ix.m, ix.p, ix.q), (4, 6, 3, 3));
    }

    #[test]
    fn short_and_empty_grids_fail() {
        assert!(matches!(
            BSplineSurface::approximate_points(&grid(3, 3), 4, 4, 3, 3),
            Err(SolidError::InvalidInput { .. })
        ));
        assert!(matches!(
            BSplineSurface::approximate_points(&[], 0, 4, 3, 3),
            Err(e) if e.nurbs_failure()
                == Some(&NurbsFailure::BSpline(BSplineFailure::EmptyGrid {
                    rows: 0,
                    columns: 4,
                }))
                && e.sm_status() == Some(crate::error::SM_ERR)
                && e.upstream_status() == Some(crate::error::SM_ERR)
                && e.kind() == crate::error::ErrorKind::InvalidInput
        ));
        assert!(matches!(
            BSplineSurface::approximate_points(&grid(3, 7), 3, 7, 3, 3),
            Err(e) if e.upstream_status() == Some(crate::error::SM_ERR)
                && e.nurbs_failure() == Some(&NurbsFailure::BSpline(BSplineFailure::RoutineFailed))
                && e.cause().is_some_and(SolidError::is_nurbs_failure)
        ));
    }
}
