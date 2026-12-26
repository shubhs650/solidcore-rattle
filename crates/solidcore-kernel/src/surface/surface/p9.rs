// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p9` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::surface::p9::*;
pub use ::solidcore_geometry6::surface::surface::p9::*;
pub use ::solidcore_geometry7::surface::surface::p9::*;
pub use ::solidcore_geometry8::surface::surface::p9::*;
pub use ::solidcore_geometry9::surface::surface::p9::*;

use std::borrow::Cow;

use super::p1::CsiGlobalSolver;
use super::p2::{merge_double_arrays, Surface, SurfaceKind};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p3::{local_curve_intersect, PointSolveOptions};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    Branch, GlobalSolve, GlobalSolver, PreferredSolution, SolutionPairType, SolverOperation,
};
use crate::geom::solution_array::{Solution, SolutionObject, SolutionType, SortKey};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO_SQRT;
use crate::math::{max2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::surface_cache::{BezierPatch, SolveModes};

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    fn plane() -> Surface {
        let net = (0..3)
            .map(|i| {
                (0..3)
                    .map(|j| CPoint::new(f64::from(i) / 2.0, f64::from(j) / 2.0, 0.0, NOW))
                    .collect()
            })
            .collect();
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let n = crate::nurbs::srf_basic::Surface::new(net, 2, 2, knots.clone(), knots).unwrap();
        Surface::from(BSplineSurface::from_nurb(n, false))
    }
    #[test]
    fn plane_splits_and_natural_boundaries() {
        let s = plane();
        let k = Kernel::default();
        let domain = s.natural_uv_domain_if_built();
        for direction in [SurfParamType::U, SurfParamType::V] {
            assert_eq!(
                s.find_tessellation_splits(&k, direction, &domain, 0.01, 10.0, 0.0, false)
                    .unwrap(),
                vec![0.0, 1.0]
            );
            let (a, b) = s
                .create_iso_boundaries(&k, direction, 0.01)
                .unwrap()
                .unwrap();
            let a = a.evaluate_point(&k, 0.5).unwrap();
            let b = b.evaluate_point(&k, 0.5).unwrap();
            if direction == SurfParamType::U {
                assert_eq!((a.x, b.x), (0.0, 1.0));
            } else {
                assert_eq!((a.y, b.y), (0.0, 1.0));
            }
        }
        assert!(s
            .create_iso_boundaries(&k, SurfParamType::Unknown, 0.01)
            .unwrap()
            .is_none());
    }
    #[test]
    fn excessive_split_count_returns_error_before_allocating() {
        let s = plane();
        let k = Kernel::default();
        assert!(s
            .find_tessellation_splits(
                &k,
                SurfParamType::U,
                &s.natural_uv_domain_if_built(),
                0.01,
                0.0,
                1e-100,
                false
            )
            .is_err());
    }
}
