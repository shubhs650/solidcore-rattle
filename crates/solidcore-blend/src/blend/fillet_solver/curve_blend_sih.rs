// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::curve_blend_sih` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend1::blend::fillet_solver::curve_blend_sih::*;
pub use ::solidcore_blend2::blend::fillet_solver::curve_blend_sih::*;
pub use ::solidcore_blend3::blend::fillet_solver::curve_blend_sih::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_geom::p1::{FilletBrep, FilletGeomId};
use crate::blend::fillet_intersector::{FilletSolverOps as IntersectorOps, HandlingAlgorithmType};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, SolverFailure};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::is_zero;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::{EdgeId, EdgeuseId, FaceId};

#[cfg(test)]
pub mod tests {

    use super::*;

    /// Fork 66b02de (`SER( pBlend->InsertKnots(..) )` of the blend piece): a knot past
    /// the interpolant's `[0, 1]` cannot be inserted. Upstream drops the status;
    /// the error is returned (WR-661).
    #[test]
    fn blend_returns_a_failed_knot_insertion() {
        let prev = BSplineCurve::create_line_segment(3, Vec3::ZERO, Vec3::X).unwrap();
        let next = BSplineCurve::create_line_segment(3, Vec3::X * 2.0, Vec3::X * 3.0).unwrap();
        assert!(blend_curve(3, &prev, 1.0, &next, 0.0, &[5.0]).is_err());
        assert!(blend_curve(3, &prev, 1.0, &next, 0.0, &[0.5]).is_ok());
    }
    use crate::blend::fillet_corner::p3::IndexedSolvers;
    use crate::blend::fillet_solver::p1::{FilletExecutiveRef, FilletSolver};

    #[test]
    fn handler_is_smoothing() {
        let h = MakeCurveBlendSih::new(1.5);
        assert_eq!(h.algorithm_type(), HandlingAlgorithmType::Smoothing);
        assert_eq!(h.step_back_dist_factor, 1.5);
    }

    #[test]
    fn temporary_solver_reads_the_executive_handler() {
        let mut unloaded = FilletSolver::new(1e-5, 1e-3, 0.01);
        unloaded.executive_curve_blend_sih = Some(MakeCurveBlendSih::new(9.0));
        let mut loaded = FilletSolver::new(1e-5, 1e-3, 0.01);
        loaded.executive = Some(FilletExecutiveRef);
        loaded.executive_self_intersection_handler = Some(HandlingAlgorithmType::Smoothing);
        loaded.executive_curve_blend_sih = Some(MakeCurveBlendSih::new(1.0));
        let table = [unloaded, loaded];
        let mut temp = FilletSolver::new(1e-5, 1e-3, 0.01);
        inherit_executive_handler(&mut temp, &IndexedSolvers(&table));
        assert_eq!(
            temp.executive_self_intersection_handler,
            Some(HandlingAlgorithmType::Smoothing)
        );
        assert_eq!(
            temp.executive_curve_blend_sih,
            Some(MakeCurveBlendSih::new(1.0))
        );
    }

    #[test]
    fn step_back_halves_overshooting_steps() {
        let mut prev = Extent1d::from_min_max(0.0, 1.0);
        let mut next = Extent1d::from_min_max(0.0, 1.0);
        step_back(
            10.0,
            0.5,
            Vec3::new(1.0, 0.0, 0.0),
            0.5,
            Vec3::new(0.0, 2.0, 0.0),
            &mut prev,
            &mut next,
        )
        .unwrap();
        assert_eq!((prev.min(), prev.max()), (0.0, 0.25));
        assert_eq!((next.min(), next.max()), (0.75, 1.0));
        let zero = step_back(1.0, 0.5, Vec3::ZERO, 0.5, Vec3::ZERO, &mut prev, &mut next);
        assert!(zero.is_err());
    }
}
