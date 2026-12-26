// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_tracer` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::intersect::surface_tracer::*;
pub use ::solidcore_geometry6::intersect::surface_tracer::*;
pub use ::solidcore_geometry8::intersect::surface_tracer::*;
pub use ::solidcore_intersect::intersect::surface_tracer::*;

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p5::make_curve_cache;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    Branch, GlobalSolve, GlobalSolver, SolutionRequested, SolveRequest, SolverOperation,
};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::is_zero;
use crate::geom::tree::{NodeData, SurfaceAux, Tree};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::surface_cache;
use crate::surface::surface::Surface;
use crate::surface::surface_cache::SurfaceCache;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::surface::plane::Plane;

    fn plane() -> Surface {
        Surface::from(Plane::new(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec2::new(1.0, 1.0),
            &Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0),
        ))
    }

    #[test]
    fn constructor_tolerances() {
        let k = &Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let t = SurfaceTracer::new(k, &s, &d).unwrap();
        let diag = (200.0_f64).sqrt();
        assert!((t.approx_tol_3d() - diag / 1000.0).abs() < 1e-15);
        assert!((t.ang_tol_rad() - 20.0 * PI / 180.0).abs() < 1e-15);
        assert!(t.curve_points.is_empty() && t.start_points.is_empty());
        assert_eq!(t.compute_step_size(0.0), 0.1);
        assert_eq!(t.compute_step_size(0.25), 0.25);
    }

    #[test]
    fn start_points_are_unique() {
        let k = &Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let mut t = SurfaceTracer::new(k, &s, &d).unwrap();
        let mut p = TracePoint::new();
        p.point_type = TracePointType::Normal;
        p.curve_uv[0] = Vec2::new(1.0, 2.0);
        let a = t.new_point(p);
        let b = t.new_point(p);
        t.add_start_point(a).unwrap();
        t.add_start_point(b).unwrap();
        assert_eq!(t.start_points, vec![a]);

        // singular points with opposite tangents are different
        let mut q = p;
        q.point_type = TracePointType::Singularity;
        q.curve_3d[1] = Vec3::new(1.0, 0.0, 0.0);
        let c = t.new_point(q);
        q.curve_3d[1] = Vec3::new(-1.0, 0.0, 0.0);
        let e = t.new_point(q);
        t.add_start_point(c).unwrap();
        t.add_start_point(e).unwrap();
        assert_eq!(t.start_points, vec![a, c, e]);
    }

    #[test]
    fn reverse_reparameterises() {
        let k = &Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let mut t = SurfaceTracer::new(k, &s, &d).unwrap();
        // a caller reversing an empty tracer: its own input, not a kernel defect
        let e = t.reverse_curve_direction().unwrap_err();
        assert_eq!(
            e.intersect_failure(),
            Some(&IntersectFailure::NoCurveToReverse)
        );
        assert_eq!(e.kind(), crate::error::ErrorKind::InvalidInput);
        assert!(!e.is_defect());
        assert_eq!(e.upstream_status(), Some(1006));
        for (i, param) in [0.0, 1.0, 3.0].into_iter().enumerate() {
            let mut p = TracePoint::new();
            p.curve_parameter = param;
            p.curve_uv[1] = Vec2::new(1.0, 0.0);
            p.user_long = i as u64;
            let id = t.new_point(p);
            t.add_point_to_curve(id);
        }
        t.reverse_curve_direction().unwrap();
        let params: Vec<f64> = t
            .curve_points
            .iter()
            .map(|&id| t.point(id).unwrap().curve_parameter)
            .collect();
        assert_eq!(params, vec![0.0, 2.0, 3.0]);
        let first = t.point(t.curve_points[0]).unwrap();
        assert_eq!(first.user_long, 2);
        assert_eq!(first.curve_uv[1], Vec2::new(-1.0, 0.0));
    }

    #[test]
    fn flush_single_tangent_point_is_degenerate() {
        let k = &Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let mut t = SurfaceTracer::new(k, &s, &d).unwrap();
        let mut p = TracePoint::new();
        p.point_type = TracePointType::TangentPoint;
        p.curve_3d[0] = Vec3::new(1.0, 2.0, 0.0);
        p.curve_uv[0] = Vec2::new(1.0, 2.0);
        p.surf_drop_dist = 0.5;
        p.surf_norm_line_dist = 0.25;
        let id = t.new_point(p);
        t.add_point_to_curve(id);
        let mut out = TraceOutput::default();
        flush_curve(k, &mut t, &mut out, None).unwrap();
        assert!(t.curve_points.is_empty());
        assert_eq!(out.curves_3d.len(), 1);
        assert_eq!(out.uv_curves.len(), 1);
        assert_eq!(out.max_drop_dists, vec![0.5]);
        assert_eq!(out.deviations, vec![0.25]);

        t.point_mut(id).unwrap().curve_uv[0].y = f64::NAN;
        t.add_point_to_curve(id);
        let mut out = TraceOutput::default();
        let err = flush_curve_in(k, &mut t, &mut out, None, true).unwrap_err();
        assert_eq!(
            err.intersect_failure(),
            Some(&IntersectFailure::UvPolygonNotInDomain)
        );
        assert!(out.curves_3d.is_empty() && out.uv_curves.is_empty());
    }

    #[test]
    fn fallback_drop_checks_the_whole_uv_span_before_storing_either_curve() {
        use crate::curve::line::Line;
        let k = &Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0., 0., 10., 10.);
        let at = |x| Vec3::new(x, 1., 0.);
        let line = Curve::from(Line::create_line_segment(3, at(0.), at(1.), None).unwrap());
        let mut t = SurfaceTracer::new(k, &s, &d).unwrap();
        let mut out = TraceOutput::default();
        // Retry after a refusal, then keep the accepted curve across a second refusal.
        for (slope, bounded, expected) in [
            (-6., true, 0),
            (0., true, 1),
            (-6., true, 1),
            (-6., false, 2),
        ] {
            // The ends are inside. Opposite slopes of magnitude six
            // make the midpoint fall to V = -1/2.
            for (x, dy) in [(0., slope), (1., -slope)] {
                let mut p = TracePoint::new();
                p.curve_parameter = x;
                p.curve_3d = [at(x), Vec3::new(1., 0., 0.), Vec3::ZERO];
                p.curve_uv = [Vec2::new(x, 1.), Vec2::new(1., dy), Vec2::ZERO];
                let id = t.new_point(p);
                t.add_point_to_curve(id);
            }
            let result = if bounded {
                flush_curve_in(k, &mut t, &mut out, Some(&line), true)
            } else {
                flush_curve(k, &mut t, &mut out, Some(&line))
            };
            assert!(t.curve_points.is_empty());
            if !bounded || slope == 0. {
                result.unwrap();
            } else {
                assert_eq!(
                    result.unwrap_err().intersect_failure(),
                    Some(&IntersectFailure::UvPolygonNotInDomain)
                );
            }
            assert_eq!(out.uv_curves.len(), expected);
            assert_eq!(out.curves_3d.len(), expected);
            assert_eq!(out.deviations.len(), expected);
            assert_eq!(out.max_drop_dists.len(), expected);
        }
    }

    #[test]
    fn flush_two_close_points_makes_nothing() {
        let k = &Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let mut t = SurfaceTracer::new(k, &s, &d).unwrap();
        for x in [0.0, 1e-6] {
            let mut p = TracePoint::new();
            p.curve_3d[0] = Vec3::new(x, 0.0, 0.0);
            let id = t.new_point(p);
            t.add_point_to_curve(id);
        }
        let mut out = TraceOutput::default();
        flush_curve(k, &mut t, &mut out, None).unwrap();
        assert!(out.curves_3d.is_empty() && out.max_drop_dists.is_empty());
    }

    #[test]
    fn base_hooks_fail() {
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let k = Kernel::default();
        let mut t = SurfaceTracer::new(&k, &s, &d).unwrap();
        let mut p = TracePoint::new();
        assert!(t
            .compute_point_values(&k, Vec2::ZERO, &mut p, None, None)
            .is_err());
        let mut uv = Vec2::ZERO;
        assert!(!t.does_point_lie_on_curve(&k, &mut uv, true).unwrap());
        assert!(!t.test_iso_curve(&k, SurfParamType::U, 0.0).unwrap());
        // (the cache builds: its continuities are surface::surface::p6)
        assert!(tracer_surface_cache::<()>(&k, &t).is_ok());
    }

    #[test]
    fn test_point_on_boundary_removes_start_points() {
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let k = Kernel::default();
        let mut t = SurfaceTracer::new(&k, &s, &d).unwrap();
        let mut p = TracePoint::new();
        p.curve_uv[0] = Vec2::new(10.0, 5.0);
        let a = t.new_point(p);
        t.add_start_point(a).unwrap();
        let mut q = p;
        assert!(t.test_point(&k, &mut q).unwrap());
        assert!(t.start_points.is_empty());
        q.curve_uv[0] = Vec2::new(5.0, 5.0);
        assert!(!t.test_point(&k, &mut q).unwrap());
        q.point_type = TracePointType::TangentPoint;
        assert!(t.test_point(&k, &mut q).unwrap());
    }
}
