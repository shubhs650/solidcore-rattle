// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_silhouette` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::intersect::surface_silhouette::*;
pub use ::solidcore_geometry8::intersect::surface_silhouette::*;
pub use ::solidcore_geometry9::intersect::surface_silhouette::*;
pub use ::solidcore_intersect::intersect::surface_silhouette::*;

use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::circle_find_silhouette_points;
use crate::geom::global_solver::{Branch, GlobalSolver};
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::geom::tol::are_same;
use crate::geom::tree::{AuxDataType, NodeData, SurfaceAux};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_tracer::{
    BoundaryCurve, SurfaceTrace, SurfaceTracer, TracePoint, TracePointType,
};
use crate::kernel::Kernel;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::curve_bounded_surface::NormalSection;
use crate::surface::surface::p2::{drop_vectors, evaluate_geometric, GeometricProperties};
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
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
    fn constructor_unitizes_view_direction() {
        let k = &Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let t = SurfaceSilhouette::new(k, &s, &d, false, Vec3::new(0.0, 3.0, 4.0)).unwrap();
        assert!((t.eye.length() - 1.0).abs() < 1e-15);
        let z = SurfaceSilhouette::new(k, &s, &d, false, Vec3::ZERO).unwrap();
        assert_eq!(z.eye, Vec3::Z);
        let p = SurfaceSilhouette::new(k, &s, &d, true, Vec3::new(0.0, 3.0, 4.0)).unwrap();
        assert_eq!(p.eye, Vec3::new(0.0, 3.0, 4.0));
        assert!(is_kind_of(TYPE));
        assert!(is_kind_of(crate::intersect::surface_tracer::TYPE));
        assert!(!is_kind_of(0));
    }

    #[test]
    fn plane_point_on_curve() {
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let k = Kernel::default();
        // viewed edge-on: every point is a silhouette point
        let t = SurfaceSilhouette::new(&k, &s, &d, false, Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let mut uv = Vec2::new(2.0, 3.0);
        assert!(t.does_point_lie_on_curve(&k, &mut uv, false).unwrap());
        // viewed from above: none is
        let t = SurfaceSilhouette::new(&k, &s, &d, false, Vec3::new(0.0, 0.0, 1.0)).unwrap();
        assert!(!t.does_point_lie_on_curve(&k, &mut uv, false).unwrap());
        // perspective eye on the plane's line of sight
        let t = SurfaceSilhouette::new(&k, &s, &d, true, Vec3::new(2.0, 3.0, 5.0)).unwrap();
        assert!(!t.does_point_lie_on_curve(&k, &mut uv, false).unwrap());
    }

    #[test]
    fn plane_point_values_without_tangent_fail() {
        let k = &Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        // the silhouette function is constant: no direction, no previous point
        let t = SurfaceSilhouette::new(k, &s, &d, false, Vec3::new(0.3, 0.2, 1.0)).unwrap();
        let mut p = TracePoint::new();
        let r = t.compute_point_values(k, Vec2::new(1.0, 1.0), &mut p, None);
        assert!(r.is_err());
        // eye point on the surface
        let t = SurfaceSilhouette::new(k, &s, &d, true, Vec3::new(1.0, 1.0, 0.0)).unwrap();
        let mut p = TracePoint::new();
        let r = t.compute_point_values(k, Vec2::new(1.0, 1.0), &mut p, None);
        assert!(r.is_err());
    }

    #[test]
    fn plane_local_point_solve_serendipity() {
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let k = Kernel::default();
        let t = SurfaceSilhouette::new(&k, &s, &d, false, Vec3::new(0.0, 1.0, 0.0)).unwrap();
        let r = t
            .local_point_solve(&k, &TracePoint::new(), Vec2::new(12.0, -1.0))
            .unwrap();
        assert_eq!(r, Some(Vec2::new(10.0, 0.0)));
        // off the silhouette: the uv direction vanishes on a plane
        let t = SurfaceSilhouette::new(&k, &s, &d, false, Vec3::new(0.0, 1.0, 1.0)).unwrap();
        let r = t
            .local_point_solve(&k, &TracePoint::new(), Vec2::new(1.0, 1.0))
            .unwrap();
        assert_eq!(r, None);
    }

    #[test]
    fn patch_culling() {
        let k = &Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
        let t = SurfaceSilhouette::new(k, &s, &d, false, Vec3::new(0.0, 0.0, 1.0)).unwrap();
        let mut pb = PolarBox::new();
        pb.add_vector(Vec3::new(0.0, 0.0, 1.0), None);
        let ps = PseudoBox::new();
        // a normal box around +z has no vector perpendicular to +z
        assert!(!t
            .patch_may_contain_answers(AuxDataType::BezierSurface, || Ok(Some((pb, ps))))
            .unwrap());
        // other node kinds and null patches are never culled
        assert!(t
            .patch_may_contain_answers(AuxDataType::AuxData, || Ok(Some((pb, ps))))
            .unwrap());
        assert!(t
            .patch_may_contain_answers(AuxDataType::BezierSurface, || Ok(None))
            .unwrap());
        let mut pb2 = PolarBox::new();
        pb2.add_vector(Vec3::new(1.0, 0.0, 0.0), None);
        assert!(t
            .patch_may_contain_answers(AuxDataType::BezierSurface, || Ok(Some((pb2, ps))))
            .unwrap());
    }

    #[test]
    fn wired_callees_do_not_defer() {
        let k = &Kernel::default();
        let s = plane();
        let efo = FindSilSingEfo::new(k, &s, Vec2::ZERO, Vec2::new(1.0, 1.0), true, false, Vec3::Z);
        let mut out = FunctionValue::default();
        assert!(!efo
            .evaluate_into(k, 0.5, &mut out)
            .err()
            .is_some_and(|e| e.is_unported()));
    }
}
