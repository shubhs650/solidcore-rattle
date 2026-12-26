// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p2` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::intersect::surface_drop_lib::p2::*;
pub use ::solidcore_geometry4::intersect::surface_drop_lib::p2::*;
pub use ::solidcore_geometry6::intersect::surface_drop_lib::p2::*;
pub use ::solidcore_geometry8::intersect::surface_drop_lib::p2::*;
pub use ::solidcore_intersect::intersect::surface_drop_lib::p2::*;

use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{
    ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NOT_CONVERGING, SM_ERR_NULL_POINTER,
};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    directional_derivs, is_dog_leg, line_point_distance, vec_lin_comb_two_vectors,
};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::SolutionArray;
use crate::geom::tol::scaled_zero2;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, max3, rad_to_deg, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::surface::p1::{map_to_2d_dir, zone_tol_3d};
use crate::surface::surface::p2::{drop_vectors, SurfaceKind};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p7::{approx_derivative_lengths, drop_vectors_at};
use crate::surface::surface::Surface;
use crate::topology::ObjectHandle;

use super::boundary_moves::{fix_boundary_curves_bounded, MoveBound};
use super::knot_lines::KnotLines;
use super::p1::{fix_boundary_curves, DropPt, SM_ERR_OUTSIDE_OF_DOMAIN, SM_SUCCESS};

/// `SM_ERR_INVALID_INPUT` (`SmMessages.h`).
pub use crate::error::SM_ERR_INVALID_INPUT;

/// `SM_ERR_NOT_WITHIN_TOLERANCE` (`SmMessages.h`): the curve point is not on the
/// surface normal line at its drop point.
pub use crate::error::SM_ERR_NOT_WITHIN_TOLERANCE;

/// `SM_ERR_BAD_SURFACE_POINT` (`SmMessages.h`): the span start is outside the domain.
pub use crate::error::SM_ERR_BAD_SURFACE_POINT;

/// `SM_ERR_BAD_TANGENT_DROP` (`SmMessages.h`): the curve tangent dropped to a surface
/// tangent that is not parallel to it.
pub use crate::error::SM_ERR_BAD_TANGENT_DROP;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::geom::extent2d::Extent2d;
    use crate::math::det;
    use crate::surface::plane::Plane;

    fn plane() -> Surface {
        Surface::from(Plane::new(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec2::new(1.0, 1.0),
            &Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0),
        ))
    }

    fn pt(t: f64, uv: Point2, duv: Vec2) -> DropPt {
        let mut p = DropPt::new(t, Some(false));
        p.uv_pd = [uv, duv];
        p.on_pole = Some(false);
        p
    }

    #[test]
    fn add_to_curve_builds_and_flushes() {
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let mut poly = Vec::new();
        let mut knots = Vec::new();
        let mut curves = Vec::new();
        let mut ch = false;
        let a = pt(0.0, Point2::new(0.1, 0.1), Vec2::new(0.5, 0.0));
        let b = pt(1.0, Point2::new(0.6, 0.1), Vec2::new(0.5, 0.0));
        let c = pt(2.0, Point2::new(0.6, 0.6), Vec2::new(0.0, 0.5));
        let mut add = |p: &DropPt, q: &DropPt, poly: &mut Vec<Point3>, knots: &mut Vec<f64>| {
            add_to_curve(
                &Kernel::default(),
                &s,
                &d,
                p,
                q,
                poly,
                knots,
                1e-6,
                1e-9,
                1e-9,
                &mut curves,
                &mut ch,
            )
        };
        add(&a, &b, &mut poly, &mut knots).unwrap();
        assert_eq!(poly.len(), 4);
        assert_eq!(knots, vec![0.0, 1.0]);
        add(&b, &c, &mut poly, &mut knots).unwrap();
        assert_eq!(poly.len(), 7);
        // a discontinuous span flushes the curve
        add(&a, &b, &mut poly, &mut knots).unwrap();
        assert_eq!(poly.len(), 4);
        // a zero length span flushes and is skipped
        add(&b, &b, &mut poly, &mut knots).unwrap();
        assert!(poly.is_empty() && knots.is_empty());
        assert_eq!(curves.len(), 2);
        assert!(!ch);
    }

    #[test]
    fn preserving_a_near_boundary_uv_drop_keeps_the_transverse_tangent() {
        let k = Kernel::default();
        let surface = plane();
        let domain = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        // The exact line v = 1 - 2^-20 u approaches the boundary obliquely.
        // Its whole polygon is inside, including the endpoint on v = 1.
        let slope = det::powi(2.0_f64, -20);
        let tangent = Vec2::new(1.0, -slope);
        let a = pt(0.0, Point2::new(0.0, 1.0), tangent);
        let b = pt(0.5, Point2::new(0.5, 1.0 - slope / 2.0), tangent);
        let c = pt(1.0, Point2::new(1.0, 1.0 - slope), tangent);
        let mut polygon = Vec::new();
        let mut knots = Vec::new();
        let mut curves = Vec::new();
        let mut changed = false;
        // The last span starts a second curve, exercising the intermediate flush.
        for (start, end) in [(&a, &b), (&b, &c), (&a, &b)] {
            add_to_curve_with_policy(
                &k,
                &surface,
                &domain,
                start,
                end,
                &mut polygon,
                &mut knots,
                slope,
                slope,
                slope,
                &mut curves,
                &mut changed,
                BoundaryPolicy::Preserve,
            )
            .unwrap();
        }
        assert_eq!(curves.len(), 1);
        flush_curve_with_policy(
            &domain,
            &mut polygon,
            &mut knots,
            slope,
            slope,
            &mut curves,
            &mut changed,
            BoundaryPolicy::Preserve,
        )
        .unwrap();
        assert_eq!(curves.len(), 2);
        assert!(!changed);
        for curve in curves {
            for fraction in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let t = curve.natural_interval().evaluate(fraction);
                let jet = curve.evaluate(t, 1, false, false).unwrap();
                // Cubic evaluation has rounding; it must retain the line and its
                // nonzero cross-boundary derivative, including at the shared knot.
                assert!((jet[0].y - (1.0 - slope * t)).abs() <= 32.0 * f64::EPSILON);
                assert!((jet[1].y + slope).abs() <= 32.0 * f64::EPSILON);
            }
        }
    }

    #[test]
    fn preserving_a_uv_drop_refuses_an_unproved_span_instead_of_snapping_it() {
        let k = Kernel::default();
        let surface = plane();
        let domain = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        for derivative in [1.0, f64::NAN] {
            let a = pt(0.0, Point2::new(0.0, 1.0), Vec2::new(1.0, derivative));
            let b = pt(1.0, Point2::new(1.0, 0.5), Vec2::new(1.0, 0.0));
            let mut polygon = Vec::new();
            let mut knots = Vec::new();
            let mut curves = Vec::new();
            let mut changed = false;
            assert!(add_to_curve_with_policy(
                &k,
                &surface,
                &domain,
                &a,
                &b,
                &mut polygon,
                &mut knots,
                1.0,
                1.0,
                1.0,
                &mut curves,
                &mut changed,
                BoundaryPolicy::Preserve,
            )
            .is_err());
            assert!(polygon.is_empty() && knots.is_empty() && curves.is_empty());
            assert!(!changed);
        }
    }

    #[test]
    fn flush_without_knots_is_a_no_op() {
        let d = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let mut curves = Vec::new();
        let mut ch = false;
        flush_curve(
            &d,
            &mut Vec::new(),
            &mut Vec::new(),
            0.0,
            0.0,
            &mut curves,
            &mut ch,
        )
        .unwrap();
        assert!(curves.is_empty() && !ch);
    }

    /// The two-span polygon about the knot point `k` with neighbours `a` and `b` (its end
    /// knot points well inside `[0, 1]^2`), flushed with UV tolerances 0.01 through the
    /// fix-up `bound` gives (upstream's without): the result, the stored curves, the
    /// `fix_bc_change` flag and the breakpoints left behind.
    fn flush_about(
        a: (f64, f64),
        k: (f64, f64),
        b: (f64, f64),
        knots: [f64; 3],
        bound: Option<&MoveBound>,
    ) -> (Result<()>, Vec<BSplineCurve>, bool, Vec<f64>) {
        let kernel = Kernel::default();
        let domain = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let mut polygon: Vec<Point3> = [(0.2, 0.3), (0.3, 0.2), a, k, b, (0.7, 0.2), (0.8, 0.3)]
            .iter()
            .map(|&(u, v)| Point3::new(u, v, 0.0))
            .collect();
        let mut knots = knots.to_vec();
        let (mut curves, mut changed) = (Vec::new(), false);
        let r = flush_curve_bounded(
            &domain,
            &mut polygon,
            &mut knots,
            0.01,
            0.01,
            &mut curves,
            &mut changed,
            bound.map(|m| (&kernel, m)),
        );
        (r, curves, changed, knots)
    }

    /// The stored curve's control points, asserted in `[0, 1]^2`, and the sine of its turn at
    /// the knot `t` (from its left first derivative to its right one, asserted not reversed).
    fn stored_turn(curve: &BSplineCurve, t: f64) -> (Vec<Point3>, f64) {
        let (points, _) = curve.control_polygon().unwrap();
        let inside = |c: f64| (0.0..=1.0).contains(&c);
        assert!(
            points.iter().all(|p| inside(p.x) && inside(p.y)),
            "{points:?}"
        );
        let left = curve.evaluate(t, 1, true, false).unwrap()[1];
        let right = curve.evaluate(t, 1, false, false).unwrap()[1];
        assert!(left.dot(right) > 0.0, "{left:?} {right:?}");
        let sin = (left.x * right.y - left.y * right.x) / (left.length() * right.length());
        (points, sin)
    }

    /// #35013: at an interior knot within the UV tolerance of v = 0 that the curve crosses
    /// (mostly across it, so not flattened), a handle outside the domain is shortened towards
    /// the knot onto v = 0, and the stored curve keeps its tangent there. The review's polygon
    /// (knot spans 3 and 1, both derivatives (0.003, 0.012) at the knot) had only its v
    /// clamped: (0.003, 0.005) in, a 17 degree corner (sine 0.29). Controls: handles inside
    /// are stored as traced. At an exact contact and a crossing near a corner, the
    /// shorter legs would create tight bends. The longer controls flatten at the
    /// contact and preserve the 4:3 direction at the crossing.
    #[test]
    fn a_flush_shortens_a_crossing_handle_into_the_domain_keeping_its_tangent() {
        let k = (0.5, 0.005);
        // the review's counterexample: 5/12 of the handle kept, (0.49875, 0)
        let (r, curves, changed, knots) =
            flush_about((0.497, -0.007), k, (0.501, 0.009), [0.0, 3.0, 4.0], None);
        r.unwrap();
        assert!(changed && knots.is_empty() && curves.len() == 1);
        let (p, sin) = stored_turn(&curves[0], 3.0);
        assert!(sin.abs() < 1e-9, "{sin}");
        assert_eq!(p[2].y, 0.0);
        assert!((p[2].x - 0.49875).abs() < 1e-12, "{:?}", p[2]);
        assert_eq!((p[4].x, p[4].y), (0.501, 0.009));

        // control: both handles inside (the same direction, shorter) are stored as traced
        let (a, b) = ((0.49925, 0.002), (0.50025, 0.006));
        let (r, curves, changed, _) = flush_about(a, k, b, [0.0, 3.0, 4.0], None);
        r.unwrap();
        assert!(!changed);
        let (p, sin) = stored_turn(&curves[0], 3.0);
        assert!(sin.abs() < 1e-9, "{sin}");
        assert_eq!([(p[2].x, p[2].y), (p[4].x, p[4].y)], [a, b]);

        // Exact contact would flatten both handles onto V = 0.
        let (r, curves, changed, _) = flush_about(
            (0.497, -0.012),
            (0.5, 0.0),
            (0.501, 0.004),
            [0.0, 3.0, 4.0],
            None,
        );
        assert_eq!(
            r.unwrap_err().intersect_failure(),
            Some(&IntersectFailure::UvPolygonNotInDomain)
        );
        assert!(curves.is_empty() && !changed);
        // Flattening the short legs above puts both end radii below
        // 1e-4. Longer legs allow the same contact.
        let (r, curves, changed, _) = flush_about(
            (0.47, -0.012),
            (0.5, 0.0),
            (0.51, 0.004),
            [0.0, 3.0, 4.0],
            None,
        );
        r.unwrap();
        assert!(changed);
        let (p, sin) = stored_turn(&curves[0], 3.0);
        assert!(sin.abs() < 1e-9, "{sin}");
        assert_eq!(
            [(p[2].x, p[2].y), (p[4].x, p[4].y)],
            [(0.47, 0.0), (0.51, 0.0)]
        );

        // Clipping to U = 0 would leave only 1/400 of the leg and create a tight bend.
        let b = (0.00401, 0.004);
        let (r, curves, changed, _) =
            flush_about((-0.00399, -0.002), (1e-5, 0.001), b, [0.0, 1.0, 2.0], None);
        assert_eq!(
            r.unwrap_err().intersect_failure(),
            Some(&IntersectFailure::UvPolygonNotInDomain)
        );
        assert!(curves.is_empty() && !changed);
        // Keep the 4:3 direction with more room before U reaches zero.
        let b = (0.007, 0.007);
        let (r, curves, changed, _) =
            flush_about((-0.001, 0.001), (0.003, 0.004), b, [0., 1., 2.], None);
        r.unwrap();
        assert!(changed);
        let (p, sin) = stored_turn(&curves[0], 1.0);
        assert!(sin.abs() < 1e-9, "{sin}");
        assert_eq!(p[2].x, 0.0);
        assert!(p[2].y > 0.0, "{:?}", p[2]);
        assert_eq!((p[4].x, p[4].y), b);
    }

    /// #35013 through the bounded fix-up, on the plane `(u, v, 0)` (both partials of length
    /// 1): the review's handle shortened onto v = 0 moves by (0.00175, 0.007), a span bound of
    /// 4/9 0.00875 = 0.0039. Within a 0.01 budget the curve is stored with its tangent and
    /// that bound counted. With 0.0035 left, keep the contained original,
    /// even though clamping V alone would fit and create a 17 degree corner.
    /// Lowering the knot makes the clipped bend too tight. A longer
    /// crossing clears the bend test but exceeds the movement budget.
    #[test]
    fn a_bounded_flush_shortens_a_crossing_handle_or_refuses_the_curve() {
        use crate::nurbs::b_spline_surface::p1::BSplineSurface;
        use crate::nurbs::math::CPoint;
        let plane = |budget: f64| {
            let w = |u: f64, v: f64| CPoint::new(u, v, 0.0, 1.0);
            let pw = vec![
                vec![w(0.0, 0.0), w(0.0, 1.0)],
                vec![w(1.0, 0.0), w(1.0, 1.0)],
            ];
            let kn = [0.0, 0.0, 1.0, 1.0];
            let s = BSplineSurface::from_data(1, 1, 1, 1, 3, 3, &pw, &kn, &kn).unwrap();
            MoveBound::of(&Kernel::default(), &Surface::from(s), budget).unwrap()
        };
        let (a, k, b) = ((0.497, -0.007), (0.5, 0.005), (0.501, 0.009));
        let knots = [0.0, 3.0, 4.0];

        let ample = plane(0.01);
        let (r, curves, changed, left) = flush_about(a, k, b, knots, Some(&ample));
        r.unwrap();
        assert!(changed && left.is_empty() && !ample.refused());
        let (p, sin) = stored_turn(&curves[0], 3.0);
        assert!(sin.abs() < 1e-9, "{sin}");
        assert_eq!(p[2].y, 0.0);
        let spent = ample.spent();
        assert!((0.0038..0.004).contains(&spent), "{spent}");

        let short = plane(0.0035);
        let (r, curves, changed, left) = flush_about(a, k, b, knots, Some(&short));
        r.unwrap();
        assert!(!changed && left.is_empty() && !short.refused());
        assert_eq!(short.spent(), 0.);
        let (p, _) = curves[0].control_polygon().unwrap();
        assert_eq!((p[2].x, p[2].y), a);
        assert_eq!((p[4].x, p[4].y), b);

        // At t = 0.98 the first span of the lower crossing is below V = 0.
        let lower = |(x, y): (f64, f64)| (x, y - 0.0049);
        let short = plane(0.0035);
        let (r, curves, changed, left) =
            flush_about(lower(a), lower(k), lower(b), knots, Some(&short));
        assert_eq!(
            r.unwrap_err().intersect_failure(),
            Some(&IntersectFailure::UvPolygonNotInDomain)
        );
        assert!(curves.is_empty() && !changed && short.refused());
        assert_eq!(left, knots);
        // At the original height, extend the incoming leg on the same
        // line. Its clip preserves the radius but exceeds the budget.
        let short = plane(0.0035);
        let (r, curves, changed, left) = flush_about((0.48875, -0.04), k, b, knots, Some(&short));
        assert_eq!(
            r.unwrap_err().intersect_failure(),
            Some(&IntersectFailure::MoveNotProved { budget: 0.0035 })
        );
        assert!(curves.is_empty() && !changed && short.refused());
        assert_eq!(left, knots);
    }

    /// The review's corner through the flush (tolerances 0.01, breakpoints 0, 1, 2): `A =
    /// (-0.0003, -0.000199)`, outside u = 0 and v = 0 at `K = (0.0001, 0.000001)`, and `B =
    /// (0.0005, 0.000201)`, slope 0.5 through K. Flattened, A and B were stored on K's v: left
    /// and right derivatives (0.0003, 0) and (0.0012, 0), slope 0 with no turn. Now A is kept at
    /// (0.000098, 0) on its own direction: left (6e-6, 3e-6), right (0.0012, 0.0006), by
    /// upstream's fix-up and the bounded one alike (its bound 4/9 0.000597 counted); the same
    /// mirrored to the corner (1, 1) with u and v swapped and the curve reversed. Past a small
    /// budget nothing is stored and the breakpoints are kept.
    #[test]
    fn a_flush_keeps_the_tangent_of_a_corner_handle_outside_both_coordinates() {
        use crate::nurbs::b_spline_surface::p1::BSplineSurface;
        use crate::nurbs::math::CPoint;
        type Uv = (f64, f64);
        type Frame = fn(Uv) -> Uv;
        let plane = |budget: f64| {
            let w = |u: f64, v: f64| CPoint::new(u, v, 0.0, 1.0);
            let pw = vec![
                vec![w(0.0, 0.0), w(0.0, 1.0)],
                vec![w(1.0, 0.0), w(1.0, 1.0)],
            ];
            let kn = [0.0, 0.0, 1.0, 1.0];
            let s = BSplineSurface::from_data(1, 1, 1, 1, 3, 3, &pw, &kn, &kn).unwrap();
            MoveBound::of(&Kernel::default(), &Surface::from(s), budget).unwrap()
        };
        // (the frame, whether the curve runs from B to A)
        let frames: [(Frame, bool); 2] =
            [(|p: Uv| p, false), (|(u, v): Uv| (1.0 - v, 1.0 - u), true)];
        let knots = [0.0, 1.0, 2.0];
        for (to, reversed) in frames {
            let (a, k, b) = (
                to((-0.0003, -0.000199)),
                to((0.0001, 0.000001)),
                to((0.0005, 0.000201)),
            );
            let kept = to((0.000098, 0.0));
            // the handles in the curve's order, as traced and as stored
            let (prev, next, prev_kept, next_kept) = if reversed {
                (b, a, b, kept)
            } else {
                (a, b, kept, b)
            };
            for budget in [None, Some(0.1)] {
                let bound = budget.map(plane);
                let (r, curves, changed, left) = flush_about(prev, k, next, knots, bound.as_ref());
                r.unwrap();
                assert!(
                    changed && left.is_empty() && curves.len() == 1,
                    "{budget:?}"
                );
                let (p, sin) = stored_turn(&curves[0], 1.0);
                assert!(sin.abs() < 1e-8, "{budget:?}: {sin}");
                for (i, (x, y)) in [(2, prev_kept), (4, next_kept)] {
                    let off = det::hypot(p[i].x - x, p[i].y - y);
                    assert!(off <= 1e-12, "{budget:?} {i}: {:?}", p[i]);
                }
                // the full one-sided derivatives at K: 3 (K - P2) arriving and 3 (P4 - K)
                // leaving. `from_left` is upstream's NL_LEFT, the span starting at the knot,
                // so `true` is the limit from the right (as p3's `ahead` and `leaving`).
                let d = |from_left: bool| curves[0].evaluate(1.0, 1, from_left, false).unwrap()[1];
                let (arriving, leaving) = (d(false), d(true));
                // the traced direction through K, in the curve's order
                let along = (next.0 - prev.0, next.1 - prev.1);
                for (got, (x, y)) in [
                    (
                        arriving,
                        (3.0 * (k.0 - prev_kept.0), 3.0 * (k.1 - prev_kept.1)),
                    ),
                    (
                        leaving,
                        (3.0 * (next_kept.0 - k.0), 3.0 * (next_kept.1 - k.1)),
                    ),
                ] {
                    // each expected derivative is non-zero and forward along the traced
                    // direction, so neither a reversed nor a collapsed one is within the bound
                    let (len, chord) = (det::hypot(x, y), det::hypot(along.0, along.1));
                    assert!(
                        x * along.0 + y * along.1 > 0.0
                            && (x * along.1 - y * along.0).abs() <= 1e-8 * len * chord,
                        "{budget:?}: ({x}, {y}) against {along:?}"
                    );
                    let err = det::hypot(got.x - x, got.y - y);
                    assert!(err <= 1e-8 * len, "{budget:?}: {got:?} against ({x}, {y})");
                }
                if let Some(m) = &bound {
                    assert!(!m.refused());
                    let spent = m.spent();
                    assert!((2.65e-4..2.66e-4).contains(&spent), "{spent}");
                }
            }
            let short = plane(1e-4);
            let (r, curves, changed, left) = flush_about(prev, k, next, knots, Some(&short));
            assert_eq!(
                r.unwrap_err().intersect_failure(),
                Some(&IntersectFailure::MoveNotProved { budget: 1e-4 })
            );
            assert!(curves.is_empty() && !changed && short.refused());
            assert_eq!(left, knots);
        }
    }

    /// #35013's band inside a trim across the plane `(u, v, 0)` over `[0, 1]^2` (a bilinear
    /// net), with UV tolerances 1e-6: a synthetic drop, not a traced one. Its UV curve comes
    /// down at slope 1/15 from (0.000955, 0.0333) to Q0 = (0.499955, 1.2e-6), turns in one span
    /// to P0 = (0.499991, 6e-7) (v quadratic, a radius of 3.6e-4 at least), runs at slope 1/30
    /// through K = (0.5, 9e-7) in two spans of 9e-6 to (0.500009, 1.2e-6), and on to
    /// (0.999, 0.0166): unit speed in u but in the last span, knots over [0, 1]. P0 and K are
    /// within the tolerance of v = 0. The trace's tangent fix-up keeps every span (the two in
    /// the band are monotone crossings), and the polygon the drop adds passes Test #13 as it is
    /// (its mapped box's diagonal is 0.9986, a tolerance of 9.99e-5). The cusp estimate at P0
    /// and at K is 1.35e-4, over the scale of 1e-4, so both were flattened: the span between
    /// them became a step of 3e-7 over 9e-6, of radius 4.5e-5 at its ends, failing Test #13.
    /// Each flattening would leave 6.75e-5 at its knot: both fix-ups keep the crossing, store
    /// the polygon as traced, report no change and spend nothing.
    #[test]
    fn a_flush_keeps_a_crossing_whose_flattening_fails_test_13() {
        use crate::geom::assert_array::{AssertArray, ObjectKey};
        use crate::nurbs::b_spline_surface::p1::BSplineSurface;
        use crate::nurbs::math::CPoint;
        // `polygon` over `knots` flushed with `policy`: the stored curve and `fix_bc_change`
        fn flush(
            polygon: &[Point3],
            knots: &[f64],
            policy: BoundaryPolicy<'_>,
        ) -> (BSplineCurve, bool) {
            let domain = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
            let (mut polygon, mut knots) = (polygon.to_vec(), knots.to_vec());
            let (mut curves, mut changed) = (Vec::new(), false);
            flush_curve_with_policy(
                &domain,
                &mut polygon,
                &mut knots,
                1e-6,
                1e-6,
                &mut curves,
                &mut changed,
                policy,
            )
            .unwrap();
            assert!(knots.is_empty() && curves.len() == 1);
            (curves.pop().unwrap(), changed)
        }
        let kernel = Kernel::default();
        let w = |u: f64, v: f64| CPoint::new(u, v, 0.0, 1.0);
        let net = vec![
            vec![w(0.0, 0.0), w(0.0, 1.0)],
            vec![w(1.0, 0.0), w(1.0, 1.0)],
        ];
        let kn = [0.0, 0.0, 1.0, 1.0];
        let net = BSplineSurface::from_data(1, 1, 1, 1, 3, 3, &net, &kn, &kn).unwrap();
        let surface = Surface::from(net);
        let domain = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let on = Some(&surface);
        // the real grade of a UV trim on its face's surface
        let fails_13 = |c: &BSplineCurve| {
            let mut list = AssertArray::new();
            c.assert_valid_on(&kernel, Some(&mut list), true, ObjectKey(1), on)
                .unwrap();
            list.reports().iter().any(|r| r.test_index == 13)
        };

        // the knots and, at each, the UV point and tangent (d/dt) the drop gives
        let t = [0.0, 0.499, 0.499_036, 0.499_045, 0.499_054, 1.0];
        let (down, up) = (Vec2::new(1.0, -1.0 / 15.0), Vec2::new(1.0, 1.0 / 30.0));
        let knot = Point2::new(0.5, 9e-7);
        let p0 = knot - up * (t[3] - t[2]);
        // u linear over the turn and v quadratic: from Q0 to P0 v falls by the mean of the
        // two slopes, 1/60, per unit of u
        let q0 = Point2::new(p0.x - (t[2] - t[1]), p0.y + (t[2] - t[1]) / 60.0);
        let p6 = knot + up * (t[4] - t[3]);
        let ends = [
            (q0 - down * (t[1] - t[0]), down),
            (q0, down),
            (p0, up),
            (knot, up),
            (p6, up),
            (p6 + up * (0.999 - p6.x), up),
        ];
        let pts: Vec<DropPt> = t
            .iter()
            .zip(ends)
            .map(|(&ti, (p, d))| pt(ti, p, d))
            .collect();
        // the trace's tangent fix-up keeps every span as it is
        for s in pts.windows(2) {
            let (mut start, mut end) = (s[0], s[1]);
            assert!(!start.fix_boundary_tangents(&domain, &mut end, 1e-6, 1e-6, 2e-6));
        }
        // the polygon the drop adds span by span (each the Hermite one of its ends)
        let (mut polygon, mut knots, mut curves, mut changed) = (vec![], vec![], vec![], false);
        for s in pts.windows(2) {
            add_to_curve_with_policy(
                &kernel,
                &surface,
                &domain,
                &s[0],
                &s[1],
                &mut polygon,
                &mut knots,
                2e-6,
                1e-6,
                1e-6,
                &mut curves,
                &mut changed,
                BoundaryPolicy::Preserve,
            )
            .unwrap();
        }
        assert!(curves.is_empty() && !changed && knots == t);

        // as traced (stored unchanged, as the drop stores it on a procedural surface) it passes
        let (traced, _) = flush(&polygon, &t, BoundaryPolicy::Preserve);
        assert!(!fails_13(&traced));
        // flattened at P0 and at K, as the estimate let both fix-ups do, it fails Test #13
        let mut flat = polygon.clone();
        for i in [6, 9] {
            flat[i - 1].y = polygon[i].y;
            flat[i + 1].y = polygon[i].y;
        }
        let (flattened, _) = flush(&flat, &t, BoundaryPolicy::Preserve);
        assert!(fails_13(&flattened));
        // both fix-ups keep the crossing as traced, report no change and spend nothing
        let bound = MoveBound::of(&kernel, &surface, 1e-6).unwrap();
        for policy in [
            BoundaryPolicy::Unbounded,
            BoundaryPolicy::Bounded(&kernel, &bound),
        ] {
            let (stored, changed) = flush(&polygon, &t, policy);
            assert!(!fails_13(&stored), "Test #13 fails as stored");
            assert!(!changed);
            assert_eq!(stored.control_polygon().unwrap().0, polygon);
        }
        assert_eq!(bound.spent(), 0.0);
        assert!(!bound.refused());
    }

    #[test]
    fn next_point_early_returns() {
        let k = Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let c = Curve::from(crate::curve::line::Line::from_points(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            3,
        ));
        let mut off = DropOffset::new(1.0, SS_NONE);
        let mut end = DropPt::new(0.0, None);
        let outside = pt(0.0, Point2::new(2.0, 0.5), Vec2::new(1.0, 0.0));
        let r = outside
            .get_next_point(
                &k,
                &s,
                &mut off,
                SS_NONE,
                None,
                &d,
                SurfParamType::Neither,
                &c,
                1e-6,
                0.5,
                &mut end,
            )
            .unwrap();
        assert_eq!(r, PointOutcome::BadSurfacePoint);
        assert_eq!(end.t, 0.5);
        assert_eq!(end.degen_curve, Some(false));
        let mut leaving = pt(0.0, Point2::new(0.0, 0.5), Vec2::new(1.0, 0.0));
        leaving.on_boundary = Some(true);
        leaving.leaving_domain = Some(true);
        let r = leaving
            .get_next_point(
                &k,
                &s,
                &mut off,
                SS_NONE,
                None,
                &d,
                SurfParamType::Neither,
                &c,
                1e-6,
                0.5,
                &mut end,
            )
            .unwrap();
        assert_eq!(r, PointOutcome::OutsideOfDomain);
    }

    #[test]
    fn set_properties_degenerate_curve() {
        let k = Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let mut p = DropPt::new(0.0, Some(true));
        p.uv_pd = [Point2::new(0.5, 0.5), Vec2::new(0.0, 0.0)];
        p.crv_pd = [
            Vec3::new(0.5, 0.5, 2.0),
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
        ];
        let mut off = DropOffset::new(1.0, SS_NONE);
        let r = p
            .set_properties(&k, &s, &mut off, SS_NONE, 1e-6, &d, true)
            .unwrap();
        assert_eq!(r, PointOutcome::from_status(p.drop_deriv_rtn));
        assert_eq!(off.offset_distance, 2.0);
        assert_eq!(p.good_drop, Some(true));
        assert_eq!(p.on_boundary, Some(false));
        assert_eq!(p.drop_to_surf, 2.0);
    }

    #[test]
    fn set_properties_tangent_along_normal_is_sm_err() {
        let k = Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let mut p = DropPt::new(0.0, Some(false));
        p.uv_pd = [Point2::new(0.5, 0.5), Vec2::new(0.0, 0.0)];
        p.crv_pd = [
            Vec3::new(0.5, 0.5, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(0.0, 0.0, 0.0),
        ];
        let mut off = DropOffset::new(1.0, SS_NONE);
        assert!(p
            .set_properties(&k, &s, &mut off, SS_NONE, 1e-6, &d, true)
            .is_err());
        assert_eq!(p.good_drop, Some(false));
    }

    /// A zero tangent with the curve's degeneracy unknown has no angle to the normal: the
    /// stop is a degenerate tangent (`SM_ERR`) that keeps the angle's error as its cause.
    #[test]
    fn set_properties_zero_tangent_keeps_the_angle_error() {
        let k = Kernel::default();
        let s = plane();
        let d = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let mut p = DropPt::new(0.0, None);
        p.uv_pd = [Point2::new(0.5, 0.5), Vec2::new(0.0, 0.0)];
        p.crv_pd = [
            Vec3::new(0.5, 0.5, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
        ];
        let mut off = DropOffset::new(1.0, SS_NONE);
        let e = p
            .set_properties(&k, &s, &mut off, SS_NONE, 1e-6, &d, true)
            .unwrap_err();
        assert_eq!(
            e.intersect_failure(),
            Some(&IntersectFailure::DegenerateTangent)
        );
        assert_eq!(crate::error::upstream_status(&e), Some(SM_ERR));
        assert!(
            matches!(
                e.cause(),
                Some(SolidError::InvalidInput {
                    operation: "geom::vector3d::Vec3::angle_between",
                    ..
                })
            ),
            "{:?}",
            e.cause()
        );
        assert_eq!(p.good_drop, Some(false));
    }

    /// A sphere of radius 10 about the origin, `degrees` of longitude round its axis
    /// (u), pole to pole (v); with `swap` its parameters swapped (the poles on u ends).
    fn sphere(k: &Kernel, degrees: f64, swap: bool) -> Surface {
        use crate::surface::sphere::{Sphere, SphereOptions};
        let mut sp = Sphere::new(
            k,
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::X,
            Vec3::Y,
            Extent2d::from_bounds(0.0, -90.0, degrees, 90.0),
            10.0,
            SphereOptions::default(),
        )
        .unwrap();
        sp.make_nurb(k).unwrap();
        let mut s = Surface::from(sp);
        if swap {
            s.swap_uv(k).unwrap();
        }
        s
    }

    /// WR-647: at a pole on the seam, the tangent match `found` on a seam end outside
    /// the drop domain takes the other end when that one is inside; in a domain with
    /// both ends, it takes the end the point it continues is on. The same at either end
    /// and with the poles on u ends (free parameter v).
    #[test]
    fn a_pole_point_on_the_seam_keeps_its_side() {
        let k = Kernel::default();
        let tol = 1e-6;
        let eps = 1e-9;
        for swap in [false, true] {
            let s = sphere(&k, 360.0, swap);
            let d = s.natural_uv_domain_with_nurb(&k).unwrap();
            let dir = if swap {
                SurfParamType::V
            } else {
                SurfParamType::U
            };
            let (lo, hi, other) = if swap {
                (d.v_min(), d.v_max(), d.u_max())
            } else {
                (d.u_min(), d.u_max(), d.v_max())
            };
            let mid = 0.5 * (lo + hi);
            // (the free parameter `f` and the other one `o` as a UV point; a drop domain
            // `a..b` in the free parameter)
            let at = |f: f64, o: f64| {
                if swap {
                    Point2::new(o, f)
                } else {
                    Point2::new(f, o)
                }
            };
            let dom = |a: f64, b: f64| {
                let (p, q) = (
                    at(a, if swap { d.u_min() } else { d.v_min() }),
                    at(b, other),
                );
                Extent2d::from_bounds(p.x, p.y, q.x, q.y)
            };
            for (domain, from, to, want) in [
                // only one end in the drop domain, whatever the reference
                (dom(mid, hi), hi, lo + eps, hi),
                (dom(mid, hi), mid, lo + eps, hi),
                (dom(lo, mid), lo, hi - eps, lo),
                (dom(lo, mid), mid, hi - eps, lo),
                // both ends: the reference's end
                (dom(lo, hi), hi, lo + eps, hi),
                (dom(lo, hi), lo, hi - eps, lo),
            ] {
                let got = keep_seam_side(&k, &s, &domain, at(from, other), at(to, other), dir, tol)
                    .unwrap();
                assert_eq!(got, at(want, other), "swap {swap}: from {from}, found {to}");
            }
        }
    }

    /// WR-647: `found` stays as `FindDegenParamForDirection` gave it unless it is on the
    /// seam of a closed free parameter and the other end is the drop domain's side:
    /// in a domain with both ends, a reference off the seam (a span start far from it)
    /// or on its own end; an answer off the seam; an answer whose end is the only one in
    /// the domain; and a sphere open round its axis.
    #[test]
    fn a_pole_point_off_the_seam_or_on_an_open_surface_is_unchanged() {
        let k = Kernel::default();
        let tol = 1e-6;
        let eps = 1e-9;
        let s = sphere(&k, 360.0, false);
        let d = s.natural_uv_domain_with_nurb(&k).unwrap();
        let (lo, hi, v) = (d.u_min(), d.u_max(), d.v_max());
        let mid = 0.5 * (lo + hi);
        let q = 0.25 * (hi - lo);
        let dom = |a: f64, b: f64| Extent2d::from_bounds(a, d.v_min(), b, v);
        for (domain, from, to) in [
            (dom(lo, hi), hi - q, lo + eps),
            (dom(lo, hi), lo + q, hi - eps),
            (dom(lo, hi), lo, lo + eps),
            (dom(lo, hi), hi, hi - eps),
            (dom(lo, hi), hi, lo + 10.0 * tol),
            (dom(mid, hi), hi, hi - q),
            (dom(mid, hi), hi, hi - eps),
            (dom(lo, mid), hi, lo + eps),
        ] {
            let found = Point2::new(to, v);
            let got = keep_seam_side(
                &k,
                &s,
                &domain,
                Point2::new(from, v),
                found,
                SurfParamType::U,
                tol,
            )
            .unwrap();
            assert_eq!(got, found, "from {from}, found {to}");
        }
        let open = sphere(&k, 180.0, false);
        let d = open.natural_uv_domain_with_nurb(&k).unwrap();
        let found = Point2::new(d.u_min() + eps, d.v_max());
        let got = keep_seam_side(
            &k,
            &open,
            &d,
            Point2::new(d.u_max(), d.v_max()),
            found,
            SurfParamType::U,
            tol,
        )
        .unwrap();
        assert_eq!(got, found, "open sphere");
    }
}
