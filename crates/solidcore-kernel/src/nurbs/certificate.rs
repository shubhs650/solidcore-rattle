// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::certificate` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::nurbs::certificate::*;
pub use ::solidcore_geometry7::nurbs::certificate::*;
pub use ::solidcore_geometry10::nurbs::certificate::*;

use std::collections::btree_map::Entry;
use std::collections::BTreeMap;

use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::offset::construction::bernstein::{Bernstein2, Binomials, MAX_DEGREE};
use crate::query::distance_bound::{BezierPatches, Piece};
use crate::surface::surface::Surface;

#[cfg(test)]
pub mod turn_tests {
    #![allow(clippy::unwrap_used)] // test helpers

    use super::*;

    fn curve(points: &[[f64; 4]], degree: usize, knots: &[f64]) -> NurbCurve {
        let pw = points
            .iter()
            .map(|&[x, y, z, w]| CPoint::new(x * w, y * w, z * w, w))
            .collect();
        NurbCurve::new(pw, degree, knots.to_vec()).unwrap()
    }

    /// A quarter circle about the z axis (rational, exact) turns one way: counter-clockwise
    /// seen from +z, clockwise seen from -z, and the other way when it runs backwards.
    #[test]
    fn a_quarter_circle_turns_one_way_round_its_axis() {
        let h = core::f64::consts::FRAC_1_SQRT_2;
        let pts = [
            [1.0, 0.0, 3.0, 1.0],
            [1.0, 1.0, 3.0, h],
            [0.0, 1.0, 3.0, 1.0],
        ];
        let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let c = curve(&pts, 2, &knots);
        let (o, z) = (Point3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        assert_eq!(turn_about_axis(&c, o, z, [0.0, 1.0]).unwrap(), Some(1.0));
        assert_eq!(
            turn_about_axis(&c, o, z * -2.0, [0.0, 1.0]).unwrap(),
            Some(-1.0)
        );
        assert_eq!(turn_about_axis(&c, o, z, [0.25, 0.5]).unwrap(), Some(1.0));
        let mut back = pts;
        back.reverse();
        let b = curve(&back, 2, &knots);
        assert_eq!(turn_about_axis(&b, o, z, [0.0, 1.0]).unwrap(), Some(-1.0));
    }

    /// A curve that swings round the axis and comes back (as a radial hole's rim does about
    /// the wall's axis) is not proved, nor is a line through the axis, which stands still
    /// about it; the part before the turn is.
    #[test]
    fn a_curve_that_turns_back_or_stands_still_is_not_proved() {
        let (o, z) = (Point3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        // from angle 0 up past 60 degrees and back to about 27
        let back = curve(
            &[
                [1.0, 0.0, 0.0, 1.0],
                [0.0, 3.0, 0.0, 1.0],
                [1.0, 0.5, 0.0, 1.0],
            ],
            2,
            &knots,
        );
        assert_eq!(turn_about_axis(&back, o, z, [0.0, 1.0]).unwrap(), None);
        assert_eq!(turn_about_axis(&back, o, z, [0.0, 0.2]).unwrap(), Some(1.0));
        let radial = curve(
            &[[1.0, 0.0, 0.0, 1.0], [2.0, 0.0, 1.0, 1.0]],
            1,
            &[0.0, 0.0, 1.0, 1.0],
        );
        assert_eq!(turn_about_axis(&radial, o, z, [0.0, 1.0]).unwrap(), None);
        assert!(turn_about_axis(&radial, o, z, [1.0, 0.0]).is_err());
    }
}

#[cfg(test)]
pub mod circle_tests {
    #![allow(clippy::unwrap_used)] // test helpers

    use super::*;
    use crate::math::det;

    /// The quarter circle r 2 about (5, 0, 1) in the plane z = 1, one rational quadratic
    /// arc, its middle control point moved out by `bulge` of its distance from the centre.
    fn quarter(bulge: f64) -> NurbCurve {
        let h = core::f64::consts::FRAC_1_SQRT_2;
        let m = 2.0 * (1.0 + bulge);
        let pts = [
            [7.0, 0.0, 1.0, 1.0],
            [5.0 + m, m, 1.0, h],
            [5.0, 2.0, 1.0, 1.0],
        ];
        let pw = pts
            .iter()
            .map(|&[x, y, z, w]| CPoint::new(x * w, y * w, z * w, w))
            .collect();
        NurbCurve::new(pw, 2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]).unwrap()
    }

    const C: Point3 = Point3::new(5.0, 0.0, 1.0);
    const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);

    fn kernel() -> Kernel {
        Kernel::default()
    }

    /// An exact arc is proved on its circle at once; at a tolerance of zero (its rounding
    /// is never below it, and no point is off by more) it is neither proved nor refuted.
    #[test]
    fn an_exact_arc_is_proved_on_its_circle() {
        let c = quarter(0.0);
        assert_eq!(
            on_circle(&kernel(), &c, C, Z, 2.0, 1e-9).unwrap(),
            OnCircle::Within
        );
        assert_eq!(
            on_circle(&kernel(), &c, C, Z * 3.0, 2.0, 1e-12).unwrap(),
            OnCircle::Within
        );
        assert_eq!(
            on_circle(&kernel(), &c, C, Z, 2.0, 0.0).unwrap(),
            OnCircle::Unproved
        );
    }

    /// A bulge of 1e-4 of the radius is found past a tolerance of 1e-7 with its point as a
    /// witness, and proved within a tolerance above the bulge's height; another radius,
    /// centre or plane is refuted.
    #[test]
    fn a_bulge_or_another_circle_is_refuted() {
        let c = quarter(1e-4);
        let OnCircle::Outside(t) = on_circle(&kernel(), &c, C, Z, 2.0, 1e-7).unwrap() else {
            panic!("the bulge is a witness");
        };
        assert!((0.0..=1.0).contains(&t), "{t}");
        assert_eq!(
            on_circle(&kernel(), &c, C, Z, 2.0, 1e-3).unwrap(),
            OnCircle::Within
        );
        let exact = quarter(0.0);
        for (center, normal, radius) in [
            (C, Z, 2.001),
            (Point3::new(5.0, 0.0, 1.01), Z, 2.0),
            (C, Vec3::new(0.0, 0.1, 1.0), 2.0),
        ] {
            assert!(
                matches!(
                    on_circle(&kernel(), &exact, center, normal, radius, 1e-7).unwrap(),
                    OnCircle::Outside(_)
                ),
                "{center:?} {normal:?} {radius}"
            );
        }
    }

    /// An exact arc far from the origin is still proved at a tolerance of 1e-9: the
    /// translation about the centre rounds as a length (`far` times a weight), not as an
    /// area (`far` times a coordinate: a radial bound of about 2e-8 here, which left the
    /// arc unproved).
    #[test]
    fn an_exact_arc_far_from_the_origin_is_proved() {
        let far = Vec3::new(1e4, 1e4, 0.0);
        let c = quarter(0.0);
        let moved = c
            .cpts()
            .iter()
            .map(|p| CPoint::new(p.x + far.x * p.w, p.y + far.y * p.w, p.z + far.z * p.w, p.w))
            .collect();
        let moved = NurbCurve::new(moved, 2, c.knots().to_vec()).unwrap();
        assert_eq!(
            on_circle(&kernel(), &moved, C + far, Z, 2.0, 1e-9).unwrap(),
            OnCircle::Within
        );
    }

    /// solidcraft#32354: a large-radius arc (`r = 12000`) far from the origin
    /// `(100000, -200000, 50000)`, both as a single rational Bézier span and with an
    /// interior knot requiring Bézier extraction, is proved on its circle at `tol = 1e-6`,
    /// while a real radial bulge (`1e-4`) is still refuted as `OnCircle::Outside`.
    #[test]
    fn issue_32354_large_arc_far_from_origin_is_proved_and_bulge_refuted() {
        let far = Point3::new(100_000.0, -200_000.0, 50_000.0);
        let r = 12_000.0_f64;
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let make_arc = |bulge: f64| -> NurbCurve {
            let pts = vec![
                CPoint::new(far.x + r, far.y, far.z, 1.0),
                CPoint::new(
                    (far.x + r + bulge) * w,
                    (far.y + r + bulge) * w,
                    far.z * w,
                    w,
                ),
                CPoint::new(far.x, far.y + r, far.z, 1.0),
            ];
            NurbCurve::new(pts, 2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]).unwrap()
        };

        // Single-span large arc far from origin: proved within 1e-6.
        let single = make_arc(0.0);
        assert_eq!(
            on_circle(&kernel(), &single, far, Z, r, 1e-6).unwrap(),
            OnCircle::Within
        );

        // Multi-span (interior knot of multiplicity 1 < degree 2) large arc far from origin:
        // knot insertion on the translated curve keeps the bound tight instead of O(gamma*far^2).
        let refined = single.insert_knot(0.5, 1).unwrap();
        assert_eq!(
            on_circle(&kernel(), &refined, far, Z, r, 1e-6).unwrap(),
            OnCircle::Within
        );

        // Negative controls: real radial bulges (both single-span and refined) are refuted.
        let bulged = make_arc(1e-3);
        assert!(matches!(
            on_circle(&kernel(), &bulged, far, Z, r, 1e-5).unwrap(),
            OnCircle::Outside(_)
        ));
        let bulged_refined = bulged.insert_knot(0.5, 1).unwrap();
        assert!(matches!(
            on_circle(&kernel(), &bulged_refined, far, Z, r, 1e-5).unwrap(),
            OnCircle::Outside(_)
        ));
    }

    /// Non-finite or degenerate circles and tolerances are refused, not answered.
    #[test]
    fn a_circle_that_is_not_finite_is_refused() {
        let c = quarter(0.0);
        assert!(on_circle(&kernel(), &c, C, Z, f64::NAN, 1e-7).is_err());
        assert!(on_circle(&kernel(), &c, C, Z, 0.0, 1e-7).is_err());
        assert!(on_circle(&kernel(), &c, C, Vec3::new(0.0, 0.0, 0.0), 2.0, 1e-7).is_err());
        assert!(on_circle(&kernel(), &c, C, Z, 2.0, f64::NAN).is_err());
        assert!(on_circle(&kernel(), &c, C, Z, 2.0, -1.0).is_err());
    }

    /// solidcraft#17907's review: a finite normal whose length overflows, `(0, 0, 1e200)`,
    /// is refused. Divided by its infinite length every plane bound was zero, and an arc a
    /// unit off the plane through `(5, 0, 0)` (at the radius `sqrt 5` from it) was `Within`.
    #[test]
    fn a_normal_whose_length_overflows_is_refused() {
        let c = quarter(0.0);
        let r = on_circle(
            &kernel(),
            &c,
            Point3::new(5.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1e200),
            5.0_f64.sqrt(),
            1e-7,
        );
        assert!(matches!(r, Err(SolidError::Unsupported { .. })), "{r:?}");
        // the same normal at a length that does not overflow finds the unit gap
        assert!(matches!(
            on_circle(
                &kernel(),
                &c,
                Point3::new(5.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 1e100),
                5.0_f64.sqrt(),
                1e-7
            )
            .unwrap(),
            OnCircle::Outside(_)
        ));
    }

    /// solidcraft#17907's review: a NaN control point or weight is refused before any bound
    /// is taken (`f64::max` passes a NaN over, so the bounds alone missed it).
    #[test]
    fn a_curve_that_is_not_finite_is_refused() {
        let good = quarter(0.0);
        for (i, field) in [(1, 0), (1, 3), (2, 2)] {
            let mut pw = good.cpts().to_vec();
            let p = pw.get_mut(i).unwrap();
            match field {
                0 => p.x = f64::NAN,
                2 => p.z = f64::NAN,
                _ => p.w = f64::NAN,
            }
            let c = NurbCurve::new(pw, 2, good.knots().to_vec()).unwrap();
            let r = on_circle(&kernel(), &c, C, Z, 2.0, 1e-7);
            assert!(
                matches!(r, Err(SolidError::Unsupported { .. })),
                "{i} {field}: {r:?}"
            );
            let r = meridian_collapse(&kernel(), &c, P, X, C, 4.0, 1e-7);
            assert!(
                matches!(r, Err(SolidError::Unsupported { .. })),
                "{i} {field}: {r:?}"
            );
        }
    }

    /// solidcraft#17907's review: both certificates poll the kernel's cancel token.
    #[test]
    fn the_circle_certificates_poll_the_cancel_token() {
        let mut k = kernel();
        let token = crate::kernel::CancelToken::new();
        token.cancel();
        k.set_cancel_token(token);
        let c = quarter(0.0);
        assert!(matches!(
            on_circle(&k, &c, C, Z, 2.0, 1e-7),
            Err(SolidError::Cancelled { .. })
        ));
        assert!(matches!(
            meridian_collapse(&k, &c, P, X, C, 4.0, 1e-7),
            Err(SolidError::Cancelled { .. })
        ));
    }

    /// A point of the axis in the arc's plane `z = 1`, and the axis along X in it: the arc
    /// turned about it is a torus' quarter, the arc in a plane through the axis.
    const P: Point3 = Point3::new(0.0, 0.0, 1.0);
    const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);

    /// An exact arc r 2 in a plane through the axis: its offset collapses past its radius,
    /// not short of it nor away from its centre, and at the radius less the tolerance (its
    /// radius of curvature exactly the offset plus the tolerance) it is not proved either
    /// way. Just past that edge, at the radius, it collapses.
    #[test]
    fn an_exact_arc_through_the_axis_collapses_past_its_radius() {
        let k = kernel();
        let c = quarter(0.0);
        let at = |along: f64| meridian_collapse(&k, &c, P, X, C, along, 1e-7).unwrap();
        assert_eq!(at(4.0), Collapse::Everywhere);
        assert_eq!(at(2.0), Collapse::Everywhere);
        assert_eq!(at(2.0 - 1e-6), Collapse::Nowhere);
        assert_eq!(at(1.0), Collapse::Nowhere);
        assert_eq!(at(-4.0), Collapse::Nowhere);
        assert_eq!(at(2.0 - 1e-7), Collapse::Unproved);
    }

    /// `c` (one rational span) at `t`.
    fn point(c: &NurbCurve, t: f64) -> Point3 {
        let b = [(1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t), t * t];
        let mut h = [0.0_f64; 4];
        for (p, bi) in c.cpts().iter().zip(b) {
            h[0] += bi * p.x;
            h[1] += bi * p.y;
            h[2] += bi * p.z;
            h[3] += bi * p.w;
        }
        Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])
    }

    /// The smallest and largest radius of curvature of `c`'s profile about the axis
    /// through `p` along `axis`, by central differences at 400 inner steps (a measurement
    /// for the tests' margins, independent of the certificate).
    fn profile_radius_range(c: &NurbCurve, p: Point3, axis: Vec3) -> (f64, f64) {
        let a = axis / axis.length();
        let profile = |t: f64| {
            let y = point(c, t) - p;
            let z = a.dot(y);
            ((y - a * z).length(), z)
        };
        let n = 400;
        let h = 1e-4;
        let (mut lo, mut hi) = (f64::INFINITY, 0.0_f64);
        for i in 1..n {
            let t = f64::from(i) / f64::from(n);
            let (u, m, w) = (profile(t - h), profile(t), profile(t + h));
            let (r1, z1) = ((w.0 - u.0) / (2.0 * h), (w.1 - u.1) / (2.0 * h));
            let (r2, z2) = (
                (w.0 - 2.0 * m.0 + u.0) / (h * h),
                (w.1 - 2.0 * m.1 + u.1) / (h * h),
            );
            let rho = det::powf(r1 * r1 + z1 * z1, 1.5) / (r1 * z2 - z1 * r2).abs();
            lo = lo.min(rho);
            hi = hi.max(rho);
        }
        (lo, hi)
    }

    /// solidcraft#18018's review (B3): an arc out of every plane through the axis is
    /// decided on its profile, whose radius of curvature is not the arc's. About the axis
    /// along `(1, 1, 1)` through `P` and along `(1, 0, 2^-10)` through the origin (no point
    /// of the arc on the axis), the offset below the profile's smallest radius (MEASURED)
    /// is `Nowhere` and past its largest `Everywhere`, and one inside the range is not
    /// proved. A straight profile (the plane square to the axis Z) is not proved, nor is
    /// one whose generatrix starts with its tangent square to both the axis and the radial
    /// direction (the arc's start, about the axes nearly along X: through `(0, 0, 1.001)`
    /// along X, through `P` along `(1, 0, 1e-6)`, through the origin along
    /// `(1, 0, 2^-10)`): the profile's parametrisation stops there, so the curvature's
    /// numerator and denominator both come to zero at the end and no strict sign is shown.
    /// Never answered the wrong way.
    #[test]
    fn an_arc_out_of_the_axis_plane_is_decided_on_its_profile() {
        let k = kernel();
        let c = quarter(0.0);
        for (p, axis) in [
            (P, Vec3::new(1.0, 1.0, 1.0)),
            (Point3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0)),
        ] {
            let (lo, hi) = profile_radius_range(&c, p, axis);
            assert!(lo > 0.1 && hi < 100.0 && hi > lo, "{axis:?}: {lo} {hi}");
            let at = |along: f64| meridian_collapse(&k, &c, p, axis, C, along, 1e-7).unwrap();
            assert_eq!(at(0.5 * lo), Collapse::Nowhere, "{axis:?}: {lo} {hi}");
            assert_eq!(at(-2.0 * hi), Collapse::Nowhere, "{axis:?}: {lo} {hi}");
            assert_eq!(at(2.0 * hi), Collapse::Everywhere, "{axis:?}: {lo} {hi}");
            if hi > 1.01 * lo {
                assert_eq!(
                    at(0.5 * (lo + hi)),
                    Collapse::Unproved,
                    "{axis:?}: {lo} {hi}"
                );
            }
        }
        for along in [1.0, 4.0] {
            assert_eq!(
                meridian_collapse(&k, &c, P, Z, C, along, 1e-7).unwrap(),
                Collapse::Unproved
            );
        }
        for (p, axis) in [
            (Point3::new(0.0, 0.0, 1.001), X),
            (P, Vec3::new(1.0, 0.0, 1e-6)),
            (
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 1.0 / 1024.0),
            ),
        ] {
            assert_ne!(
                meridian_collapse(&k, &c, p, axis, C, 4.0, 1e-7).unwrap(),
                Collapse::Nowhere,
                "{axis:?}"
            );
            assert_ne!(
                meridian_collapse(&k, &c, p, axis, C, 1.0, 1e-7).unwrap(),
                Collapse::Everywhere,
                "{axis:?}"
            );
        }
    }

    /// solidcraft#18018's review (B2): the bounds are taken about a point of the axis near
    /// the arc, not about the axis's given point. Far along the axis (`1e12`, `1e14`,
    /// `1e16`, held exactly) the answers are those of the near point: the planarity bound no
    /// longer grows with the square of the distance, so a tilted axis is never taken for a
    /// plane through it, and a meridian axis is still proved.
    #[test]
    fn a_far_axis_point_gives_the_near_answers() {
        let k = kernel();
        let c = quarter(0.0);
        let alongs = [4.0, 3.0, 2.1, 2.0, 2.0 - 1e-6, 1.9, 1.0, 0.5, -4.0];
        let answers_at = |p: Point3, axis: Vec3, alongs: &[f64]| -> Vec<Collapse> {
            alongs
                .iter()
                .map(|&along| meridian_collapse(&k, &c, p, axis, C, along, 1e-7).unwrap())
                .collect()
        };
        let answers = |p: Point3, axis: Vec3| answers_at(p, axis, &alongs);
        // the meridian axis X through (L, 0, 1)
        let near = answers(P, X);
        assert_eq!(
            near,
            [
                Collapse::Everywhere,
                Collapse::Everywhere,
                Collapse::Everywhere,
                Collapse::Everywhere,
                Collapse::Nowhere,
                Collapse::Nowhere,
                Collapse::Nowhere,
                Collapse::Nowhere,
                Collapse::Nowhere
            ]
        );
        for l in [1e12, 1e14, 1e16] {
            assert_eq!(answers(Point3::new(l, 0.0, 1.0), X), near, "{l}");
        }
        // tilted axes through the origin, and through `L` times their direction (exact)
        let origin = Point3::new(0.0, 0.0, 0.0);
        // (about the first the arc's start stops the profile's parametrisation, see
        // `an_arc_out_of_the_axis_plane_is_decided_on_its_profile`: not proved near or far;
        // before the foot, its planarity allowance proved it in a plane from `1e14` out)
        for (axis, decided) in [
            (Vec3::new(1.0, 0.0, 1.0 / 1024.0), false),
            (Vec3::new(1.0, 1.0, 1.0), true),
        ] {
            let (lo, hi) = profile_radius_range(&c, origin, axis);
            // far from the profile's radii (MEASURED): decided, and the same far out
            let clear = [2.0 * hi, 0.5 * lo, -2.0 * hi];
            let near_clear = answers_at(origin, axis, &clear);
            let expected = if decided {
                [Collapse::Everywhere, Collapse::Nowhere, Collapse::Nowhere]
            } else {
                [Collapse::Unproved; 3]
            };
            assert_eq!(near_clear, expected, "{axis:?}: {lo} {hi}");
            let near = answers(origin, axis);
            for l in [1e12, 1e14, 1e16] {
                let far_point = Point3::new(l * axis.x, l * axis.y, l * axis.z);
                assert_eq!(
                    answers_at(far_point, axis, &clear),
                    near_clear,
                    "{axis:?} {l}"
                );
                let far = answers(far_point, axis);
                for ((along, n), f) in alongs.iter().zip(&near).zip(&far) {
                    assert!(
                        f == n || *f == Collapse::Unproved,
                        "{axis:?} {l} {along}: near {n:?}, far {f:?}"
                    );
                }
            }
        }
    }

    /// An arc bulged by 1e-4 of its radius: its radius of curvature varies by more than the
    /// offset's distance from the radius, so an offset at the radius is on both sides of it
    /// and not proved; far from the radius it is decided on both sides (a real collapse is
    /// still found, and a real non-collapse still built).
    #[test]
    fn a_bulged_arc_is_decided_only_away_from_its_radius() {
        let k = kernel();
        let c = quarter(1e-4);
        let at = |along: f64| meridian_collapse(&k, &c, P, X, C, along, 1e-7).unwrap();
        assert_eq!(at(2.0), Collapse::Unproved);
        assert_eq!(at(4.0), Collapse::Everywhere);
        assert_eq!(at(1.0), Collapse::Nowhere);
    }
}

#[cfg(test)]
pub mod seam_tests {

    use super::*;

    fn seg(uv0: (f64, f64), uv1: (f64, f64)) -> Segment {
        Segment {
            uv0: Point2::new(uv0.0, uv0.1),
            t0: 0.0,
            uv1: Point2::new(uv1.0, uv1.1),
            t1: 1.0,
            depth: 0,
        }
    }

    /// Each part as `((u0, v0), t0, (u1, v1), t1)`.
    fn parts(s: Segment, seams: &[Option<[f64; 2]>; 2]) -> Option<Vec<[f64; 6]>> {
        across_seam(s, seams).map(|ps| {
            ps.iter()
                .map(|p| [p.uv0.x, p.uv0.y, p.t0, p.uv1.x, p.uv1.y, p.t1])
                .collect()
        })
    }

    const V_CLOSED: [Option<[f64; 2]>; 2] = [None, Some([0.0, 1.0])];

    #[test]
    fn nodes_on_either_side_of_the_seam_go_the_short_way_across_it() {
        // v 0.125 to 0.875: an eighth to the seam at v = 0, an eighth on from v = 1, so the
        // seam is reached halfway, at u and t halfway too
        assert_eq!(
            parts(seg((0.25, 0.125), (0.75, 0.875)), &V_CLOSED),
            Some(vec![
                [0.25, 0.125, 0.0, 0.5, 0.0, 0.5],
                [0.5, 1.0, 0.5, 0.75, 0.875, 1.0]
            ])
        );
        // the other way round crosses from v = 1 to v = 0
        assert_eq!(
            parts(seg((0.25, 0.875), (0.75, 0.125)), &V_CLOSED),
            Some(vec![
                [0.25, 0.875, 0.0, 0.5, 1.0, 0.5],
                [0.5, 0.0, 0.5, 0.75, 0.125, 1.0]
            ])
        );
    }

    #[test]
    fn a_node_on_the_seam_starts_from_its_other_side() {
        // v = 0 is v = 1 across the seam: the whole piece runs from v = 1 to 0.875
        assert_eq!(
            parts(seg((0.25, 0.0), (0.75, 0.875)), &V_CLOSED),
            Some(vec![[0.25, 1.0, 0.0, 0.75, 0.875, 1.0]])
        );
    }

    #[test]
    fn nodes_within_half_the_domain_or_off_it_cross_nothing() {
        assert!(parts(seg((0.25, 0.125), (0.75, 0.625)), &V_CLOSED).is_none());
        // the same nodes on a surface that does not close in v, or closes in u only
        assert!(parts(seg((0.25, 0.125), (0.75, 0.875)), &[None, None]).is_none());
        assert!(parts(seg((0.25, 0.125), (0.75, 0.875)), &[Some([0.0, 1.0]), None]).is_none());
        // a node off the domain or not finite is left to the checks after
        for bad in [1.5, -0.5, f64::NAN, f64::INFINITY] {
            assert!(parts(seg((0.25, 0.125), (0.75, bad)), &V_CLOSED).is_none());
        }
    }
}

#[cfg(test)]
pub mod halving_tests {
    #![allow(clippy::unwrap_used)] // test helpers

use crate::methods::*;
    use super::*;
    use crate::nurbs::b_spline_curve::BSplineCurve;
    use crate::nurbs::b_spline_surface::BSplineSurface;

    /// The plane z = 0 as `(100 u, 10 v, 0)`, bilinear, in `spans` even spans along u.
    fn plane(spans: u32) -> Surface {
        lifted(spans, spans + 1, 0.0)
    }

    /// [`plane`] with its control points from column `from` on lifted to `z`: the same patches
    /// below `u = (from - 1) / spans`, others above it.
    fn lifted(spans: u32, from: u32, z: f64) -> Surface {
        let n = f64::from(spans);
        let mut u = vec![0.0];
        u.extend((0..=spans).map(|i| f64::from(i) / n));
        u.push(1.0);
        let net = (0..=spans)
            .map(|i| {
                let x = 100.0 * f64::from(i) / n;
                let z = if i >= from { z } else { 0.0 };
                vec![CPoint::new(x, 0.0, z, NOW), CPoint::new(x, 10.0, z, NOW)]
            })
            .collect();
        let nurb =
            crate::nurbs::srf_basic::Surface::new(net, 1, 1, u, vec![0.0, 0.0, 1.0, 1.0]).unwrap();
        Surface::from(BSplineSurface::from_nurb(nurb, false))
    }

    /// [`plane`] in `spans` even spans along u and `rows` along v.
    fn grid(spans: u32, rows: u32) -> Surface {
        let (n, m) = (f64::from(spans), f64::from(rows));
        let knots = |n: u32| {
            let mut k = vec![0.0];
            k.extend((0..=n).map(|i| f64::from(i) / f64::from(n)));
            k.push(1.0);
            k
        };
        let net = (0..=spans)
            .map(|i| {
                let x = 100.0 * f64::from(i) / n;
                (0..=rows)
                    .map(|j| CPoint::new(x, 10.0 * f64::from(j) / m, 0.0, NOW))
                    .collect()
            })
            .collect();
        let nurb =
            crate::nurbs::srf_basic::Surface::new(net, 1, 1, knots(spans), knots(rows)).unwrap();
        Surface::from(BSplineSurface::from_nurb(nurb, false))
    }

    /// The line y = 5 on the plane, from x = 0 to 100, with x = 50 t + 50 t^2: a rail whose
    /// parameter runs at a speed of its own, 50 at its start and 150 at its end.
    fn rail() -> NurbCurve {
        let pw = [[0.0, 5.0], [25.0, 5.0], [100.0, 5.0]]
            .iter()
            .map(|&[x, y]| CPoint::new(x, y, 0.0, NOW))
            .collect();
        NurbCurve::new(pw, 2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]).unwrap()
    }

    /// The bound of the span between the rail's ends on the plane in `spans` spans.
    fn bound_on(spans: u32) -> f64 {
        bound_over(&plane(spans))
    }

    /// The bound of the span between the rail's ends on `surf`.
    fn bound_over(surf: &Surface) -> f64 {
        let k = Kernel::default();
        let nurb = rail();
        let rail_curve = crate::curve::curve::Curve::from(BSplineCurve::from_gw_nurb(3, &nurb));
        let start = Point3::new(0.0, 5.0, 0.0);
        let spans = RailSpans::about(&nurb, start).unwrap();
        let a = Node {
            t: 0.0,
            uv: Point2::new(0.0, 0.5),
        };
        let b = Node {
            t: 1.0,
            uv: Point2::new(1.0, 0.5),
        };
        let patches = BezierPatches::of(&k, surf).unwrap();
        span_bound(&k, surf, &patches, &rail_curve, &spans, start, a, b, 0.01).unwrap()
    }

    /// The bound on `surf` of the rail's span from `t = 0.1` to `0.2`, x from 5.5 to 12, its
    /// nodes the rail's points there on [`plane`].
    fn short_span_on(surf: &Surface) -> f64 {
        short_span_reaching(surf).0
    }

    /// [`short_span_on`]'s bound by [`bound_reaching`] ([`span_bound`]'s own), with the count of
    /// patches it translated.
    fn short_span_reaching(surf: &Surface) -> (f64, usize) {
        let k = Kernel::default();
        let nurb = rail();
        let rail_curve = crate::curve::curve::Curve::from(BSplineCurve::from_gw_nurb(3, &nurb));
        let start = Point3::new(5.5, 5.0, 0.0);
        let spans = RailSpans::about(&nurb, start).unwrap();
        let a = Node {
            t: 0.1,
            uv: Point2::new(0.055, 0.5),
        };
        let b = Node {
            t: 0.2,
            uv: Point2::new(0.12, 0.5),
        };
        let patches = BezierPatches::of(&k, surf).unwrap();
        let rail_at = |t| rail_curve.evaluate_point(&k, t);
        bound_reaching(&k, surf, &patches, &rail_at, &spans, start, a, b, 0.01).unwrap()
    }

    /// A span's correspondence runs between its nodes, here x from 5.5 to 12 on the plane in 64
    /// spans of 1.5625: it meets only the patches from x = 4.6875 to 12.5. The bound is made
    /// from the patches it meets, so it is the same bits on a plane whose patches past x = 48.4
    /// are lifted 1000 off it (#25084: a railed loft's one wall holds every span's patches,
    /// and each span's bound took all of them).
    #[test]
    fn a_span_is_bounded_by_the_patches_it_meets_alone() {
        let flat = short_span_on(&plane(64));
        let far_lifted = short_span_on(&lifted(64, 32, 1000.0));
        assert!(flat.is_finite(), "not bounded: {flat}");
        assert_eq!(
            flat.to_bits(),
            far_lifted.to_bits(),
            "{flat} against {far_lifted}"
        );
    }

    /// A piece is cut once at each knot line it crosses: from u = 0.055 to 0.12 on the plane in
    /// 64 spans it crosses the lines at 4/64, 5/64, 6/64 and 7/64, so it is cut into 5 parts
    /// from its start to its end through those lines, each of some length. A line is the end of
    /// the patch before it and the start of the one after it (and of every patch across the
    /// surface's other direction): a part between two cuts at the same line is a point, already
    /// an end of the parts either side of it, and bounding it again only spends work (#25084: 95%
    /// of the pieces a railed loft's one wall bounded were such points).
    #[test]
    fn a_piece_is_cut_once_at_each_knot_line_it_crosses() {
        let k = Kernel::default();
        let patches = BezierPatches::of(&k, &plane(64)).unwrap();
        let rects = patches.rectangles().unwrap();
        let seg = Segment {
            uv0: Point2::new(0.055, 0.5),
            t0: 0.0,
            uv1: Point2::new(0.12, 0.5),
            t1: 1.0,
            depth: 0,
        };
        let parts = cut(seg, &knot_lines(&rects), &[], false).unwrap();
        let ends: Vec<f64> = parts.iter().map(|p| p.uv1.x).collect();
        assert_eq!(ends, [4.0 / 64.0, 5.0 / 64.0, 6.0 / 64.0, 7.0 / 64.0, 0.12]);
        assert_eq!(parts.first().unwrap().uv0.x, 0.055);
        for w in parts.windows(2) {
            assert_eq!(w[0].uv1.x, w[1].uv0.x, "the parts follow on");
        }
    }

    /// A rail knot a rounding inside a piece's end (#32511, from review): the piece is
    /// bounded on the one rail span at its middle, so it must not reach past the knot into the
    /// next span, however little. It was dropped as the end itself with `merge_close`, and the
    /// sliver beyond the knot bounded on the next span's polynomial, extrapolated. It is cut
    /// there with `merge_close` as without.
    #[test]
    fn a_rail_knot_within_rounding_of_a_pieces_end_still_cuts_it() {
        let k = Kernel::default();
        let patches = BezierPatches::of(&k, &plane(64)).unwrap();
        let lines = knot_lines(&patches.rectangles().unwrap());
        let seg = Segment {
            uv0: Point2::new(0.11, 0.5),
            t0: 0.0,
            uv1: Point2::new(0.12, 0.5),
            t1: 1.0,
            depth: 0,
        };
        for knot in [1e-12, 1.0 - 1e-12] {
            for merge_close in [false, true] {
                let parts = cut(seg, &lines, &[knot], merge_close).expect("cut at the knot");
                assert_eq!(parts.len(), 2, "{knot} {merge_close}");
                assert_eq!((parts[0].t0, parts[0].t1), (0.0, knot));
                assert_eq!((parts[1].t0, parts[1].t1), (knot, 1.0));
                assert_eq!(parts[0].uv1, parts[1].uv0);
            }
        }
    }

    /// A pcurve's cut (`merge_close`) at a rail knot whose point in the surface's parameters lies
    /// a rounding off a knot line is moved onto the line: otherwise a later piece from there
    /// would cross the line a rounding from its end, and the pcurve would have two knots a
    /// rounding apart. Without `merge_close` the point stays on the line between the ends.
    #[test]
    fn a_pcurve_cut_moves_onto_a_knot_line_within_rounding() {
        let k = Kernel::default();
        let patches = BezierPatches::of(&k, &plane(64)).unwrap();
        let lines = knot_lines(&patches.rectangles().unwrap());
        // just past the line u = 8 / 64 all along, crossing no line
        let seg = Segment {
            uv0: Point2::new(0.125 + 1e-11, 0.25),
            t0: 0.0,
            uv1: Point2::new(0.125 + 3e-11, 0.75),
            t1: 1.0,
            depth: 0,
        };
        let moved = cut(seg, &lines, &[0.5], true).expect("cut at the rail knot");
        assert_eq!(moved.len(), 2);
        assert_eq!(moved[0].uv1, Point2::new(0.125, 0.5));
        assert_eq!((moved[0].t1, moved[1].t0), (0.5, 0.5));
        assert_eq!(moved[0].uv1, moved[1].uv0);
        let kept = cut(seg, &lines, &[0.5], false).expect("cut at the rail knot");
        assert!(kept[0].uv1.x > 0.125, "{:?}", kept[0].uv1);
    }

    /// The rail from x = 0 to 100 crosses the 255 knot lines of a plane in 256 spans along u, and
    /// each line is an edge of the 129 patches across v on either side of it: cut once at each
    /// line, the span is 256 pieces, well inside [`MAX_SEGMENTS`], and bounded. Cut once for every
    /// patch edge at a line, 2 * 129 times, it was 65 791 parts, points between equal cuts but
    /// each spending the budget, past [`MAX_SEGMENTS`] and not proved: an infinite bound.
    #[test]
    fn a_span_across_many_patch_rows_is_bounded() {
        let bound = bound_over(&grid(256, 129));
        assert!(bound.is_finite(), "not bounded: {bound}");
    }

    /// The same span translates only the patches it meets, the 5 from x = 4.6875 to 12.5 of the
    /// plane's 64 (#25084: each span of a railed loft's one wall translated every patch of the
    /// wall about its point).
    #[test]
    fn a_span_translates_only_the_patches_it_meets() {
        let (bound, reached) = short_span_reaching(&plane(64));
        assert!(bound.is_finite(), "not bounded: {bound}");
        assert_eq!(reached, 5, "patches translated");
    }

    /// Between two nodes on the rail, its ends, the line in (u, v) runs at an even speed and
    /// the rail's parameter at its own, so the correspondence slides along the rail by
    /// `100 tau - (50 tau + 50 tau^2) = 50 tau (1 - tau)`, 12.5 at its middle. The piece is cut
    /// at each of the plane's 63 knot lines, and each cut's node, on the line and at the rail's
    /// parameter there, is off the rail by that slide: every piece has an end farther than the
    /// tolerance from the rail. A piece's bound holds the distance at its ends, so no
    /// halving brings such a piece within the tolerance: the bound is of the pieces as cut, at
    /// least the 12.5 of the middle node and finite, not the budget of pieces spent on
    /// halvings that cannot lower it (#25084: a four-rail loft's skin, its knot lines close
    /// together along its rails, spent the budget on such spans round after round).
    #[test]
    fn a_piece_with_an_end_off_the_rail_is_not_halved() {
        let bound = bound_on(64);
        assert!(bound.is_finite(), "the halvings spent the budget");
        assert!(bound >= 12.5, "below the middle node's distance: {bound}");
    }

    /// The same span on the plane in one span: no knot line, so every piece's ends are the
    /// rail's own points (its ends, then each halving's node, the rail's middle projected onto
    /// the plane, exact here). Each halving quarters the slide, a quadratic in `tau`, so after
    /// `d` halvings a piece's slide is at most `12.5 / 4^d` and its Bernstein coefficients at
    /// most twice that: within the tolerance 0.01 from `d = 6`, well inside [`MAX_HALVINGS`].
    /// The pieces are still halved to the tolerance where their ends lie on the rail.
    #[test]
    fn a_piece_with_its_ends_on_the_rail_is_halved_within_the_tolerance() {
        let bound = bound_on(1);
        assert!(bound <= 0.01, "not halved within the tolerance: {bound}");
    }
}
