// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::boundary_moves` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::intersect::surface_drop_lib::boundary_moves::*;
pub use ::solidcore_geometry5::intersect::surface_drop_lib::boundary_moves::*;
pub use ::solidcore_geometry6::intersect::surface_drop_lib::boundary_moves::*;
pub use ::solidcore_geometry8::intersect::surface_drop_lib::boundary_moves::*;

use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::mass::enclosure::partials_over;
use crate::surface::surface::exact_pieces::exact_nurbs_surface_data;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;

use super::p1::propose_boundary_curves;
use core::cell::Cell;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::super::p1::fix_boundary_curves;
    use super::*;
    use crate::math::det;
    use crate::nurbs::b_spline_surface::p1::BSplineSurface;
    use crate::nurbs::math::CPoint;

    #[test]
    fn copying_a_different_number_of_controls_leaves_the_polygon_intact() {
        let p = Point3::new(1., 2., 0.);
        let mut output = [Point3::ZERO; 4];
        for n in [3, 5] {
            let error = copy_polygon(&mut output, &vec![p; n]).unwrap_err();
            assert!(matches!(
                error.intersect_failure(),
                Some(IntersectFailure::PointCountNotTaken { given }) if *given == n
            ));
            assert_eq!(output, [Point3::ZERO; 4]);
        }
        copy_polygon(&mut output, &[p; 4]).unwrap();
        assert_eq!(output, [p; 4]);
    }

    /// The plane `S(u, v) = (su u, sv v, 0)` over `[0, 1]^2` as a bilinear B-spline: its
    /// partials are `(su, 0, 0)` and `(0, sv, 0)` everywhere.
    fn plane(su: f64, sv: f64, budget: f64) -> MoveBound {
        let pw = vec![
            vec![
                CPoint::new(0.0, 0.0, 0.0, 1.0),
                CPoint::new(0.0, sv, 0.0, 1.0),
            ],
            vec![
                CPoint::new(su, 0.0, 0.0, 1.0),
                CPoint::new(su, sv, 0.0, 1.0),
            ],
        ];
        let s =
            BSplineSurface::from_data(1, 1, 1, 1, 3, 3, &pw, &[0., 0., 1., 1.], &[0., 0., 1., 1.])
                .expect("plane");
        MoveBound::of(&Kernel::default(), &Surface::from(s), budget).expect("bound")
    }

    const DOM: Extent2d = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);

    /// A two-span polygon whose middle knot is at `knot`, with neighbours `a` and `b`,
    /// mapped to a side of the domain: `side` 0..4 is v = 0, v = 1, u = 0, u = 1, the
    /// polygon given for v = 0 (`x` along, `y` across).
    fn poly(side: usize, a: (f64, f64), knot: (f64, f64), b: (f64, f64)) -> Vec<Point3> {
        let pts = [(0.1, 0.3), (0.2, 0.2), a, knot, b, (0.8, 0.2), (0.9, 0.3)];
        pts.iter().map(|&(x, y)| map(side, x, y)).collect()
    }

    fn map(side: usize, x: f64, y: f64) -> Point3 {
        match side {
            0 => Point3::new(x, y, 0.0),
            1 => Point3::new(x, 1.0 - y, 0.0),
            2 => Point3::new(y, x, 0.0),
            _ => Point3::new(1.0 - y, x, 0.0),
        }
    }

    /// `(along, across)` of a mapped point.
    fn unmap(side: usize, p: Point3) -> (f64, f64) {
        match side {
            0 => (p.x, p.y),
            1 => (p.x, 1.0 - p.y),
            2 => (p.y, p.x),
            _ => (p.y, 1.0 - p.x),
        }
    }

    const TOL: f64 = 1e-6;

    fn bounded(p: &mut [Point3], knots: &[f64], dom: &Extent2d, b: &MoveBound) -> Result<bool> {
        fix_boundary_curves_bounded(&Kernel::default(), p, knots, dom, TOL, TOL, b)
    }

    fn fix(p: &mut [Point3], knots: &[f64], b: &MoveBound) -> bool {
        bounded(p, knots, &DOM, b).expect("fix")
    }

    /// A curve along the boundary (neighbours a little off it) is flattened onto it as
    /// upstream flattens it: an exact isoline, on every side.
    #[test]
    fn an_isoline_is_snapped_on_every_side() {
        for side in 0..4 {
            let b = plane(10.0, 10.0, 1e-5);
            let mut p = poly(side, (0.4, 1e-7), (0.5, 0.5e-6), (0.6, -1e-7));
            assert!(fix(&mut p, &[0.0, 1.0, 2.0], &b));
            for (i, q) in p.iter().enumerate().take(5).skip(2) {
                let (_, c) = unmap(side, *q);
                assert!((c - 0.5e-6).abs() < 1e-15, "side {side} point {i}: {c}");
            }
        }
    }

    /// A curve reaching the boundary at a shallow angle, whose next span's cross tangent
    /// was zeroed: flattening would move it too far, so the next neighbour goes onto the
    /// line through the previous one and the knot (C1 with the spacing), on every side.
    #[test]
    fn a_shallow_arrival_is_made_collinear_on_every_side() {
        for side in 0..4 {
            let b = plane(100.0, 100.0, 1e-5);
            let (hp, hn) = (9.0, 0.05);
            let mut p = poly(side, (0.45, 9e-6), (0.5, 1e-7), (0.501, 1e-7));
            let before_a = p[2];
            assert!(fix(&mut p, &[0.0, hp, hp + hn], &b));
            assert_eq!(p[2], before_a, "side {side}: the previous neighbour stays");
            let (_, a) = unmap(side, p[2]);
            let (_, k) = unmap(side, p[3]);
            let (_, n) = unmap(side, p[4]);
            assert!(
                ((n - k) * hp - (k - a) * hn).abs() < 1e-9 * hp * (k - a).abs(),
                "side {side}: not C1"
            );
            assert!(n >= 0.0, "side {side}: left the domain");
            // the along coordinate is untouched
            assert_eq!(unmap(side, p[4]).0, 0.501);
        }
    }

    /// tangency-labs/solidcraft#26766: a polygon that runs straight through a knot on the
    /// boundary, its legs there not in the knots' ratio (a trim took a short end span out of
    /// the 3D curve and gave its length to the next span, whose leg at the knot stayed), is
    /// G1 as traced. Spacing a neighbour's across coordinate by the knots would turn the
    /// polygon at the knot by more than the validity check's 1 degree: nothing moves, on
    /// every side.
    #[test]
    fn a_straight_run_with_legs_off_the_knots_ratio_is_not_bent_on_every_side() {
        for side in 0..4 {
            let b = plane(1.0, 1.0, 1e-5);
            // one line of slope 0.1 down to the knot, 5e-7 from the boundary, and on: legs
            // of 37e-6 and 4.67e-6 along (ratio 0.126), knot spans in the ratio 0.185
            let (hp, hn) = (1.111e-4, 2.05e-5);
            let slope = 0.1;
            let (da, db) = (37.0e-6, 4.67e-6);
            let knot = (0.5, 5e-7);
            let mut p = poly(
                side,
                (knot.0 - da, knot.1 + da * slope),
                knot,
                (knot.0 + db, knot.1 - db * slope),
            );
            let traced = p.clone();
            // the knots' spacing asks for the previous neighbour here (the next one's
            // place by it is outside the domain): a turn of 0.032 rad, 1.8 degrees
            let spaced = db * slope * (hp / hn);
            let turn = (slope - spaced / da).abs();
            assert!(turn > 1.5_f64.to_radians(), "side {side}: {turn} rad");
            let _ = fix(&mut p, &[0.0, hp, hp + hn], &b);
            assert_eq!(p, traced, "side {side}: a straight run was bent");
            assert!(!b.refused(), "side {side}");
        }
    }

    /// The turn of a polygon through a knot is compared without its legs' lengths.
    #[test]
    fn a_larger_turn_is_told_from_a_smaller_one() {
        let k = Point3::new(0.0, 0.0, 0.0);
        let a = Point3::new(-1.0, 0.0, 0.0);
        let at = |deg: f64, len: f64| {
            let r = deg.to_radians();
            Point3::new(len * det::cos(r), len * det::sin(r), 0.0)
        };
        for (more, less) in [(10.0, 5.0), (95.0, 85.0), (170.0, 100.0), (5.0, 0.0)] {
            let (big, small) = (
                turn_through(a, k, at(more, 3.0)),
                turn_through(a, k, at(less, 0.2)),
            );
            assert!(turns_more(big, small), "{more} against {less}");
            assert!(!turns_more(small, big), "{less} against {more}");
        }
        let same = turn_through(a, k, at(30.0, 1.0));
        assert!(!turns_more(same, same));
        // a leg of no length turns by no angle that can be compared
        assert!(!turns_more(turn_through(a, k, k), same));
        assert!(!turns_more(same, turn_through(a, k, k)));
    }

    /// Where neither choice fits the budget, nothing moves.
    #[test]
    fn nothing_moves_past_the_budget() {
        let b = plane(100.0, 100.0, 1e-12);
        let mut p = poly(0, (0.45, 9e-6), (0.5, 1e-7), (0.55, 5e-6));
        let before = p.clone();
        assert!(fix(&mut p, &[0.0, 1.0, 2.0], &b));
        assert_eq!(p, before);
    }

    /// Upstream's flatten is kept as upstream makes it only where its move is proved within
    /// the budget, and that bound is counted (reported for the deviation); past the budget
    /// the rule replaces it, never keeping an unbounded move. On every side.
    #[test]
    fn upstreams_flatten_is_kept_only_bounded_and_counted() {
        for side in 0..4 {
            let knots = [0.0, 1.0, 2.0];
            let traced = poly(side, (0.45, 2e-6), (0.5, 1e-7), (0.55, 2e-6));
            let mut upstream = traced.clone();
            assert!(fix_boundary_curves(&mut upstream, &DOM, TOL, TOL).expect("upstream"));
            assert_ne!(traced, upstream);
            // the flatten moves each neighbour 1.9e-6 across, its bound 2 (4/9) 100 1.9e-6
            // = 1.7e-4 at most: within a 1e-3 budget, so kept and counted
            let b = plane(100.0, 100.0, 1e-3);
            let mut p = traced.clone();
            assert!(fix(&mut p, &knots, &b));
            assert_eq!(p, upstream, "side {side}");
            let spent = b.spent();
            assert!(spent > 0.0 && spent <= 1e-3, "side {side}: {spent}");
            // past a 1e-6 budget (CodeRabbit's scale-100 case): neither the flatten nor a
            // collinear move fits, so nothing moves and nothing is spent
            let b = plane(100.0, 100.0, 1e-6);
            let mut p = traced.clone();
            assert!(fix(&mut p, &knots, &b));
            assert_eq!(p, traced, "side {side}");
            assert!(!b.refused(), "side {side}");
            assert_eq!(b.spent(), 0.0);
        }
    }

    /// The cancel token is polled: a cancelled kernel stops the fix-up with `Cancelled`.
    #[test]
    fn a_cancelled_fix_up_returns_cancelled() {
        let mut k = Kernel::default();
        let token = crate::kernel::CancelToken::new();
        k.set_cancel_token(token.clone());
        token.cancel();
        let b = plane(100.0, 100.0, 1e-3);
        let mut p = poly(0, (0.45, 2e-6), (0.5, 1e-7), (0.55, 2e-6));
        let r = fix_boundary_curves_bounded(&k, &mut p, &[0.0, 1.0, 2.0], &DOM, TOL, TOL, &b);
        assert!(matches!(r, Err(SolidError::Cancelled { .. })), "{r:?}");
    }

    /// A plane `O + u su X + v sv Y` has no bound for the drop (its fix-up stays upstream's)
    /// but the exact one for a refit: `|S_u| = 3`, `|S_v| = 0.5` over any box, inside its
    /// domain or past it; an offset of it the same.
    #[test]
    fn a_plane_has_its_exact_bound_for_a_refit() {
        use crate::math::{Vec2, Vec3};
        use crate::surface::offset_surface::OffsetSurface;
        use crate::surface::plane::Plane;
        let k = Kernel::default();
        let dom = Extent2d::from_bounds(0.0, 0.0, 1.0, 1.0);
        let plane = Surface::from(Plane::new(
            Point3::new(1.0, 2.0, 3.0),
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::new(0.0, 0.0, 7.0),
            Vec2::new(3.0, 0.5),
            &dom,
        ));
        assert!(MoveBound::of(&k, &plane, 1e-3).is_none());
        let b = MoveBound::of_refit(&k, &plane).expect("plane bound");
        assert!(b.offset_domain().is_none());
        for (u, v) in [([0.0, 1.0], [0.0, 1.0]), ([-0.5, 0.1], [0.9, 1.5])] {
            let (lu, lv) = b.speed_over(u, v).expect("speed");
            assert!((3.0..3.0 + 1e-12).contains(&lu), "{lu}");
            assert!((0.5..0.5 + 1e-12).contains(&lv), "{lv}");
            assert_eq!(b.speed_over_across_knots(u, v).map(|s| s.2), Ok(0.0));
            assert!(b.unproved_knot_lines(u, v, 1e-3).is_empty());
        }
        assert!(b.speed_over([1.0, 0.0], [0.0, 1.0]).is_none());
        let off = Surface::from(OffsetSurface::new(&k, 0.25, plane, true, 0).expect("offset"));
        if matches!(off.kind(), SurfaceKind::OffsetSurface(_)) {
            let (lu, lv) = MoveBound::of_refit(&k, &off)
                .expect("offset bound")
                .speed_over([0.0, 1.0], [0.0, 1.0])
                .expect("speed");
            assert!((3.0..3.0 + 1e-12).contains(&lu) && (0.5..0.5 + 1e-12).contains(&lv));
        }
    }

    /// An offset sheet's net (its definition `S + d n` kept beside it) has no bound for the
    /// drop, but a refit reads the net's own: the surface evaluates the net.
    #[test]
    fn an_offset_sheet_net_has_its_net_bound_for_a_refit() {
        use crate::surface::offset_definition::OffsetDefinition;
        let k = Kernel::default();
        let net = |z: f64| {
            let pw = vec![
                vec![CPoint::new(0.0, 0.0, z, 1.0), CPoint::new(0.0, 2.0, z, 1.0)],
                vec![CPoint::new(4.0, 0.0, z, 1.0), CPoint::new(4.0, 2.0, z, 1.0)],
            ];
            BSplineSurface::from_data(1, 1, 1, 1, 3, 3, &pw, &[0., 0., 1., 1.], &[0., 0., 1., 1.])
                .expect("net")
        };
        let mut sheet = Surface::from(net(0.5));
        sheet.set_offset_definition(
            OffsetDefinition::new(Surface::from(net(0.0)), 0.5, 1e-9).expect("definition"),
        );
        assert!(sheet.procedural_definition().is_some());
        assert!(MoveBound::of(&k, &sheet, 1e-3).is_none());
        let (lu, lv) = MoveBound::of_refit(&k, &sheet)
            .expect("net bound")
            .speed_over([0.0, 1.0], [0.0, 1.0])
            .expect("speed");
        assert!((4.0..4.0 + 1e-9).contains(&lu), "{lu}");
        assert!((2.0..2.0 + 1e-9).contains(&lv), "{lv}");
    }

    /// A net carrying a procedural definition is evaluated exactly, not through its net:
    /// it has no bound (nor does an offset of it), so the drop keeps upstream's fix-up.
    #[test]
    fn a_procedural_surface_has_no_bound() {
        use crate::nurbs::b_spline_curve::BSplineCurve;
        use crate::surface::offset_surface::OffsetSurface;
        use crate::surface::procedural_sweep::ProceduralSweep;
        let k = Kernel::default();
        let line = |a: [f64; 3], b: [f64; 3]| {
            let pw = [
                CPoint::new(a[0], a[1], a[2], 1.0),
                CPoint::new(b[0], b[1], b[2], 1.0),
            ];
            BSplineCurve::from_data(3, 1, 3, 1, &pw, &[0.0, 0.0, 1.0, 1.0]).expect("line")
        };
        let profile = line([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        let path = line([0.0, 0.0, 0.0], [0.0, 0.0, 5.0]);
        let (sweep, net) = ProceduralSweep::create_path_exact(
            &profile,
            &path,
            crate::math::Vec3::new(1.0, 0.0, 0.0),
        )
        .expect("sweep");
        let bare = Surface::from(net);
        assert!(MoveBound::of(&k, &bare, 1e-3).is_some());
        let mut swept = bare.clone();
        swept.set_sweep_definition(sweep);
        assert!(swept.procedural_definition().is_some());
        assert!(MoveBound::of(&k, &swept, 1e-3).is_none());
        let off = Surface::from(OffsetSurface::new(&k, 0.5, swept, true, 0).expect("offset"));
        assert!(MoveBound::of(&k, &off, 1e-3).is_none());
    }

    /// An offset of a net with a C0 crease (`S(u, v) = (u, v, |u - 0.5|)`, the review's
    /// case) jumps across it by the normal's turn: no bound is given over a box holding the
    /// crease, so a move across it is never certified, while each side keeps its bound.
    #[test]
    fn an_offset_has_no_bound_across_a_c0_crease() {
        use crate::surface::offset_surface::OffsetSurface;
        let k = Kernel::default();
        let pw: Vec<Vec<CPoint>> = [(0.0, 0.5), (0.5, 0.0), (1.0, 0.5)]
            .iter()
            .map(|&(u, z)| vec![CPoint::new(u, 0.0, z, 1.0), CPoint::new(u, 1.0, z, 1.0)])
            .collect();
        let net = BSplineSurface::from_data(
            2,
            1,
            1,
            1,
            4,
            3,
            &pw,
            &[0.0, 0.0, 0.5, 1.0, 1.0],
            &[0.0, 0.0, 1.0, 1.0],
        )
        .expect("crease");
        let off = Surface::from(
            OffsetSurface::new(&k, 0.1, Surface::from(net.clone()), true, 0).expect("offset"),
        );
        let b = MoveBound::of(&k, &off, 1.0).expect("bound");
        assert!(b
            .lipschitz(Ivl::new(0.4, 0.6), Ivl::new(0.2, 0.8))
            .is_none());
        assert!(b
            .lipschitz(Ivl::new(0.1, 0.4), Ivl::new(0.2, 0.8))
            .is_some());
        assert!(b
            .lipschitz(Ivl::new(0.6, 0.9), Ivl::new(0.2, 0.8))
            .is_some());
        // a move across the crease is not certified, however large the budget
        let old = [
            Point3::new(0.4, 0.5, 0.0),
            Point3::new(0.45, 0.5, 0.0),
            Point3::new(0.5, 0.5, 0.0),
            Point3::new(0.6, 0.5, 0.0),
        ];
        let mut new = old;
        new[1].x = 0.55;
        assert!(b.span_bound(old, new, &DOM).is_none());
        // the net itself is continuous across it: its bound holds
        let plain = MoveBound::of(&k, &Surface::from(net), 1.0).expect("bound");
        assert!(plain.span_bound(old, new, &DOM).is_some());
    }

    /// A polygon holding a number that is not finite is refused.
    #[test]
    fn a_nan_control_point_is_refused() {
        let b = plane(1.0, 1.0, 1e-5);
        let mut p = poly(0, (0.45, f64::NAN), (0.5, 0.0), (0.55, 0.3));
        let e = bounded(&mut p, &[0.0, 1.0, 2.0], &DOM, &b).unwrap_err();
        assert_eq!(e.intersect_failure(), Some(&IntersectFailure::NotFinite));
        assert!(refused_move(&e));
        assert_eq!(
            crate::error::upstream_status(&e),
            Some(crate::error::SM_ERR)
        );
        assert!(b.refused());
    }

    #[test]
    fn a_steep_contained_crossing_needs_no_budget() {
        // V ordinates on the second span are (1,-1,16,16)/64.
        // Splitting at one half gives two nonnegative control hulls.
        let mut p = poly(
            0,
            (31. / 64., 3. / 64.),
            (0.5, 1. / 64.),
            (33. / 64., -1. / 64.),
        );
        p[5].y = 0.25;
        p[6].y = 0.25;
        let original = p.clone();
        let zero = plane(1., 1., 0.);
        let tol = 1. / 32.;
        let result = fix_boundary_curves_bounded(
            &Kernel::default(),
            &mut p,
            &[0., 1., 2.],
            &DOM,
            tol,
            tol,
            &zero,
        );
        assert!(matches!(result, Ok(false)), "{result:?} {p:?}");
        assert_eq!(p, original);
        assert!(!zero.refused());
        assert_eq!(zero.spent(), 0.);
    }

    /// A neighbour outside the domain never stays there: with the budget for upstream's
    /// flatten, it is made as upstream makes it, its bound counted; without, the curve is
    /// refused. On every side.
    #[test]
    fn an_outside_neighbour_is_moved_in_or_the_curve_refused() {
        for side in 0..4 {
            let b = plane(100.0, 100.0, 1e-2);
            let mut p = poly(side, (0.45, -1e-5), (0.5, 1e-7), (0.55, 5e-6));
            let mut upstream = p.clone();
            assert!(fix_boundary_curves(&mut upstream, &DOM, TOL, TOL).expect("upstream"));
            assert!(fix(&mut p, &[0.0, 1.0, 2.0], &b));
            assert_eq!(p, upstream, "side {side}");
            for (i, q) in p.iter().enumerate() {
                assert!(
                    DOM.contains_point(crate::geom::vector2d::Point2::new(q.x, q.y), 0.0),
                    "side {side} point {i}: {q:?}"
                );
            }
            assert!(b.spent() > 0.0);
            let small = plane(100.0, 100.0, 1e-6);
            let mut p = poly(side, (0.45, -1e-5), (0.5, 1e-7), (0.55, 5e-6));
            let e = bounded(&mut p, &[0.0, 1.0, 2.0], &DOM, &small).unwrap_err();
            assert_eq!(
                e.intersect_failure(),
                Some(&IntersectFailure::MoveNotProved {
                    budget: small.budget
                }),
                "side {side}"
            );
            assert_eq!(
                crate::error::upstream_status(&e),
                Some(crate::error::SM_ERR)
            );
            assert!(small.refused(), "side {side}");
        }
    }

    /// A biquadratic bump over `[0, 1]^2`: curved, so its second partials are not zero.
    fn bump() -> Surface {
        let z = [[0.0, 0.3, 0.0], [0.4, 1.0, 0.2], [0.0, 0.5, 0.1]];
        let pw: Vec<Vec<CPoint>> = (0..3)
            .map(|i| {
                (0..3)
                    .map(|j| {
                        CPoint::new(
                            f64::from(i as u8) * 5.0,
                            f64::from(j as u8) * 4.0,
                            z[i][j] * 3.0,
                            1.0,
                        )
                    })
                    .collect()
            })
            .collect();
        let knots = [0., 0., 0., 1., 1., 1.];
        Surface::from(
            BSplineSurface::from_data(2, 2, 2, 2, 5, 5, &pw, &knots, &knots).expect("bump"),
        )
    }

    /// The Lipschitz bounds of a curved net and of an offset of it hold against the
    /// surfaces' own first derivatives on a grid over the box; outside the net's domain an
    /// offset has none.
    #[test]
    fn the_partial_bounds_hold_on_a_curved_net_and_its_offset() {
        use crate::surface::offset_surface::OffsetSurface;
        let k = Kernel::default();
        let net = bump();
        let off = Surface::from(OffsetSurface::new(&k, 0.8, net.clone(), true, 0).expect("offset"));
        for s in [&net, &off] {
            let b = MoveBound::of(&k, s, 1.0).expect("bound");
            let (lu, lv) = b
                .lipschitz(Ivl::new(0.2, 0.6), Ivl::new(0.3, 0.7))
                .expect("proved");
            for i in 0..=10 {
                for j in 0..=10 {
                    let uv = crate::geom::vector2d::Point2::new(
                        0.2 + 0.04 * f64::from(i),
                        0.3 + 0.04 * f64::from(j),
                    );
                    let (_, du, dv) = s
                        .evaluate_1st_derivatives(&k, uv, true, true)
                        .expect("eval");
                    assert!(
                        du.length() <= lu && dv.length() <= lv,
                        "{uv:?}: {} {} > {lu} {lv}",
                        du.length(),
                        dv.length()
                    );
                }
            }
        }
        let b = MoveBound::of(&k, &off, 1.0).expect("bound");
        assert!(b
            .lipschitz(Ivl::new(0.9, 1.1), Ivl::new(0.3, 0.7))
            .is_none());
    }

    /// With a negative budget (the trace already over the tolerance) upstream's flatten is
    /// kept where it is proved at all, and its bound is counted: the drop's deviation, over
    /// the tolerance already, still bounds the curve. A move with no bound (outside an
    /// offset's net) is still refused.
    #[test]
    fn upstreams_proved_flatten_is_kept_and_counted_past_the_tolerance() {
        for side in 0..4 {
            let b = plane(10.0, 10.0, -1e-3);
            let mut p = poly(side, (0.4, 1e-4), (0.5, 0.0), (0.6, 2e-4));
            let mut up = p.clone();
            let changed = fix_boundary_curves(&mut up, &DOM, TOL, TOL).expect("fix");
            assert!(changed && up != p, "side {side}: upstream flattens");
            assert_eq!(fix(&mut p, &[0.0, 1.0, 2.0], &b), changed);
            assert_eq!(p, up, "side {side}");
            assert!(!b.refused());
            let spent = b.spent();
            assert!(spent > 0.0 && spent.is_finite(), "side {side}: {spent}");
        }
    }

    /// The trace may accept a short span over the tolerance, leaving a negative budget: a
    /// curve that the fix-up does not move is still output, unchanged (on a boundary knot
    /// whose neighbours are already on it, and away from the boundary).
    #[test]
    fn an_unmoved_curve_is_kept_with_a_negative_budget() {
        let b = plane(10.0, 10.0, -1e-6);
        let mut p = poly(0, (0.4, 0.0), (0.5, 0.0), (0.6, 0.0));
        let before = p.clone();
        assert!(fix(&mut p, &[0.0, 1.0, 2.0], &b));
        assert_eq!(p, before);
        assert!(!b.refused());
        let mut q = poly(0, (0.4, 0.2), (0.5, 0.25), (0.6, 0.2));
        let before = q.clone();
        assert!(!fix(&mut q, &[0.0, 1.0, 2.0], &b));
        assert_eq!(q, before);
    }

    /// A domain that is not a number is refused before anything is clamped.
    #[test]
    fn a_nan_domain_is_refused() {
        let b = plane(1.0, 1.0, 1e-5);
        let mut p = poly(0, (0.4, 0.2), (0.5, 0.25), (0.6, 0.2));
        let dom = Extent2d::from_bounds(0.0, f64::NAN, 1.0, 1.0);
        let e = bounded(&mut p, &[0.0, 1.0, 2.0], &dom, &b).unwrap_err();
        assert_eq!(e.intersect_failure(), Some(&IntersectFailure::EmptyDomain));
        assert!(refused_move(&e));
        assert_eq!(
            crate::error::upstream_status(&e),
            Some(crate::error::SM_ERR)
        );
        assert!(b.refused());
    }

    /// The breakpoints must match the polygon.
    #[test]
    fn a_wrong_breakpoint_count_is_refused() {
        let b = plane(1.0, 1.0, 1e-5);
        let mut p = poly(0, (0.45, 0.1), (0.5, 0.0), (0.55, 0.1));
        assert!(bounded(&mut p, &[0.0, 1.0], &DOM, &b).is_err());
    }

    // Both paths must reject a bad clip atomically, in either curve order.
    fn refuses_shortening(mut original: Vec<Point3>) {
        let knots: Vec<_> = (0..=original.len() / 3).map(|i| i as f64).collect();
        for _ in 0..2 {
            let mut curve = original.clone();
            let cause = &IntersectFailure::UvPolygonNotInDomain;
            assert_eq!(
                fix_boundary_curves(&mut curve, &DOM, TOL, TOL)
                    .unwrap_err()
                    .intersect_failure(),
                Some(cause)
            );
            assert_eq!(curve, original);
            let budget = plane(1., 1., 1.);
            assert_eq!(
                bounded(&mut curve, &knots, &DOM, &budget)
                    .unwrap_err()
                    .intersect_failure(),
                Some(cause)
            );
            assert_eq!(curve, original);
            assert!(budget.refused());
            assert_eq!(budget.spent(), 0.);
            original.reverse();
        }
    }

    #[test]
    fn shortening_cannot_rotate_a_nonzero_tangent() {
        for side in [0, 2] {
            let crossing = |y| poly(side, (0.25, -0.25), (0.5, y), (0.75, 0.25));
            // At 2^-56 the along coordinate rounds back to the knot. At
            // three times that distance both components survive but the
            // angle changes by 8 degrees. At 2^-54 the diagonal survives.
            let tiny = det::powi(2., -56);
            refuses_shortening(crossing(tiny));
            refuses_shortening(crossing(3. * tiny));
            let y = det::powi(2., -54);
            let p = crossing(y);
            let (clipped, kept) = handle_into_domain(p[2], p[3], &DOM);
            assert!(kept);
            assert_eq!(unmap(side, clipped), (0.5 - y, 0.));
            // The direction fits but the bend at the shortened end does not.
            refuses_shortening(p);
        }
    }

    #[test]
    fn an_intermediate_shortening_can_be_flattened_on_the_other_axis() {
        // The U clip rounds the V component from 80/9 to 9 ulps.
        // The V projection then sets it to zero on both sides by design.
        let u = |n: f64| 1. + n * f64::EPSILON;
        let mut p = poly(0, (u(-4.), u(22.)), (u(32.), u(32.)), (u(38.), u(32.)));
        p[0] = map(0, 1.1, 1.3);
        p[1] = map(0, 1., u(8.));
        p[5] = map(0, 1.25, 1.25);
        p[6] = map(0, 1.5, 1.5);
        let dom = Extent2d::from_bounds(1., 1., 2., 2.);
        // The shared proposal is sound. A zero budget excludes it, even
        // though the second proposal independently fails its angle check.
        let mut untouched = p.clone();
        let zero = plane(1., 1., 0.);
        let error = bounded(&mut untouched, &[0., 1., 2.], &dom, &zero).unwrap_err();
        assert_eq!(
            error.intersect_failure(),
            Some(&IntersectFailure::MoveNotProved { budget: 0. })
        );
        assert_eq!(untouched, p);
        let mut q = p.clone();
        assert!(fix_boundary_curves(&mut p, &dom, TOL, TOL).unwrap());
        assert!(bounded(&mut q, &[0., 1., 2.], &dom, &plane(1., 1., 1.)).unwrap());
        assert_eq!(p, q);
        assert_eq!(unmap(0, p[2]), (1., p[3].y));
        assert_eq!(p[4].y, p[3].y);
    }

    #[test]
    fn exact_corner_accepts_a_clipped_then_flattened_leg() {
        let x = 1. - 1e-12;
        let mut p = [
            (0.98, 0.99),
            (0.99, 0.995),
            (x - 1e-4, 1. - 1e-9),
            (x, 1.),
            (x + 1e-4, 1. + 1e-9),
            (1., 0.99),
            (0.99, 0.98),
        ]
        .map(|(x, y)| map(0, x, y));
        let mut q = p;
        assert!(fix_boundary_curves(&mut p, &DOM, TOL, TOL).unwrap());
        assert!(fix(&mut q, &[0., 1., 2.], &plane(1., 1., 1.)));
        assert_eq!(p, q);
        assert_eq!(p[4], map(0, 1., 1.));
    }

    #[test]
    fn rounding_is_not_a_projection_onto_the_opposite_leg() {
        refuses_shortening(poly(
            0,
            (0.25, -0.25),
            (0.5, det::powi(2., -56)),
            (0.5, 0.25),
        ));
    }

    #[test]
    fn a_valid_original_survives_an_unrepresentable_crossing() {
        let d = det::powi(2., -33);
        let before = poly(0, (0.5 - d, -d), (0.5, det::powi(2., -56)), (0.75, 0.25));
        assert!(polygon_inside(None, &before, &DOM).unwrap());
        let mut p = before.clone();
        let mut q = p.clone();
        assert!(!fix_boundary_curves(&mut p, &DOM, TOL, TOL).unwrap());
        assert_eq!(p, before);
        let bound = plane(1., 1., 1.);
        assert!(!fix(&mut q, &[0., 1., 2.], &bound));
        assert_eq!(q, before);
        assert!(!bound.refused());
        assert_eq!(bound.spent(), 0.);
    }

    #[test]
    fn shortening_an_interior_handle_can_bend_a_terminal_span() {
        let mut original = poly(0, (0.25, -0.5), (0.5, det::powi(2., -21)), (0.625, 0.25));
        // The first three points are collinear. Clipping the third moves
        // it across by nearly 0.25. A 0.001 leg then gives radius 6e-6.
        original[0] = map(0, 0.25, 0.25);
        original[1] = map(0, 0.25, 0.249);
        refuses_shortening(original.clone());
        // A 0.01 leg clears the first end but the clipped leg at
        // the join is still too short. Retain half that leg instead.
        original[1].y = 0.24;
        refuses_shortening(original.clone());
        original[2].y = -original[3].y;
        assert!(fix_boundary_curves(&mut original, &DOM, TOL, TOL).unwrap());
        assert_eq!(original[2].y, 0.);
    }

    #[test]
    fn clamping_only_the_first_handle_can_tighten_the_end() {
        // With the third pole fixed, the clipped vertical leg gives
        // radius 2.4e-5 for length 0.002, and 0.00146 for length 1/64.
        let curve = |dy| {
            [
                (0., 0.5),
                (-0.01, 0.5 + dy),
                (0.25, 0.6),
                (0.5, 0.7),
                (0.75, 0.8),
                (0.85, 0.85),
                (0.9, 0.9),
            ]
            .map(|(x, y)| map(0, x, y))
        };
        for n in [4, 7] {
            refuses_shortening(curve(0.002)[..n].to_vec());
            let mut original = curve(1. / 64.)[..n].to_vec();
            for _ in 0..2 {
                let mut shared = original.clone();
                let mut limited = original.clone();
                let budget = plane(1., 1., 1.);
                assert!(fix_boundary_curves(&mut shared, &DOM, TOL, TOL).unwrap());
                assert!(fix(&mut limited, &[0., 1., 2.][..=n / 3], &budget));
                let mut clipped = original.clone();
                for p in &mut clipped {
                    p.x = p.x.max(0.);
                }
                assert_eq!(shared, clipped);
                assert_eq!(limited, clipped);
                original.reverse();
            }
        }
    }

    #[test]
    fn shortening_must_respect_an_oblique_terminal_tangent() {
        // The first three points are collinear. Clipping the third
        // induces radii of 4.18e-6 and 1.07e-3 respectively.
        let h = det::powi(2., -22);
        for side in [0, 2] {
            for (d, ok) in [(1. / 1024., false), (1. / 64., true)] {
                let mut original = [
                    (0., 0.5),
                    (d / 4., 0.5 - d),
                    (0.25, -0.5),
                    (0.5, 2. * h),
                    (0.625, 0.25 + 3. * h),
                    (0.8, 0.5),
                    (0.9, 0.75),
                ]
                .map(|(x, y)| map(side, x, y));
                if ok {
                    // This clears the terminal bend, but the edit also
                    // leaves an unsafe bend at the interior knot. Keep the
                    // three terminal poles collinear and clip halfway.
                    refuses_shortening(original.to_vec());
                    original[2] = map(side, (0.5 + 2. * h) / 4., -2. * h);
                }
                for mid in [1., 0.5] {
                    let (mut shared, mut limited) = (original, original);
                    let budget = plane(1., 1., 1.);
                    let left = fix_boundary_curves(&mut shared, &DOM, TOL, TOL);
                    let right = bounded(&mut limited, &[0., mid, 1.5], &DOM, &budget);
                    if ok {
                        assert!(left.unwrap() && right.unwrap());
                        let i = if mid == 1. { 2 } else { 4 };
                        assert_eq!(unmap(side, shared[i]).1, 0.);
                        assert_eq!(unmap(side, limited[i]).1, 0.);
                    } else {
                        let cause = &IntersectFailure::UvPolygonNotInDomain;
                        assert_eq!(left.unwrap_err().intersect_failure(), Some(cause));
                        assert_eq!(right.unwrap_err().intersect_failure(), Some(cause));
                        assert_eq!(shared, original);
                        assert_eq!(limited, original);
                        assert!(budget.refused());
                        assert_eq!(budget.spent(), 0.);
                    }
                    original.reverse();
                }
            }
        }
    }

    #[test]
    fn shortening_must_not_tighten_an_existing_terminal_bend() {
        // Tightening the bend from 7.5e-5 to 6e-6 must still be refused.
        let mut original = poly(0, (0.27, -0.5), (0.5, det::powi(2., -21)), (0.625, 0.25));
        original[0] = map(0, 0.25, 0.25);
        original[1] = map(0, 0.25, 0.249);
        refuses_shortening(original);
    }

    #[test]
    fn clipping_can_tighten_a_leg_at_an_interior_knot() {
        let c = |u| {
            [
                (0.1, 0.5),
                (0.475, 0.001),
                (u, -0.009),
                (0.5, 0.001),
                (0.55, 0.3),
                (0.8, 0.5),
                (0.9, 0.5),
            ]
            .map(|(x, y)| map(0, x, y))
        };
        refuses_shortening(c(0.505).to_vec());
        let mut safe = c(0.515);
        let budget = plane(1., 1., 1.);
        assert!(fix(&mut safe, &[0., 1., 2.], &budget));
        assert_eq!(safe[2].y, 0.);
    }

    #[test]
    fn both_ends_crossing() {
        // Opposite domain boundaries clip both interior handles.
        let h = det::powi(2., -22);
        let mut original = [
            (0.1, 0.6),
            (0.15, 0.5),
            (0.2, 0.3),
            (0.3, 2. * h),
            (0.4, -0.3),
            (0.7, 1.2),
            (0.8, 1. - h),
            (0.9, 0.8),
            (0.95, 0.7),
            (0.97, 0.6),
        ]
        .map(|(x, y)| map(0, x, y));
        // Cutting both legs almost to zero leaves a radius below
        // 5e-13. Crossing the same sides halfway along both legs works.
        refuses_shortening(original.to_vec());
        original[4].y = -2. * h;
        original[5].y = 1. + h;
        let mut limited = original;
        let budget = plane(1., 1., 1.);
        assert!(fix_boundary_curves(&mut original, &DOM, TOL, TOL).unwrap());
        assert!(fix(&mut limited, &[0., 1., 2., 3.], &budget));
        for p in [original, limited] {
            assert_eq!((p[4].y, p[5].y), (0., 1.));
        }
    }

    #[test]
    fn clipping_cannot_erase_a_nonzero_tangent() {
        for side in 0..4 {
            let original = poly(side, (0.5, -0.125), (0.5, 0.), (0.75, 0.125));
            let mut curve = original.clone();
            assert!(fix_boundary_curves(&mut curve, &DOM, TOL, TOL).is_err());
            assert_eq!(curve, original);
            let budget = plane(1., 1., 1.);
            assert!(bounded(&mut curve, &[0., 1., 2.], &DOM, &budget).is_err());
            assert_eq!(curve, original);
            assert!(budget.refused());
            assert_eq!(budget.spent(), 0.);
        }
    }

    #[test]
    fn an_end_clamp_must_not_create_a_stationary_endpoint() {
        let start = Point3::new(0.5, 0., 0.);
        for y in [-0.125, 0.] {
            let original = [
                start,
                Point3::new(0.5, y, 0.),
                Point3::new(0.75, 0.5, 0.),
                Point3::new(1., 0.75, 0.),
            ];
            let mut curve = original;
            let lost = y != 0.;
            assert_eq!(
                fix_boundary_curves(&mut curve, &DOM, TOL, TOL).is_err(),
                lost
            );
            assert_eq!(curve, original);
            assert_eq!(
                bounded(&mut curve, &[0., 1.], &DOM, &plane(1., 1., 1.)).is_err(),
                lost
            );
            assert_eq!(curve, original);
        }
    }

    #[test]
    fn a_cubic_touching_the_boundary_at_one_third_is_inside() {
        // (3t-1)^2 (1+t)/9. The represented coefficients satisfy
        // 2a = -3b, c = 2b and d = 8a exactly.
        let y = [1. / 9., -2. / 27., -4. / 27., 8. / 9.];
        assert!(coordinate_inside(y, 0., 1.));
        let original = [0.1, 0.3, 0.5, 0.7]
            .into_iter()
            .zip(y)
            .map(|(x, y)| Point3::new(x, y, 0.))
            .collect::<Vec<_>>();
        let mut curve = original.clone();
        assert!(!fix_boundary_curves(&mut curve, &DOM, TOL, TOL).unwrap());
        assert!(!bounded(&mut curve, &[0., 1.], &DOM, &plane(1., 1., 0.)).unwrap());
        assert_eq!(curve, original);
        let mut outside = y;
        outside[1] = f64::from_bits(y[1].to_bits() + 1);
        assert!(!coordinate_inside(outside, 0., 1.));
        assert!(coordinate_inside(y.map(|v| -v), -1., 0.));
    }

    #[test]
    fn an_outside_handle_need_not_move_a_proved_interior_curve() {
        let original = poly(0, (0.4, -1e-5), (0.5, 0.2), (0.6, 0.3));
        let mut p = original.clone();
        let bound = plane(1., 1., 1e-8);
        assert!(!bounded(&mut p, &[0., 1., 2.], &DOM, &bound).unwrap());
        assert_eq!(p, original);
        assert_eq!(bound.spent(), 0.);
    }

    #[test]
    fn a_cubic_with_an_exterior_control_is_proved_inside_without_a_move() {
        let original =
            [(0.2, 0.9), (0.4, 1.12), (0.6, 0.5), (0.8, 0.25)].map(|(x, y)| Point3::new(x, y, 0.));
        let mut p = original;
        let bound = plane(1., 1., 1e-8);
        assert!(!bounded(&mut p, &[0., 1.], &DOM, &bound).unwrap());
        assert_eq!(p, original);
        assert_eq!(bound.spent(), 0.);
    }

    #[test]
    fn bounded_shortening_in_v_cannot_push_a_contained_span_out_in_u() {
        let traced = [
            (0.9, 0.25),
            (1.12, 0.9),
            (0.5, -0.004),
            (0.95, 0.00005),
            (0.951, 0.0041),
            (0.75, 0.5),
            (0.5, 0.75),
        ]
        .map(|(x, y)| Point3::new(x, y, 0.));
        for reverse in [false, true] {
            let mut poly = traced;
            if reverse {
                poly.reverse();
            }
            let original = poly;
            let bound = plane(1., 1., 1e-8);
            let changed = fix_boundary_curves_bounded(
                &Kernel::default(),
                &mut poly,
                &[0., 1., 2.],
                &DOM,
                1e-4,
                1e-4,
                &bound,
            )
            .unwrap();
            assert!(!changed);
            assert_eq!(poly, original);
            assert_eq!(bound.spent(), 0.);
        }
    }

    #[test]
    fn a_proved_original_does_not_replace_a_successful_bounded_repair() {
        let mut traced = [
            (0.9, 0.25),
            (1.12, 0.9),
            (0.5, -0.004),
            (0.95, 0.00005),
            (0.951, 0.0041),
            (0.75, 0.5),
            (0.50, 0.75),
            (0.25, 0.9),
            (0.2, 0.99998),
            (0.15, 0.99999),
            (0.1, 0.99998),
            (0.05, 0.75),
            (0., 0.5),
        ]
        .map(|(x, y)| Point3::new(x, y, 0.));
        let mut p = traced;
        let bound = plane(1., 1., 1.);
        let fix = |p: &mut [Point3]| {
            fix_boundary_curves_bounded(
                &Kernel::default(),
                p,
                &[0., 1., 2., 3., 4.],
                &DOM,
                1e-4,
                1e-4,
                &bound,
            )
            .unwrap()
        };
        // A clip from height 5e-5 would leave an interior radius
        // of 5.2e-5. A higher crossing has room for the repair.
        assert!(!fix(&mut p));
        assert_eq!(p, traced);
        assert_eq!(bound.spent(), 0.);
        traced[3].y = 0.00009;
        p = traced;
        assert!(fix(&mut p));
        assert_eq!(p[1].x, 1.);
        assert_eq!(p[2].y, 0.);
        assert_eq!(p[8].y, p[9].y);
        assert_eq!(p[10].y, p[9].y);
        assert!(!bound.refused());
        let spent = bound.spent();
        assert!(spent > 0. && spent <= bound.budget);
    }

    #[test]
    fn a_rejected_boundary_move_leaves_the_original_for_a_retry() {
        let original = poly(0, (0.4, -0.5), (0.5, 0.2), (0.6, 0.3));
        let mut p = original.clone();
        for _ in 0..2 {
            let bound = plane(1., 1., 1e-8);
            let error = bounded(&mut p, &[0., 1., 2.], &DOM, &bound).unwrap_err();
            assert!(matches!(
                error.intersect_failure(),
                Some(IntersectFailure::MoveNotProved { .. })
            ));
            assert_eq!(p, original);
        }
    }

    #[test]
    fn a_steep_crossing_still_allows_collinear_repair() {
        let mut p = vec![
            (0.1, 0.3),
            (0.2, 0.2),
            (0.498, 0.001),
            (0.5, 0.005),
            (0.502, 0.008),
            (0.7, 0.02),
            (0.8, 0.),
            (0.85, 0.02),
            (0.9, 0.2),
            (0.95, 0.3),
        ]
        .into_iter()
        .map(|(x, y)| map(0, x, y))
        .collect::<Vec<_>>();
        let bound = plane(1., 1., 0.001);
        fix_boundary_curves_bounded(
            &Kernel::default(),
            &mut p,
            &[0., 1., 2., 3.],
            &DOM,
            0.01,
            0.01,
            &bound,
        )
        .unwrap();
        assert_ne!(p[2].y, p[3].y);
        assert!((p[2].y + p[4].y - 2. * p[3].y).abs() <= f64::EPSILON);
        let spent = bound.spent();
        assert!(spent > 0. && spent <= bound.budget);
    }

    #[test]
    fn snapping_one_axis_contains_the_crossing_on_the_other() {
        let mut p = poly(0, (0.002, -0.001), (0., 1e-7), (0.003, 0.0010002));
        // The U projection would tighten both ends at the knot.
        refuses_shortening(p.clone());
        p[1].x = 0.;
        p[5].x = 0.;
        assert!(fix_boundary_curves(&mut p, &DOM, 1e-6, 1e-6).unwrap());
        assert_eq!((p[2].x, p[4].x), (0., 0.));
        assert_eq!((p[2].y, p[4].y), (0., 0.0010002));
    }

    #[test]
    fn an_unrelated_outside_handle_preserves_the_boundary_crossing() {
        let mut p = poly(0, (0.502, 0.001), (0.5, 0.005), (0.502, 0.009));
        // A slightly negative first handle is harmless here. The two
        // half-span hulls prove that the entire curve stays inside.
        p[1].x = -1e-5;
        let original = p.clone();
        let k = Kernel::default();
        let knots = [0., 1., 2.];
        let b = plane(1., 1., 0.01);
        fix_boundary_curves_bounded(&k, &mut p, &knots, &DOM, 0.01, 0.01, &b).unwrap();
        assert_eq!(p, original);
        // A clip into the widened V direction would put the end
        // below its directional cusp scale. A longer leg is safe.
        p[0].x = 1e-5;
        p[1].x = -0.01;
        let original = p.clone();
        let err = fix_boundary_curves_bounded(&k, &mut p, &knots, &DOM, TOL, 0.01, &b).unwrap_err();
        assert_eq!(
            err.intersect_failure(),
            Some(&IntersectFailure::UvPolygonNotInDomain)
        );
        assert_eq!(p, original);
        p[0].y = 0.85;
        let b = plane(1., 1., 0.01);
        fix_boundary_curves_bounded(&k, &mut p, &knots, &DOM, TOL, 0.01, &b).unwrap();
        assert_eq!(p[1].x, 0.);
        assert_eq!((p[2].y, p[4].y), (0.001, 0.009));
    }

    #[test]
    fn snapping_one_axis_preserves_the_tangent_on_the_other() {
        let mut p = poly(0, (0.2, 0.004), (0., 0.005), (0.3, 0.006));
        let original = p.clone();
        assert!(!fix_boundary_curves(&mut p, &DOM, 0.01, 0.01).unwrap());
        assert_eq!(original, p);
        p[1].x = 0.;
        p[5].x = 0.;
        assert!(fix_boundary_curves(&mut p, &DOM, 0.01, 0.01).expect("corner"));
        // The knot touches U exactly. After snapping U, flattening V too
        // would collapse both handles onto the knot.
        assert_eq!((p[2].x, p[4].x), (0., 0.));
        assert_eq!((p[2].y, p[4].y), (0.004, 0.006));
    }

    /// An interior knot strictly inside the domain whose traced neighbours stay inside the
    /// domain strictly on opposite sides (an oblique monotone departure or arrival within
    /// `uv_tol` of a boundary) is never flattened where doing so would induce a cusp-scale
    /// bend, even when the budget would cover upstream's flatten; a gentle isoline with tiny
    /// monotone drift and a boundary turn at the same knot still flatten as upstream.
    #[test]
    fn a_monotone_in_domain_crossing_is_not_flattened() {
        for side in 0..4 {
            // Short oblique crossing whose flattened curvature radius is well below 2e-4:
            // knot at 2e-7 inside the boundary, neighbours at 0.0 and 4e-7, along step 1e-6.
            let b = plane(1.0, 1.0, 1e-2);
            let mut p = poly(side, (0.5 - 1e-6, 0.0), (0.5, 2e-7), (0.5 + 1e-6, 4e-7));
            let traced = p.clone();
            let mut unbounded = p.clone();
            assert!(
                !fix_boundary_curves(&mut unbounded, &DOM, TOL, TOL).expect("unbounded"),
                "side {side}: the crossing must report no move"
            );
            assert_eq!(unbounded, traced, "side {side}: unbounded crossing");
            let _ = fix(&mut p, &[0.0, 1.0, 2.0], &b);
            assert_eq!(
                p, traced,
                "side {side}: bounded fix-up must preserve a cusp-scale monotone crossing"
            );
            assert!(!b.refused(), "side {side}");

            // A corner at the knot: the previous side runs along the boundary (its neighbour
            // already on the knot's coordinate, as a span arriving along it is zeroed across
            // it) and the next side leaves it with the same cusp-scale crossing. Upstream
            // flattens the leaving side, and so does the fix-up on an even surface; where the
            // surface is 24 times faster across the boundary than along it (the UV tolerance
            // along 24 times the one across, T-5017's shell) the corner stays as traced.
            let corner_poly = || poly(side, (0.5 - 1e-6, 2e-7), (0.5, 2e-7), (0.5 + 1e-6, 4e-7));
            let corner_traced = corner_poly();
            let mut corner_up = corner_poly();
            assert!(fix_boundary_curves(&mut corner_up, &DOM, TOL, TOL).expect("upstream"));
            assert_ne!(
                corner_up, corner_traced,
                "side {side}: upstream flattens the leaving side"
            );
            let b_even = plane(1.0, 1.0, 1e-2);
            let mut even = corner_poly();
            let _ = fix(&mut even, &[0.0, 1.0, 2.0], &b_even);
            assert_eq!(
                even, corner_up,
                "side {side}: on an even surface the corner flattens as upstream"
            );
            let (tol_x, tol_y) = if side < 2 {
                (24.0 * TOL, TOL)
            } else {
                (TOL, 24.0 * TOL)
            };
            let b_corner = plane(1.0, 1.0, 1e-2);
            let mut corner = corner_poly();
            let _ = fix_boundary_curves_bounded(
                &Kernel::default(),
                &mut corner,
                &[0.0, 1.0, 2.0],
                &DOM,
                tol_x,
                tol_y,
                &b_corner,
            )
            .expect("fix");
            assert_eq!(
                corner, corner_traced,
                "side {side}: the leaving side of a corner keeps its crossing"
            );
            assert!(!b_corner.refused(), "side {side}");

            // Gentle isoline with tiny monotone drift (large flattened curvature radius):
            // still flattened as upstream.
            let b_iso = plane(1.0, 1.0, 1e-2);
            let mut iso: Vec<Point3> = [
                (0.1, 0.0),
                (0.25, 0.0),
                (0.4, 1e-12),
                (0.5, 2e-12),
                (0.6, 3e-12),
                (0.75, 4e-12),
                (0.9, 4e-12),
            ]
            .iter()
            .map(|&(x, y)| map(side, x, y))
            .collect();
            let mut iso_up = iso.clone();
            assert!(fix_boundary_curves(&mut iso_up, &DOM, TOL, TOL).expect("upstream"));
            assert!(fix(&mut iso, &[0.0, 1.0, 2.0], &b_iso));
            assert_eq!(
                iso, iso_up,
                "side {side}: gentle monotone isoline still flattens"
            );

            // At the boundary itself the crossing must stay on the face.
            let mut contact = poly(side, (0.5 - 1e-6, -2e-7), (0.5, 0.0), (0.5 + 1e-6, 2e-7));
            assert!(fix_boundary_curves(&mut contact, &DOM, TOL, TOL).expect("contact"));
            for i in [2, 4] {
                assert_eq!(unmap(side, contact[i]).1, 0.0, "side {side} point {i}");
            }

            // Boundary turn (both neighbours on the same side of the knot): still flattened.
            let b_turn = plane(1.0, 1.0, 1e-2);
            let mut turn = poly(side, (0.45, 4e-7), (0.5, 2e-7), (0.55, 4e-7));
            let mut turn_up = turn.clone();
            assert!(fix_boundary_curves(&mut turn_up, &DOM, TOL, TOL).expect("upstream"));
            assert!(fix(&mut turn, &[0.0, 1.0, 2.0], &b_turn));
            assert_eq!(
                turn, turn_up,
                "side {side}: non-monotone turn still flattens"
            );
        }
    }

    /// The review's corner (`[0, 1]^2`, tolerances 0.01): `A = (-0.0003, -0.000199)` is
    /// outside u = 0 and v = 0 at `K = (0.0001, 0.000001)`, `B = (0.0005, 0.000201)`, slope
    /// 0.5 through K. The U pass shortened A onto u = 0 only, (0, -0.000049), and the V pass's
    /// cusp guard, judging it outside v = 0, let flattening put both handles on K's v: slope
    /// 0. Judged inside both coordinates, `K + 0.005 (A - K) = (0.000098, 0)` (a cusp-scale
    /// crossing), A is kept there on its own direction and B as traced; so is the same crossing
    /// moved along v = 0 to u = 0.5, A outside v only (the same guard, judging A as traced).
    /// Controls: K on v = 0 exactly flattens both handles onto it; a gentle crossing (A
    /// contained 0.001 along) flattens as upstream. Every row with U and V swapped or not,
    /// mirrored to each corner, and the curve reversed or not: unbounded, bounded within an
    /// ample budget (the same polygon, its bound counted), and refused past a small one.
    #[test]
    fn a_corner_handle_outside_both_coordinates_keeps_its_tangent() {
        type Uv = (f64, f64);
        fn run(p: &mut [Point3], b: &MoveBound) -> Result<bool> {
            let k = Kernel::default();
            fix_boundary_curves_bounded(&k, p, &[0.0, 1.0, 2.0], &DOM, 0.01, 0.01, b)
        }
        // (A, K, B, A kept, B kept, whether A keeps its direction), about the corner (0, 0)
        let rows: [(Uv, Uv, Uv, Uv, Uv, bool); 4] = [
            // the review's: A shortened into both coordinates along itself
            (
                (-0.0003, -0.000199),
                (0.0001, 0.000001),
                (0.0005, 0.000201),
                (0.000098, 0.0),
                (0.0005, 0.000201),
                true,
            ),
            // the same on v = 0 alone, away from u = 0
            (
                (0.4996, -0.000199),
                (0.5, 0.000001),
                (0.5004, 0.000201),
                (0.499998, 0.0),
                (0.5004, 0.000201),
                true,
            ),
            // control: an exact contact, both handles flattened onto v = 0
            (
                (-0.0003, -0.0002),
                (0.0001, 0.0),
                (0.0005, 0.0002),
                (0.0, 0.0),
                (0.0005, 0.0),
                false,
            ),
            // control: a gentle crossing, flattened as upstream
            (
                (-0.095, -0.000099),
                (0.005, 0.000001),
                (0.105, 0.000101),
                (0.0, 0.000001),
                (0.105, 0.000001),
                false,
            ),
        ];
        // frame bits: 1 swaps u and v, 2 mirrors u, 4 mirrors v, 8 reverses the curve
        let at = |f: u8, (x, y): Uv| {
            let (x, y) = if f & 1 == 0 { (x, y) } else { (y, x) };
            let x = if f & 2 == 0 { x } else { 1.0 - x };
            let y = if f & 4 == 0 { y } else { 1.0 - y };
            Point3::new(x, y, 0.0)
        };
        let inside = |c: f64| (0.0..=1.0).contains(&c);
        for (row, &(a, k, b, a_kept, b_kept, keeps)) in rows.iter().enumerate() {
            for f in 0..16_u8 {
                let case = format!("row {row} frame {f:04b}");
                let base = [(0.1, 0.3), (0.2, 0.2), a, k, b, (0.8, 0.2), (0.9, 0.3)];
                let mut traced: Vec<Point3> = base.iter().map(|&p| at(f, p)).collect();
                // where A and B are in the curve's order
                let (ia, ib) = if f & 8 == 0 {
                    (2, 4)
                } else {
                    traced.reverse();
                    (4, 2)
                };
                let k_pt = traced[3];
                if keeps {
                    // the guard holds the traced handles, A outside the domain, on each axis
                    for axis in [Axis::U, Axis::V] {
                        let h = [traced[1], traced[2], k_pt, traced[4], traced[5]];
                        assert!(flattening_would_cusp(h, axis, &DOM, (0.01, 0.01)), "{case}");
                    }
                }
                let mut up = traced.clone();
                let changed = fix_boundary_curves(&mut up, &DOM, 0.01, 0.01).expect("unbounded");
                assert!(changed, "{case}");
                for (i, kept) in [(ia, at(f, a_kept)), (ib, at(f, b_kept))] {
                    let q = up[i];
                    assert!(inside(q.x) && inside(q.y), "{case} {i}: {q:?}");
                    // on the boundary exactly where the row puts it there
                    for (got, want) in [(q.x, kept.x), (q.y, kept.y)] {
                        if want == 0.0 || want == 1.0 {
                            assert_eq!(got, want, "{case} {i}");
                        }
                    }
                    // the whole leg through K: the stored tangent there, direction and length
                    let (got, want) = (q - k_pt, kept - k_pt);
                    assert!(
                        (got - want).length() <= 1e-8 * want.length(),
                        "{case} {i}: {q:?} against {kept:?}"
                    );
                }
                let ample = plane(1.0, 1.0, 0.1);
                let mut p = traced.clone();
                assert!(run(&mut p, &ample).expect("bounded"), "{case}");
                assert_eq!(p, up, "{case}");
                assert!(!ample.refused(), "{case}");
                // a kept A moves (0.000398, 0.000199) in both rows: a span bound of 4/9 0.000597
                let spent = ample.spent();
                let counted = if keeps {
                    (2.65e-4..2.66e-4).contains(&spent)
                } else {
                    spent > 0.0 && spent <= 0.1
                };
                assert!(counted, "{case}: {spent}");
                let small = plane(1.0, 1.0, 1e-4);
                let mut p = traced;
                let e = run(&mut p, &small).unwrap_err();
                assert_eq!(
                    e.intersect_failure(),
                    Some(&IntersectFailure::MoveNotProved { budget: 1e-4 }),
                    "{case}"
                );
                assert!(small.refused(), "{case}");
            }
        }
    }

    #[test]
    fn a_knot_snap_alone_reports_a_boundary_change() {
        // Both handles lie to the right of the knot. Flattening
        // would reverse the tangent, so only the knot can move.
        let original = poly(0, (0.6, 0.1), (0.5, -0.02), (0.7, 0.2));
        let mut expected = original.clone();
        expected[3].y = 0.;
        let (mut plain, mut bounded) = (original.clone(), original);
        let a = fix_boundary_curves(&mut plain, &DOM, TOL, TOL).unwrap();
        let b = fix(&mut bounded, &[0., 1., 2.], &plane(1., 1., 1.));
        assert_eq!(plain, expected);
        assert_eq!(bounded, expected);
        assert!(a && b, "plain={a} bounded={b}");
    }

    #[test]
    fn exact_contact_does_not_project_both_handles_onto_the_same_ray() {
        for side in 0..4 {
            let traced = [
                (0.1, 0.2),
                (9.5e-7, 0.1),
                (8e-7, 3e-6),
                (9e-7, 0.),
                (8.5e-7, 3e-6),
                (9.5e-7, 0.1),
                (0.2, 0.2),
            ]
            .map(|(x, y)| map(side, x, y));
            let mut p = traced;
            let b = plane(1., 1., 1e-4);
            fix(&mut p, &[0., 1., 2.], &b);
            assert_eq!(p, traced, "side {side}");
            assert_eq!(b.spent(), 0.);
        }
    }

    #[test]
    fn a_one_sided_crossing_keeps_its_exact_contact() {
        for x in [9.5e-7, 1.1e-6] {
            let mut p = [
                (0.1, 0.2),
                (9.5e-7, 0.1),
                (9e-7, 1e-5),
                (9e-7, 0.),
                (x, 1e-5),
                (9.5e-7, 0.1),
                (0.2, 0.2),
            ]
            .map(|(x, y)| Point3::new(x, y, 0.));
            let mut limited = p;
            fix_boundary_curves_bounded(
                &Kernel::default(),
                &mut limited,
                &[0., 1., 2.],
                &DOM,
                1e-6,
                1e-5,
                &plane(1., 1., 1e-4),
            )
            .unwrap();
            fix_boundary_curves(&mut p, &DOM, 1e-6, 1e-5).unwrap();
            for p in [p, limited] {
                assert_ne!(p[2], p[3], "incoming tangent vanished: {p:?}");
                assert_ne!(p[4], p[3], "outgoing tangent vanished: {p:?}");
                assert_eq!(p[3].y, 0.);
            }
        }
    }

    #[test]
    fn restoring_a_crossing_keeps_the_exact_contact_on_the_other_axis() {
        for side in 0..4 {
            for reverse in [false, true] {
                let mut traced = [
                    (0.1, 0.2),
                    (9.5e-7, 0.1),
                    (8e-7, 3e-6),
                    (9e-7, 0.),
                    (1e-6, 3e-6),
                    (9.5e-7, 0.1),
                    (0.2, 0.2),
                ]
                .map(|(x, y)| map(side, x, y));
                if reverse {
                    traced.reverse();
                }
                let mut p = traced;
                let bound = plane(1., 1., 1e-4);
                assert!(fix(&mut p, &[0., 1., 2.], &bound));
                for i in [2, 4] {
                    assert_eq!(unmap(side, p[i]), (unmap(side, traced[i]).0, 0.));
                }
                let (cross, dot) = turn_through(p[2], p[3], p[4]);
                assert_eq!(cross, 0.);
                assert!(dot > 0.);
                let spent = bound.spent();
                assert!(spent > 0. && spent <= bound.budget);

                // At the intermediate budget only the first projection
                // would fit. It would leave both tangent legs on the same ray.
                for budget in [1e-6, 1e-10] {
                    let small = plane(1., 1., budget);
                    let mut p = traced;
                    fix(&mut p, &[0., 1., 2.], &small);
                    assert_eq!(p, traced);
                    assert_eq!(small.spent(), 0.);
                }
            }
        }
    }

    // The handle displacement is identical on each side. Only the other inner
    // control point changes the radius from 6.75e-5 to 1.35e-4.
    #[test]
    fn a_flattening_is_judged_by_the_radius_it_leaves_at_the_knot() {
        for side in 0..4 {
            let axis = if side < 2 { Axis::V } else { Axis::U };
            let ends = |far: f64| {
                [
                    (0.499_994, 9e-7 - far),
                    (0.499_997, 8e-7),
                    (0.5, 9e-7),
                    (0.500_003, 1e-6),
                    (0.500_006, 9e-7 + far),
                ]
                .map(|(x, y)| map(side, x, y))
            };
            let tol = (TOL, TOL);
            let bends = |far: f64| flattening_would_cusp(ends(far), axis, &DOM, tol);
            assert!(bends(2e-7), "side {side}");
            assert!(!bends(1e-7), "side {side}");
        }
    }

    /// The bounded rule's own pass judges a crossing as upstream's fix-up does. A knot at
    /// v = 1e-7 that turns back (its neighbours 9e-6 and `prev_v` above v = 0) is flattened by
    /// upstream's fix-up by more than the budget, 1e-6, so the rule replaces it and leaves that
    /// knot as it is. The crossing after it (as above, through K = (0.5, 9e-7)) has, as the
    /// previous span's other inner control point, that knot's neighbour: at 9e-6 it is 8.1e-6
    /// across from K, flattening would leave a radius of 1.7e-6 at K, and the crossing is kept (a
    /// check of the rule's guard: that span is tight at K as traced). Control: with it and the
    /// next span's point 1e-7 across from K, the radius left is 1.35e-4 and both neighbours are
    /// flattened onto K's v.
    #[test]
    fn the_bounded_rule_keeps_a_crossing_its_flattening_would_bend() {
        let polygon = |prev_v: f64, next_v: f64| -> Vec<Point3> {
            [
                (0.3, 0.2),
                (0.3, 0.1),
                (0.35, 9e-6),
                (0.4, 1e-7),
                (0.45, prev_v),
                (0.499_997, 8e-7),
                (0.5, 9e-7),
                (0.500_003, 1e-6),
                (0.500_006, next_v),
                (0.500_009, 1.2e-6),
            ]
            .iter()
            .map(|&(u, v)| Point3::new(u, v, 0.0))
            .collect()
        };
        for (prev_v, next_v, kept) in [(9e-6, 1.1e-6, true), (8e-7, 1e-6, false)] {
            let traced = polygon(prev_v, next_v);
            let b = plane(1.0, 1.0, 1e-6);
            let mut p = traced.clone();
            assert!(fix(&mut p, &[0.0, 1.0, 2.0, 3.0], &b), "{kept}");
            assert!(!b.refused(), "{kept}");
            // the knot that turns back is left as traced
            assert_eq!(p[..5], traced[..5], "{kept}");
            for i in [5, 7] {
                let v = if kept { traced[i].y } else { 9e-7 };
                assert!((p[i].y - v).abs() <= 1e-15, "{kept} {i}: {:?}", p[i]);
                assert_eq!(p[i].x, traced[i].x, "{kept} {i}");
            }
        }
    }

    #[test]
    fn a_later_flattening_cannot_leave_a_cusp_at_the_previous_knot() {
        for y in [9e-7, 6e-7] {
            let traced = [
                (0.25, 1e-6),
                (0.35, 9e-7),
                (0.399_997, 8e-7),
                (0.4, 9e-7),
                (0.400_003, 1e-6),
                (0.45, 9e-7),
                (0.5, y),
                (0.55, 3e-7),
                (0.6, 2e-7),
                (0.65, 1e-7),
            ]
            .map(|(x, y)| Point3::new(x, y, 0.0));
            for reverse in [false, true] {
                // A distant knot with handles farther than the budget forces
                // the bounded pass to make its own interior decisions.
                for budget in [None, Some(1e-5), Some(1e-6)] {
                    let mut p = traced.to_vec();
                    p.extend([
                        Point3::new(0.7, 9e-6, 0.0),
                        Point3::new(0.75, 0.01, 0.0),
                        Point3::new(0.8, 0.02, 0.0),
                    ]);
                    if reverse {
                        p.reverse();
                    }
                    if let Some(budget) = budget {
                        let bound = plane(1.0, 1.0, budget);
                        assert!(fix(&mut p, &[0.0, 1.0, 2.0, 3.0, 4.0], &bound));
                        assert!(!bound.refused());
                    } else {
                        assert!(fix_boundary_curves(&mut p, &DOM, TOL, TOL).unwrap());
                    }
                    if reverse {
                        p.reverse();
                    }
                    assert_eq!(p[5].y, y);
                    assert_eq!(p[10].y == 9e-6, budget == Some(1e-6));
                    if y == 9e-7 {
                        assert_eq!(p[4].y, p[3].y);
                    } else {
                        assert_eq!(p[2..=4], traced[2..=4]);
                    }
                }
            }
        }
    }

    #[test]
    fn spacing_cannot_create_a_cusp_at_the_edited_knot() {
        // The last span needs clipping. Re-aiming the first incoming
        // handle would reduce its end radius from 7.2e-4 to 1.7e-6,
        // or tighten an existing bend from 5.2e-6 to 1.6e-10.
        for (dx, y) in [(0.001, 0.01), (0.00001, 0.001)] {
            let mut original = [
                (0.1, 0.9),
                (0.2, 0.9),
                (0.5 - dx, y),
                (0.5, 5e-7),
                (0.5 + dx, 9e-7),
                (0.7, 0.2),
                (0.9, 0.5),
                (0.95, 0.5),
                (1.006, 0.5),
                (0.99999, 0.5),
            ]
            .map(|(x, y)| map(0, x, y));
            for reverse in [false, true] {
                let mut p = original;
                let bound = plane(1., 1., 0.01);
                assert!(fix(&mut p, &[0., 1., 2., 3.], &bound));
                let (edit, clip) = if reverse { (7, 1) } else { (2, 8) };
                assert_eq!(p[clip].x, 1.);
                assert_eq!(p[edit], original[edit]);
                original.reverse();
            }
        }
    }

    /// The outside first handle forces the bounded rule. At K2 (v = 6e-7) the cheaper spacing
    /// edit moves its previous handle from v = 9e-7 to 6.5e-7: the far inner control point of
    /// the span that leaves K1 flat (its handle, as traced, on K1's v, 3e-6 along). That
    /// would bend it at K1 with a radius of 3 (3e-6)² / (2 2.5e-7) = 5.4e-5, under the cusp
    /// scale of 1e-4, and K1's handles never moved, so no recheck could restore them. The
    /// edit is not made: the span leaves K1 as traced.
    #[test]
    fn a_spacing_edit_does_not_bend_the_flat_far_end_of_its_span() {
        for (d, v) in [(3e-6, 9e-7), (1e-6, 8.5e-7)] {
            let mut traced = [
                (1.0 / 65536.0, 0.25),
                (-1.0 / 128.0, 0.25),
                (0.4 - d, 9e-7),
                (0.4, 9e-7),
                (0.4 + d, 9e-7),
                (0.499_999_9, v),
                (0.5, 6e-7),
                (0.500_000_1, 5e-7),
                (0.65, 0.25),
                (0.8, 0.25),
            ]
            .map(|(x, y)| Point3::new(x, y, 0.0));
            // A horizontal clip to length 1/65536 would already
            // create an unsafe terminal bend. Give that leg room
            // while keeping the same compulsory clip.
            refuses_shortening(traced.to_vec());
            traced[0].y = 0.85;
            let mut p = traced;
            let b = plane(1.0, 1.0, 0.01);
            assert!(fix(&mut p, &[0.0, 1.0, 2.0, 4.0], &b));
            assert!(!b.refused());
            assert_eq!(p[1].x, 0.0);
            assert_eq!(p[2..=5], traced[2..=5]);
            // Catch the same move during the final polygon check,
            // including the already tight flat end (3e-5 to 6e-6).
            let mut moved = p;
            moved[5].y = 6.5e-7;
            assert!(!valid_repair(None, &p, &moved, &DOM, (TOL, TOL)).unwrap());
        }
    }

    /// The cheaper spacing edit collapses the outgoing tangent. Moving the
    /// incoming handle instead is safe only when the far handle remains
    /// long enough after clipping. At x = 0.004025 that move would take
    /// the radius from just above the cusp scale to just below it.
    #[test]
    fn a_spacing_edit_does_not_collapse_a_tangent() {
        for (start, slope, rise, inside, expected_v) in [
            (1.0 / 65536.0, 0., 9., false, 8.),
            // The same short leg permits an edit that eases the bend.
            (1.0 / 65536.0, 0., 7., false, 10.),
            (0.004025, 0., 9., true, 8.),
            (0.006, 0., 9., true, 6.),
            // For an oblique leg at 0.00277 the radius would drop
            // from 1.035e-4 to 1.019e-4 across the directional cusp
            // scale (1.031e-4). At 0.0028 it stays above.
            (0.00277, 0.25, 9., true, 8.),
            (0.0028, 0.25, 9., true, 6.),
        ] {
            let expected_v = expected_v / 1024.;
            let mut traced = [
                (start, 0.25),
                (-1.0 / 128.0, 0.25 + start * slope),
                (31.0 / 64.0, 1.0 / 128.0),
                (0.5, 1.0 / 128.0),
                (0.5, rise / 1024.0),
                (0.75, 0.25),
                (0.9, 0.25),
            ]
            .map(|(x, y)| Point3::new(x, y, 0.0));
            if !inside {
                refuses_shortening(traced.to_vec());
                traced[1].x = 0.;
            }
            let k = Kernel::default();
            let b = plane(1.0, 1.0, 0.01);
            let mut p = traced;
            fix_boundary_curves_bounded(&k, &mut p, &[0., 2., 3.], &DOM, 1e-6, 0.01, &b)
                .expect("fix");
            assert_eq!(p, traced);
            assert_ne!(p[4], p[3]);

            // A third span really leaves the domain, forcing the spacing
            // repair even when the first span can be proved inside.
            let mut p = traced.to_vec();
            p.extend(
                [(0.95, 0.25), (1.006, 0.25), (0.99999, 0.25)].map(|(x, y)| Point3::new(x, y, 0.)),
            );
            let b = plane(1.0, 1.0, 0.01);
            fix_boundary_curves_bounded(&k, &mut p, &[0., 2., 3., 4.], &DOM, 1e-6, 0.01, &b)
                .expect("fix");
            assert!(!b.refused());
            assert_eq!(p[8].x, 1.0);
            assert_eq!(p[1].x, 0.0);
            assert_eq!(p[3..7], traced[3..]);
            assert_ne!(p[4], p[3]);
            assert_eq!(
                p[2],
                Point3::new(31.0 / 64.0, expected_v, 0.0),
                "start={start} rise={rise}"
            );
        }
    }

    /// A surface of extrusion (and an offset of one) evaluates on its exact NURB net, so
    /// [`MoveBound::of`] bounds its boundary fix-ups and protects oblique crossings inside
    /// the tolerance band on uneven domains (tangency-labs/solidcraft#32149).
    #[test]
    fn a_surface_of_extrusion_and_its_offset_have_certified_bounds() {
        use crate::curve::curve::Curve;
        use crate::geom::axis2_placement::Axis2Placement;
        use crate::geom::vector3d::Vec3;
        use crate::nurbs::b_spline_curve::{BSplineCurve, NurbCircleParam};
        use crate::surface::offset_surface::OffsetSurface;
        use crate::surface::surf_of_extrusion::SurfOfExtrusion;

        let k = Kernel::default();
        let frame = Axis2Placement::new(Point3::ZERO, Vec3::X, Vec3::Y);
        let arc = BSplineCurve::create_circle_segment(
            3,
            &frame,
            8.0,
            0.0,
            90.0,
            NurbCircleParam::Quadratic,
        )
        .expect("quarter arc");
        let domain = Extent2d::from_bounds(0.0, 0.0, 1.0, 150.0);
        let mut extrusion =
            SurfOfExtrusion::new(&k, Curve::from(arc), Point3::ZERO, Vec3::Z, domain, false)
                .expect("extrusion");
        extrusion.make_nurb(&k).expect("nurb");
        let surface = Surface::from(extrusion);
        let dom = surface.natural_uv_domain_with_nurb(&k).expect("domain");

        let b = MoveBound::of(&k, &surface, 1e-3).expect("extrusion bound");
        let off =
            Surface::from(OffsetSurface::new(&k, -1.0, surface.clone(), false, 0).expect("offset"));
        assert!(MoveBound::of(&k, &off, 1e-3).is_some());

        // Short monotone crossing inside the u_min tolerance band (u in [0, 1], v in [0, 150],
        // so L_u ~ 12.6 vs L_v = 1 -> uv_tol_v / uv_tol_u ~ 6.8 >= UNEVEN_SURFACE_RATIO):
        // bounded fix-up must keep the crossing instead of flattening it into a cusp.
        let tol_u = 1e-5 / (12.6 + 1.0);
        let tol_v = 1e-5 / 2.0;
        let u0 = dom.min().x;
        let v_mid = 0.5 * (dom.min().y + dom.max().y);
        let mut p = vec![
            Point3::new(u0 + 0.01, v_mid - 1.0, 0.0),
            Point3::new(u0 + 0.005, v_mid - 0.5, 0.0),
            Point3::new(u0 + 4e-7, v_mid - 1e-4, 0.0),
            Point3::new(u0 + 2e-7, v_mid, 0.0),
            Point3::new(u0, v_mid + 1e-4, 0.0),
            Point3::new(u0, v_mid + 0.5, 0.0),
            Point3::new(u0, v_mid + 1.0, 0.0),
        ];
        let traced = p.clone();
        let _ = fix_boundary_curves_bounded(&k, &mut p, &[0.0, 1.0, 2.0], &dom, tol_u, tol_v, &b)
            .expect("bounded fix");
        assert_eq!(p, traced, "extrusion crossing must not flatten into a cusp");
        assert!(!b.refused());
    }

    /// #32903: analytic surfaces evaluated directly from their B-spline net (`Sphere`, `Torus`,
    /// `SurfOfRevolution`, `SurfOfExtrusion`) get a `MoveBound` from that net so boundary
    /// flattening cannot pull a dropped UV trim past its tolerance budget.
    #[test]
    fn analytic_nurb_evaluated_surfaces_have_move_bounds() {
        use crate::curve::curve::Curve;
        use crate::curve::line::Line;
        use crate::geom::extent1d::Extent1d;
        use crate::math::Vec3;
        use crate::surface::sphere::{Sphere, SphereOptions};
        use crate::surface::surf_of_extrusion::SurfOfExtrusion;
        use crate::surface::surf_of_revolution::SurfOfRevolution;
        use crate::surface::torus::{Torus, TorusOptions};

        let k = Kernel::default();
        let sphere = Surface::from(
            Sphere::new(
                &k,
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Extent2d::from_bounds(0.0, -90.0, 360.0, 90.0),
                10.0,
                SphereOptions::default(),
            )
            .expect("sphere"),
        );
        let sb = MoveBound::of(&k, &sphere, 2e-5).expect("sphere bound");
        let sdom = sphere.natural_uv_domain_with_nurb(&k).expect("sphere dom");
        // Bound holds across interior knots and right up to the poles (order = 1 never divides by |N|).
        let (lu, lv) = sb
            .speed_over([sdom.u_min(), sdom.u_max()], [sdom.v_min(), sdom.v_max()])
            .expect("sphere speed");
        assert!(lu.is_finite() && lu > 0.0 && lv.is_finite() && lv > 0.0);

        let torus = Surface::from(
            Torus::new(
                &k,
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Extent2d::from_bounds(0.0, 0.0, 360.0, 360.0),
                10.0,
                3.0,
                TorusOptions::default(),
            )
            .expect("torus"),
        );
        assert!(MoveBound::of(&k, &torus, 2e-5).is_some());

        let gen_line = Curve::from(Line::bounded(
            Point3::new(5.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            &Extent1d::from_min_max(0.0, 4.0),
            &crate::curve::line::BoundedLineOptions::default(),
        ));
        let rev = Surface::from(
            SurfOfRevolution::new(
                &k,
                gen_line.clone(),
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Extent2d::from_bounds(0.0, 0.0, 180.0, 4.0),
                false,
            )
            .expect("revolution"),
        );
        assert!(MoveBound::of(&k, &rev, 2e-5).is_some());

        let ext = Surface::from(
            SurfOfExtrusion::new(
                &k,
                gen_line,
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Extent2d::from_bounds(0.0, 0.0, 4.0, 3.0),
                false,
            )
            .expect("extrusion"),
        );
        assert!(MoveBound::of(&k, &ext, 2e-5).is_some());
    }

    /// Near a sphere pole where `|S_u|` varies sharply along the span and an interior control
    /// point leaves the domain, de Casteljau bisection in `span_bound_within` certifies the
    /// clamped move within a tight budget that the single-box `span_bound` overestimates, while
    /// still refusing a budget below the true 3D move.
    #[test]
    fn near_pole_sphere_clamp_is_certified_by_span_bisection() {
        use crate::math::Vec3;
        use crate::surface::sphere::{Sphere, SphereOptions};

        let k = Kernel::default();
        let sphere = Surface::from(
            Sphere::new(
                &k,
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Extent2d::from_bounds(0.0, -90.0, 360.0, 90.0),
                5.4,
                SphereOptions::default(),
            )
            .expect("sphere"),
        );
        let bound = MoveBound::of(&k, &sphere, 5.5e-6).expect("sphere bound");
        let dom = Extent2d::from_bounds(0.0, 0.99418644, 0.0001463895, 0.99994048);
        let old = [
            Point3::new(0.0, 0.999940475, 0.0),
            Point3::new(0.000488319, 0.999772662, 0.0),
            Point3::new(0.000140881, 0.999604898, 0.0),
            Point3::new(0.000141361, 0.999437184, 0.0),
        ];
        let mut new = old;
        new[1].x = dom.u_max();

        // Single-box bound overestimates the move above budget (5.5e-6).
        let coarse = bound.span_bound(old, new, &dom).expect("coarse bound");
        assert!(coarse > 5.5e-6, "expected coarse > 5.5e-6, got {coarse:e}");

        // Bisection certifies the true clamped move well inside budget.
        let tight = bound
            .span_bound_within(&k, old, new, &dom, 5.5e-6)
            .expect("no error")
            .expect("certified within 5.5e-6");
        assert!(tight <= 5.5e-6 && tight > 0.0, "tight = {tight:e}");

        // Still refuses a budget smaller than the actual 3D move at t = 0.125.
        let eval_cubic = |pts: [Point3; 4], t: f64| {
            let s = 1.0 - t;
            let b = [s * s * s, 3.0 * s * s * t, 3.0 * s * t * t, t * t * t];
            let x = b[0] * pts[0].x + b[1] * pts[1].x + b[2] * pts[2].x + b[3] * pts[3].x;
            let y = b[0] * pts[0].y + b[1] * pts[1].y + b[2] * pts[2].y + b[3] * pts[3].y;
            (x, y)
        };
        let (ox, oy) = eval_cubic(old, 0.125);
        let (nx, ny) = eval_cubic(new, 0.125);
        let p_old = sphere
            .evaluate_point(
                &k,
                crate::geom::vector2d::Point2::new(
                    ox.clamp(dom.u_min(), dom.u_max()),
                    oy.clamp(dom.v_min(), dom.v_max()),
                ),
            )
            .expect("eval old");
        let p_new = sphere
            .evaluate_point(&k, crate::geom::vector2d::Point2::new(nx, ny))
            .expect("eval new");
        let actual = p_old.distance(p_new);
        assert!(
            tight >= actual,
            "certified bound {tight:e} must be >= actual move {actual:e}"
        );
        assert!(
            bound
                .span_bound_within(&k, old, new, &dom, actual * 0.5)
                .expect("no error")
                .is_none(),
            "must refuse budget below actual move {actual:e}"
        );
    }
}
