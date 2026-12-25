// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::curve_on_surfaces` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::curve_on_surfaces::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_section::certificate::{curve_derivs_over, NurbsCurve};
use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignored, Result};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::mass::enclosure::partials_over;
use crate::math::Point3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::CPoint;
use crate::query::api_queries::surface_closest_point;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;

pub mod analytic;

use analytic::{on_analytic, Analytic, Path};

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::math::det;
    use crate::nurbs::b_spline_surface::p1::BSplineSurface;

    /// The plane z = `z` over `[0, 10]^2` as a bilinear B-spline in `[0, 1]^2`.
    fn plane(z: f64) -> Surface {
        let pw = vec![
            vec![
                CPoint::new(0.0, 0.0, z, 1.0),
                CPoint::new(0.0, 10.0, z, 1.0),
            ],
            vec![
                CPoint::new(10.0, 0.0, z, 1.0),
                CPoint::new(10.0, 10.0, z, 1.0),
            ],
        ];
        Surface::from(
            BSplineSurface::from_data(1, 1, 1, 1, 3, 3, &pw, &[0., 0., 1., 1.], &[0., 0., 1., 1.])
                .expect("plane"),
        )
    }

    /// A cubic arc in z = `z` from (1, 1) to (9, 9), bulging to y = 6 at its middle.
    fn arc(z: f64) -> Curve {
        let pts = [
            CPoint::new(1.0, 1.0, z, 1.0),
            CPoint::new(3.0, 6.0, z, 1.0),
            CPoint::new(7.0, 9.0, z, 1.0),
            CPoint::new(9.0, 9.0, z, 1.0),
        ];
        Curve::from(
            BSplineCurve::from_data(3, 3, 7, 3, &pts, &[0., 0., 0., 0., 1., 1., 1., 1.])
                .expect("arc"),
        )
    }

    /// A crease crossing whose `t` rounds onto the segment's end (#21301: the tilted
    /// cylinder's exact ellipse ends its quarter at `t = 1.25000000772715891`, where its
    /// foot `u = 0.5` lies one ulp below the net's crease line `0.5000000000000001`): the
    /// end's point moves onto the line and no piece of no length is left. Before, the cut
    /// at `t = b` left one that no halving could prove.
    #[test]
    fn a_crease_crossing_that_rounds_onto_the_end_moves_the_end() {
        let l = 0.500_000_000_000_000_1;
        let lines = (vec![l], Vec::new());
        // the last of the probe's halvings toward the knot, and its two feet
        let (a, b) = (1.250_000_007_727_144_7, 1.250_000_007_727_158_9);
        let (wa, wb) = (
            Point2::new(0.500_000_000_000_014_2, 0.202_352_441_727_733_23),
            Point2::new(0.5, 0.202_352_441_727_736_6),
        );
        let lam = (l - wa.x) / (wb.x - wa.x);
        assert!(lam < 1.0 && a + lam * (b - a) == b, "the case: lam {lam}");
        let nodes = cut_at_creases(&lines, a, b, wa, wb);
        assert_eq!(nodes.len(), 2, "{nodes:?}");
        assert_eq!(nodes[0], (a, wa));
        assert_eq!(nodes[1], (b, Point2::new(l, wb.y)));
        assert!(in_one_patch(&lines, nodes[0].1, nodes[1].1));
        // the mirror case at the start
        let (a, b) = (1.0, 1.0 + det::powi(2f64, -40));
        let (wa, wb) = (Point2::new(0.5, 0.2), Point2::new(0.508, 0.2));
        let lam = (l - wa.x) / (wb.x - wa.x);
        assert!(lam > 0.0 && a + lam * (b - a) == a, "the case: lam {lam}");
        let nodes = cut_at_creases(&lines, a, b, wa, wb);
        assert_eq!(nodes.len(), 2, "{nodes:?}");
        assert_eq!(nodes[0], (a, Point2::new(l, wa.y)));
        assert_eq!(nodes[1], (b, wb));
        // a crossing inside the segment is still cut there
        let nodes = cut_at_creases(
            &lines,
            0.0,
            1.0,
            Point2::new(0.4, 0.2),
            Point2::new(0.6, 0.2),
        );
        assert_eq!(nodes.len(), 3, "{nodes:?}");
        assert!(nodes[0].0 < nodes[1].0 && nodes[1].0 < nodes[2].0);
        assert_eq!(nodes[1].1.x, l);
    }

    #[test]
    fn a_curve_in_both_planes_is_proved_and_one_off_them_is_not() {
        let k = Kernel::default();
        let (a, b) = (plane(0.0), plane(0.0));
        let ivl = Extent1d::from_min_max(0.0, 1.0);
        assert!(curve_on_surfaces(&k, &arc(0.0), ivl, [&a, &b], 1e-6).expect("check"));
        // 1e-3 off one of them
        let c = plane(1e-3);
        assert!(!curve_on_surfaces(&k, &arc(0.0), ivl, [&a, &c], 1e-6).expect("check"));
        // within a looser distance it is proved again
        assert!(curve_on_surfaces(&k, &arc(0.0), ivl, [&a, &c], 2e-3).expect("check"));
    }

    /// The two nets' checks worked out side by side give what the checks one after the
    /// other give (a kernel whose cancel token counts its polls works alone), proved or not.
    #[test]
    fn nets_checked_side_by_side_answer_as_one_after_the_other() {
        let beside = Kernel::default();
        let mut alone = Kernel::default();
        alone.set_cancel_token(crate::kernel::CancelToken::after_polls(u64::MAX));
        assert!(solidcore_kernel::works_alone(&alone));
        let ivl = Extent1d::from_min_max(0.0, 1.0);
        let (a, c) = (plane(0.0), plane(1e-3));
        for (s, tol) in [(&a, 1e-6), (&c, 1e-6), (&c, 2e-3), (&c, 9e-4)] {
            for curve in [arc(0.0), arc(5e-4)] {
                let one = curve_on_surfaces(&alone, &curve, ivl, [&a, s], tol).expect("alone");
                let two = curve_on_surfaces(&beside, &curve, ivl, [&a, s], tol).expect("beside");
                assert_eq!(one, two, "tol {tol}");
                let one = curve_on_surfaces(&alone, &curve, ivl, [s, &a], tol).expect("alone");
                let two = curve_on_surfaces(&beside, &curve, ivl, [s, &a], tol).expect("beside");
                assert_eq!(one, two, "tol {tol}, swapped");
            }
        }
    }

    /// A line on a net is checked by its rounded segment.
    #[test]
    fn a_line_on_a_net_is_proved_and_one_off_it_is_not() {
        use crate::curve::line::Line;
        let k = Kernel::default();
        let line = |z: f64| {
            let l = Line::create_line_segment(
                3,
                Point3::new(1.0, 2.0, z),
                Point3::new(8.0, 9.0, z),
                None,
            )
            .expect("line");
            let c = Curve::from(l);
            let ivl = c.natural_interval();
            (c, ivl)
        };
        let a = plane(0.0);
        let (l, ivl) = line(0.0);
        assert!(curve_on_surfaces(&k, &l, ivl, [&a, &a], 1e-6).expect("check"));
        let (l, ivl) = line(1e-3);
        assert!(!curve_on_surfaces(&k, &l, ivl, [&a, &a], 1e-6).expect("check"));
    }

    /// A bilinear net folded along u = 1/2 (z = 0 for x <= 5, z = x - 5 beyond), and a
    /// polyline on it crossing the fold at (5, 5, 0), its knot there (the parameter where
    /// its segments meet).
    fn folded_and_polyline(off: f64) -> (Surface, Curve) {
        let pw = vec![
            vec![
                CPoint::new(0.0, 0.0, 0.0, 1.0),
                CPoint::new(0.0, 10.0, 0.0, 1.0),
            ],
            vec![
                CPoint::new(5.0, 0.0, 0.0, 1.0),
                CPoint::new(5.0, 10.0, 0.0, 1.0),
            ],
            vec![
                CPoint::new(10.0, 0.0, 5.0, 1.0),
                CPoint::new(10.0, 10.0, 5.0, 1.0),
            ],
        ];
        let s = Surface::from(
            BSplineSurface::from_data(
                2,
                1,
                1,
                1,
                4,
                3,
                &pw,
                &[0., 0., 0.5, 1., 1.],
                &[0., 0., 1., 1.],
            )
            .expect("folded"),
        );
        let pts = [
            CPoint::new(1.0, 3.0, 0.0, 1.0),
            CPoint::new(5.0, 5.0, off, 1.0),
            CPoint::new(9.0, 7.0, 4.0, 1.0),
        ];
        let c = Curve::from(
            BSplineCurve::from_data(3, 2, 4, 1, &pts, &[0., 0., 0.5, 1., 1.]).expect("polyline"),
        );
        (s, c)
    }

    /// A curve crossing a crease of its net is checked piece by piece, cut where its
    /// parameter line crosses the crease: proved on the fold, not 1e-3 off it.
    #[test]
    fn a_curve_across_a_crease_is_checked_piece_by_piece() {
        let k = Kernel::default();
        let ivl = Extent1d::from_min_max(0.0, 1.0);
        let (s, c) = folded_and_polyline(0.0);
        assert!(curve_on_surfaces(&k, &c, ivl, [&s, &s], 1e-6).expect("check"));
        let (s, c) = folded_and_polyline(1e-3);
        assert!(!curve_on_surfaces(&k, &c, ivl, [&s, &s], 1e-6).expect("check"));
    }

    /// `bend_low` never exceeds `bend` on nets with constant second partials (a flat
    /// bilinear net, a twisted one, the tilted cylinder's plane under its rational arc), for
    /// parts of a segment `bend` saw, with arbitrary feet; on the flat net it is positive on
    /// most of them.
    #[test]
    fn the_inherited_bound_is_below_bend() {
        let bilinear = |z11: f64| {
            let mut pw = vec![0.0, 0.0, 0.0, 1.0, 0.0, 10.0, 0.0, 1.0, 10.0, 0.0, 0.0, 1.0];
            pw.extend_from_slice(&[10.0, 10.0, z11, 1.0]);
            Nurbs {
                p: 1,
                q: 1,
                nu: 2,
                nv: 2,
                u: vec![0.0, 0.0, 1.0, 1.0],
                v: vec![0.0, 0.0, 2.0, 2.0],
                pw,
            }
        };
        let data: serde_json::Value = serde_json::from_str(include_str!("../included/data/issue_15282_tilt_cyl_mate_pair.json"))
        .expect("fixture");
        let arc = NurbsCurve::of(match arc(0.0).kind() {
            CurveKind::BSpline(b) => b,
            _ => panic!("arc"),
        })
        .expect("arc");
        let cases: Vec<(NurbsCurve, Nurbs)> = vec![
            (arc.clone(), bilinear(0.0)),
            (arc, bilinear(3.0)),
            (
                fixture_curve(&data["new"]).0,
                fixture_net(&data["s"][1]["net"]).0,
            ),
        ];
        let mut seed = 0x2545_f491_4f6c_dd1d_u64;
        let mut unit = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        for (i, (cn, net)) in cases.into_iter().enumerate() {
            let twist = bilinear_twist(&net).expect("a bilinear net");
            let (t0, t1) = (cn.u[cn.p], cn.u[cn.n]);
            let (u0, u1, v0, v1) = (net.u[net.p], net.u[net.nu], net.v[net.q], net.v[net.nv]);
            let c = Checked { net, offset: None };
            let (mut evaluated, mut positive) = (0, 0);
            for _ in 0..200 {
                let (x, y) = (unit(), unit());
                let a = t0 + (t1 - t0) * x.min(y);
                let b = t0 + (t1 - t0) * x.max(y);
                let mut w = || Point2::new(u0 + (u1 - u0) * unit(), v0 + (v1 - v0) * unit());
                let mut seen = None;
                let _ = bend(&cn, &c, a, b, w(), w(), &mut seen);
                let parent = seen.expect("the curve's enclosure");
                for (p, q) in [(0.0, 0.5), (0.5, 1.0), (0.25, 0.5), (0.4, 0.65)] {
                    let (sa, sb) = (a + (b - a) * p, (a + (b - a) * q).min(b));
                    let Some((_, _, c2)) = bend_over([Some(parent), None], sa, sb) else {
                        panic!("case {i}: a part of the segment");
                    };
                    let (wa, wb) = (w(), w());
                    let low = bend_low(c2, twist, sa, sb, wa, wb);
                    if let Some(e) = bend(&cn, &c, sa, sb, wa, wb, &mut None) {
                        assert!(low <= e, "case {i}: low {low} over bend {e}");
                        evaluated += 1;
                        positive += usize::from(low > 0.0);
                    }
                }
            }
            assert_eq!(evaluated, 800, "case {i}");
            // on the flat net `g'' = C''`: positive wherever the arc's enclosure is
            assert!(i > 0 || positive > 400, "case {i}: {positive}");
        }
        // an interval not holding the segment gives nothing
        assert!(bend_over([Some((0.0, 1.0, 2.0)), None], 0.5, 1.5).is_none());
    }

    /// The curve of `{"p", "u", "pw"}` (homogeneous control points).
    fn fixture_curve(v: &serde_json::Value) -> (NurbsCurve, Curve) {
        let p = v["p"].as_u64().expect("p") as usize;
        let u: Vec<f64> = serde_json::from_value(v["u"].clone()).expect("u");
        let pw: Vec<f64> = serde_json::from_value(v["pw"].clone()).expect("pw");
        let pts: Vec<CPoint> = pw
            .chunks(4)
            .map(|c| CPoint::new(c[0], c[1], c[2], c[3]))
            .collect();
        let bs =
            BSplineCurve::from_data(3, pts.len() - 1, u.len() - 1, p, &pts, &u).expect("curve");
        (NurbsCurve::of(&bs).expect("nurbs"), Curve::from(bs))
    }

    /// The net of `{"p", "q", "nu", "nv", "u", "v", "pw"}` (u-major homogeneous points).
    fn fixture_net(v: &serde_json::Value) -> (Nurbs, Surface) {
        let n = |k: &str| v[k].as_u64().expect(k) as usize;
        let (p, q, nu, nv) = (n("p"), n("q"), n("nu"), n("nv"));
        let u: Vec<f64> = serde_json::from_value(v["u"].clone()).expect("u");
        let w: Vec<f64> = serde_json::from_value(v["v"].clone()).expect("v");
        let pw: Vec<f64> = serde_json::from_value(v["pw"].clone()).expect("pw");
        let rows: Vec<Vec<CPoint>> = (0..nu)
            .map(|i| {
                (0..nv)
                    .map(|j| {
                        let c = &pw[(i * nv + j) * 4..(i * nv + j) * 4 + 4];
                        CPoint::new(c[0], c[1], c[2], c[3])
                    })
                    .collect()
            })
            .collect();
        let bs = BSplineSurface::from_data(
            nu - 1,
            nv - 1,
            p,
            q,
            u.len() - 1,
            w.len() - 1,
            &rows,
            &u,
            &w,
        )
        .expect("net");
        (Nurbs::of(&bs).expect("nurbs"), Surface::from(bs))
    }

    /// A certified lower bound of the distance from the box `x` to the net over its whole
    /// knot domain: branch and bound over parameter boxes, each box's points enclosed
    /// ([`partials_over`]) and its distance bounded below ([`norm_down`]), a box cut in
    /// two along its longer side until its bound reaches `target` or 40 cuts.
    fn net_distance_lower_bound(net: &Nurbs, x: IV3, target: f64) -> f64 {
        let (u0, u1) = (net.u[net.p], net.u[net.nu]);
        let (v0, v1) = (net.v[net.q], net.v[net.nv]);
        let mut stack = vec![(Ivl::new(u0, u1), Ivl::new(v0, v1), 0u32)];
        let mut lb = f64::INFINITY;
        while let Some((u, v, depth)) = stack.pop() {
            let s = partials_over(net, u, v, 0)
                .expect("box")
                .expect("weights")
                .at(0, 0);
            let d = norm_down(sub(x, s));
            if d >= target || depth >= 40 {
                lb = lb.min(d);
                continue;
            }
            if u.hi - u.lo >= v.hi - v.lo {
                let m = 0.5 * (u.lo + u.hi);
                stack.push((Ivl::new(u.lo, m), v, depth + 1));
                stack.push((Ivl::new(m, u.hi), v, depth + 1));
            } else {
                let m = 0.5 * (v.lo + v.hi);
                stack.push((u, Ivl::new(v.lo, m), depth + 1));
                stack.push((u, Ivl::new(m, v.hi), depth + 1));
            }
        }
        lb
    }

    /// `pe_Fillet_tilt_cyl_on_box_f1_d0_out_ext` (goldens), the mated pair whose ends
    /// match: the old offset edge, the intersection and the two extended surfaces (a
    /// rational quadratic by linear net, the tilted cylinder's side, and a bilinear net),
    /// dumped once from the mate. The old edge's point at t = 126.32/34 is certified at
    /// least 0.3 from the bilinear net, 220 times its tolerance 1.34e-3: the old edge is not
    /// a mate of the two faces. The intersection is proved within the tolerance of both.
    #[test]
    fn tilt_cyl_old_offset_edge_is_off_its_plane_and_the_intersection_is_on_both() {
        let data: serde_json::Value = serde_json::from_str(include_str!("../included/data/issue_15282_tilt_cyl_mate_pair.json"))
        .expect("fixture");
        let tol = data["tol"].as_f64().expect("tol");
        let (old, _) = fixture_curve(&data["old"]);
        let (_, s1) = fixture_net(&data["s"][0]["net"]);
        let (net2, s2) = fixture_net(&data["s"][1]["net"]);
        let t = data["ivl"][1].as_f64().expect("ivl") / 34.0;
        let x = curve_derivs_over(&old, Ivl::from(t), 0, None).expect("point")[0];
        let lb = net_distance_lower_bound(&net2, x, 0.3);
        assert!(lb >= 0.3, "lower bound {lb}");
        assert!(lb > tol);
        let (_, new) = fixture_curve(&data["new"]);
        let ivl = Extent1d::from_min_max(
            data["new_ivl"][0].as_f64().expect("ivl"),
            data["new_ivl"][1].as_f64().expect("ivl"),
        );
        let k = Kernel::default();
        assert!(curve_on_surfaces(&k, &new, ivl, [&s1, &s2], tol).expect("check"));
    }

    pub mod analytic_kinds {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

        use super::super::*;
        use crate::curve::ellipse::{Ellipse, EllipseOptions};
        use crate::curve::line::Line;
        use crate::geom::axis2_placement::Axis2Placement;
        use crate::geom::vector2d::Vec2;
        use crate::math::det;
        use crate::math::Vec3;
        use crate::surface::cone::Cone;
        use crate::surface::plane::Plane;

        const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);
        const Y: Vec3 = Vec3::new(0.0, 1.0, 0.0);
        const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);

        /// The plane through `o` spanned by `x` and `y`, unit scales, over `[-100, 100]^2`.
        fn plane(o: Point3, x: Vec3, y: Vec3) -> Surface {
            let dom = Extent2d::from_bounds(-100.0, -100.0, 100.0, 100.0);
            Surface::from(Plane::new(o, x, y, Vec2::new(1.0, 1.0), &dom))
        }

        fn line(a: Point3, b: Point3) -> (Curve, Extent1d) {
            let c = Curve::from(Line::create_line_segment(3, a, b, None).expect("line"));
            let ivl = c.natural_interval();
            (c, ivl)
        }

        fn circle(k: &Kernel, center: Point3, r: f64) -> (Curve, Extent1d) {
            let e = Ellipse::new_circle(
                k,
                center,
                X,
                Y,
                Extent1d::from_min_max(0.0, 360.0),
                r,
                &EllipseOptions::default(),
            )
            .expect("circle");
            let c = Curve::from(e);
            let ivl = c.natural_interval();
            (c, ivl)
        }

        /// The cone about the z axis of radius `r` at z = 0 and semi-angle `deg`.
        fn cone(k: &Kernel, r: f64, deg: f64) -> Surface {
            Surface::from(
                Cone::new_unbounded(k, Point3::ZERO, X, Y, r, deg, false, false).expect("cone"),
            )
        }

        #[test]
        fn a_line_in_two_planes_is_proved_and_one_off_them_is_not() {
            let k = Kernel::default();
            let (a, b) = (
                plane(Point3::ZERO, X, Y),
                plane(Point3::new(5.0, 0.0, 0.0), Y, Z),
            );
            let (l, ivl) = line(Point3::new(5.0, 0.0, 0.0), Point3::new(5.0, 10.0, 0.0));
            assert!(curve_on_surfaces(&k, &l, ivl, [&a, &b], 1e-9).expect("check"));
            let (l, ivl) = line(Point3::new(5.0, 0.0, 1e-3), Point3::new(5.0, 10.0, 1e-3));
            assert!(!curve_on_surfaces(&k, &l, ivl, [&a, &b], 1e-6).expect("check"));
            assert!(curve_on_surfaces(&k, &l, ivl, [&a, &b], 2e-3).expect("check"));
        }

        /// `gen0732` (goldens, `offset.offset_geometry_creation`): the mated pair whose ends
        /// match, a line from (0, 0, 10) to (2, 0, 10) on the planes y = 0 and z = 10 over
        /// `[0, 10]^2`, its ends on both planes' domain edges (x = 0, and the plane
        /// coordinate 10 or 0 across). It is proved on both at its tolerance 1e-5, the
        /// rounding of its ends past the domain edges counted as the clamped point's move,
        /// so `MateEdges` keeps it as upstream does and the row does not move.
        #[test]
        fn gen0732s_line_on_two_bounded_planes_is_proved() {
            let k = Kernel::default();
            let dom = Extent2d::from_bounds(0.0, 0.0, 10.0, 10.0);
            let side = Surface::from(Plane::new(Point3::ZERO, X, Z, Vec2::new(1.0, 1.0), &dom));
            let top = Surface::from(Plane::new(
                Point3::new(0.0, 0.0, 10.0),
                X,
                Y,
                Vec2::new(1.0, 1.0),
                &dom,
            ));
            let (l, ivl) = line(Point3::new(0.0, 0.0, 10.0), Point3::new(2.0, 0.0, 10.0));
            assert!(curve_on_surfaces(&k, &l, ivl, [&side, &top], 1e-5).expect("check"));
        }

        /// A foot outside a bounded plane's domain is not proved.
        #[test]
        fn a_line_beyond_a_bounded_plane_is_not_proved() {
            let k = Kernel::default();
            let a = plane(Point3::ZERO, X, Y);
            let (l, ivl) = line(Point3::new(50.0, 0.0, 0.0), Point3::new(150.0, 0.0, 0.0));
            assert!(!curve_on_surfaces(&k, &l, ivl, [&a, &a], 1e-6).expect("check"));
        }

        /// A cross-section circle and a ruling of a cylinder are proved on it; a circle of
        /// radius 1e-3 more is not.
        #[test]
        fn a_cylinders_circle_and_ruling_are_proved_on_it() {
            let k = Kernel::default();
            let cyl = cone(&k, 5.0, 0.0);
            let top = plane(Point3::new(0.0, 0.0, 2.0), X, Y);
            let (c, ivl) = circle(&k, Point3::new(0.0, 0.0, 2.0), 5.0);
            assert!(curve_on_surfaces(&k, &c, ivl, [&cyl, &top], 1e-9).expect("check"));
            let (c, ivl) = circle(&k, Point3::new(0.0, 0.0, 2.0), 5.001);
            assert!(!curve_on_surfaces(&k, &c, ivl, [&cyl, &top], 1e-6).expect("check"));
            let side = plane(Point3::ZERO, X, Z);
            let (l, ivl) = line(Point3::new(5.0, 0.0, -3.0), Point3::new(5.0, 0.0, 7.0));
            assert!(curve_on_surfaces(&k, &l, ivl, [&cyl, &side], 1e-9).expect("check"));
        }

        /// The cylinder of radius 5 about the z axis, its frame's axes stored as given.
        fn cylinder_on_frame(k: &Kernel, x: Vec3, y: Vec3) -> Surface {
            let mut c =
                Cone::new_unbounded(k, Point3::ZERO, X, Y, 5.0, 0.0, false, false).expect("cone");
            c.rev.position = Axis2Placement::from_stored(Point3::ZERO, x, y);
            Surface::from(c)
        }

        /// solidcraft#36774: a cylinder whose frame is off orthonormal by the rounding of the
        /// points it was read from (5 to 1000 ulps) has its circle proved on it as one with an
        /// exact frame has, and a circle of radius 1e-3 more is still not proved. A limit of 4
        /// ulps proved nothing on such a cylinder.
        #[test]
        fn a_cylinders_circle_is_proved_whatever_the_rounding_of_its_frame() {
            let k = Kernel::default();
            for ulps in [0.0, 3.0, 5.0, 16.0, 1000.0] {
                let cyl = cylinder_on_frame(&k, X, Vec3::new(ulps * f64::EPSILON, 1.0, 0.0));
                let (c, ivl) = circle(&k, Point3::new(0.0, 0.0, 2.0), 5.0);
                assert!(
                    curve_on_surfaces(&k, &c, ivl, [&cyl, &cyl], 1e-9).expect("check"),
                    "{ulps} ulps"
                );
                let (c, ivl) = circle(&k, Point3::new(0.0, 0.0, 2.0), 5.001);
                assert!(
                    !curve_on_surfaces(&k, &c, ivl, [&cyl, &cyl], 1e-6).expect("check"),
                    "{ulps} ulps"
                );
            }
        }

        /// A frame skewed by `s = 1e-4` (`X . Y = s`) makes the surface an ellipse in section:
        /// `|cos u X + sin u Y|^2 = 1 + s sin 2u`, so at `u = 45` degrees it lies about
        /// `5 s / 2 = 2.5e-4` off the circle of radius 5. The allowance counts that: the circle
        /// is not proved within 1e-4, and is within 1e-1. A frame off by more than the
        /// allowance's derivation holds for (1e-3) proves nothing at any distance.
        #[test]
        fn a_skewed_cylinder_frame_is_counted_and_refused_past_the_derivations_limit() {
            let k = Kernel::default();
            let (c, ivl) = circle(&k, Point3::new(0.0, 0.0, 2.0), 5.0);
            let cyl = cylinder_on_frame(&k, X, Vec3::new(1e-4, 1.0, 0.0));
            assert!(!curve_on_surfaces(&k, &c, ivl, [&cyl, &cyl], 1e-4).expect("check"));
            assert!(curve_on_surfaces(&k, &c, ivl, [&cyl, &cyl], 1e-1).expect("check"));
            let cyl = cylinder_on_frame(&k, X, Vec3::new(2e-3, 1.0, 0.0));
            assert!(!curve_on_surfaces(&k, &c, ivl, [&cyl, &cyl], 1.0).expect("check"));
        }

        /// A cone of slope `T = 1e6` over heights `[0, 1]`, its frame's `X` and `Y` 1.0001 long:
        /// every point of it is at least `1.0001 (1e6 + 1) = 1000101` from the axis. A line of
        /// length 0.2 at height -1, 1 to 1.005 from the axis, is within 0.005 of the cone
        /// continued there and at least 1000099 from the cone itself, so it is not proved within
        /// 1000050. An allowance for the clamped height that took `X` and `Y` as unit long
        /// gave 1000001 and proved it.
        #[test]
        fn a_line_below_a_stretched_cone_counts_the_stretch() {
            let k = Kernel::default();
            let r0 = 1e6 + 1.0;
            let mut c = Cone::new_bounded(
                Point3::ZERO,
                X,
                Y,
                r0,
                r0 + 1e6,
                0.0,
                360.0,
                1.0,
                false,
                false,
                false,
            );
            c.rev.position = Axis2Placement::from_stored(
                Point3::ZERO,
                Vec3::new(1.0001, 0.0, 0.0),
                Vec3::new(0.0, 1.0001, 0.0),
            );
            let cone = Surface::from(c);
            let (l, ivl) = line(Point3::new(1.0, -0.1, -1.0), Point3::new(1.0, 0.1, -1.0));
            assert!(!curve_on_surfaces(&k, &l, ivl, [&cone, &cone], 1_000_050.0).expect("check"));
            assert!(curve_on_surfaces(&k, &l, ivl, [&cone, &cone], 1_000_300.0).expect("check"));
        }

        /// The circle at height 4 of a cone of semi-angle 30 degrees has radius
        /// `2 + 4 tan 30`.
        #[test]
        fn a_cones_circle_is_proved_on_it() {
            let k = Kernel::default();
            let c30 = cone(&k, 2.0, 30.0);
            let top = plane(Point3::new(0.0, 0.0, 4.0), X, Y);
            let r = 2.0 + 4.0 * det::tan((30.0f64).to_radians());
            let (c, ivl) = circle(&k, Point3::new(0.0, 0.0, 4.0), r);
            assert!(curve_on_surfaces(&k, &c, ivl, [&c30, &top], 1e-9).expect("check"));
            let (c, ivl) = circle(&k, Point3::new(0.0, 0.0, 4.0), r + 1e-3);
            assert!(!curve_on_surfaces(&k, &c, ivl, [&c30, &top], 1e-6).expect("check"));
        }

        /// A circle about a cylinder's axis is not proved: the axis is where the distance
        /// is not smooth.
        #[test]
        fn a_curve_through_a_cylinders_axis_is_not_proved() {
            let k = Kernel::default();
            let cyl = cone(&k, 5.0, 0.0);
            let (l, ivl) = line(Point3::new(-5.0, 0.0, 0.0), Point3::new(5.0, 0.0, 0.0));
            assert!(!curve_on_surfaces(&k, &l, ivl, [&cyl, &cyl], 1.0).expect("check"));
        }

        /// A plane holding a number that is not one proves nothing.
        #[test]
        fn a_plane_that_is_not_a_number_proves_nothing() {
            let k = Kernel::default();
            let a = plane(Point3::new(f64::NAN, 0.0, 0.0), X, Y);
            let (l, ivl) = line(Point3::new(5.0, 0.0, 0.0), Point3::new(5.0, 10.0, 0.0));
            assert!(!curve_on_surfaces(&k, &l, ivl, [&a, &a], 1.0).expect("check"));
        }
    }

    /// An offset of a net is checked through its normal: the arc in z = 0.5 lies on the
    /// plane offset by 0.5, not on it offset by 0.501.
    #[test]
    fn an_offset_surface_is_checked_through_its_normal() {
        use crate::surface::offset_surface::OffsetSurface;
        let k = Kernel::default();
        let off =
            |d: f64| Surface::from(OffsetSurface::new(&k, d, plane(0.0), true, 0).expect("offset"));
        let (a, b) = (off(0.5), off(0.501));
        let ivl = Extent1d::from_min_max(0.0, 1.0);
        assert!(curve_on_surfaces(&k, &arc(0.5), ivl, [&a, &a], 1e-6).expect("check"));
        assert!(!curve_on_surfaces(&k, &arc(0.5), ivl, [&a, &b], 1e-6).expect("check"));
    }

    /// A biquadratic bump over `[0, 1]^2` and its iso-curve u = 1/2, a quadratic B-spline
    /// lying on it exactly (control points the rows' 1/4, 1/2, 1/4 blend).
    fn bump_and_iso() -> (Surface, Curve) {
        let z = [[0.0, 0.3, 0.0], [0.4, 1.0, 0.2], [0.0, 0.5, 0.1]];
        let p = |i: usize, j: usize| {
            [
                i as f64 * 5.0,
                j as f64 * 4.0,
                z.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0.0) * 3.0,
            ]
        };
        let pw: Vec<Vec<CPoint>> = (0..3)
            .map(|i| {
                (0..3)
                    .map(|j| {
                        let q = p(i, j);
                        CPoint::new(q[0], q[1], q[2], 1.0)
                    })
                    .collect()
            })
            .collect();
        let knots = [0., 0., 0., 1., 1., 1.];
        let s = Surface::from(
            BSplineSurface::from_data(2, 2, 2, 2, 5, 5, &pw, &knots, &knots).expect("bump"),
        );
        let iso: Vec<CPoint> = (0..3)
            .map(|j| {
                let (a, b, c) = (p(0, j), p(1, j), p(2, j));
                let m = |k: usize| 0.25 * a[k] + 0.5 * b[k] + 0.25 * c[k];
                CPoint::new(m(0), m(1), m(2), 1.0)
            })
            .collect();
        let c = Curve::from(BSplineCurve::from_data(3, 2, 5, 2, &iso, &knots).expect("iso"));
        (s, c)
    }

    /// On a curved net the check runs through its second partials (`bend`'s S'' term), and
    /// on an offset of it through the normal's second derivative: the iso-curve is on the
    /// net, and 1e-4 off its offset by 1e-4.
    #[test]
    fn a_curve_on_a_curved_net_and_near_its_offset_is_checked() {
        use crate::surface::offset_surface::OffsetSurface;
        let k = Kernel::default();
        let (s, c) = bump_and_iso();
        let ivl = Extent1d::from_min_max(0.0, 1.0);
        assert!(curve_on_surfaces(&k, &c, ivl, [&s, &s], 1e-6).expect("check"));
        let off = Surface::from(OffsetSurface::new(&k, 1e-4, s.clone(), true, 0).expect("offset"));
        assert!(curve_on_surfaces(&k, &c, ivl, [&s, &off], 1e-3).expect("check"));
        assert!(!curve_on_surfaces(&k, &c, ivl, [&s, &off], 1e-5).expect("check"));
    }

    /// Seeded feet (a local solve from the nearest foot found) prove what the global feet
    /// prove, on the net and on its offset, and are used there; off the offset by more than
    /// the distance neither proves it.
    #[test]
    fn seeded_feet_prove_what_global_feet_prove() {
        use crate::surface::offset_surface::OffsetSurface;
        let k = Kernel::default();
        let (s, c) = bump_and_iso();
        let ivl = Extent1d::from_min_max(0.0, 1.0);
        let off = Surface::from(OffsetSurface::new(&k, 1e-4, s.clone(), true, 0).expect("offset"));
        for (other, tol, on) in [(&s, 1e-6, true), (&off, 1e-3, true), (&off, 1e-5, false)] {
            let mut results = Vec::new();
            for solve in [Solve::Global, Solve::Seeded] {
                let mut seeded = false;
                let r = check(&k, &c, ivl, [&s, other], tol, solve, &mut seeded).expect("check");
                assert_eq!(seeded, solve == Solve::Seeded, "{tol:e}");
                results.push(r);
            }
            assert_eq!(results, [on, on], "{tol:e}");
        }
    }

    /// A net carrying a procedural definition is evaluated exactly, not through its net,
    /// so nothing is proved on it (nor on an offset of it): an edge on it falls back to the
    /// installed intersection. The same net bare is proved.
    #[test]
    fn nothing_is_proved_on_a_procedural_surface() {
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
        let (sweep, _) = ProceduralSweep::create_path_exact(
            &profile,
            &path,
            crate::math::Vec3::new(1.0, 0.0, 0.0),
        )
        .expect("sweep");
        // the guard reads only whether a definition is kept, so the plane's net carries
        // the sweep's here: the arc is proved on the bare net and not on the marked one
        let bare = plane(0.0);
        let edge = arc(0.0);
        let ivl = Extent1d::from_min_max(0.0, 1.0);
        assert!(curve_on_surfaces(&k, &edge, ivl, [&bare, &bare], 1e-6).expect("check"));
        let mut swept = bare.clone();
        swept.set_sweep_definition(sweep);
        assert!(Checked::of(&k, &swept).is_none());
        assert!(!curve_on_surfaces(&k, &edge, ivl, [&bare, &swept], 1e-6).expect("check"));
        let off = Surface::from(OffsetSurface::new(&k, 0.5, swept, true, 0).expect("offset"));
        assert!(Checked::of(&k, &off).is_none());
    }

    /// `Feet::foot` passes its calls through `ignored`: an ordinary failure (a parameter that is
    /// not a number) is an unproved segment, `Ok(None)`, while a cancellation is passed on.
    /// The closest-point solve on these nets does not poll the token itself, so the check's
    /// own per-segment poll is what returns `Cancelled` here.
    #[test]
    fn a_failed_foot_is_unproved_and_a_cancelled_check_is_passed_on() {
        let (s, c) = (plane(0.0), arc(0.0));
        let k = Kernel::default();
        let mut feet = Feet::new(Solve::Global, 1e-6);
        assert!(feet.foot(&k, &s, 0.5, &c, None).expect("foot").is_some());
        assert_eq!(feet.foot(&k, &s, f64::NAN, &c, None).expect("foot"), None);
        let mut k = Kernel::default();
        let token = crate::kernel::CancelToken::new();
        k.set_cancel_token(token.clone());
        token.cancel();
        let ivl = Extent1d::from_min_max(0.0, 1.0);
        let r = curve_on_surfaces(&k, &c, ivl, [&s, &s], 1e-6);
        assert!(
            matches!(r, Err(crate::error::SolidError::Cancelled { .. })),
            "{r:?}"
        );
    }
}
