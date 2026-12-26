// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `math` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::math::*;
pub use ::solidcore_geom::math::*;

/// The transcendental functions, called through one module: cad-geom's, so a kernel and an
/// application without one get the same bits.
pub use cad_geom::det;

pub use crate::geom::vector2d::{Point2, Vec2};
pub use crate::geom::vector3d::{Point3, Vec3};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn translation_between_brings_the_first_point_to_the_second() {
        let from = Vec3::new(4.0, 5.0, -10.0);
        let to = Vec3::new(5.0, -1.0, 20.0);
        let translation = Transform::translation_between(from, to).unwrap();
        let mut points = [from.to_array()];
        translation.transform_points(&mut points);
        assert_eq!(points, [to.to_array()]);
        assert!(
            Transform::translation_between(Vec3::ZERO, Vec3::new(f64::INFINITY, 0.0, 0.0)).is_err()
        );
    }

    #[test]
    fn nearest_points_held_to_a_plane_stay_in_it_where_a_face_slopes() {
        // surface 0: the plane z = 0; surface 1: the plane z = 8 + x / 4, sloping along X; held
        // to the plane x = 0, their nearest points are (0, 0, 0) and (0, 0, 8), not the
        // unconstrained pair that drifts to negative x
        let m = Vec3::new(-0.25, 0.0, 1.0) * (1.0 / 1.0625_f64.sqrt());
        let on_one = Point3::new(0.0, 0.0, 8.0);
        let nearest = |k: usize, p: Point3| -> Result<Option<Point3>, ()> {
            Ok(Some(match k {
                0 => Point3::new(p.x, p.y, 0.0),
                _ => p - m * p.distance_along(on_one, m),
            }))
        };
        let normal = |k: usize, _: Point3| -> Result<Option<Vec3>, ()> {
            Ok(Some(if k == 0 { Vec3::Z } else { m }))
        };
        let origin = Point3::new(0.0, 0.0, 4.0);
        // `along` of any length but zero is the same plane: 1e-12 X, 1e12 X and the smallest
        // subnormal X are X
        let subnormal = Vec3::new(f64::from_bits(1), 0.0, 0.0);
        for along in [Vec3::X, Vec3::X * 1e-12, Vec3::X * 1e12, subnormal] {
            let Ok(NearestInPlane::Found {
                points: [a, b],
                gap,
            }) = nearest_in_plane(origin, along, 1e-9, nearest, normal)
            else {
                panic!("{along:?}: no points found");
            };
            assert!((a - Point3::ZERO).length() < 1e-9, "{along:?}: {a:?}");
            assert!((b - on_one).length() < 1e-9, "{along:?}: {b:?}");
            assert!((gap - 8.0).abs() < 1e-9, "{along:?}: {gap}");
        }
        // a surface with no normal where one is needed gives no answer
        let none = |_: usize, _: Point3| -> Result<Option<Vec3>, ()> { Ok(None) };
        assert_eq!(
            nearest_in_plane(origin, Vec3::X, 1e-9, nearest, none),
            Ok(NearestInPlane::NoAnswer)
        );
    }

    #[test]
    fn nearest_points_held_to_a_plane_close_in_on_slow_steady_joints() {
        let flat = |z: f64| move |p: Point3| Point3::new(p.x, p.y, z);
        // an R10 pipe along X under the plane z = 10.5, from y = 1: closing in by 10 / 10.5 a
        // turn, its points settle at the top of the pipe, 0.5 under the plane
        let pipe = |k: usize, p: Point3| -> Result<Option<Point3>, ()> {
            let r = Vec3::new(0.0, p.y, p.z).length();
            Ok(match k {
                0 if r > 0.0 => Some(Point3::new(p.x, 10.0 * p.y / r, 10.0 * p.z / r)),
                0 => None,
                _ => Some(flat(10.5)(p)),
            })
        };
        let radial = |k: usize, p: Point3| -> Result<Option<Vec3>, ()> {
            Ok(Some(if k == 0 {
                Vec3::new(0.0, p.y / 10.0, p.z / 10.0)
            } else {
                Vec3::new(0.0, 0.0, -1.0)
            }))
        };
        let origin = Point3::new(0.0, 1.0, 10.25);
        let Ok(NearestInPlane::Found {
            points: [a, b],
            gap,
        }) = nearest_in_plane(origin, Vec3::X, 1e-6, pipe, radial)
        else {
            panic!("the pipe's gap is not found");
        };
        assert!((gap - 0.5).abs() < 1e-6, "{gap}");
        assert!((a - Point3::new(0.0, 0.0, 10.0)).length() < 1e-5, "{a:?}");
        assert!((b - Point3::new(0.0, 0.0, 10.5)).length() < 1e-5, "{b:?}");
        // a 10° vee (z = 0 and z = y tan 10°), from 0.5 off its root: closing in by cos² 10° a
        // turn, its points settle at the root
        // sin 10°, cos 10°
        let m = Vec3::new(0.0, -0.173_648_177_666_930_3, 0.984_807_753_012_208);
        let vee = |k: usize, p: Point3| -> Result<Option<Point3>, ()> {
            Ok(Some(if k == 0 {
                flat(0.0)(p)
            } else {
                p - m * p.dot(m)
            }))
        };
        let up = |k: usize, _: Point3| -> Result<Option<Vec3>, ()> {
            Ok(Some(if k == 0 { Vec3::Z } else { m }))
        };
        let Ok(NearestInPlane::Found {
            points: [a, b],
            gap,
        }) = nearest_in_plane(Point3::new(0.0, 0.5, 0.0), Vec3::X, 1e-6, vee, up)
        else {
            panic!("the vee's root is not found");
        };
        assert!(gap < 1e-5, "{gap}");
        assert!(a.length() < 1e-5 && b.length() < 1e-5, "{a:?} {b:?}");
        // z = 0 and z = 1 + y / 4, from the origin: closing in by 16 / 17 a turn, they settle
        // where they meet, (0, -4, 0)
        let m = Vec3::new(0.0, -0.25, 1.0) * (1.0 / 1.0625_f64.sqrt());
        let on_one = Point3::new(0.0, 0.0, 1.0);
        let meeting = |k: usize, p: Point3| -> Result<Option<Point3>, ()> {
            Ok(Some(match k {
                0 => flat(0.0)(p),
                _ => p - m * p.distance_along(on_one, m),
            }))
        };
        let up = |k: usize, _: Point3| -> Result<Option<Vec3>, ()> {
            Ok(Some(if k == 0 { Vec3::Z } else { m }))
        };
        let Ok(NearestInPlane::Found {
            points: [a, _],
            gap,
        }) = nearest_in_plane(Point3::ZERO, Vec3::X, 1e-9, meeting, up)
        else {
            panic!("where the planes meet is not found");
        };
        assert!(gap < 1e-8, "{gap}");
        assert!((a - Point3::new(0.0, -4.0, 0.0)).length() < 1e-8, "{a:?}");
    }

    #[test]
    fn nearest_points_held_to_a_plane_refuse_what_they_cannot_establish() {
        // surfaces parallel to the plane x = 0 and off it (x = 1, x = 2): neither reaches it
        let parallel = |k: usize, p: Point3| -> Result<Option<Point3>, ()> {
            let x = if k == 0 { 1.0 } else { 2.0 };
            Ok(Some(Point3::new(x, p.y, p.z)))
        };
        let across = |k: usize, _: Point3| -> Result<Option<Vec3>, ()> {
            Ok(Some(Vec3::new(if k == 0 { 1.0 } else { -1.0 }, 0.0, 0.0)))
        };
        assert_eq!(
            nearest_in_plane(Point3::ZERO, Vec3::X, 1e-9, parallel, across),
            Ok(NearestInPlane::OffPlane)
        );
        let on_one = Point3::new(0.0, 0.0, 1.0);
        // z = 0 and z = 1 + y / 100000 meet at (0, -100000, 0); each turn shrinks the distance by
        // about 1e-10 only, less than `tol`, yet the sections close to nothing far off: no
        // distance is reported rather than about 1
        let s = Vec3::new(0.0, -1e-5, 1.0);
        let m = s * (1.0 / s.length());
        let shallow = |k: usize, p: Point3| -> Result<Option<Point3>, ()> {
            Ok(Some(match k {
                0 => Point3::new(p.x, p.y, 0.0),
                _ => p - m * p.distance_along(on_one, m),
            }))
        };
        let up = |k: usize, _: Point3| -> Result<Option<Vec3>, ()> {
            Ok(Some(if k == 0 { Vec3::Z } else { m }))
        };
        assert_eq!(
            nearest_in_plane(Point3::ZERO, Vec3::X, 1e-9, shallow, up),
            Ok(NearestInPlane::Unsettled)
        );
        // CodeRabbit's corner on #27176: z = 0 and z = f(y), a section steep for y > 0 and shallow
        // for y < 0, rounded over 1e-9 at (0, 0.001); they meet near y = -1. From (0, 0.011,
        // 100) the points jump onto the corner, then drift along the shallow side by about 1e-6
        // a turn: read from those two turns alone, the rate (about 0.1) settled a gap of 0.001
        let f = |y: f64| 0.001 + 0.001 * y + 4.9995 * (y + det::sqrt(y * y + 1e-18));
        let df = |y: f64| 0.001 + 4.9995 * (1.0 + y / det::sqrt(y * y + 1e-18));
        let cornered = |k: usize, p: Point3| -> Result<Option<Point3>, ()> {
            if k == 0 {
                return Ok(Some(Point3::new(p.x, p.y, 0.0)));
            }
            // f is convex: below it, the distance's slope along y rises through one zero
            let (mut lo, mut hi) = (-10.0, 10.0);
            for _ in 0..200 {
                let y = 0.5 * (lo + hi);
                if (y - p.y) + (f(y) - p.z) * df(y) > 0.0 {
                    hi = y;
                } else {
                    lo = y;
                }
            }
            let y = 0.5 * (lo + hi);
            Ok(Some(Point3::new(p.x, y, f(y))))
        };
        let across = |k: usize, p: Point3| -> Result<Option<Vec3>, ()> {
            Ok(Some(if k == 0 {
                Vec3::Z
            } else {
                Vec3::new(0.0, -df(p.y), 1.0) * (1.0 / det::sqrt(1.0 + df(p.y) * df(p.y)))
            }))
        };
        let got = nearest_in_plane(
            Point3::new(0.0, 0.011, 100.0),
            Vec3::X,
            1e-6,
            cornered,
            across,
        );
        assert!(
            !matches!(got, Ok(NearestInPlane::Found { gap, .. }) if gap > 1e-4),
            "{got:?}"
        );
        // a zero or not finite direction, a point that is not finite, and a tolerance that is not
        // finite and positive are refused before any surface is read
        let unread = |_: usize, _: Point3| -> Result<Option<Point3>, ()> { Err(()) };
        let no_normal = |_: usize, _: Point3| -> Result<Option<Vec3>, ()> { Err(()) };
        for (origin, along, tol) in [
            (Point3::ZERO, Vec3::ZERO, 1e-9),
            (Point3::ZERO, Vec3::new(f64::NAN, 0.0, 0.0), 1e-9),
            (Point3::ZERO, Vec3::new(f64::INFINITY, 0.0, 0.0), 1e-9),
            (Point3::new(0.0, f64::NAN, 0.0), Vec3::X, 1e-9),
            (Point3::ZERO, Vec3::X, f64::INFINITY),
            (Point3::ZERO, Vec3::X, f64::NAN),
            (Point3::ZERO, Vec3::X, 0.0),
            (Point3::ZERO, Vec3::X, -1e-9),
        ] {
            assert_eq!(
                nearest_in_plane(origin, along, tol, unread, no_normal),
                Ok(NearestInPlane::Invalid),
                "{origin:?} {along:?} {tol}"
            );
        }
    }

    #[test]
    fn transform_face_turn_composition_respects_world_order_and_winding() {
        let (axis, angle) = compose_turn(Vec3::X, HALF_PI, Vec3::Y, HALF_PI).unwrap();
        let combined = Transform::rotation(Point3::ZERO, axis, angle).unwrap();
        // X takes Y to Z, then Y takes Z to X. Reversing the two turns gives Z.
        assert!((combined.transform_vector(Vec3::Y) - Vec3::X).length() < 1e-10);
        assert_eq!(
            compose_turn(Vec3::Z, TWO_PI, -Vec3::Z, HALF_PI),
            Some((Vec3::Z, TWO_PI - HALF_PI))
        );
        assert_eq!(compose_turn(Vec3::X, 0.0, Vec3::ZERO, HALF_PI), None);
    }

    #[test]
    fn square_rectangle_corners_keep_the_cursor_quadrant_and_the_larger_extent() {
        for (cursor, corner) in [
            ([4.0, 2.0], [4.0, 4.0]),
            ([-4.0, 2.0], [-4.0, 4.0]),
            ([-4.0, -2.0], [-4.0, -4.0]),
            ([4.0, -2.0], [4.0, -4.0]),
            ([0.0, -2.0], [2.0, -2.0]),
        ] {
            assert_eq!(
                rectangle_corner([0.0, 0.0], cursor, false, true, None, None),
                Some(corner)
            );
        }
        assert_eq!(
            rectangle_corner([10.0, 20.0], [14.0, 22.0], false, false, None, None),
            Some([14.0, 22.0])
        );
    }

    #[test]
    fn one_typed_side_defines_the_square_and_two_sizes_take_priority() {
        assert_eq!(
            rectangle_corner([0.0, 0.0], [20.0, 0.0], false, false, Some(10.0), None),
            Some([10.0, 0.0])
        );
        assert_eq!(
            rectangle_corner([0.0, 0.0], [20.0, 0.0], true, false, Some(10.0), None),
            Some([5.0, 0.0])
        );
        assert_eq!(
            rectangle_corner([0.0, 0.0], [0.0, 20.0], false, false, None, Some(10.0)),
            Some([0.0, 10.0])
        );
        assert_eq!(
            rectangle_corner([10.0, 20.0], [14.0, 18.0], false, true, Some(6.0), None),
            Some([16.0, 14.0])
        );
        assert_eq!(
            rectangle_corner([10.0, 20.0], [14.0, 18.0], true, true, None, Some(6.0)),
            Some([13.0, 17.0])
        );
        assert_eq!(
            rectangle_corner(
                [10.0, 20.0],
                [14.0, 18.0],
                false,
                true,
                Some(6.0),
                Some(8.0)
            ),
            Some([16.0, 12.0])
        );
        assert_eq!(
            rectangle_corner([10.0, 20.0], [14.0, 18.0], true, true, Some(6.0), Some(8.0)),
            Some([13.0, 16.0])
        );
    }

    #[test]
    fn three_point_squares_keep_the_base_and_choose_the_cursors_side() {
        // A (3,4) base has length 5; its left quarter turn is (-4,3), also length 5.
        let (a, b) = ([0.0, 0.0], [3.0, 4.0]);
        assert_eq!(
            rectangle_three_point(a, b, [-8.0, 6.0], true),
            Some([a, b, [-1.0, 7.0], [-4.0, 3.0]])
        );
        assert_eq!(
            rectangle_three_point(a, b, [8.0, -6.0], true),
            Some([a, b, [7.0, 1.0], [4.0, -3.0]])
        );
        assert_eq!(
            rectangle_three_point(a, b, a, true),
            Some([a, b, [-1.0, 7.0], [-4.0, 3.0]])
        );
        assert_eq!(
            rectangle_three_point(a, b, b, true),
            Some([a, b, [-1.0, 7.0], [-4.0, 3.0]])
        );
        // The cursor is 10 from a horizontal base; its along-edge component is discarded.
        assert_eq!(
            rectangle_three_point([2.0, 3.0], [7.0, 3.0], [20.0, -7.0], false),
            Some([[2.0, 3.0], [7.0, 3.0], [7.0, -7.0], [2.0, -7.0]])
        );
    }

    #[test]
    fn three_point_squares_keep_the_cursors_side_across_product_ranges() {
        // (1,1) crossed with (tiny,1) is positive: the left quarter turn is (-1,1).
        for tiny in [1e-300, f64::from_bits(1)] {
            assert_eq!(
                rectangle_three_point([0.0, 0.0], [1.0, 1.0], [tiny, 1.0], true),
                Some([[0.0, 0.0], [1.0, 1.0], [0.0, 2.0], [-1.0, 1.0]])
            );
            assert_eq!(
                rectangle_three_point([0.0, 0.0], [1.0, 1.0], [1.0, tiny], true),
                Some([[0.0, 0.0], [1.0, 1.0], [2.0, 0.0], [1.0, -1.0]])
            );
        }
        // The cross product overflows, but the square's represented corners stay finite.
        assert_eq!(
            rectangle_three_point([0.0, 0.0], [1e150, 1e150], [1e200, 0.0], true),
            Some([[0.0, 0.0], [1e150, 1e150], [2e150, 0.0], [1e150, -1e150]])
        );
        // The products round to the same double, but (1+e)(1-e)-1 is exactly -e².
        let e = f64::EPSILON;
        assert_eq!(
            rectangle_three_point([0.0, 0.0], [1.0 + e, 1.0], [1.0, 1.0 - e], true),
            Some([[0.0, 0.0], [1.0 + e, 1.0], [2.0 + e, -e], [1.0, -1.0 - e]])
        );
    }

    #[test]
    fn three_point_rectangle_dimensions_keep_the_signed_cursor_height() {
        // The 3-4-5 base has unit left normal (-4/5,3/5): dot((-4/5,3/5),(-8,6))=10.
        assert_eq!(
            rectangle_three_point_dimensions([0.0, 0.0], [3.0, 4.0], [-8.0, 6.0]),
            Some((5.0, 10.0))
        );
        assert_eq!(
            rectangle_three_point_dimensions([0.0, 0.0], [3.0, 4.0], [8.0, -6.0]),
            Some((5.0, -10.0))
        );
        assert_eq!(
            rectangle_three_point_dimensions([0.0, 0.0], [5.0, 0.0], [3.0, 0.0]),
            Some((5.0, 0.0))
        );
        assert_eq!(
            rectangle_three_point_dimensions([0.0, 0.0], [0.0, 0.0], [3.0, 0.0]),
            None
        );
        assert_eq!(
            rectangle_three_point_dimensions([0.0, 0.0], [5.0, 0.0], [f64::NAN, 0.0]),
            None
        );
    }

    #[test]
    fn rectangle_construction_refuses_bad_numbers_and_collapsed_geometry() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                rectangle_corner([0.0, 0.0], [bad, 1.0], false, true, None, None),
                None
            );
            assert_eq!(
                rectangle_corner([0.0, 0.0], [1.0, 1.0], false, true, Some(bad), None),
                None
            );
            assert_eq!(
                rectangle_three_point([0.0, 0.0], [1.0, 0.0], [bad, 1.0], true),
                None
            );
        }
        for bad in [0.0, -1.0] {
            assert_eq!(
                rectangle_corner([0.0, 0.0], [1.0, 1.0], false, true, None, Some(bad)),
                None
            );
        }
        assert_eq!(
            rectangle_corner([0.0, 0.0], [0.0, 0.0], false, true, None, None),
            None
        );
        assert_eq!(
            rectangle_three_point([0.0, 0.0], [0.0, 0.0], [1.0, 1.0], true),
            None
        );
        assert_eq!(
            rectangle_three_point([0.0, 0.0], [1.0, 0.0], [2.0, 0.0], false),
            None
        );
        assert_eq!(
            rectangle_corner([f64::MAX, 0.0], [-f64::MAX, 1.0], false, true, None, None),
            None
        );
        assert_eq!(
            rectangle_three_point([f64::MAX, 0.0], [-f64::MAX, 0.0], [0.0, 1.0], true),
            None
        );
        assert_eq!(
            rectangle_three_point(
                [0.0, 0.0],
                [f64::MAX, f64::MAX],
                [-f64::MAX, f64::MAX],
                true
            ),
            None
        );
        assert_eq!(
            rectangle_three_point([0.0, 0.0], [1.0, 1.0], [-1e20, 1e20], false),
            None
        );
    }

    /// Rounding below `noise` along a world axis is dropped and the axes come back unit; a plane
    /// tilted for real, and one with nothing to drop, keep their axes; parallel, empty or
    /// non-finite axes and a bad `noise` give `None`.
    #[test]
    fn an_axis_squared_frame_drops_only_the_rounding() {
        let tilted = Transform::axis_squared_frame(
            Vec3::new(1.0, 2e-15, 0.0),
            Vec3::new(-3e-16, 1.0, 1e-15),
            1e-12,
        );
        assert_eq!(tilted, Some([Vec3::X, Vec3::Y]));
        let (s, c) = (det::sin(0.3_f64), det::cos(0.3_f64));
        let real = [Vec3::new(c, s, 0.0), Vec3::new(-s, c, 0.0)];
        assert_eq!(
            Transform::axis_squared_frame(real[0], real[1], 1e-12),
            Some(real)
        );
        assert_eq!(
            Transform::axis_squared_frame(Vec3::X, Vec3::new(1.0, 1e-15, 0.0), 1e-12),
            None,
            "parallel once cleaned"
        );
        assert_eq!(
            Transform::axis_squared_frame(Vec3::new(1e-13, 0.0, 0.0), Vec3::Y, 1e-12),
            None,
            "no length once cleaned"
        );
        assert_eq!(
            Transform::axis_squared_frame(Vec3::new(f64::NAN, 0.0, 0.0), Vec3::Y, 1e-12),
            None
        );
        for noise in [-1.0, f64::INFINITY, f64::NAN] {
            assert_eq!(Transform::axis_squared_frame(Vec3::X, Vec3::Y, noise), None);
        }
    }

    /// A turn or a mirror times one scale is a similarity at any size; a stretch or a shear of
    /// `1e-9` is none, nor is a map that is not finite or flattens everything.
    #[test]
    fn a_similarity_is_a_rotation_or_reflection_times_one_scale() {
        let similar = |x: [f64; 3], y: [f64; 3], z: [f64; 3]| {
            let row = |[a, b, c]: [f64; 3]| [a, b, c, 0.0];
            let m = [row(x), row(y), row(z), [1.0e5, -2.0e5, 3.0e5, 1.0]];
            Transform { m }.is_similarity()
        };
        for k in [1.0e-6, 1.0, 25.4, 1.0e6] {
            let (c, s) = (0.8 * k, 0.6 * k);
            assert!(
                similar([c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, k]),
                "turn {k}"
            );
            assert!(
                similar([c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, k]),
                "mirror {k}"
            );
            let off = 1.0e-9 * k;
            assert!(
                !similar([k, 0.0, 0.0], [0.0, k, 0.0], [0.0, 0.0, k + off]),
                "stretch {k}"
            );
            assert!(
                !similar([k, 0.0, 0.0], [off, k, 0.0], [0.0, 0.0, k]),
                "shear {k}"
            );
        }
        assert!(!similar(
            [f64::NAN, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0]
        ));
        assert!(!similar([0.0; 3], [0.0; 3], [0.0; 3]));
    }

    #[test]
    fn rigid_maps_include_reflections_but_reject_scale_shear_and_hostile_entries() {
        let rigid = |m: Transform| m.is_rigid(1e-6, 1e-12);
        assert!(rigid(Transform::IDENTITY));
        assert!(rigid(Transform::translation(Vec3::new(3.0, -4.0, 5.0))));
        assert!(rigid(
            Transform::rotation(Point3::ZERO, Vec3::Z, 0.7).unwrap()
        ));
        assert!(rigid(Transform::reflection(Point3::ZERO, Vec3::X).unwrap()));
        for (row, col, value) in [
            (0, 0, 2.0),
            (1, 0, 0.01),
            (0, 3, 1e-6),
            (3, 3, 0.0),
            (3, 0, f64::INFINITY),
            (2, 1, f64::NAN),
        ] {
            let mut m = Transform::IDENTITY;
            m.m[row][col] = value;
            assert!(!rigid(m), "{row} {col} {value}");
        }
        assert!(!Transform::IDENTITY.is_rigid(f64::NAN, 1e-12));
        assert!(!Transform::IDENTITY.is_rigid(1e-6, 0.0));
    }

    #[test]
    fn plane_motion_uses_the_plane_origin_and_axes_and_rejects_tilts_and_reflections() {
        // Plane normal X, with local axes Y and Z, away from the world origin.
        // A quarter turn about X maps (10, 20, 30) to (10, -30, 20).
        let origin = Point3::new(10.0, 20.0, 30.0);
        let motion = |m: Transform| m.plane_motion(origin, Vec3::Y, Vec3::Z, 1e-9, 1e-12);
        let turn = Transform::from_axes(Vec3::X, Vec3::Z, -Vec3::Y, Vec3::ZERO);
        let (a, b) = motion(turn).unwrap();
        assert_eq!(a, [[0.0, -1.0], [1.0, 0.0]]);
        assert_eq!(b, Vec2::new(-50.0, -10.0));
        assert!(motion(Transform::IDENTITY).is_none());
        assert!(motion(Transform::rotation(Point3::ZERO, Vec3::Y, 0.2).unwrap()).is_none());
        assert!(motion(Transform::reflection(Point3::ZERO, Vec3::Y).unwrap()).is_none());
        // A normal displacement leaves every projected coordinate unchanged.
        let (a, b) = motion(Transform::translation(Vec3::X * 5.0)).unwrap();
        assert_eq!(a, [[1.0, 0.0], [0.0, 1.0]]);
        assert_eq!(b, Vec2::ZERO);
        assert!(motion(Transform::translation(Vec3::new(f64::NAN, 0.0, 0.0))).is_none());
    }

    #[test]
    fn point_arrays_keep_their_order_under_an_affine_map() {
        let map = Transform {
            m: [
                [2.0, 0.0, 0.0, 0.0],
                [1.0, -1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [10.0, 20.0, 30.0, 1.0],
            ],
        };
        let mut points = [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]];
        map.transform_points(&mut points);
        assert_eq!(points, [[14.0, 18.0, 33.0], [23.0, 15.0, 36.0]]);
        map.transform_points(&mut []);
    }

    #[test]
    fn transformed_box_holds_its_moved_corners_and_an_empty_box_stays_empty() {
        // A quarter turn about z, then a move by (10, 20, 30): x goes to y, y to -x.
        let map = Transform {
            m: [
                [0.0, 1.0, 0.0, 0.0],
                [-1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [10.0, 20.0, 30.0, 1.0],
            ],
        };
        let (lo, hi) = map.transformed_box(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 2.0, 3.0));
        let (want_lo, want_hi) = (Point3::new(8.0, 20.0, 30.0), Point3::new(10.0, 21.0, 33.0));
        for (got, want, out) in [
            (lo.x, want_lo.x, -1.0),
            (lo.y, want_lo.y, -1.0),
            (lo.z, want_lo.z, -1.0),
            (hi.x, want_hi.x, 1.0),
            (hi.y, want_hi.y, 1.0),
            (hi.z, want_hi.z, 1.0),
        ] {
            // outside the exact image, by no more than its rounding
            assert!((got - want) * out > 0.0 && (got - want).abs() < 1e-13);
        }
        let empty = (Point3::new(1.0, 0.0, 0.0), Point3::new(0.0, 1.0, 1.0));
        assert_eq!(map.transformed_box(empty.0, empty.1), empty);
        // 1 + 2^-53 rounds to 1: the box still holds it.
        let tiny = det::powi(2f64, -53);
        let shift = Transform::translation(Vec3::new(1.0, 0.0, 0.0));
        let p = Point3::new(tiny, 0.0, 0.0);
        let (lo, hi) = shift.transformed_box(p, p);
        assert!(lo.x < 1.0 && hi.x > 1.0 && hi.x - lo.x < 1e-14);
    }

    #[test]
    fn repeated_rigid_turns_keep_plane_axes_square_and_keep_uv_scales() {
        use crate::nurbs::math::gamma;
        let tilt = Transform::rotation(Point3::ZERO, Vec3::X, 1.5e-6).unwrap();
        let turn = Transform::rotation(Point3::ZERO, Vec3::Z, 1_f64.to_radians()).unwrap();
        let [mut u, mut v] = tilt.rigid_plane_axes(Vec3::X * 2.0, Vec3::Y * 3.0).unwrap();
        for _ in 0..360 {
            [u, v] = turn.rigid_plane_axes(u, v).unwrap();
            assert!(u.dot(v).abs() <= gamma(3) * u.length() * v.length());
            assert!((u.length() - 2.0).abs() < 1e-12);
            assert!((v.length() - 3.0).abs() < 1e-12);
        }
    }

    #[test]
    fn a_rigid_turn_preserves_a_skew_plane_parametrisation() {
        let turn =
            Transform::rotation(Point3::ZERO, Vec3::Z, core::f64::consts::FRAC_PI_2).unwrap();
        let [u, v] = turn
            .rigid_plane_axes(Vec3::new(2.0, 0.0, 0.0), Vec3::new(1.0, 3.0, 0.0))
            .unwrap();
        assert!((u - Vec3::new(0.0, 2.0, 0.0)).length() < 1e-14);
        assert!((v - Vec3::new(-3.0, 1.0, 0.0)).length() < 1e-14);
        assert!((u.dot(v) - 2.0).abs() < 1e-14);
    }

    /// The largest difference between two matrices' entries.
    fn apart(a: &Transform, b: &Transform) -> f64 {
        a.m.iter()
            .flatten()
            .zip(b.m.iter().flatten())
            .map(|(x, y)| (x - y).abs())
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_quarter_turn_about_z_takes_x_to_y_and_keeps_its_line() {
        use crate::geom::certified::Verdict;
        let q = core::f64::consts::FRAC_PI_2;
        let turn = Transform::rotation(Point3::ZERO, Vec3::new(0.0, 0.0, 2.0), q).unwrap();
        let want = Transform::from_axes(Vec3::Y, -Vec3::X, Vec3::Z, Point3::ZERO);
        assert!(apart(&turn, &want) <= 1e-15, "{turn:?}");
        // about the line through (10, 0, 0) along z: that point stays, (11, 0, 0) goes to
        // (10, 1, 0)
        let p = Point3::new(10.0, 0.0, 0.0);
        let turn = Transform::rotation(p, Vec3::Z, q).unwrap();
        assert!(turn.transform_point(p).distance(p) <= 1e-14);
        let image = turn.transform_point(Point3::new(11.0, 0.0, 0.0));
        assert!(
            image.distance(Point3::new(10.0, 1.0, 0.0)) <= 1e-14,
            "{image:?}"
        );
        // a turn about a skew axis keeps lengths and its axis
        let axis = Vec3::new(1.0, 2.0, 2.0);
        let turn = Transform::rotation(p, axis, 0.7).unwrap();
        assert!(
            turn.transform_point(p + axis * 3.0)
                .distance(p + axis * 3.0)
                <= 1e-12
        );
        for r in turn.row_lengths() {
            assert!((r - 1.0).abs() <= 1e-14);
        }
        assert_eq!(turn.is_regular(1e-9), Verdict::Yes);
    }

    #[test]
    fn a_scale_keeps_its_centre_and_a_mirror_twice_is_the_identity() {
        let c = Point3::new(1.0, -2.0, 3.0);
        let scale = Transform::uniform_scaling(c, 2.5).unwrap();
        assert!(scale.transform_point(c).distance(c) <= 1e-14);
        let p = scale.transform_point(c + Vec3::X);
        assert!(p.distance(c + Vec3::X * 2.5) <= 1e-14, "{p:?}");
        // the mirror in y = 5, an axis normal of any length: every entry exact
        let mirror =
            Transform::reflection(Point3::new(7.0, 5.0, -1.0), Vec3::new(0.0, 3.0, 0.0)).unwrap();
        assert_eq!(
            mirror.transform_point(Point3::new(1.0, 2.0, 3.0)),
            Point3::new(1.0, 8.0, 3.0)
        );
        assert_eq!(mirror.concat(&mirror), Transform::IDENTITY);
        // a slanted mirror keeps its plane's points and reverses its normal
        let n = Vec3::new(1.0, 1.0, 0.0);
        let mirror = Transform::reflection(c, n).unwrap();
        assert!(mirror.transform_point(c).distance(c) <= 1e-14);
        let back = mirror.transform_point(c + n);
        assert!(back.distance(c - n) <= 1e-14, "{back:?}");
    }

    #[test]
    fn a_map_after_its_inverse_is_the_identity_and_a_singular_one_has_none() {
        // a turn about a line off the origin, then a move and a scale
        let turn = Transform::rotation(Point3::new(1.0, 2.0, 3.0), Vec3::new(1.0, -2.0, 2.0), 0.7)
            .unwrap();
        let map = turn
            .concat(&Transform::translation(Vec3::new(4.0, -5.0, 6.0)))
            .concat(&Transform::uniform_scaling(Point3::new(-1.0, 0.5, 2.0), 2.5).unwrap());
        let inv = map.inverse().unwrap();
        let size = map.m.iter().flatten().fold(1.0_f64, |a, x| a.max(x.abs()));
        for (p, q) in [(map, inv), (inv, map)] {
            let back = p.concat(&q);
            assert!(
                apart(&back, &Transform::IDENTITY) <= 1e-15 * size,
                "{back:?}"
            );
        }
        // a mirror in a plane square to an axis is its own inverse, exactly
        let mirror = Transform::reflection(Point3::new(7.0, 5.0, -1.0), Vec3::Y).unwrap();
        assert_eq!(mirror.inverse().unwrap(), mirror);
        // a flattening and a projective map have none
        let mut flat = Transform::IDENTITY;
        flat.m[2] = [0.0; 4];
        let mut projective = Transform::IDENTITY;
        projective.m[0][3] = 1.0;
        for m in [flat, projective] {
            assert!(matches!(
                m.inverse(),
                Err(crate::error::SolidError::InvalidInput { operation, .. }) if operation == OP_MAPS
            ));
        }
    }

    #[test]
    fn maps_from_numbers_refuse_what_is_not_finite_or_has_no_size() {
        let bad = |r: crate::error::Result<Transform>| matches!(r, Err(crate::error::SolidError::InvalidInput { operation, .. }) if operation == OP_MAPS);
        assert!(bad(Transform::rotation(Point3::ZERO, Vec3::ZERO, 1.0)));
        assert!(bad(Transform::rotation(Point3::ZERO, Vec3::Z, f64::NAN)));
        assert!(bad(Transform::rotation(
            Point3::new(f64::INFINITY, 0.0, 0.0),
            Vec3::Z,
            1.0
        )));
        assert!(bad(Transform::uniform_scaling(Point3::ZERO, 0.0)));
        assert!(bad(Transform::uniform_scaling(Point3::ZERO, f64::NAN)));
        assert!(bad(Transform::reflection(Point3::ZERO, Vec3::ZERO)));
        assert!(bad(Transform::reflection(
            Point3::ZERO,
            Vec3::new(f64::NAN, 1.0, 0.0)
        )));
        assert!(bad(Transform::into_plane_frame(
            Point3::ZERO,
            Vec3::ZERO,
            Vec3::Y
        )));
        assert!(bad(Transform::into_plane_frame(
            Point3::ZERO,
            Vec3::X,
            Vec3::new(-3.0, 0.0, 0.0)
        )));
        assert!(bad(Transform::into_plane_frame(
            Point3::new(f64::NAN, 0.0, 0.0),
            Vec3::X,
            Vec3::Y
        )));
    }

    /// Into a plane's frame: the plane's origin goes to the origin, a point along its x axis
    /// to X, along its normal to Z (its level above the plane), and the map is rigid. The
    /// plane through (3, 4, 5) with x = 2Z and y = (1, -1, 0) has the unit normal
    /// x̂ × ŷ = (1, 1, 0)/√2; a skew `y` in that plane gives the same frame.
    #[test]
    fn into_a_planes_frame_its_normal_is_z() {
        let o = Point3::new(3.0, 4.0, 5.0);
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let n = Vec3::new(s, s, 0.0);
        let skew = Vec3::new(1.0, -1.0, 7.0);
        for y in [Vec3::new(1.0, -1.0, 0.0), skew] {
            let t = Transform::into_plane_frame(o, Vec3::new(0.0, 0.0, 2.0), y).unwrap();
            let near = |a: Point3, b: Point3| (a - b).length() < 1e-12;
            assert!(near(t.transform_point(o), Point3::ZERO));
            assert!(near(
                t.transform_point(o + Vec3::Z * 2.5),
                Point3::new(2.5, 0.0, 0.0)
            ));
            assert!(near(
                t.transform_point(o + n * 4.0),
                Point3::new(0.0, 0.0, 4.0)
            ));
            assert!(near(
                t.transform_point(o + Vec3::new(s, -s, 0.0)),
                Point3::new(0.0, 1.0, 0.0)
            ));
            assert!(t.is_regular(0.0).is_yes());
        }
    }

    /// Onto a line: the top plane brought onto a line 30° above it through (1, 2, 3) along
    /// (0, cos 30°, sin 30°) tilts 30° about X (its x axis stays) and holds the line; onto a
    /// line it lies parallel to it only moves; a line square to it, or within
    /// [`PLANE_ONTO_LINE_SQUARE_SIN`] of square, and numbers not finite are refused.
    #[test]
    fn a_plane_brought_onto_a_line_tilts_the_least_and_holds_it() {
        let near = |a: Vec3, b: Vec3| (a - b).length() < 1e-12;
        let (c, s) = (det::cos(30f64.to_radians()), det::sin(30f64.to_radians()));
        let (at, dir) = (Point3::new(1.0, 2.0, 3.0), Vec3::new(0.0, c, s));
        let (o, x, y) = plane_onto_line(Point3::ZERO, Vec3::X, Vec3::Y, at, dir).unwrap();
        let n = x.cross(y);
        assert!(near(x, Vec3::X), "{x:?}");
        assert!(near(y, dir), "{y:?}");
        assert!((n.dot(Vec3::Z) - c).abs() < 1e-12 && n.dot(dir).abs() < 1e-12);
        assert!((at - o).dot(n).abs() < 1e-12 && (at + dir * 7.0 - o).dot(n).abs() < 1e-12);

        let (o, x, y) = plane_onto_line(
            Point3::ZERO,
            Vec3::X,
            Vec3::Y,
            Point3::new(0.0, 3.0, 2.0),
            Vec3::X,
        )
        .unwrap();
        assert_eq!((x, y), (Vec3::X, Vec3::Y));
        assert!(near(o, Point3::new(0.0, 0.0, 2.0)), "{o:?}");

        let tilt = 1e-8;
        let steep = Vec3::new(0.0, tilt, (1.0 - tilt * tilt).sqrt());
        for dir in [Vec3::Z, -Vec3::Z, steep] {
            assert_eq!(
                plane_onto_line(Point3::ZERO, Vec3::X, Vec3::Y, at, dir),
                None
            );
        }
        assert_eq!(
            plane_onto_line(
                Point3::new(f64::NAN, 0.0, 0.0),
                Vec3::X,
                Vec3::Y,
                at,
                Vec3::X
            ),
            None
        );
    }

    #[test]
    fn a_rigid_motion_is_regular_and_a_flattening_is_not() {
        use crate::geom::certified::Verdict;
        let turn = Transform::from_axes(
            Vec3::new(0.6, 0.8, 0.0),
            Vec3::new(-0.8, 0.6, 0.0),
            Vec3::Z,
            Vec3::new(1.0, 2.0, 3.0),
        );
        assert_eq!(turn.is_regular(1e-9), Verdict::Yes);
        // Scaled by 2, 3, 4: conditioning 0.5; the lower bound proves 24 / sqrt(29 * 244)
        // = 0.285, the rows' lengths cap it at 2 / 4.
        let stretch = Transform::from_axes(
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(0.0, 3.0, 0.0),
            Vec3::new(0.0, 0.0, 4.0),
            Vec3::ZERO,
        );
        assert_eq!(stretch.is_regular(0.28), Verdict::Yes);
        assert_eq!(stretch.is_regular(0.29), Verdict::Undecided);
        assert_eq!(stretch.is_regular(0.5), Verdict::Undecided);
        assert_eq!(stretch.is_regular(0.51), Verdict::No);
        // The identity's bound is 1 / 3 exactly: not proved above it.
        assert_eq!(
            Transform::IDENTITY.is_regular(1.0 / 3.0),
            Verdict::Undecided
        );
        // Every product of its determinant is exactly 0: proved singular.
        let flat = Transform::from_axes(Vec3::X, Vec3::Y, Vec3::new(1.0, 1.0, 0.0), Vec3::ZERO);
        assert_eq!(flat.is_regular(0.0), Verdict::No);
        assert_eq!(flat.is_regular(1e-9), Verdict::No);
        // Nearly flat: a determinant of 1e-300 rounds relatively, so it is proved non-zero.
        let thin = Transform::from_axes(Vec3::X, Vec3::Y, Vec3::new(0.3, 0.7, 1e-300), Vec3::ZERO);
        assert_eq!(thin.is_regular(0.0), Verdict::Yes);
        let mut nan = Transform::IDENTITY;
        nan.m[3][0] = f64::NAN;
        assert_eq!(nan.is_regular(0.0), Verdict::No);
        let mut projective = Transform::IDENTITY;
        projective.m[0][3] = 1.0;
        assert_eq!(projective.is_regular(0.0), Verdict::No);
        let mut zero_row = Transform::IDENTITY;
        zero_row.m[1] = [0.0; 4];
        assert_eq!(zero_row.is_regular(0.0), Verdict::No);
    }

    /// A map that flattens one direction against the others is not regular however its
    /// determinant compares with its rows' lengths (each row's scale apart, `(1e-300, 1, 1)`
    /// was proved regular); one that flattens by less than the ratio is.
    #[test]
    fn a_flattening_against_the_other_directions_is_refused() {
        use crate::geom::certified::Verdict;
        let diag = |a: f64, b: f64, c: f64| {
            Transform::from_axes(
                Vec3::new(a, 0.0, 0.0),
                Vec3::new(0.0, b, 0.0),
                Vec3::new(0.0, 0.0, c),
                Vec3::ZERO,
            )
        };
        assert_eq!(diag(1e-300, 1.0, 1.0).is_regular(1e-9), Verdict::No);
        assert_eq!(diag(1.0, 1e-10, 1.0).is_regular(1e-9), Verdict::No);
        assert_eq!(diag(1.0, 1.0, 1e-5).is_regular(1e-9), Verdict::Yes);
        // A row spanning more than 2^1022: the scaling flushes its small entry and the other
        // rows' products underflow; never a wrong answer (conditioning about 1e-300).
        let wide =
            Transform::from_axes(Vec3::new(1e300, 1e-300, 0.0), Vec3::Y, Vec3::Z, Vec3::ZERO);
        assert_eq!(wide.is_regular(1e-9), Verdict::No);
        assert_ne!(wide.is_regular(0.0), Verdict::No);
    }

    /// A uniform scale is regular however small or large, subnormal included: its
    /// conditioning is 1, which no underflow or overflow of the products may hide (a
    /// subnormal scale was `Undecided`: its row scale overflowed).
    #[test]
    fn a_tiny_or_huge_uniform_scale_is_regular() {
        for s in [1e-110, 1e110, 1e-300, 1e300, 1e-310, f64::from_bits(1)] {
            let mut m = Transform::IDENTITY;
            for (i, row) in m.m.iter_mut().enumerate().take(3) {
                row[i] = s;
            }
            assert_eq!(
                m.is_regular(1e-9),
                crate::geom::certified::Verdict::Yes,
                "{s}"
            );
        }
    }

    #[test]
    #[allow(clippy::approx_constant)]
    fn constants_match_upstream_literals() {
        // Upstream SmMath.h literals round to the std constants bit for bit.
        assert_eq!(PI, 3.1415926535897932384626433832795028841971693993751);
        assert_eq!(HALF_PI, 1.5707963267948965192313216916397514420985846996875);
        assert_eq!(TWO_PI, 6.2831853071795864769252867665590057683943387987502);
    }

    #[test]
    fn dot_cross_length() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        let b = Vec3::new(-4.0, 5.0, 0.5);
        assert_eq!(a.dot(b), -4.0 + 10.0 + 1.5);
        assert_eq!(
            a.cross(b),
            Vec3::new(2.0 * 0.5 - 3.0 * 5.0, 3.0 * -4.0 - 0.5, 5.0 + 8.0)
        );
        assert_eq!(Vec3::X.cross(Vec3::Y), Vec3::Z);
        assert_eq!(Vec3::new(3.0, 4.0, 12.0).length(), 13.0);
        assert_eq!(a.cross(b).dot(a), 0.0);
    }

    #[test]
    fn transform_point_vector_concat() {
        let rot_z = Transform::from_axes(Vec3::Y, -Vec3::X, Vec3::Z, Vec3::ZERO);
        let tr = Transform::translation(Vec3::new(1.0, 2.0, 3.0));
        let p = Vec3::new(1.0, 0.0, 0.0);
        assert_eq!(rot_z.transform_point(p), Vec3::new(0.0, 1.0, 0.0));
        // concat applies self first, then the argument.
        let both = rot_z.concat(&tr);
        assert_eq!(both.transform_point(p), Vec3::new(1.0, 3.0, 3.0));
        assert_eq!(both.transform_vector(p), Vec3::new(0.0, 1.0, 0.0));
        assert_eq!(Transform::IDENTITY.concat(&both), both);
        assert_eq!(Transform::default(), Transform::IDENTITY);
    }

    #[test]
    fn pivot_displacement_makes_a_turn_about_the_origin_a_turn_about_the_pivot() {
        let rot_z = Transform::from_axes(Vec3::Y, -Vec3::X, Vec3::Z, Vec3::ZERO);
        let pivot = Vec3::new(0.0, 10.0, 0.0);
        let d = rot_z.pivot_displacement(pivot);
        assert_eq!(d, Vec3::new(10.0, 10.0, 0.0));
        // The pivot stays where it is under the turn followed by the displacement.
        assert_eq!(rot_z.transform_vector(pivot) + d, pivot);
        // No turn, no displacement; a translation in the map is not read as a turn.
        assert_eq!(Transform::IDENTITY.pivot_displacement(pivot), Vec3::ZERO);
        let tr = Transform::translation(Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(tr.pivot_displacement(pivot), Vec3::ZERO);
    }

    #[test]
    fn centroid_and_mean_radius_uses_the_arithmetic_mean_radius() {
        let points = [
            Point2::new(0.0, 0.0),
            Point2::new(6.0, 0.0),
            Point2::new(0.0, 6.0),
        ];
        let summary = centroid_and_mean_radius(&points).unwrap();
        assert_eq!(summary.centroid, Point2::new(2.0, 2.0));
        let expected = (2.0 * 2.0_f64.sqrt() + 4.0 * 5.0_f64.sqrt()) / 3.0;
        assert!((summary.mean_distance - expected).abs() <= 2.0 * f64::EPSILON * expected);
        assert_ne!(
            summary.mean_distance, 4.0,
            "the RMS radius is not the mean radius"
        );

        let moved = [
            Point2::new(0.0, 0.0),
            Point2::new(6.0, 0.0),
            Point2::new(0.0, 12.0),
        ];
        let moved_summary = centroid_and_mean_radius(&moved).unwrap();
        assert_eq!(moved_summary.centroid, Point2::new(2.0, 4.0));
        let moved_expected =
            (2.0 * 5.0_f64.sqrt() + 4.0 * 2.0_f64.sqrt() + 2.0 * 17.0_f64.sqrt()) / 3.0;
        assert!(
            (moved_summary.mean_distance - moved_expected).abs()
                <= 2.0 * f64::EPSILON * moved_expected
        );
    }

    #[test]
    fn centroid_and_mean_radius_accepts_single_and_duplicate_points() {
        let one = Point2::new(3.0, -4.0);
        assert_eq!(
            centroid_and_mean_radius(&[one]).unwrap(),
            PointSetSummary {
                centroid: one,
                mean_distance: 0.0,
            }
        );
        assert_eq!(
            centroid_and_mean_radius(&[one, one, one]).unwrap(),
            PointSetSummary {
                centroid: one,
                mean_distance: 0.0,
            }
        );
    }

    #[test]
    fn centroid_and_mean_radius_refuses_empty_non_finite_and_overflowing_sets() {
        assert!(centroid_and_mean_radius(&[]).is_err());
        assert!(centroid_and_mean_radius(&[Point2::new(f64::NAN, 0.0)]).is_err());
        assert!(centroid_and_mean_radius(&[Point2::new(0.0, f64::INFINITY)]).is_err());
        assert!(centroid_and_mean_radius(&[
            Point2::new(f64::MAX, 0.0),
            Point2::new(f64::MAX, 0.0),
        ])
        .is_err());
        assert!(centroid_and_mean_radius(&[
            Point2::new(-f64::MAX, 0.0),
            Point2::new(f64::MAX, 0.0),
        ])
        .is_err());
    }

    /// A piece running along its line has the region on the line's left, one running against it
    /// on its right; a piece off the line, a line or piece with no length and bad numbers give
    /// none.
    #[test]
    fn a_piece_on_a_line_tells_the_side_its_region_is_on() {
        let (p, q) = ([0.0, 1.0], [0.0, 21.0]);
        assert_eq!(
            left_side_along_line_2d([0.0, 5.0], [0.0, 9.0], p, q, 1e-9),
            Some(true)
        );
        assert_eq!(
            left_side_along_line_2d([0.0, 9.0], [0.0, 5.0], p, q, 1e-9),
            Some(false)
        );
        // Past the line's ends, on its carrier, still on it.
        assert_eq!(
            left_side_along_line_2d([0.0, 30.0], [0.0, 25.0], p, q, 1e-9),
            Some(false)
        );
        assert_eq!(
            left_side_along_line_2d([1e-6, 5.0], [0.0, 9.0], p, q, 1e-9),
            None
        );
        assert_eq!(
            left_side_along_line_2d([0.0, 5.0], [0.0, 5.0], p, q, 1e-9),
            None
        );
        assert_eq!(
            left_side_along_line_2d([0.0, 5.0], [0.0, 9.0], p, p, 1e-9),
            None
        );
        assert_eq!(
            left_side_along_line_2d([0.0, 5.0], [0.0, 9.0], p, q, f64::NAN),
            None
        );
        assert_eq!(
            left_side_along_line_2d([f64::NAN, 5.0], [0.0, 9.0], p, q, 1e-9),
            None
        );
        assert_eq!(distance_2d([1.0, 1.0], [4.0, 5.0]), 5.0);
        // A short line far from the origin tells the same side as at the origin.
        for x in [0.0, 5e5] {
            let (p, q) = ([x, 0.0], [x, 4e-4]);
            assert_eq!(
                left_side_along_line_2d([x, 1e-4], [x, 3e-4], p, q, 1e-9),
                Some(true),
                "{x}"
            );
            assert_eq!(
                left_side_along_line_2d([x, 3e-4], [x, 1e-4], p, q, 1e-9),
                Some(false),
                "{x}"
            );
        }
    }

    /// A counter-clockwise arc piece has the region inside its circle, a clockwise one outside;
    /// a piece on another circle, with no sweep or bad numbers gives none.
    #[test]
    fn an_arc_piece_tells_whether_its_region_is_inside_the_circle() {
        let c = [0.0, 19.4];
        assert_eq!(
            left_side_inside_circle_2d(c, 3.04, 1.2, c, 3.04, 1e-9),
            Some(true)
        );
        assert_eq!(
            left_side_inside_circle_2d(c, 3.04, -1.2, c, 3.04, 1e-9),
            Some(false)
        );
        assert_eq!(
            left_side_inside_circle_2d([0.0, 20.0], 3.04, 1.2, c, 3.04, 1e-9),
            None
        );
        assert_eq!(
            left_side_inside_circle_2d(c, 3.05, 1.2, c, 3.04, 1e-9),
            None
        );
        assert_eq!(
            left_side_inside_circle_2d(c, 3.04, 0.0, c, 3.04, 1e-9),
            None
        );
        assert_eq!(
            left_side_inside_circle_2d(c, 3.04, f64::NAN, c, 3.04, 1e-9),
            None
        );
    }

    /// Two circles of radius 10 with centres 15 apart cross at (7.5, +-6.61): the piece of each
    /// inside the other is the shorter and faces the other's centre. A small circle mostly inside
    /// a large one has its longer piece inside, so its shorter piece faces away. No direction, no
    /// piece.
    #[test]
    fn the_shorter_piece_of_a_crossed_circle_faces_the_crossings() {
        let y = (100.0_f64 - 56.25).sqrt();
        assert_eq!(
            shorter_piece_middle_2d([0.0, 0.0], 10.0, [15.0, 0.0], [7.5, y]),
            Some([10.0, 0.0])
        );
        assert_eq!(
            shorter_piece_middle_2d([15.0, 0.0], 10.0, [0.0, 0.0], [7.5, -y]),
            Some([5.0, 0.0])
        );
        // Radius 3 about (8, 0) crosses radius 10 about the origin at x = 155/16, past its centre.
        let x = (100.0 - 9.0 + 64.0) / 16.0;
        let h = (100.0_f64 - x * x).sqrt();
        assert!(x < 10.0);
        assert_eq!(
            shorter_piece_middle_2d([8.0, 0.0], 3.0, [0.0, 0.0], [x, h]),
            Some([11.0, 0.0])
        );
        assert_eq!(
            shorter_piece_middle_2d([1.0, 2.0], 3.0, [1.0, 2.0], [4.0, 2.0]),
            None
        );
    }

    /// Short lines along a circle, as a curve drawn as its chords is, give its centre and radius:
    /// a quarter of a fillet in 1000 lines, a whole circle in 64, a slight bend of a big arc,
    /// three lines, and pieces in any order. Lines along an ellipse give none, nor do a few lines
    /// meeting at corners that lie on one circle (two lines, three sides of a rectangle, a
    /// square), a bad tolerance or an end that is not finite.
    #[test]
    fn short_lines_on_a_circle_give_its_centre_and_radius() {
        use core::f64::consts::{FRAC_PI_2, PI, TAU};
        let centre = [127.0, 183.0];
        let lines = |at: &dyn Fn(f64) -> [f64; 2], from: f64, to: f64, n: usize| {
            let t = |i: usize| from + (to - from) * i as f64 / n as f64;
            (0..n).map(|i| [at(t(i)), at(t(i + 1))]).collect::<Vec<_>>()
        };
        let ellipse = |rx: f64, ry: f64| {
            move |t: f64| {
                let (s, c) = det::sin_cos(t);
                [centre[0] + rx * c, centre[1] + ry * s]
            }
        };
        let circle = |r: f64| ellipse(r, r);
        let mut reordered = lines(&circle(2.0), 0.0, PI, 40);
        reordered.reverse();
        reordered.swap(3, 17);
        for (path, r) in [
            (lines(&circle(2.0), FRAC_PI_2, PI, 1000), 2.0),
            (lines(&circle(2.0), 0.0, TAU, 64), 2.0),
            (lines(&circle(500.0), 0.0, 0.1, 50), 500.0),
            (lines(&circle(2.0), 0.0, FRAC_PI_2, 3), 2.0),
            (reordered, 2.0),
        ] {
            let found = lines_on_circle_2d(&path, 1e-6);
            assert!(
                found.is_some_and(
                    |(c, radius)| distance_2d(c, centre) < 1e-6 && (radius - r).abs() < 1e-6
                ),
                "{found:?} for {} lines of radius {r}",
                path.len()
            );
        }
        // An end may lie off the circle by `tol` times one more than the span between the first
        // end and the one furthest from it: 1e-6 * (1 + 2 * sqrt(2)), about 3.83e-6, for a
        // quarter of radius 2. One end of the 100 is pushed out by a little less, then more.
        for (by, fits) in [(3.7e-6, true), (3.9e-6, false)] {
            let mut path = lines(&circle(2.0), 0.0, FRAC_PI_2, 100);
            let (s, c) = det::sin_cos(FRAC_PI_2 * 0.2);
            path[20][0] = [centre[0] + (2.0 + by) * c, centre[1] + (2.0 + by) * s];
            assert_eq!(
                lines_on_circle_2d(&path, 1e-6).is_some(),
                fits,
                "pushed out by {by}"
            );
        }
        let corners = |at: &[[f64; 2]]| at.windows(2).map(|w| [w[0], w[1]]).collect::<Vec<_>>();
        let quarter = lines(&circle(2.0), 0.0, FRAC_PI_2, 100);
        let mut bad_end = quarter.clone();
        bad_end[50][1][0] = f64::NAN;
        for (path, tol) in [
            (lines(&ellipse(2.0, 1.9), 0.0, FRAC_PI_2, 100), 1e-6),
            (corners(&[[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]]), 1e-6),
            (
                corners(&[[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [0.0, 5.0]]),
                1e-6,
            ),
            (
                corners(&[
                    [0.0, 0.0],
                    [10.0, 0.0],
                    [10.0, 10.0],
                    [0.0, 10.0],
                    [0.0, 0.0],
                ]),
                1e-6,
            ),
            (lines(&circle(2.0), 0.0, FRAC_PI_2, 2), 1e-6),
            (quarter.clone(), f64::NAN),
            (quarter, -1e-6),
            (bad_end, 1e-6),
        ] {
            assert_eq!(
                lines_on_circle_2d(&path, tol),
                None,
                "{path:?} within {tol}"
            );
        }
    }

    #[test]
    fn vec2_basics() {
        let a = Vec2::new(3.0, 4.0);
        assert_eq!(a.length(), 5.0);
        assert_eq!((a - a + a * 2.0).dot(-a), -50.0);
    }
}

/// cad-geom's placement maths against the kernel code it came from (kept here verbatim as the
/// oracle): bit-identical results and the same refusals on random and edge-case inputs.
#[cfg(test)]
pub mod cad_geom_pins {

    use super::*;

    /// The bits of `x`, every NaN alike: Rust promises no NaN's sign or payload (LLVM may swap
    /// the operands of `+` and `*`), so equal results are equal values with NaN as one value.
    trait Canon {
        fn canon(self) -> u64;
    }

    impl Canon for f64 {
        // Not inlined, and the value behind a black box: what is compared is the value the code
        // under test returned, never one the optimiser reasons about across the call.
        #[inline(never)]
        fn canon(self) -> u64 {
            let x = std::hint::black_box(self);
            if x.is_nan() {
                u64::MAX
            } else {
                x.to_bits()
            }
        }
    }

    /// The kernel's code before it called cad-geom, verbatim on its own types.
    pub mod before {

        use super::{Point3, Transform, Vec3};
        use crate::math::det;

        pub fn triple_product(a: Vec3, b: Vec3, c: Vec3) -> f64 {
            a.x * ((b.y * c.z) - (b.z * c.y))
                + a.y * ((b.z * c.x) - (b.x * c.z))
                + a.z * ((b.x * c.y) - (b.y * c.x))
        }

        pub fn linear_determinant(t: &Transform) -> f64 {
            triple_product(t.x_axis(), t.y_axis(), t.z_axis())
        }

        pub fn concat(a: &Transform, next: &Transform) -> Transform {
            let mut r = [[0.0; 4]; 4];
            for (r_row, a_row) in r.iter_mut().zip(a.m.iter()) {
                for (a_val, b_row) in a_row.iter().zip(next.m.iter()) {
                    for (r_val, b_val) in r_row.iter_mut().zip(b_row.iter()) {
                        *r_val += a_val * b_val;
                    }
                }
            }
            Transform { m: r }
        }

        pub fn transform_point(t: &Transform, p: Point3) -> Point3 {
            let (tx, ty, tz, td) = (t.x_axis(), t.y_axis(), t.z_axis(), t.translation_part());
            Vec3::new(
                td.x + p.x * tx.x + p.y * ty.x + p.z * tz.x,
                td.y + p.x * tx.y + p.y * ty.y + p.z * tz.y,
                td.z + p.x * tx.z + p.y * ty.z + p.z * tz.z,
            )
        }

        pub fn translation_between(from: Point3, to: Point3) -> Option<Transform> {
            let displacement = to - from;
            if !displacement.to_array().into_iter().all(f64::is_finite) {
                return None;
            }
            Some(Transform::translation(displacement))
        }

        pub fn distance_along(p: Vec3, origin: Vec3, direction: Vec3) -> f64 {
            (p - origin).dot(direction)
        }

        fn finite(v: &[f64]) -> bool {
            v.iter().all(|x| x.is_finite())
        }

        /// `sm_sqrt` before it called cad-geom.
        pub fn sm_sqrt(x: f64) -> f64 {
            if x <= 0.0 {
                0.0
            } else {
                det::sqrt(x)
            }
        }

        pub fn length_squared(v: Vec3) -> f64 {
            (v.x * v.x) + (v.y * v.y) + (v.z * v.z)
        }

        pub fn max_dimension(v: Vec3) -> f64 {
            let mut d = if v.x.abs() > v.y.abs() {
                v.x.abs()
            } else {
                v.y.abs()
            };
            if v.z.abs() > d {
                d = v.z.abs();
            }
            d
        }

        pub fn cross(a: Vec3, o: Vec3) -> Vec3 {
            Vec3::new(
                (a.y * o.z) - (a.z * o.y),
                (a.z * o.x) - (a.x * o.z),
                (a.x * o.y) - (a.y * o.x),
            )
        }

        fn unitize_nonzero(v: Vec3, len_sq: f64) -> Vec3 {
            if (len_sq - 1.0).abs() > 1.0e-24 {
                let len = sm_sqrt(len_sq);
                Vec3::new(v.x / len, v.y / len, v.z / len)
            } else {
                v
            }
        }

        pub fn unitize(v: Vec3) -> Option<Vec3> {
            let len_sq = length_squared(v);
            if len_sq < 1.0e-24 {
                return None;
            }
            Some(unitize_nonzero(v, len_sq))
        }

        pub fn length_and_unit(v: Vec3) -> Option<(f64, Vec3)> {
            let finite = v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
            let scale = max_dimension(v);
            if !(finite && scale > 0.0) {
                return None;
            }
            let scaled = v / scale;
            let len_sq = length_squared(scaled);
            Some((scale * sm_sqrt(len_sq), unitize_nonzero(scaled, len_sq)))
        }

        fn about(fixed: Point3, x: Vec3, y: Vec3, z: Vec3) -> Transform {
            let image = x * fixed.x + y * fixed.y + z * fixed.z;
            Transform::from_axes(x, y, z, fixed - image)
        }

        fn finite3(v: Vec3) -> bool {
            v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
        }

        /// `Err(true)` for numbers not finite, `Err(false)` for an axis of no length.
        pub fn rotation(point: Point3, axis: Vec3, angle: f64) -> Result<Transform, bool> {
            if !(finite3(point) && finite3(axis) && angle.is_finite()) {
                return Err(true);
            }
            let k = unitize(axis).ok_or(false)?;
            let (s, c) = det::sin_cos(angle);
            let v = 1.0 - c;
            let (x, y, z) = (k.x, k.y, k.z);
            Ok(about(
                point,
                Vec3::new(c + x * x * v, x * y * v + z * s, x * z * v - y * s),
                Vec3::new(x * y * v - z * s, c + y * y * v, y * z * v + x * s),
                Vec3::new(x * z * v + y * s, y * z * v - x * s, c + z * z * v),
            ))
        }

        pub fn frame_axes(d: Vec3, v: Vec3) -> Option<[Vec3; 2]> {
            if !(finite3(d) && finite3(v)) {
                return None;
            }
            let (_, d) = length_and_unit(d)?;
            let (_, v) = length_and_unit(v)?;
            let (square, y) = length_and_unit(v - d * v.dot(d))?;
            if square <= 16.0 * f64::EPSILON {
                return None;
            }
            let (_, x) = length_and_unit(cross(y, d))?;
            Some([x, cross(d, x)])
        }

        /// solidcore-ops' `then` before it called cad-geom.
        pub fn then(first: &[[f64; 4]; 4], second: &[[f64; 4]; 4]) -> Option<[[f64; 4]; 4]> {
            if !finite(first.as_flattened()) || !finite(second.as_flattened()) {
                return None;
            }
            let both = concat(&Transform { m: *first }, &Transform { m: *second }).m;
            finite(both.as_flattened()).then_some(both)
        }

        /// solidcore-ops' `translation` before it called cad-geom.
        pub fn translation(by: [f64; 3]) -> Option<[[f64; 4]; 4]> {
            finite(&by).then(|| Transform::translation(Vec3::new(by[0], by[1], by[2])).m)
        }

        /// solidcore-ops' `translated_point` before it called cad-geom.
        pub fn translated_point(point: [f64; 3], by: [f64; 3]) -> [f64; 3] {
            (Vec3::new(point[0], point[1], point[2]) + Vec3::new(by[0], by[1], by[2])).to_array()
        }
    }

    /// A small deterministic generator (`SplitMix64`).
    struct Gen(u64);

    impl Gen {
        fn next(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        }

        /// A number: mostly ordinary sizes, often an edge case (zeros of both signs, the
        /// smallest and largest doubles, subnormals, infinities, NaN, near-equal pairs' parts).
        fn f(&mut self) -> f64 {
            const EDGE: [f64; 14] = [
                0.0,
                -0.0,
                1.0,
                -1.0,
                1e-300,
                -1e-300,
                5e-324,
                f64::MIN_POSITIVE,
                1e300,
                -1e300,
                f64::MAX,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NAN,
            ];
            let r = self.next();
            match r % 8 {
                0 => EDGE[(r >> 8) as usize % EDGE.len()],
                1 => f64::from_bits(self.next()),
                2 => 1.0 + ((r >> 11) as f64 / (1u64 << 53) as f64) * 1e-12,
                _ => {
                    const SCALE: [f64; 13] = [
                        1e-6, 1e-5, 1e-4, 1e-3, 1e-2, 1e-1, 1.0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6,
                    ];
                    ((r >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * SCALE[((r >> 3) % 13) as usize]
                }
            }
        }

        fn v(&mut self) -> [f64; 3] {
            [self.f(), self.f(), self.f()]
        }

        /// A map: often a near-rigid one (rows nearly parallel when asked), else random numbers.
        fn m(&mut self) -> [[f64; 4]; 4] {
            let mut m = [[0.0; 4]; 4];
            for row in &mut m {
                *row = [self.f(), self.f(), self.f(), self.f()];
            }
            if self.next() % 3 == 0 {
                // near-parallel axes: the second and third rows a hair off the first
                m[1] = [m[0][0], m[0][1] * (1.0 + 1e-15), m[0][2], 0.0];
                m[2] = [m[0][0] * (1.0 - 1e-15), m[0][1], m[0][2], 0.0];
                m[0][3] = 0.0;
                m[3][3] = 1.0;
            }
            m
        }
    }

    fn bits3(v: [f64; 3]) -> [u64; 3] {
        v.map(Canon::canon)
    }

    fn bits16(m: [[f64; 4]; 4]) -> [[u64; 4]; 4] {
        m.map(|r| r.map(Canon::canon))
    }

    const N: usize = 20_000;

    #[test]
    fn cad_geom_placement_maths_is_bit_identical_to_the_kernels() {
        let mut g = Gen(0x5EED_CAD6);
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        for _ in 0..N {
            let (a, b, c) = (g.v(), g.v(), g.v());
            assert_eq!(
                cad_geom::vector::triple_product(a, b, c).canon(),
                before::triple_product(v(a), v(b), v(c)).canon(),
                "{a:?} {b:?} {c:?}"
            );
            assert_eq!(
                cad_geom::vector::distance_along(a, b, c).canon(),
                before::distance_along(v(a), v(b), v(c)).canon(),
                "{a:?} {b:?} {c:?}"
            );
            assert_eq!(
                bits3(cad_geom::affine::translated_point(a, b)),
                bits3(before::translated_point(a, b))
            );
            assert_eq!(
                cad_geom::affine::translation(a).ok().map(bits16),
                before::translation(a).map(bits16),
                "{a:?}"
            );
            assert_eq!(
                cad_geom::affine::translation_between(a, b).ok().map(bits16),
                before::translation_between(v(a), v(b)).map(|t| bits16(t.m)),
                "{a:?} {b:?}"
            );
            let (m, n) = (g.m(), g.m());
            let (tm, tn) = (Transform { m }, Transform { m: n });
            assert_eq!(
                cad_geom::affine::linear_determinant(&m).canon(),
                before::linear_determinant(&tm).canon(),
                "{m:?}"
            );
            assert_eq!(
                bits16(cad_geom::affine::concat(&m, &n)),
                bits16(before::concat(&tm, &tn).m),
                "{m:?} {n:?}"
            );
            assert_eq!(
                cad_geom::affine::then(&m, &n).ok().map(bits16),
                before::then(&m, &n).map(bits16),
                "{m:?} {n:?}"
            );
            assert_eq!(
                bits3(cad_geom::affine::apply_point(&m, a)),
                bits3(before::transform_point(&tm, v(a)).to_array()),
                "{m:?} {a:?}"
            );
            // The kernel's own entry points, now over cad-geom, answer as before too.
            assert_eq!(
                tm.linear_determinant().canon(),
                before::linear_determinant(&tm).canon()
            );
            assert_eq!(bits16(tm.concat(&tn).m), bits16(before::concat(&tm, &tn).m));
            assert_eq!(
                bits3(tm.transform_point(v(a)).to_array()),
                bits3(before::transform_point(&tm, v(a)).to_array())
            );
            assert_eq!(
                v(a).triple_product(v(b), v(c)).canon(),
                before::triple_product(v(a), v(b), v(c)).canon()
            );
            assert_eq!(
                v(a).distance_along(v(b), v(c)).canon(),
                before::distance_along(v(a), v(b), v(c)).canon()
            );
            assert_eq!(
                Transform::translation_between(v(a), v(b))
                    .ok()
                    .map(|t| bits16(t.m)),
                before::translation_between(v(a), v(b)).map(|t| bits16(t.m))
            );
        }
    }

    /// Slice 2: lengths, units, cross products, turns and frames, against the kernel's code.
    #[test]
    fn cad_geom_units_turns_and_frames_are_bit_identical_to_the_kernels() {
        let mut g = Gen(0x00F4_A3E5);
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let opt3 = |o: Option<Vec3>| o.map(|p| bits3(p.to_array()));
        for _ in 0..N {
            let (a, b, c) = (g.v(), g.v(), g.v());
            // near-parallel pairs, for frames
            let b = if g.next() % 4 == 0 {
                [a[0] * (1.0 + 1e-15), a[1], a[2] * (1.0 - 1e-15)]
            } else {
                b
            };
            let x = g.f();
            assert_eq!(
                cad_geom::vector::non_negative_sqrt(x).canon(),
                before::sm_sqrt(x).canon(),
                "{x}"
            );
            assert_eq!(
                crate::geom::vector3d::sqrt(x).canon(),
                before::sm_sqrt(x).canon(),
                "{x}"
            );
            assert_eq!(
                cad_geom::vector::length_squared(a).canon(),
                before::length_squared(v(a)).canon()
            );
            assert_eq!(
                cad_geom::vector::max_dimension(a).canon(),
                before::max_dimension(v(a)).canon()
            );
            assert_eq!(
                bits3(cad_geom::vector::cross(a, b)),
                bits3(before::cross(v(a), v(b)).to_array())
            );
            assert_eq!(
                bits3(v(a).cross(v(b)).to_array()),
                bits3(before::cross(v(a), v(b)).to_array())
            );
            assert_eq!(
                cad_geom::vector::unit(a).map(bits3),
                opt3(before::unitize(v(a))),
                "{a:?}"
            );
            assert_eq!(
                v(a).unitize().ok().map(|p| bits3(p.to_array())),
                opt3(before::unitize(v(a))),
                "{a:?}"
            );
            let lu = |o: Option<(f64, Vec3)>| o.map(|(l, p)| (l.canon(), bits3(p.to_array())));
            assert_eq!(
                cad_geom::vector::length_and_unit(a).map(|(l, p)| (l.canon(), bits3(p))),
                lu(before::length_and_unit(v(a))),
                "{a:?}"
            );
            assert_eq!(
                lu(v(a).length_and_unit()),
                lu(before::length_and_unit(v(a))),
                "{a:?}"
            );
            assert_eq!(
                cad_geom::affine::directed_unit(a).map(bits3),
                before::length_and_unit(v(a)).map(|(_, p)| bits3(p.to_array()))
            );
            let angle = g.f();
            let old = before::rotation(v(c), v(a), angle);
            let new = cad_geom::affine::rotation(c, a, angle);
            match (&new, &old) {
                (Ok(m), Ok(t)) => assert_eq!(bits16(*m), bits16(t.m), "{c:?} {a:?} {angle}"),
                (Err(cad_geom::affine::TurnRefused::NotFinite), Err(true))
                | (Err(cad_geom::affine::TurnRefused::NoAxis), Err(false)) => {}
                _ => panic!("{c:?} {a:?} {angle}: {new:?} vs {old:?}"),
            }
            assert_eq!(
                Transform::rotation(v(c), v(a), angle)
                    .ok()
                    .map(|t| bits16(t.m)),
                old.ok().map(|t| bits16(t.m))
            );
            let fa =
                |o: Option<[Vec3; 2]>| o.map(|[p, q]| [bits3(p.to_array()), bits3(q.to_array())]);
            assert_eq!(
                cad_geom::affine::frame_axes(a, b).map(|[p, q]| [bits3(p), bits3(q)]),
                fa(before::frame_axes(v(a), v(b))),
                "{a:?} {b:?}"
            );
            assert_eq!(
                fa(Transform::frame_axes(v(a), v(b))),
                fa(before::frame_axes(v(a), v(b))),
                "{a:?} {b:?}"
            );
        }
    }

    /// Slice 3's kernel code from before it called cad-geom, verbatim.
    #[allow(clippy::all, clippy::pedantic)]
    pub mod before3 {

        use crate::math::finite3;
        use crate::math::{Point3, Vec3};

        pub fn diff_products_sign(a1: f64, b1: f64, a2: f64, b2: f64) -> Option<i32> {
            fn product_key(a: f64, b: f64) -> (i32, (i32, u128)) {
                let (sa, ea) = significand_exponent(a);
                let (sb, eb) = significand_exponent(b);
                let product = u128::from(sa) * u128::from(sb);
                if product == 0 {
                    return (0, (0, 0));
                }
                let sign = if a.is_sign_negative() == b.is_sign_negative() {
                    1
                } else {
                    -1
                };
                // Nonzero u128 has 0..=127 leading zeros, so the shift cannot overflow.
                let shift = product.leading_zeros();
                (sign, (ea + eb + 127 - shift as i32, product << shift))
            }

            if ![a1, b1, a2, b2].into_iter().all(f64::is_finite) {
                return None;
            }

            let (s1, p1) = product_key(a1, b1);
            let (s2, p2) = product_key(a2, b2);
            Some(match s1.cmp(&s2) {
                std::cmp::Ordering::Less => -1,
                std::cmp::Ordering::Greater => 1,
                std::cmp::Ordering::Equal => match p1.cmp(&p2) {
                    std::cmp::Ordering::Less => -s1,
                    std::cmp::Ordering::Equal => 0,
                    std::cmp::Ordering::Greater => s1,
                },
            })
        }

        pub fn significand_exponent(value: f64) -> (u64, i32) {
            let bits = value.to_bits();
            let fraction = bits & ((1_u64 << 52) - 1);
            let exponent = ((bits >> 52) & 0x7ff) as i32;
            if exponent == 0 {
                (fraction, -1074)
            } else {
                (fraction | (1_u64 << 52), exponent - 1075)
            }
        }

        struct RectangleFrame {
            edge: [f64; 2],
            cursor: [f64; 2],
            normal: [f64; 2],
            length: f64,
            height: f64,
        }

        fn rectangle_frame(a: [f64; 2], b: [f64; 2], h: [f64; 2]) -> Option<RectangleFrame> {
            if !a.iter().chain(&b).chain(&h).all(|v| v.is_finite()) {
                return None;
            }
            let ([ax, ay], [bx, by], [hx, hy]) = (a, b, h);
            let (dx, dy, vx, vy) = (bx - ax, by - ay, hx - ax, hy - ay);
            let length = crate::math::det::hypot(dx, dy);
            if !(length.is_finite() && length > 0.0 && vx.is_finite() && vy.is_finite()) {
                return None;
            }
            let (nx, ny) = (-dy / length, dx / length);
            let height = nx * vx + ny * vy;
            height.is_finite().then_some(RectangleFrame {
                edge: [dx, dy],
                cursor: [vx, vy],
                normal: [nx, ny],
                length,
                height,
            })
        }

        pub fn plane_onto_line(
            origin: Point3,
            x: Vec3,
            y: Vec3,
            at: Point3,
            dir: Vec3,
        ) -> Option<(Point3, Vec3, Vec3)> {
            if ![origin, x, y, at, dir].into_iter().all(finite3) {
                return None;
            }
            let n = x.cross(y);
            let along = n - dir * dir.dot(n);
            if along.length() <= 1e-6 {
                return None;
            }
            let to = along.unitize().ok()?;
            let k = n.cross(to);
            let (sin, cos) = (k.length(), n.dot(to));
            let (x, y) = match k.unitize() {
                Ok(k) if sin > 1e-12 => {
                    let tilt = |v: Vec3| v * cos + k.cross(v) * sin + k * (k.dot(v) * (1.0 - cos));
                    (tilt(x), tilt(y))
                }
                _ => (x, y),
            };
            Some((origin - to * to.dot(origin - at), x, y))
        }

        pub fn rect_of_aspect(
            bl: Point3,
            br: Point3,
            top_left: Option<Point3>,
            normal: Vec3,
            aspect: f64,
        ) -> Option<[Point3; 4]> {
            let along = br - bl;
            let up = match top_left {
                Some(tl) => tl - bl,
                None => normal.cross(along) * aspect,
            };
            let (width, height) = (along.length(), up.length());
            let ok = width > 1e-9
                && height > 1e-9
                && width.is_finite()
                && height.is_finite()
                && along.cross(up).length() > 1e-6 * width * height;
            if !ok {
                return None;
            }
            Some([bl, br, br + up, bl + up])
        }

        pub fn rectangle_corner(
            [ax, ay]: [f64; 2],
            [hx, hy]: [f64; 2],
            centered: bool,
            square: bool,
            width: Option<f64>,
            height: Option<f64>,
        ) -> Option<[f64; 2]> {
            if ![ax, ay, hx, hy].iter().all(|v| v.is_finite())
                || !width
                    .into_iter()
                    .chain(height)
                    .all(|v| v.is_finite() && v > 0.0)
            {
                return None;
            }
            let (dx, dy) = (hx - ax, hy - ay);
            if !(dx.is_finite() && dy.is_finite()) {
                return None;
            }
            let scale = if centered { 0.5 } else { 1.0 };
            let (mut x, mut y) = (
                width.map_or_else(|| dx.abs(), |w| w * scale),
                height.map_or_else(|| dy.abs(), |h| h * scale),
            );
            if square && !(width.is_some() && height.is_some()) {
                let side = width.or(height).map_or_else(|| x.max(y), |s| s * scale);
                (x, y) = (side, side);
            }
            let corner = [
                ax + if dx < 0.0 { -x } else { x },
                ay + if dy < 0.0 { -y } else { y },
            ];
            let [cx, cy] = corner;
            (corner.iter().all(|v| v.is_finite()) && (!square || (cx != ax && cy != ay)))
                .then_some(corner)
        }

        pub fn rectangle_three_point_dimensions(
            a: [f64; 2],
            b: [f64; 2],
            h: [f64; 2],
        ) -> Option<(f64, f64)> {
            rectangle_frame(a, b, h).map(|frame| (frame.length, frame.height))
        }

        pub fn rectangle_three_point(
            a: [f64; 2],
            b: [f64; 2],
            h: [f64; 2],
            square: bool,
        ) -> Option<[[f64; 2]; 4]> {
            let RectangleFrame {
                edge: [dx, dy],
                cursor: [vx, vy],
                normal: [nx, ny],
                height,
                ..
            } = rectangle_frame(a, b, h)?;
            let ([ax, ay], [bx, by]) = (a, b);
            // For a square the unnormalised quarter turn is exact when the base coordinates are exact.
            let (ox, oy) = if square {
                let sign = if diff_products_sign(dx, vy, dy, vx)? < 0 {
                    -1.0
                } else {
                    1.0
                };
                (-dy * sign, dx * sign)
            } else {
                if height == 0.0 {
                    return None;
                }
                (nx * height, ny * height)
            };
            let far_b = [bx + ox, by + oy];
            let far_a = [ax + ox, ay + oy];
            let corners = [a, b, far_b, far_a];
            (corners.iter().flatten().all(|v| v.is_finite())
                && far_b != b
                && far_a != a
                && far_b != far_a)
                .then_some(corners)
        }

        pub fn fit_aspect(bl: Point3, br: Point3, tl: Point3, aspect: f64) -> Option<(f64, bool)> {
            let (along, up) = (br - bl, tl - bl);
            let normal = along.cross(up).unitize().ok()?;
            rect_of_aspect(bl, br, Some(tl), normal, aspect)?;
            let width = along.length();
            let height = width * aspect;
            let own = bl + normal.cross(along) * aspect;
            let stretched = (tl - own).length() > 1e-6 * (1.0 + width.max(height));
            Some((width, stretched))
        }

        pub fn offset_quad(
            corners: [Point3; 4],
            lift: f64,
        ) -> Option<(Vec3, [Point3; 4], [Point3; 4])> {
            if !(corners.iter().all(|p| finite3(*p)) && lift.is_finite()) {
                return None;
            }
            let [bl, br, _, tl] = corners;
            let normal = (br - bl).cross(tl - bl).unitize().ok()?;
            let off = normal * lift;
            Some((normal, corners.map(|p| p + off), corners.map(|p| p - off)))
        }

        pub fn parallelogram_point(corner: Point3, u: Vec3, v: Vec3, s: f64, t: f64) -> Point3 {
            corner + u * s + v * t
        }
    }

    /// Slice 3: rectangles, pinned pictures, decals and planes onto lines, against the kernel's
    /// code; and the exact sign of a difference of products.
    #[test]
    fn cad_geom_rectangles_and_planes_are_bit_identical_to_the_kernels() {
        let mut g = Gen(0x0003_CAD6);
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let b3 = |p: [f64; 3]| bits3(p);
        let b2 = |p: [f64; 2]| p.map(Canon::canon);
        for _ in 0..N {
            let (a, b, c, d, e) = (g.v(), g.v(), g.v(), g.v(), g.v());
            let (s, t, w) = (g.f(), g.f(), g.f());
            let (p2, q2, r2) = ([a[0], a[1]], [b[0], b[1]], [c[0], c[1]]);
            assert_eq!(
                cad_geom::exact::diff_products_sign(s, t, w, a[0]),
                before3::diff_products_sign(s, t, w, a[0])
            );
            assert_eq!(
                cad_geom::exact::significand_exponent(s),
                before3::significand_exponent(s)
            );
            let flags = g.next();
            let (centered, square) = (flags & 1 == 1, flags & 2 == 2);
            let (wid, hei) = (
                if flags & 4 == 4 { Some(t) } else { None },
                if flags & 8 == 8 { Some(w) } else { None },
            );
            assert_eq!(
                cad_geom::planar::rectangle_corner(p2, q2, centered, square, wid, hei).map(b2),
                before3::rectangle_corner(p2, q2, centered, square, wid, hei).map(b2)
            );
            assert_eq!(
                cad_geom::planar::rectangle_three_point_dimensions(p2, q2, r2)
                    .map(|(l, h)| (l.canon(), h.canon())),
                before3::rectangle_three_point_dimensions(p2, q2, r2)
                    .map(|(l, h)| (l.canon(), h.canon()))
            );
            assert_eq!(
                cad_geom::planar::rectangle_three_point(p2, q2, r2, square).map(|c| c.map(b2)),
                before3::rectangle_three_point(p2, q2, r2, square).map(|c| c.map(b2))
            );
            let tl = if flags & 16 == 16 { Some(c) } else { None };
            assert_eq!(
                cad_geom::affine::rect_of_aspect(a, b, tl, d, s).map(|c| c.map(b3)),
                before3::rect_of_aspect(v(a), v(b), tl.map(v), v(d), s)
                    .map(|c| c.map(|p| b3(p.to_array())))
            );
            assert_eq!(
                cad_geom::affine::fit_aspect(a, b, c, s).map(|(x, y)| (x.canon(), y)),
                before3::fit_aspect(v(a), v(b), v(c), s).map(|(x, y)| (x.canon(), y))
            );
            let quad = [a, b, c, d];
            assert_eq!(
                cad_geom::affine::offset_quad(quad, s).map(|(n, f, k)| (
                    b3(n),
                    f.map(b3),
                    k.map(b3)
                )),
                before3::offset_quad(quad.map(v), s).map(|(n, f, k)| (
                    b3(n.to_array()),
                    f.map(|p| b3(p.to_array())),
                    k.map(|p| b3(p.to_array()))
                ))
            );
            assert_eq!(
                b3(cad_geom::affine::parallelogram_point(a, b, c, s, t)),
                b3(before3::parallelogram_point(v(a), v(b), v(c), s, t).to_array())
            );
            // planes onto lines: unit square axes and a unit direction, often near the normal
            let x = cad_geom::vector::unit(b).unwrap_or([1.0, 0.0, 0.0]);
            let y =
                cad_geom::vector::unit(cad_geom::vector::cross(x, c)).unwrap_or([0.0, 1.0, 0.0]);
            let dir = if flags & 32 == 32 {
                cad_geom::vector::unit([
                    x[1] * y[2] - x[2] * y[1] + 1e-7 * s,
                    x[2] * y[0] - x[0] * y[2],
                    x[0] * y[1] - x[1] * y[0],
                ])
                .unwrap_or(e)
            } else {
                cad_geom::vector::unit(e).unwrap_or(e)
            };
            assert_eq!(
                cad_geom::affine::plane_onto_line(a, x, y, d, dir).map(|(o, p, q)| (
                    b3(o),
                    b3(p),
                    b3(q)
                )),
                before3::plane_onto_line(v(a), v(x), v(y), v(d), v(dir)).map(|(o, p, q)| (
                    b3(o.to_array()),
                    b3(p.to_array()),
                    b3(q.to_array())
                ))
            );
            // and the kernel's entry points, now over cad-geom
            assert_eq!(
                rectangle_three_point(p2, q2, r2, square).map(|c| c.map(b2)),
                before3::rectangle_three_point(p2, q2, r2, square).map(|c| c.map(b2))
            );
            assert_eq!(
                plane_onto_line(v(a), v(x), v(y), v(d), v(dir)).map(|(o, p, q)| (
                    b3(o.to_array()),
                    b3(p.to_array()),
                    b3(q.to_array())
                )),
                before3::plane_onto_line(v(a), v(x), v(y), v(d), v(dir)).map(|(o, p, q)| (
                    b3(o.to_array()),
                    b3(p.to_array()),
                    b3(q.to_array())
                ))
            );
        }
    }

    /// Slice 4's kernel code from before it called cad-geom, verbatim.
    pub mod before4 {

        use crate::math::Vec3;

        pub fn canonical_axis_direction(v: Vec3) -> Vec3 {
            let s = v;
            let coordinates = s.to_array();
            let largest = coordinates
                .iter()
                .fold(0.0_f64, |size, coordinate| size.max(coordinate.abs()));
            match coordinates
                .iter()
                .find(|coordinate| coordinate.abs() >= largest * (1.0 - 1e-9))
            {
                Some(coordinate) if *coordinate < 0.0 => -s,
                _ => s,
            }
        }

        pub fn unit_axis_direction(s: Vec3, min_length: f64) -> Option<Vec3> {
            let length = s.length();
            (length > min_length && length.is_finite())
                .then(|| canonical_axis_direction(s / length))
        }

        pub fn axis_squared_frame(x: Vec3, y: Vec3, noise: f64) -> Option<[Vec3; 2]> {
            if !(crate::math::finite3(x)
                && crate::math::finite3(y)
                && noise.is_finite()
                && noise >= 0.0)
            {
                return None;
            }
            let clean = |v: Vec3| {
                let c = |a: f64| if a.abs() < noise { 0.0 } else { a };
                Vec3::new(c(v.x), c(v.y), c(v.z)).unitize().ok()
            };
            let (x, y) = (clean(x)?, clean(y)?);
            x.cross(y).unitize().ok()?;
            Some([x, y])
        }
    }

    /// Slice 4: an axis's canonical sense, unit axis directions and axis-squared plane axes.
    #[test]
    fn cad_geom_axis_directions_are_bit_identical_to_the_kernels() {
        let mut g = Gen(0x0004_CAD6);
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let b3 = |p: [f64; 3]| bits3(p);
        for _ in 0..N {
            let (a, b) = (g.v(), g.v());
            // ties for the largest coordinate, and axes a hair off the world axes
            let a = match g.next() % 4 {
                0 => [a[0], -a[0], a[2]],
                1 => [1.0, 1e-13 * a[1], -1e-14 * a[2]],
                _ => a,
            };
            let (min, noise) = (g.f(), g.f().abs() * 1e-6);
            assert_eq!(
                b3(cad_geom::affine::canonical_axis_direction(a)),
                b3(before4::canonical_axis_direction(v(a)).to_array())
            );
            assert_eq!(
                b3(v(a).canonical_axis_direction().to_array()),
                b3(before4::canonical_axis_direction(v(a)).to_array())
            );
            assert_eq!(
                cad_geom::affine::unit_axis_direction(a, min).map(b3),
                before4::unit_axis_direction(v(a), min).map(|p| b3(p.to_array()))
            );
            assert_eq!(
                v(a).unit_axis_direction(min).map(|p| b3(p.to_array())),
                before4::unit_axis_direction(v(a), min).map(|p| b3(p.to_array()))
            );
            let fa = |o: Option<[Vec3; 2]>| o.map(|[p, q]| [b3(p.to_array()), b3(q.to_array())]);
            assert_eq!(
                cad_geom::affine::axis_squared_axes(a, b, noise).map(|[p, q]| [b3(p), b3(q)]),
                fa(before4::axis_squared_frame(v(a), v(b), noise))
            );
            assert_eq!(
                fa(Transform::axis_squared_frame(v(a), v(b), noise)),
                fa(before4::axis_squared_frame(v(a), v(b), noise))
            );
        }
    }

    /// Slice 5's kernel code from before it called cad-geom, verbatim on free functions.
    pub mod before5 {

        use crate::math::{det, Vec3, EFF_ZERO_SQ, PI};

        /// `Err(true)` for no length, `Err(false)` for no perpendicular.
        pub fn make_unit_ortho_vectors(
            v: Vec3,
            y_reference: Option<Vec3>,
        ) -> Result<[Vec3; 3], bool> {
            let x_axis = v.unitize().map_err(|_| true)?;
            if let Some(y_ref) = y_reference {
                let z_axis = x_axis.cross(y_ref);
                let len_sq = z_axis.length_squared();
                if len_sq > EFF_ZERO_SQ {
                    let z_axis = z_axis.unitize_or_z();
                    let y_axis = z_axis.cross(x_axis).unitize_or_z();
                    return Ok([x_axis, y_axis, z_axis]);
                }
            }
            let mut z_axis = x_axis.cross(Vec3::new(0.0, 1.0, 0.0));
            let len_sq = z_axis.length_squared();
            if len_sq < EFF_ZERO_SQ {
                z_axis = x_axis.cross(Vec3::new(0.0, 0.0, 1.0));
                if z_axis.length_squared() < EFF_ZERO_SQ {
                    return Err(false);
                }
            }
            let z_axis = z_axis.unitize_or_z();
            let y_axis = z_axis.cross(x_axis).unitize_or_z();
            Ok([x_axis, y_axis, z_axis])
        }

        pub fn signed_unit_angle(n: Vec3, start: Vec3, end: Vec3) -> Option<f64> {
            if ![n, start, end]
                .iter()
                .all(|v| (v.length_squared() - 1.0).abs() <= 1e-9)
                || n.dot(start).abs() > 1e-9
                || n.dot(end).abs() > 1e-9
            {
                return None;
            }
            let sin = n.dot(start.cross(end));
            let cos = start.dot(end).clamp(-1.0, 1.0);
            Some(if cos < 0.0 && sin.abs() < 1e-12 {
                PI
            } else {
                det::atan2(sin, cos)
            })
        }
    }

    /// Slice 5: orthonormal frames and signed angles between unit directions.
    #[test]
    fn cad_geom_frames_and_signed_angles_are_bit_identical_to_the_kernels() {
        let mut g = Gen(0x0005_CAD6);
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let b3 = |p: [f64; 3]| bits3(p);
        let fr = |r: Result<[Vec3; 3], bool>| r.map(|f| f.map(|p| b3(p.to_array())));
        for _ in 0..N {
            let (a, b) = (g.v(), g.v());
            // references along the vector, and vectors along the y axis
            let a = if g.next() % 5 == 0 {
                [1e-9 * a[0], a[1], 0.0]
            } else {
                a
            };
            let y_ref = match g.next() % 3 {
                0 => None,
                1 => Some([a[0] * 2.0, a[1] * 2.0, a[2] * 2.0]),
                _ => Some(b),
            };
            let new = cad_geom::vector::unit_ortho_vectors(a, y_ref)
                .map(|f| f.map(b3))
                .map_err(|e| e == cad_geom::vector::OrthoRefused::NoLength);
            assert_eq!(
                new,
                fr(before5::make_unit_ortho_vectors(v(a), y_ref.map(v))),
                "{a:?} {y_ref:?}"
            );
            assert_eq!(
                v(a).make_unit_ortho_vectors(y_ref.map(v))
                    .ok()
                    .map(|f| f.map(|p| b3(p.to_array()))),
                before5::make_unit_ortho_vectors(v(a), y_ref.map(v))
                    .ok()
                    .map(|f| f.map(|p| b3(p.to_array())))
            );
            // unit directions square to a unit normal, from random frames
            if let Ok([n, s, _]) = cad_geom::vector::unit_ortho_vectors(a, Some(b)) {
                let t = g.f();
                let (sn, cs) = (det::sin(t), det::cos(t));
                let e = cad_geom::vector::unit_or_z([s[0] * cs, s[1] * cs, s[2] * cs]);
                for (start, end) in [
                    (s, e),
                    (s, [-s[0], -s[1], -s[2]]),
                    (s, s),
                    (n, s),
                    (s, [s[0] * sn, s[1], s[2]]),
                ] {
                    assert_eq!(
                        cad_geom::vector::signed_unit_angle(n, start, end).map(Canon::canon),
                        before5::signed_unit_angle(v(n), v(start), v(end)).map(Canon::canon),
                        "{n:?} {start:?} {end:?}"
                    );
                    assert_eq!(
                        v(n).signed_unit_angle(v(start), v(end))
                            .ok()
                            .map(Canon::canon),
                        before5::signed_unit_angle(v(n), v(start), v(end)).map(Canon::canon)
                    );
                }
            }
        }
    }

    /// Slice 6's kernel code from before it called cad-geom, verbatim on free functions.
    pub mod before6 {

        use crate::geom::tol;
        use crate::math::{det, Vec3, EFF_ZERO_SQ, PI};

        fn sqrt(x: f64) -> f64 {
            if x <= 0.0 {
                0.0
            } else {
                det::sqrt(x)
            }
        }

        pub fn acos(x: f64) -> f64 {
            if x >= 1.0 {
                return 0.0;
            }
            if x <= -1.0 {
                return PI;
            }
            det::acos(x)
        }

        pub fn asin(x: f64) -> f64 {
            if x >= 1.0 {
                return PI / 2.0;
            }
            if x <= -1.0 {
                return -PI / 2.0;
            }
            det::asin(x)
        }

        pub fn angle_between(a: Vec3, o: Vec3) -> Option<f64> {
            let v1_len_sq = a.length_squared();
            let v2_len_sq = o.length_squared();
            if tol::is_zero_squared(v1_len_sq) || tol::is_zero_squared(v2_len_sq) {
                return None;
            }
            let dot_prep = a.dot(o);
            let dot_sign = if dot_prep < 0.0 { -1.0 } else { 1.0 };
            let dot_squared = (dot_prep * dot_prep) / v1_len_sq / v2_len_sq;
            let dot = dot_sign * sqrt(dot_squared);
            if dot_squared < 0.81 {
                Some(acos(dot))
            } else {
                let crs = a.cross(o);
                let crs_norm = crs.length_squared();
                let mag = sqrt(crs_norm / v1_len_sq / v2_len_sq);
                Some(if dot < 0.0 { PI - asin(mag) } else { asin(mag) })
            }
        }

        pub fn parallel_sense(a: Vec3, o: Vec3, ang_tol_deg: f64) -> (bool, Option<bool>) {
            let mut parallel = false;
            let mut anti = None;
            if a.length_squared() > EFF_ZERO_SQ && o.length_squared() > EFF_ZERO_SQ {
                let mut ang = angle_between(a, o).unwrap_or(0.0);
                if ang > PI / 2.0 {
                    ang = PI - ang;
                    anti = Some(true);
                } else {
                    anti = Some(false);
                }
                if ang < ang_tol_deg * (PI / 180.0) {
                    parallel = true;
                }
            }
            (parallel, anti)
        }

        pub fn with_sense_of(v: Vec3, like: Vec3) -> Option<Vec3> {
            let finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
            if !finite(v) || !finite(like) {
                return None;
            }
            if v.length_squared() <= EFF_ZERO_SQ || like.length_squared() <= EFF_ZERO_SQ {
                return None;
            }
            let scaled = |v: Vec3| v * (1.0 / v.x.abs().max(v.y.abs()).max(v.z.abs()));
            let anti = parallel_sense(scaled(v), scaled(like), 0.0).1?;
            Some(if anti { -v } else { v })
        }
    }

    /// Slice 6: angles between vectors and their sense, with the kernel's tolerance passed in.
    #[test]
    fn cad_geom_angles_and_senses_are_bit_identical_to_the_kernels() {
        let mut g = Gen(0x0006_CAD6);
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let zero_sq = crate::geom::tol::scaled_zero_sq();
        for _ in 0..N {
            let (a, b) = (g.v(), g.v());
            // near parallel and near antiparallel pairs, and tiny vectors
            let b = match g.next() % 5 {
                0 => [a[0] * (1.0 + 1e-12), a[1], -a[2] * 1e-13 + a[2]],
                1 => [-a[0], -a[1] * (1.0 - 1e-12), -a[2]],
                2 => [b[0] * 1e-13, b[1] * 1e-13, b[2] * 1e-13],
                _ => b,
            };
            let x = g.f();
            assert_eq!(
                cad_geom::vector::clamped_acos(x).canon(),
                before6::acos(x).canon(),
                "{x}"
            );
            assert_eq!(
                cad_geom::vector::clamped_asin(x).canon(),
                before6::asin(x).canon(),
                "{x}"
            );
            assert_eq!(
                cad_geom::vector::angle_between(a, b, zero_sq).map(Canon::canon),
                before6::angle_between(v(a), v(b)).map(Canon::canon),
                "{a:?} {b:?}"
            );
            assert_eq!(
                v(a).angle_between(v(b)).ok().map(Canon::canon),
                before6::angle_between(v(a), v(b)).map(Canon::canon)
            );
            let tol_deg = g.f().abs() % 10.0;
            assert_eq!(
                cad_geom::vector::parallel_sense(a, b, tol_deg, zero_sq),
                before6::parallel_sense(v(a), v(b), tol_deg),
                "{a:?} {b:?} {tol_deg}"
            );
            assert_eq!(
                v(a).parallel_sense(v(b), tol_deg),
                before6::parallel_sense(v(a), v(b), tol_deg)
            );
            assert_eq!(
                cad_geom::vector::with_sense_of(a, b, zero_sq).map(bits3),
                before6::with_sense_of(v(a), v(b)).map(|p| bits3(p.to_array())),
                "{a:?} {b:?}"
            );
            assert_eq!(
                v(a).with_sense_of(v(b)).map(|p| bits3(p.to_array())),
                before6::with_sense_of(v(a), v(b)).map(|p| bits3(p.to_array()))
            );
        }
    }

    /// The clamped arc functions at and one ulp either side of ±1, at ±0, and at NaN and the
    /// infinities: the old clamps and NaN behaviour exactly.
    #[test]
    fn clamped_arc_functions_keep_their_edges() {
        let up = |x: f64| f64::from_bits(x.to_bits() + 1);
        let down = |x: f64| f64::from_bits(x.to_bits() - 1);
        let edges = [
            1.0,
            up(1.0),
            down(1.0),
            -1.0,
            up(-1.0),
            down(-1.0),
            0.0,
            -0.0,
            f64::NAN,
            -f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        for x in edges {
            assert_eq!(
                cad_geom::vector::clamped_acos(x).canon(),
                before6::acos(x).canon(),
                "{x}"
            );
            assert_eq!(
                cad_geom::vector::clamped_asin(x).canon(),
                before6::asin(x).canon(),
                "{x}"
            );
            assert_eq!(
                crate::geom::vector3d::acos(x).canon(),
                before6::acos(x).canon(),
                "{x}"
            );
            assert_eq!(
                crate::geom::vector3d::asin(x).canon(),
                before6::asin(x).canon(),
                "{x}"
            );
        }
        // NaN stays NaN; past ±1 the clamps answer exactly (a negative's bits grow with its size,
        // so `up(-1.0)` is one ulp below -1)
        assert!(cad_geom::vector::clamped_acos(f64::NAN).is_nan());
        assert!(cad_geom::vector::clamped_asin(f64::NAN).is_nan());
        assert_eq!(cad_geom::vector::clamped_acos(up(1.0)), 0.0);
        assert_eq!(cad_geom::vector::clamped_acos(up(-1.0)), PI);
        assert_eq!(cad_geom::vector::clamped_asin(up(1.0)), PI / 2.0);
        assert_eq!(cad_geom::vector::clamped_asin(up(-1.0)), -PI / 2.0);
    }

    /// cad-geom's refusal reads as the kernel interface's refusal of the same input did.
    #[test]
    fn a_refusal_reads_invalid_argument() {
        assert_eq!(cad_geom::Refused.to_string(), "invalid argument");
    }
}
