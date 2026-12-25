// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::short_wall` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::offset_executive::short_wall::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::eliminated_strip::neighbour;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::kernel::Kernel;
use crate::math::{det, Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::implicit::AnalyticSupport;
use crate::topology::edge;
use crate::topology::face::p2 as face2;
use crate::topology::topology_traverser::face_edges;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId};

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;

    /// The issue's wall: the pocket's side x = 7.1 from its corner at y = 0 to the hole of
    /// radius 8 about (-0.3, 3.7). Inset by `d`, its ends are at y = -d and at
    /// 3.7 - sqrt((8 + d)^2 - (7.4 - d)^2), so it is empty from the `d` with
    /// (8 + d)^2 - (7.4 - d)^2 = (3.7 + d)^2, that is d^2 - 23.4 d + 4.45 = 0.
    #[test]
    fn a_pockets_short_side_beside_a_hole_closes_at_its_distance() {
        let corner = 3.7 - (64.0_f64 - 7.4 * 7.4).sqrt();
        let wall = |swap: bool| {
            let side = Section::Line {
                n: [1.0, 0.0],
                c: 7.1,
            };
            let bottom = Section::Line {
                n: [0.0, 1.0],
                c: 0.0,
            };
            let hole = Section::Circle {
                at: [-0.3, 3.7],
                r: 8.0,
                out: -1.0,
            };
            let q = [[7.1, 0.0], [7.1, corner]];
            if swap {
                Wall::new(side, [hole, bottom], [q[1], q[0]], 1e-3).unwrap()
            } else {
                Wall::new(side, [bottom, hole], q, 1e-3).unwrap()
            }
        };
        let event = (23.4 - (23.4_f64 * 23.4 - 4.0 * 4.45).sqrt()) / 2.0;
        for w in [wall(false), wall(true)] {
            assert!(!w.closes(event - 1e-4, 1e-6, 1e-3));
            assert!(w.closes(event + 1e-4, 1e-6, 1e-3));
            assert!(w.closes(3.6, 1e-6, 1e-3));
            let (length, _) = w.length(3.6, 1e-6).unwrap();
            let want = 3.7 - (11.6_f64 * 11.6 - 3.8 * 3.8).sqrt() + 3.6;
            assert!((length - want).abs() < 1e-9, "{length} not {want}");
        }
    }

    /// A hole of radius 6.4 about (-3.28, 6.3256) across the side x = 0 of a pocket whose
    /// bottom is y = 0. It reaches 0.0744 below the bottom, outside the pocket. Inset 4.6 its
    /// wall, 11 round, meets the side's at y = 6.3256 - sqrt(121 - 1.32^2) = -4.5949, above the
    /// corner at -4.6, and passes the bottom's at x = -3.28 - 1.277 and -3.28 + 1.277, both past
    /// the corner at -4.6. Inset 1, it meets the side's at -0.714 and stays above the bottom's
    /// beyond it: 6.3256 - 7.4 is -1.0744, at x = -3.28, before the corner at -1.
    #[test]
    fn a_hole_that_comes_back_out_past_the_corner_is_seen() {
        let side = Section::Line {
            n: [1.0, 0.0],
            c: 0.0,
        };
        let bottom = Section::Line {
            n: [0.0, 1.0],
            c: 0.0,
        };
        let hole = Section::Circle {
            at: [-3.28, 6.3256],
            r: 6.4,
            out: -1.0,
        };
        let corner = 6.3256 - (6.4_f64 * 6.4 - 3.28 * 3.28).sqrt();
        let up = Wall::new(side, [bottom, hole], [[0.0, 0.0], [0.0, corner]], 1e-3).unwrap();
        let down = Wall::new(side, [hole, bottom], [[0.0, corner], [0.0, 0.0]], 1e-3).unwrap();
        for w in [up, down] {
            assert!(w.comes_back_out(4.6, 1e-6));
            assert!(!w.comes_back_out(1.0, 1e-6));
            assert!(!w.closes(4.6, 1e-6, 1e-3));
            assert!(w.closes(3.0, 1e-6, 1e-3));
        }
    }

    /// Two convex corners are a strip of the neighbours' wedge, two reentrant ones the end of a
    /// slot, which grows: neither is this event.
    #[test]
    fn a_wall_between_two_corners_of_one_kind_is_left_alone() {
        let side = Section::Line {
            n: [1.0, 0.0],
            c: 0.0,
        };
        let q = [[0.0, 0.0], [0.0, 1.0]];
        for s in [1.0, -1.0] {
            let below = Section::Line {
                n: [0.0, -s],
                c: 0.0,
            };
            let above = Section::Line { n: [0.0, s], c: s };
            assert!(Wall::new(side, [below, above], q, 1e-3).is_none());
        }
    }

    /// The short piece of a second hole's wall between a pocket's side and the first hole.
    #[test]
    fn a_short_round_wall_closes_too() {
        // the round wall of radius 5 about the origin, from the line y = 0 (the void above
        // it) to a hole of radius 3 that meets it 0.1 rad further on at a turn of 0.4 rad.
        // Inset by d, the ends are at the angles -asin(d / R) and, by the triangle of the two
        // centres, a - acos((D^2 + R^2 - r^2) / (2 D R)), with R = 5 + d and r = 3 + d
        let round = Section::Circle {
            at: [0.0, 0.0],
            r: 5.0,
            out: -1.0,
        };
        let line = Section::Line {
            n: [0.0, 1.0],
            c: 0.0,
        };
        let end = [5.0 * det::cos(0.1), 5.0 * det::sin(0.1)];
        let at = [end[0] + 3.0 * det::cos(0.5), end[1] + 3.0 * det::sin(0.5)];
        let hole = Section::Circle {
            at,
            r: 3.0,
            out: -1.0,
        };
        let w = Wall::new(round, [line, hole], [[5.0, 0.0], end], 1e-3).unwrap();
        let apart = dot(at, at).sqrt();
        for d in [0.0_f64, 0.1, 0.5, 2.0] {
            let (big, small) = (5.0 + d, 3.0 + d);
            let second = det::atan2(at[1], at[0])
                - det::acos((apart * apart + big * big - small * small) / (2.0 * apart * big));
            let want = big * (second + det::asin(d / big));
            let (length, _) = w.length(d, 1e-6).unwrap();
            assert!((length - want).abs() < 1e-9, "{d}: {length} not {want}");
            assert_eq!(w.closes(d, 1e-6, 1e-3), want < 0.0, "{d}");
        }
    }
}
