// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::reach::opening` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::offset_executive::reach::opening::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeSet;

use super::opening_sides::{cut_off_at_both_ends, InsetOf};
use super::{
    along_line, edge_nurbs, edge_pieces, euclidean, exact_class, interval_maximum, mean_value,
    plan_of, plane_trace, point_and_tangent, quadric, roots, round_up, sqrt, Di, Dv, Exact,
    Implicit, Ivl, PieceBound, Plan, Slack, Trace,
};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::Ellipse;
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::kernel::Kernel;
use crate::nurbs::curve_enclosure::NurbsCurve;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::{p1 as eu, p2 as eu2, p3 as eu3};
use crate::topology::face::p2 as face2;
use crate::topology::{edge, loopuse, vertex, Brep, EdgeId, EdgeuseId, FaceId};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::geom::vector3d::Vec3;

    fn mid(v: Dv) -> [f64; 3] {
        [v.x.v.mid(), v.y.v.mid(), v.z.v.mid()]
    }

    fn near(got: [f64; 3], want: [f64; 3]) -> bool {
        got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-12)
    }

    /// The ruling of the cylinder r 4 about z in the meridian half-plane of (5, 0, 10) is
    /// the line x = 4, y = 0: its foot (4, 0, 10) is 1 from the point, and it runs along z.
    #[test]
    fn a_cylinders_ruling_is_the_line_beside_the_point() {
        let cylinder = Implicit::Cone {
            origin: Vec3::new(0.0, 0.0, 0.0),
            axis: Vec3::new(0.0, 0.0, 1.0),
            radius: 4.0,
            tan_angle: 0.0,
        };
        let line = ruling(Dv::constant(Vec3::new(5.0, 0.0, 10.0)), &cylinder).unwrap();
        assert!(near(mid(line.x0), [4.0, 0.0, 10.0]), "{:?}", mid(line.x0));
        assert!(near(mid(line.u), [0.0, 0.0, 1.0]), "{:?}", mid(line.u));
        assert!(line.foot2.v.lo <= 1.0 && 1.0 <= line.foot2.v.hi);
        // it meets the sphere r 5 about (0, 0, 10) at z = 7 and z = 13: tau = -3, 3
        let sphere = Implicit::Sphere {
            centre: Vec3::new(0.0, 0.0, 10.0),
            radius: 5.0,
        };
        let q = along_line(&sphere, &line).unwrap();
        let Plan::Roots {
            positive,
            roots: which,
        } = plan_of(&line, &q, &sphere, 1e-6)
        else {
            panic!("the ruling crosses the sphere");
        };
        let mut taus: Vec<f64> = roots(&q, positive)
            .into_iter()
            .flatten()
            .map(|t| t.v.mid())
            .collect();
        taus.sort_by(f64::total_cmp);
        assert_eq!(which.len(), 2);
        assert!(
            matches!(taus.as_slice(), [a, b] if (a + 3.0).abs() < 1e-12 && (b - 3.0).abs() < 1e-12),
            "{taus:?}"
        );
    }

    /// Two boxes 3 apart along x and 4 along z are 5 apart; boxes that overlap are 0 apart.
    #[test]
    fn the_gap_between_boxes_is_their_nearest_distance() {
        let a = ([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let b = ([4.0, 0.5, 5.0], [6.0, 2.0, 7.0]);
        assert!((box_gap(&a, &b) - 5.0).abs() < 1e-15 && (box_gap(&b, &a) - 5.0).abs() < 1e-15);
        let c = ([0.5, 0.5, 0.5], [3.0, 3.0, 3.0]);
        assert!(box_gap(&a, &c).abs() < 1e-15);
    }

    /// A cone's ruling: the cone r 2 at z = 0 widening by 1 per unit of z, about z. Beside
    /// the point (3, 0, 0) its ruling runs through (2, 0, 0) along (1, 0, 1) / sqrt 2; the
    /// point's foot on it is (2.5, 0, 0.5), sqrt 0.5 away. No ruling on the axis, where the
    /// meridian is not defined, nor for a sphere.
    #[test]
    fn a_cones_ruling_runs_along_its_slope() {
        let cone = Implicit::Cone {
            origin: Vec3::new(0.0, 0.0, 0.0),
            axis: Vec3::new(0.0, 0.0, 1.0),
            radius: 2.0,
            tan_angle: 1.0,
        };
        let line = ruling(Dv::constant(Vec3::new(3.0, 0.0, 0.0)), &cone).unwrap();
        assert!(near(mid(line.x0), [2.5, 0.0, 0.5]), "{:?}", mid(line.x0));
        let s = 0.5_f64.sqrt();
        assert!(near(mid(line.u), [s, 0.0, s]), "{:?}", mid(line.u));
        assert!((line.foot2.v.mid() - 0.5).abs() < 1e-12);
        assert!(ruling(Dv::constant(Vec3::new(0.0, 0.0, 1.0)), &cone).is_none());
        let sphere = Implicit::Sphere {
            centre: Vec3::new(0.0, 0.0, 0.0),
            radius: 1.0,
        };
        assert!(ruling(Dv::constant(Vec3::new(3.0, 0.0, 0.0)), &sphere).is_none());
    }
}
