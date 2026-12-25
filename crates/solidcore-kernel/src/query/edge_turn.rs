// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::edge_turn` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep2::query::edge_turn::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::error::{Result, SolidError};
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::interval_vector::{cross as cross_ivl, dot as dot_ivl, norm as norm_ivl};
use crate::geom::vector2d::Vec2;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Vec3, PI};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::UNIT;
use crate::query::tangent_edge::face_use_normal;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{evaluate_binormal, BinormalOptions};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

#[cfg(test)]
pub mod coaxial_tests {

    use super::*;

    const X: (f64, f64) = (1e-6, 1e-9);

    #[test]
    fn stretches_of_one_line_overlap_whatever_the_direction_sign() {
        let a = (
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            (-10.0, 0.0),
        );
        // Reversed axis from z = 5: its 2..12 is z in -7..3.
        let b = (
            Vec3::new(0.0, 0.0, 5.0),
            Vec3::new(0.0, 0.0, -1.0),
            (2.0, 12.0),
        );
        assert!((coaxial_overlap(a, b, X.0, X.1) - 7.0).abs() < 1e-9);
        assert!((coaxial_overlap(b, a, X.0, X.1) - 7.0).abs() < 1e-9);
    }

    #[test]
    fn apart_off_axis_or_tilted_is_nothing() {
        let a = (
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            (-10.0, 0.0),
        );
        let apart = (
            Vec3::new(0.0, 0.0, 5.0),
            Vec3::new(0.0, 0.0, -1.0),
            (2.0, 4.0),
        );
        let off = (
            Vec3::new(1.0, 0.0, 5.0),
            Vec3::new(0.0, 0.0, -1.0),
            (2.0, 12.0),
        );
        let tilted = (
            Vec3::new(0.0, 0.0, 5.0),
            Vec3::new(0.01, 0.0, -1.0),
            (2.0, 12.0),
        );
        let none = (
            Vec3::new(0.0, 0.0, 5.0),
            Vec3::new(0.0, 0.0, 0.0),
            (2.0, 12.0),
        );
        for b in [apart, off, tilted, none] {
            assert_eq!(coaxial_overlap(a, b, X.0, X.1), 0.0);
        }
    }
}

#[cfg(test)]
pub mod hole_measure_tests {

    use super::*;

    #[test]
    fn angles_between_directions_are_exact_for_tiny_leans() {
        let z = Vec3::new(0.0, 0.0, 1.0);
        assert!(angle_between_deg(z, Vec3::new(0.0, 0.0, 3.0)).abs() < 1e-12);
        assert!((angle_between_deg(z, Vec3::new(1.0, 0.0, 0.0)) - 90.0).abs() < 1e-12);
        assert!((angle_between_deg(z, Vec3::new(0.0, 0.0, -2.0)) - 180.0).abs() < 1e-12);
        let tiny = 1e-6;
        let got = angle_between_deg(z, Vec3::new(tiny, 0.0, 1.0));
        assert!((got - tiny * 180.0 / PI).abs() < 1e-12, "{got}");
    }

    #[test]
    fn a_point_lies_its_distance_square_to_a_line_and_a_cone_widens_by_its_tangent() {
        let d = distance_to_line(
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(4.0, 5.0, 9.0),
        );
        assert!((d - 5.0).abs() < 1e-12);
        assert!((cone_radius(5.0, PI / 4.0) - 5.0).abs() < 1e-12);
    }
}
