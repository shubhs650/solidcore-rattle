// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_geometry_creation::thread_separator` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::offset_geometry_creation::thread_separator::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::thread_corner::ThreadCornerEnd;
use super::{
    b_spline_part, curve_of, dangling, store_curve, surface_of, ClassObject, KeepOld, OffsetBrep,
    OffsetExecutive, OffsetGeometryCreation, SolutionObject,
};
use crate::error::Result;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::surface::procedural_blend::exact::circle_round_torus;
use crate::surface::procedural_sweep::meridian_separator::{
    build_meridian_separator, controls_in_meridian,
};
use crate::surface::procedural_sweep::section_order::coaxial_cylinder_radius;
use crate::surface::procedural_sweep::ProceduralSweep;
use crate::surface::surface::SurfaceKind;
use solidcore_kernel::blend::fillet_section::interval::Ivl;

#[cfg(test)]
pub mod cap_meridian_tests {

    use super::*;
    #[test]
    fn both_cap_positions_follow_the_target_circle_on_the_same_meridian() {
        let c = Vec3::new(17.0, 13.0, -29.0);
        let before = (c, Vec3::Y, 3.0);
        for shift in [0.0, -0.125, 0.125] {
            let target = c + Vec3::Y * shift;
            let (r, p) =
                moved_cap_meridian(before, (target, -Vec3::Y, 3.25), c + Vec3::X * 3.0, 0.125)
                    .unwrap();
            assert_eq!(r, Vec3::X);
            assert_eq!(p, target + Vec3::X * 3.25);
        }
    }

    #[test]
    fn a_vertex_outside_the_source_circle_zone_has_no_transferred_azimuth() {
        let tol = 0.125;
        let c = (Vec3::ZERO, Vec3::Z, 4.0);
        for (error, fits) in [(0.015625, true), (0.03125, true), (0.0625, false)] {
            for p in [
                Vec3::new(4.0 + error, 0.0, 0.0),
                Vec3::new(4.0, 0.0, -error),
            ] {
                assert_eq!(moved_cap_meridian(c, c, p, tol).is_some(), fits);
            }
        }
        assert!(moved_cap_meridian(c, c, Vec3::Z, tol).is_none());
    }

    #[test]
    fn an_unrelated_shift_or_tilt_does_not_transfer_a_meridian() {
        let tol = 0.125;
        let c = (Vec3::ZERO, Vec3::Z, 4.0);
        let p = Vec3::X * 4.0;
        for (shift, fits) in [(0.0078125, true), (0.015625, true), (0.03125, false)] {
            assert_eq!(
                moved_cap_meridian(c, (Vec3::Y * shift, Vec3::Z, 4.0), p, tol).is_some(),
                fits
            );
        }
        assert!(moved_cap_meridian(c, (Vec3::ZERO, Vec3::X, 4.0), p, tol).is_none());
    }
}
