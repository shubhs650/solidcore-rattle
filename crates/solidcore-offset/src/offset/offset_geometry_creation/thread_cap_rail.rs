// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_geometry_creation::thread_cap_rail` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset1::offset::offset_geometry_creation::thread_cap_rail::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

use super::{
    curve_of, store_curve, surface_of, Axis2Placement, ClassObject, Curve, CurveKind, Ellipse,
    Extent1d, KeepOld, Kernel, OffsetBrep, OffsetExecutive, OffsetGeometryCreation, Result,
    SolutionObject, Surface, SurfaceKind, TrimMode, Vec3,
};
use crate::offset::screw_reach::cap_contact;
use crate::query::curve_surface_gap::trim_image_gap_bound_within;

#[cfg(test)]
pub mod tests {

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

    use super::*;
    use crate::curve::ellipse::EllipseOptions;

    #[test]
    fn terminal_circle_moves_only_along_its_axis_within_the_contact_zone() {
        let arc = Ellipse::new_circle(
            &Kernel::default(),
            Vec3::ZERO,
            Vec3::X,
            Vec3::Y,
            Extent1d::from_min_max(0.0, 360.0),
            3.0,
            &EllipseOptions::default(),
        )
        .unwrap();
        let start = (Vec3::ZERO, Vec3::Z, 3.0);
        let tolerance = 1.0 / 1024.0;
        let zone = tolerance / 128.0;
        for axial in [0.0, -0.10, 0.15] {
            let shift = Vec3::Z * axial;
            assert_eq!(
                axial_shift(&arc, start, (shift, Vec3::Z, 3.0), tolerance),
                Some(shift)
            );
            for (error, fits) in [(zone / 2.0, true), (zone, true), (zone * 2.0, false)] {
                let displaced = shift + Vec3::X * error;
                assert_eq!(
                    axial_shift(&arc, start, (displaced, Vec3::Z, 3.0), tolerance).is_some(),
                    fits
                );
                assert_eq!(
                    axial_shift(&arc, start, (shift, Vec3::Z, 3.0 + error), tolerance).is_some(),
                    fits
                );
            }
            assert!(axial_shift(&arc, start, (shift, Vec3::Z, 2.7), tolerance).is_none());
            assert!(axial_shift(&arc, start, (shift, Vec3::X, 3.0), tolerance).is_none());
        }
    }
}
