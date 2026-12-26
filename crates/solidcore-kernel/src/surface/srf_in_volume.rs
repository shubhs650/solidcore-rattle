// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::srf_in_volume` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::surface::srf_in_volume::*;
pub use ::solidcore_geometry5::surface::srf_in_volume::*;
pub use ::solidcore_geometry6::surface::srf_in_volume::*;
pub use ::solidcore_geometry8::surface::srf_in_volume::*;
pub use ::solidcore_geometry9::surface::srf_in_volume::*;
pub use ::solidcore_geometry10::surface::srf_in_volume::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::determinate_4x4;
use crate::geom::object::NotifyOperation;
use crate::geom::tol::is_zero;
use crate::geom::transform::Transform;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::{
    check_geometry_nesting, is_kind_of as surface_is_kind_of, NestedGeometry, Surface, SurfaceKind,
    B_SPLINE_SURFACE_TYPE, MAX_GEOMETRY_NESTING, SRF_IN_VOLUME_TYPE,
};
use crate::surface::volume::p1::{
    lift_first_derivative_srf, lift_second_derivative_srf, lift_third_derivative_srf,
};
use crate::surface::volume::{EvalOptions, Volume, VolumeKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};
use crate::topology::geometry_write::write_surface_at;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::surface::plane::Plane;
    use crate::surface::twist_volume::TwistVolume;

    #[test]
    fn ssi_derivative_order_bitwise_equality() {
        let k = Kernel::default();
        let plane = Plane::from_normal(Vec3::ZERO, Vec3::Z);
        let volume = TwistVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 4.0, 1e-3);
        let surface = SrfInVolume::new(&k, Surface::from(plane), true, volume, 0, 3).unwrap();
        for u in [0.0, 0.3, 0.75, 1.0] {
            for v in [0.0, 0.7, 1.0] {
                for side in [Side::Left, Side::Right] {
                    let flags = EvaluateFlags {
                        u_side: side,
                        v_side: side,
                        only_upper_half: true,
                        non_zero_tangents: true,
                    };
                    let uv = Point2::new(u, v);
                    let a = surface.evaluate(&k, uv, 1, 1, flags).unwrap();
                    let b = surface.evaluate(&k, uv, 2, 2, flags).unwrap();
                    for (i, j) in [(0, 0), (1, 0), (0, 1)] {
                        let a = a[i][j];
                        let b = b[i][j];
                        assert_eq!(
                            [a.x.to_bits(), a.y.to_bits(), a.z.to_bits()],
                            [b.x.to_bits(), b.y.to_bits(), b.z.to_bits()],
                            "surface in volume uv={uv:?}, entry=({i},{j})"
                        );
                    }
                }
            }
        }
    }

    /// `Evaluate(uv, 0, 0, .., bOnlyUpperHalf = FALSE)` runs the second-derivative
    /// branch, writes `Duv` past the requested matrix (skipped here) and succeeds.
    #[test]
    fn point_evaluation_without_upper_half_succeeds() {
        let k = &Kernel::default();
        let plane = Plane::from_normal(Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0));
        let volume = TwistVolume::create(
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
            4.0,
            1e-3,
        );
        let siv =
            SrfInVolume::new(&Kernel::default(), Surface::from(plane), true, volume, 0, 3).unwrap();
        let uv = Point2::new(0.3, 0.7);
        let flags = EvaluateFlags {
            only_upper_half: false,
            ..EvaluateFlags::default()
        };
        let d = siv.evaluate(k, uv, 0, 0, flags).unwrap();
        let p = siv.evaluate_point(k, uv).unwrap();
        assert_eq!(d.first().and_then(|r| r.first()).copied(), Some(p));
    }

    /// `SmSrfInVolume::ConvertUVFromSTEPToNURBS` / `ConvertUVFromNURBSToSTEP`
    /// (`SmSrfInVolume.h`) forward to the base surface: through the `Surface`
    /// dispatch, a surface in volume over a cone converts as the cone does, not as the
    /// identity.
    #[test]
    fn surface_dispatch_converts_uv_like_the_base_surface() {
        let k = &Kernel::default();
        let cone = crate::surface::cone::Cone::create_canonical(
            k,
            &Axis2Placement::IDENTITY,
            2.0,
            1.0,
            3.0,
            false,
            false,
        )
        .unwrap();
        let base = Surface::from(cone);
        let volume = TwistVolume::create(
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
            4.0,
            1e-3,
        );
        let siv = Surface::from(SrfInVolume::new(k, base.clone(), true, volume, 0, 3).unwrap());
        let uv = Point2::new(1.1, 0.4);
        let to_nurbs = base.convert_uv_from_step_to_nurbs(k, uv).unwrap();
        assert_ne!(to_nurbs, uv);
        assert_eq!(siv.convert_uv_from_step_to_nurbs(k, uv).unwrap(), to_nurbs);
        let to_step = base.convert_uv_from_nurbs_to_step(k, uv).unwrap();
        assert_ne!(to_step, uv);
        assert_eq!(siv.convert_uv_from_nurbs_to_step(k, uv).unwrap(), to_step);
    }
}
