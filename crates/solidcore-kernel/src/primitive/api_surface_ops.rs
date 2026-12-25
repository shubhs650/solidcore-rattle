// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::api_surface_ops` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep8::primitive::api_surface_ops::*;

use crate::curve::curve::Curve;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{Result, SolidError};
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    fn grid(rows: u32, cols: u32) -> Vec<Point3> {
        let mut v = Vec::new();
        for i in 0..rows {
            for j in 0..cols {
                v.push(p(f64::from(i), f64::from(j), f64::from(i * j) * 0.1));
            }
        }
        v
    }

    #[test]
    fn create_surface_checks_the_net() {
        assert!(matches!(
            create_surface(&grid(4, 4), 4, 5),
            Err(SolidError::InvalidInput { .. })
        ));
        assert!(matches!(
            create_surface(&grid(3, 4), 3, 4),
            Err(SolidError::InvalidInput { .. })
        ));
        assert!(matches!(
            create_surface(&[], u64::MAX, 2),
            Err(SolidError::InvalidInput { .. })
        ));
        assert!(create_surface(&grid(5, 7), 5, 7).is_ok());
    }

    #[test]
    fn corner_surface_and_offset() {
        let k = Kernel::default();
        let s = create_surface_from_corner_points(
            p(0.0, 0.0, 0.0),
            p(10.0, 0.0, 0.0),
            p(0.0, 10.0, 0.0),
            p(10.0, 10.0, 0.0),
        )
        .unwrap();
        let off = create_offset_surface(&k, &Surface::from(s), 2.0).unwrap();
        let pt = off
            .evaluate_point(&k, crate::geom::vector2d::Point2::new(0.5, 0.5))
            .unwrap();
        assert!((pt.z.abs() - 2.0).abs() < 1.0e-6);
    }
}
