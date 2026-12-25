// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::api_curve_ops` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep3::primitive::api_curve_ops::*;

use crate::curve::curve::p2::evaluate_continuity as curve_continuity;
use crate::curve::curve::p3::compute_crvs_normal;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::primitive::PrimitiveFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::topology::trimming_tools::order_curves_into_loops;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::primitive::api_curves::{create_circle, create_curve, create_rectangle};

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    #[test]
    fn interp_checks_inputs() {
        let pts = [p(0.0, 0.0, 0.0), p(1.0, 1.0, 0.0), p(2.0, 0.0, 0.0)];
        assert!(matches!(
            create_curve_interp_points(&pts, ParamMethod::Uniform),
            Err(SolidError::InvalidInput { .. })
        ));
        let dup = [
            p(0.0, 0.0, 0.0),
            p(0.0, 0.0, 0.0),
            p(1.0, 1.0, 0.0),
            p(2.0, 0.0, 0.0),
        ];
        assert!(matches!(
            create_curve_interp_points(&dup, ParamMethod::ChordLength),
            Err(SolidError::InvalidInput { .. })
        ));
        let ok = [
            p(0.0, 0.0, 0.0),
            p(1.0, 1.0, 0.0),
            p(2.0, 0.0, 0.0),
            p(3.0, 1.0, 0.0),
        ];
        assert!(create_curve_interp_points(&ok, ParamMethod::Centripetal).is_ok());
    }

    #[test]
    fn offset_of_a_straight_curve_stays_in_its_plane() {
        let k = Kernel::default();
        let pts: Vec<Point3> = (0..4).map(|i| p(f64::from(i) * 10.0, 0.0, 0.0)).collect();
        let line = Curve::from(create_curve(&pts).unwrap());
        let off = offset_curve(&k, &line, 2.0).unwrap();
        let interval = off.natural_interval();
        let start = off.evaluate_point(&k, interval.min()).unwrap();
        assert!(start.z.abs() < 1.0e-9);
        assert!((start.y.abs() - 2.0).abs() < 1.0e-6);
    }

    #[test]
    fn continuity_rejects_outside_parameters() {
        let k = Kernel::default();
        let c = Curve::from(create_circle(p(0.0, 0.0, 0.0), 5.0).unwrap());
        let ivl = c.natural_interval();
        assert!(evaluate_continuity(&k, &c, ivl.max() + 1.0).is_err());
        assert!(evaluate_continuity(&k, &c, f64::NAN).is_err());
        assert!(evaluate_continuity(&k, &c, ivl.evaluate(0.5)).is_ok());
    }

    #[test]
    fn compatible_and_order_need_two_curves() {
        let k = Kernel::default();
        assert!(make_curves_compatible(&mut []).is_err());
        let mut circles = vec![
            create_circle(p(0.0, 0.0, 0.0), 5.0).unwrap(),
            create_circle(p(0.0, 0.0, 5.0), 3.0).unwrap(),
        ];
        assert!(make_curves_compatible(&mut circles).is_ok());
        assert!(order_curves(&k, &[]).is_err());
        let rect: Vec<Curve> = create_rectangle(p(0.0, 0.0, 0.0), 10.0, 6.0)
            .unwrap()
            .into_iter()
            .map(Curve::from)
            .collect();
        let order = order_curves(&k, &rect).unwrap();
        assert_eq!(order.len(), 4);
    }
}
