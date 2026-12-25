// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p3::sweeps` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep8::primitive::primitive_creation::p3::sweeps::*;

use super::{construct::target, geometry::bspline_with_nurb, PrimitiveAccess};
use crate::curve::curve::Curve;
use crate::curve::curve::CurveKind;
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::geom_utility::{
    p1::{line_closest_point, line_point_distance},
    p2::ContinuityType,
};
use crate::geom::tol::scaled_zero2;
use crate::kernel::Kernel;
use crate::math::{max4, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::crv_basic::CONIC_ANGLE_TOL_DEG;
use crate::nurbs::math::{NOW, NOZ};
use crate::primitive::primitive_creation::p1::PrimitiveCreation;
use crate::surface::surf_of_revolution::p1::SurfOfRevolution;
use crate::surface::surface::Surface;
use crate::sweep::analytic_revolution::analytic_revolution;
use crate::sweep::rotational_sweep_geometry::{ends_on_axis, RotationalSweepGeometry};
use crate::sweep::topology_sweep::{
    engine::{check_sweep_repetitions, SweepTargets},
    geometry::SweepGeometry,
    SweepEntity, TopologySweep,
};
use crate::sweep::trans_sweep_geometry::TranslationalSweepGeometry;
use crate::topology::{BrepId, FaceId};
use cad_geom::interval::Ivl;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use crate::curve::curve::Curve;
    use crate::kernel::Kernel;
    use crate::math::{Point3, Vec3};
    use crate::primitive::api_curves;

    fn segment(a: [f64; 3], b: [f64; 3]) -> Curve {
        let [ax, ay, az] = a;
        let [bx, by, bz] = b;
        Curve::from(
            api_curves::create_line_segment(Point3::new(ax, ay, az), Point3::new(bx, by, bz))
                .expect("segment"),
        )
    }

    /// The on-axis tolerance of a surface of revolution is a finite, non-negative
    /// distance: NaN, infinity and a negative one are refused, not read as the default
    /// or as putting every point on the axis (#17204).
    #[test]
    fn issue_17204_on_axis_tolerance_must_be_finite() {
        use crate::surface::surf_of_revolution::p1::SurfOfRevolution;

        for tol in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0] {
            let k = Kernel::default();
            let line = segment([5.0, 0.0, 0.0], [5.0, 0.0, 5.0]);
            let r = SurfOfRevolution::create_canonical_off_axis(
                &k,
                line,
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
                false,
                tol,
            );
            assert!(r.is_err(), "tolerance {tol} accepted");
        }
    }
}
