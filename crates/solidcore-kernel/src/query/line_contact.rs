// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::line_contact` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep7::query::line_contact::*;

use crate::curve::curve::{p8::CurveIntersectOptions, Curve};
use crate::curve::line::Line;
use crate::geom::extent3d::Extent3d;
use crate::geom::solution_array::SolutionType;
use crate::geom::tol::within_contact_tol;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::math::gamma;
use crate::query::api_queries::{brep_bounding_box, face_bounding_box, get_faces};
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::implicit::AnalyticSupport;
use crate::surface::surface::p4::NoObject;
use crate::topology::edge;
use crate::topology::face;
use crate::topology::{Brep, FaceId};
use crate::{Point3, Result, SolidError, Vec3};

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
pub mod tests {

    use super::*;
    use crate::kernel::CancelToken;
    use crate::primitive::api_primitives::create_cylinder;
    use crate::topology::brep::p3::brep_copy;

    #[test]
    fn cancelled_or_out_of_fuel_query_propagates_error_instead_of_false() {
        let mut setup = Kernel::default();
        let base_a = create_cylinder(&mut setup, Point3::new(0.0, 0.0, 0.0), 5.0, 20.0).unwrap();
        let base_b = create_cylinder(&mut setup, Point3::new(10.0, 0.0, 0.0), 5.0, 20.0).unwrap();

        // Sanity check: uncancelled query succeeds with true.
        let mut a = brep_copy(&mut setup, &base_a).unwrap();
        let mut b = brep_copy(&mut setup, &base_b).unwrap();
        assert!(bodies_touch_along_line(&mut setup, &mut a, &mut b, 1e-5).unwrap());

        // Every poll budget before completion (covering entry, brep_bounding_box, collect_faces,
        // face_bounding_box, and the generator walker) must return Cancelled, never Ok(false).
        let mut saw_cancelled = false;
        for polls in 0..=40 {
            let mut k = Kernel::default();
            let mut a = brep_copy(&mut k, &base_a).unwrap();
            let mut b = brep_copy(&mut k, &base_b).unwrap();
            k.cancel = Some(CancelToken::after_polls(polls));
            match bodies_touch_along_line(&mut k, &mut a, &mut b, 1e-5) {
                Err(SolidError::Cancelled { .. }) => saw_cancelled = true,
                Ok(true) => break,
                other => panic!("polls={polls}: expected Cancelled or Ok(true), got {other:?}"),
            }
        }
        assert!(
            saw_cancelled,
            "must have exercised cancellation at least once"
        );

        // Same guarantee for OutOfFuel across every fuel budget before completion.
        let mut saw_out_of_fuel = false;
        for fuel in 0..=40 {
            let mut k = Kernel::default();
            let mut a = brep_copy(&mut k, &base_a).unwrap();
            let mut b = brep_copy(&mut k, &base_b).unwrap();
            k.cancel = Some(CancelToken::with_fuel(fuel));
            match bodies_touch_along_line(&mut k, &mut a, &mut b, 1e-5) {
                Err(SolidError::OutOfFuel { .. }) => saw_out_of_fuel = true,
                Ok(true) => break,
                other => panic!("fuel={fuel}: expected OutOfFuel or Ok(true), got {other:?}"),
            }
        }
        assert!(
            saw_out_of_fuel,
            "must have exercised out-of-fuel at least once"
        );
    }
}
