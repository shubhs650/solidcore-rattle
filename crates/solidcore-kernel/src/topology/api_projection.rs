// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::api_projection` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep4::topology::api_projection::*;
pub use ::solidcore_brep7::topology::api_projection::*;

use crate::blend::hcr::{Hcr, HcrOptions};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_INVALID_INPUT};
use crate::geom::assert_array::labels::{EDGEUSE_TYPE, EDGE_TYPE};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::tol::{zone_tol_3d, SmallTopoType, ZONE_TOL_3D};
use crate::kernel::Kernel;
use crate::math::{min2, Point3, Vec3, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, ProjectionType};
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::api_files::add_curve_output_slots;
use crate::topology::brep::p1::{create_parallel_projection_curves, ParallelProjectionOptions};
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::Brep;
use crate::EntityRef;

#[cfg(test)]
pub mod tests {
use crate::methods::*;

    use super::*;
    use crate::error::SM_ERR_INVALID_INPUT;

    fn code(r: &Result<()>) -> Option<i32> {
        match r {
            Err(e) => e.upstream_status(),
            Ok(()) => None,
        }
    }

    #[test]
    fn null_and_zero_inputs() {
        let mut k = Kernel::default();
        let mut out = vec![None];
        let r = project_brep_onto_plane(&mut k, None, Vec3::ZERO, Vec3::Z, &mut out);
        assert_eq!(code(&r), Some(SM_ERR_INVALID_INPUT));
        let b = crate::primitive::api_primitives::create_box(&mut k, Vec3::ZERO, 1.0, 2.0, 3.0)
            .unwrap();
        let r = project_brep_onto_plane(&mut k, Some(&b), Vec3::ZERO, Vec3::ZERO, &mut out);
        assert_eq!(code(&r), Some(SM_ERR_INVALID_INPUT));
        let r = create_silhouette_curves(&mut k, None, Vec3::ZERO, Vec3::ZERO, &mut out);
        assert_eq!(code(&r), Some(SM_ERR_INVALID_INPUT));
        let r = create_silhouette_curves(&mut k, None, Vec3::ZERO, Vec3::Z, &mut out);
        assert!(matches!(r, Err(SolidError::InvalidInput { .. })));
        let r = project_curve_onto_brep(&k, None, None, Vec3::Z, &mut out);
        assert_eq!(code(&r), Some(SM_ERR_INVALID_INPUT));
        let r = project_curve_onto_surface(&k, None, None, SurfaceProjection::default());
        assert_eq!(code(&r), Some(SM_ERR_INVALID_INPUT));
        assert_eq!(out.len(), 1);
    }

    /// Each missing or unusable argument gives its own cause, with upstream's status.
    #[test]
    fn each_missing_argument_names_its_cause() {
        use crate::error::topology::TopologyFailure as T;
        let cause = |r: &Result<()>| {
            r.as_ref()
                .err()
                .and_then(SolidError::topology_failure)
                .copied()
        };
        let mut k = Kernel::default();
        let mut out = vec![None];
        let r = project_brep_onto_plane(&mut k, None, Vec3::ZERO, Vec3::Z, &mut out);
        assert_eq!(cause(&r), Some(T::NoBrepGiven));
        let mut b = crate::primitive::api_primitives::create_box(&mut k, Vec3::ZERO, 1.0, 2.0, 3.0)
            .unwrap();
        let r = project_brep_onto_plane(&mut k, Some(&b), Vec3::ZERO, Vec3::ZERO, &mut out);
        assert_eq!(cause(&r), Some(T::ZeroLengthVector));
        assert!(r.as_ref().err().and_then(SolidError::cause).is_some());
        let r = project_curve_onto_brep(&k, None, None, Vec3::Z, &mut out);
        assert_eq!(cause(&r), Some(T::NoBrepGiven));
        let r = project_curve_onto_brep(&k, Some(&mut b), None, Vec3::Z, &mut out);
        assert_eq!(code(&r), Some(SM_ERR_INVALID_INPUT));
        assert_eq!(cause(&r), Some(T::NoCurveGiven));
        let r = project_curve_onto_surface(&k, None, None, SurfaceProjection::default());
        assert_eq!(cause(&r), Some(T::NoCurveGiven));
        let line =
            BSplineCurve::create_line_segment(3, Point3::ZERO, Point3::new(1.0, 0.0, 0.0)).unwrap();
        let r = project_curve_onto_surface(&k, Some(&line), None, SurfaceProjection::default());
        assert_eq!(code(&r), Some(SM_ERR_INVALID_INPUT));
        assert_eq!(cause(&r), Some(T::NoSurfaceGiven));
        assert_eq!(out.len(), 1);
    }

    #[test]
    fn an_owned_conic_without_nurb_projects_the_nurb_of_its_owner() {
        use crate::curve::ellipse::Ellipse;
        let k = Kernel::default();
        let frame = Axis2Placement::default();
        let owner = Some(ObjectRef {
            type_code: 16016,
            key: ObjectKey(7),
        });
        let tol = 1.0e-3;
        let (point, normal, direction) = (Vec3::ZERO, Vec3::Z, Vec3::new(0.0, 0.0, -1.0));

        // the circle's NURB as its edge owner makes it
        let mut reference = Ellipse::create_canonical_circle(&k, &frame, 2.0, None, None).unwrap();
        reference
            .make_nurb_owned_with_edge_tol(&k, owner, Some(tol))
            .unwrap();
        let expected = reference
            .base()
            .create_plane_projection(ProjectionType::Parallel, point, normal, direction)
            .unwrap();

        // the same circle without its NURB, owned by that edge (tolerance recorded)
        let mut bare = Ellipse::create_canonical_circle(&k, &frame, 2.0, None, None).unwrap();
        bare.base_mut().nurb = None;
        let mut curve = Curve::from(bare);
        let _ = curve.set_owner(owner, None);
        curve.set_owner_zone_tol_3d(Some(tol));
        assert!(matches!(curve.kind(), CurveKind::Ellipse(e) if e.base().gw_nurb().is_none()));

        let projected = plane_projection(&k, &curve, point, normal, direction).unwrap();
        let CurveKind::BSpline(p) = projected.kind() else {
            panic!("the projection is a B-spline");
        };
        assert_eq!(
            p.control_points().unwrap(),
            expected.control_points().unwrap()
        );
        // without the recorded edge tolerance the edge cannot be reached: an error, not a
        // deferral and not an unowned NURB
        let mut bare = Ellipse::create_canonical_circle(&k, &frame, 2.0, None, None).unwrap();
        bare.base_mut().nurb = None;
        let mut curve = Curve::from(bare);
        let _ = curve.set_owner(owner, None);
        let r = plane_projection(&k, &curve, point, normal, direction);
        assert!(matches!(r, Err(SolidError::InvalidInput { .. })));
    }
}
