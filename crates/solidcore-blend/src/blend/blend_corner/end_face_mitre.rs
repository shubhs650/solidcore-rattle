// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::end_face_mitre` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend2::blend::blend_corner::end_face_mitre::*;
pub use ::solidcore_blend3::blend::blend_corner::end_face_mitre::*;
pub use ::solidcore_blend4::blend::blend_corner::end_face_mitre::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{
    bad_input, bad_setup, edge_use_without_edge, edge_without_curve, face_without_surface,
    missing_defect, solver_input, unbuildable,
};
use crate::blend::fillet_corner::p1::{face_by_two_edgeuses, test_g1_continuity};
use crate::blend::fillet_corner::p3::FilletCorner;
use crate::blend::fillet_corner::topology::{find_side_edgeuse, same_convexity_edges};
use crate::blend::fillet_geom::p1::{FilStatus, FilletBrep, FilletGeomId};
use crate::blend::fillet_geom::p2::rails_cross_beside_vertex;
use crate::blend::fillet_geom::p4::rail_crossing_nearest;
use crate::blend::fillet_solver::p1::FilletSolver;
use crate::curve::curve::Curve;
use crate::error::blend::{
    BlendFailure, CornerInput, CornerShape, CornerStep, FilletSetUp, SolverFailure,
};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::zone_tol3d;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, Brep, EdgeuseId, FaceId, VertexId};
use std::collections::BTreeMap;

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::math::{Vec2, Vec3};
    use crate::surface::plane::Plane;

    /// The plane through `origin` spanned by the unit vectors `x` and `y`, 20 each way.
    fn plane(origin: Point3, x: Vec3, y: Vec3) -> Surface {
        Surface::from(Plane::new(
            origin,
            x,
            y,
            Vec2::new(1.0, 1.0),
            &Extent2d::from_bounds(-20.0, -20.0, 20.0, 20.0),
        ))
    }

    /// The planes x = 1, y = 2 and x + y + z = 6 meet in the one point (1, 2, 3); from the
    /// origin, which is on none of them, the solve finds it on all three.
    #[test]
    fn three_planes_meet_at_their_common_point() {
        let k = Kernel::default();
        let (ex, ey, ez) = (
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let r = 0.5_f64.sqrt();
        let s = 6.0_f64.sqrt();
        let round0 = plane(Point3::new(1.0, 0.0, 0.0), ey, ez);
        let round1 = plane(Point3::new(0.0, 2.0, 0.0), ez, ex);
        let end = plane(
            Point3::new(2.0, 2.0, 2.0),
            Vec3::new(r, -r, 0.0),
            Vec3::new(1.0 / s, 1.0 / s, -2.0 / s),
        );
        let CommonPoint {
            point,
            uvs,
            domains,
        } = common_point(&k, &round0, &round1, &end, Point3::new(0.0, 0.0, 0.0), 1e-9)
            .unwrap()
            .unwrap();
        assert!(
            point.distance(Point3::new(1.0, 2.0, 3.0)) < 1e-12,
            "{point:?}"
        );
        // (1, 2, 3) is at (y, z) = (2, 3) on x = 1 and at (z, x) = (3, 1) on y = 2
        assert!(uvs[0].distance(Point2::new(2.0, 3.0)) < 1e-12, "{uvs:?}");
        assert!(uvs[1].distance(Point2::new(3.0, 1.0)) < 1e-12, "{uvs:?}");
        assert!(strictly_inside(&domains[0], uvs[0]) && strictly_inside(&domains[1], uvs[1]));
    }

    /// Two parallel planes have no common point with a third: none is found.
    #[test]
    fn parallel_rounds_have_no_common_point() {
        let k = Kernel::default();
        let (ex, ey, ez) = (
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let round0 = plane(Point3::new(1.0, 0.0, 0.0), ey, ez);
        let round1 = plane(Point3::new(2.0, 0.0, 0.0), ey, ez);
        let end = plane(Point3::new(0.0, 0.0, 3.0), ex, ey);
        let found =
            common_point(&k, &round0, &round1, &end, Point3::new(0.0, 0.0, 0.0), 1e-9).unwrap();
        assert!(found.is_none());
    }

    /// Only this construction's refusals are noted in its words.
    #[test]
    fn only_this_mitres_steps_are_its_refusals() {
        let step = CornerStep::EndFaceMitreRailsRunOn;
        assert_eq!(refusal_of(&refused("blend::op", step)), Some(step));
        let other = unbuildable("blend::op", CornerStep::SweptNoTurn);
        assert_eq!(refusal_of(&other), None);
    }
}
