// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::flush_contact` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep7::query::flush_contact::*;

use crate::curve::curve::{p8::CurveIntersectOptions, Curve};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::solution_array::SolutionType;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::mass::integrator::properties::face_centroid;
use crate::query::api_queries::{
    brep_bounding_box, face_bounding_box, face_normal_at_edge, get_faces,
};
use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
use crate::surface::surface::p4::NoObject;
use crate::topology::edge;
use crate::topology::face::{
    self,
    p2::{interior_line_samples, outer_faceuse},
};
use crate::topology::{Brep, FaceId};
use crate::{Point3, Result, Vec3};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn opposite_coplanar_faces_are_a_flush_contact() {
        let n_tool = Vec3::new(0.0, -1.0, 0.0);
        let n_target = Vec3::new(0.0, 1.0, 0.0);
        let tool_c = Point3::new(5.0, 10.0, 5.0);
        let target_c = Point3::new(5.0, 10.0, 5.0);
        assert!(faces_are_flush_contact(
            n_tool, tool_c, n_target, target_c, 1e-3
        ));
        // Same-direction faces are not back-to-back.
        assert!(!faces_are_flush_contact(
            n_target, tool_c, n_target, target_c, 1e-3
        ));
        // A centroid a centimetre off the plane is not a flush contact at 1e-3 mm.
        let off = Point3::new(5.0, 10.1, 5.0);
        assert!(!faces_are_flush_contact(
            n_tool, off, n_target, target_c, 1e-3
        ));
    }
}
