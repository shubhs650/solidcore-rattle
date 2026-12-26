// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::cutting` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::topology::brep::cutting::*;
pub use ::solidcore_brep6::topology::brep::cutting::*;
pub use ::solidcore_brep7::topology::brep::cutting::*;

use std::collections::BTreeSet;

use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::CurvePropertyType;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::{ids, Attribute, Behavior};
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::tol;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO_SQRT;
use crate::query::brep::{calculate_bounding_box, BoundingBoxOptions};
use crate::surface::surface::p4::NoObject;
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p10;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::brep::p3::{self as bp3, DeleteFaceOptions};
use crate::topology::brep::p4::{self as bp4, DeleteEnv};
use crate::topology::brep::p5::{self, StitchAndOrientOptions};
use crate::topology::brep::p9;
use crate::topology::brep::planar_section::{create_plane_from_bbox, face_planar_section_curves};
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::face::p2 as face2;
use crate::topology::topology_traverser::Marks;
use crate::topology::{vertex, Brep, EdgeId, FaceId, VertexId};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::geom::extent2d::Extent2d;
    use crate::math::Point2;
    use crate::surface::plane::Plane;
    use crate::surface::surface::Surface;
    use crate::topology::brep::p3::new_brep;
    use crate::topology::brep::p8::{create_face_from_surface, FaceBuildEnv};
    use crate::topology::brep_cache::{arena_identity, CacheObject};

    /// The six faces of the cube -5..5, each a separate face with edges and vertices of
    /// its own (nothing stitched), as `tests/cut_stitch_under_kernel_callbacks.rs` builds.
    fn loose_cube(k: &mut Kernel) -> Brep {
        let mut b = new_brep(k, tol::USE_DEFAULT, tol::USE_DEFAULT).unwrap();
        let h = 5.0;
        for a in [Vec3::X, Vec3::Y, Vec3::Z] {
            for s in [1.0, -1.0] {
                let n = a * s;
                let surface = Surface::from(Plane::from_normal(n * h, n));
                let mut state = ArenaNotifyState::new(&b);
                let mut env = state.env(None);
                let mut marks = Marks::default();
                let this_face = |face| arena_identity(CacheObject::Face(face));
                let mut fenv = FaceBuildEnv {
                    env: &mut env,
                    marks: &mut marks,
                    this_face: &this_face,
                };
                let domain = Extent2d::from_points(Point2::new(-h, -h), Point2::new(h, h));
                create_face_from_surface(k, &mut b, Some(surface), &domain, &mut fenv).unwrap();
            }
        }
        b
    }

    /// A failed closing stitch is the cut's failure (review of #16956): the port's
    /// `StitchAndOrient` returns at a failed first pass, before its second pass and the
    /// orientation, so a cut that dropped the status (as upstream does) handed back an
    /// unstitched, unoriented body as success. The flags the cut sets are restored.
    #[test]
    fn a_failed_stitch_fails_the_cut() {
        let mut k = Kernel::default();
        let mut b = loose_cube(&mut k);
        let editing = b.editing_enabled();
        let mut state = ArenaNotifyState::new(&b);
        let mut env = state.env(None);
        let curve_ref =
            |e: EdgeId, _type_code: i64| crate::topology::loopuse::notify_ref(EntityRef::Edge(e));
        let mut cutter = PlaneCutter::new(Point3::new(0.0, 0.0, 1.0), Vec3::Z);
        let tolerance = b.tolerance();
        let mut stitched = false;
        let r = do_cut_with(
            &mut k,
            &mut b,
            &mut env,
            &curve_ref,
            &mut cutter,
            tolerance,
            true,
            None,
            |_, _, _, _| {
                stitched = true;
                Err(SolidError::sm_err("test::stitch"))
            },
        );
        assert!(stitched, "the cut reached its stitch");
        assert!(
            matches!(&r, Err(e) if e.to_string().contains("test::stitch")),
            "{r:?}"
        );
        assert!(!k.context.doing_boolean());
        assert_eq!(b.editing_enabled(), editing);
    }
}
