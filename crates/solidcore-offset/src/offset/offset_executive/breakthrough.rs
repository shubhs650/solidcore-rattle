// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::breakthrough` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_offset3::offset::offset_executive::breakthrough::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::{BTreeMap, BTreeSet};

use crate::error::offset::OffsetFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, Behavior};
use crate::geom::extent3d::Extent3d;
use crate::geom::vector2d::Point2;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, PI};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::api_queries::{face_bounding_box, face_classify_uv};
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::p1 as bp1;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::face::p2 as face_p2;
use crate::topology::topology_traverser::face_edges;
use crate::topology::{Brep, FaceId, RegionId};

use super::p1::OffsetExecutive;
use super::p2::OffsetNotifications;

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::geom::attribute::{AttributeStore, ObjectKey};
    use crate::geom::object::ObjectRef;
    use crate::math::Point3;
    use crate::primitive::api_primitives::create_box;

    fn test_key(entity: EntityRef) -> ObjectRef {
        let key = match entity {
            EntityRef::Face(f) => u64::from(f.index()) + 1,
            _ => 0,
        };
        ObjectRef {
            type_code: 0,
            key: ObjectKey(key),
        }
    }

    #[test]
    fn winding_refuses_untagged_face_with_typed_error() {
        let mut k = Kernel::default();
        let b = create_box(&mut k, Point3::ZERO, 10.0, 10.0, 10.0).unwrap();
        let faces = bp1::faces(&b, None).unwrap();
        let infinite = b.infinite_region().unwrap();

        // Tag all faces except the last one.
        let mut attrs = AttributeStore::default();
        for &f in &faces[..faces.len() - 1] {
            let (Some(fu_a), Some(fu_b)) = face_p2::faceuses(&b, f).unwrap() else {
                panic!("box face must have two faceuses");
            };
            let sh_a = b.faceuse(fu_a).unwrap().shell.unwrap();
            let r_a = b.shell(sh_a).unwrap().region.unwrap();
            let void_fu = if r_a == infinite { fu_a } else { fu_b };
            let orient = b.faceuse(void_fu).unwrap().orientation;
            let val = if orient == OrientType::Same { 1 } else { -1 };
            let h = attrs
                .insert(Attribute::long(
                    ids::OFFSET_VOID_ORIENT,
                    val,
                    Behavior::Copy,
                ))
                .unwrap();
            attrs
                .add_attribute(test_key(EntityRef::Face(f)).key, h)
                .unwrap();
        }
        let untagged = *faces.last().unwrap();
        let err = material_regions_by_winding_in(&b, &attrs, &test_key).unwrap_err();
        assert_eq!(
            err.offset_failure(),
            Some(&OffsetFailure::BreakthroughWindingUnresolved {
                face: Some(untagged),
            }),
            "untagged face must refuse with BreakthroughWindingUnresolved naming the face, got {err:?}"
        );

        // Once the last face is also tagged, winding resolves the unique finite region.
        let (Some(fu_a), Some(fu_b)) = face_p2::faceuses(&b, untagged).unwrap() else {
            panic!("box face must have two faceuses");
        };
        let sh_a = b.faceuse(fu_a).unwrap().shell.unwrap();
        let r_a = b.shell(sh_a).unwrap().region.unwrap();
        let void_fu = if r_a == infinite { fu_a } else { fu_b };
        let orient = b.faceuse(void_fu).unwrap().orientation;
        let val = if orient == OrientType::Same { 1 } else { -1 };
        let h = attrs
            .insert(Attribute::long(
                ids::OFFSET_VOID_ORIENT,
                val,
                Behavior::Copy,
            ))
            .unwrap();
        attrs
            .add_attribute(test_key(EntityRef::Face(untagged)).key, h)
            .unwrap();
        let kept = material_regions_by_winding_in(&b, &attrs, &test_key).unwrap();
        let finite: Vec<RegionId> = bp1::regions(&b, None)
            .unwrap()
            .into_iter()
            .filter(|&r| r != infinite)
            .collect();
        assert_eq!(kept, finite);
    }
}
