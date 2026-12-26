// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_classification` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep5::blend::fillet_classification::*;
pub use ::solidcore_brep7::blend::fillet_classification::*;

use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::object::ObjectRef;
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind};
use crate::math::Point3;
use crate::query::face::p2::CurveOnClassifyObjects;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::{Brep, BrepId, EdgeId, EdgeuseId, FaceId, LoopId, VertexId, VertexuseId};

#[cfg(test)]
pub mod tests {

    use super::*;
    use crate::kernel::Kernel;

    #[test]
    fn equal_local_ids_do_not_alias_between_actual_bodies_or_roles() {
        let mut k = Kernel::default();
        let target =
            crate::primitive::api_primitives::create_box(&mut k, Point3::ZERO, 10.0, 20.0, 30.0)
                .unwrap();
        let pseudo = crate::primitive::api_primitives::create_box(
            &mut k,
            Point3::new(100.0, 0.0, 0.0),
            10.0,
            20.0,
            30.0,
        )
        .unwrap();
        let edge = target.edges().ids().next().unwrap();
        assert_eq!(Some(edge), pseudo.edges().ids().next());
        let source = FilletClassObject::Curve(FilletBody::Pseudo, edge);
        let boundary = FilletClassObject::Curve(FilletBody::Target, edge);
        let topology = FilletClassObject::Topology(FilletBody::Target, EntityRef::Edge(edge));
        assert_ne!(source, boundary);
        assert_ne!(boundary, topology);
        assert_eq!(topology.target_entity().unwrap(), EntityRef::Edge(edge));
        assert!(source.target_entity().is_err());
        assert!(
            FilletClassObject::Topology(FilletBody::Pseudo, EntityRef::Edge(edge))
                .target_entity()
                .is_err()
        );
        assert!(source.legacy().is_none());
    }
}
