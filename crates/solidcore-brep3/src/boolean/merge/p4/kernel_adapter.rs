// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p4::kernel_adapter` has in this crate, besides all that the crates below have under this name.


use super::arena_pair;
use super::arena_pair::H;
use super::notification_keys::{ManifoldNotificationKeys, NotificationKeys};
use crate::boolean::topology_intersector::p1::set_subset_objects;
use crate::error::boolean::BooleanFailure;
use crate::error::{Result, SolidError};
use crate::geom::a_object::{BooleanOperation, REGION_TYPE};
use crate::geom::attribute::{ids, AttributeStore, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, MarkLock, MarkType};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::topology::brep::p1 as bp;
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::shell::{RegionLookup, RegionRef};
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::{Brep, BrepId, EdgeId, FaceId, FaceuseId, RegionId, VertexId};
use crate::EntityRef;
use std::collections::{BTreeMap, BTreeSet};

pub fn key(namespace: u32, other: bool, kind: u64, index: u32) -> ObjectKey {
    ObjectKey(
        (u64::from(namespace) << 37) | (u64::from(other) << 36) | (kind << 32) | u64::from(index),
    )
}

// Every topology class has its own slot in the caller-reserved namespace.
/// The notification key of `entity` in the caller-reserved `namespace`: one slot per topology class,
/// `other` choosing the second body's.
pub fn notification_key(namespace: u32, other: bool, entity: EntityRef) -> ObjectRef {
    let (kind, type_code, index) = match entity {
        EntityRef::Region(v) => (1, 16012, v.index()),
        EntityRef::Face(v) => (2, 16002, v.index()),
        EntityRef::Edge(v) => (3, 16016, v.index()),
        EntityRef::Vertex(v) => (4, 16021, v.index()),
        EntityRef::Brep(v) => (0, 16011, v.index()),
        EntityRef::Shell(v) => (7, 16013, v.index()),
        EntityRef::Loop(v) => (8, 16003, v.index()),
        EntityRef::Faceuse(v) => (9, 16022, v.index()),
        EntityRef::Loopuse(v) => (10, 16004, v.index()),
        EntityRef::Edgeuse(v) => (11, 16005, v.index()),
        EntityRef::Vertexuse(v) => (12, 16006, v.index()),
    };
    ObjectRef {
        key: key(namespace, other, kind, index),
        type_code,
    }
}
