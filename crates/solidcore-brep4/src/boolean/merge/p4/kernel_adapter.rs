// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p4::kernel_adapter` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::merge::p4::kernel_adapter::*;

use super::arena_pair;
use super::arena_pair::H;
use super::notification_keys::{ManifoldNotificationKeys, NotificationKeys};
use crate::boolean::merge::p1;
use crate::boolean::merge::p2;
use crate::boolean::topology_intersector::p1::{set_subset_objects, Relations};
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

/// The operand slot (`true` for the other B-rep) and entity that [`notification_key`]
/// names `key` in `namespace`, if any (its inverse on keys).
pub fn entity_of_notification_key(namespace: u32, key: ObjectKey) -> Option<(bool, EntityRef)> {
    if key.0 >> 37 != u64::from(namespace) {
        return None;
    }
    let other = (key.0 >> 36) & 1 == 1;
    let kind = (key.0 >> 32) & 0xf;
    let index = u32::try_from(key.0 & u64::from(u32::MAX)).ok()?;
    let entity = match kind {
        0 => EntityRef::Brep(BrepId::from_index(index)),
        1 => EntityRef::Region(RegionId::from_index(index)),
        2 => EntityRef::Face(FaceId::from_index(index)),
        3 => EntityRef::Edge(EdgeId::from_index(index)),
        4 => EntityRef::Vertex(VertexId::from_index(index)),
        7 => EntityRef::Shell(crate::topology::ShellId::from_index(index)),
        8 => EntityRef::Loop(crate::topology::LoopId::from_index(index)),
        9 => EntityRef::Faceuse(FaceuseId::from_index(index)),
        10 => EntityRef::Loopuse(crate::topology::LoopuseId::from_index(index)),
        11 => EntityRef::Edgeuse(crate::topology::EdgeuseId::from_index(index)),
        12 => EntityRef::Vertexuse(crate::topology::VertexuseId::from_index(index)),
        _ => return None,
    };
    Some((other, entity))
}
