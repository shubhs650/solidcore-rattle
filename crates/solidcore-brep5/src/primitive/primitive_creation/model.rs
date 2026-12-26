// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::model` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::primitive::primitive_creation::model::*;

use std::collections::BTreeMap;

use crate::blend::hcr::Hcr;
use crate::boolean::topology_intersector::p1::Relations;
use crate::curve::composite_curve::OffsetMapAttribute;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeStore, AttributeValue, Behavior, TagData};
use crate::geom::context::{MarkLock, MarkType};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::sweep::topology_sweep::access::BTreeEdgeMap;
use crate::sweep::topology_sweep::access::EdgeRef;
use crate::sweep::topology_sweep::access::FaceRef;
use crate::sweep::topology_sweep::access::SweepMergeId;
use crate::sweep::topology_sweep::SweepEntity;
use crate::topology::brep::p10::TrimType;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::edge::NotifyEnv;
use crate::topology::loopuse::notify_ref;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{Brep, BrepId, FaceId};

use attributes::{notify_entity, source_entity, source_ref};

pub const OP: &str = "primitive::primitive_creation::model";

pub fn face_ref(f: FaceId) -> ObjectRef {
    notify_ref(EntityRef::Face(f))
}

pub fn sweep_entity_ref(e: SweepEntity) -> (BrepId, EntityRef) {
    match e {
        SweepEntity::Vertex(b, v) => (b, EntityRef::Vertex(v)),
        SweepEntity::Edge(b, x) => (b, EntityRef::Edge(x)),
        SweepEntity::Face(b, f) => (b, EntityRef::Face(f)),
        SweepEntity::Region(b, r) => (b, EntityRef::Region(r)),
    }
}

/// Why a B-rep id resolves to no B-rep of the model: the model's ids are its own handles.
pub const NO_BREP: &str =
    "a B-rep id names no slot of the model, or a slot whose B-rep is gone, though \
                       the id is a handle the model issued and the kernel's primitive and sweep \
                       code pass back only handles of B-reps they have not deleted or merged away";

/// What a model B-rep id should find in its slot (the B-rep, or its marks, kept for every
/// slot): a defect ([`PrimitiveFailure::Defect`], [`NO_BREP`]) with the status
/// `SM_ERR_NULL_POINTER` of the `NER` it replaces when the slot is missing or empty.
#[track_caller]
pub fn model_slot<T>(found: Option<T>) -> Result<T> {
    match found {
        Some(v) => Ok(v),
        None => Err(SolidError::primitive_broken_link(OP, NO_BREP)),
    }
}

pub fn entity(e: SweepEntity) -> Result<(BrepId, Entity)> {
    match e {
        SweepEntity::Vertex(b, v) => Ok((b, Entity::Vertex(v))),
        SweepEntity::Edge(b, x) => Ok((b, Entity::Edge(x))),
        SweepEntity::Face(b, f) => Ok((b, Entity::Face(f))),
        SweepEntity::Region(..) => Err(SolidError::invalid_input(OP, "regions carry no mark")),
    }
}
