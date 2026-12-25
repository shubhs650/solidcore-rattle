// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::topology_sweep::store` has in this crate, besides all that the crates below have under this name.


pub mod classification;
pub mod merge;

use std::ops::{Deref, DerefMut};
use std::sync::{atomic::AtomicU64, Arc};

use super::access::EdgeRef;
use super::access::FaceRef;
use super::access::SweepMergeId;
use super::SweepEntity;
use crate::blend::hcr::{Hcr, HcrOptions};
use crate::boolean::merge::p4::notification_key;
use crate::curve::curve::Curve;
use crate::error::sweep::SweepFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{
    ids, Attribute, AttributeStore, AttributeValue, Behavior, ObjectKey, TagData,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, MarkLock, MarkType};
use crate::geom::object::ObjectRef;
use crate::geom::tol::Relation;
use crate::kernel::Kernel;
use crate::topology::brep::p3 as brep_p3;
use crate::topology::edge::NotifyEnv;
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{self as traverser, Entity, FaceTraversalMarks};
use crate::topology::{Brep, BrepId, EdgeId, FaceId};
use std::collections::BTreeMap;

pub const OP: &str = "sweep::topology_sweep::store";

/// A kernel context owned by one [`SweepStore`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct ContextId(pub u32);

#[derive(Debug)]
pub struct KernelEntry<'a> {
    pub kernel: Storage<'a, Kernel>,
    pub locks: Vec<MarkLock>,
}

#[derive(Debug)]
pub enum Body<'a> {
    Borrowed(&'a mut Brep),
    Owned(Box<Brep>),
    Hcr(Box<Hcr>),
}

impl Body<'_> {
    pub fn brep(&self) -> &Brep {
        match self {
            Self::Owned(b) => b,
            Self::Borrowed(b) => b,
            Self::Hcr(h) => h.scene_brep(),
        }
    }
    pub fn brep_mut(&mut self) -> &mut Brep {
        match self {
            Self::Owned(b) => b,
            Self::Borrowed(b) => b,
            Self::Hcr(h) => h.scene_brep_mut(),
        }
    }
}

#[derive(Debug)]
pub struct BodyEntry<'a> {
    pub context: ContextId,
    pub namespace: u32,
    pub body: Body<'a>,
}

/// Storage supplied by the caller or owned by this adapter. Both modes execute
/// the same access and merge implementations.
#[derive(Debug)]
pub enum Storage<'a, T> {
    Owned(Box<T>),
    Borrowed(&'a mut T),
}
impl<T> Deref for Storage<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        match self {
            Self::Owned(v) => v,
            Self::Borrowed(v) => v,
        }
    }
}
impl<T> DerefMut for Storage<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        match self {
            Self::Owned(v) => v,
            Self::Borrowed(v) => v,
        }
    }
}

/// Caller identity provider. It must assign stable distinct identities across
/// B-reps and cover future entities. Curve identities must refer to the original
/// geometry object rather than its owning edge.
pub trait SweepIdentities {
    /// Resolve a topology identity in its B-rep namespace.
    fn topology(&self, brep: BrepId, entity: EntityRef) -> ObjectRef;
    /// Enumerate exclusively owned auxiliary keys for temporary deletion. Include
    /// geometry and removed topology retained by the model; exclude shared/borrowed originals.
    /// The caller owns the geometry registry and must apply its actual ownership.
    fn owned_auxiliary_objects(&self, brep: BrepId, model: &Brep) -> Vec<ObjectKey>;
    /// Resolve the original curve object of an edge.
    fn curve(&self, brep: BrepId, edge: EdgeId, curve: &Curve) -> ObjectRef;
    /// Resolve a newly allocated split curve before it is attached to its edge.
    /// Existing borrowed callers may refuse this extra merge continuation.
    fn new_curve(&self, _brep: BrepId, _edge: EdgeId, _type_code: i64) -> Result<ObjectRef> {
        Err(invalid("new split curve needs its caller identity"))
    }
    /// Whether a curve the merge allocates at an edge split takes its actual Curve
    /// identity from the edit's notification context when it is constructed
    /// (`p9::CurveIdentity::Actual`), instead of [`Self::new_curve`].
    fn actual_curve_identities(&self) -> bool {
        false
    }
    /// Reserve two distinct non-object handles for each primary region's merge
    /// source lists. They must not collide with topology, geometry or other lists.
    fn source_lists(
        &self,
        _brep: BrepId,
        _region: crate::topology::RegionId,
    ) -> Result<[ObjectRef; 2]> {
        Err(invalid("merge source lists need caller-reserved handles"))
    }
}

#[derive(Clone, Copy)]
pub struct Identities<'a>(pub Option<&'a dyn SweepIdentities>);
impl core::fmt::Debug for Identities<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Identities")
            .field("caller_supplied", &self.0.is_some())
            .finish()
    }
}
impl Identities<'_> {
    pub fn actual_curve_identities(self) -> bool {
        self.0.is_some_and(SweepIdentities::actual_curve_identities)
    }

    pub fn source_lists(
        self,
        namespace: u32,
        region: crate::topology::RegionId,
    ) -> Result<[ObjectRef; 2]> {
        if let Some(provider) = self.0 {
            provider.source_lists(BrepId::from_index(namespace - 1), region)
        } else {
            Ok([13_u64, 14].map(|kind| ObjectRef {
                type_code: 0,
                key: ObjectKey(
                    (u64::from(namespace) << 37) | (kind << 32) | u64::from(region.index()),
                ),
            }))
        }
    }

    pub fn object(self, namespace: u32, entity: EntityRef) -> ObjectRef {
        if let Some(provider) = self.0 {
            provider.topology(BrepId::from_index(namespace - 1), entity)
        } else {
            object(namespace, entity)
        }
    }
}

#[derive(Debug)]
pub struct BodySlots<'a> {
    pub base: u32,
    pub next: Storage<'a, u32>,
    pub slots: Vec<Option<BodyEntry<'a>>>,
}
impl<'a> BodySlots<'a> {
    fn get(&self, index: usize) -> Option<&Option<BodyEntry<'a>>> {
        self.slots.get(index.checked_sub(self.base as usize)?)
    }
    pub fn get_mut(&mut self, index: usize) -> Option<&mut Option<BodyEntry<'a>>> {
        self.slots.get_mut(index.checked_sub(self.base as usize)?)
    }
    pub fn len(&self) -> usize {
        *self.next as usize
    }
    pub fn push(&mut self, body: Option<BodyEntry<'a>>) {
        // Every insertion reserves a successor before constructing its body.
        *self.next += 1;
        self.slots.push(body);
    }
}

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

pub fn entry<'s, 'a>(bodies: &'s BodySlots<'a>, id: BrepId) -> Result<&'s BodyEntry<'a>> {
    bodies
        .get(id.index() as usize)
        .and_then(Option::as_ref)
        .ok_or_else(|| invalid("unknown or released B-rep"))
}
pub fn entry_mut<'s, 'a>(bodies: &'s mut BodySlots<'a>, id: BrepId) -> Result<&'s mut BodyEntry<'a>> {
    bodies
        .get_mut(id.index() as usize)
        .and_then(Option::as_mut)
        .ok_or_else(|| invalid("unknown or released B-rep"))
}
pub fn body_pair_mut<'s, 'a>(
    bodies: &'s mut BodySlots<'a>,
    source: BrepId,
    destination: BrepId,
) -> Result<(&'s mut BodyEntry<'a>, &'s mut BodyEntry<'a>)> {
    if source == destination {
        return Err(invalid("aliased source and destination"));
    }
    entry(bodies, source)?;
    entry(bodies, destination)?;
    let si = source
        .index()
        .checked_sub(bodies.base)
        .ok_or_else(|| invalid("unknown source"))? as usize;
    let di = destination
        .index()
        .checked_sub(bodies.base)
        .ok_or_else(|| invalid("unknown destination"))? as usize;
    let (left, right) = bodies.slots.split_at_mut(si.max(di));
    let (src, dst) = if si < di {
        (left.get_mut(si), right.first_mut())
    } else {
        (right.first_mut(), left.get_mut(di))
    };
    Ok((
        src.and_then(Option::as_mut)
            .ok_or_else(|| invalid("unknown source"))?,
        dst.and_then(Option::as_mut)
            .ok_or_else(|| invalid("unknown destination"))?,
    ))
}

fn object(namespace: u32, entity: EntityRef) -> ObjectRef {
    // The intersector addresses its single B-rep as operand zero. Its namespace
    // supplies the global body identity, including for the B-rep's own key.
    let entity = if matches!(entity, EntityRef::Brep(_)) {
        EntityRef::Brep(BrepId::from_index(0))
    } else {
        entity
    };
    notification_key(namespace, false, entity)
}

pub fn entity(value: SweepEntity) -> (BrepId, EntityRef) {
    match value {
        SweepEntity::Vertex(b, v) => (b, EntityRef::Vertex(v)),
        SweepEntity::Edge(b, e) => (b, EntityRef::Edge(e)),
        SweepEntity::Face(b, f) => (b, EntityRef::Face(f)),
        SweepEntity::Region(b, r) => (b, EntityRef::Region(r)),
    }
}

/// Every live topology object of `b` that can carry attributes, in arena order.
pub fn live_entities(b: &Brep) -> Vec<EntityRef> {
    let mut out: Vec<EntityRef> = Vec::new();
    out.extend(b.regions().ids().map(EntityRef::Region));
    out.extend(b.shells().ids().map(EntityRef::Shell));
    out.extend(b.faces().ids().map(EntityRef::Face));
    out.extend(b.faceuses().ids().map(EntityRef::Faceuse));
    out.extend(b.loops().ids().map(EntityRef::Loop));
    out.extend(b.loopuses().ids().map(EntityRef::Loopuse));
    out.extend(b.edges().ids().map(EntityRef::Edge));
    out.extend(b.edgeuses().ids().map(EntityRef::Edgeuse));
    out.extend(b.vertices().ids().map(EntityRef::Vertex));
    out.extend(b.vertexuses().ids().map(EntityRef::Vertexuse));
    out
}

pub fn validate(b: &Brep, value: EntityRef) -> Result<()> {
    match value {
        EntityRef::Brep(_) => {}
        EntityRef::Region(i) => {
            b.region(i)?;
        }
        EntityRef::Shell(i) => {
            b.shell(i)?;
        }
        EntityRef::Face(i) => {
            b.face(i)?;
        }
        EntityRef::Loop(i) => {
            b.loop_(i)?;
        }
        EntityRef::Edge(i) => {
            b.edge(i)?;
        }
        EntityRef::Vertex(i) => {
            b.vertex(i)?;
        }
        EntityRef::Faceuse(i) => {
            b.faceuse(i)?;
        }
        EntityRef::Loopuse(i) => {
            b.loopuse(i)?;
        }
        EntityRef::Edgeuse(i) => {
            b.edgeuse(i)?;
        }
        EntityRef::Vertexuse(i) => {
            b.vertexuse(i)?;
        }
    }
    Ok(())
}

pub fn body_keys(
    identities: Identities<'_>,
    id: BrepId,
    body: &Brep,
    records: &crate::topology::topology::NotifyRecords,
) -> Vec<ObjectKey> {
    let mut keys = if let Some(provider) = identities.0 {
        provider.owned_auxiliary_objects(id, body)
    } else {
        records
            .keys()
            .copied()
            .filter(|key| key.0 >> 37 == u64::from(id.index()) + 1)
            .collect()
    };
    let namespace = id.index() + 1;
    keys.push(identities.object(namespace, EntityRef::Brep(id)).key);
    macro_rules! collect_keys {
        ($arena:ident, $kind:ident) => {
            keys.extend(
                body.$arena()
                    .ids()
                    .map(|i| identities.object(namespace, EntityRef::$kind(i)).key),
            );
        };
    }
    collect_keys!(regions, Region);
    collect_keys!(shells, Shell);
    collect_keys!(faces, Face);
    collect_keys!(loops, Loop);
    collect_keys!(edges, Edge);
    collect_keys!(vertices, Vertex);
    collect_keys!(faceuses, Faceuse);
    collect_keys!(loopuses, Loopuse);
    collect_keys!(edgeuses, Edgeuse);
    collect_keys!(vertexuses, Vertexuse);
    keys.extend(
        body.edges()
            .iter()
            .filter_map(|(_, e)| e.curve.as_ref().and_then(Curve::notify_key)),
    );
    keys.sort_unstable();
    keys.dedup();
    keys
}

pub struct RecordMarks<'a> {
    pub records: &'a mut crate::topology::topology::NotifyRecords,
    pub namespace: u32,
    pub identities: Identities<'a>,
}

fn traversal_entity(e: Entity) -> EntityRef {
    match e {
        Entity::Face(i) => EntityRef::Face(i),
        Entity::Edge(i) => EntityRef::Edge(i),
        Entity::Vertex(i) => EntityRef::Vertex(i),
        Entity::Shell(i) => EntityRef::Shell(i),
        Entity::Faceuse(i) => EntityRef::Faceuse(i),
        Entity::Vertexuse(i) => EntityRef::Vertexuse(i),
    }
}

impl FaceTraversalMarks for RecordMarks<'_> {
    fn is_marked(&self, k: &Kernel, e: Entity, mark: MarkType) -> bool {
        self.records
            .get(
                &self
                    .identities
                    .object(self.namespace, traversal_entity(e))
                    .key,
            )
            .is_some_and(|t| t.is_marked(&k.context, mark))
    }
    fn mark(&mut self, k: &Kernel, e: Entity, mark: MarkType) {
        self.records
            .or_default(
                self.identities
                    .object(self.namespace, traversal_entity(e))
                    .key,
            )
            .mark(Some(&k.context), mark);
    }
}
