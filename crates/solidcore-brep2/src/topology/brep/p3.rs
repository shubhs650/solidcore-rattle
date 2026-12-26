// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry6::topology::brep::p3::*;
pub(crate) use ::solidcore_geometry10::topology::brep::p3::*;
pub(crate) use ::solidcore_brep1::topology::brep::p3::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeHandle, ObjectKey};
use crate::geom::context::{
    is_reserved_key, Context, IdentitySlot, MarkLock, MarkType, ALL_MARKS, MAX_BREP_SERIAL,
    TOPOLOGY_KEY_BASE,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p1::OffsetParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1;
use crate::topology::brep::p2::{self, NotifyArg, OldSurface};
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edge::{self, NotifyEnv, SetCurveOptions};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology as topo;
use crate::topology::topology_traverser::{self as tt, Entity, FaceTraversalMarks, Marks};
use crate::topology::trimming_tools;
use crate::topology::{
    vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId,
    LoopuseStart, Region, RegionId, ShellId, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

// ---- unported callees -----------------------------------------------------------------------

// ---- shells and regions (topology.shell) ----------------------------------------------------

// `SmBoolean` `TRUE`.
use crate::error::SM_TRUE as TRUE;

/// How [`reseed_records`] names a B-rep's objects: `key_of` for the objects, `brep_key`
/// for the B-rep, `entity_of` for `key_of`'s inverse on keys, and `serial`, the B-rep's
/// serial as the edits that follow read it (for their seeding progress id).
pub struct KeyScheme<'a> {
    /// An object's key.
    pub key_of: &'a dyn Fn(EntityRef) -> ObjectRef,
    /// The object `key_of` gives a key, if any.
    pub entity_of: &'a dyn Fn(ObjectKey) -> Option<EntityRef>,
    /// The B-rep's own key.
    pub brep_key: ObjectKey,
    /// The B-rep's serial in the edits' context, if it has one.
    pub serial: Option<u64>,
}

/// Leaves `records` exactly as [`seed_records`] does on an empty map under `scheme` (a
/// default record for every object of `b`, and for the B-rep, and no other), whatever it
/// held before.
///
/// Not upstream: upstream's records live on the objects. When the store was last left
/// so for this very B-rep value under the same scheme, only what changed since is
/// visited: the records handed out since, the objects removed since (the value's
/// removal log) and the slots added since. Every other record is still the default
/// record of an object that is still live. Otherwise the whole key set is matched in
/// one walk. So the many edits of a stitch or a sweep each cost what they change, not
/// the size of the B-rep.
pub fn reseed_records(
    records: &mut topo::NotifyRecords,
    b: &mut Brep,
    scheme: &KeyScheme<'_>,
) {
    let id = progress_id(b, scheme.serial, scheme.key_of);
    let instance = b.progress_tag();
    let slots = slot_counts(b);
    let key_of = |e: EntityRef| (scheme.key_of)(e).key;
    let value = b.removal_tag();
    let b = &*b;
    let removals = b.removed_entities();
    let same = |mark: &topo::ReseedMark| {
        mark.scheme == id
            && std::sync::Arc::ptr_eq(&mark.value, &value)
            && mark.removed <= removals.len()
            && mark.slots.iter().zip(slots).all(|(&then, now)| then <= now)
    };
    if let Some((since, changed)) = records.changed_since(same) {
        let removed = removals.get(since.removed..).unwrap_or_default();
        records.note_visits(removed.len().saturating_add(changed.len()));
        for &e in removed {
            records.settle(key_of(e), false);
        }
        for (kind, (from, to)) in since.slots.into_iter().zip(slots).enumerate() {
            records.note_visits(to.saturating_sub(from));
            for index in (from..to).map_while(|i| u32::try_from(i).ok()) {
                if is_live(b, kind, index) {
                    records.settle(key_of(kind_entity(kind, index)), true);
                }
            }
        }
        for key in changed {
            let live = key == scheme.brep_key
                || (scheme.entity_of)(key).is_some_and(|e| b.is_live_entity(e) && key_of(e) == key);
            records.settle(key, live);
        }
    } else {
        // The B-rep first: kernel keys (kind 0) and `entities` (by kind, then slot)
        // come out ascending, so the sort is skipped, as it gives the same vector
        // either way.
        let mut keys: Vec<ObjectKey> = std::iter::once(scheme.brep_key)
            .chain(entities(b).map(key_of))
            .collect();
        // (the tally: every slot scanned for the keys and the B-rep's key, the pairs the
        // sortedness test and the removal of repeats each compare, a sort's comparisons.
        // The sortedness test is counted as its whole pass, which it is for keys that come
        // out in order, as the schemes in use give them; on other keys it stops early.)
        let pairs = keys.len().saturating_sub(1);
        let mut visits = slots
            .iter()
            .sum::<usize>()
            .saturating_add(1)
            .saturating_add(pairs)
            .saturating_add(pairs);
        if !keys.is_sorted() {
            ::unstable::sort_by(&mut keys[..], ::unstable::Kind::Word, |a, b| {
                visits = visits.saturating_add(1);
                a.cmp(b)
            });
        }
        keys.dedup();
        records.note_visits(visits);
        records.reset_to_keys(&keys);
    }
    let mark = topo::ReseedMark {
        scheme: id,
        value,
        slots,
        removed: removals.len(),
    };
    records.made_exact(mark, instance);
}

/// Every topology object of `b` (not the B-rep itself), without collecting them: the
/// edit entry points walk this per call.
pub fn entities(b: &Brep) -> impl Iterator<Item = EntityRef> + '_ {
    let regions = b.regions().iter().map(|(x, _)| EntityRef::Region(x));
    let shells = b.shells().iter().map(|(x, _)| EntityRef::Shell(x));
    let faceuses = b.faceuses().iter().map(|(x, _)| EntityRef::Faceuse(x));
    let faces = b.faces().iter().map(|(x, _)| EntityRef::Face(x));
    let loopuses = b.loopuses().iter().map(|(x, _)| EntityRef::Loopuse(x));
    let loops = b.loops().iter().map(|(x, _)| EntityRef::Loop(x));
    let edgeuses = b.edgeuses().iter().map(|(x, _)| EntityRef::Edgeuse(x));
    let edges = b.edges().iter().map(|(x, _)| EntityRef::Edge(x));
    let vertexuses = b.vertexuses().iter().map(|(x, _)| EntityRef::Vertexuse(x));
    let vertices = b.vertices().iter().map(|(x, _)| EntityRef::Vertex(x));
    regions
        .chain(shells)
        .chain(faceuses)
        .chain(faces)
        .chain(loopuses)
        .chain(loops)
        .chain(edgeuses)
        .chain(edges)
        .chain(vertexuses)
        .chain(vertices)
}

/// The kinds of topology object, in [`entities`]' order.
pub const KINDS: usize = 10;

/// The object of kind `kind` (in [`entities`]' order) at arena index `index`.
pub fn kind_entity(kind: usize, index: u32) -> EntityRef {
    match kind {
        0 => EntityRef::Region(RegionId::from_index(index)),
        1 => EntityRef::Shell(ShellId::from_index(index)),
        2 => EntityRef::Faceuse(FaceuseId::from_index(index)),
        3 => EntityRef::Face(FaceId::from_index(index)),
        4 => EntityRef::Loopuse(LoopuseId::from_index(index)),
        5 => EntityRef::Loop(crate::topology::LoopId::from_index(index)),
        6 => EntityRef::Edgeuse(EdgeuseId::from_index(index)),
        7 => EntityRef::Edge(EdgeId::from_index(index)),
        8 => EntityRef::Vertexuse(VertexuseId::from_index(index)),
        _ => EntityRef::Vertex(VertexId::from_index(index)),
    }
}

/// Whether the object of kind `kind` (in [`entities`]' order) at arena index `index`
/// is live (not a removed slot).
pub fn is_live(b: &Brep, kind: usize, index: u32) -> bool {
    match kind {
        0 => b.regions().get(RegionId::from_index(index)).is_some(),
        1 => b.shells().get(ShellId::from_index(index)).is_some(),
        2 => b.faceuses().get(FaceuseId::from_index(index)).is_some(),
        3 => b.faces().get(FaceId::from_index(index)).is_some(),
        4 => b.loopuses().get(LoopuseId::from_index(index)).is_some(),
        5 => b
            .loops()
            .get(crate::topology::LoopId::from_index(index))
            .is_some(),
        6 => b.edgeuses().get(EdgeuseId::from_index(index)).is_some(),
        7 => b.edges().get(EdgeId::from_index(index)).is_some(),
        8 => b.vertexuses().get(VertexuseId::from_index(index)).is_some(),
        _ => b.vertices().get(VertexId::from_index(index)).is_some(),
    }
}

/// The slot count of each kind, removed slots included (the next index of each).
pub fn slot_counts(b: &Brep) -> [usize; KINDS] {
    [
        b.regions().slot_count(),
        b.shells().slot_count(),
        b.faceuses().slot_count(),
        b.faces().slot_count(),
        b.loopuses().slot_count(),
        b.loops().slot_count(),
        b.edgeuses().slot_count(),
        b.edges().slot_count(),
        b.vertexuses().slot_count(),
        b.vertices().slot_count(),
    ]
}

/// What a [`topo::NotifyRecords`]' progress for `b` is valid under: the B-rep's key,
/// its serial in the edit's context, and the key `key_of` gives the first index of
/// every kind (a caller's identities are a fixed function of kind and index).
pub fn progress_id(b: &Brep, serial: Option<u64>, key_of: &dyn Fn(EntityRef) -> ObjectRef) -> Vec<u64> {
    let mut id = vec![p2::brep_ref(b).key.0, serial.unwrap_or(u64::MAX)];
    id.extend((0..KINDS).map(|kind| key_of(kind_entity(kind, 0)).key.0));
    id
}
