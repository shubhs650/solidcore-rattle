// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The topology object base (`SmTopology`): list links, traversal marks, flags, user
//! indices and the notification step that carries them from an object to its split,
//! merged or copied counterparts; plus topology-change tracking through the
//! context's system notify callback (`SmTrackTopologyChanges`).
//!
//! Upstream: `source/SMLib/inc/SmTopology.h`, `source/SMLib/src/SmTopology.cpp`,
//! `source/SMLib/inc/SmTrackTopologyChanges.h`,
//! `source/SMLib/src/SmTrackTopologyChanges.cpp`.
//!
//! | Rust                                         | Upstream                                         |
//! |----------------------------------------------|--------------------------------------------------|
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`]  | `SmTopology::GetType`, `GetTypeString`, `GetClassString` |
//! | [`is_kind_of`]                               | `SmTopology::IsKindOf`                           |
//! | [`Topology`], [`Topology::new`]              | `SmTopology` (its data members), `SmTopology()`  |
//! | [`Topology::owner`]                          | `SmTopology::GetOwner`                           |
//! | [`Topology::next`], [`Topology::last`]       | `SmTopology::GetNext`, `GetLast`                 |
//! | [`Topology::set_list_links`]                 | the friend writes of `SmOwningTopology` (`SetListOwner`, `m_pNext`, `m_pLast`) |
//! | [`Topology::is_connected_to`]                | `SmTopology::IsConnectedTo(const SmTopology*)`   |
//! | [`Topology::all_flags`], [`Topology::set_all_flags`] | `SmTopology::GetAllFlags`, `SetAllFlags` |
//! | [`Topology::set_user_index1`], [`Topology::set_user_index2`], [`Topology::set_user_ptr1`] | `SmTopology::SetUserIndex1`, `SetUserIndex2`, `SetUserPtr1` |
//! | [`Topology::user_index1`], [`Topology::user_index2`], [`Topology::user_ptr1`] | `SmTopology::GetUserIndex1`, `GetUserIndex2`, `GetUserPtr1` |
//! | [`Topology::tolerance`]                      | `SmTopology::GetTolerance` (`SM_USE_OLDTOL`)     |
//! | [`Topology::mark`]                           | `SmTopology::Mark`                               |
//! | [`Topology::get_mark`]                       | `SmTopology::GetMark`                            |
//! | [`Topology::is_marked`]                      | `SmTopology::IsMarked`                           |
//! | [`destroy_topology`](crate::topology::proto_topology::p1::destroy_topology) | `SmTopology::~SmTopology` (unit `topology.proto_topology_p1`) |
//! | [`TopologyRecords`]                          | the `SmTopology*` casts of `Notify`'s arguments  |
//! | [`NotifyRecords`]                            | the `SmTopology` members of every object of a store |
//! | [`notify`]                                   | `SmTopology::Notify`                             |
//! | [`NotifyEvent`]                              | `SmNotifyEvent` (data only)                      |
//! | [`TopologyChangeLists`]                      | the arrays `SmTopologyChangeCallback` points at  |
//! | [`TopologyChangeLists::reset_arrays`]        | `SmTopologyChangeCallback::ReSetArrays`, `~SmTopologyChangeCallback` |
//! | [`TopologyChangeCallback`]                   | `SmTopologyChangeCallback` (constructor)         |
//! | [`NotifyCallback::execute`] for `TopologyChangeCallback` | `SmTopologyChangeCallback::Execute` |
//! | [`NotifyCallback::owner_link`] for `TopologyChangeCallback` | the `GetOwner()` / `GetEdge()` its geometry walk reads |
//! | `add_unique`, `remove_key` (private) | `SmTopologyChangeCallback::AddUnique`, `Remove` |
//! | [`TrackTopologyChanges`]                     | `SmTrackTopologyChanges`                         |
//! | [`TrackTopologyChanges::new`]               | `SmTrackTopologyChanges::SmTrackTopologyChanges` |
//! | [`TrackTopologyChanges::start_tracking`]     | `SmTrackTopologyChanges::StartTracking`          |
//! | [`TrackTopologyChanges::stop_tracking`], [`TrackTopologyChanges::stop_tracking_with_brep`] | `SmTrackTopologyChanges::StopTracking` |
//! | [`TopologyChangeLists::record_dependencies`] | `SmTopologyChangeCallback::RecordDependencies`   |
//! | [`TrackTopologyChanges::is_tracking`]        | `SmTrackTopologyChanges::IsTracking`             |
//! | [`TrackTopologyChanges::rm_list`], [`TrackTopologyChanges::add_list`] | `SmTrackTopologyChanges::GetRmList`, `GetAddList` |
//! | [`TrackTopologyChanges::reset_arrays`]       | `SmTrackTopologyChanges::ReSetArrays`            |
//! | [`TrackTopologyChanges::finish`]             | `SmTrackTopologyChanges::~SmTrackTopologyChanges` |
//!
//! Deviations:
//! - **Object model.** There is no class hierarchy: a topology object is a
//!   [`Topology`] record that the derived kinds (faces, edges, vertices, ...) embed,
//!   addressed by the [`ObjectKey`] it is notified under. Its list owner and
//!   neighbours are keys (`None` for null). `Notify` reaches the records of its data
//!   objects through a [`TopologyRecords`] store; a data object that has no record
//!   (upstream would cast a non-topology object, undefined behaviour) is
//!   [`SolidError::InvalidInput`]. The context the object reaches through
//!   `GetContext` is passed explicitly.
//! - `ULONG` marks and flags are `u64` (LP64). `SetUserPtr1` stores an opaque
//!   `void*`; here it is an opaque `u64` (`0` for null).
//! - `IsMarked` with a null context crashes upstream; [`Topology::is_marked`] takes
//!   the context by reference. `Mark` with a null context does nothing, as upstream.
//! - The reference build uses `SM_USE_OLDTOL`, so `GetTolerance` is the constant
//!   `SM_ZONE_TOL_3D` (overridden by the derived kinds in their units).
//! - `IsConnectedTo` is a "pure virtual" stub upstream (an `SE_MSG` compiled out of
//!   the release build, then `FALSE`); the derived kinds override it.
//! - The destructor unlinks the object from its owner's list
//!   (`SmOwningTopology::Remove`); it needs the owner's list data and is
//!   [`destroy_topology`](crate::topology::proto_topology::p1::destroy_topology).
//! - **Change tracking.** Upstream the tracker owns the Rm/Add/Chg/event arrays and
//!   installs a callback object holding pointers to them; `IsTracking` compares the
//!   context's system callback with the address of that object. Here the tracker
//!   owns a [`TopologyChangeLists`] and installs a boxed [`TopologyChangeCallback`]
//!   tagged with a caller-chosen tracker key; `IsTracking` recognises it by the
//!   lists it shares with the tracker, not by the key. "Was a callback already installed" (`m_pLastNotifyCallback` non-null) is
//!   kept as a flag. The tracker's B-rep only supplies its context, so the tracker
//!   keeps the [`BrepId`] and takes the context as an argument; the destructor is
//!   the explicit [`TrackTopologyChanges::finish`].
//! - `SmTopologyChangeCallback::Execute`, `AddUnique` and `Remove` are co-ported
//!   for `topology.brep_p5` healer integration. Geometry owner traversal requires
//!   the caller's actual owner map, and is bounded to 64 links (no recursive stack
//!   use). Missing metadata is recorded as a callback failure; it is never treated
//!   as a null owner. The tracker and its callback share only notification arrays
//!   through a private `Arc<Mutex<_>>` (no entity graph pointers or threads). This
//!   keeps captured events alive across callback replacement, matches active reset
//!   and keeps `Kernel: Send`; getters return owned snapshots. `Dump` and debug
//!   index arrays remain omitted.
//! - **`RecordDependencies`** runs on the tracker's lists, which hold notification
//!   keys: the caller translates keys and B-rep entities. `StopTracking` without the
//!   B-rep ([`TrackTopologyChanges::stop_tracking`], [`TrackTopologyChanges::finish`])
//!   records none; [`TrackTopologyChanges::stop_tracking_with_brep`] is the full one.
//!   Both stop methods clear the callback (and `stop_tracking_with_brep` records
//!   post-edit dependencies) only when [`TrackTopologyChanges::is_tracking`] holds,
//!   where upstream tests `m_pLastNotifyCallback == NULL`, which also holds for a
//!   tracker never started or one whose callback another caller replaced, and fails
//!   for a tracker started twice, whose callback then stays installed (WR-17).
//! - `AssertValid`, `CheckPointerChain`, `Dump`, the obsolete `NewMark*` / `Mark2`
//!   helpers, `UnMark`, `IsUnMarked`, `IsMarkLocked`, the flag bit helpers and the
//!   placement `operator new` / `delete` are not part of this unit.
pub(crate) use ::solidcore_geometry1::topology::topology::*;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex, MutexGuard};

use crate::error::{EntityRef, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{Context, MarkType, NotifyCallback};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::topology::brep::p1::is_live_topology_member;
use crate::topology::{edge, vertex, Brep, BrepId, EdgeId, FaceId};

/// `SmTopology::GetTypeString`.
pub const TYPE_STRING: &str = "SmTopology_TYPE";

/// `SmTopology::GetClassString`.
pub const CLASS_STRING: &str = "SmTopology";

/// Where [`notify`] finds the [`Topology`] record of an object.
pub trait TopologyRecords {
    /// The record of `key`, if it is a topology object.
    fn topology(&self, key: ObjectKey) -> Option<&Topology>;
    /// Mutable access to the record of `key`.
    fn topology_mut(&mut self, key: ObjectKey) -> Option<&mut Topology>;
}

/// Methods of [`NotifyRecords`] that need more than its own crate has.
pub trait NotifyRecordsInBrep1: Sized {
    fn reset_to_keys(&mut self, keys: &[ObjectKey]);
}

impl NotifyRecordsInBrep1 for NotifyRecords {
    /// Makes the store hold a default record for exactly the keys `keys` (ascending,
    /// without repeats) and no other, as clearing it and adding a default record for
    /// each key would, and forgets which objects were seeded (which keys passed the
    /// reserved-key check does not depend on the records, so that is kept). Only
    /// the records handed out mutably since the last reset (or all, after a bulk
    /// access) are reset; the others are default already. The key sets are matched in
    /// one ascending walk of both.
    fn reset_to_keys(&mut self, keys: &[ObjectKey]) {
        self.forget_seeding();
        // (the records reset, then the one walk of the records and of `keys`)
        let reset = if self.all_changed {
            self.map.len()
        } else {
            self.changed.len()
        };
        self.note_visits(
            reset
                .saturating_add(self.map.len())
                .saturating_add(keys.len()),
        );
        if self.all_changed {
            for record in self.map.values_mut() {
                *record = Topology::default();
            }
        } else {
            for key in &self.changed {
                if let Some(record) = self.map.get_mut(key) {
                    *record = Topology::default();
                }
            }
        }
        self.changed.clear();
        self.all_changed = false;
        let (mut gone, mut new) = (Vec::new(), Vec::new());
        let mut wanted = keys.iter().peekable();
        for key in self.map.keys() {
            while let Some(&w) = wanted.next_if(|w| *w < key) {
                new.push(w);
            }
            if wanted.next_if(|w| *w == key).is_none() {
                gone.push(*key);
            }
        }
        new.extend(wanted.copied());
        // (the keys removed and the keys added, each once more)
        self.note_visits(gone.len().saturating_add(new.len()));
        for key in gone {
            self.map.remove(&key);
        }
        for key in new {
            self.map.insert(key, Topology::default());
        }
    }
}

impl TopologyRecords for NotifyRecords {
    fn topology(&self, key: ObjectKey) -> Option<&Topology> {
        self.map.get(&key)
    }

    fn topology_mut(&mut self, key: ObjectKey) -> Option<&mut Topology> {
        self.note_changed(key);
        self.map.get_mut(&key)
    }
}

impl TopologyRecords for BTreeMap<ObjectKey, Topology> {
    fn topology(&self, key: ObjectKey) -> Option<&Topology> {
        self.get(&key)
    }

    fn topology_mut(&mut self, key: ObjectKey) -> Option<&mut Topology> {
        self.get_mut(&key)
    }
}

/// The error of a notified object that has no [`Topology`] record.
const NOT_TOPOLOGY: SolidError = SolidError::InvalidInput {
    operation: "topology::topology::notify",
    reason: "notified object is not a topology object",
};

fn record<R: TopologyRecords + ?Sized>(records: &R, key: ObjectKey) -> Result<Topology> {
    records.topology(key).copied().ok_or(NOT_TOPOLOGY)
}

fn record_mut<R: TopologyRecords + ?Sized>(
    records: &mut R,
    key: ObjectKey,
) -> Result<&mut Topology> {
    records.topology_mut(key).ok_or(NOT_TOPOLOGY)
}

/// Carries the flags (unless `merge`), the three general marks (zeroed instead when
/// `reset_marks`) and the user values of `src` to `dst`: one target of `Notify`.
fn propagate(src: &Topology, dst: &mut Topology, merge: bool, reset_marks: bool) {
    if !merge {
        dst.set_all_flags(src.all_flags());
    }
    if reset_marks {
        // init marks for next mark usage - don't copy marks
        dst.marks[..3].fill(0);
    } else {
        dst.marks[..3].copy_from_slice(&src.marks[..3]);
    }
    dst.user_index1 = src.user_index1;
    dst.user_index2 = src.user_index2;
    dst.user_ptr1 = src.user_ptr1;
}

/// `SmTopology::Notify`: for splits, merges, copies and coincidences, carries the
/// flags, the three general marks and the user values of the source object to the
/// other objects of the operation, then passes the notification to
/// [`a_object::notify`] (attribute handlers and context callbacks).
///
/// | operation      | source (`this`)  | targets            | kind  |
/// |----------------|------------------|--------------------|-------|
/// | `SplitInBrep`  | `data1`          | `data2`, `data3`   |       |
/// | `MergeInBrep`  | `data2`          | `data1`, `data2`   | merge |
/// | `Copy`         | `this`           | `data1`            | copy  |
/// | `Split`        | `this`           | `data1`, `data2`   |       |
/// | `Merge`        | `this`           | `data1`, `data2`   | merge |
/// | `Coincident`   | `data2`          | `data1`            |       |
/// | `Construction` | `this` if `data2`| `data2`            | copy  |
///
/// A merge first ORs the two targets' flags into both and does not otherwise copy
/// flags; a copy resets the target's general marks to zero instead of copying them.
/// A target equal to the source is skipped.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] when an object the operation reads or writes has no
/// record in `records` (upstream casts it to `SmTopology*` regardless); errors of
/// [`a_object::notify`].
pub fn notify<R: TopologyRecords + ?Sized>(
    records: &mut R,
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
) -> Result<()> {
    notify_with_regions(
        records, attributes, context, operation, this, data1, data2, data3, None,
    )
}

/// Propagate topology marks, then notify attributes with an actual region lookup.
///
/// # Errors
/// Missing topology records, attribute errors or failed region resolution.
pub fn notify_with_regions<R: TopologyRecords + ?Sized>(
    records: &mut R,
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
    regions: Option<&dyn crate::topology::shell::RegionLookup>,
) -> Result<()> {
    use NotifyOperation as N;
    let key = |o: Option<ObjectRef>| o.map(|r| r.key);
    let mut copy = false;
    let mut merge = false;

    let (p_this, other1, other2) = match operation {
        N::SplitInBrep => (key(data1), key(data2), key(data3)),
        N::MergeInBrep => {
            merge = true;
            (key(data2), key(data1), key(data2))
        }
        N::Copy => {
            copy = true;
            (Some(this.key), key(data1), None)
        }
        N::Split => (Some(this.key), key(data1), key(data2)),
        N::Merge => {
            merge = true;
            (Some(this.key), key(data1), key(data2))
        }
        N::Coincident => (key(data2), key(data1), None),
        N::Construction => {
            if data2.is_some() {
                copy = true;
                (Some(this.key), key(data2), None)
            } else {
                (None, None, None)
            }
        }
        // SM_NO_UNKNOWN: SE_MSG only (compiled out of the release build)
        _ => (None, None, None),
    };

    // for merge
    if let (Some(o1), Some(o2), true) = (other1, other2, merge) {
        let f2 = record(records, o2)?.all_flags();
        let r1 = record_mut(records, o1)?;
        r1.set_all_flags(r1.all_flags() | f2);
        let f1 = r1.all_flags();
        let r2 = record_mut(records, o2)?;
        r2.set_all_flags(f1 | r2.all_flags());
    }

    // propagate the values to pOther1 (a copy resets its marks), then to pOther2
    for (other, reset_marks) in [(other1, copy), (other2, false)] {
        if let (Some(t), Some(o)) = (p_this, other) {
            if o != t {
                let src = record(records, t)?;
                propagate(&src, record_mut(records, o)?, merge, reset_marks);
            }
        }
    }

    // pass the call along to the base class
    a_object::notify_with_regions(
        attributes, context, operation, this, data1, data2, data3, regions,
    )
}

// ---- change tracking ---------------------------------------------------------------

/// One recorded notification (`SmNotifyEvent`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NotifyEvent {
    /// `m_eAction`.
    pub operation: NotifyOperation,
    /// `m_pCaller`.
    pub caller: Option<ObjectRef>,
    /// `m_pData1`.
    pub data1: Option<ObjectRef>,
    /// `m_pData2`.
    pub data2: Option<ObjectRef>,
    /// `m_pData3`.
    pub data3: Option<ObjectRef>,
}

/// The lists a change tracker accumulates (`m_sRmList`, `m_sAddList`, `m_sChgList`,
/// `m_sNotifyList` of `SmTrackTopologyChanges`).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct TopologyChangeLists {
    /// Objects removed from the topology graph (stale handles).
    pub rm_list: Vec<ObjectKey>,
    /// Objects added and not removed since.
    pub add_list: Vec<ObjectKey>,
    /// Objects whose geometry changed: diagnostics only, they request no healing.
    pub chg_list: Vec<ObjectKey>,
    /// The events that changed the lists.
    pub notify_events: Vec<NotifyEvent>,
}

impl TopologyChangeLists {
    /// Empties all four lists (`SmTopologyChangeCallback::ReSetArrays`, also what
    /// `~SmTopologyChangeCallback` does).
    pub fn reset_arrays(&mut self) {
        self.rm_list.clear();
        self.add_list.clear();
        self.chg_list.clear();
        self.notify_events.clear();
    }

    /// `SmTopologyChangeCallback::RecordDependencies(pBrep)`: after a completed edit,
    /// every live vertex or edge on the add list (and every edge reached from such a
    /// vertex) puts its connected edges and faces on both the remove and the add list,
    /// so their properties are replaced. The change list stays diagnostic; removed
    /// handles are never traversed. `entity_of` names a key's entity of `b` (`None`:
    /// not a live member), `key_of` the key of an entity.
    ///
    /// # Errors
    ///
    /// Those of the vertex and edge queries.
    pub fn record_dependencies(
        &mut self,
        b: &Brep,
        entity_of: &dyn Fn(ObjectKey) -> Option<EntityRef>,
        key_of: &dyn Fn(EntityRef) -> ObjectKey,
    ) -> Result<()> {
        let mut targets: Vec<ObjectKey> = Vec::new();
        for &key in &self.add_list {
            if !targets.contains(&key) {
                targets.push(key);
            }
        }
        let mut target = 0;
        while let Some(&key) = targets.get(target) {
            target += 1;
            let entity = entity_of(key);
            if !is_live_topology_member(b, entity) {
                continue;
            }

            let mut edges: Vec<EdgeId> = Vec::new();
            let mut faces: Vec<FaceId> = Vec::new();
            match entity {
                Some(EntityRef::Vertex(v)) => {
                    edges = vertex::edges(b, v, None)?;
                    faces = vertex::faces(b, v)?;
                }
                Some(EntityRef::Edge(e)) => faces = edge::faces(b, e, None)?,
                _ => {}
            }

            for e in edges {
                let key = key_of(EntityRef::Edge(e));
                push_unique(&mut self.rm_list, key);
                push_unique(&mut self.add_list, key);
                push_unique(&mut targets, key);
            }
            for f in faces {
                let key = key_of(EntityRef::Face(f));
                push_unique(&mut self.rm_list, key);
                push_unique(&mut self.add_list, key);
            }
        }
        Ok(())
    }
}

fn push_unique(list: &mut Vec<ObjectKey>, key: ObjectKey) {
    if !list.contains(&key) {
        list.push(key);
    }
}

/// The system notify callback a [`TrackTopologyChanges`] installs
/// (`SmTopologyChangeCallback`), tagged with its tracker's key.
#[derive(Debug)]
pub struct TopologyChangeCallback {
    tracker: u64,
    state: Arc<Mutex<ChangeState>>,
}

#[derive(Debug, Default)]
pub struct ChangeState {
    lists: TopologyChangeLists,
    // A present None is a known null owner; absent metadata is never guessed.
    owners: BTreeMap<ObjectKey, Option<ObjectRef>>,
    failure: Option<SolidError>,
}

fn change_state(state: &Mutex<ChangeState>) -> MutexGuard<'_, ChangeState> {
    // These private locks never execute user code. Recovering the ordered state
    // after poisoning also preserves partial native notification effects.
    match state.lock() {
        Ok(state) => state,
        Err(poisoned) => poisoned.into_inner(),
    }
}

impl TopologyChangeCallback {
    /// Creates a callback with no geometry-owner metadata. Direct topology
    /// notifications require none; geometry walks require [`Self::with_owners`].
    #[must_use]
    pub fn new(tracker: u64) -> Self {
        Self::with_owners(tracker, BTreeMap::new())
    }

    /// Uses actual curve/surface owners and edgeuse-to-edge links supplied by the
    /// caller's object store. Keys must be the keys used by notifications.
    #[must_use]
    pub fn with_owners(tracker: u64, owners: BTreeMap<ObjectKey, Option<ObjectRef>>) -> Self {
        Self {
            tracker,
            state: Arc::new(Mutex::new(ChangeState {
                owners,
                ..ChangeState::default()
            })),
        }
    }

    /// Key of the tracker that installed this callback.
    #[must_use]
    pub const fn tracker(&self) -> u64 {
        self.tracker
    }

    /// Captured native change lists, including stale identities in the remove list.
    #[must_use]
    pub fn lists(&self) -> TopologyChangeLists {
        change_state(&self.state).lists.clone()
    }

    /// A missing owner mapping or excessive owner chain encountered while notifying.
    /// `SmObject::Notify` ignores callback statuses, so consumers must check this.
    #[must_use]
    pub fn failure(&self) -> Option<SolidError> {
        change_state(&self.state).failure.clone()
    }

    fn capture(
        &mut self,
        operation: NotifyOperation,
        caller: ObjectRef,
        data1: Option<ObjectRef>,
        data2: Option<ObjectRef>,
        data3: Option<ObjectRef>,
    ) -> Result<()> {
        use NotifyOperation::{
            AddToBrep, ChangeGeometry, ChangeOwner, Destruction, Merge, MergeInBrep, PostEdit,
            RegPropagation, RmFromBrep, Split, SplitInBrep, TrimNoSplitInBrep,
        };
        let mut state = change_state(&self.state);
        if operation == RegPropagation {
            return Ok(());
        }
        let mut tracked = match operation {
            ChangeGeometry | PostEdit => Some(caller),
            Split | Merge => data3,
            _ => data1,
        };
        if (operation == PostEdit && geometry_type(caller.type_code))
            || matches!(operation, Split | Merge)
        {
            // wasm has no stack guard; a finite loop also bounds corrupt cycles.
            let mut depth = 0;
            while let Some(object) = tracked {
                if !geometry_type(object.type_code) && !matches!(object.type_code, 16005 | 16031) {
                    break;
                }
                if depth >= 64 {
                    return Err(SolidError::invalid_input(
                        "topology::topology::track_changes",
                        "geometry owner chain exceeds 64",
                    ));
                }
                depth += 1;
                tracked = *state
                    .owners
                    .get(&object.key)
                    .ok_or(SolidError::Unsupported {
                        operation: "topology::topology::track_changes",
                        reason: "actual geometry owner or edgeuse-to-edge mapping is required",
                    })?;
            }
        }
        // Maintain actual metadata for later callbacks, without adding events.
        if operation == ChangeOwner {
            state.owners.insert(caller.key, data1);
        }
        if operation == Destruction {
            if let Some(object) = data1 {
                state.owners.remove(&object.key);
            }
        }
        let Some(tracked) =
            tracked.filter(|o| matches!(o.type_code, 16002 | 16016 | 16021 | 16033 | 16034))
        else {
            return Ok(());
        };
        if matches!(
            operation,
            AddToBrep
                | SplitInBrep
                | MergeInBrep
                | TrimNoSplitInBrep
                | RmFromBrep
                | ChangeGeometry
                | PostEdit
                | Split
                | Merge
        ) {
            state.lists.notify_events.push(NotifyEvent {
                operation,
                caller: Some(caller),
                data1,
                data2,
                data3,
            });
        }
        let lists = &mut state.lists;
        match operation {
            AddToBrep => add_unique(&mut lists.add_list, data1),
            SplitInBrep => {
                add_unique(&mut lists.rm_list, data1);
                remove_key(&mut lists.add_list, data1);
                remove_key(&mut lists.chg_list, data1);
                add_unique(&mut lists.add_list, data2);
                add_unique(&mut lists.add_list, data3);
            }
            MergeInBrep => {
                add_unique(&mut lists.rm_list, data1);
                add_unique(&mut lists.rm_list, data2);
                for object in [data1, data2] {
                    remove_key(&mut lists.add_list, object);
                    remove_key(&mut lists.chg_list, object);
                }
                add_unique(&mut lists.add_list, data1);
            }
            TrimNoSplitInBrep => {
                add_unique(&mut lists.rm_list, data1);
                remove_key(&mut lists.chg_list, data1);
                add_unique(&mut lists.add_list, data1);
            }
            RmFromBrep => {
                add_unique(&mut lists.rm_list, data1);
                remove_key(&mut lists.add_list, data1);
                remove_key(&mut lists.chg_list, data1);
            }
            ChangeGeometry | Split | Merge => add_unique(&mut lists.chg_list, Some(tracked)),
            PostEdit => {
                if tracked == caller {
                    add_unique(&mut lists.rm_list, Some(tracked));
                    add_unique(&mut lists.add_list, Some(tracked));
                } else {
                    add_unique(&mut lists.chg_list, Some(tracked));
                }
            }
            Destruction => {
                remove_key(&mut lists.add_list, data1);
                remove_key(&mut lists.chg_list, data1);
            }
            _ => {}
        }
        Ok(())
    }
}

fn geometry_type(t: i64) -> bool {
    use crate::curve::curve::p2 as c;
    use crate::surface::surface::p2 as s;
    matches!(
        t,
        c::TYPE
            | c::LINE_TYPE
            | c::CONIC_TYPE
            | c::CIRCLE_TYPE
            | c::ELLIPSE_TYPE
            | c::PARABOLA_TYPE
            | c::HYPERBOLA_TYPE
            | c::COMPOSITE_CURVE_TYPE
            | c::BSPLINE_CURVE_TYPE
            | c::HERMITE_CURVE_TYPE
            | c::OFFSET_CURVE_TYPE
            | c::PROJECTED_CURVE_TYPE
            | c::ISO_CURVE_TYPE
            | c::CRV_ON_SURF_TYPE
            | c::TANGENT_FIELD_TYPE
            | c::CRV_IN_VOLUME_TYPE
            | s::TYPE
            | s::B_SPLINE_SURFACE_TYPE
            | s::PLANE_TYPE
            | s::CONE_TYPE
            | s::CYLINDER_TYPE
            | s::SPHERE_TYPE
            | s::TORUS_TYPE
            | s::SURF_OF_REVOLUTION_TYPE
            | s::SURF_OF_EXTRUSION_TYPE
            | s::CURVE_BOUNDED_SURFACE_TYPE
            | s::SRF_IN_VOLUME_TYPE
            | s::OFFSET_SURFACE_TYPE
            | s::STEP_SURFACE_TYPE
    )
}

fn add_unique(list: &mut Vec<ObjectKey>, object: Option<ObjectRef>) {
    if let Some(object) = object {
        if !list.contains(&object.key) {
            list.push(object.key);
        }
    }
}
fn remove_key(list: &mut Vec<ObjectKey>, object: Option<ObjectRef>) {
    if let Some(i) = object.and_then(|o| list.iter().position(|&k| k == o.key)) {
        list.remove(i);
    }
}

impl NotifyCallback for TopologyChangeCallback {
    fn execute(
        &mut self,
        operation: NotifyOperation,
        caller: ObjectRef,
        data1: Option<ObjectRef>,
        data2: Option<ObjectRef>,
        data3: Option<ObjectRef>,
    ) -> Result<()> {
        let result = self.capture(operation, caller, data1, data2, data3);
        let mut state = change_state(&self.state);
        if state.failure.is_none() {
            state.failure = result.as_ref().err().cloned();
        }
        result
    }
    fn as_any(&self) -> Option<&dyn core::any::Any> {
        Some(self)
    }
    /// The owner link the geometry walk of a later `SM_NO_POST_EDIT` follows
    /// (upstream: `GetOwner()` / `GetEdge()` of the object).
    fn owner_link(&mut self, object: ObjectKey, owner: Option<ObjectRef>) {
        change_state(&self.state).owners.insert(object, owner);
    }
}

/// Tracks changes to a B-rep's topology graph through its context's system notify
/// callback (`SmTrackTopologyChanges`).
#[derive(Debug)]
pub struct TrackTopologyChanges {
    /// `m_pBrep`: the tracked B-rep (`None` for null).
    brep: Option<BrepId>,
    /// Tags this tracker's callback ([`TopologyChangeCallback::tracker`]).
    key: u64,
    /// The accumulated lists, shared with the callback this tracker installs; that
    /// sharing identifies the callback in a context (upstream: its address).
    state: Arc<Mutex<ChangeState>>,
    /// `m_pLastNotifyCallback != NULL`: a system callback was already installed when
    /// tracking last started.
    last_notify_callback: bool,
}

impl TrackTopologyChanges {
    /// `SmTrackTopologyChanges(pBrep, bStartNow)`: a tracker of `brep` whose
    /// callback is recognised by `key` (unique among live trackers of a context).
    /// `context` is the B-rep's context. Starts tracking when `start_now`, else just
    /// empties the lists.
    pub fn new(
        brep: Option<BrepId>,
        key: u64,
        start_now: bool,
        context: Option<&mut Context>,
    ) -> Self {
        let mut t = Self {
            brep,
            key,
            state: Arc::new(Mutex::new(ChangeState::default())),
            last_notify_callback: false,
        };
        // when asked start tracking now - else just init the Rm and Add arrays.
        if start_now {
            t.start_tracking(context);
        } else {
            t.reset_arrays();
        }
        t
    }

    /// The tracked B-rep.
    #[must_use]
    pub const fn brep(&self) -> Option<BrepId> {
        self.brep
    }

    /// Whether a system callback was already installed when tracking last started
    /// (`m_pLastNotifyCallback != NULL`), this tracker's own included when it was
    /// started twice. [`TrackTopologyChanges::stop_tracking`] does not read it: it
    /// tests [`TrackTopologyChanges::is_tracking`].
    #[must_use]
    pub const fn last_notify_callback(&self) -> bool {
        self.last_notify_callback
    }

    /// The key identifying this tracker's callback.
    #[must_use]
    pub const fn key(&self) -> u64 {
        self.key
    }

    /// Empties the lists and, when the B-rep and its context exist and the context
    /// has no system notify callback, installs this tracker's callback
    /// (`StartTracking`). An already installed callback is left in place (upstream
    /// retains it and starts no nested tracking).
    pub fn start_tracking(&mut self, context: Option<&mut Context>) {
        // init internal arrays
        self.reset_arrays();

        // when m_pBrep and its Context exist
        if let (Some(_), Some(context)) = (self.brep, context) {
            // start TopoGraph Change Tracking
            self.last_notify_callback = context.sys_notify_callback().is_some();
            if !self.last_notify_callback {
                context.set_sys_notify_callback(Some(Box::new(TopologyChangeCallback {
                    tracker: self.key,
                    state: Arc::clone(&self.state),
                })));
            }
        }
    }

    /// Whether the context's system notify callback is the one this tracker
    /// installed (`IsTracking`): it shares this tracker's lists, so a separately
    /// created callback with the same key is not.
    #[must_use]
    pub fn is_tracking(&self, context: Option<&Context>) -> bool {
        let Some(context) = context.filter(|_| self.brep.is_some()) else {
            return false;
        };
        context
            .sys_notify_callback()
            .and_then(NotifyCallback::as_any)
            .and_then(|a| a.downcast_ref::<TopologyChangeCallback>())
            .is_some_and(|c| Arc::ptr_eq(&c.state, &self.state))
    }

    /// When [`TrackTopologyChanges::is_tracking`] holds, clears the context's system
    /// notify callback (`StopTracking`); otherwise does nothing. Upstream clears it
    /// whenever this tracker found none installed when it started, which also wipes
    /// out a callback installed after a tracker that never started, or one that
    /// replaced this tracker's (WR-17). Without the B-rep no dependencies are
    /// recorded: [`TrackTopologyChanges::stop_tracking_with_brep`] is the full
    /// `StopTracking`.
    pub fn stop_tracking(&mut self, context: Option<&mut Context>) {
        if let Some(context) = context {
            if self.is_tracking(Some(&*context)) {
                // turn off SmObject::Notify() tracking
                context.set_sys_notify_callback(None);
            }
        }
    }

    /// `StopTracking` with the tracked B-rep `b`: [`TrackTopologyChanges::stop_tracking`],
    /// then, when [`TrackTopologyChanges::is_tracking`] held before stopping, its
    /// lists record the dependencies of the completed edit
    /// ([`TopologyChangeLists::record_dependencies`]; notifications can occur midway
    /// through rewiring edge uses, so they are traversed only now). `entity_of` /
    /// `key_of` translate the notification keys.
    ///
    /// # Errors
    ///
    /// Those of [`TopologyChangeLists::record_dependencies`].
    pub fn stop_tracking_with_brep(
        &mut self,
        context: Option<&mut Context>,
        b: &Brep,
        entity_of: &dyn Fn(ObjectKey) -> Option<EntityRef>,
        key_of: &dyn Fn(EntityRef) -> ObjectKey,
    ) -> Result<()> {
        let was_tracking = self.is_tracking(context.as_deref());
        self.stop_tracking(context);
        if was_tracking {
            // Notifications can occur midway through rewiring edgeuses. Traverse
            // dependencies only now, after the caller has completed its edit.
            change_state(&self.state)
                .lists
                .record_dependencies(b, entity_of, key_of)?;
        }
        Ok(())
    }

    /// Removed identities (which can be stale), captured even if a foreign
    /// callback has replaced this tracker's callback since the event.
    #[must_use]
    pub fn rm_list(&self) -> Vec<ObjectKey> {
        change_state(&self.state).lists.rm_list.clone()
    }

    /// Added identities in native first-insertion order.
    #[must_use]
    pub fn add_list(&self) -> Vec<ObjectKey> {
        change_state(&self.state).lists.add_list.clone()
    }

    /// A snapshot of all captured lists, active or stopped.
    #[must_use]
    pub fn lists(&self) -> TopologyChangeLists {
        change_state(&self.state).lists.clone()
    }

    /// A capture failure, including one whose callback status native Notify ignores.
    #[must_use]
    pub fn failure(&self) -> Option<SolidError> {
        change_state(&self.state).failure.clone()
    }

    /// Supplies actual geometry owners and edgeuse-to-edge links for later events.
    pub fn set_owner_metadata(&mut self, owners: BTreeMap<ObjectKey, Option<ObjectRef>>) {
        change_state(&self.state).owners = owners;
    }

    /// Empties all captured lists (`ReSetArrays`), including the active callback's
    /// arrays. The shared allocation survives callback replacement and stop.
    pub fn reset_arrays(&mut self) {
        let mut state = change_state(&self.state);
        state.lists.reset_arrays();
        state.failure = None;
    }

    /// The destructor `~SmTrackTopologyChanges`: stops tracking if this tracker's
    /// callback is installed.
    pub fn finish(mut self, mut context: Option<&mut Context>) {
        if self.is_tracking(context.as_deref()) {
            self.stop_tracking(context.take());
        }
    }
}
