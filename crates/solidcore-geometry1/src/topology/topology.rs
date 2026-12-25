// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::topology` has in this crate, besides all that the crates below have under this name.


use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Mutex, MutexGuard};

use crate::error::{EntityRef, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{Context, MarkType, NotifyCallback};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::topology::edge;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::FaceId;

/// `SmTopology_TYPE` (`TOPO_BASE_TYPE + 1`).
pub const TYPE: i64 = 16001;

/// `SmTopology::IsKindOf`: [`TYPE`], then the `SmAObject` chain.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    if t == TYPE {
        true
    } else {
        a_object::is_kind_of(t)
    }
}

/// Index of each mark type's value in [`Topology`]'s mark array (`m_lMark`,
/// `m_lMark2`, `m_lMark3`, `m_lMarkIO`, `m_lMarkAssert`); unknown types use the IO
/// mark, as the `default:` branches upstream.
const fn mark_slot(mark_type: MarkType) -> usize {
    match mark_type {
        MarkType::Mark => 0,
        MarkType::Mark2 => 1,
        MarkType::Mark3 => 2,
        MarkType::MarkAssert => 4,
        MarkType::MarkIo | MarkType::NoMark | MarkType::AllMarks => 3,
    }
}

/// The data every topology object carries (`SmTopology`'s members).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Topology {
    /// `m_pListOwner`.
    pub list_owner: Option<ObjectKey>,
    /// `m_pNext`.
    pub next: Option<ObjectKey>,
    /// `m_pLast`.
    pub last: Option<ObjectKey>,
    /// `m_lMark`, `m_lMark2`, `m_lMark3`, `m_lMarkIO`, `m_lMarkAssert`.
    pub marks: [u64; 5],
    /// `m_lFlags`.
    pub flags: u64,
    /// `m_lUserIndex1`.
    pub user_index1: u64,
    /// `m_lUserIndex2`.
    pub user_index2: u64,
    /// `m_pUserPtr1` (opaque; `0` is null).
    pub user_ptr1: u64,
    /// `m_bIsSmallTopology`.
    pub small: bool,
}

impl Topology {
    /// `SmTopology()`: unlinked, every mark, flag and user value zero.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            list_owner: None,
            next: None,
            last: None,
            marks: [0; 5],
            flags: 0,
            user_index1: 0,
            user_index2: 0,
            user_ptr1: 0,
            small: false,
        }
    }

    /// The owner of the list this object is on (`GetOwner`).
    #[must_use]
    pub const fn owner(&self) -> Option<ObjectKey> {
        self.list_owner
    }

    /// The next object on the owner's list (`GetNext`).
    #[must_use]
    pub const fn next(&self) -> Option<ObjectKey> {
        self.next
    }

    /// The previous object on the owner's list (`GetLast`).
    #[must_use]
    pub const fn last(&self) -> Option<ObjectKey> {
        self.last
    }

    /// Sets the list owner and neighbours (what `SmOwningTopology`, a friend class,
    /// writes when it links or unlinks the object).
    pub fn set_list_links(
        &mut self,
        owner: Option<ObjectKey>,
        next: Option<ObjectKey>,
        last: Option<ObjectKey>,
    ) {
        self.list_owner = owner;
        self.next = next;
        self.last = last;
    }

    /// `IsConnectedTo(const SmTopology*)` of the base class: `false` (the derived
    /// kinds override it).
    #[must_use]
    pub const fn is_connected_to(&self, _target: Option<ObjectKey>) -> bool {
        false
    }

    /// All flags as one bit array (`GetAllFlags`).
    #[must_use]
    pub const fn all_flags(&self) -> u64 {
        self.flags
    }

    /// Replaces all flags (`SetAllFlags`).
    pub fn set_all_flags(&mut self, flags: u64) {
        self.flags = flags;
    }

    /// The first user index (`GetUserIndex1`).
    #[must_use]
    pub const fn user_index1(&self) -> u64 {
        self.user_index1
    }

    /// The second user index (`GetUserIndex2`).
    #[must_use]
    pub const fn user_index2(&self) -> u64 {
        self.user_index2
    }

    /// The user pointer (`GetUserPtr1`; `0` is null).
    #[must_use]
    pub const fn user_ptr1(&self) -> u64 {
        self.user_ptr1
    }

    /// Sets the first user index (`SetUserIndex1`).
    pub fn set_user_index1(&mut self, index: u64) {
        self.user_index1 = index;
    }

    /// Sets the second user index (`SetUserIndex2`).
    pub fn set_user_index2(&mut self, index: u64) {
        self.user_index2 = index;
    }

    /// Sets the user pointer (`SetUserPtr1`; `0` is null).
    pub fn set_user_ptr1(&mut self, ptr: u64) {
        self.user_ptr1 = ptr;
    }

    /// Whether the object is intended to be tiny (`m_bIsSmallTopology`).
    #[must_use]
    pub const fn is_small_topology(&self) -> bool {
        self.small
    }

    /// The object's zone tolerance (`GetTolerance` of the `SM_USE_OLDTOL` build):
    /// [`tol::ZONE_TOL_3D`] for the base class.
    #[must_use]
    pub const fn tolerance(&self) -> f64 {
        tol::ZONE_TOL_3D
    }

    /// Marks the object with the context's current value of `mark_type` (`Mark`).
    /// Nothing happens for [`MarkType::NoMark`] or a null context;
    /// [`MarkType::AllMarks`] sets the IO mark.
    pub fn mark(&mut self, context: Option<&Context>, mark_type: MarkType) {
        if mark_type != MarkType::NoMark {
            let Some(context) = context else {
                // This should not happen
                return;
            };
            let mark = context.current_mark(mark_type);
            if let Some(m) = self.marks.get_mut(mark_slot(mark_type)) {
                *m = mark;
            }
        }
    }

    /// The object's value of `mark_type` (`GetMark`); [`MarkType::NoMark`] and
    /// [`MarkType::AllMarks`] give the IO mark.
    #[must_use]
    pub fn get_mark(&self, mark_type: MarkType) -> u64 {
        self.marks.get(mark_slot(mark_type)).copied().unwrap_or(0)
    }

    /// Whether the object carries the context's current value of `mark_type`
    /// (`IsMarked`).
    #[must_use]
    pub fn is_marked(&self, context: &Context, mark_type: MarkType) -> bool {
        self.get_mark(mark_type) == context.current_mark(mark_type)
    }
}

/// The topology records of the objects a caller notifies through, keyed by their
/// notification identities: upstream keeps one in every object (`SmTopology`'s
/// members). Reads go through the map ([`Deref`](std::ops::Deref)); writes go through
/// the methods here, so a store also remembers how far each B-rep's objects have been
/// checked and given a record (`topology::brep::p3`), which a removal forgets.
#[derive(Debug, Clone, Default)]
pub struct NotifyRecords {
    pub map: BTreeMap<ObjectKey, Topology>,
    pub progress: Vec<SeedProgress>,
    /// The keys of the records handed out mutably since [`Self::reset_changed`] last ran,
    /// in hand-out order, with repeats (not upstream: so a reset visits only those).
    pub changed: Vec<ObjectKey>,
    /// Whether any record may have changed without its key in `changed` (a bulk
    /// mutable access, or records given at construction).
    pub all_changed: bool,
    /// The B-rep value and key scheme the store was last made exact for, if no record
    /// has been removed other than by a reset since ([`Self::changed_since`]).
    pub mark: Option<ReseedMark>,
    /// The arena slots and keys visited to check, seed and reset the store since
    /// [`Self::take_visits`] last ran (a tally for `Kernel::work_counters`; no result
    /// reads it).
    pub visits: u64,
}

/// What a [`NotifyRecords`] was last made exact for (not upstream): a default record for
/// every live object of one B-rep value under one key scheme, and for the B-rep, and no
/// other (`topology::brep::p3::reseed_records`). Arenas only append and empty slots for
/// good, and the value logs each emptied slot ([`RemovalLog`]), so the objects added and
/// removed since are those past `slots` and past `removed` in the log.
#[derive(Debug, Clone)]
pub struct ReseedMark {
    /// The key scheme: the B-rep's key, its serial and the key of each kind's first index
    /// (`topology::brep::p3`'s progress id).
    pub scheme: Vec<u64>,
    /// The B-rep value ([`RemovalLog`]'s tag), held so its allocation names no other.
    pub value: Arc<()>,
    /// The slot count of each kind then.
    pub slots: [usize; 10],
    /// The length of the value's removal log then.
    pub removed: usize,
}

/// The objects removed from one B-rep value, in removal order, under a tag naming that
/// value (not upstream). `Clone` gives an empty log under a new tag: a copy, a snapshot or
/// a value put back is another value, whose log does not continue this one.
#[derive(Debug, Default)]
pub struct RemovalLog {
    tag: ProgressTag,
    removed: Vec<EntityRef>,
}

impl Clone for RemovalLog {
    /// An empty log: the copy is another B-rep value.
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl RemovalLog {
    /// Logs the removal of `e`.
    pub fn push(&mut self, e: EntityRef) {
        self.removed.push(e);
    }

    /// The value's tag, made on first use.
    pub fn tag(&mut self) -> Arc<()> {
        self.tag.get()
    }

    /// The objects removed so far, in removal order.
    pub fn removed(&self) -> &[EntityRef] {
        &self.removed
    }
}

/// How far a [`NotifyRecords`] has checked and seeded the objects of one B-rep value,
/// under one identity, per entity kind (`topology::brep::p3`). A B-rep value's arenas
/// only append and empty slots for good, so indices below a mark stay as they were.
#[derive(Debug, Clone, Default)]
pub struct SeedProgress {
    /// The B-rep and the caller identity the progress holds for.
    pub id: Vec<u64>,
    /// The B-rep value it was taken on ([`ProgressTag`]).
    pub instance: Arc<()>,
    /// Per kind: no arena index from here on has passed the reserved-key check yet.
    pub checked_to: [usize; 10],
    /// Per kind: the indices below `checked_to` that have not passed it (all of them
    /// emptied slots, which a check only covers once they fall in its window).
    pub unchecked: [BTreeSet<usize>; 10],
    /// Per kind: the arena length up to which every live object has its record.
    pub seeded_to: [usize; 10],
}

/// Names one B-rep value for a [`NotifyRecords`]' progress: what was checked and
/// seeded of one value stays so, but a copy is another value (`Clone` gives an empty
/// tag) whose objects may differ. Compared by allocation ([`Arc::ptr_eq`]), never hashed.
#[derive(Debug, Default)]
pub struct ProgressTag(Option<Arc<()>>);

impl Clone for ProgressTag {
    /// An empty tag: the copy is another B-rep value.
    fn clone(&self) -> Self {
        Self(None)
    }
}

impl ProgressTag {
    /// The same tag, for a [`crate::topology::Snapshot`] that stands in for this value
    /// while it is not live (put back in its place or dropped).
    pub fn duplicate_for_snapshot(&self) -> Self {
        Self(self.0.clone())
    }

    /// The value's tag, made on first use.
    pub fn get(&mut self) -> Arc<()> {
        Arc::clone(self.0.get_or_insert_with(|| Arc::new(())))
    }
}

impl std::ops::Deref for NotifyRecords {
    type Target = BTreeMap<ObjectKey, Topology>;
    fn deref(&self) -> &Self::Target {
        &self.map
    }
}

impl PartialEq for NotifyRecords {
    fn eq(&self, other: &Self) -> bool {
        self.map == other.map
    }
}

impl From<BTreeMap<ObjectKey, Topology>> for NotifyRecords {
    fn from(map: BTreeMap<ObjectKey, Topology>) -> Self {
        let all_changed = !map.is_empty();
        Self {
            map,
            progress: Vec::new(),
            changed: Vec::new(),
            all_changed,
            mark: None,
            visits: 0,
        }
    }
}

impl FromIterator<(ObjectKey, Topology)> for NotifyRecords {
    fn from_iter<I: IntoIterator<Item = (ObjectKey, Topology)>>(iter: I) -> Self {
        Self::from(iter.into_iter().collect::<BTreeMap<_, _>>())
    }
}

impl NotifyRecords {
    /// An empty store.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds `visits` to the tally of the store's work: one for each arena slot, key or record
    /// a pass of a check, a seeding or a reset touches (a slot scanned for a live object,
    /// emptied slots included; a key made, compared, matched, removed or added; a record
    /// reset). Outside it: the ten kinds' own bookkeeping, the progress entries (one for
    /// each B-rep value) and the steps of the map's tree.
    pub fn note_visits(&mut self, visits: usize) {
        self.visits = self
            .visits
            .saturating_add(u64::try_from(visits).unwrap_or(u64::MAX));
    }

    /// The visits noted since this last ran ([`Self::note_visits`]).
    pub fn take_visits(&mut self) -> u64 {
        std::mem::take(&mut self.visits)
    }

    /// Remembers that the record of `key` may change. Past one entry per record the list
    /// is dropped for a full reset, so a store that is never reset stays bounded.
    pub fn note_changed(&mut self, key: ObjectKey) {
        if self.all_changed {
            return;
        }
        if self.changed.len() > self.map.len() {
            self.changed.clear();
            self.all_changed = true;
        } else {
            self.changed.push(key);
        }
    }

    /// The record of `key`, made default first if it has none.
    pub fn or_default(&mut self, key: ObjectKey) -> &mut Topology {
        self.note_changed(key);
        self.map.entry(key).or_default()
    }

    /// Sets the record of `key`, returning the previous one.
    pub fn insert(&mut self, key: ObjectKey, record: Topology) -> Option<Topology> {
        self.note_changed(key);
        self.map.insert(key, record)
    }

    /// Mutable access to the record of `key`.
    pub fn get_mut(&mut self, key: &ObjectKey) -> Option<&mut Topology> {
        self.note_changed(*key);
        self.map.get_mut(key)
    }

    /// Mutable access to every record, in key order.
    pub fn values_mut(
        &mut self,
    ) -> std::collections::btree_map::ValuesMut<'_, ObjectKey, Topology> {
        self.all_changed = true;
        self.map.values_mut()
    }

    /// Removes the record of `key`.
    pub fn remove(&mut self, key: &ObjectKey) -> Option<Topology> {
        self.progress.clear();
        self.mark = None;
        self.map.remove(key)
    }

    /// Keeps the records `keep` accepts (it may also change them).
    pub fn retain(&mut self, keep: impl FnMut(&ObjectKey, &mut Topology) -> bool) {
        self.progress.clear();
        self.all_changed = true;
        self.mark = None;
        self.map.retain(keep);
    }

    /// Removes every record.
    pub fn clear(&mut self) {
        self.progress.clear();
        self.changed.clear();
        self.all_changed = false;
        self.mark = None;
        self.map.clear();
    }

    /// The mark the store was last made exact under ([`Self::made_exact`]), if `same`
    /// accepts it, and the keys of the records handed out mutably since: what a reset to
    /// that mark's B-rep must look at besides the objects added and removed since. Both
    /// are taken from the store. `None` when there is no such mark or a record may have
    /// changed in bulk since.
    pub fn changed_since(
        &mut self,
        same: impl FnOnce(&ReseedMark) -> bool,
    ) -> Option<(ReseedMark, Vec<ObjectKey>)> {
        if self.all_changed {
            return None;
        }
        let mark = self.mark.take_if(|mark| same(mark))?;
        Some((mark, std::mem::take(&mut self.changed)))
    }

    /// Gives `key` a default record when `live`, else none: a step of a reset after
    /// [`Self::changed_since`], so nothing is noted and the mark is kept.
    pub fn settle(&mut self, key: ObjectKey, live: bool) {
        if live {
            self.map.insert(key, Topology::default());
        } else {
            self.map.remove(&key);
        }
    }

    /// Records that the store is now exact under `mark`: a default record for every live
    /// object of the B-rep value `instance` under the key scheme `mark.scheme`, and for the
    /// B-rep, and no other. So that value's objects below `mark.slots` are seeded under
    /// that progress id, and those of any other id or value are not.
    pub fn made_exact(&mut self, mark: ReseedMark, instance: Arc<()>) {
        self.changed.clear();
        self.all_changed = false;
        self.forget_seeding();
        if let Some((_, progress)) = self.progress_for(mark.scheme.clone(), instance) {
            progress.seeded_to = mark.slots;
        }
        self.mark = Some(mark);
    }

    /// Forgets which objects were seeded, keeping which keys passed the check.
    pub fn forget_seeding(&mut self) {
        for progress in &mut self.progress {
            progress.seeded_to = [0; 10];
        }
    }

    /// The records and the progress kept for `id` on the B-rep value `instance` (made
    /// empty if there is none), for `topology::brep::p3`'s per-edit check and seeding,
    /// which only adds records.
    pub fn progress_for(
        &mut self,
        id: Vec<u64>,
        instance: Arc<()>,
    ) -> Option<(&mut BTreeMap<ObjectKey, Topology>, &mut SeedProgress)> {
        // (a value only the store still names is gone: its progress is never used again)
        self.progress.retain(|p| Arc::strong_count(&p.instance) > 1);
        let at = self
            .progress
            .iter()
            .position(|p| p.id == id && Arc::ptr_eq(&p.instance, &instance));
        let Self { map, progress, .. } = self;
        let p = if let Some(at) = at {
            progress.get_mut(at)
        } else {
            progress.push(SeedProgress {
                id,
                instance,
                ..SeedProgress::default()
            });
            progress.last_mut()
        };
        Some((map, p?))
    }
}
