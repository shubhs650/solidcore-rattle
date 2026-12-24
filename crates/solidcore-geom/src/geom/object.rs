// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The kernel's object base: run-time type codes, change notification through the
//! context callbacks, the scoped "temporarily change a value" guard and shapes
//! (sets of faces, edges and vertices with spatial trees of their geometry).
//!
//! Upstream: `source/SMLib/inc/SmObject.h`, `source/SMLib/src/SmObject.cpp`,
//! `source/SMLib/inc/SmShape.h`, `source/SMLib/src/SmShape.cpp`,
//! `source/SMLib/src/SmThreadLocalStorage.cpp`.
//!
//! | Rust                                         | Upstream                                          |
//! |----------------------------------------------|---------------------------------------------------|
//! | [`OBJECT_TYPE`], [`OBJECT_TYPE_STRING`]      | `SmObject::GetType`, `SmObject::GetTypeString`    |
//! | [`is_kind_of`]                               | `SmObject::IsKindOf` (`SM_COMMON_BASE`)           |
//! | [`ObjectRef`]                                | an `SmObject*` argument of `Notify` / `Execute`   |
//! | [`NotifyOperation`]                          | `SmNotifyOperation`                               |
//! | [`notify`]                                   | `SmObject::Notify`                                |
//! | [`report_owner_link`]                        | (none: the `GetOwner()` a callback reads)         |
//! | [`assert_valid`]                             | `SmObject::AssertValid`                           |
//! | [`TemporaryChangeValue`]                     | `SmTemporaryChangeValue<TYPE>`                    |
//! | [`TemporaryChangeValue::empty`]              | `SmTemporaryChangeValue()`                        |
//! | [`TemporaryChangeValue::new`]                | `SmTemporaryChangeValue(TYPE&, TYPE)`             |
//! | [`TemporaryChangeValue::set`]                | `SmTemporaryChangeValue::Set`                     |
//! | [`TemporaryChangeValue::clear`]              | `SmTemporaryChangeValue::Clear`                   |
//! | [`TemporaryChangeValue::use_orig_value`]     | `SmTemporaryChangeValue::UseOrigValue`            |
//! | [`TemporaryChangeValue::use_temp_value`]     | `SmTemporaryChangeValue::UseTempValue`            |
//! | [`TemporaryChangeValue::set_new_value`]      | `SmTemporaryChangeValue::SetNewValue`             |
//! | `Drop for TemporaryChangeValue`              | `~SmTemporaryChangeValue`                         |
//! | [`Shape`], [`Shape::new`]                    | `SmShape`, `SmShape::SmShape`                     |
//! | `Drop` (implicit)                            | `SmShape::~SmShape`                               |
//! | [`Shape::vertex_tree`], [`Shape::curve_tree`], [`Shape::surface_tree`] | `SmShape::GetVertexTree`, `GetCurveTree`, `GetSurfaceTree` |
//! | [`Shape::faces`], [`Shape::edges`], [`Shape::vertices`] | `SmShape::GetFaces`, `GetEdges`, `GetVertices` |
//! | [`Shape::is_in_shape`]                       | `SmShape::IsInShape`                              |
//! | [`Shape::TYPE`], [`Shape::type_code`], [`Shape::type_string`], [`Shape::is_kind_of`] | `SmShape::GetType`, `GetTypeString`, `IsKindOf` |
//!
//! Deviations:
//! - **Object identity and context.** There is no common object base class: an
//!   object taking part in a notification is an [`ObjectRef`] (its type code plus
//!   an opaque [`ObjectKey`] chosen by its owner), and the context an object would
//!   reach through `m_cpContext` is passed explicitly (`None` for an object with a
//!   null context). `SmObject::GetContext` / `SetContext`, the constructors and
//!   destructor, the overloaded `operator new` / `delete` and the thread-local
//!   "been through new" handshake that fed them (`SmThreadLocalStorage::
//!   SetBeenThroughNew` / `GetBeenThroughNew`) therefore have no counterpart.
//! - `SmThreadLocalStorage::GetErrCallbackFunction` (a thread-local error callback
//!   pointer) has no counterpart: errors are returned as [`crate::SolidError`]
//!   values and the port keeps no global or thread-local state.
//! - `SmObjDelete` and `SmTypedArrayDelete<TYPE>` (scoped `delete` helpers) are
//!   Rust ownership (`Box`, `Vec`, `Option::take`); nothing to port.
//! - `SmTemporaryChangeValue` holds the guarded value as a `&mut T` borrow; while
//!   the guard lives the value is read and written through
//!   [`TemporaryChangeValue::get`] / [`TemporaryChangeValue::get_mut`], and a
//!   nested guard of the same value borrows it from the outer guard's `get_mut`.
//!   `UseOrigValue` / `UseTempValue` on a guard that was never `Set` dereference
//!   a null pointer upstream; here they do nothing.
//! - `Notify`'s debug echo (`SM_ECHO_NOTIFY`), `SmObject::Dump`, `SmShape::Draw`
//!   and `GetObjectColor` print or draw only and are not ported. Callback status
//!   values are ignored, as upstream.
//! - **Shape members.** They are `(BrepId, id)` keys resolved in a caller's
//!   [`BrepStore`] (upstream's are pointers into their B-reps). The curve and surface
//!   trees hold the edge and face keys (upstream: the `SmCurve` / `SmSurface`), and
//!   a curve's box uses its edge's interval: a port edge or face owns its own
//!   geometry, so upstream's `GetOwner()` is the entity itself (no composite
//!   topology). The empty shape's `SE_MSG` "no Topology Objects" message is not
//!   ported. A B-rep without infinite region listed last has no context to build
//!   the trees in (upstream dereferences it): [`SolidError::InvalidInput`], as for a
//!   missing face surface, edge curve or edge vertex.
//! - **Marks.** `SmNewMarkAndLock`'s mark is a set of loaded keys per kind: a shape
//!   may span B-reps, and the mark is released before the constructor returns. The
//!   constructor still claims and releases a mark of the kernel's context (its
//!   counter advances, as upstream's). `AddUnique` keeps a set next to each member list.

use std::collections::BTreeSet;

use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::CallbackEvent;
use crate::geom::context::Context;
use crate::geom::context::ALL_MARKS;
use crate::geom::extent3d::Extent3d;
use crate::geom::tree::{NodeGeomType, Tree};
use crate::math::Vec3;
use crate::query;
use crate::topology::edge;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::FaceId;
use crate::topology::VertexId;

/// `SmObject_TYPE` (`OS_BASE_TYPE + 1`).
pub const OBJECT_TYPE: i64 = 11001;

/// `SmObject::GetTypeString`.
pub const OBJECT_TYPE_STRING: &str = "SmObject_TYPE";

/// `SmObject::IsKindOf`: true only for [`OBJECT_TYPE`]. Derived classes check their
/// own type first and end their chain here.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == OBJECT_TYPE
}

/// `SmObject::AssertValid`: the base object has nothing to check.
#[must_use]
pub const fn assert_valid() -> bool {
    true
}

/// An object passed to a notification: its upstream type code (`GetType`) and the
/// key its owner identifies it by.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ObjectRef {
    /// The object's `SM_TYPE` code.
    pub type_code: i64,
    /// The object's identity.
    pub key: ObjectKey,
}

/// Producer-only boundary coverage evidence. Generic notifications retain their
/// existing meaning and do not certify finite-edge containment by themselves.
#[derive(Clone, Copy, Debug)]
pub enum BoundaryEdit {
    /// Starts the existing successful-split construction before either child changes.
    BeginSplit {
        /// Original current edge.
        parent: ObjectRef,
        /// Child over the lower source interval.
        lower: ObjectRef,
        /// Child over the upper source interval.
        upper: ObjectRef,
        /// Existing original interval endpoints.
        bounds: [f64; 2],
        /// Existing source split parameter.
        at: f64,
    },
    /// Commits the same producer's two actual child intervals after all edits succeed.
    CommitSplit {
        /// Original current edge.
        parent: ObjectRef,
        /// Actual copy outcome proving a common source parameter frame.
        copy_source: crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome,
        /// Actual retained lower source span, after physical trim and cleanup.
        lower_source: crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome,
        /// Actual retained upper source span, after physical trim and cleanup.
        upper_source: crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome,
    },
    /// Starts the existing whole-current-edge join before its geometry notifications.
    BeginJoin {
        /// Surviving edge.
        survivor: ObjectRef,
        /// Complete current edge consumed by the join.
        removed: ObjectRef,
    },
    /// Both complete current-edge operands were consumed by the successful join.
    CommitJoin {
        /// Surviving edge.
        survivor: ObjectRef,
        /// Complete current edge consumed by the join.
        removed: ObjectRef,
    },
    /// The actual constructor allocated a new, curve-less edge. This admits
    /// only pending birth metadata, never a `KnownEmpty` source certificate.
    FreshAllocated {
        /// Actual newly allocated edge before its first curve installation.
        target: ObjectRef,
    },
    /// A successful fresh Face/Edge constructor created target from the
    /// opposite actual current edge. This is a deferred dependency, not coverage.
    FreshDependency {
        /// Actual newly allocated target, never a reused or original edge.
        target: ObjectRef,
        /// Exact opposite current edge, still requiring whole-current pair proof.
        opposite: ObjectRef,
    },
    /// Snapshots optional alias state on delivery, before the two original Copies.
    BeginAlias {
        /// Exact first current member of the already-proved finite pair.
        first: ObjectRef,
        /// Exact second current member of the same pair.
        second: ObjectRef,
    },
    /// Both original alias Copies succeeded; no other contribution is repaired.
    CommitAlias {
        /// Exact first member matching the delivered `BeginAlias`.
        first: ObjectRef,
        /// Exact second member matching the delivered `BeginAlias`.
        second: ObjectRef,
    },
    /// An actual producer proved both complete finite current edges are aliases.
    Aliased {
        /// First exact current-edge identity.
        first: ObjectRef,
        /// Second exact current-edge identity.
        second: ObjectRef,
    },
    /// An actual current edge domain changed without a construction witness.
    /// Old whole-boundary evidence must not survive an extension or shortening.
    UncertifiedExtentChanged {
        /// The actual edited current edge in its caller notification domain.
        edge: ObjectRef,
    },
    /// The actual complete current-edge copying constructor succeeded.
    Copied {
        /// Exact source identity in its notification domain.
        source: ObjectRef,
        /// Actual new current-edge identity.
        target: ObjectRef,
    },
}

/// The kind of change a notification reports (`SmNotifyOperation`). The
/// discriminants are the upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(i32)]
pub enum NotifyOperation {
    /// `SM_NO_ADD_TO_BREP`: a topology object was added to a B-rep (caller the B-rep;
    /// data the added object, the B-rep, the added object's geometry).
    AddToBrep = 0,
    /// `SM_NO_SPLIT_IN_BREP`: a topology object was split in a B-rep (data the
    /// original object and the two children).
    SplitInBrep = 1,
    /// `SM_NO_MERGE_IN_BREP`: two topology objects were merged in a B-rep (data the
    /// surviving object, the deleted object, the B-rep).
    MergeInBrep = 2,
    /// `SM_NO_TRIM_NO_SPLIT_IN_BREP`: a boundary object was added to a target object
    /// without splitting it (data the target and the boundary object).
    TrimNoSplitInBrep = 3,
    /// `SM_NO_COINCIDENT`: objects of two B-reps were found coincident (caller B-rep
    /// A; data its object, B-rep B's object, B-rep B).
    Coincident = 4,
    /// `SM_NO_RM_FROM_BREP`: a topology object was removed from a B-rep (data the
    /// removed object, the B-rep, the removed object's geometry).
    RmFromBrep = 5,
    /// `SM_NO_CHANGE_GEOMETRY`: a topology object's geometry changed (data the new
    /// geometry, the B-rep, the old geometry).
    ChangeGeometry = 6,
    /// `SM_NO_CHANGE_OWNER`: a geometry object's owner changed (data the new owner,
    /// its B-rep, the old owner).
    ChangeOwner = 7,
    /// `SM_NO_CONSTRUCTION`: an object was constructed (caller and first data the
    /// new object; second data the object it was copied from).
    Construction = 8,
    /// `SM_NO_COPY`: an object was copied (caller the source; data the copy, the
    /// copy's owner, the source's owner).
    Copy = 9,
    /// `SM_NO_PRE_EDIT`: an object is about to be edited (caller and first data the
    /// object; second data its owner).
    PreEdit = 10,
    /// `SM_NO_POST_EDIT`: an object was edited (caller and first data the object;
    /// second data its owner).
    PostEdit = 11,
    /// `SM_NO_SPLIT`: a geometry object was split (data the two children and the
    /// split object's owner).
    Split = 12,
    /// `SM_NO_MERGE`: two geometry objects were merged (data the two originals and
    /// the merged object's owner).
    Merge = 13,
    /// `SM_NO_REG_PROPAGATION`: a Boolean combined regions of two B-reps (caller
    /// the merge region; data this B-rep's regions, the other B-rep's source
    /// regions, this B-rep's merged region).
    RegPropagation = 14,
    /// `SM_NO_DESTRUCTION`: an object is being deleted (caller and first data the
    /// object).
    Destruction = 15,
    /// `SM_NO_UNKNOWN`: uninitialised value.
    Unknown = 16,
}

impl NotifyOperation {
    /// Every operation, in upstream order.
    pub const ALL: [Self; 17] = [
        Self::AddToBrep,
        Self::SplitInBrep,
        Self::MergeInBrep,
        Self::TrimNoSplitInBrep,
        Self::Coincident,
        Self::RmFromBrep,
        Self::ChangeGeometry,
        Self::ChangeOwner,
        Self::Construction,
        Self::Copy,
        Self::PreEdit,
        Self::PostEdit,
        Self::Split,
        Self::Merge,
        Self::RegPropagation,
        Self::Destruction,
        Self::Unknown,
    ];

    /// The upstream enum value.
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }

    /// The operation with upstream value `code`, if any.
    #[must_use]
    pub fn from_code(code: i32) -> Option<Self> {
        Self::ALL.into_iter().find(|op| op.code() == code)
    }
}

/// `SmObject::Notify`: reports `operation` on `caller` to the context's user
/// notify callback, then to its system notify callback (each only if set). An
/// object with a null context (`context` `None`) notifies nobody. The callbacks'
/// status values are ignored, as upstream.
pub fn notify(
    context: Option<&mut Context>,
    operation: NotifyOperation,
    caller: ObjectRef,
    data1: Option<ObjectRef>,
    data2: Option<ObjectRef>,
    data3: Option<ObjectRef>,
) {
    let Some(context) = context else {
        return;
    };
    context.notify_observers(CallbackEvent::Notify(
        operation,
        caller,
        [data1, data2, data3],
    ));
}

/// Reports to the context's user and system notify callbacks (each only if set) that
/// `object` is owned by `owner` ([`crate::geom::context::NotifyCallback::owner_link`]):
/// upstream callbacks read an object's owner through its pointer, the port's
/// [`ObjectRef`] carries no links. Notifies nothing; an object with a null context
/// reports to nobody.
pub fn report_owner_link(
    context: Option<&mut Context>,
    object: ObjectKey,
    owner: Option<ObjectRef>,
) {
    let Some(context) = context else {
        return;
    };
    context.notify_observers(CallbackEvent::OwnerLink(object, owner));
}

/// Canonical work/storage charge, identical on native and wasm: at most ten
/// u64 words for `BoundaryEdit`, thirteen for its retained `CallbackEvent` slot,
/// and one dispatch/ownership word. No quota depends on host pointer width.
pub const BOUNDARY_EVENT_WORK: usize = 24 * 8;

/// Reserves optional actual-source recording before any extra comparison/record.
pub fn reserve_boundary_source_work(context: Option<&mut Context>, work: usize) -> bool {
    let Some(context) = context else { return false };
    let user = context
        .user_notify_callback_mut()
        .is_some_and(|c| c.reserve_boundary_edit(work));
    let system = context
        .sys_notify_callback_mut()
        .is_some_and(|c| c.reserve_boundary_edit(work));
    let relay = context.reserve_relay_boundary_edit(work);
    user || system || relay
}

/// Reports only an actual producer's coverage witness. Old observers opt out,
/// so geometry-only callers allocate no new diagnostic/metadata queue entries.
pub fn report_boundary_edit(context: Option<&mut Context>, event: BoundaryEdit) {
    let Some(context) = context else { return };
    let storage = BOUNDARY_EVENT_WORK;
    let user = context
        .user_notify_callback_mut()
        .is_some_and(|c| c.reserve_boundary_edit(storage));
    let system = context
        .sys_notify_callback_mut()
        .is_some_and(|c| c.reserve_boundary_edit(storage));
    let relay = context.reserve_relay_boundary_edit(storage);
    if user || system {
        context.notify_observers(CallbackEvent::BoundaryEdit(Box::new(event), [user, system]));
    } else if relay {
        context.notify_relay_boundary_edit(event);
    }
}

/// A scoped change of a value (`SmTemporaryChangeValue<TYPE>`): sets the value on
/// [`TemporaryChangeValue::set`] and puts the old value back when dropped, unless
/// [`TemporaryChangeValue::clear`]ed.
#[derive(Debug)]
pub struct TemporaryChangeValue<'a, T: Copy + PartialEq> {
    /// `m_pOriginalPtr`.
    target: Option<&'a mut T>,
    /// `m_vOldValue`: restored on drop.
    old_value: Option<T>,
    /// `m_vNewValue`: the value used while the guard lives.
    new_value: Option<T>,
    /// `m_bEnabled`.
    enabled: bool,
}

impl<T: Copy + PartialEq> Default for TemporaryChangeValue<'_, T> {
    fn default() -> Self {
        Self::empty()
    }
}

impl<'a, T: Copy + PartialEq> TemporaryChangeValue<'a, T> {
    /// A guard holding no value yet (`SmTemporaryChangeValue()`); call
    /// [`TemporaryChangeValue::set`] to use it.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            target: None,
            old_value: None,
            new_value: None,
            enabled: false,
        }
    }

    /// Changes `*target` to `new_value` until the guard is dropped
    /// (`SmTemporaryChangeValue(TYPE&, TYPE)`).
    pub fn new(target: &'a mut T, new_value: T) -> Self {
        let mut guard = Self::empty();
        guard.set(target, new_value);
        guard
    }

    /// `Set`: remembers `*target` as the value to restore, enables the guard and
    /// writes `new_value` when it differs. A previously held value is released
    /// without being restored, as upstream.
    pub fn set(&mut self, target: &'a mut T, new_value: T) {
        self.old_value = Some(*target);
        self.new_value = Some(new_value);
        self.enabled = true;
        if *target != new_value {
            *target = new_value;
        }
        self.target = Some(target);
    }

    /// `Clear`: the value is no longer restored on drop.
    pub fn clear(&mut self) {
        self.enabled = false;
    }

    /// `UseOrigValue`: writes the remembered old value (no-op without a value).
    pub fn use_orig_value(&mut self) {
        if let (Some(target), Some(old)) = (self.target.as_deref_mut(), self.old_value) {
            *target = old;
        }
    }

    /// `UseTempValue`: writes the temporary value (no-op without a value).
    pub fn use_temp_value(&mut self) {
        if let (Some(target), Some(new)) = (self.target.as_deref_mut(), self.new_value) {
            *target = new;
        }
    }

    /// `SetNewValue`: changes the temporary value used by
    /// [`TemporaryChangeValue::use_temp_value`] (does not write it).
    pub fn set_new_value(&mut self, new_value: T) {
        self.new_value = Some(new_value);
    }

    /// Whether the old value will be restored on drop (`m_bEnabled`).
    #[must_use]
    pub const fn is_enabled(&self) -> bool {
        self.enabled
    }

    /// The guarded value, if the guard holds one.
    #[must_use]
    pub fn get(&self) -> Option<&T> {
        self.target.as_deref()
    }

    /// The guarded value for writing, if the guard holds one.
    pub fn get_mut(&mut self) -> Option<&mut T> {
        self.target.as_deref_mut()
    }
}

impl<T: Copy + PartialEq> Drop for TemporaryChangeValue<'_, T> {
    /// `~SmTemporaryChangeValue`: restores the old value when enabled and changed.
    fn drop(&mut self) {
        if !self.enabled {
            return;
        }
        if let (Some(target), Some(old)) = (self.target.as_deref_mut(), self.old_value) {
            if *target != old {
                *target = old;
            }
        }
    }
}

/// A face of a shape: the B-rep it belongs to and its id there.
pub type FaceKey = (BrepId, FaceId);
/// An edge of a shape: the B-rep it belongs to and its id there.
pub type EdgeKey = (BrepId, EdgeId);
/// A vertex of a shape: the B-rep it belongs to and its id there.
pub type VertexKey = (BrepId, VertexId);

/// A topology object asked about by [`Shape::is_in_shape`] (an upstream
/// `SmTopology*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShapeMember {
    /// An `SmFace`.
    Face(FaceKey),
    /// An `SmEdge`.
    Edge(EdgeKey),
    /// An `SmVertex`.
    Vertex(VertexKey),
    /// Any other topology object (never in a shape).
    Other,
}

/// A collection of faces, edges and vertices, possibly from several B-reps, with
/// spatial trees of their vertices, edge curves and face surfaces (`SmShape`).
/// Adding a B-rep adds all its faces, edges and vertices; adding a face adds its
/// edges and vertices; adding an edge adds its vertices.
#[derive(Debug, Clone, PartialEq)]
pub struct Shape {
    /// `m_pVertexTree`: spatial tree of every vertex.
    pub vertex_tree: Tree<VertexKey>,
    /// `m_pCurveTree`: spatial tree of every edge curve (keyed by the edge).
    pub curve_tree: Tree<EdgeKey>,
    /// `m_pSurfaceTree`: spatial tree of every face surface (keyed by the face).
    pub surface_tree: Tree<FaceKey>,
    /// `m_vFaces`.
    pub faces: Vec<FaceKey>,
    /// `m_vEdges`: the listed edges plus the edges of every face.
    pub edges: Vec<EdgeKey>,
    /// `m_vVertices`: the listed vertices plus those of every face and edge.
    pub vertices: Vec<VertexKey>,
}

impl Shape {
    /// `SmShape_TYPE` (`TOPO_BASE_TYPE + 500`).
    pub const TYPE: i64 = 16500;

    /// The spatial tree of the shape's vertices (`GetVertexTree`).
    #[must_use]
    pub const fn vertex_tree(&self) -> &Tree<VertexKey> {
        &self.vertex_tree
    }

    /// The spatial tree of the shape's edge curves (`GetCurveTree`).
    #[must_use]
    pub const fn curve_tree(&self) -> &Tree<EdgeKey> {
        &self.curve_tree
    }

    /// The spatial tree of the shape's face surfaces (`GetSurfaceTree`).
    #[must_use]
    pub const fn surface_tree(&self) -> &Tree<FaceKey> {
        &self.surface_tree
    }

    /// The shape's faces (`GetFaces`).
    #[must_use]
    pub fn faces(&self) -> &[FaceKey] {
        &self.faces
    }

    /// The shape's edges (`GetEdges`).
    #[must_use]
    pub fn edges(&self) -> &[EdgeKey] {
        &self.edges
    }

    /// The shape's vertices (`GetVertices`).
    #[must_use]
    pub fn vertices(&self) -> &[VertexKey] {
        &self.vertices
    }

    /// Whether a face, edge or vertex is in the shape (`IsInShape`). B-reps were
    /// broken down into their faces, edges and vertices, so any other topology
    /// object is never in a shape.
    #[must_use]
    pub fn is_in_shape(&self, member: ShapeMember) -> bool {
        match member {
            ShapeMember::Face(f) => self.faces.contains(&f),
            ShapeMember::Edge(e) => self.edges.contains(&e),
            ShapeMember::Vertex(v) => self.vertices.contains(&v),
            ShapeMember::Other => false,
        }
    }

    /// `SmShape_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmShape_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmShape_TYPE"
    }

    /// True for `SmShape_TYPE` and its base `SmObject_TYPE` (`IsKindOf`).
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == Self::TYPE || is_kind_of(t)
    }
}

/// The store of a shape with no members (it resolves nothing).
#[derive(Debug, Clone, Copy, Default)]
pub struct NoBreps;

pub const OP_NEW: &str = "geom::object::Shape::new";

/// A member list with `AddUnique` (`list` in insertion order, `set` for lookups).
pub struct UniqueList<K> {
    pub list: Vec<K>,
    pub set: BTreeSet<K>,
}

impl<K> Default for UniqueList<K> {
    fn default() -> Self {
        Self {
            list: Vec::new(),
            set: BTreeSet::new(),
        }
    }
}

impl<K: Copy + Ord> UniqueList<K> {
    /// `SmTArray::AddUnique`.
    pub fn add_unique(&mut self, key: K) {
        if self.set.insert(key) {
            self.list.push(key);
        }
    }
}

/// `m_vFaces`, `m_vEdges` and `m_vVertices` while the shape is built.
#[derive(Default)]
pub struct ShapeMembers {
    pub faces: UniqueList<FaceKey>,
    pub edges: UniqueList<EdgeKey>,
    pub vertices: UniqueList<VertexKey>,
}

/// The entities the constructor's `SmNewMarkAndLock` mark has marked.
#[derive(Default)]
pub struct ShapeMarks {
    pub faces: BTreeSet<FaceKey>,
    pub edges: BTreeSet<EdgeKey>,
    pub vertices: BTreeSet<VertexKey>,
}
