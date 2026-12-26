// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::*;
pub(crate) use ::solidcore_geom::topology::*;
pub(crate) use ::solidcore_geometry1::topology::*;
pub(crate) use ::solidcore_geometry3::topology::*;

pub mod brep;
pub mod edge;
pub mod edgeuse;
#[cfg_attr(target_feature = "sse2", path = "topology/arena.rustc.rs")]
pub mod arena;
pub mod face;
pub mod geometry_write;
pub mod loopuse;
pub mod shell;
pub mod vertex;
pub mod vertexuse;

pub(crate) use ids::{
    ArenaId, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, RegionId, ShellId,
    VertexId, VertexuseId,
};

pub use arena::{Arena, ArenaIter};
use stamped::{Origin, Stamp, Stamped, WriteLog};
use std::sync::Arc;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{Attribute, AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::IdentitySlot;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{USE_DEFAULT, ZONE_TOL_3D};
use crate::geom::vector2d::Point2;
use crate::math::{Point3, BIG_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::poly::PolyVertexId;
use crate::surface::surface::p2::DropCurveFail;

/// A copy-on-write handle to a big arena of a [`Brep`]: `Clone` is a deep copy (as for
/// a plain `Arena`), [`Shared::share`] is a refcount bump, and the first write through
/// `DerefMut` of a shared handle copies the arena, so every writer behaves as on an
/// unshared one. Used by [`Brep::clone_sharing_surface_caches`] for the arenas a query's
/// snapshot only reads.
#[derive(Debug)]
pub struct Shared<T>(Arc<T>);

impl<T> Shared<T> {
    fn share(&self) -> Self {
        Self(Arc::clone(&self.0))
    }

    pub fn copy(&self, share: bool) -> Self
    where
        T: Clone,
    {
        if share {
            self.share()
        } else {
            self.clone()
        }
    }
}

impl<T: Default> Default for Shared<T> {
    fn default() -> Self {
        Self(Arc::default())
    }
}

impl<T: Clone> Clone for Shared<T> {
    fn clone(&self) -> Self {
        Self(Arc::new((*self.0).clone()))
    }
}

impl<T> core::ops::Deref for Shared<T> {
    type Target = T;
    fn deref(&self) -> &T {
        &self.0
    }
}

impl<T: Clone> core::ops::DerefMut for Shared<T> {
    fn deref_mut(&mut self) -> &mut T {
        Arc::make_mut(&mut self.0)
    }
}

/// Removes `id` from one of the B-rep's owning lists (`face_list`, `edge_list`,
/// `vertex_list`), leaving the list `retain(|&x| x != id)` leaves. Each list holds every id
/// at most once: [`Arena`] ids are never reused, the lists are appended only with the fresh
/// id of a new record and replaced only by an order holding every record exactly once
/// (`Brep::set_*_list`). So the one occurrence is removed. It is found by a binary search
/// (the lists ascend unless an importer reordered them; the search's index is used only when
/// it names `id`), else by a scan from the end (the stitch and glue edits delete records
/// made last), and taken out with one move of the list's tail, not a pass over the whole
/// list per removal.
pub fn remove_listed<I: Copy + Ord>(list: &mut Vec<I>, id: I) {
    let at = match list.binary_search(&id) {
        Ok(at) if list.get(at) == Some(&id) => Some(at),
        _ => list.iter().rposition(|&x| x == id),
    };
    if let Some(at) = at {
        if at < list.len() {
            list.remove(at);
        }
    }
}

/// An `SmObject*` a topology record keeps but never dereferences (the surface,
/// curve and B-rep pointers of an `SmDropCurveFail`): the object's kind and the
/// identity it is attributed and notified under.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ObjectHandle {
    /// What the object is.
    pub kind: ObjectKind,
    /// Its identity.
    pub key: ObjectKey,
}

impl SolutionObject for ObjectHandle {
    fn kind(&self) -> ObjectKind {
        self.kind
    }
}

/// A vertex (`SmVertex`): a point where edges meet (the methods are in unit
/// `topology.vertex`, [`vertex`]).
#[derive(Debug, Clone, PartialEq)]
pub struct Vertex {
    /// `m_vPoint`: position in model space.
    pub point: Point3,
    /// `m_sZoneTol3d` (`SM_USE_OLDTOL`): the vertex tolerance.
    pub tolerance: f64,
    /// `m_pList` / `m_lListSize`: the vertex's vertex uses in list order from the head
    /// (the primary vertex use, `GetPrimaryVertexuse`, is first).
    pub vertexuses: Vec<VertexuseId>,
    /// `m_pPolyVertex3D`: the temporary back pointer to the 3D poly vertex made from the
    /// vertex during tessellation.
    pub poly_vertex: Option<PolyVertexId>,
}

impl Default for Vertex {
    /// `SmVertex()`: at the origin, tolerance `0`, no vertex uses, no poly vertex.
    fn default() -> Self {
        Self {
            point: Point3::new(0.0, 0.0, 0.0),
            tolerance: 0.0,
            vertexuses: Vec::new(),
            poly_vertex: None,
        }
    }
}

/// One oriented use of an edge in a loop (upstream `SmEdgeuse`, simplified).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LoopEdge {
    /// The edge used.
    pub edge: EdgeId,
    /// True when the loop traverses the edge from `vertices[0]` to `vertices[1]`.
    pub forward: bool,
}

/// A closed boundary loop of a face (`SmLoop`).
#[derive(Debug, Clone, PartialEq)]
pub struct Loop {
    /// Face this loop bounds. Port-only: upstream's `GetFace` goes through the loop use
    /// and its face use. Refreshed by [`Brep::refresh_cached_topology`].
    pub face: FaceId,
    /// Edges in traversal order. Port-only builder data (upstream walks the loop use's
    /// edge uses); after a refresh ([`Brep::refresh_cached_topology`]) the primary loop
    /// use's edge-use cycle.
    pub edges: Vec<LoopEdge>,
    /// `m_pLU` (CO-PORTED): the primary loop use (`GetLoopuse`).
    pub loopuse: Option<LoopuseId>,
}

/// One use of a face (`SmFaceuse`): the face seen from one side.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Faceuse {
    /// `m_pListOwner`: the shell owning the face use (`GetShell`).
    pub shell: Option<ShellId>,
    /// `m_pF`: the face used (`GetFace`).
    pub face: Option<FaceId>,
    /// `m_pFUMate`: the face's other face use (`GetMate`).
    pub mate: Option<FaceuseId>,
    /// `m_eOrientation`: [`OrientType::Same`] when the face use normal is the
    /// surface normal.
    pub orientation: OrientType,
    /// `m_pList`: the loop uses, outer loop use first.
    pub loopuses: Vec<LoopuseId>,
    /// Literal sibling links when present, even if the owner has no list head.
    /// `None` uses the owner's canonical face-use vector during construction.
    pub sibling_links: Option<shell::FaceuseSiblingLinks>,
}

/// What a loop use starts from (`m_tLoopuseType` and `m_pEUorVU`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LoopuseStart {
    /// `SmUnknown_TYPE` (a loop use not yet built).
    #[default]
    Unknown,
    /// `SmEdgeuse_TYPE`: the loop's start edge use.
    Edgeuse(Option<EdgeuseId>),
    /// `SmVertexuse_TYPE`: the single vertex use of a vertex loop.
    Vertexuse(Option<VertexuseId>),
}

/// One use of a loop (`SmLoopuse`; `Default` is `SmLoopuse()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Loopuse {
    /// `m_pListOwner` as an `SmFaceuse` (`GetFaceuse`).
    pub faceuse: Option<FaceuseId>,
    /// `m_pL`: the loop used (`GetLoop`).
    pub loop_: Option<LoopId>,
    /// `m_pLUMate`: the loop use on the face's other side (`GetOtherLoopuse`).
    pub mate: Option<LoopuseId>,
    /// `m_tLoopuseType` and `m_pEUorVU`.
    pub start: LoopuseStart,
    /// `m_eOrientation` (unit `topology.loopuse`): [`OrientType::Same`] for an outer
    /// loop use, [`OrientType::Opposite`] for an inner one.
    pub orientation: OrientType,
}

/// What an edge use connects to (`m_tEdgeuseType` and `m_pSorLU`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum EdgeuseOwner {
    /// `SmUnknown_TYPE` (the constructor's value).
    #[default]
    Unknown,
    /// `SmLoopuse_TYPE`: an edge in a face, connected through a loop use.
    Loopuse(Option<LoopuseId>),
    /// `SmShell_TYPE`: a wire edge, connected to a region through a shell.
    Shell(Option<ShellId>),
}

/// What a vertex use connects to (`m_tVertexuseType` and `m_pSorLUorEU`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VertexuseOwner {
    /// `SmUnknown_TYPE`.
    #[default]
    Unknown,
    /// `SmEdgeuse_TYPE`: the vertex at an edge use's start.
    Edgeuse(Option<EdgeuseId>),
    /// `SmLoopuse_TYPE`: the vertex of a vertex loop.
    Loopuse(Option<LoopuseId>),
    /// `SmShell_TYPE`: a vertex alone in a region.
    Shell(Option<ShellId>),
}

/// How a B-rep names its topology entities as the owners of its geometry (upstream's
/// owner pointers): the port has no object pointers, so a geometry owner is an
/// [`ObjectRef`](crate::geom::object::ObjectRef) under one of these schemes. A routine
/// that attaches new geometry to topology (`SmEdgeuse::SetUVTrimCurve`'s `SetOwner`)
/// names its owner by the B-rep's scheme.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NamingScheme {
    /// Not recorded: such routines leave the new geometry without owner (the caller
    /// names it with its own identities), except a UV trim curve, which
    /// `SetUVTrimCurve` always owns by its holder: under the edge use's identity of
    /// [`NamingScheme::Arena`] (its notification identity).
    #[default]
    Unknown,
    /// The Euler operators' notification identities
    /// (`topology::loopuse::notify_ref`).
    Notify,
    /// A caller's own identities (a `TopologyEnv` / `NotifyEnv` `key_of`), recorded per
    /// edge, face and edge use where the B-rep was built (`Brep::geometry_owner_keys`):
    /// such routines name the new geometry by the recorded key, and leave it without
    /// owner when none is recorded.
    Caller,
    /// The arena identities the crate's imported B-reps use
    /// ([`brep_cache::arena_identity`]:
    /// the entity's type code and arena index).
    Arena,
}

/// The identity `entity` owns geometry under in a B-rep of naming `naming` that
/// records `recorded` for it: [`Brep::owner_identity`] without the B-rep.
#[must_use]
pub fn owner_identity_of(
    naming: NamingScheme,
    recorded: Option<crate::geom::object::ObjectRef>,
    entity: EntityRef,
) -> crate::geom::object::ObjectRef {
    match (naming, recorded) {
        (NamingScheme::Caller, Some(key)) => key,
        _ => scheme_owner_identity(naming, entity),
    }
}

/// The identity a B-rep of naming `naming` names `entity` by when it records none:
/// the Euler operators' notification identity ([`loopuse::notify_ref`]) under
/// [`NamingScheme::Notify`], else the arena identity of the crate's imported B-reps
/// ([`brep_cache::arena_identity`]) for edges, faces, vertices and the B-rep, and the
/// notification identity for the other entities (edge uses among them).
#[must_use]
pub fn scheme_owner_identity(
    naming: NamingScheme,
    entity: EntityRef,
) -> crate::geom::object::ObjectRef {
    use brep_cache::{arena_identity, CacheObject};
    if naming == NamingScheme::Notify {
        return loopuse::notify_ref(entity);
    }
    match entity {
        EntityRef::Edge(x) => arena_identity(CacheObject::Edge(x)),
        EntityRef::Face(x) => arena_identity(CacheObject::Face(x)),
        EntityRef::Vertex(x) => arena_identity(CacheObject::Vertex(x)),
        EntityRef::Brep(_) => arena_identity(CacheObject::Brep),
        other => loopuse::notify_ref(other),
    }
}

/// Verified face-cache sync stamps for [`Brep`]; `Debug` hides internal stamp state just like
/// [`GeometryWriteLog`]. Boxed so `Brep` grows by one pointer, not by the stamp array.
#[derive(Default, Clone, PartialEq, Eq)]
pub struct FaceCacheSyncTracker(pub Option<Box<FaceCacheSync>>);

#[derive(Clone, PartialEq, Eq)]
pub struct FaceCacheSync {
    pub stamps: [Stamp; 5],
    pub faces: [Option<FaceId>; 2],
}

impl core::fmt::Debug for FaceCacheSyncTracker {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("FaceCacheSyncTracker")
    }
}

/// [`Brep::mark_geometry_writes`]' log, if marked. Its `Debug` shows nothing of it: no
/// result reads it, and a B-rep printed whole prints the same with or without one. Boxed, so
/// a `Brep` grows by one pointer, not by the log.
#[derive(Default)]
pub struct GeometryWriteLog(pub Option<Box<GeometryWrites>>);

impl core::fmt::Debug for GeometryWriteLog {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("GeometryWriteLog")
    }
}

/// The writes [`Brep::mark_geometry_writes`] logs: those of the edge, edge use and face
/// arenas, each with its id, from the mark taken for the identities of `serial`.
pub struct GeometryWrites {
    pub serial: u64,
    pub edges: WriteLog<EdgeId>,
    pub edgeuses: WriteLog<EdgeuseId>,
    pub faces: WriteLog<FaceId>,
}

/// The edges, edge uses and faces written since a mark ([`Brep::geometry_written`]), each
/// ascending.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GeometryWritten {
    pub edges: Vec<EdgeId>,
    pub edgeuses: Vec<EdgeuseId>,
    pub faces: Vec<FaceId>,
}

/// (not upstream) The edge and vertex tolerances a read's kept-trim cover
/// (`topology::brep::p2::cover_kept_uv_trim_curves`) raised, each as
/// `(before, after)`: the tolerance the read had made and the one the cover set.
///
/// An edge's fit tolerance (`topology::edgeuse::p3::fit_tolerance`) is taken from its
/// tolerance before the raise while the edge still holds the raised value, so a raise
/// that covers a kept trim's distance does not loosen the geometry fitted along the edge,
/// as a raise that covers an edge/face gap does not.
///
/// A clone and a copy (`topology::brep::p3::copy_brep`) carry the entries their entities
/// still hold. A merge into another B-rep does not. A written file
/// (`topology::brep_data_write::BrepData::from_brep`) stores a raised tolerance that is
/// still held as the tolerance before the raise when the raise followed a B-rep file's end
/// check ([`TrimCoverRaises::end_checked`]): the read of the written file then checks the
/// same trims at the same tolerances, keeps the same ones and raises them again, so it
/// fits as the written B-rep does (#16922). A part file's read runs no end check, so a
/// raise it made is written as the edge's own tolerance: written before the raise, the end
/// check of the written file's read could delete trims the part kept. A native rebuild
/// (`topology::api_files::rebuild_native`), which runs no cover, also keeps the raised
/// tolerance as the edge's own.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TrimCoverRaises {
    /// The raised edges: `(before, after)` tolerance.
    pub edges: std::collections::BTreeMap<EdgeId, (f64, f64)>,
    /// The vertices the raised edges' tolerances cascaded to: `(before, after)`.
    pub vertices: std::collections::BTreeMap<VertexId, (f64, f64)>,
    /// The raises followed a B-rep file's end check (`sm_CheckAndFixUVTrimCurves`), which
    /// kept every covered trim at the tolerance before its raise; false for a part
    /// file's read, which runs none.
    pub end_checked: bool,
}

impl TrimCoverRaises {
    /// No edge and no vertex raised.
    pub fn is_empty(&self) -> bool {
        self.edges.is_empty() && self.vertices.is_empty()
    }
}

pub fn not_found<I: ArenaId>(operation: &'static str, id: I) -> SolidError {
    SolidError::NotFound {
        operation,
        entity: id.entity(),
    }
}
