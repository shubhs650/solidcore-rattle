// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmBrep` part 10: building a B-rep's topology from serialized B-rep data,
//! projecting and trimming with a curve, removing all topology, and testing a spine
//! edge for region closure.
//!
//! Upstream: `source/SMLib/src/SmBrep.cpp`, `source/SMLib/inc/SmBrep.h`.
//!
//! | Rust                              | Upstream                                         |
//! |-----------------------------------|--------------------------------------------------|
//! | [`make_topology_from_data`]       | `SmBrep::MakeTopologyFromData`                   |
//! | [`MakeTopologyOptions`]           | its `bMakeUVTrimCurves` .. `bHealerIsEnabled` arguments |
//! | [`TopologyEnv`]                   | `rAllAttributes`, the objects' addresses         |
//! | [`project_and_trim`]              | `SmBrep::ProjectAndTrim`                         |
//! | [`TrimType`]                      | `SmTrimType`                                     |
//! | [`remove_all_topology`]           | `SmBrep::RemoveAllTopology`                      |
//! | [`remove_all_topology_notified`]  | `SmBrep::RemoveAllTopology` (caller's records)  |
//! | [`test_closure_split_region`]     | `SmBrep::TestClosureSplitRegion(SmBoolean, SmEdge*, ...)` |
//! | [`HEALER_VERSION`]                | `SM_HEALER_VERSION`                              |
//! | [`subdivide_face_at_discontinuities`] | `SmBrep::SubdivideFaceAtDiscontinuities`     |
//!
//! Deviations:
//! - **A failed side projection refuses the trim.** `ProjectAndTrim`'s face votes read
//!   every failure of `sm_FindSideOfCurve` as a point on the curve; a point whose
//!   projection onto the curve has no solution is refused here instead (#13679).
//! - **Out-params -> return values.** `rpNewShells` / `rpNewRegions` are returned in a
//!   [`ClosureSplit`].
//! - **Arena model.** Upstream stores the new objects' addresses in the B-rep data
//!   records (`m_pRegion`, `m_pShell1`, `m_pEdgeuse1`, ...); the port keeps them in
//!   local tables indexed like the records. `GetRegions` is
//!   [`super::p1::regions`]; `GetShells` reads the [`crate::topology::Region`] lists. Circular lists are vectors
//!   from their heads: `PostInsert` appends. For a non-manifold B-rep, upstream
//!   rewrites each edge use's `m_pNext` / `m_pLast` from the record's next indices;
//!   the port simulates those links and rebuilds each edge's list by following
//!   `m_pNext` from the head.
//! - **Malformed data.** Upstream indexes the record arrays with stored indices
//!   unchecked and dereferences the null object of a record never built (undefined
//!   behaviour, usually a crash). The port returns [`SolidError::InvalidInput`] there:
//!   an index past its array, an edge use whose loop belongs to no face, an edge use
//!   record linked as a loop or radial neighbour that built no edge use, the first
//!   edge use of a loop that is a wire edge use, a negative index whose negation
//!   overflows. It also returns [`SolidError::InvalidInput`] for graphs upstream
//!   would build but the arena model cannot hold (and upstream itself would loop on):
//!   a face use put on two shells, an edge use's loop use that is a vertex loop use,
//!   and a rewritten radial list that does not close at its head, passes through
//!   another edge's edge use, leaves out one of the edge's edge uses or has
//!   `m_pLast` disagreeing with `m_pNext`.
//! - **Identities.** Upstream objects are known by address. [`TopologyEnv::key_of`]
//!   names the new topology objects and [`TopologyEnv::next_key`] hands out the
//!   identities of the geometry copies (their attributes are listed under them in
//!   [`TopologyEnv::attributes`]). Each B-rep data curve or surface gets its copy as
//!   owner, as upstream; the copy is found again through a local table (a data
//!   object owned by anything else is [`SolidError::InvalidInput`]). An address is
//!   distinct and its object's type is known, so identities that do not name each
//!   built object distinctly under its own type code are refused with
//!   [`SolidError::InvalidInput`] before healing: the geometry owners would name no
//!   edge, face or edge use, and every later owner lookup (a solve's `GetEdge`,
//!   `GetFace`) would find nothing.
//! - **Notifications.** The `SM_NO_COPY` of an analytic edge curve and the
//!   `SM_NO_CHANGE_OWNER` of `SetOwner` go to the kernel's context; the
//!   construction and destruction notifications of new and deleted temporary objects
//!   are not delivered (as in the other topology ports).
//! - **Topology records.** Each new topology object gets its `SmTopology` record in
//!   [`TopologyEnv::records`] under its identity; `SetAllFlags`, `SetUserIndex1/2`
//!   and `SetUserPtr1` write it (B-rep data has no user pointer, so it is null).
//! - **Skeleton fields.** [`crate::topology::Face::shell`] is the shell the face's
//!   first placed face use joins (shell id 0 until then), the shell's `faces` list
//!   gains each face once, [`crate::topology::Edge::vertices`] are the edge record's
//!   vertices (vertex id 0 for an index past the array, which upstream never reads
//!   for an edge without uses) and `Loop::edges` stays empty.
//! - `SmPendingTopologyDelete`: an error leaves the objects built so far in the
//!   B-rep (upstream deletes the one being built).
//! - **Bounds.** Every loop is bounded by its record counts; the edge use walks of
//!   [`test_closure_split_region`] stop with [`SolidError::InvalidInput`] after
//!   visiting more edge uses than the B-rep holds (upstream would loop forever).
//!   There is no recursion.
//! - **Face-use closure.** The edge version calls the face use version of
//!   `TestClosureSplitRegion` ([`super::p6::test_closure_split_region`]) with a fresh
//!   [`Marks`] record per call (each call claims a new mark upstream); a NULL face use
//!   (upstream dereferences it) is [`SolidError::InvalidInput`].
//! - **UV trim curves.** `m_pUVTrimCurve = SM_CAST_PTR(SmBSplineCurve, pNewUV)`: a copy
//!   that is not a B-spline curve is made and owned but not stored.
//! - **`SubdivideFaceAtDiscontinuities`.** The V pass of the iso-line loop counts the V
//!   knots, where upstream takes the U knot count (`SmBrep.cpp:18483`, WR-589: upstream
//!   leaves V knots past the U count uncut, cuts none in V when there are no U knots,
//!   and reads past its V knots when there are more U knots). Not upstream: a fixed
//!   defect, on the default path, since no upstream caller reaches the function. A failed
//!   `CreateLineOnSurf` (its status is ignored upstream) is
//!   [`SolidError::InvalidInput`] (not compared). The null-segment clean-up loop
//!   revisits an edge whose trim changed its knot count, as upstream, and stops with
//!   [`SolidError::InvalidInput`] once its edge list grows past
//!   [`MAX_NULL_SEGMENT_REVISITS`] entries beyond the face's edges (upstream would not
//!   end). The curve trims there notify nothing beyond the curve itself (the edge
//!   owning it is not told). The UV trim curves the merge makes are bound to their edge
//!   uses afterwards, as in [`project_and_trim`].
pub(crate) use ::solidcore_brep2::topology::brep::p10::*;
use crate::methods::*;

use crate::curve::curve::p2::{BSPLINE_CURVE_TYPE, LINE_TYPE};
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER,
};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef, Shape};
use crate::geom::solution_array::Solution;
use crate::geom::tol::{are_same, ZONE_TOL_3D};
use crate::heal::face_props::HealerOpType;
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::point_class::ClassGeometry;
use crate::intersect::topology_solver::p1::CurveRef;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::Surface;
use crate::topology::brep::p1;
use crate::topology::brep::p4;
use crate::topology::brep::p6;
use crate::topology::brep::p9;
use crate::topology::brep_cache::{make_brep_cache, CacheObject, CacheSource};
use crate::topology::brep_data::{BrepData, TopologyData, NO_OBJECT, UNSURE};
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::shell::{ShellMembers, ShellType};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::Marks;
use crate::topology::{
    edge, vertex, Brep, BrepId, Edge, EdgeId, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse,
    FaceuseId, Loop, LoopId, Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId,
    Vertex, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

pub const OP_MAKE: &str = "topology::brep::p10::make_topology_from_data";
pub const OP_PROJECT: &str = "topology::brep::p10::project_and_trim";
pub const OP_REMOVE: &str = "topology::brep::p10::remove_all_topology";
pub const OP_CLOSURE: &str = "topology::brep::p10::test_closure_split_region";

/// `m_lUVCurve` values from this one up mean "no UV trim curve" (upstream tests
/// `< 999999`).
pub const NO_UV_CURVE: u64 = 999_999;

/// Shell map offset marking the inner (second) shell of an IGES solid's shell.
const INSIDE_SHELL: u64 = 20_000;

/// The optional arguments of [`make_topology_from_data`] (upstream defaults).
#[allow(clippy::struct_excessive_bools)] // upstream's six SmBoolean arguments
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MakeTopologyOptions {
    /// `bMakeUVTrimCurves` (default `TRUE`): passed on to the healer.
    pub make_uv_trim_curves: bool,
    /// `bAddAnalytics` (default `TRUE`): copy surfaces with analytic information and
    /// replace NURBS edge and UV curves that are lines by lines.
    pub add_analytics: bool,
    /// `bForceSameTol` (default `FALSE`): use the data's positive zone tolerance as is.
    pub force_same_tol: bool,
    /// `bCheckUVTrimCurves` (default `FALSE`): not used upstream.
    pub check_uv_trim_curves: bool,
    /// `bAlwaysHeal` (default `FALSE`): heal whatever the data's healer version.
    pub always_heal: bool,
    /// `bHealerIsEnabled` (default `TRUE`): `FALSE` never heals.
    pub healer_enabled: bool,
}

impl Default for MakeTopologyOptions {
    fn default() -> Self {
        Self {
            make_uv_trim_curves: true,
            add_analytics: true,
            force_same_tol: false,
            check_uv_trim_curves: false,
            always_heal: false,
            healer_enabled: true,
        }
    }
}

/// What [`make_topology_from_data`] needs besides the B-rep and its data: object
/// identities and the attribute store.
pub struct TopologyEnv<'a> {
    /// `rAllAttributes`: the attributes the records' attribute indices refer to.
    pub all_attributes: &'a [AttributeHandle],
    /// The attribute lists of the B-rep data's curves and surfaces (by their
    /// [`crate::topology::brep_data::Keyed::key`]) and of the copies made from them.
    pub attributes: &'a mut AttributeStore,
    /// The identity (an upstream address) of each topology entity of the B-rep: distinct
    /// per entity and carrying the entity's own type code (`SmEdge_TYPE` for an edge, ...),
    /// as [`crate::topology::loopuse::notify_ref`] makes them. [`make_topology_from_data`]
    /// refuses identities that are not.
    pub key_of: &'a dyn Fn(EntityRef) -> ObjectRef,
    /// The `SmTopology` records (flags, user values) of the topology objects, by
    /// identity; one is added for each object built.
    pub records: &'a mut crate::topology::topology::NotifyRecords,
    /// The next free identity for a geometry copy; incremented per copy.
    pub next_key: u64,
}

impl TopologyEnv<'_> {
    pub fn new_key(&mut self) -> Result<ObjectKey> {
        let key = ObjectKey(self.next_key);
        self.next_key = self
            .next_key
            .checked_add(1)
            .ok_or(SolidError::invalid_input(OP_MAKE, "object keys exhausted"))?;
        Ok(key)
    }
}

/// Upstream `SmTArray::operator[]` on a stored index: [`SolidError::InvalidInput`]
/// past the end (undefined behaviour upstream).
pub fn index(i: u64, len: usize, what: &'static str) -> Result<usize> {
    usize::try_from(i)
        .ok()
        .filter(|&i| i < len)
        .ok_or_else(|| SolidError::invalid_input(OP_MAKE, what))
}

fn at<T: Copy>(v: &[Option<T>], i: usize, what: &'static str) -> Result<T> {
    v.get(i)
        .copied()
        .flatten()
        .ok_or_else(|| SolidError::invalid_input(OP_MAKE, what))
}

/// `sm_AddAttributes` (unit `topology.brep_p1`): adds the attributes listed by index
/// in `rAllAttributes` to the object `entity`.
pub fn add_attributes(env: &mut TopologyEnv<'_>, entity: EntityRef, indices: &[u64]) -> Result<()> {
    let key = (env.key_of)(entity).key;
    add_attributes_to(env, key, indices)
}

pub fn add_attributes_to(env: &mut TopologyEnv<'_>, key: ObjectKey, indices: &[u64]) -> Result<()> {
    if indices.is_empty() {
        return Ok(());
    }
    // an index that does not fit a usize is past `rAllAttributes`
    let indices: Vec<usize> = indices
        .iter()
        .map(|&i| usize::try_from(i).unwrap_or(usize::MAX))
        .collect();
    p1::add_attributes(env.attributes, key, &indices, env.all_attributes)
}

/// The `SmTopology` record of a new object (`SmTopology()`).
fn new_record(env: &mut TopologyEnv<'_>, entity: EntityRef) {
    let key = (env.key_of)(entity).key;
    env.records.insert(key, Topology::new());
}

/// `SetAllFlags`, `SetUserIndex1`, `SetUserIndex2`, `SetUserPtr1` from a record.
pub fn set_topology(env: &mut TopologyEnv<'_>, entity: EntityRef, t: &TopologyData) {
    set_flags(env, entity, t.flags, t.user_index1, t.user_index2);
    let key = (env.key_of)(entity).key;
    env.records.or_default(key).set_user_ptr1(0);
}

/// `SetAllFlags`, `SetUserIndex1`, `SetUserIndex2`.
fn set_flags(env: &mut TopologyEnv<'_>, entity: EntityRef, flags: u64, user1: u64, user2: u64) {
    let key = (env.key_of)(entity).key;
    let r = env.records.or_default(key);
    r.set_all_flags(flags);
    r.set_user_index1(user1);
    r.set_user_index2(user2);
}

// ---- new topology objects (with their SmTopology records) ------------------------------

fn new_region(b: &mut Brep, env: &mut TopologyEnv<'_>, rec: Region) -> Result<RegionId> {
    let id = b.add_region_record(rec)?;
    new_record(env, EntityRef::Region(id));
    Ok(id)
}

fn new_shell(b: &mut Brep, env: &mut TopologyEnv<'_>, rec: Shell) -> Result<ShellId> {
    let id = b.add_shell_record(rec)?;
    new_record(env, EntityRef::Shell(id));
    Ok(id)
}

pub fn new_face(b: &mut Brep, env: &mut TopologyEnv<'_>, rec: Face) -> Result<FaceId> {
    let id = b.add_face_record(rec)?;
    new_record(env, EntityRef::Face(id));
    Ok(id)
}

pub fn new_faceuse(b: &mut Brep, env: &mut TopologyEnv<'_>, rec: Faceuse) -> Result<FaceuseId> {
    let id = b.add_faceuse_record(rec)?;
    new_record(env, EntityRef::Faceuse(id));
    Ok(id)
}

fn new_loop(b: &mut Brep, env: &mut TopologyEnv<'_>, rec: Loop) -> Result<LoopId> {
    let id = b.add_loop_record(rec)?;
    new_record(env, EntityRef::Loop(id));
    Ok(id)
}

fn new_loopuse(b: &mut Brep, env: &mut TopologyEnv<'_>, rec: Loopuse) -> Result<LoopuseId> {
    let id = b.add_loopuse_record(rec)?;
    new_record(env, EntityRef::Loopuse(id));
    Ok(id)
}

fn new_edge(b: &mut Brep, env: &mut TopologyEnv<'_>, rec: Edge) -> Result<EdgeId> {
    let id = b.add_edge_record(rec)?;
    new_record(env, EntityRef::Edge(id));
    Ok(id)
}

fn new_edgeuse(
    b: &mut Brep,
    env: &mut TopologyEnv<'_>,
    rec: crate::topology::Edgeuse,
) -> Result<EdgeuseId> {
    let id = b.add_edgeuse_record(rec)?;
    new_record(env, EntityRef::Edgeuse(id));
    // the edge use owns its UV trim curve under the caller's key (`SetOwner(m_pEdgeuse)`
    // here and in `SetUVTrimCurve`), recorded for the trims made later
    let owner = (env.key_of)(EntityRef::Edgeuse(id));
    b.set_geometry_owner_key(EntityRef::Edgeuse(id), Some(owner));
    Ok(id)
}

fn new_vertex(b: &mut Brep, env: &mut TopologyEnv<'_>, rec: Vertex) -> Result<VertexId> {
    let id = b.add_vertex_record(rec)?;
    new_record(env, EntityRef::Vertex(id));
    Ok(id)
}

fn new_vertexuse(b: &mut Brep, env: &mut TopologyEnv<'_>, rec: Vertexuse) -> Result<VertexuseId> {
    let id = b.add_vertexuse_record(rec)?;
    new_record(env, EntityRef::Vertexuse(id));
    Ok(id)
}

/// `pRegion->PostInsert(pShell)`.
fn post_insert_shell(b: &mut Brep, region: RegionId, shell: ShellId) -> Result<()> {
    b.region_mut(region)?.shells.push(shell);
    b.shell_mut(shell)?.region = Some(region);
    Ok(())
}

/// `SetOwner` of a geometry copy to its new topology owner, with the
/// `SM_NO_CHANGE_OWNER` notification upstream sends for a face (surface) or an edge
/// (3D curve). The new owner is not on the B-rep's lists yet, so its B-rep is null.
pub fn notify_owner_change(
    k: &mut Kernel,
    env: &mut TopologyEnv<'_>,
    this: ObjectRef,
    new_owner: ObjectRef,
    old_owner: Option<ObjectRef>,
) -> Result<()> {
    a_object::notify(
        env.attributes,
        Some(&mut k.context),
        NotifyOperation::ChangeOwner,
        this,
        Some(new_owner),
        None,
        old_owner,
    )
}

/// Moves the attributes of a B-rep data object (`GetAttributes`, then
/// `RemoveAttribute(attr, TRUE)` for each) and returns them for the copy.
pub fn take_attributes(env: &mut TopologyEnv<'_>, key: ObjectKey) -> Result<Vec<AttributeHandle>> {
    let attrs = env.attributes.attributes(key);
    for &h in &attrs {
        env.attributes.remove_attribute(key, h, true)?;
    }
    Ok(attrs)
}

pub fn give_attributes(
    env: &mut TopologyEnv<'_>,
    key: ObjectKey,
    attrs: &[AttributeHandle],
) -> Result<()> {
    for &h in attrs {
        env.attributes.add_attribute(key, h)?;
    }
    Ok(())
}

/// The ids built for the B-rep data records (upstream's `m_p*` record members).
pub struct Built {
    pub shell1: Vec<Option<ShellId>>,
    pub vertex: Vec<Option<VertexId>>,
    pub face: Vec<Option<FaceId>>,
    pub loop_: Vec<Option<LoopId>>,
    pub edge: Vec<Option<EdgeId>>,
    pub edgeuse1: Vec<Option<EdgeuseId>>,
    pub edgeuse2: Vec<Option<EdgeuseId>>,
    /// The face whose surface is the copy owning each data surface.
    pub surface_owner: Vec<Option<FaceId>>,
    /// The edge whose curve is the copy owning each data 3D curve.
    pub curve_owner: Vec<Option<EdgeId>>,
}

/// Refuses identities that cannot stand for upstream's addresses: every topology object
/// of `b` must be named distinctly and under its own type code. The geometry owners the
/// build recorded are these identities, and `GetEdge` / `GetFace` resolve an owner by its
/// type code and then by identity; a curve owned by a non-edge identity names no edge, so
/// every point-edge solve on it (the healer's ray fires among them) has no edge to solve
/// on, and a key two objects share resolves to the wrong one.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an identity whose type code is not its object's or
/// one two objects share.
pub fn check_identities(b: &Brep, key_of: &dyn Fn(EntityRef) -> ObjectRef) -> Result<()> {
    use crate::geom::assert_array::labels as l;
    let entities = b
        .regions()
        .ids()
        .map(|id| (EntityRef::Region(id), l::REGION_TYPE))
        .chain(
            b.shells()
                .ids()
                .map(|id| (EntityRef::Shell(id), l::SHELL_TYPE)),
        )
        .chain(
            b.faceuses()
                .ids()
                .map(|id| (EntityRef::Faceuse(id), l::FACEUSE_TYPE)),
        )
        .chain(
            b.faces()
                .ids()
                .map(|id| (EntityRef::Face(id), l::FACE_TYPE)),
        )
        .chain(
            b.loopuses()
                .ids()
                .map(|id| (EntityRef::Loopuse(id), l::LOOPUSE_TYPE)),
        )
        .chain(
            b.loops()
                .ids()
                .map(|id| (EntityRef::Loop(id), l::LOOP_TYPE)),
        )
        .chain(
            b.edgeuses()
                .ids()
                .map(|id| (EntityRef::Edgeuse(id), l::EDGEUSE_TYPE)),
        )
        .chain(
            b.edges()
                .ids()
                .map(|id| (EntityRef::Edge(id), l::EDGE_TYPE)),
        )
        .chain(
            b.vertexuses()
                .ids()
                .map(|id| (EntityRef::Vertexuse(id), l::VERTEXUSE_TYPE)),
        )
        .chain(
            b.vertices()
                .ids()
                .map(|id| (EntityRef::Vertex(id), l::VERTEX_TYPE)),
        );
    let mut seen = std::collections::BTreeSet::new();
    for (entity, type_code) in entities {
        let identity = key_of(entity);
        if identity.type_code != type_code {
            return Err(SolidError::invalid_input(
                OP_MAKE,
                "an object identity does not carry its object's type code",
            ));
        }
        if !seen.insert(identity) {
            return Err(SolidError::invalid_input(
                OP_MAKE,
                "two objects share one identity",
            ));
        }
    }
    Ok(())
}

/// Takes the data's zone tolerance or computes one relative to the vertex box.
pub fn zone_tolerance(b: &mut Brep, data: &BrepData, force_same_tol: bool) {
    let mut size = 1.0;

    // Avoiding computation of the size estimate if it is not required
    if data.zone_tol_3d > 0.0 && force_same_tol {
        b.set_tolerance(data.zone_tol_3d);
        return;
    }
    // Typically 5 decimal places of accuracy is as much as we can expect from an
    // external object.
    if !data.vertices.is_empty() {
        let mut bbox = Extent3d::new();
        for v in &data.vertices {
            bbox.add_point(v.point);
        }
        let d1 = bbox.min().max_dimension();
        let d2 = bbox.max().max_dimension();
        size = max2(d1, d2);
    }

    // SM_USE_OLDTOL
    let tol = if data.zone_tol_3d > 0.0 {
        if data.zone_tol_3d > size * 1.0e-4 {
            size * 1.0e-4
        } else if data.zone_tol_3d < size * 1.0e-8 {
            size * 1.0e-8
        } else {
            data.zone_tol_3d
        }
    } else {
        size * 1.0e-5
    };
    b.set_tolerance(tol);
}

/// The region and shell sections: the implied infinite and void regions of an IGES
/// solid, or the regions as listed.
pub fn build_regions(
    b: &mut Brep,
    env: &mut TopologyEnv<'_>,
    data: &BrepData,
    built: &mut Built,
    shell_map: &mut Vec<u64>,
) -> Result<()> {
    let infinite = b.infinite_region().ok_or(SolidError::invalid_input(
        OP_MAKE,
        "B-rep without infinite region",
    ))?;
    if data.manifold == 1 && data.regions.len() == 1 {
        // smiges_ReadIges: a single solid region; the infinite region and the void
        // regions are implied.
        let rr = data.regions.first().ok_or_else(|| {
            SolidError::topology(
                OP_MAKE,
                TopologyFailure::Defect {
                    why: "the single region record is not there, though the list was just \
                          counted to hold one",
                },
            )
        })?;
        let solid = new_region(b, env, Region::default())?;
        add_attributes(env, EntityRef::Region(solid), &rr.topology.attributes)?;
        set_topology(env, EntityRef::Region(solid), &rr.topology);
        // Add region to Brep
        b.region_mut(solid)?.in_brep = true;

        // for every BrepData Shell - build 2 Brep SmShells
        for (ii, rs) in data.shells.iter().enumerate() {
            let s1 = new_shell(b, env, Shell::default())?;
            add_attributes(env, EntityRef::Shell(s1), &rs.topology.attributes)?;
            set_topology(env, EntityRef::Shell(s1), &rs.topology);
            let s2 = new_shell(b, env, Shell::default())?;
            let i = ii as u64;
            if ii == 0 {
                shell_map.push(i);
                shell_map.push(i + INSIDE_SHELL);
            } else {
                // InsertAt(1 + ii): the map holds 2 * ii entries
                let pos = ii + 1;
                if pos > shell_map.len() {
                    return Err(SolidError::invalid_input(OP_MAKE, "shell map position"));
                }
                shell_map.insert(pos, i + INSIDE_SHELL);
                shell_map.push(i);
            }
            if let Some(slot) = built.shell1.get_mut(ii) {
                *slot = Some(s1);
            }
            b.shell_mut(s1)?.shell_type = ShellType::Faceuse;
            b.shell_mut(s2)?.shell_type = ShellType::Faceuse;

            if ii == 0 {
                post_insert_shell(b, infinite, s1)?;
                post_insert_shell(b, solid, s2)?;
                b.region_mut(infinite)?.is_void = 1;
                b.region_mut(solid)?.is_void = 0;
            } else {
                // second shell is always inner shell and belongs to the void
                let void = new_region(
                    b,
                    env,
                    Region {
                        in_brep: true,
                        shells: Vec::new(),
                        is_void: 1,
                    },
                )?;
                post_insert_shell(b, solid, s2)?;
                post_insert_shell(b, void, s1)?;
            }
        }
        return Ok(());
    }

    // Regions just as they are specified: the first region is the infinite region.
    for (ii, rr) in data.regions.iter().enumerate() {
        let region = if ii == 0 {
            infinite
        } else {
            new_region(
                b,
                env,
                Region {
                    in_brep: true,
                    ..Region::default()
                },
            )?
        };

        add_attributes(env, EntityRef::Region(region), &rr.topology.attributes)?;
        set_topology(env, EntityRef::Region(region), &rr.topology);
        b.region_mut(region)?.is_void = rr.is_void;

        let mut jj = 0u64;
        while jj < rr.num_shells {
            let si = rr
                .start_shell
                .checked_add(jj)
                .ok_or(SolidError::invalid_input(OP_MAKE, "shell index overflow"))?;
            let si_usize = index(si, data.shells.len(), "shell index")?;
            let rs = data
                .shells
                .get(si_usize)
                .ok_or(SolidError::invalid_input(OP_MAKE, "shell index"))?;
            let s = new_shell(b, env, Shell::default())?;
            add_attributes(env, EntityRef::Shell(s), &rs.topology.attributes)?;
            set_topology(env, EntityRef::Shell(s), &rs.topology);

            shell_map.push(si);
            post_insert_shell(b, region, s)?;
            if let Some(slot) = built.shell1.get_mut(si_usize) {
                *slot = Some(s);
            }
            if rs.shell_type > 2 {
                return Err(SolidError::topology(
                    OP_MAKE,
                    TopologyFailure::UnknownShellType {
                        shell_type: rs.shell_type,
                    },
                ));
            }
            b.shell_mut(s)?.shell_type = match rs.shell_type {
                0 => ShellType::Faceuse,
                1 => ShellType::Wire,
                _ => ShellType::Vertex,
            };
            jj += 1;
        }
    }
    Ok(())
}

pub fn build_vertices(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut TopologyEnv<'_>,
    data: &BrepData,
    built: &mut Built,
) -> Result<()> {
    for rv in &data.vertices {
        let v = new_vertex(b, env, Vertex::default())?;
        add_attributes(env, EntityRef::Vertex(v), &rv.topology.attributes)?;
        set_topology(env, EntityRef::Vertex(v), &rv.topology);
        // add SmVertex to Brep - set its values
        let this = (env.key_of)(EntityRef::Vertex(v));
        let key_of = env.key_of;
        vertex::set_point(
            b,
            v,
            rv.point,
            env.records,
            env.attributes,
            Some(&mut k.context),
            this,
            &|vu| key_of(EntityRef::Vertexuse(vu)),
        )?;
        let tol = b.tolerance();
        b.vertex_mut(v)?.tolerance = max2(rv.zone_tol_3d, tol);
        built.vertex.push(Some(v));
    }
    Ok(())
}

/// One loop of a face with its two loop uses (and vertex uses for a vertex loop).
pub fn build_loop(
    b: &mut Brep,
    env: &mut TopologyEnv<'_>,
    data: &BrepData,
    built: &mut Built,
    rl: &crate::topology::brep_data::LoopData,
    li: usize,
    f: FaceId,
    fu1: FaceuseId,
    fu2: FaceuseId,
    outer: bool,
) -> Result<()> {
    // Now allocate new loop and loopuses
    let l = new_loop(
        b,
        env,
        Loop {
            face: f,
            edges: Vec::new(),
            loopuse: None,
        },
    )?;
    let lu1 = new_loopuse(b, env, Loopuse::default())?;
    let lu2 = new_loopuse(b, env, Loopuse::default())?;
    if let Some(slot) = built.loop_.get_mut(li) {
        *slot = Some(l);
    }

    add_attributes(env, EntityRef::Loop(l), &rl.topology.attributes)?;
    set_topology(env, EntityRef::Loop(l), &rl.topology);
    add_attributes(env, EntityRef::Loopuse(lu1), &rl.lu_upper_attributes)?;
    add_attributes(env, EntityRef::Loopuse(lu2), &rl.lu_lower_attributes)?;

    // Connect up faceuses and loopuses and loops
    b.loop_mut(l)?.loopuse = Some(lu1);
    b.face_mut(f)?.loops.push(l);
    b.faceuse_mut(fu1)?.loopuses.push(lu1);
    b.faceuse_mut(fu2)?.loopuses.push(lu2);
    let orientation = if outer {
        OrientType::Same
    } else {
        OrientType::Opposite
    };

    let mut vertex_type = false;
    if rl.num_eu == 1 {
        let ei = index(rl.start_eu, data.edgeuses.len(), "loop edge use index")?;
        let reu = data
            .edgeuses
            .get(ei)
            .ok_or(SolidError::invalid_input(OP_MAKE, "loop edge use index"))?;
        if reu.eu_type == 1 {
            vertex_type = true; // Vertex type
        }
    }
    let start = |vertex_type: bool| {
        if vertex_type {
            LoopuseStart::Vertexuse(None)
        } else {
            LoopuseStart::Edgeuse(None)
        }
    };
    *b.loopuse_mut(lu1)? = Loopuse {
        faceuse: Some(fu1),
        loop_: Some(l),
        mate: Some(lu2),
        start: start(vertex_type),
        orientation,
    };
    *b.loopuse_mut(lu2)? = Loopuse {
        faceuse: Some(fu2),
        loop_: Some(l),
        mate: Some(lu1),
        start: start(vertex_type),
        orientation,
    };

    if rl.loop_type == 1 {
        let vi = index(rl.vertex, built.vertex.len(), "loop vertex index")?;
        let v = at(&built.vertex, vi, "loop vertex index")?;
        for lu in [lu1, lu2] {
            let vu = new_vertexuse(
                b,
                env,
                Vertexuse {
                    vertex: Some(v),
                    owner: VertexuseOwner::Loopuse(Some(lu)),
                    ..Vertexuse::default()
                },
            )?;
            b.loopuse_mut(lu)?.start = LoopuseStart::Vertexuse(Some(vu));
            b.vertex_mut(v)?.vertexuses.push(vu);
        }
    }
    Ok(())
}

/// The edge section: each edge with a copy of its 3D curve (a line when the data's
/// NURBS curve is one and analytics are asked for).
pub fn build_edges(
    k: &mut Kernel,
    b: &mut Brep,
    data: &mut BrepData,
    env: &mut TopologyEnv<'_>,
    built: &mut Built,
    add_analytics: bool,
) -> Result<()> {
    for ii in 0..data.edges.len() {
        let re = data
            .edges
            .get(ii)
            .cloned()
            .ok_or(SolidError::invalid_input(OP_MAKE, "edge index"))?;
        // the skeleton's vertex pair (upstream reaches the vertices through the uses)
        let vertex_of = |i: u64| {
            usize::try_from(i)
                .ok()
                .and_then(|i| built.vertex.get(i).copied().flatten())
                .unwrap_or(VertexId::from_index(0))
        };
        let e = new_edge(
            b,
            env,
            Edge::new([vertex_of(re.start_vertex), vertex_of(re.end_vertex)]),
        )?;
        add_attributes(env, EntityRef::Edge(e), &re.topology.attributes)?;
        set_topology(env, EntityRef::Edge(e), &re.topology);
        let edge_ref = (env.key_of)(EntityRef::Edge(e));

        let ci = index(re.curve, data.curves_3d.len(), "curve index")?;
        let curve = edge_curve(k, b, data, env, built, ci, e, edge_ref, &re, add_analytics)?;

        let tol = b.tolerance();
        let rec = b.edge_mut(e)?;
        rec.curve = Some(curve);
        rec.interval = re.interval;
        rec.tolerance = max2(re.zone_tol_3d, tol);
        b.set_geometry_owner_key(EntityRef::Edge(e), Some(edge_ref));
        built.edge.push(Some(e));
    }
    Ok(())
}

/// The edge's curve: the first time a line replacing the data's NURBS curve when
/// asked and it matches at the edge ends, else a copy; later a copy of the edge curve
/// it was first copied to.
fn edge_curve(
    k: &mut Kernel,
    b: &Brep,
    data: &mut BrepData,
    env: &mut TopologyEnv<'_>,
    built: &mut Built,
    ci: usize,
    e: EdgeId,
    edge_ref: ObjectRef,
    re: &crate::topology::brep_data::EdgeData,
    add_analytics: bool,
) -> Result<Curve> {
    let src = data
        .curves_3d
        .get_mut(ci)
        .ok_or(SolidError::invalid_input(OP_MAKE, "curve index"))?;
    // Prevent duplication by setting owner once curve has been copied one time
    if src.object.owner().is_none() {
        let src_key = src.key;
        let attrs = take_attributes(env, src_key)?;
        let src_ref = ObjectRef {
            type_code: src.object.type_code(),
            key: src_key,
        };

        let mut new: Option<(Curve, ObjectKey)> = None;
        if add_analytics && !src.object.is_analytic() {
            // Handle case of NURBS - see if we need to add analytic information
            let ivl = src.object.natural_interval();
            let created = src.object.create_analytic_curve(k, &ivl)?;
            // only keep lines
            if let Some(c) = created.filter(|c| c.is_kind_of(LINE_TYPE)) {
                let key = env.new_key()?;
                a_object::notify(
                    env.attributes,
                    Some(&mut k.context),
                    NotifyOperation::Copy,
                    src_ref,
                    Some(ObjectRef {
                        type_code: c.type_code(),
                        key,
                    }),
                    None,
                    None,
                )?;
                let ends_match = |t: f64| -> Result<bool> {
                    let or = src.object.evaluate_point(k, t)?;
                    let an = c.evaluate_point(k, t)?;
                    let too_far = or.distance(an) > EFF_ZERO * (1.0 + or.max_dimension());
                    Ok(!too_far)
                };
                if ends_match(re.interval.min())? && ends_match(re.interval.max())? {
                    new = Some((c, key));
                }
            }
        }

        // Just copy curve in its native form if it was not already created as a
        // analytic derived type
        let (mut curve, key) = match new {
            Some(n) => n,
            None => (src.object.copy(k)?, env.new_key()?),
        };
        give_attributes(env, key, &attrs)?;
        let curve_ref = ObjectRef {
            type_code: curve.type_code(),
            key,
        };
        let (_, change) = curve.set_owner(Some(edge_ref), None);
        if let Some(c) = change {
            notify_owner_change(k, env, curve_ref, edge_ref, c.old_owner)?;
        }
        // points to its copy
        let _ = src.object.set_owner(Some(curve_ref), None);
        if let Some(slot) = built.curve_owner.get_mut(ci) {
            *slot = Some(e);
        }
        return Ok(curve);
    }

    // If it has an owner, that owner is the common curve of an old composite edge:
    // make a copy of it for this edge.
    let owner_edge =
        built
            .curve_owner
            .get(ci)
            .copied()
            .flatten()
            .ok_or(SolidError::invalid_input(
                OP_MAKE,
                "data curve owned outside this B-rep",
            ))?;
    let owner = b.edge(owner_edge)?.curve.as_ref().ok_or_else(|| {
        Failure::new(
            OP_MAKE,
            TopologyFailure::Defect {
                why: "the owner edge has no curve, though an edge is listed as an owner \
                          only once its curve is made",
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    let mut curve = owner.copy(k)?;
    let key = env.new_key()?;
    let curve_ref = ObjectRef {
        type_code: curve.type_code(),
        key,
    };
    let (_, change) = curve.set_owner(Some(edge_ref), None);
    if let Some(c) = change {
        notify_owner_change(k, env, curve_ref, edge_ref, c.old_owner)?;
    }
    Ok(curve)
}

/// The edge use section: two edge uses and two vertex uses per loop or wire edge use
/// record, linked to the edge, its vertices and the loop uses or the wire shell.
pub fn build_edgeuses(
    k: &mut Kernel,
    b: &mut Brep,
    data: &mut BrepData,
    env: &mut TopologyEnv<'_>,
    built: &mut Built,
    add_analytics: bool,
) -> Result<()> {
    for ii in 0..data.edgeuses.len() {
        let reu = data
            .edgeuses
            .get(ii)
            .cloned()
            .ok_or(SolidError::invalid_input(OP_MAKE, "edge use index"))?;

        // done with Type = vertex at a pole in an edge loop
        if reu.eu_type == 3 {
            continue;
        }

        if reu.eu_type == 1 {
            // Corresponds to a Single Vertex Loop
            let vi = index(reu.vertex, built.vertex.len(), "edge use vertex index")?;
            let v = at(&built.vertex, vi, "edge use vertex index")?;
            let list = &b.vertex(v)?.vertexuses;
            // NER(pNewVU), NER(pNewVU->m_pNext): the next use of a non-empty
            // circular list is never null
            if list.is_empty() {
                return Err(SolidError::topology(
                    OP_MAKE,
                    TopologyFailure::VertexWithoutUses,
                ));
            }
            continue;
        }

        // rEU.m_lEUType == 0 or 2, LoopEdge or WireEdge
        if reu.edge >= NO_OBJECT {
            continue;
        }
        let ei = index(reu.edge, data.edges.len(), "edge use edge index")?;
        let re = data
            .edges
            .get(ei)
            .ok_or(SolidError::invalid_input(OP_MAKE, "edge use edge index"))?;
        let e = at(&built.edge, ei, "edge use edge index")?;
        let start_vertex = at(
            &built.vertex,
            index(
                re.start_vertex,
                built.vertex.len(),
                "edge start vertex index",
            )?,
            "edge start vertex index",
        )?;
        let end_vertex = at(
            &built.vertex,
            index(re.end_vertex, built.vertex.len(), "edge end vertex index")?,
            "edge end vertex index",
        )?;

        // make 2 NewVUs and 2 NewEUs
        let vu1 = new_vertexuse(b, env, Vertexuse::default())?;
        let vu2 = new_vertexuse(b, env, Vertexuse::default())?;
        let eu1 = new_edgeuse(b, env, crate::topology::Edgeuse::default())?;
        let eu2 = new_edgeuse(b, env, crate::topology::Edgeuse::default())?;

        // Attach NewVU1 to NewEU1, NewVU2 to NewEU2
        b.edgeuse_mut(eu1)?.vertexuse = Some(vu1);
        b.vertexuse_mut(vu1)?.owner = VertexuseOwner::Edgeuse(Some(eu1));
        b.edgeuse_mut(eu2)?.vertexuse = Some(vu2);
        b.vertexuse_mut(vu2)?.owner = VertexuseOwner::Edgeuse(Some(eu2));

        add_attributes(env, EntityRef::Edgeuse(eu1), &reu.topology.attributes)?;
        set_topology(env, EntityRef::Edgeuse(eu1), &reu.topology);
        add_attributes(env, EntityRef::Edgeuse(eu2), &reu.mate_attributes)?;
        set_flags(
            env,
            EntityRef::Edgeuse(eu2),
            reu.mate_flags,
            reu.mate_user_index1,
            reu.mate_user_index2,
        );

        // connect NewStartVertex to 'same' oriented NewEU->NewVU pair
        let same = reu.orientation != 0;
        let (first, second) = if same { (vu1, vu2) } else { (vu2, vu1) };
        b.vertex_mut(start_vertex)?.vertexuses.push(first);
        b.vertexuse_mut(first)?.vertex = Some(start_vertex);
        b.vertex_mut(end_vertex)?.vertexuses.push(second);
        b.vertexuse_mut(second)?.vertex = Some(end_vertex);

        // Connect NewEUs to NewEdge making 'same' oriented NewEU the primary EU
        let (first, second) = if same { (eu1, eu2) } else { (eu2, eu1) };
        for eu in [first, second] {
            b.edge_mut(e)?.edgeuses.push(eu);
            b.edgeuse_mut(eu)?.edge = Some(e);
        }

        if reu.eu_type == 2 {
            // WireEdge Edgeuse
            let si = index(reu.shell, built.shell1.len(), "wire edge use shell index")?;
            let s = built.shell1.get(si).copied().flatten();
            b.edgeuse_mut(eu1)?.owner = EdgeuseOwner::Shell(s);
            b.edgeuse_mut(eu2)?.owner = EdgeuseOwner::Shell(s);
        } else {
            // Loop Edgeuse
            let li = index(reu.loop_, built.loop_.len(), "edge use loop index")?;
            let l = at(&built.loop_, li, "edge use of a loop no face built")?;
            let lu1 = b
                .loop_(l)?
                .loopuse
                .ok_or(SolidError::invalid_input(OP_MAKE, "loop without loop use"))?;
            let lu2 = b.loopuse(lu1)?.mate;
            b.edgeuse_mut(eu1)?.owner = EdgeuseOwner::Loopuse(Some(lu1));
            b.edgeuse_mut(eu2)?.owner = EdgeuseOwner::Loopuse(lu2);

            // Put trim curve on EU1 if it is present
            if reu.uv_curve < NO_UV_CURVE {
                let ui = index(reu.uv_curve, data.uv_curves.len(), "UV curve index")?;
                // SM_CAST_PTR(SmBSplineCurve, pNewUV): NULL for a curve that is not an
                // SmBSplineCurve (the copy is owned by the edge use but not stored)
                let uv = uv_trim_curve(k, data, env, ui, eu1, add_analytics)?;
                b.edgeuse_mut(eu1)?.uv_trim_curve =
                    Some(uv).filter(|c| c.is_kind_of(BSPLINE_CURVE_TYPE));
            }
        }

        if let Some(slot) = built.edgeuse1.get_mut(ii) {
            *slot = Some(eu1);
        }
        if let Some(slot) = built.edgeuse2.get_mut(ii) {
            *slot = Some(eu2);
        }

        // set NewEU1.Orient == rEU.Orient
        let (o1, o2) = if same {
            (OrientType::Same, OrientType::Opposite)
        } else {
            (OrientType::Opposite, OrientType::Same)
        };
        b.edgeuse_mut(eu1)?.orientation = o1;
        b.edgeuse_mut(eu2)?.orientation = o2;
    }
    Ok(())
}

/// A copy of a data UV curve for an edge use (a line when it is one and analytics are
/// asked for), owned by the edge use. The caller stores it only when it is an
/// `SmBSplineCurve` (upstream `SM_CAST_PTR`).
fn uv_trim_curve(
    k: &mut Kernel,
    data: &BrepData,
    env: &mut TopologyEnv<'_>,
    ui: usize,
    eu: EdgeuseId,
    add_analytics: bool,
) -> Result<Curve> {
    let src = data
        .uv_curves
        .get(ui)
        .ok_or(SolidError::invalid_input(OP_MAKE, "UV curve index"))?;
    // save and remove attributes from UVCurve
    let attrs = take_attributes(env, src.key)?;

    let mut new: Option<Curve> = None;
    if add_analytics && !src.object.is_analytic() {
        let ivl = src.object.natural_interval();
        // only keep line curves
        new = src
            .object
            .create_analytic_curve(k, &ivl)?
            .filter(|c| c.is_kind_of(LINE_TYPE));
    }
    let mut curve = match new {
        Some(c) => c,
        None => src.object.copy(k)?,
    };
    let key = env.new_key()?;
    give_attributes(env, key, &attrs)?;
    let owner = (env.key_of)(EntityRef::Edgeuse(eu));
    let curve_ref = ObjectRef {
        type_code: curve.type_code(),
        key,
    };
    let (_, change) = curve.set_owner(Some(owner), None);
    if let Some(c) = change {
        // only a 3D curve owned by an edge notifies
        notify_owner_change(k, env, curve_ref, owner, c.old_owner)?;
    }
    Ok(curve)
}

/// The edge use built for a signed next index (`-i - 1` the mate edge use of record
/// `i`, `i` its edge use).
fn signed_edgeuse(built: &Built, index_value: i64) -> Result<EdgeuseId> {
    let (table, i) = if index_value < 0 {
        let i = index_value
            .checked_neg()
            .and_then(|i| i.checked_sub(1))
            .ok_or(SolidError::invalid_input(OP_MAKE, "edge use index"))?;
        (&built.edgeuse2, i)
    } else {
        (&built.edgeuse1, index_value)
    };
    let i = index(
        u64::try_from(i).unwrap_or(u64::MAX),
        table.len(),
        "edge use index",
    )?;
    at(table, i, "radial neighbour record built no edge use")
}

/// Reorders a non-manifold B-rep's radial edge use lists: each loop edge use's
/// `m_pNext` (and its successor's `m_pLast`) come from the record.
pub fn relink_radial_lists(b: &mut Brep, data: &BrepData, built: &Built) -> Result<()> {
    use std::collections::BTreeMap;
    let mut next: BTreeMap<EdgeuseId, EdgeuseId> = BTreeMap::new();
    let mut last: BTreeMap<EdgeuseId, EdgeuseId> = BTreeMap::new();
    let edges: Vec<EdgeId> = built.edge.iter().copied().flatten().collect();
    for &e in &edges {
        let list = &b.edge(e)?.edgeuses;
        for (i, &eu) in list.iter().enumerate() {
            let n = list.get((i + 1) % list.len()).copied().unwrap_or(eu);
            next.insert(eu, n);
            last.insert(n, eu);
        }
    }

    for (ii, reu) in data.edgeuses.iter().enumerate() {
        if matches!(reu.eu_type, 1..=3) {
            continue;
        }
        if reu.edge >= NO_OBJECT {
            continue;
        }
        let eu1 = at(&built.edgeuse1, ii, "edge use record built no edge use")?;
        let eu2 = at(&built.edgeuse2, ii, "edge use record built no edge use")?;
        let next_eu = signed_edgeuse(built, reu.next_eu)?;
        next.insert(eu1, next_eu);
        last.insert(next_eu, eu1);
        let mate_next = signed_edgeuse(built, reu.mate_next_eu)?;
        next.insert(eu2, mate_next);
        last.insert(mate_next, eu2);
    }

    // the lists from their (unchanged) heads
    let bound = b.edgeuses().len();
    for &e in &edges {
        let old = b.edge(e)?.edgeuses.clone();
        let Some(&head) = old.first() else {
            continue;
        };
        let mut list = Vec::new();
        let mut cur = head;
        loop {
            if b.edgeuse(cur)?.edge != Some(e) {
                return Err(SolidError::invalid_input(
                    OP_MAKE,
                    "radial list passes through another edge's edge use",
                ));
            }
            list.push(cur);
            let n = *next.get(&cur).ok_or(SolidError::invalid_input(
                OP_MAKE,
                "radial list member without successor",
            ))?;
            if last.get(&n) != Some(&cur) {
                return Err(SolidError::invalid_input(
                    OP_MAKE,
                    "radial list links disagree",
                ));
            }
            cur = n;
            if cur == head {
                break;
            }
            if list.len() > bound {
                return Err(SolidError::invalid_input(
                    OP_MAKE,
                    "radial list does not close at its head",
                ));
            }
        }
        if list.len() != old.len() {
            return Err(SolidError::invalid_input(
                OP_MAKE,
                "radial list leaves out an edge use of its edge",
            ));
        }
        b.edge_mut(e)?.edgeuses = list;
    }
    Ok(())
}

/// The regions block: each shell's vertex use, wire edge use or face uses.
pub fn fill_shells(
    b: &mut Brep,
    env: &mut TopologyEnv<'_>,
    data: &BrepData,
    built: &Built,
    shell_map: &[u64],
) -> Result<()> {
    let regions = p1::regions(b, None)?;
    let mut shell_count = 0usize;
    // the faces on each shell, so a face is looked for in a set, not its list (68 000 faces
    // on one shell made that a quadratic scan)
    let mut faces_on: std::collections::HashMap<ShellId, std::collections::HashSet<FaceId>> =
        std::collections::HashMap::new();

    for region in regions {
        let shells = b.region(region)?.shells.clone();
        for s in shells {
            let mut inside = false;
            let mut si = *shell_map
                .get(shell_count)
                .ok_or(SolidError::invalid_input(OP_MAKE, "shell map index"))?;
            shell_count += 1;
            if si >= INSIDE_SHELL {
                inside = true;
                si -= INSIDE_SHELL;
            }
            let rs = data
                .shells
                .get(index(si, data.shells.len(), "shell index")?)
                .ok_or(SolidError::invalid_input(OP_MAKE, "shell index"))?;

            match b.shell(s)?.shell_type {
                ShellType::Vertex => {
                    // a single vertex shell: one vertex use connected to the shell
                    let vi = index(rs.vertex, built.vertex.len(), "shell vertex index")?;
                    let v = at(&built.vertex, vi, "shell vertex index")?;
                    let vu = new_vertexuse(
                        b,
                        env,
                        Vertexuse {
                            vertex: Some(v),
                            owner: VertexuseOwner::Shell(Some(s)),
                            ..Vertexuse::default()
                        },
                    )?;
                    b.shell_mut(s)?.members = ShellMembers::Vertexuse(vu);
                    b.vertex_mut(v)?.vertexuses.push(vu);
                }
                ShellType::Wire => {
                    let ei = index(rs.edge, built.edge.len(), "shell edge index")?;
                    let e = at(&built.edge, ei, "shell edge index")?;
                    let eu = eu1::primary_edgeuse(b, e)?;
                    b.shell_mut(s)?.members = eu.map_or(ShellMembers::Empty, ShellMembers::Edgeuse);
                }
                _ => {
                    let mut kk = 0u64;
                    while kk < rs.num_faceuses {
                        let fi = rs
                            .faceuse_start
                            .checked_add(kk)
                            .ok_or(SolidError::invalid_input(OP_MAKE, "face use index"))?;
                        let rfu = data
                            .faceuses
                            .get(index(fi, data.faceuses.len(), "face use index")?)
                            .ok_or(SolidError::invalid_input(OP_MAKE, "face use index"))?;
                        let fx = index(rfu.face, built.face.len(), "face use face index")?;
                        let face = at(&built.face, fx, "face use face index")?;
                        let mut fu1 = b
                            .face(face)?
                            .faceuse
                            .ok_or(SolidError::invalid_input(OP_MAKE, "face without face use"))?;
                        let mut fu2 = b
                            .faceuse(fu1)?
                            .mate
                            .ok_or(SolidError::invalid_input(OP_MAKE, "face use without mate"))?;
                        if inside {
                            // Take other side if not inside
                            core::mem::swap(&mut fu1, &mut fu2);
                        }
                        let fu = if rfu.orientation != 0 { fu1 } else { fu2 };
                        let listed = match faces_on.entry(s) {
                            std::collections::hash_map::Entry::Occupied(o) => o.into_mut(),
                            std::collections::hash_map::Entry::Vacant(v) => {
                                v.insert(b.shell(s)?.faces.iter().copied().collect())
                            }
                        };
                        post_insert_faceuse(b, s, fu, listed)?;
                        add_attributes(env, EntityRef::Faceuse(fu), &rfu.topology.attributes)?;
                        set_topology(env, EntityRef::Faceuse(fu), &rfu.topology);
                        kk += 1;
                    }
                }
            }
        }
    }
    Ok(())
}

/// `pShell->PostInsert(pFU)`, keeping the skeleton's face lists; `listed` is the set of the
/// faces on shell `s`'s list.
fn post_insert_faceuse(
    b: &mut Brep,
    s: ShellId,
    fu: FaceuseId,
    listed: &mut std::collections::HashSet<FaceId>,
) -> Result<()> {
    if b.faceuse(fu)?.shell.is_some() {
        return Err(SolidError::invalid_input(
            OP_MAKE,
            "face use put on a second shell",
        ));
    }
    let face = b.faceuse(fu)?.face;
    let mate_on_shell = match b.faceuse(fu)?.mate {
        Some(m) => b.faceuse(m)?.shell.is_some(),
        None => false,
    };
    b.faceuse_mut(fu)?.shell = Some(s);
    let shell = b.shell_mut(s)?;
    match &mut shell.members {
        ShellMembers::Faceuses(list) => list.push(fu),
        members => *members = ShellMembers::Faceuses(vec![fu]),
    }
    if let Some(f) = face {
        if listed.insert(f) {
            shell.faces.push(f);
        }
        if !mate_on_shell {
            b.face_mut(f)?.shell = s;
        }
    }
    Ok(())
}

/// The loops block: the clockwise / counter-clockwise edge use links of each edge
/// loop and its loop uses' start edge uses.
pub fn link_loops(b: &mut Brep, data: &BrepData, built: &Built) -> Result<()> {
    for rl in &data.loops {
        if rl.loop_type == 1 {
            continue;
        }

        // Set up last Edgeuses in counter clockwise orientation (a ULONG converted to
        // long, as upstream)
        let mut prev = rl.start_eu.wrapping_add(rl.num_eu).wrapping_sub(1) as i64;
        let mut last: Option<(EdgeuseId, EdgeuseId)> = None;
        while prev > -1 {
            let pi = index(prev as u64, data.edgeuses.len(), "loop edge use index")?;
            let rlast = data
                .edgeuses
                .get(pi)
                .ok_or(SolidError::invalid_input(OP_MAKE, "loop edge use index"))?;
            prev -= 1;
            if rlast.eu_type != 3 {
                if let Some(e1) = built.edgeuse1.get(pi).copied().flatten() {
                    let e2 = at(&built.edgeuse2, pi, "edge use without mate")?;
                    last = Some((e1, e2));
                    break;
                }
            }
        }
        let Some((mut last1, mut last2)) = last else {
            // Big problems here
            return Err(SolidError::topology(
                OP_MAKE,
                TopologyFailure::LoopRecordWithoutEdgeuse,
            ));
        };

        let mut first = true;
        let mut jj = 0u64;
        while jj < rl.num_eu {
            let ei = rl
                .start_eu
                .checked_add(jj)
                .ok_or(SolidError::invalid_input(OP_MAKE, "loop edge use index"))?;
            jj += 1;
            let ei = index(ei, data.edgeuses.len(), "loop edge use index")?;
            let reu = data
                .edgeuses
                .get(ei)
                .ok_or(SolidError::invalid_input(OP_MAKE, "loop edge use index"))?;
            if reu.edge >= NO_OBJECT {
                continue;
            }
            if reu.eu_type == 3 {
                continue;
            }

            let cur1 = at(
                &built.edgeuse1,
                ei,
                "loop edge use record built no edge use",
            )?;
            let cur2 = at(
                &built.edgeuse2,
                ei,
                "loop edge use record built no edge use",
            )?;
            if first {
                first = false;
                for cur in [cur1, cur2] {
                    let EdgeuseOwner::Loopuse(Some(lu)) = b.edgeuse(cur)?.owner else {
                        return Err(SolidError::invalid_input(
                            OP_MAKE,
                            "first edge use of a loop is not a loop edge use",
                        ));
                    };
                    set_loopuse_start(b, lu, cur)?;
                }
            }

            b.edgeuse_mut(last1)?.ccw = Some(cur1);
            b.edgeuse_mut(cur1)?.cw = Some(last1);
            b.edgeuse_mut(last2)?.cw = Some(cur2);
            b.edgeuse_mut(cur2)?.ccw = Some(last2);
            last1 = cur1;
            last2 = cur2;
        }
    }
    Ok(())
}

/// `pLU->m_pEUorVU = pEU` (the loop use type stays as built).
fn set_loopuse_start(b: &mut Brep, lu: LoopuseId, eu: EdgeuseId) -> Result<()> {
    let rec = b.loopuse_mut(lu)?;
    match rec.start {
        LoopuseStart::Edgeuse(_) => {
            rec.start = LoopuseStart::Edgeuse(Some(eu));
            Ok(())
        }
        LoopuseStart::Vertexuse(_) | LoopuseStart::Unknown => Err(SolidError::invalid_input(
            OP_MAKE,
            "edge use set as the start of a vertex loop use",
        )),
    }
}

/// The edges block: each edge's primary edge use (`ResetPrimaryEdgeuse`, whose status
/// is ignored).
pub fn set_primary_edgeuses(b: &mut Brep, data: &BrepData, built: &Built) -> Result<()> {
    let n_eu = data.edgeuses.len();
    for (ii, re) in data.edges.iter().enumerate() {
        let e = at(&built.edge, ii, "edge index")?;
        let prim = if re.prim_eu < 0 {
            let i = re
                .prim_eu
                .checked_neg()
                .and_then(|i| i.checked_sub(1))
                .ok_or(SolidError::invalid_input(OP_MAKE, "primary edge use index"))?;
            let i = index(
                u64::try_from(i).unwrap_or(u64::MAX),
                n_eu,
                "primary edge use index",
            )?;
            built.edgeuse2.get(i).copied().flatten()
        } else if (re.prim_eu as u64) < n_eu as u64 {
            built.edgeuse1.get(re.prim_eu as usize).copied().flatten()
        } else {
            None
        };

        // This takes care of next/last pointers.
        match edge::reset_primary_edgeuse(b, e, prim) {
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            Err(
                err @ (SolidError::InvalidInput { .. }
                | SolidError::PortInvariant { .. }
                | SolidError::NotFound { .. }),
            ) => return Err(err),
            // the status is ignored upstream
            Ok(()) | Err(_) => {}
        }
    }
    Ok(())
}

// ---- ProjectAndTrim ---------------------------------------------------------------------

/// `SmTrimType`: what [`project_and_trim`] keeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrimType {
    /// `SM_TT_KEEP_POINT`: keep the side of the trim curves the reference point is on.
    KeepPoint,
    /// `SM_TT_DELETE_POINT`: remove the side the reference point is on.
    DeletePoint,
    /// `SM_TT_SPLIT`: keep both sides.
    Split,
}

/// The optional arguments of [`project_and_trim`].
#[derive(Debug, Clone, Copy, Default)]
pub struct ProjectAndTrimOptions<'a> {
    /// `cpdOpt3DApproximationTol`.
    pub approximation_tol_3d: Option<f64>,
    /// `cpdOptAngleTolRadians`.
    pub angle_tol_radians: Option<f64>,
    /// `pOptSubsetFaces`: only search this subset of faces.
    pub subset_faces: Option<&'a [FaceId]>,
}

/// The identities [`project_and_trim`] needs for its topology solve.
pub struct ProjectEnv<'a> {
    /// This B-rep's id in the caller's shape store.
    pub brep_id: BrepId,
    /// Identity of each cache object of the B-rep.
    pub keys: &'a dyn Fn(CacheObject) -> ObjectRef,
    /// Owners of generated curves and edge uses, as for `Curve::edge`.
    pub owner_of: &'a dyn Fn(ObjectRef) -> Option<ObjectRef>,
}

/// The output of `CreateParallelProjectionCurves`.
pub struct ProjectionCurves {
    pub curves_3d: Vec<Curve>,
    pub uv_curves: Vec<Option<Curve>>,
    pub faces: Vec<FaceId>,
}

/// `sm_FindSideOfCurve` (unit `topology.brep_p1`): the `SmBoolean` it sets on success.
pub fn find_side_of_curve(
    k: &Kernel,
    curve: &Curve,
    point: Point3,
    direction: Vec3,
    tol: f64,
) -> Result<i32> {
    p1::find_side_of_curve(k, curve, point, direction, tol).map(i32::from)
}

/// `GetFaces` (unit `topology.brep_p1`).
pub fn brep_faces(b: &Brep) -> Result<Vec<FaceId>> {
    p1::faces(b, None)
}

/// `SmFace::GetVertices(rVertices)` (unit `topology.face_p4`; default arguments).
pub fn face_vertices(b: &Brep, f: FaceId) -> Result<Vec<VertexId>> {
    crate::topology::face::p4::vertices(b, f, None, false, None)
}

/// `SmFace::GetEdges(rEdges)` (unit `topology.face_p4`; default arguments).
pub fn face_edges(b: &Brep, f: FaceId) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, false, None)
}

/// `sm_GetPointFromSol(sSol, start)` ([`crate::topology::brep::p2::point_from_solution`]).
pub fn point_from_solution(
    k: &Kernel,
    b: &Brep,
    solution: &Solution<CacheObject>,
    start: usize,
) -> Result<Point3> {
    crate::topology::brep::p2::point_from_solution(k, b, solution, start)
}

/// The vote of one point of a face on the face's side of the projected curve: `Some`
/// with the side, `None` where the side is open (the point is on the curve, or the
/// query failed with a status upstream drops).
///
/// # Errors
///
/// [`SolidError::Unsupported`] when the point's projection onto the curve has no
/// solution. Upstream reads that as a point on the curve, and a face whose every
/// vote fails that way is then taken to lie opposite the reference point, whichever
/// side it is on (#13679). The classification is refused instead, before any face is
/// removed.
pub fn side_vote(
    k: &Kernel,
    curve: &Curve,
    point: Point3,
    direction: Vec3,
    tol: f64,
) -> Result<Option<i32>> {
    match ignored(p1::side_of_curve(k, curve, point, direction, tol))? {
        Some(p1::SideOfCurve::Right(right)) => Ok(Some(i32::from(right))),
        Some(p1::SideOfCurve::Undecided(_)) | None => Ok(None),
        Some(p1::SideOfCurve::NoProjection) => Err(SolidError::Unsupported {
            operation: OP_PROJECT,
            reason:
                "a point of a face has no projection onto the curve, so the face's side is unknown",
        }),
    }
}

/// Whether the projected curve ends inside `face` (not upstream, #13697, WR-781): one
/// of the edges the projection imprinted is used twice by one loop of the face, once in
/// each direction, so the face lies on both sides of it. An edge that cuts the face in
/// two is used once by each part. An imprinted edge that a later imprint merged away is
/// skipped.
pub fn ends_inside(b: &Brep, face: FaceId, imprinted: &[EdgeId]) -> Result<bool> {
    for &edge in imprinted {
        let Ok(record) = b.edge(edge) else {
            continue;
        };
        let mut loops = Vec::new();
        for &eu in &record.edgeuses {
            if eu1::face(b, eu)? != Some(face) {
                continue;
            }
            let Some(lu) = eu1::loopuse(b, eu)? else {
                continue;
            };
            if loops.contains(&lu) {
                return Ok(true);
            }
            loops.push(lu);
        }
    }
    Ok(false)
}

// ---- RemoveAllTopology --------------------------------------------------------------------

/// `GetWireEdges` (unit `topology.brep_p1`).
pub fn brep_wire_edges(b: &Brep) -> Result<Vec<EdgeId>> {
    p1::wire_edges(b, None)
}

/// `SmBrep::DeleteEdge(edge)` (default `pOptSurfaceToKeep = NULL`), notifying through
/// `env`.
pub fn delete_edge(k: &mut Kernel, b: &mut Brep, env: &mut NotifyEnv<'_>, e: EdgeId) -> Result<()> {
    let mut d = p4::DeleteEnv::from_notify(env);
    p4::delete_edge(k, b, &mut d, e, None)
}

/// `GetShellVertices` ([`crate::topology::brep::p2::shell_vertices`], no attribute filter).
pub fn brep_shell_vertices(b: &Brep) -> Result<Vec<VertexId>> {
    crate::topology::brep::p2::shell_vertices(b, None)
}

/// `SmBrep::DeleteVertex(vertex)`, notifying through `env` (as [`delete_edge`]).
pub fn delete_vertex(k: &mut Kernel, b: &mut Brep, env: &mut NotifyEnv<'_>, v: VertexId) -> Result<()> {
    let mut d = p4::DeleteEnv::from_notify(env);
    p4::delete_vertex(k, b, &mut d, v)
}

// ---- TestClosureSplitRegion -----------------------------------------------------------

/// The new shells and regions of a region split by [`test_closure_split_region`]
/// (`rpNewShells`, `rpNewRegions`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ClosureSplit {
    /// The new shells, one per new region.
    pub new_shells: Vec<Option<ShellId>>,
    /// The new regions.
    pub new_regions: Vec<RegionId>,
}

// ---- subdividing a face at its surface's discontinuities ---------------------------

/// How many entries the edge list of [`subdivide_face_at_discontinuities`]'s
/// null-segment clean-up may gain beyond the face's edges (an edge is listed again
/// after a trim changed its knot count, the two halves after a split). Far above
/// what a face's edges need: each null segment is cut once.
pub const MAX_NULL_SEGMENT_REVISITS: usize = 65_536;

pub const OP_SUBDIVIDE: &str = "topology::brep::p10::subdivide_face_at_discontinuities";

/// `pCurve->Trim(sEdgeIvl)` then `pCurve->EditParameterization(pEdge->GetInterval())`
/// (status ignored) of edge `e`'s curve; the edge is listed again when the trim
/// changed the curve's number of knots.
pub fn trim_null_segment(
    k: &Kernel,
    b: &mut Brep,
    e: EdgeId,
    mut edge_ivl: Extent1d,
    edges: &mut Vec<EdgeId>,
) -> Result<()> {
    let num_knots = curve_of_edge(b, e)?.number_natural_knots(k)?;
    // SmTol::GetZoneTol3d(curve) follows its edge
    let tol = b.edge(e)?.tolerance;
    curve_of_edge_mut(b, e)?.trim_with_zone_tol(k, &mut edge_ivl, TrimMode::Notify, tol)?;
    let edge_ivl = edge::interval(b, e)?;
    ignore_status(curve_of_edge_mut(b, e)?.edit_parameterization(k, &edge_ivl))?;
    if curve_of_edge(b, e)?.number_natural_knots(k)? != num_knots {
        edges.push(e);
    }
    Ok(())
}

/// `pFace->GetSurface()`, dereferenced upstream.
pub fn surface_of_face(b: &Brep, f: FaceId) -> Result<&Surface> {
    b.face(f)?.surface.as_ref().ok_or(SolidError::invalid_input(
        OP_SUBDIVIDE,
        "face without surface",
    ))
}

/// `pEdge->GetCurve()`, dereferenced upstream.
pub fn curve_of_edge(b: &Brep, e: EdgeId) -> Result<&Curve> {
    edge::curve(b, e)?.ok_or(SolidError::invalid_input(
        OP_SUBDIVIDE,
        "edge without curve",
    ))
}

fn curve_of_edge_mut(b: &mut Brep, e: EdgeId) -> Result<&mut Curve> {
    b.edge_mut(e)?
        .curve
        .as_mut()
        .ok_or(SolidError::invalid_input(
            OP_SUBDIVIDE,
            "edge without curve",
        ))
}

/// `pFace->Notify(SM_NO_PRE_EDIT, pFace, this, NULL)` (status ignored upstream).
pub fn face_pre_edit(b: &mut Brep, env: &mut NotifyEnv<'_>, f: FaceId) -> Result<()> {
    let data = [
        Some((env.key_of)(EntityRef::Face(f))),
        Some(super::p2::brep_ref(b)),
        None,
    ];
    ignore_status(crate::topology::face::p3::notify(
        b,
        f,
        env,
        None,
        NotifyOperation::PreEdit,
        data,
    ))
}

/// Completes the native `SetUVTrimCurve` owner binding (`pUVTrimCurve->SetOwner(eu)`)
/// under the caller's names `key_of` for the UV trim curves the B-rep's own routines
/// left without owner (a B-rep under [`crate::topology::NamingScheme::Caller`]: lazy
/// face queries, edge splits), or named by the default identity of an edge use without
/// a recorded key (`Brep::owner_identity`, the same owner). Other existing owners are
/// kept so a foreign or incorrect owner remains detectable. An edge use the B-rep's routines added (edge splits) gets
/// its caller key recorded (`Brep::geometry_owner_key`) so trims made later are named
/// alike.
pub fn bind_uv_trim_owners(b: &mut Brep, key_of: &dyn Fn(EntityRef) -> ObjectRef) -> Result<()> {
    for edge in p1::edges(b, None)? {
        for id in b.edge(edge)?.edgeuses.clone() {
            let entity = EntityRef::Edgeuse(id);
            // a trim bound before the key was recorded is named by the edge use's
            // default identity (`Brep::owner_identity`); it is the same owner
            let unrecorded = b
                .geometry_owner_key(entity)
                .is_none()
                .then(|| b.owner_identity(entity));
            if unrecorded.is_some() {
                b.set_geometry_owner_key(entity, Some(key_of(entity)));
            }
            if let Some(curve) = b.edgeuse_mut(id)?.uv_trim_curve.as_mut() {
                if curve.owner().is_none() || (unrecorded.is_some() && curve.owner() == unrecorded)
                {
                    curve.set_owner(Some(key_of(EntityRef::Edgeuse(id))), None);
                }
            }
        }
    }
    Ok(())
}

/// `GetMate()->GetRadial()`: the next edge use pair around the edge in the same
/// direction.
pub fn next_pair(b: &Brep, eu: EdgeuseId) -> Result<EdgeuseId> {
    let mate = eu1::mate(b, eu)?.ok_or(SolidError::invalid_input(OP_CLOSURE, "no mate"))?;
    eu1::radial(b, mate)?.ok_or(SolidError::invalid_input(OP_CLOSURE, "no radial"))
}

/// `GetCWEdgeuse()`, dereferenced upstream.
pub fn cw(b: &Brep, eu: EdgeuseId) -> Result<EdgeuseId> {
    eu1::cw_edgeuse(b, eu)?.ok_or(SolidError::invalid_input(
        OP_CLOSURE,
        "edge use without clockwise neighbour",
    ))
}

/// An ordinary iso-line failure has no output to subdivide with; control errors
/// retain their original cause rather than becoming an invalid subdivision.
pub fn required_subdivision_iso_line<T>(result: Result<T>) -> Result<T> {
    match result {
        Ok(value) => Ok(value),
        Err(error) if error.is_unported_or_cancelled() => Err(error),
        Err(_) => Err(SolidError::invalid_input(OP_SUBDIVIDE, "no iso line")),
    }
}
