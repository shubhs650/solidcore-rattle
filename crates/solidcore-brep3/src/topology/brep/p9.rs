// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! B-rep region/orientation queries and vertex/edge construction.
//!
//! Upstream: `source/SMLib/src/SmBrep.cpp`, `source/SMLib/inc/SmBrep.h`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`find_infinite_region`] | `SmBrep::FindInfiniteRegion` |
//! | [`orient_sheet_surfaces`], [`OrientSheetNote`] | `SmBrep::OrientSheetSurfaces` |
//! | [`make_shell_vertex`], [`make_shell_vertex_with_kernel_context`] | `SmBrep::MakeShellVertex` |
//! | [`make_vertex_loop`] | `SmBrep::MakeVertexLoop` |
//! | [`make_vertex_split_edge`], [`make_vertex_split_edge_with_kernel_context`] | `SmBrep::MakeVertexSplitEdge` |
//! | [`make_edge_in_face_with_vu`], [`drop_edge_curve`] | `SmBrep::MakeEdgeInFaceWithVU` |
//!
//! Deviations: typed ids replace pointers; notification storage and geometry
//! identities are caller-owned. Kernel-context entrypoints bind those stores to
//! the actual kernel context at notification sites; legacy environments retain
//! their external context, including null. Editing state is part 1's `Brep::editing_enabled`.
//! Ordinary split failures retain the nearby vertex alongside their status. All six
//! owned bodies are present; individual dependency calls defer to their owners.
//! `FindInfiniteRegion` retries a failed `SmShell::RayFire` as upstream, but propagates
//! errors that have no upstream status (unported, stale id, pending preparation, any
//! port invariant such as B-rep cache owner/handle resolution) instead of treating them
//! as a missed ray; so does its `SmBrep::RayFire` fallback.
//! Part 1's `add_*_record` appends a face, edge or vertex to its owning list at
//! allocation; native `PostInsert`s later, with no same-kind allocation in between,
//! so the list order matches, but a record allocated before a dependency error stays
//! listed (native leaks it unlisted). Deleted loops and loop uses leave their arenas
//! (`Brep::remove_*_record`), as part 1's deleted vertex uses do. Topology record
//! construction uses the shared arena model (no allocator/debug notifications).
//! Owned geometry arguments are dropped on Rust errors. The shell-to-no-shell
//! retry is a two-pass loop (at most one retry), so there is no recursion. Inner
//! loop transfer errors must decrease the source list length, otherwise return an
//! error instead of looping forever. Incomplete edgeuse pairs and native null
//! dereferences return `InvalidInput`; nonfinite split parameters retain native
//! refusal/output behavior. `OrientSheetSurfaces` returns its native final TRUE
//! status (1), distinct from its early `SM_SUCCESS` (0), as a note with its success
//! ([`OrientSheetNote::Reoriented`]); callers that stop on it use
//! [`OrientSheetNote::into_error`] (status 1). Mutation success paths
//! remain uncertified while part 2 and face notification dependencies defer;
//! passing refusal/projection comparisons do not certify those paths.
//! Not upstream (WR-469, tangency-labs/solidcraft#17985): after `RefreshTolerance`, which
//! keeps a vertex's tolerance as it was, `MakeEdgeInFaceWithVU` grows each end vertex's
//! tolerance to twice the farthest edge end at it (the new edge's end and every other
//! edge's end at the vertex; doubling is exact, so every such end lies within half of it;
//! only if larger), as
//! `UpdateVertexEdgeIntervals` sets it. The pinned C++ leaves gaps up to the full
//! tolerance, which `AssertValid` refuses above half of it.
//! See `WR-469`.
//! Not upstream (WR-527, #1527): on two planes, `MakeEdgeInFaceWithVU` leaves an inner loop whose
//! test point lies outside the new face's outer loop box (at the retry tolerance)
//! in place without classifying it, as the fork's tangency-labs/smlib@60b1c6a; on a
//! cone or cylinder too where the new face's outer loop, lifted across the seam, bounds
//! a disk on its left (winding 0, certified positive area), which keeps the face within
//! the box (not the fork; #14453).
//! Each inner loop it goes on to classify adds one to
//! [`WorkCounters::loops_classified`](crate::kernel::WorkCounters::loops_classified)
//! (the fork's work count, tangency-labs/smlib@edf7414); it changes no result.
pub(crate) use ::solidcore_brep2::topology::brep::p9::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::object::NotifyOperation;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::Surface;
use crate::topology::edge;
use crate::topology::vertex;
use crate::topology::vertexuse;
use crate::topology::{
    Brep, EdgeId, FaceId, Loop, LoopId, Loopuse, LoopuseStart, RegionId, ShellId, Vertex, VertexId,
    Vertexuse, VertexuseId, VertexuseOwner,
};
use crate::EntityRef;

/// The operation this module's failures name.
pub const OP: &str = "topology::brep::p9";

/// A topology failure of p9 ([`SolidError::topology`]).
pub fn failure(cause: TopologyFailure) -> SolidError {
    SolidError::topology(OP, cause)
}

/// A defect ([`TopologyFailure::Defect`]) with the status `status` of the site it replaces.
fn defect(why: &'static str, status: i32) -> SolidError {
    Failure::new(OP, TopologyFailure::Defect { why })
        .with_status(status)
        .into_error()
}

/// Issue the real Curve identity through the caller's retained notification context.
/// No topology key or temporary kernel context substitutes for the geometry slot.
/// # Errors
/// Missing notification context or a geometry identity owned by another context.
pub fn issue_curve_identity(
    _edge: EdgeId,
    curve: &mut Curve,
    env: &mut edge::NotifyEnv<'_>,
) -> Result<crate::geom::object::ObjectRef> {
    let type_code = curve.type_code();
    let context = env.context.as_deref_mut().ok_or_else(|| {
        SolidError::invalid_input(
            OP,
            "curve identity requires the actual notification context",
        )
    })?;
    let key = context.geometry_key(curve.notify_identity_slot())?;
    Ok(crate::geom::object::ObjectRef { type_code, key })
}

/// Outputs of `MakeVertexSplitEdge`, including the endpoint on ordinary failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SplitEdgeOutput {
    /// Whether the operation split the edge (`SM_SUCCESS`). False means `SM_ERR`.
    pub split: bool,
    /// Reused edge and new edge, assigned only on successful completion.
    pub edges: Option<[EdgeId; 2]>,
    /// New split vertex, or the nearby endpoint when the split was refused.
    pub vertex: Option<VertexId>,
}

/// Use the extra witness only for bodies with an exact offset screw wall.
pub fn has_offset_screw_wall(b: &Brep) -> bool {
    b.face_list().iter().any(|&face| {
        b.face(face)
            .ok()
            .and_then(|face| face.surface.as_ref())
            .and_then(Surface::procedural_sweep)
            .is_some_and(|definition| definition.sweep.normal_offset_source().is_some())
    })
}

pub fn brep_regions(b: &Brep) -> Result<Vec<RegionId>> {
    crate::topology::brep::p1::regions(b, None)
}

pub fn brep_edges(b: &Brep) -> Result<Vec<EdgeId>> {
    crate::topology::brep::p1::edges(b, None)
}

pub fn ray_direction(direction: Vec3) -> Result<Vec3> {
    direction
        .unitize()
        .map_err(|_| failure(TopologyFailure::ZeroLengthVector))
}

/// Whether a `SmShell::RayFire` call succeeded. Upstream retries on any failed status;
/// an error with no upstream status (an unported callee, a stale id, a pending
/// geometry preparation, or any port invariant such as the B-rep cache failing to
/// resolve an owner under the query's identities) is propagated instead, so a naming
/// mismatch cannot pass for a missed ray and silently select another region.
pub fn ray_success(status: &Result<()>) -> Result<bool> {
    Ok(crate::error::native_failure(status.clone())?.is_some())
}

pub fn is_intersector_approx(curve: &Curve) -> Result<bool> {
    use crate::curve::curve::CurveKind;
    match curve.kind() {
        CurveKind::BSpline(c) => c.is_intersector_approx(),
        CurveKind::Ellipse(c) => c.base().is_intersector_approx(),
        CurveKind::Hyperbola(c) => c.base().is_intersector_approx(),
        CurveKind::Parabola(c) => c.base().is_intersector_approx(),
        CurveKind::Line(c) => c.base_with_nurb()?.is_intersector_approx(),
        _ => Ok(false),
    }
}

/// A note [`orient_sheet_surfaces`] returns with its success. It is not a failure: the
/// caller decides whether to stop on it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OrientSheetNote {
    /// The sheet was not oriented, so its faces were walked from the given face and
    /// turned to agree with it. Upstream returns `TRUE` (status `1`) here, where an
    /// already oriented sheet returns `SM_SUCCESS`.
    Reoriented,
}

impl OrientSheetNote {
    /// The error of a caller that stops on this note, as upstream's callers stop on the
    /// status `1` (a status other than `SM_SUCCESS`): a failure of the orientation whose
    /// comparison status ([`SolidError::sm_status`]) is `1`.
    #[must_use]
    pub fn into_error(self) -> SolidError {
        match self {
            Self::Reoriented => failure(TopologyFailure::SheetReoriented),
        }
    }

    /// `result` as a caller that stops on the note takes it: `Ok` without a note, the
    /// note's error ([`OrientSheetNote::into_error`]) with one.
    ///
    /// # Errors
    ///
    /// Those of `result`, and the note's error.
    pub fn stop_on_note(result: Result<Option<Self>>) -> Result<()> {
        match result? {
            Some(note) => Err(note.into_error()),
            None => Ok(()),
        }
    }
}

/// `OrientSheetSurfaces`. `same=true` is upstream's default orientation policy. The
/// face UV swaps' edit notifications (each face's and its surface's) go through `env`.
/// `Ok(None)` for a sheet that was already oriented (after its UV swap when `same` is
/// false); [`OrientSheetNote::Reoriented`] when its faces were walked and turned.
///
/// # Errors
/// `SM_ERR` for a face not in the B-rep or a B-rep that is not a sheet; those of the
/// part-2 sheet/oriented-sheet predicates and of `SwapUV`. The UV swaps' own statuses
/// are ignored, as upstream.
pub fn orient_sheet_surfaces(
    k: &mut Kernel,
    b: &mut Brep,
    face: Option<FaceId>,
    same: bool,
    env: &mut edge::NotifyEnv<'_>,
) -> Result<Option<OrientSheetNote>> {
    let faces = brep_faces(b)?;
    let Some(face) = face.filter(|face| faces.contains(face)) else {
        return Err(failure(TopologyFailure::NotInBrep));
    };
    if !is_sheet(k, b)? {
        return Err(failure(TopologyFailure::NotASheet));
    }
    if is_oriented_sheet(k, b)? {
        if !same {
            // Status ignored upstream (SmBrep.cpp:11644).
            swap_brep_uv(k, b, env)?;
        }
        return Ok(None);
    }
    crate::geom::context::with_mark_lock(k, crate::geom::context::ALL_MARKS, |k, mark| {
        use crate::topology::topology_traverser::{Entity, Marks};
        let mut marks = Marks::default();
        if !same {
            // Status ignored upstream (SmBrep.cpp:11659).
            ignore_status(swap_face_uv(k, b, &mut marks, face, env))?;
        }
        let upward = required(
            crate::topology::face::p2::upward_faceuse(b, face)?,
            "sheet face without upward faceuse",
        )?;
        let mut pending = vec![upward];
        while let Some(fu) = pending.pop() {
            if marks.is_marked(k, Entity::Faceuse(fu), mark) {
                continue;
            }
            marks.mark(k, Entity::Faceuse(fu), mark);
            for neighbor in crate::topology::edgeuse::p1::faceuse_neighbors(b, fu, true)? {
                if marks.is_marked(k, Entity::Faceuse(neighbor), mark) {
                    continue;
                }
                let f = required(b.faceuse(neighbor)?.face, "neighbor without face")?;
                if crate::topology::face::p2::upward_faceuse(b, f)? != Some(neighbor) {
                    // Status ignored upstream (SmBrep.cpp:11690).
                    ignore_status(swap_face_uv(k, b, &mut marks, f, env))?;
                }
                pending.push(neighbor);
            }
        }
        // Upstream's final return is TRUE (1), unlike the earlier SM_SUCCESS (0).
        Ok(Some(OrientSheetNote::Reoriented))
    })?
}

/// Every face of `b`.
pub fn brep_faces(b: &Brep) -> Result<Vec<FaceId>> {
    crate::topology::brep::p1::faces(b, None)
}

/// `IsSheet()` ([`crate::topology::brep::p2::is_sheet`]).
fn is_sheet(k: &mut Kernel, b: &Brep) -> Result<bool> {
    crate::topology::brep::p2::is_sheet(k, b)
}

/// `IsOrientedSheet()` ([`crate::topology::brep::p2::is_oriented_sheet`]).
pub fn is_oriented_sheet(k: &mut Kernel, b: &Brep) -> Result<bool> {
    crate::topology::brep::p2::is_oriented_sheet(k, b)
}

/// `SwapUV()` ([`crate::topology::brep::p2::swap_uv`], which claims its own mark).
fn swap_brep_uv(k: &mut Kernel, b: &mut Brep, env: &mut edge::NotifyEnv<'_>) -> Result<()> {
    let mut marks = crate::topology::topology_traverser::Marks::default();
    crate::topology::brep::p2::swap_uv(k, b, &mut marks, env)
}

/// `sm_SwapFaceUV(pFace, SM_MT_NOMARK)`: swap without marking the face.
pub fn swap_face_uv(
    k: &Kernel,
    b: &mut Brep,
    marks: &mut crate::topology::topology_traverser::Marks,
    face: FaceId,
    env: &mut edge::NotifyEnv<'_>,
) -> Result<()> {
    crate::topology::brep::p1::swap_face_uv(
        k,
        b,
        marks,
        face,
        crate::geom::context::MarkType::NoMark,
        env,
    )
}

/// `MakeShellVertex`: `region=None` selects the infinite region.
///
/// # Errors
/// Those of part 2's `MakeShellVertexTopology` (allocation and linking), the vertex
/// point and tolerance setters and the two `ADD_TO_BREP` notifications.
pub fn make_shell_vertex(
    b: &mut Brep,
    region: Option<RegionId>,
    point: Point3,
    env: &mut edge::NotifyEnv<'_>,
) -> Result<(ShellId, VertexId)> {
    make_shell_vertex_with_context(
        None,
        b,
        region,
        point,
        &mut edge::NotifyState::from_env(env),
    )
}

/// [`make_shell_vertex`] using the actual kernel context and caller-owned stores.
/// The same incomplete topology barriers and allocation order apply.
pub fn make_shell_vertex_with_kernel_context(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    point: Point3,
    stores: &mut edge::NotificationStores<'_>,
) -> Result<(ShellId, VertexId)> {
    make_shell_vertex_with_state(
        k,
        b,
        region,
        point,
        &mut edge::NotifyState::from_kernel_stores(stores),
    )
}

pub(crate) fn make_shell_vertex_with_state(
    k: &mut Kernel,
    b: &mut Brep,
    region: Option<RegionId>,
    point: Point3,
    state: &mut edge::NotifyState<'_>,
) -> Result<(ShellId, VertexId)> {
    make_shell_vertex_with_context(Some(&mut k.context), b, region, point, state)
}

// No geometry call in this routine needs the whole kernel. The optional context
// lets the immutable-kernel legacy face constructor use this same algorithm.
pub fn make_shell_vertex_with_context(
    mut kernel_context: Option<&mut crate::geom::context::Context>,
    b: &mut Brep,
    region: Option<RegionId>,
    point: Point3,
    state: &mut edge::NotifyState<'_>,
) -> Result<(ShellId, VertexId)> {
    let region = match region {
        Some(region) => Some(region),
        // GetInfiniteRegion: the stored m_pInfiniteRegion.
        None => b.infinite_region(),
    };
    if let Some(region) = region {
        b.region(region)?;
    }
    let (shell, vertex) = state.with_context(kernel_context.as_deref_mut(), |env| {
        make_shell_vertex_topology(b, region, env)
    })?;
    register_state_entities(state, &[EntityRef::Shell(shell), EntityRef::Vertex(vertex)]);
    for vu in b.vertex(vertex)?.vertexuses.clone() {
        register_state_entities(state, &[EntityRef::Vertexuse(vu)]);
    }
    state.with_context(kernel_context.as_deref_mut(), |env| {
        ignore_status(set_vertex_point(b, vertex, point, env))
    })?;
    vertex::set_tolerance(b, vertex, b.tolerance(), true, true)?;
    state.with_context(kernel_context.as_deref_mut(), |env| {
        brep_notify(
            b,
            env,
            NotifyOperation::AddToBrep,
            EntityRef::Vertex(vertex),
            None,
            None,
        )
    })?;
    state.with_context(kernel_context, |env| {
        brep_notify(
            b,
            env,
            NotifyOperation::AddToBrep,
            EntityRef::Shell(shell),
            None,
            None,
        )
    })?;
    Ok((shell, vertex))
}

fn make_shell_vertex_topology(
    b: &mut Brep,
    region: Option<RegionId>,
    env: &mut edge::NotifyEnv<'_>,
) -> Result<(ShellId, VertexId)> {
    // MakeShellVertexTopology sends no notification; the caller registers the records
    let _ = env;
    crate::topology::brep::p2::make_shell_vertex_topology(b, region)
}

/// `MakeVertexLoop`: creates a vertex loop with the supplied orientation
/// (upstream's default is `OrientType::Opposite`).
///
/// # Errors
/// The face's `PRE_EDIT` notification is the first operation. It belongs to part 3,
/// and must execute before allocating/linking loop uses or emitting ADD notifications.
pub fn make_vertex_loop(
    b: &mut Brep,
    face: FaceId,
    point: Point3,
    orientation: OrientType,
    env: &mut edge::NotifyEnv<'_>,
) -> Result<(LoopId, VertexId)> {
    b.face(face)?;
    let listened = env
        .context
        .as_deref()
        .is_some_and(crate::geom::context::Context::has_notify_observers);
    let face_loops_synced = !listened && b.is_face_cache_synced(face);
    face_notify(b, face, env, NotifyOperation::PreEdit)?;
    // the caller's face as supplied: checked before any record is made, so a face without
    // face uses leaves the B-rep as it was
    let fu1 = crate::topology::face::p2::upward_faceuse(b, face)?
        .ok_or_else(|| failure(TopologyFailure::FaceWithoutUses))?;
    let fu2 = b.faceuse(fu1)?.mate.ok_or_else(|| {
        defect(
            "a face use has no mate, though the kernel makes face uses in mated pairs",
            SM_ERR_NULL_POINTER,
        )
    })?;
    let loop_ = b.add_loop_record(Loop {
        face,
        edges: Vec::new(),
        loopuse: None,
    })?;
    let lu1 = b.add_loopuse_record(Loopuse::default())?;
    let lu2 = b.add_loopuse_record(Loopuse::default())?;
    let vertex = b.add_vertex_record(Vertex::default())?;
    let vu1 = b.add_vertexuse_record(Vertexuse::default())?;
    let vu2 = b.add_vertexuse_record(Vertexuse::default())?;
    register_entities(
        env,
        &[
            EntityRef::Loop(loop_),
            EntityRef::Loopuse(lu1),
            EntityRef::Loopuse(lu2),
            EntityRef::Vertex(vertex),
            EntityRef::Vertexuse(vu1),
            EntityRef::Vertexuse(vu2),
        ],
    );
    // These are the same owning-list insertions as the existing face/edge ports:
    // append in native PostInsert order and set each child's owner.
    for vu in [vu1, vu2] {
        b.vertex_mut(vertex)?.vertexuses.push(vu);
        b.vertexuse_mut(vu)?.vertex = Some(vertex);
    }
    ignore_status(set_vertex_point(b, vertex, point, env))?;
    b.loop_mut(loop_)?.loopuse = Some(lu1);
    for (lu, mate, fu, vu) in [(lu1, lu2, fu1, vu1), (lu2, lu1, fu2, vu2)] {
        *b.loopuse_mut(lu)? = Loopuse {
            faceuse: Some(fu),
            loop_: Some(loop_),
            mate: Some(mate),
            start: LoopuseStart::Vertexuse(Some(vu)),
            orientation,
        };
        b.faceuse_mut(fu)?.loopuses.push(lu);
        b.vertexuse_mut(vu)?.owner = VertexuseOwner::Loopuse(Some(lu));
    }
    insert_brep_entity(b, EntityRef::Vertex(vertex))?;
    vertex::set_tolerance(b, vertex, b.face(face)?.tolerance, true, true)?;
    brep_notify(
        b,
        env,
        NotifyOperation::AddToBrep,
        EntityRef::Vertex(vertex),
        None,
        None,
    )?;
    brep_notify(
        b,
        env,
        NotifyOperation::AddToBrep,
        EntityRef::Loop(loop_),
        None,
        None,
    )?;
    if listened {
        face_notify(b, face, env, NotifyOperation::PostEdit)?;
    } else {
        // Not upstream (mirrors #12063): adding an isolated vertex loop does not touch
        // any other loop's vertices, curves or surface, so with no notify callback only
        // the new loop's vertex use needs the post-edit notice.
        face_notify_loops(b, face, env, NotifyOperation::PostEdit, &[loop_])?;
    }
    if face_loops_synced {
        // The new vertex loop already carries `face` and empty `edges`; no prior loop changed.
        b.face_mut(face)?.loops.push(loop_);
    } else {
        sync_face_cache(b, face)?;
    }
    b.mark_faces_cache_synced(face, None);
    Ok((loop_, vertex))
}

pub fn register_entities(env: &mut edge::NotifyEnv<'_>, entities: &[EntityRef]) {
    register_state_entities(&mut edge::NotifyState::from_env(env), entities);
}

fn register_state_entities(state: &mut edge::NotifyState<'_>, entities: &[EntityRef]) {
    for &entity in entities {
        state.records.or_default((state.key_of)(entity).key);
    }
}

fn set_vertex_point(
    b: &mut Brep,
    v: VertexId,
    point: Point3,
    env: &mut edge::NotifyEnv<'_>,
) -> Result<()> {
    vertex::set_point(
        b,
        v,
        point,
        env.records,
        env.attributes,
        env.context.as_deref_mut(),
        (env.key_of)(EntityRef::Vertex(v)),
        &|vu| (env.key_of)(EntityRef::Vertexuse(vu)),
    )
}

/// `m_p{Face,Edge,Vertex}ListHead->PostInsert`: appends to the owning list. Part 1's
/// `add_*_record` already appended the record at allocation, and no record of the
/// same kind is allocated in between, so the list order is native; this checks it.
pub fn insert_brep_entity(b: &mut Brep, entity: EntityRef) -> Result<()> {
    let listed = match entity {
        EntityRef::Face(f) => b.face_list().last() == Some(&f),
        EntityRef::Edge(e) => b.edge_list().last() == Some(&e),
        EntityRef::Vertex(v) => b.vertex_list().last() == Some(&v),
        _ => false,
    };
    if listed {
        Ok(())
    } else {
        Err(SolidError::invalid_input(
            OP,
            "new topology record is not last on its owning list",
        ))
    }
}

pub fn brep_notify(
    b: &mut Brep,
    env: &mut edge::NotifyEnv<'_>,
    operation: NotifyOperation,
    object: EntityRef,
    other: Option<EntityRef>,
    geometry: Option<crate::geom::object::ObjectRef>,
) -> Result<()> {
    let object = (env.key_of)(object);
    let other = other.map(env.key_of);
    let data = match operation {
        NotifyOperation::AddToBrep => [Some(object), Some(brep_ref(b)), geometry],
        NotifyOperation::SplitInBrep => [Some(object), Some(object), other],
        NotifyOperation::TrimNoSplitInBrep => [Some(object), other, None],
        _ => {
            return Err(SolidError::invalid_input(
                OP,
                "unsupported construction notification",
            ))
        }
    };
    ignore_status(brep_notify_call(b, env, operation, data))
}

fn brep_notify_call(
    b: &mut Brep,
    env: &mut edge::NotifyEnv<'_>,
    operation: NotifyOperation,
    data: [Option<crate::geom::object::ObjectRef>; 3],
) -> Result<()> {
    // no B-rep cache is held by the caller (`brep::p2::notify` with no cache slot)
    let data = data.map(|d| d.map(crate::topology::brep::p2::NotifyArg::Object));
    crate::topology::brep::p2::notify(b, env, None, operation, data)
}

pub fn face_notify(
    b: &mut Brep,
    face: FaceId,
    env: &mut edge::NotifyEnv<'_>,
    operation: NotifyOperation,
) -> Result<()> {
    let data = [
        Some((env.key_of)(EntityRef::Face(face))),
        Some(brep_ref(b)),
        None,
    ];
    ignore_status(face_notify_call(b, face, env, operation, data))
}

fn face_notify_loops(
    b: &mut Brep,
    face: FaceId,
    env: &mut edge::NotifyEnv<'_>,
    operation: NotifyOperation,
    loops: &[LoopId],
) -> Result<()> {
    let data = [
        Some((env.key_of)(EntityRef::Face(face))),
        Some(brep_ref(b)),
        None,
    ];
    ignore_status(crate::topology::face::p3::notify_loops(
        b,
        face,
        env,
        None,
        operation,
        data,
        Some(loops),
    ))
}

fn face_notify_call(
    b: &mut Brep,
    face: FaceId,
    env: &mut edge::NotifyEnv<'_>,
    operation: NotifyOperation,
    data: [Option<crate::geom::object::ObjectRef>; 3],
) -> Result<()> {
    crate::topology::face::p3::notify(b, face, env, None, operation, data)
}

pub fn required<T>(v: Option<T>, reason: &'static str) -> Result<T> {
    v.ok_or_else(|| SolidError::invalid_input(OP, reason))
}

pub fn brep_ref(b: &Brep) -> crate::geom::object::ObjectRef {
    crate::geom::object::ObjectRef {
        key: b.key(),
        type_code: 16011,
    }
}

pub fn set_curve_owner(
    b: &mut Brep,
    edge_id: EdgeId,
    env: &mut edge::NotifyEnv<'_>,
    curve_ref: crate::geom::object::ObjectRef,
) -> Result<()> {
    let owner = (env.key_of)(EntityRef::Edge(edge_id));
    let curve = required(b.edge_mut(edge_id)?.curve.as_mut(), "edge without curve")?;
    let (_, change) = curve.set_owner(Some(owner), None);
    b.set_geometry_owner_key(EntityRef::Edge(edge_id), Some(owner));
    if let Some(change) = change {
        ignore_status(crate::geom::a_object::notify(
            env.attributes,
            env.context.as_deref_mut(),
            NotifyOperation::ChangeOwner,
            curve_ref,
            change.new_owner,
            change.new_owner_brep,
            change.old_owner,
        ))?;
    }
    Ok(())
}

#[derive(Clone, Copy)]
pub struct SplitUvInput {
    original: crate::topology::EdgeuseId,
    new: crate::topology::EdgeuseId,
    point: Point3,
    parameter: f64,
    scaled_zero: f64,
    orientation: OrientType,
    for_tessellation: bool,
}

/// `sm_MakeVertexSplitUVTrimCurve` for one original edge use and its new piece.
///
/// (not upstream, which ignores the status and keeps whatever the failed split left) A
/// split of the UV trim curve that fails drops the trim curves of both uses, as the split
/// itself does where the split point is off the trim curve: a UV trim curve is the edge
/// use's lazy cache of its 3D curve on the face, rebuilt when next asked for. The edge's
/// split has already rewired the edge uses here, so returning the error would leave them
/// on an edge the B-rep never takes in (review of #16956), and keeping the failed
/// split's curve would leave the original use's trim spanning the whole edge it had.
/// Unported dependencies, cancellations and preparation requests still propagate.
fn split_uv_trim(k: &Kernel, b: &mut Brep, input: SplitUvInput) -> Result<()> {
    let SplitUvInput {
        original,
        new,
        point,
        parameter,
        scaled_zero,
        orientation,
        for_tessellation,
    } = input;
    let split = crate::topology::brep::p1::make_vertex_split_uv_trim_curve(
        k,
        b,
        original,
        new,
        point,
        parameter,
        scaled_zero,
        orientation,
        for_tessellation,
    );
    // `error::ignored`, not `native_failure`, on purpose: the edge split must
    // complete even when a trim split fails.
    if crate::error::ignored(split)?.is_none() {
        for eu in [original, new] {
            crate::error::ignored(crate::topology::edgeuse::p1::set_uv_trim_curve(
                b,
                eu,
                crate::topology::edgeuse::p1::UvTrimCurveArg::Null,
                0.0,
                true,
                None,
            ))?;
        }
    }
    Ok(())
}

/// `MakeVertexSplitEdge`: preserve the scaled parameter boundary, the two-stage
/// length tests (2 and 10 samples), start-before-end precedence, and the nearby
/// endpoint returned together with `SM_ERR`.
///
/// The editing state is the B-rep's `m_bEditingEnabled` ([`Brep::editing_enabled`]):
/// false from the constructor, set by editing scopes. Ordinary no-split results are
/// successful Rust returns whose [`SplitEdgeOutput::split`] is false (upstream's
/// `SM_ERR`); this preserves outputs that C++ callers consume despite that status.
/// Dependency/invalid-graph errors remain `Err`.
///
/// # Errors
/// Invalid graph; evaluator errors; face notifications or the
/// unported UV-split helper reached by an interior split.
pub fn make_vertex_split_edge(
    k: &mut Kernel,
    b: &mut Brep,
    edge_id: EdgeId,
    parameter: f64,
    env: &mut edge::NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> crate::geom::object::ObjectRef,
) -> Result<SplitEdgeOutput> {
    make_vertex_split_edge_with_state(
        k,
        b,
        edge_id,
        parameter,
        &mut edge::NotifyState::from_env(env),
        curve_ref,
    )
}

/// [`make_vertex_split_edge`] notifying through the actual kernel context.
/// `stores` supplies real topology/attribute records; `curve_ref` identifies each
/// edge's curve, including the newly allocated edge. Refusal and errors retain the
/// same outputs and partial edits as the legacy entrypoint.
pub fn make_vertex_split_edge_with_kernel_context(
    k: &mut Kernel,
    b: &mut Brep,
    edge_id: EdgeId,
    parameter: f64,
    stores: &mut edge::NotificationStores<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> crate::geom::object::ObjectRef,
) -> Result<SplitEdgeOutput> {
    make_vertex_split_edge_with_state(
        k,
        b,
        edge_id,
        parameter,
        &mut edge::NotifyState::from_kernel_stores(stores),
        curve_ref,
    )
}

/// `make_vertex_split_edge` reporting to the notification state the caller holds.
pub fn make_vertex_split_edge_with_state(
    k: &mut Kernel,
    b: &mut Brep,
    edge_id: EdgeId,
    parameter: f64,
    state: &mut edge::NotifyState<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> crate::geom::object::ObjectRef,
) -> Result<SplitEdgeOutput> {
    make_vertex_split_edge_with_identity(k, b, edge_id, parameter, state, &|e, kind| {
        Ok(curve_ref(e, kind))
    })
}

/// The same native split with a caller identity resolver that can refuse an
/// unregistered newly allocated curve. Partial topology and notifications remain
/// visible on an identity error, just as on downstream constructor errors.
pub(crate) fn make_vertex_split_edge_with_identity(
    k: &mut Kernel,
    b: &mut Brep,
    edge_id: EdgeId,
    parameter: f64,
    state: &mut edge::NotifyState<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> Result<crate::geom::object::ObjectRef>,
) -> Result<SplitEdgeOutput> {
    make_vertex_split_edge_with_curve_identity_state(
        k,
        b,
        edge_id,
        parameter,
        state,
        CurveIdentity::Checked(curve_ref),
    )
}

/// Split with an actual-curve issuer at Copy/SetCurve, retaining the native prefix.
/// # Errors
/// The original split/notification errors or checked identity issuance errors.
pub fn make_vertex_split_edge_with_curve_identity(
    k: &mut Kernel,
    b: &mut Brep,
    edge_id: EdgeId,
    parameter: f64,
    env: &mut edge::NotifyEnv<'_>,
    curve_identity: CurveIdentity<'_>,
) -> Result<SplitEdgeOutput> {
    make_vertex_split_edge_with_curve_identity_state(
        k,
        b,
        edge_id,
        parameter,
        &mut edge::NotifyState::from_env(env),
        curve_identity,
    )
}

/// Split through the actual kernel context with checked curve identity issuance.
/// # Errors
/// Original split errors or identity issuance failure after the retained prefix.
pub fn make_vertex_split_edge_with_kernel_curve_identity(
    k: &mut Kernel,
    b: &mut Brep,
    edge_id: EdgeId,
    parameter: f64,
    stores: &mut edge::NotificationStores<'_>,
    curve_identity: CurveIdentity<'_>,
) -> Result<SplitEdgeOutput> {
    make_vertex_split_edge_with_curve_identity_state(
        k,
        b,
        edge_id,
        parameter,
        &mut edge::NotifyState::from_kernel_stores(stores),
        curve_identity,
    )
}

pub fn make_vertex_split_edge_with_curve_identity_state(
    k: &mut Kernel,
    b: &mut Brep,
    edge_id: EdgeId,
    parameter: f64,
    state: &mut edge::NotifyState<'_>,
    curve_identity: CurveIdentity<'_>,
) -> Result<SplitEdgeOutput> {
    let out = SplitEdgeOutput::default();
    if !b.editing_enabled() {
        return Ok(out);
    }
    state.with_doing_boolean(k, |k, state| {
        let scaled_zero = EFF_ZERO_PARAM * (1.0 + parameter.abs());
        let interval = b.edge(edge_id)?.interval;
        if !interval.contains_value(parameter, scaled_zero) {
            return Ok(out);
        }
        // A split strictly inside the interval (beyond the curve's trim knot-snap floor)
        // may lie within `EFF_ZERO_PARAM` (1e-8) of an end while sitting many tolerances
        // away in 3D on a large edge parameterised on `[0, 1]` (e.g. a 2e-5 split on an
        // R = 38_000 torus seam is at `t = 8.4e-11`). Check 3D arc length against the end
        // vertex's tolerance before collapsing onto the end vertex; keep the parameter-zero
        // snap when the end vertex carries no positive tolerance. Curves whose trim
        // delegates to a 2D curve (such as `CrvOnSurf`) still use the 2D `100 * scaled_zero`
        // snap band, so gate them at that band so both split pieces meet at the new vertex.
        let has_3d_trim_floor = matches!(
            b.edge(edge_id)?.curve.as_ref().map(Curve::kind),
            Some(
                crate::curve::curve::CurveKind::BSpline(_)
                    | crate::curve::curve::CurveKind::Ellipse(_)
                    | crate::curve::curve::CurveKind::Hyperbola(_)
                    | crate::curve::curve::CurveKind::Parabola(_)
                    | crate::curve::curve::CurveKind::Line(_)
            )
        );
        let min_param_gap = if has_3d_trim_floor {
            crate::geom::tol::scaled_zero2(&interval.min(), &interval.max())
                .max(crate::math::EFF_ZERO * (1.0 + parameter.abs()))
        } else {
            100.0 * crate::math::EFF_ZERO * (1.0 + parameter.abs())
        };
        let mut near_start = parameter < interval.min() + min_param_gap;
        let mut near_end = parameter > interval.max() - min_param_gap;
        if !near_start && !near_end {
            let start_ivl = Extent1d::from_min_max(interval.min(), parameter);
            let end_ivl = Extent1d::from_min_max(parameter, interval.max());
            let curve = required(b.edge(edge_id)?.curve.as_ref(), "split edge has no curve")?;
            let dist_to_start = curve.approximate_length(k, &start_ivl, 2, false)?.0;
            let dist_to_end = curve.approximate_length(k, &end_ivl, 2, false)?.0;
            let start = required(
                edge::start_vertex(b, edge_id)?,
                "split edge has no start vertex",
            )?;
            let end = required(
                edge::other_vertex(b, edge_id, Some(start))?,
                "split edge has no end vertex",
            )?;
            let start_tol = b.vertex(start)?.tolerance;
            let end_tol = b.vertex(end)?.tolerance;
            let param_near_start = parameter < interval.min() + scaled_zero;
            let param_near_end = parameter > interval.max() - scaled_zero;
            if (start_tol <= crate::math::EFF_ZERO && param_near_start)
                || (dist_to_start < start_tol
                    && curve.approximate_length(k, &start_ivl, 10, false)?.0 < start_tol)
            {
                near_start = true;
            }
            if (end_tol <= crate::math::EFF_ZERO && param_near_end)
                || (dist_to_end < end_tol
                    && curve.approximate_length(k, &end_ivl, 10, false)?.0 < end_tol)
            {
                near_end = true;
            }
            if near_start && !param_near_start {
                vertex::set_exact(b, start, false)?;
            }
            if near_end && !param_near_end {
                vertex::set_exact(b, end, false)?;
            }
        }
        if near_start {
            return Ok(SplitEdgeOutput {
                vertex: edge::start_vertex(b, edge_id)?,
                ..out
            });
        }
        if near_end {
            return Ok(SplitEdgeOutput {
                vertex: edge::end_vertex(b, edge_id)?,
                ..out
            });
        }

        let edge_ref = (state.key_of)(EntityRef::Edge(edge_id));
        state.with_env(k, |env| {
            ignore_status(edge::notify(
                b,
                edge_id,
                env,
                NotifyOperation::PreEdit,
                [Some(edge_ref), Some(brep_ref(b)), None],
            ))
        })?;
        for face in edge::faces(b, edge_id, None)? {
            state.with_env(k, |env| face_notify(b, face, env, NotifyOperation::PreEdit))?;
            b.face(face)?;
        }
        let start = required(edge::start_vertex(b, edge_id)?, "split edge without start")?;
        let end = required(edge::end_vertex(b, edge_id)?, "split edge without end")?;
        let new_edge = b.add_edge_record(crate::topology::Edge {
            vertices: [start, end],
            edgeuses: Vec::new(),
            interval: Extent1d::new(),
            tolerance: 0.0,
            curve: None,
        })?;
        let new_vertex = b.add_vertex_record(Vertex::default())?;
        register_state_entities(
            state,
            &[EntityRef::Edge(new_edge), EntityRef::Vertex(new_vertex)],
        );
        // `SER(sIvl1.SetMinMax(..))`, `SER(sIvl2.SetMinMax(..))` (fork 60a8a51): a split
        // parameter outside the edge's interval fails here instead of being swapped in
        interval.clone().set_min_max(interval.min(), parameter)?;
        interval.clone().set_min_max(parameter, interval.max())?;
        let mut ivl1 = Extent1d::from_min_max(interval.min(), parameter);
        let mut ivl2 = Extent1d::from_min_max(parameter, interval.max());
        let primary = required(
            edge::primary_edgeuse(b, edge_id)?,
            "split edge without primary use",
        )?;
        let same = b.edgeuse(primary)?.orientation == OrientType::Same;
        let lower = (state.key_of)(EntityRef::Edge(if same { edge_id } else { new_edge }));
        let upper = (state.key_of)(EntityRef::Edge(if same { new_edge } else { edge_id }));
        state.with_env(k, |env| {
            crate::geom::object::report_boundary_edit(
                env.context.as_deref_mut(),
                crate::geom::object::BoundaryEdit::BeginSplit {
                    parent: edge_ref,
                    lower,
                    upper,
                    bounds: [interval.min(), interval.max()],
                    at: parameter,
                },
            );
            Ok(())
        })?;
        edge::set_interval(b, edge_id, if same { &ivl1 } else { &ivl2 })?;
        edge::set_interval(b, new_edge, if same { &ivl2 } else { &ivl1 })?;
        let lower_source;
        let upper_source;
        let record_sources;
        let (mut copied, copy_source) = {
            let source = required(b.edge(edge_id)?.curve.as_ref(), "split edge without curve")?;
            let work = source.source_domain_observation_work();
            record_sources = state.with_env(k, |env| {
                Ok(work.is_some_and(|work| {
                    crate::geom::object::reserve_boundary_source_work(
                        env.context.as_deref_mut(),
                        work,
                    )
                }))
            })?;
            if record_sources {
                source.copy_with_source(k)?
            } else {
                (
                    source.copy(k)?,
                    crate::nurbs::b_spline_curve_n_lib::CopySourceOutcome::Uncertified,
                )
            }
        };
        let old_curve_ref = state.with_env(k, |env| {
            let curve = required(
                b.edge_mut(edge_id)?.curve.as_mut(),
                "split edge without curve",
            )?;
            curve_identity.resolve(edge_id, curve, env)
        })?;
        let new_curve_ref =
            state.with_env(k, |env| curve_identity.resolve(new_edge, &mut copied, env))?;
        state.with_env(k, |env| {
            ignore_status(edge::set_curve(
                b,
                new_edge,
                Some(copied),
                edge::SetCurveOptions {
                    delete_old_curve: false,
                    ..edge::SetCurveOptions::default()
                },
                env,
                [Some(new_curve_ref), None],
            ))
        })?;
        state.with_env(k, |env| set_curve_owner(b, new_edge, env, new_curve_ref))?;
        state.with_env(k, |env| {
            ignore_status(crate::geom::a_object::notify(
                env.attributes,
                env.context.as_deref_mut(),
                NotifyOperation::Split,
                old_curve_ref,
                Some(old_curve_ref),
                Some(new_curve_ref),
                Some(edge_ref),
            ))
        })?;
        let split_parameter;
        if same {
            let curve = required(
                b.edge_mut(edge_id)?.curve.as_mut(),
                "split edge without curve",
            )?;
            lower_source = if record_sources {
                curve.trim_with_source(
                    k,
                    &mut ivl1,
                    crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                )?
            } else {
                curve.trim(
                    k,
                    &mut ivl1,
                    crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                )?;
                crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome::Uncertified
            };
            split_parameter = ivl1.max();
            let curve = required(
                b.edge_mut(new_edge)?.curve.as_mut(),
                "new split edge without curve",
            )?;
            upper_source = if record_sources {
                curve.trim_with_source(
                    k,
                    &mut ivl2,
                    crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                )?
            } else {
                curve.trim(
                    k,
                    &mut ivl2,
                    crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                )?;
                crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome::Uncertified
            };
            edge::set_interval(b, edge_id, &ivl1)?;
            edge::set_interval(b, new_edge, &ivl2)?;
        } else {
            let curve = required(
                b.edge_mut(edge_id)?.curve.as_mut(),
                "split edge without curve",
            )?;
            upper_source = if record_sources {
                curve.trim_with_source(
                    k,
                    &mut ivl2,
                    crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                )?
            } else {
                curve.trim(
                    k,
                    &mut ivl2,
                    crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                )?;
                crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome::Uncertified
            };
            split_parameter = ivl2.min();
            let curve = required(
                b.edge_mut(new_edge)?.curve.as_mut(),
                "new split edge without curve",
            )?;
            lower_source = if record_sources {
                curve.trim_with_source(
                    k,
                    &mut ivl1,
                    crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                )?
            } else {
                curve.trim(
                    k,
                    &mut ivl1,
                    crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
                )?;
                crate::nurbs::b_spline_curve_n_lib::TrimSourceOutcome::Uncertified
            };
            edge::set_interval(b, edge_id, &ivl2)?;
            edge::set_interval(b, new_edge, &ivl1)?;
        }
        let point = required(b.edge(edge_id)?.curve.as_ref(), "split edge without curve")?
            .evaluate_point(k, split_parameter)?;
        state.with_env(k, |env| {
            ignore_status(set_vertex_point(b, new_vertex, point, env))
        })?;
        let original_uses = edge::edgeuses(b, edge_id, None, None)?;
        if original_uses.len() % 2 != 0 {
            return Err(SolidError::invalid_input(
                OP,
                "split edge has an incomplete mated pair",
            ));
        }
        let mut new_uses = Vec::new();
        let mut new_vertexuses = Vec::new();
        for _ in &original_uses {
            let eu = b.add_edgeuse_record(crate::topology::Edgeuse {
                edge: Some(new_edge),
                ..crate::topology::Edgeuse::default()
            })?;
            b.edge_mut(new_edge)?.edgeuses.push(eu);
            new_uses.push(eu);
            let vu = b.add_vertexuse_record(Vertexuse {
                vertex: Some(new_vertex),
                ..Vertexuse::default()
            })?;
            b.vertex_mut(new_vertex)?.vertexuses.push(vu);
            register_state_entities(state, &[EntityRef::Edgeuse(eu), EntityRef::Vertexuse(vu)]);
            new_vertexuses.push(vu);
        }
        for ((old_pair, new_pair), vu_pair) in original_uses
            .chunks_exact(2)
            .zip(new_uses.chunks_exact(2))
            .zip(new_vertexuses.chunks_exact(2))
        {
            let (&old1, &old2) = (
                required(old_pair.first(), "missing original pair")?,
                required(old_pair.get(1), "missing original mate")?,
            );
            let (&new1, &new2) = (
                required(new_pair.first(), "missing new pair")?,
                required(new_pair.get(1), "missing new mate")?,
            );
            let (&vu1, &vu2) = (
                required(vu_pair.first(), "missing split vertexuse")?,
                required(vu_pair.get(1), "missing split mate vertexuse")?,
            );
            let original1 = b.edgeuse(old1)?.clone();
            let original2 = b.edgeuse(old2)?.clone();
            let first = b.edgeuse_mut(new1)?;
            first.owner = original1.owner;
            first.vertexuse = Some(vu1);
            first.orientation = original1.orientation;
            b.vertexuse_mut(vu1)?.owner = VertexuseOwner::Edgeuse(Some(new1));
            if matches!(original1.owner, crate::topology::EdgeuseOwner::Loopuse(_)) {
                b.edgeuse_mut(new1)?.ccw = original1.ccw;
                if let Some(ccw) = original1.ccw {
                    b.edgeuse_mut(ccw)?.cw = Some(new1);
                }
                b.edgeuse_mut(old1)?.ccw = Some(new1);
                b.edgeuse_mut(new1)?.cw = Some(old1);
            }
            let old_vu = required(original2.vertexuse, "original mate without vertexuse")?;
            let second = b.edgeuse_mut(new2)?;
            second.owner = original2.owner;
            second.vertexuse = Some(old_vu);
            second.orientation = original2.orientation;
            b.vertexuse_mut(old_vu)?.owner = VertexuseOwner::Edgeuse(Some(new2));
            b.edgeuse_mut(old2)?.vertexuse = Some(vu2);
            b.vertexuse_mut(vu2)?.owner = VertexuseOwner::Edgeuse(Some(old2));
            if matches!(original2.owner, crate::topology::EdgeuseOwner::Loopuse(_)) {
                // Read the CURRENT CW link: the first insertion can have changed it.
                let cw = b.edgeuse(old2)?.cw;
                b.edgeuse_mut(new2)?.cw = cw;
                if let Some(cw) = cw {
                    b.edgeuse_mut(cw)?.ccw = Some(new2);
                }
                b.edgeuse_mut(old2)?.cw = Some(new2);
                b.edgeuse_mut(new2)?.ccw = Some(old2);
            }
        }
        let for_tessellation = state
            .attributes
            .find_attribute(b.key(), crate::geom::attribute::ids::TESSELLATING)
            .is_some();
        for (old_pair, new_pair) in original_uses.chunks_exact(2).zip(new_uses.chunks_exact(2)) {
            let old1 = *required(old_pair.first(), "missing original pair")?;
            let orientation = b.edgeuse(old1)?.orientation;
            for (&old, &new) in old_pair.iter().zip(new_pair) {
                split_uv_trim(
                    k,
                    b,
                    SplitUvInput {
                        original: old,
                        new,
                        point,
                        parameter: split_parameter,
                        scaled_zero: 100.0 * crate::math::EFF_ZERO * (1.0 + split_parameter.abs()),
                        orientation,
                        for_tessellation,
                    },
                )?;
            }
        }
        let tolerance = b.edge(edge_id)?.tolerance;
        ignore_status(edge::set_tolerance(b, new_edge, tolerance, true, true))?;
        ignore_status(vertex::set_tolerance(b, new_vertex, tolerance, true, true))?;
        carry_trim_cover_raise(b, edge_id, new_edge, new_vertex)?;
        insert_brep_entity(b, EntityRef::Edge(new_edge))?;
        insert_brep_entity(b, EntityRef::Vertex(new_vertex))?;
        state.with_env(k, |env| {
            brep_notify(
                b,
                env,
                NotifyOperation::AddToBrep,
                EntityRef::Vertex(new_vertex),
                None,
                None,
            )
        })?;
        state.with_env(k, |env| {
            brep_notify(
                b,
                env,
                NotifyOperation::SplitInBrep,
                EntityRef::Edge(edge_id),
                Some(EntityRef::Edge(new_edge)),
                None,
            )
        })?;
        sync_edge_cache(b, edge_id)?;
        sync_edge_cache(b, new_edge)?;
        state.with_env(k, |env| {
            crate::geom::object::report_boundary_edit(
                env.context.as_deref_mut(),
                crate::geom::object::BoundaryEdit::CommitSplit {
                    parent: edge_ref,
                    copy_source,
                    lower_source,
                    upper_source,
                },
            );
            Ok(())
        })?;
        Ok(SplitEdgeOutput {
            split: true,
            edges: Some([edge_id, new_edge]),
            vertex: Some(new_vertex),
        })
    })
}

/// (not upstream) The split `edge`'s cover raise ([`crate::topology::TrimCoverRaises`]) goes to
/// its new piece and vertex while each holds the raised tolerance, so fits along them match.
fn carry_trim_cover_raise(
    b: &mut Brep,
    edge: EdgeId,
    new_edge: EdgeId,
    new_vertex: VertexId,
) -> Result<()> {
    let Some(&(before, after)) = b.trim_cover_raises().edges.get(&edge) else {
        return Ok(());
    };
    if b.edge(edge)?.tolerance.to_bits() != after.to_bits() {
        return Ok(());
    }
    let mut record = b.trim_cover_raises().clone();
    if b.edge(new_edge)?.tolerance.to_bits() == after.to_bits() {
        record.edges.insert(new_edge, (before, after));
    }
    if b.vertex(new_vertex)?.tolerance.to_bits() == after.to_bits() {
        record.vertices.insert(new_vertex, (before, after));
    }
    b.set_trim_cover_raises(record);
    Ok(())
}

/// Inputs for `MakeEdgeInFaceWithVU`. Optional geometry is owned, as the native
/// operation consumes its optional trim and drop-failure record.
#[derive(Debug, Clone)]
pub struct EdgeInFaceInput {
    /// Initial target face; a shared VU face may replace it upstream.
    pub face: Option<FaceId>,
    /// Start and end VUs; null is a defined ordinary error.
    pub vertices: [Option<VertexuseId>; 2],
    /// Required 3D curve.
    pub curve: Option<Curve>,
    /// Optional UV trim curve.
    pub uv_trim: Option<Curve>,
    /// Optional state consumed with the UV trim.
    pub drop_fail:
        Option<Box<crate::surface::surface::p2::DropCurveFail<crate::topology::ObjectHandle>>>,
    /// Parameter interval of the 3D curve.
    pub interval: Extent1d,
    /// Direction of the new edge relative to its curve.
    pub orientation: OrientType,
    /// Converted `SmZoneTol3d` used for the curve.
    pub curve_zone_tol_3d: f64,
}

/// The edge created by `MakeEdgeInFaceWithVU`, and the optional split loop/face.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EdgeInFaceOutput {
    /// Newly created manifold edge.
    pub edge: EdgeId,
    /// Newly created loop when both vertices belong to the same loop.
    pub loop_: Option<LoopId>,
    /// Newly created face when insertion splits the original face.
    pub face: Option<FaceId>,
}

/// The farthest any edge's curve end at `v` lies from `v`'s point (0 with none): per
/// edge at `v`, its curve at its interval's start when `v` is its start vertex and at its
/// interval's end when `v` is its end vertex (both for a closed edge). An edge without a
/// curve or without a resolvable start and end vertex has no end to measure.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling `v`; those of evaluating a curve. An edge at
/// `v` whose start and end vertices cannot be resolved is skipped, not an error.
pub fn farthest_end_gap(k: &Kernel, b: &Brep, v: VertexId) -> Result<f64> {
    let p = vertex::point(b, v)?;
    let mut worst: f64 = 0.0;
    for e in vertex::edges(b, v, None)? {
        let Ok((start, end)) = edge::start_end_vertices(b, e) else {
            continue;
        };
        let record = b.edge(e)?;
        let Some(curve) = record.curve.as_ref() else {
            continue;
        };
        // A tangent field evaluates to a direction, not a position on the edge.
        if matches!(
            curve.kind(),
            crate::curve::curve::CurveKind::TangentField(_)
        ) {
            continue;
        }
        let interval = edge::interval(b, e)?;
        for (at_v, t) in [(start, interval.min()), (end, interval.max())] {
            if at_v == Some(v) {
                let gap = curve.evaluate_point(k, t)?.distance(p);
                if gap > worst {
                    worst = gap;
                }
            }
        }
    }
    Ok(worst)
}

#[derive(Clone, Copy)]
pub struct VertexSectorInput<'a> {
    pub face: FaceId,
    pub vertex: VertexId,
    pub curve: &'a Curve,
    pub uv_trim: Option<&'a Curve>,
    pub parameter: f64,
    pub other_parameter: f64,
    pub orientation: OrientType,
    pub tolerance: f64,
    pub validate_sector: bool,
}

/// `pFace->FindVertexSector(pVertex, *pCurve, pUVTrim, dT, dTOther, eOrient, tol,
/// bValidateSector, rpVU, ..)` (unit `topology.face_p4`; `bUVSpaceOkay` at its default
/// `TRUE`; the possible-problem outputs are unused): the vertex use of the sector.
pub fn find_vertex_sector(
    k: &Kernel,
    b: &mut Brep,
    input: VertexSectorInput<'_>,
) -> Result<Option<VertexuseId>> {
    let VertexSectorInput {
        face,
        vertex,
        curve,
        uv_trim,
        parameter,
        other_parameter,
        orientation,
        tolerance,
        validate_sector,
    } = input;
    let sector = crate::topology::face::p4::find_vertex_sector(
        k,
        b,
        face,
        crate::topology::face::p4::FindVertexSectorArgs {
            vertex,
            curve,
            uv_curve: uv_trim,
            param_at_vertex: parameter,
            param_ivl_end: other_parameter,
            orientation,
            zone_tol_3d: tolerance,
            validate_sector,
            uv_space_okay: true,
        },
    )?;
    Ok(sector.vertexuse)
}

pub fn remove_old_loop_vertices(b: &mut Brep, vu: VertexuseId) -> Result<()> {
    crate::topology::brep::p1::rm_and_del_old_loop_vertices(b, vu)
}

/// Not upstream (WR-450, #18923): drops the UV trim of every edge use of `face`'s loops
/// whose certified box over its edge's interval ([`crate::curve::curve::Curve::certified_bounding_box`],
/// which holds every point of the trim there) leaves `domain`, the natural domain of the surface
/// `face`'s surface was copied from as an analytic of another kind. The copy keeps that
/// surface's parameterisation on `domain` only (the copy check's grid); outside it the
/// two differ (a cone clamps where a B-spline extrapolates), so such a trim is no longer
/// on its edge. A dropped trim is the lazy cache of the edge's curve on the face, made
/// again when next asked for; a trim with no certified box is dropped as well.
///
/// # Errors
///
/// Those of the topology walk and of dropping a trim.
pub fn drop_trims_off_domain(
    k: &Kernel,
    b: &mut Brep,
    face: FaceId,
    domain: &crate::geom::extent2d::Extent2d,
) -> Result<()> {
    let Some(fu) = crate::topology::face::p2::upward_faceuse(b, face)? else {
        return Ok(());
    };
    let mate = b.faceuse(fu)?.mate;
    for fu in std::iter::once(fu).chain(mate) {
        for eu in crate::topology::edgeuse::p1::faceuse_edgeuses(b, fu, false, None)? {
            let record = b.edgeuse(eu)?;
            let (Some(trim), Some(edge)) = (record.uv_trim_curve.as_ref(), record.edge) else {
                continue;
            };
            let interval = b.edge(edge)?.interval;
            let inside = crate::error::ignored(trim.certified_bounding_box(k, &interval))?
                .flatten()
                .is_some_and(|uv| {
                    uv.is_defined()
                        && uv.min_at(0) >= domain.min().x
                        && uv.max_at(0) <= domain.max().x
                        && uv.min_at(1) >= domain.min().y
                        && uv.max_at(1) <= domain.max().y
                });
            if !inside {
                crate::topology::edgeuse::p1::set_uv_trim_curve(
                    b,
                    eu,
                    crate::topology::edgeuse::p1::UvTrimCurveArg::Null,
                    0.0,
                    true,
                    None,
                )?;
            }
        }
    }
    Ok(())
}

/// `seam` (from `IsDomainBoundary` on `domain`, the face surface's natural domain) where
/// the face's surface is closed across that boundary (`IsClosed` in its direction), else
/// [`SurfParamType::Neither`]: only a closed direction has another side to carry the
/// second edge use's trim to (WR-361; upstream takes any boundary for a seam).
pub fn seam_if_closed(
    k: &Kernel,
    b: &Brep,
    face: FaceId,
    domain: &crate::geom::extent2d::Extent2d,
    seam: SurfParamType,
) -> Result<SurfParamType> {
    let direction = match seam {
        SurfParamType::UMin | SurfParamType::UMax => SurfParamType::U,
        SurfParamType::VMin | SurfParamType::VMax => SurfParamType::V,
        _ => return Ok(seam),
    };
    let surface = required(b.face(face)?.surface.as_ref(), "face without surface")?;
    let (closed, _) = surface.is_closed(k, domain, direction, None, false)?;
    Ok(if closed { seam } else { SurfParamType::Neither })
}

/// `sm_RedistributeSeamUVTrimCurves(pNewE, pUVTrimCurve, ..)`: the supplied trim
/// curve is now owned by `original_trim_owner`; the callee only tests it for null.
/// Its swapped/unswapped result is unused upstream.
pub fn redistribute_seam_trims(
    k: &Kernel,
    b: &mut Brep,
    edge: EdgeId,
    original_trim_owner: Option<crate::topology::EdgeuseId>,
    seam: SurfParamType,
    domain: &crate::geom::extent2d::Extent2d,
) -> Result<()> {
    let trim = match original_trim_owner {
        Some(owner) => Some(required(
            b.edgeuse(owner)?.uv_trim_curve.clone(),
            "supplied UV trim curve without owner",
        )?),
        None => None,
    };
    crate::topology::brep::p1::redistribute_seam_uv_trim_curves(
        k,
        b,
        edge,
        trim.as_ref(),
        seam,
        domain,
    )
    .map(|_| ())
}

pub fn set_face_tolerance(
    b: &mut Brep,
    face: FaceId,
    tolerance: f64,
    update_only_if_larger: bool,
    cascade_to_boundaries: bool,
) -> Result<()> {
    crate::topology::face::p3::set_tolerance(
        b,
        face,
        tolerance,
        update_only_if_larger,
        cascade_to_boundaries,
    )
}

pub fn compute_loop_orientation(
    k: &Kernel,
    b: &mut Brep,
    face: FaceId,
    loop_: LoopId,
    uv_bounds: Option<&mut crate::geom::extent2d::Extent2d>,
    do_3d_loop_computation: bool,
) -> Result<OrientType> {
    crate::topology::face::p3::compute_loop_orientation(
        k,
        b,
        face,
        loop_,
        uv_bounds,
        do_3d_loop_computation,
    )
}

/// `pFU->Remove(pLU)`: takes the loop use off the face use's list (`SM_ERR` when it is
/// not there).
pub fn faceuse_remove_loopuse(
    b: &mut Brep,
    fu: crate::topology::FaceuseId,
    lu: crate::topology::LoopuseId,
) -> Result<()> {
    if b.loopuse(lu)?.faceuse != Some(fu) {
        return Err(defect(
            "the loop use to take off is not on the face use, though the split reads each from \
             the face use it splits",
            SM_ERR,
        ));
    }
    let list = &mut b.faceuse_mut(fu)?.loopuses;
    let Some(at) = list.iter().position(|&x| x == lu) else {
        return Err(defect(
            "the loop use is not in its face use's list, though it names that face use",
            SM_ERR,
        ));
    };
    list.remove(at);
    b.loopuse_mut(lu)?.faceuse = None;
    Ok(())
}

/// `pFU->PreInsert(pLU)`: puts the loop use first on the face use's list.
pub fn faceuse_pre_insert_loopuse(
    b: &mut Brep,
    fu: crate::topology::FaceuseId,
    lu: crate::topology::LoopuseId,
) -> Result<()> {
    b.faceuse_mut(fu)?.loopuses.insert(0, lu);
    b.loopuse_mut(lu)?.faceuse = Some(fu);
    Ok(())
}

pub fn shell_post_insert(
    b: &mut Brep,
    shell: ShellId,
    faceuse: crate::topology::FaceuseId,
) -> Result<()> {
    use crate::topology::shell::ShellMembers;
    let (len, first, prev) = {
        let members = &mut b.shell_mut(shell)?.members;
        match members {
            ShellMembers::Empty => {
                *members = ShellMembers::Faceuses(vec![faceuse]);
                (1, faceuse, faceuse)
            }
            ShellMembers::Faceuses(list) => {
                let first = list.first().copied().unwrap_or(faceuse);
                let prev = list.last().copied().unwrap_or(faceuse);
                list.push(faceuse);
                (list.len(), first, prev)
            }
            _ => {
                return Err(SolidError::invalid_input(
                    OP,
                    "faceuse insertion into a non-faceuse shell",
                ))
            }
        }
    };
    b.faceuse_mut(faceuse)?.shell = Some(shell);
    if len == 1 {
        b.faceuse_mut(faceuse)?.sibling_links = Some((Some(faceuse), Some(faceuse)));
        return Ok(());
    }
    if let (Some((_, prev_back)), Some((first_next, _))) = (
        b.faceuse(prev)?.sibling_links,
        b.faceuse(first)?.sibling_links,
    ) {
        if prev == first {
            b.faceuse_mut(first)?.sibling_links = Some((Some(faceuse), Some(faceuse)));
            b.faceuse_mut(faceuse)?.sibling_links = Some((Some(first), Some(first)));
        } else {
            b.faceuse_mut(prev)?.sibling_links = Some((Some(faceuse), prev_back));
            b.faceuse_mut(faceuse)?.sibling_links = Some((Some(first), Some(prev)));
            b.faceuse_mut(first)?.sibling_links = Some((first_next, Some(faceuse)));
        }
        return Ok(());
    }
    let members = match &b.shell(shell)?.members {
        ShellMembers::Faceuses(members) => members.clone(),
        _ => {
            return Err(SolidError::invalid_input(
                OP,
                "new faceuse missing from shell list",
            ))
        }
    };
    for (i, &fu) in members.iter().enumerate() {
        let next = members.get((i + 1) % members.len()).copied();
        let previous = members
            .get(if i == 0 { members.len() - 1 } else { i - 1 })
            .copied();
        b.faceuse_mut(fu)?.sibling_links = Some((next, previous));
    }
    Ok(())
}

pub fn delete_loop_records(b: &mut Brep, loop_: LoopId, env: &mut edge::NotifyEnv<'_>) -> Result<()> {
    let (a, z) = crate::topology::loopuse::loop_loopuses(b, loop_)?;
    let z = required(z, "deleted loopuse without mate")?;
    for entity in [
        EntityRef::Loop(loop_),
        EntityRef::Loopuse(a),
        EntityRef::Loopuse(z),
    ] {
        let object = (env.key_of)(entity);
        ignore_status(crate::topology::topology::notify(
            env.records,
            env.attributes,
            env.context.as_deref_mut(),
            NotifyOperation::Destruction,
            object,
            Some(object),
            None,
            None,
        ))?;
    }
    // `delete` of the loop and both loop uses (RemoveLoop already unlinked both loop
    // uses from their face uses): their records leave the arenas, and the loop leaves
    // its face's cached loop list (`Face::loops`), so no later read of that cache
    // reaches the removed record.
    let face = b.loop_(loop_)?.face;
    b.remove_loopuse_record(a)?;
    b.remove_loopuse_record(z)?;
    b.remove_loop_record(loop_)?;
    if let Ok(record) = b.face_mut(face) {
        record.loops.retain(|&x| x != loop_);
    }
    Ok(())
}

pub fn sync_edge_cache(b: &mut Brep, edge_id: EdgeId) -> Result<()> {
    // The shared native-graph importer stores primary/mate VU order here,
    // independently of their orientation relative to the 3D curve.
    let primary_vertex = required(
        edge::vertex(b, edge_id)?,
        "edge cache without primary vertex",
    )?;
    let mate_vertex = required(
        edge::other_vertex(b, edge_id, Some(primary_vertex))?,
        "edge cache without mate vertex",
    )?;
    b.edge_mut(edge_id)?.vertices = [primary_vertex, mate_vertex];
    Ok(())
}

pub enum FaceCacheDelta {
    SplitFace {
        new_face: FaceId,
        swapped: bool,
        start_loop: LoopId,
        new_loop: LoopId,
        moved_loops: Vec<LoopId>,
    },
    SameFaceNewLoop {
        start_loop: LoopId,
        new_loop: LoopId,
    },
    MergedLoops {
        keep: LoopId,
        delete_removed_from_face: bool,
    },
}

pub fn sync_face_loops_only(b: &mut Brep, face: FaceId) -> Result<()> {
    let loops = crate::topology::face::p2::loops(b, face, false, None)?;
    b.face_mut(face)?.loops = loops;
    Ok(())
}

pub fn sync_loop_cache(b: &mut Brep, face: FaceId, loop_: LoopId) -> Result<()> {
    use crate::topology::loopuse as lu;
    let (primary, _) = lu::loop_loopuses(b, loop_)?;
    b.loop_mut(loop_)?.face = face;
    let mut edges = Vec::new();
    if let LoopuseStart::Edgeuse(Some(start)) = b.loopuse(primary)?.start {
        let limit = b.edgeuses().len();
        let mut eu = Some(start);
        while let Some(cur) = eu {
            if edges.len() > limit {
                return Err(SolidError::invalid_input(
                    "topology::loopuse",
                    "loop use CCW chain does not close",
                ));
            }
            let record = b.edgeuse(cur)?;
            edges.push(crate::topology::LoopEdge {
                edge: required(record.edge, "loop edgeuse without edge")?,
                forward: record.orientation == OrientType::Same,
            });
            eu = record.ccw;
            if eu == Some(start) {
                break;
            }
        }
    }
    b.loop_mut(loop_)?.edges = edges;
    Ok(())
}

pub fn sync_face_cache(b: &mut Brep, face: FaceId) -> Result<()> {
    let loops = crate::topology::face::p2::loops(b, face, false, None)?;
    b.face_mut(face)?.loops.clone_from(&loops);
    for loop_ in loops {
        sync_loop_cache(b, face, loop_)?;
    }
    Ok(())
}

/// Samples the first edge (or lone vertex) of `loop_` without allocating an edge list.
fn inner_loop_first_sample(k: &Kernel, b: &Brep, loop_: LoopId) -> Result<(Point3, f64)> {
    let primary = required(
        crate::topology::loopuse::loop_loopuse(b, loop_)?,
        "inner loop without loopuse",
    )?;
    match b.loopuse(primary)?.start {
        LoopuseStart::Edgeuse(Some(eu)) => {
            let edge = required(b.edgeuse(eu)?.edge, "inner loop has null edge")?;
            edge_sample(k, b, edge)
        }
        LoopuseStart::Vertexuse(Some(vu)) => {
            let v = required(b.vertexuse(vu)?.vertex, "inner loop has null vertex")?;
            Ok((b.vertex(v)?.point, b.vertex(v)?.tolerance))
        }
        LoopuseStart::Edgeuse(None) | LoopuseStart::Vertexuse(None) | LoopuseStart::Unknown => {
            Err(SolidError::invalid_input(OP, "empty inner vertex loop"))
        }
    }
}

pub fn redistribute_inner_loops(
    k: &Kernel,
    b: &mut Brep,
    face: FaceId,
    new_face: FaceId,
    start_loop: LoopId,
    new_loop: LoopId,
    env: &mut edge::NotifyEnv<'_>,
) -> Result<Vec<LoopId>> {
    use crate::intersect::point_class::{PointClassType, PointClassification};
    use crate::topology::{
        face::{p1 as fp1, p2 as fp2},
        loopuse as lu,
    };
    let outer = |b: &Brep, face| -> Result<crate::topology::LoopuseId> {
        let fu = required(
            fp2::upward_faceuse(b, face)?,
            "split face without upward use",
        )?;
        b.faceuse(fu)?
            .loopuses
            .first()
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP, "split face without outer loopuse"))
    };
    let original_outer = outer(b, face)?;
    let new_outer = outer(b, new_face)?;
    let missing_original = lu::is_missing_seam_at_vertices(k, b, original_outer)?;
    let missing_new = lu::is_missing_seam_at_vertices(k, b, new_outer)?;
    let classify_to_original = !missing_original;
    let loops = fp2::loops(b, face, false, None)?;

    // Not upstream (WR-527, #1526/#1527): on a plane, or on a cone or cylinder whose outer
    // loop lifts to a disk ([`new_face_outer_box`]), the region a loop bounds lies within the
    // loop's box, so an inner loop sampled outside the box of the new face's outer loop
    // is not in the new face and stays: only when every edge has a box. On any other surface
    // the box is that of the surface's patch inside the loop ([`face_patch_box`], #36481).
    // Not upstream (#12063): the same holds for the face that keeps the original record.
    // Each inner loop lies in one of the two faces (the cut runs between the loops, not
    // through them), so a loop sampled outside the box of this face's outer loop is in
    // the new face and moves without being classified. Where the cut takes a small piece
    // off a face holding many loops, the new face is often the large rest: its box holds
    // every loop, and every loop moves, each classified, at every cut.
    // Both boxes are taken at the first inner loop to place: a cut that leaves the face no
    // other loop (each piece a face is built of, its loop closing on the face's natural
    // domain) reads neither. They only read the B-rep, and nothing before the first loop
    // writes it, so they are the boxes the face had here.
    let mut boxes = None;

    // Not upstream (#12063): the C++ starts the scan over after each move. Whether a loop
    // moves is decided from its own sample point against the two faces' outer loops (both
    // classifications are `outer_only`, the boxes are those of the outer loops), which a
    // move of an inner loop does not change: one pass over the loops the face had makes
    // the same moves in the same order, without classifying the loops that stay again.
    let mut moved_loops = Vec::new();
    for &loop_ in loops.iter().skip(1) {
        if loop_ == new_loop || loop_ == start_loop {
            continue;
        }
        let (mut point, mut tolerance) = inner_loop_first_sample(k, b, loop_)?;
        let (new_outer_box, kept_outer_box) = if let Some(both) = boxes {
            both
        } else {
            let both = (
                new_face_outer_box(k, b, face, new_face, missing_new)?,
                new_face_outer_box(k, b, new_face, face, missing_original)?,
            );
            boxes = Some(both);
            both
        };
        // (WR-527) no move - the test point is outside the new face's outer loop
        // box, even at the retry tolerance below
        if new_outer_box.is_some_and(|bbox| !bbox.contains_point(point, tolerance * 100.0)) {
            continue;
        }
        // (#12063) a move - the test point is outside the kept face's outer loop box, even
        // at the retry tolerance below
        let need_move = if kept_outer_box
            .is_some_and(|bbox| !bbox.contains_point(point, tolerance * 100.0))
        {
            true
        } else {
            // (the SolidCraft fork's work count)
            k.work_counters.add_loop_classified();
            let target = if classify_to_original { face } else { new_face };
            let other = if classify_to_original { new_face } else { face };
            let mut pc = PointClassification::<EntityRef>::new(tolerance);
            if missing_new && missing_original {
                // Both statuses and the drop's success flag are ignored natively; the
                // statuses are passed on here (WR-658).
                computed_uv_domain(k, b, face)?;
                let new_domain = computed_uv_domain(k, b, new_face)?;
                let surface =
                    required(b.face(face)?.surface.as_ref(), "split face without surface")?;
                let uv = surface
                    .drop_point::<crate::topology::ObjectHandle>(
                        k,
                        point,
                        &surface.natural_uv_domain_with_nurb(k)?,
                        &crate::surface::surface::p5::DropPointOptions::default(),
                    )?
                    .result_uv;
                new_domain.contains_point(uv, 0.0)
            } else {
                classify_with_retries(
                    k,
                    b,
                    FacePointInput {
                        face: target,
                        point,
                        tolerance,
                        intersect_boundaries: false,
                        guess: None,
                        outer_only: true,
                    },
                    classify_to_original,
                    &mut pc,
                )?;
                if classify_to_original && pc.point_class() == PointClassType::Unknown {
                    true
                } else if classify_to_original && pc.point_class() != PointClassType::Unknown {
                    let target_edges = face_outer_edges(b, target)?;
                    let other_edges = face_outer_edges(b, other)?;
                    let no_nesting = target_edges.is_empty()
                        || other_edges.is_empty()
                        || target_edges.iter().any(|e| other_edges.contains(e));
                    if no_nesting {
                        false
                    } else {
                        classify_with_retries(
                            k,
                            b,
                            FacePointInput {
                                face: other,
                                point,
                                tolerance,
                                intersect_boundaries: false,
                                guess: None,
                                outer_only: true,
                            },
                            classify_to_original,
                            &mut pc,
                        )?;
                        if pc.point_class() == PointClassType::Unknown {
                            false
                        } else {
                            let edge =
                                *required(other_edges.first(), "nested other face without edge")?;
                            (point, tolerance) = edge_sample(k, b, edge)?;
                            classify_with_retries(
                                k,
                                b,
                                FacePointInput {
                                    face: target,
                                    point,
                                    tolerance,
                                    intersect_boundaries: false,
                                    guess: None,
                                    outer_only: true,
                                },
                                classify_to_original,
                                &mut pc,
                            )?;
                            pc.point_class() != PointClassType::Unknown
                        }
                    }
                } else {
                    // With a missing seam, an inside-new-face classification moves
                    // the loop; UNKNOWN keeps it (the rest of that branch is debug).
                    pc.point_class() != PointClassType::Unknown
                }
            }
        };
        if need_move {
            face_notify(b, face, env, NotifyOperation::PreEdit)?;
            face_notify(b, new_face, env, NotifyOperation::PreEdit)?;
            fp1::remove_loop(b, face, loop_)?;
            fp1::insert_loop(b, new_face, loop_)?;
            moved_loops.push(loop_);
        }
    }
    Ok(moved_loops)
}

/// Not upstream (#36481): the box of the patch of `face`'s surface over the UV hull
/// ([`WindingHull`]) of its outer loop, which holds the whole face; `None` where that is not
/// shown.
///
/// A face on a curved surface may bulge out of the box of its edges, so the box is the
/// surface's ([`Surface::certified_bounding_box`]: the control points of the patch alone). The
/// face lies over the hull where the outer loop's trims all lie inside the surface's natural
/// domain, close up in both parameters without a step across a seam, and run with the face on
/// their left ([`cone_outer_loop_lifts_to_disk`] with no period, along each parameter): the
/// loop then bounds a disk of the domain, and a disk lies in the convex hull of its boundary.
///
/// A coil's walls take several hundred holes where its turns touch another body, and each cut
/// classified every hole made before it.
///
/// # Errors
///
/// A cancellation, or an unported call.
///
/// [`WindingHull`]: crate::query::loop::WindingHull
fn face_patch_box(
    k: &Kernel,
    b: &Brep,
    face: FaceId,
) -> Result<Option<crate::geom::extent3d::Extent3d>> {
    let outer = crate::topology::face::p2::outer_loops(b, face)?;
    let (Some(surface), [l]) = (b.face(face)?.surface.as_ref(), outer.as_slice()) else {
        return Ok(None);
    };
    let domain = match surface.natural_uv_domain_with_nurb(k) {
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
        Ok(domain) => domain,
    };
    let Some(patch) =
        crate::query::r#loop::WindingHull::of(k, b, *l).and_then(|hull| hull.within(&domain))
    else {
        return Ok(None);
    };
    for swap_uv in [false, true] {
        if !cone_outer_loop_lifts_to_disk(k, b, face, swap_uv, false)? {
            return Ok(None);
        }
    }
    match surface.certified_bounding_box(k, &patch) {
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
        Ok(patch_box) => Ok(patch_box),
    }
}

/// The box of `new_face`'s outer loop edges, each grown by its tolerance, that holds the
/// whole face (the fork's `sNewFOuterBox`, WR-527), or `None` where that is not shown: an
/// edge without a curve or a box. On a surface of another kind than the two below, the box of
/// the surface's patch over the loop ([`face_patch_box`]).
///
/// - **Planes.** A plane region lies within the convex hull of the loop that bounds it.
/// - **Cones and cylinders** (#14453), when [`cone_outer_loop_lifts_to_disk`] holds and the
///   new face's outer loop is not missing a seam (`missing_new`). The surface's linear
///   parameter is affine in the NURB one (`cone_convert_uv_from_nurbs_to_step`), and the
///   point is affine in the height, so a line of constant sweep parameter is a straight
///   generator segment. Lift the loop to the strip (the sweep parameter unwrapped): it is a
///   closed curve `L` bounding a disk `D`, the face's region, on its left. For any point
///   of the face, the generator line through its lift leaves the bounded `D` through `L` on
///   both sides, at two points of the loop; the face point lies on the straight segment
///   between their images, so in the convex hull of the loop. Each loop point is a trim
///   point, within its edge's tolerance of the edge curve and so in that edge's grown box,
///   or on the straight joint `loop_area_sign` closes between two trims at a vertex, which
///   the vertex's point grown by its tolerance covers to first order in the joint's length
///   (inferred; the caller's test is at 100 times the tolerance). A full turn of the sweep
///   parameter is no obstacle: a one-turn helical strip lifts to a disk. A loop winding
///   round the axis does not, and gets no box.
pub fn new_face_outer_box(
    k: &Kernel,
    b: &Brep,
    face: FaceId,
    new_face: FaceId,
    missing_new: bool,
) -> Result<Option<crate::geom::extent3d::Extent3d>> {
    use crate::nurbs::b_spline_curve::BoundingBoxRequest;
    use crate::surface::surface::SurfaceKind;
    // `Some(None)` on a plane; on a cone or cylinder `Some(Some((swap_uv, full_turn)))`,
    // `full_turn` where its own (STEP) sweep is 360 degrees, the surface's period
    let ruled = |f: FaceId| -> Result<Option<Option<(bool, bool)>>> {
        Ok(match b.face(f)?.surface.as_ref().map(Surface::kind) {
            Some(SurfaceKind::Plane(_)) => Some(None),
            Some(SurfaceKind::Cone(c)) => Some(Some((
                c.canonical().swap_uv,
                c.rev.anal_uv_domain.u_interval().length() == 360.0,
            ))),
            _ => None,
        })
    };
    let kind = ruled(new_face)?;
    let Some(kind) = kind else {
        return if missing_new {
            Ok(None)
        } else {
            face_patch_box(k, b, new_face)
        };
    };
    if ruled(face)? != Some(kind) {
        return Ok(None);
    }
    if let Some((swap_uv, full_turn)) = kind {
        if missing_new || !cone_outer_loop_lifts_to_disk(k, b, new_face, swap_uv, full_turn)? {
            return Ok(None);
        }
    }
    let edges = face_outer_edges(b, new_face)?;
    if edges.is_empty() {
        return Ok(None);
    }
    let req = BoundingBoxRequest {
        normal: true,
        pseudo: false,
        polar: false,
    };
    let mut outer_box = crate::geom::extent3d::Extent3d::new();
    for edge in edges {
        let record = b.edge(edge)?;
        let Some(curve) = record.curve.as_ref() else {
            return Ok(None);
        };
        let Some(mut edge_box) = curve
            .calculate_bounding_box(k, &record.interval, req, true)
            .ok()
            .and_then(|boxes| boxes.normal)
        else {
            return Ok(None);
        };
        edge_box.expand_absolute(record.tolerance);
        outer_box = outer_box.union(&edge_box);
    }
    if kind.is_some() {
        // the joints between trims, at the loop's vertices
        for l in crate::topology::face::p2::outer_loops(b, new_face)? {
            for v in crate::topology::loopuse::loop_vertices(b, l)? {
                let vertex = b.vertex(required(v, "outer loop has null vertex")?)?;
                let mut vertex_box =
                    crate::geom::extent3d::Extent3d::from_points(vertex.point, vertex.point);
                vertex_box.expand_absolute(vertex.tolerance);
                outer_box = outer_box.union(&vertex_box);
            }
        }
    }
    Ok(Some(outer_box))
}

/// Whether the outer loop of `new_face`, on a cone or cylinder whose NURB sweep (angular)
/// parameter is u (v with `swap_uv`), lifts to a closed curve bounding the face on its
/// left (#14453; the cover argument is at [`new_face_outer_box`]). The loop is its loop
/// use's edge uses in turn, each UV trim (its own or its mate's) taken along the edge use's
/// orientation, as [`crate::topology::face::p3::compute_loop_orientation`] reads them.
///
/// - **Period.** The surface's own: where the cone's STEP sweep is a full turn
///   (`full_turn`, 360 degrees) and the NURB sweep interval's ends convert to the turn's
///   ends exactly, that interval's length is the period; a full turn whose NURB interval
///   does not convert so gets no box. A partial sweep is not periodic, and its trims are
///   not shifted.
/// - **Winding.** Each trim is shifted by a whole number of periods (on a full turn) so it
///   starts nearest the previous one's end; the
///   joints left, the last back to the first included, are the gaps. The loop winds `n`
///   times where the last joint needs `n` periods. Every gap is a vertex's, far below
///   half a period; with their sum below half a period, rounding the closing jump to a
///   whole number of periods is exact (each period counted is one the loop turns). Only
///   `n = 0` passes.
/// - **Side.** The signed area of the lifted loop is positive: counter-clockwise, the face
///   on its left, as `ComputeLoopOrientation` decides an outer loop. The area is an interval
///   enclosure ([`crate::mass::loop_area::lifted_loop_area_sign`]) of the trims translated
///   by their shifts exactly (the shift enclosed, the curves not rewritten), and only its
///   lower bound above 0 passes.
///
/// `false` (no box) for anything else: not one outer loop, a missing trim, a trim with a
/// recorded drop failure, no NURBS form or a parameter range other than its edge's (but for
/// rounding), a
/// period that is not finite and positive, gaps of half a period or more, an undecided
/// area, or any error but a cancellation or an unported call (which are returned).
fn cone_outer_loop_lifts_to_disk(
    k: &Kernel,
    b: &Brep,
    new_face: FaceId,
    swap_uv: bool,
    full_turn: bool,
) -> Result<bool> {
    match cone_outer_loop_lifts_to_disk_or_err(k, b, new_face, swap_uv, full_turn) {
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        // a failed evaluation, closure test or area shows nothing: no box
        Err(_) => Ok(false),
        Ok(disk) => Ok(disk),
    }
}

/// [`cone_outer_loop_lifts_to_disk`] with every error returned.
fn cone_outer_loop_lifts_to_disk_or_err(
    k: &Kernel,
    b: &Brep,
    new_face: FaceId,
    swap_uv: bool,
    full_turn: bool,
) -> Result<bool> {
    use crate::blend::fillet_section::certificate::NurbsCurve;
    use crate::topology::{edgeuse::p1 as eu1, loopuse as lu};
    let outer = crate::topology::face::p2::outer_loops(b, new_face)?;
    let [l] = outer.as_slice() else {
        return Ok(false);
    };
    let Some(surface) = b.face(new_face)?.surface.as_ref() else {
        return Ok(false);
    };
    let dom = surface.natural_uv_domain_with_nurb(k)?;
    // the sweep's NURB interval: one period where the sweep is a full turn
    let sweep = if swap_uv {
        dom.v_interval()
    } else {
        dom.u_interval()
    };
    let sweep = (sweep.min(), sweep.max());
    // a full turn is periodic over this NURB interval only where its ends map onto the
    // turn's ends (a domain trimmed inside the turn is not one period): else no box
    if full_turn {
        let crate::surface::surface::SurfaceKind::Cone(cone) = surface.kind() else {
            return Ok(false);
        };
        if !nurb_sweep_is_the_turn(k, cone, &dom)? {
            return Ok(false);
        }
    }

    let (primary, _) = lu::loop_loopuses(b, *l)?;
    let mut trims: Vec<LoopTrim> = Vec::new();
    for eu in lu::edgeuses(b, primary, None, None)? {
        let failed = b
            .edgeuse(eu)?
            .drop_curve_fail
            .as_deref()
            .is_some_and(|f| f.outcome != crate::surface::surface::p2::DropOutcome::Dropped);
        let Some(edge) = eu1::edge(b, eu)? else {
            return Ok(false);
        };
        let interval = b.edge(edge)?.interval;
        let Some(trim) = eu1::uv_trim_curve(b, eu)?.0 else {
            return Ok(false);
        };
        let range = trim.natural_interval();
        let Some(bs) = trim.b_spline_base() else {
            return Ok(false);
        };
        // (a split edge's interval may differ from its trim's by rounding, 2e-12 on a coil's
        // walls, #36481; what the trim misses at an end is in the gaps below)
        let rounding = 1e-9 * interval.length();
        let covers = (range.min() - interval.min()).abs() <= rounding
            && (range.max() - interval.max()).abs() <= rounding;
        if failed || !covers {
            return Ok(false);
        }
        let Ok(curve) = NurbsCurve::of(bs) else {
            return Ok(false);
        };
        let forwards = eu1::orientation(b, eu)? == OrientType::Same;
        let (a, z) = (
            trim.evaluate_point(k, range.min())?,
            trim.evaluate_point(k, range.max())?,
        );
        let (start, end) = if forwards { (a, z) } else { (z, a) };
        trims.push(LoopTrim {
            curve,
            forwards,
            start: if swap_uv { start.y } else { start.x },
            end: if swap_uv { end.y } else { end.x },
        });
    }
    lifted_loop_bounds_disk_on_left(k, &trims, usize::from(swap_uv), sweep, full_turn)
}

/// Whether the NURB domain `dom`'s sweep ends convert exactly to the ends of `cone`'s
/// STEP sweep (its turn): then the NURB sweep interval is one period of the surface.
pub fn nurb_sweep_is_the_turn(
    k: &Kernel,
    cone: &crate::surface::cone::Cone,
    dom: &crate::geom::extent2d::Extent2d,
) -> Result<bool> {
    let turn = cone.rev.anal_uv_domain.u_interval();
    let (lo, hi) = (
        cone.convert_uv_from_nurbs_to_step(k, dom.min())?,
        cone.convert_uv_from_nurbs_to_step(k, dom.max())?,
    );
    Ok(lo.x == turn.min() && hi.x == turn.max())
}

/// One UV trim of a loop: its NURBS form, its sense in the loop, and its start and end in
/// the loop's sense along the sweep coordinate.
pub struct LoopTrim {
    pub curve: crate::blend::fillet_section::certificate::NurbsCurve,
    pub forwards: bool,
    pub start: f64,
    pub end: f64,
}

/// Whether the UV loop of `trims` (in turn), each shifted along coordinate `axis` (0 for u,
/// 1 for v) by whole periods of the sweep interval `sweep` (`(min, max)`) where the sweep
/// is a `full_turn` (else not shifted), closes with winding 0 and certified positive
/// signed area: the steps of [`cone_outer_loop_lifts_to_disk`]. Each shift is enclosed as
/// `n (max - min)` in interval arithmetic for the area, so the area holds the exact lift
/// whatever the domain. `false` for no trims, an empty or unbounded sweep, or gaps summing
/// to half a period or more.
pub fn lifted_loop_bounds_disk_on_left(
    k: &Kernel,
    trims: &[LoopTrim],
    axis: usize,
    sweep: (f64, f64),
    full_turn: bool,
) -> Result<bool> {
    use crate::blend::fillet_section::interval::Ivl;
    use crate::mass::loop_area::{lifted_loop_area_sign, LoopAreaSign};
    let period = sweep.1 - sweep.0;
    if !(period.is_finite() && period > 0.0) {
        return Ok(false);
    }
    // the whole periods to add to `gap` to bring it nearest 0
    let periods = |gap: f64| {
        if full_turn {
            -(gap / period).round()
        } else {
            0.0
        }
    };
    // `n` periods, enclosed
    let zero = Ivl::from(0.0);
    let enclosed = |n: f64| {
        if n == 0.0 {
            zero
        } else {
            Ivl::from(n) * (Ivl::from(sweep.1) - Ivl::from(sweep.0))
        }
    };
    let Some(first_start) = trims.first().map(|t| t.start) else {
        return Ok(false);
    };
    let mut gaps = 0.0_f64;
    let mut previous_end: Option<f64> = None;
    let mut shifts: Vec<(Ivl, Ivl)> = Vec::new();
    for trim in trims {
        let n = match previous_end {
            None => 0.0,
            Some(end) => {
                let n = periods(trim.start - end);
                gaps += (trim.start + n * period - end).abs();
                n
            }
        };
        previous_end = Some(trim.end + n * period);
        let shift = enclosed(n);
        shifts.push(if axis == 0 {
            (shift, zero)
        } else {
            (zero, shift)
        });
    }
    let previous_end = previous_end.unwrap_or(first_start);
    // the closing joint: the periods it needs are the loop's winding
    let winding = periods(first_start - previous_end);
    gaps += (first_start + winding * period - previous_end).abs();
    if !(gaps.is_finite() && gaps < 0.5 * period) || winding != 0.0 {
        return Ok(false);
    }
    let pairs: Vec<(&crate::blend::fillet_section::certificate::NurbsCurve, bool)> =
        trims.iter().map(|t| (&t.curve, t.forwards)).collect();
    Ok(matches!(
        lifted_loop_area_sign(k, &pairs, &shifts)?,
        LoopAreaSign::Positive(_)
    ))
}

fn edge_sample(k: &Kernel, b: &Brep, edge: EdgeId) -> Result<(Point3, f64)> {
    let record = b.edge(edge)?;
    let point = required(record.curve.as_ref(), "sample edge without curve")?
        .evaluate_point(k, record.interval.evaluate(0.34567))?;
    Ok((point, record.tolerance))
}

fn face_outer_edges(b: &Brep, face: FaceId) -> Result<Vec<EdgeId>> {
    // SmFace::GetEdges(..., NULL, TRUE): only the upward outer loop, unique edges.
    let mut result = Vec::new();
    for loop_ in crate::topology::face::p2::outer_loops(b, face)? {
        for edge in crate::topology::loopuse::loop_edges(b, loop_)? {
            let edge = required(edge, "outer loop without edge")?;
            if !result.contains(&edge) {
                result.push(edge);
            }
        }
    }
    Ok(result)
}

fn computed_uv_domain(
    k: &Kernel,
    b: &mut Brep,
    face: FaceId,
) -> Result<crate::geom::extent2d::Extent2d> {
    Ok(
        crate::topology::face::p1::calculate_uv_domain_from_uv_trim_curves(
            k, b, face, true, false, false,
        )?
        .domain,
    )
}

#[derive(Clone, Copy)]
pub struct FacePointInput {
    face: FaceId,
    point: Point3,
    tolerance: f64,
    intersect_boundaries: bool,
    guess: Option<crate::geom::vector2d::Point2>,
    outer_only: bool,
}

fn classify_with_retries(
    k: &Kernel,
    b: &mut Brep,
    mut input: FacePointInput,
    classify_to_original: bool,
    pc: &mut crate::intersect::point_class::PointClassification<EntityRef>,
) -> Result<()> {
    if !ray_success(&point_3d_classify(k, b, &input, pc))? {
        input.tolerance *= 100.0;
        if !ray_success(&point_3d_classify(k, b, &input, pc))? {
            pc.set_class_object(
                if classify_to_original {
                    crate::intersect::point_class::PointClassType::Unknown
                } else {
                    crate::intersect::point_class::PointClassType::Face
                },
                None,
            );
        }
    }
    Ok(())
}

/// `pTgtFace->Point3DClassify(point, tol, bDoBoundaryIntersections, sPointClass,
/// pOptGuessUV, bTgtLoopsOnly)` ([`crate::query::face::p1::point_3d_classify`]), with
/// no target loop list (the outer loop when `outer_only`).
fn point_3d_classify(
    k: &Kernel,
    b: &mut Brep,
    input: &FacePointInput,
    pc: &mut crate::intersect::point_class::PointClassification<EntityRef>,
) -> Result<()> {
    let FacePointInput {
        face,
        point,
        tolerance,
        intersect_boundaries,
        guess,
        outer_only,
    } = *input;
    crate::query::face::p1::point_3d_classify(
        k,
        b,
        face,
        point,
        tolerance,
        intersect_boundaries,
        pc,
        crate::query::face::p1::Point3dClassifyOptions {
            guess_uv: guess,
            tgt_loops_only: outer_only,
            ..crate::query::face::p1::Point3dClassifyOptions::default()
        },
    )
}

/// Geometry-only projection sequence used by `MakeEdgeInFaceWithVU`.
///
/// Tries face tolerance, then 10 and 300 times that tolerance, followed by
/// `DropAndTrimCurve` with 100 times the tolerance and both flags true. This
/// prefix is exposed independently so it can be compared before topology editing
/// dependencies become available. It does not create or insert an edge.
///
/// # Errors
/// Propagates projection errors and the actual missing callee's deferral.
pub fn drop_edge_curve(
    k: &Kernel,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    face_tolerance: f64,
) -> Result<EdgeCurveDrop> {
    for factor in [1.0, 10.0, 300.0] {
        let (uv_curves, max_drop_to_surf, max_approx_dev) =
            drop_curve(k, surface, domain, curve, interval, face_tolerance * factor)?;
        if !uv_curves.is_empty() {
            return Ok(EdgeCurveDrop {
                uv_curves,
                max_drop_to_surf,
                max_approx_dev,
            });
        }
    }
    let dropped = surface.drop_and_trim_curve::<crate::topology::ObjectHandle>(
        k,
        domain,
        curve,
        interval,
        face_tolerance * 100.0,
        true,
        true,
        None,
    )?;
    Ok(EdgeCurveDrop {
        uv_curves: dropped.uv_curves,
        max_drop_to_surf: dropped.max_drop_to_surf,
        max_approx_dev: dropped.max_approx_dev,
    })
}

/// Projection prefix outputs, without any topology mutation.
#[derive(Debug)]
pub struct EdgeCurveDrop {
    /// Projected UV curves; only a single result is adopted by the insertion body.
    pub uv_curves: Vec<Curve>,
    /// Largest distance of a dropped point from the curve.
    pub max_drop_to_surf: f64,
    /// Largest approximation deviation from the surface normal line.
    pub max_approx_dev: f64,
}

/// [`drop_edge_curve`] onto the surface of face `face` of `b` with the face's own
/// UV domain and tolerance: the projection prefix of `MakeEdgeInFaceWithVU` for a
/// face-owned surface, which classifies and builds its caches through the face.
///
/// # Errors
/// As [`drop_edge_curve`], and those of the face classification.
pub fn drop_edge_curve_on_face(
    k: &Kernel,
    b: &mut Brep,
    face: FaceId,
    curve: &Curve,
    interval: &Extent1d,
) -> Result<EdgeCurveDrop> {
    let record = b.face(face)?;
    let surface =
        required(record.surface.as_ref(), "face without surface")?.clone_for_evaluation()?;
    let (uv_domain, tolerance) = (record.uv_domain, record.tolerance);
    drop_edge_curve_in_face(k, b, face, &surface, &uv_domain, curve, interval, tolerance)
}

/// [`drop_edge_curve`] onto face `face` of `b`, whose surface `surface` is (a copy for
/// evaluation): upstream's surface is owned by the face, so `DropCurve` fetches the
/// face's cache (made here when its start point drop first asks) but, with that cache's
/// point testing off for the whole call, never classifies a drop on the face.
#[allow(clippy::too_many_arguments)]
pub fn drop_edge_curve_in_face(
    k: &Kernel,
    b: &mut Brep,
    face: FaceId,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    face_tolerance: f64,
) -> Result<EdgeCurveDrop> {
    let mut cache_made = false;
    for factor in [1.0, 10.0, 300.0] {
        // SmSurface::DropCurve turns the face cache's point testing off for its whole call
        // (`sChange1`, SmSurfaceDropLib.cpp:4315), so its start point drop keeps every
        // fast-drop solution without classifying it on the face; the face's cache is
        // still made there (`smsurf_GetSurfaceCache`, which may create its UV trims)
        let mut classify = |k: &Kernel, _: crate::math::Point2, _: f64| -> Result<bool> {
            if !cache_made {
                cache_made = true;
                // (`GetOwner()` is NULL while `CreateUVTrimCurve(s)` clears it: no face)
                if !b.is_surface_owner_cleared(face) {
                    crate::query::face::p2::face_surface_cache(k, b, face)?.release();
                }
            }
            Ok(true)
        };
        // the virtual SmSurface::DropCurve with the defaults bKeepAllDropCurves = TRUE,
        // no failure record, bCreatingUVTrimCurve = TRUE
        let dropped = surface.drop_curve_face_tested::<crate::surface::surface::p4::NoObject>(
            k,
            domain,
            curve,
            interval,
            face_tolerance * factor,
            true,
            None,
            true,
            Some(&mut classify),
        )?;
        if !dropped.uv_curves.is_empty() {
            return Ok(EdgeCurveDrop {
                uv_curves: dropped.uv_curves,
                max_drop_to_surf: dropped.max_drop_to_surf,
                max_approx_dev: dropped.max_approx_dev,
            });
        }
    }
    // the face's surface cache (upstream's tracer fetches it for the face-owned surface)
    let mut cache = crate::surface::surface::p1::SurfaceSolveContext::build_surface_cache(
        &mut crate::query::brep::BrepFaceServices::new(&mut *b),
        k,
        surface,
        Some(crate::topology::brep_cache::CacheObject::Surface(face)),
    )?;
    let dropped = surface.drop_and_trim_curve_in::<
        crate::topology::ObjectHandle,
        crate::topology::brep_cache::CacheObject,
    >(
        k,
        Some(&mut cache),
        domain,
        curve,
        interval,
        face_tolerance * 100.0,
        true,
        true,
        None,
    )?;
    Ok(EdgeCurveDrop {
        uv_curves: dropped.uv_curves,
        max_drop_to_surf: dropped.max_drop_to_surf,
        max_approx_dev: dropped.max_approx_dev,
    })
}

fn drop_curve(
    k: &Kernel,
    surface: &Surface,
    domain: &crate::geom::extent2d::Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    tolerance: f64,
) -> Result<(Vec<Curve>, f64, f64)> {
    // the virtual SmSurface::DropCurve with the defaults bKeepAllDropCurves = TRUE,
    // no failure record, bCreatingUVTrimCurve = TRUE
    let dropped = surface.drop_curve::<crate::surface::surface::p4::NoObject>(
        k, domain, curve, interval, tolerance, true, None, true,
    )?;
    Ok((
        dropped.uv_curves,
        dropped.max_drop_to_surf,
        dropped.max_approx_dev,
    ))
}
