// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! B-rep editing, part 5: coincident-vertex targets and dependency-limited edits.
//!
//! Upstream: `source/SMLib/src/SmBrep.cpp`, `source/SMLib/inc/SmBrep.h`.
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`coincident_vertex_target`], [`combine_coincident_vertices`] | `SmBrep::CombineCoincidentVertices` |
//! | [`create_wire_edge_from_curve`] | `SmBrep::CreateWireEdgeFromCurve` |
//! | [`delete_topological_vertex`] | `SmBrep::DeleteTopologicalVertex` |
//! | [`find_and_set_infinite_region`] | `SmBrep::FindAndSetInfiniteRegion` |
//! | [`glue_vertices`] | `SmBrep::GlueVertices` |
//! | [`make_edge_in_face`], [`make_edge_in_face_with_uv_curve`], [`make_edge_in_face_in`] | `SmBrep::MakeEdgeInFace` |
//! | [`make_manifold`] | `SmBrep::MakeManifold` |
//! | [`remove_topological_edges_and_vertices`] | `SmBrep::RemoveTopologicalEdgesAndVertices` |
//! | [`remove_faces`] | `SmBrep::RemoveFaces` |
//! | [`remove_faces_notified`] | `SmBrep::RemoveFaces` (caller's records) |
//! | [`stitch_and_orient`] | `SmBrep::StitchAndOrient` |
//! | [`squeeze_face`] | `SmBrep::SqueezeFace` |
//! | [`transform`] | `SmBrep::Transform(const SmAxis2Placement&, ...)` (the 4x4 matrix overload is not owned by this unit) |
//! | [`turn_to_nurbs_plain`] | `SmBrep::TurnToNURBS()` as a plain entry point (the edit is `topology.brep_p3`'s) |
//! | [`PendingTopology`] | `SmPendingTopologyDelete` constructor/destructor and `Clear` (co-port) |
//!
//! Deviations: dependency-limited editing. All twelve owned editing
//! control flows are present, including continuations after missing calls.
//! Individual missing callees remain explicit dependency deferrals. None of the
//! deferred mutation paths is certified by numerical-target-only cases.
//! Fresh-mark collection uses ordered local deduplication and still acquires and
//! releases the native context mark. Separate curve/surface slots are distinct
//! owned values; native shared geometry across different owners is not represented
//! and remains uncertified. Equal owner metadata is never used to invent aliasing.
//! Notification environments borrow caller records and keys. A plain entry point (no
//! environment; the `_with_notifications` forms given `None`) runs its whole
//! edit in one environment under the kernel's identities (`plain_edit`,
//! `topology::brep::p3::with_kernel_callbacks`: `b`'s serial in the kernel context's
//! domain, so two B-reps' objects never share a key, notifying through the kernel
//! context's callbacks lent to the edit); one called inside another lent edit is refused
//! before anything changes. `topology.brep_p3`'s edits (`SqueezeEdge`, `DeleteFace`,
//! `MakeWireEdgeVertex`, `OrientTrimmedSurfaces`, `TurnToNURBS`) and `MakeShellVertex`
//! (`topology.brep_p9`) notify through that environment, so [`make_manifold`] and
//! [`stitch_and_orient`] take the kernel. Curves have no identity in the port: `SetCurve`'s new/old curve
//! data are null and a curve's own `SM_NO_CHANGE_OWNER` is not delivered.
//! `SetOwner(pEdge)` on a joined or mirrored edge's curve owns it under the edge's
//! [`Brep::owner_identity`] (the identity the B-rep check compares) when `b` names its
//! geometry by a fixed scheme (`Notify`, `Arena`): a plain entry point's kernel keys
//! would otherwise leave the curve owned by no edge `ValidateGeometry` knows. Under a
//! caller's naming (`Caller`, `Unknown`) the environment's key owns it, recorded on `b`.
//! Not upstream (WR-607; SolidCraft change, tangency-labs/smlib 661f79c): [`glue_vertices`]
//! joins the pair of shells of every
//! region both vertices are in, not only the last pair its search finds.
//! `SmBrep::Notify` is owned by `topology.brep_p2`, not this unit. Owning-list
//! traversal (`GetRegions`, `GetFaces`, `GetEdges`, `GetVertices`) and the editing
//! flag are `topology.brep_p1`'s list-order collections and `Brep` member. Pointer inputs are optional typed ids;
//! out-parameters are mutable outputs where failure must clear them. The old-tol
//! target calculation is factored out for direct numerical-stage verification;
//! that verification does not certify vertex deletion or gluing. The internal
//! `PendingTopology` owns an allocation until release and borrows the actual
//! attribute store so failure detaches borrowed attributes without deleting them.
//! Its reader integration remains uncertified until `MakeTopologyFromData` lands.
//! Aliased `CombineCoincidentVertices` takes the native path in every case,
//! including an isolated vertex, which upstream deletes along with its survivor
//! before returning success.
//! Shell/region queries and transfers use the landed shell port. Stable shell,
//! vertex and vertex-use record erasure requires part 4's owning-storage lifecycle: the shared
//! arena is append-only, so shifting ids or leaving a visible dummy is invalid.
//! Debug drawing/assertions are omitted. No recursion is introduced.
//! `DeleteTopologicalVertex` leaves the vertex in place (the routine's silent `SM_ERR`)
//! for an edge curve that is not of an `SmBSplineCurve` kind, where upstream dereferences
//! the null cast (WR-598, the fork's tangency-labs/smlib@829b982), except a curve on a
//! B-spline-kind surface along an exactly constant-u or constant-v UV line (the fork took a
//! drift up to `EFF_ZERO` of the domain), which is joined as that iso curve; on a
//! procedural blend (which evaluates its definition, not its net) only while the net's
//! certified bound is within the joined edge's tolerance. A line joined through the `SmBSplineCurve` join gets its
//! NURB made first, as `GetOrCreateGwNurbPointer` does.
//! Not upstream (#15718): once [`remove_topological_edges_and_vertices`] has deleted its
//! topological vertices, each surviving edge on a line and its vertices grow to the
//! certified gaps the joins left between the line's ends and the vertices
//! (`cover_joined_line_gaps`; the boolean cleanup does the same).
//! Not upstream (#16866): after each face merge [`remove_topological_edges_and_vertices`]
//! completes the merged face's seam (`HasSeamProblem`, then `SplitAtSeam`:
//! [`crate::topology::face::p1::complete_merged_face_seam`]), as the boolean cleanup does
//! under WR-599: a merged face on a periodic surface keeps its seam whatever the fix set.
//! Not upstream (#18166): [`stitch_and_orient`] keeps each edge its stitch raised covering
//! the faces it holds no trim on across the orientation, which rewrites their surfaces
//! (`StitchRaises`). Not upstream (#20373): after the orientation each edge the stitch
//! joined covers its UV trims as the B-rep ends with them.
pub(crate) use ::solidcore_geometry4::topology::brep::p5::*;
pub(crate) use ::solidcore_brep2::topology::brep::p5::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{MarkLock, ALL_MARKS};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::ZONE_TOL_3D;
use crate::kernel::Kernel;
use crate::math::{max2, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::brep::p1::SetRegionVoidType;
use crate::topology::brep::p2 as brep_p2;
use crate::topology::face::p4 as face_p4;
use crate::topology::VertexuseId;
use crate::topology::{
    vertex, Brep, EdgeId, FaceId, FaceuseId, LoopId, RegionId, ShellId, VertexId,
};
use std::collections::{BTreeMap, BTreeSet};

/// A pending topology allocation with attributes borrowed from a database reader.
/// On failure/drop, detaches each attribute with native `bDoNotDelete = TRUE`
/// before dropping the object. [`Self::release`] transfers a successful allocation.
pub struct PendingTopology<'a, T> {
    object: Option<(crate::geom::attribute::ObjectKey, T)>,
    attributes: &'a mut crate::geom::attribute::AttributeStore,
}

impl<'a, T> PendingTopology<'a, T> {
    /// Guards a pending allocation, or the native null-pointer case (`None`).
    pub fn new(
        object: Option<(crate::geom::attribute::ObjectKey, T)>,
        attributes: &'a mut crate::geom::attribute::AttributeStore,
    ) -> Self {
        Self { object, attributes }
    }

    /// Accesses the pending object, when one exists.
    pub fn object_mut(&mut self) -> Option<&mut T> {
        self.object.as_mut().map(|(_, object)| object)
    }

    /// Transfers the allocation and its actual key without detaching attributes
    /// (`SmPendingTopologyDelete::Clear`).
    pub fn release(mut self) -> Option<(crate::geom::attribute::ObjectKey, T)> {
        self.object.take()
    }
}

impl<T> Drop for PendingTopology<'_, T> {
    fn drop(&mut self) {
        if let Some((key, object)) = self.object.take() {
            for attribute in self.attributes.attributes(key) {
                // Native ignores RemoveAttribute's status. The store remains
                // exclusively borrowed by the guard throughout this cleanup.
                let _ = self.attributes.remove_attribute(key, attribute, true);
            }
            drop(object);
        }
    }
}

pub const OP: &str = "topology::brep::p5";

/// The operation of the null-pointer error `MakeEdgeInFace` returns when
/// `SmFace::FindVertexSector` finds no sector for its start or end vertex
/// (`NER(pStartVU)` / `NER(pEndVU)`, `source/SMLib/src/SmBrep.cpp:13861`, `:13873`).
/// Both checks precede `MakeEdgeInFaceWithVU`, and `FindVertexSector` is const, so
/// this failure leaves the B-rep unedited ([`is_no_vertex_sector`]).
pub const NO_VERTEX_SECTOR_OP: &str = "topology::brep::p5::make_edge_in_face";

/// Whether `error` is `MakeEdgeInFace`'s no-sector `NER` ([`NO_VERTEX_SECTOR_OP`]):
/// a failure that edited nothing. Its cause, [`TopologyFailure::NoVertexSector`], is
/// built only there.
#[must_use]
pub fn is_no_vertex_sector(error: &SolidError) -> bool {
    matches!(
        error.topology_failure(),
        Some(TopologyFailure::NoVertexSector { .. })
    )
}

/// Runs `f` with the caller's notification environment, or, for a plain entry point
/// (`notifications` is `None`: the caller keeps no notification state of its own),
/// with an [`brep_p2::ArenaNotifyState`] of `b` (holding `b`'s own attributes for the
/// edit) notifying through `context`. `f`'s last
/// argument is the context the caller's own environment falls back to (`context`
/// then; `None` for the arena state, which already holds it).
pub fn with_notifications<R>(
    b: &mut Brep,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    context: Option<&mut crate::geom::context::Context>,
    f: impl FnOnce(
        &mut Brep,
        &mut EditNotifyEnv<'_>,
        Option<&mut crate::geom::context::Context>,
    ) -> Result<R>,
) -> Result<R> {
    if let Some(env) = notifications {
        f(b, env, context)
    } else {
        // (not upstream) with `b`'s own attributes, given back afterwards
        let mut state = brep_p2::ArenaNotifyState::with_attributes_of(b);
        let r = f(b, &mut state.env(context), None);
        let restored = state.restore_attributes(b);
        let r = r?;
        restored?;
        Ok(r)
    }
}

/// Runs the `topology.brep_p3` edit `f` of `b` with the caller's notification
/// environment. Every entry point reaching one passes its environment (a plain entry
/// point's is [`plain_edit`]'s); without one the edit is a plain edit of its own.
pub fn with_p3_notifications<R>(
    k: &mut Kernel,
    b: &mut Brep,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    f: impl FnOnce(&mut Kernel, &mut Brep, &mut EditNotifyEnv<'_>) -> Result<R>,
) -> Result<R> {
    match notifications {
        Some(env) => f(k, b, env),
        None => plain_edit(k, b, f),
    }
}

/// A plain entry point's edit (the caller keeps no notification state of its own):
/// `edit` runs with the kernel's identities for `b`'s objects
/// ([`crate::topology::brep::p3::with_kernel_callbacks`]: `b`'s serial in the kernel
/// context's identity domain, so two B-reps' objects never share a key), notifying
/// through the kernel context's callbacks, lent to the edit. One environment covers
/// the whole edit, so every object keeps one identity in it. A plain entry point
/// called inside another lent edit is refused before anything changes.
pub fn plain_edit<R>(
    k: &mut Kernel,
    b: &mut Brep,
    edit: impl FnOnce(&mut Kernel, &mut Brep, &mut EditNotifyEnv<'_>) -> Result<R>,
) -> Result<R> {
    crate::topology::brep::p3::with_kernel_callbacks(k, b, edit)
}

pub fn require_editing(enabled: bool) -> Result<()> {
    if enabled {
        Ok(())
    } else {
        Err(SolidError::topology(OP, TopologyFailure::EditingDisabled))
    }
}

/// A named cause of this module's operation.
#[track_caller]
pub fn named(failure: TopologyFailure) -> SolidError {
    Failure::new(OP, failure).into_error()
}

/// A defect ([`TopologyFailure::Defect`]) with the status `SM_ERR` of the `SER` it
/// replaces.
#[track_caller]
pub fn defect(why: &'static str) -> SolidError {
    named(TopologyFailure::Defect { why })
}

/// A defect of the B-rep's own links ([`TopologyFailure::Defect`]), `why` saying which link
/// is missing, with the status `SM_ERR_NULL_POINTER` of the `NER` it replaces.
#[track_caller]
pub fn broken_link(why: &'static str) -> SolidError {
    Failure::new(OP, TopologyFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// `failure`, with the error a step before it ignored as its cause when there is one
/// (`docs/failure-codes-and-reproduction.md` §6, rule 6).
#[track_caller]
pub fn caused(failure: TopologyFailure, ignored: Option<SolidError>) -> SolidError {
    let f = Failure::new(OP, failure);
    match ignored {
        Some(e) => f.caused_by(e),
        None => f,
    }
    .into_error()
}

/// [`crate::error::ignored`], keeping the first error it ignores in `first` (to be the
/// cause of the failure that follows, [`caused`]).
pub fn ignored_keeping<T>(r: Result<T>, first: &mut Option<SolidError>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) => {
            crate::error::ignored(Err::<T, _>(e.clone()))?;
            first.get_or_insert(e);
            Ok(None)
        }
    }
}

/// Why a shell has no region.
pub const SHELL_NO_REGION: &str =
    "a shell has no region, though the kernel puts every shell of a B-rep in a region";
/// Why a vertex use has no vertex.
pub const VU_NO_V: &str =
    "a vertex use has no vertex, though the kernel makes every vertex use on its vertex";
/// Why the deleted edge has no far vertex.
pub const NO_FAR_VERTEX: &str = "the deleted edge has no vertex at its far end, though it is one of \
     the vertex's two edges and the kernel makes every edge with a vertex use at each end";
/// Why a face has no face use on a side.
const FACE_NO_FU: &str =
    "a face has no face use on one side, though the kernel makes every face with its two";
/// Why a face `surface_owners` listed has no surface.
pub const SURFACE_OWNER_NO_SURFACE: &str =
    "a face surface_owners listed has no surface, though it lists only faces with a surface";
/// Why a face use has no shell.
const FU_NO_SHELL: &str =
    "a face use has no shell, though the kernel puts every face use of a B-rep in a shell";

/// The position, tolerance and temporary-edge length threshold calculated before
/// `CombineCoincidentVertices` modifies topology (`SM_USE_OLDTOL`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoincidentVertexTarget {
    /// Position of the vertex with more incident edges; ties keep the survivor.
    pub point: Point3,
    /// The tolerance assigned after combining the vertices.
    pub tolerance: f64,
    /// `dMinDist`, used when deciding whether a common edge is short enough to squeeze.
    pub minimum_edge_length: f64,
}

/// Computes the initial old-tolerance stage of `CombineCoincidentVertices`.
/// Does not edit either vertex. Distances and the strict edge-count/tolerance
/// comparisons retain the native operation order.
pub fn coincident_vertex_target(
    b: &Brep,
    survivor: VertexId,
    deleted: VertexId,
) -> Result<CoincidentVertexTarget> {
    let edges = vertex::edges(b, survivor, None)?;
    let edges2 = vertex::edges(b, deleted, None)?;
    let s = b.vertex(survivor)?;
    let d = b.vertex(deleted)?;
    let mut point = s.point;
    let mut min_dist = point.distance(d.point);
    if min_dist > d.tolerance {
        let doubled = 2.0 * min_dist;
        min_dist = doubled;
    } else {
        min_dist += d.tolerance;
    }
    let mut tolerance = max2(s.tolerance, min_dist);
    if edges2.len() > edges.len() {
        min_dist = point.distance(d.point);
        if min_dist > s.tolerance {
            let doubled = 2.0 * min_dist;
            min_dist = doubled;
        } else {
            min_dist += s.tolerance;
        }
        point = d.point;
        tolerance = max2(d.tolerance, min_dist);
    }
    Ok(CoincidentVertexTarget {
        point,
        tolerance,
        minimum_edge_length: min_dist,
    })
}

/// The existing topology notification environment: real records, attributes,
/// context and entity-to-object mapping, shared with edge editing.
pub(crate) use crate::topology::edge::NotifyEnv as EditNotifyEnv;

/// A check of the imprinted squeeze that fails answers "do not squeeze": the edge is
/// kept, as the ordinary combine keeps it, so the squeeze adds no failure. A
/// cancellation still stops.
pub fn keep_edge_on_error(check: Result<bool>) -> Result<bool> {
    match check {
        Err(e) if e.is_cancelled() => Err(e),
        Err(_) => Ok(false),
        ok => ok,
    }
}

/// Enclose the imprinted curve from its closer endpoint. Squeezing this edge
/// keeps both preflight vertex positions, which now coincide, and their zone.
/// The exact endpoint lies within its evaluation rounding of the evaluated one
/// ([`Curve::ends_with_rounding`]); a kind without that bound is not squeezed.
pub fn imprinted_edge_in_vertex_zone(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    edge_tolerance: f64,
    target: CoincidentVertexTarget,
) -> Result<bool> {
    use crate::geom::certified::{next_down, next_up};
    use crate::nurbs::math::gamma;

    k.check_cancelled(OP)?;
    let Some((from, to, rounding)) = curve.ends_with_rounding(k, interval)? else {
        return Ok(false);
    };
    let a = target.point.distance(from);
    let z = target.point.distance(to);
    let anchor = match (a <= edge_tolerance, z <= edge_tolerance) {
        (true, false) if z.is_finite() => a,
        (false, true) if a.is_finite() => z,
        _ => return Ok(false),
    };
    let zone = next_down(target.tolerance + edge_tolerance);
    if !(zone.is_finite() && zone > 0.0) {
        return Ok(false);
    }
    let length = curve.length_bound(k, interval, edge_tolerance)?.upper;
    let reach = next_up(length + next_up(next_up(anchor + rounding) * (1.0 + gamma(8))));
    Ok(reach <= zone)
}

pub fn remove_vertexuse(b: &mut Brep, vertex: VertexId, vu: VertexuseId) -> Result<()> {
    if b.vertexuse(vu)?.vertex != Some(vertex) {
        return Err(defect(
            "the vertex use to move is not on the vertex, though every caller took it from \
             that vertex's list or a shell of it",
        ));
    }
    let index = b
        .vertex(vertex)?
        .vertexuses
        .iter()
        .position(|&id| id == vu)
        .ok_or_else(|| {
            defect(
                "the vertex does not list a vertex use linked to it, though the kernel lists \
                 every vertex use on the vertex it links it to",
            )
        })?;
    b.vertex_mut(vertex)?.vertexuses.remove(index);
    b.vertexuse_mut(vu)?.vertex = None;
    Ok(())
}

pub fn post_insert_vertexuse(b: &mut Brep, vertex: VertexId, vu: VertexuseId) -> Result<()> {
    b.vertex(vertex)?;
    if b.vertexuse(vu)?.vertex.is_some() {
        return Err(defect(
            "the vertex use to move is still on a vertex, though every caller has just \
             removed it from its vertex",
        ));
    }
    b.vertex_mut(vertex)?.vertexuses.push(vu);
    b.vertexuse_mut(vu)?.vertex = Some(vertex);
    Ok(())
}

pub fn set_vertex_point(
    k: &mut Kernel,
    b: &mut Brep,
    vertex: VertexId,
    point: Point3,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    with_notifications(
        b,
        notifications,
        Some(&mut k.context),
        |b, env, fallback| {
            // `SmVertex::SetPoint` returns void: its notification statuses are dropped.
            crate::error::ignore_status(vertex::set_point(
                b,
                vertex,
                point,
                env.records,
                env.attributes,
                env.context.as_deref_mut().or(fallback),
                (env.key_of)(crate::error::EntityRef::Vertex(vertex)),
                &|vu| (env.key_of)(crate::error::EntityRef::Vertexuse(vu)),
            ))
        },
    )
}

/// The surviving edge either extends its own curve or takes the joined curve.
pub struct VertexJoin {
    pub survivor: EdgeId,
    pub deleted: EdgeId,
    pub curve: Option<Curve>,
    pub interval: Extent1d,
}

///
/// `between_curves` (#30988): the two edges may meet at different parameters of their curves
/// ([`vertex::is_topological_vertex_between_curves`]). Where they do and either is not
/// straight, the deleted edge's far parameter is not one of the surviving curve's, so the
/// surviving curve is not extended to it: the two curves' copies are joined as plain
/// B-splines, once [`junction_speeds`] has found them one curve through the vertex and
/// [`match_speed`] has matched their speeds there. Where they meet at one parameter, either is
/// not straight, and the survivor's curve does not run on over the deleted edge, they must be
/// one curve as well. Two straight edges keep upstream's reading, as upstream joins them at any
/// parameters.
pub fn prepare_vertex_join(
    k: &Kernel,
    b: &Brep,
    vertex: VertexId,
    edge: Option<EdgeId>,
    between_curves: bool,
) -> Result<VertexJoin> {
    let edges = vertex::edges(b, vertex, None)?;
    let [first, last] = edges.as_slice() else {
        return Err(named(TopologyFailure::VertexNotOnTwoEdges {
            edges: edges.len(),
        }));
    };
    let deleted = if let Some(edge) = edge {
        edge
    } else {
        let length1 = edge_curve(b, *first)?
            .approximate_length(k, &b.edge(*first)?.interval, 5, false)?
            .0;
        let length2 = edge_curve(b, *last)?
            .approximate_length(k, &b.edge(*last)?.interval, 5, false)?
            .0;
        if length2 < length1 {
            *last
        } else {
            *first
        }
    };
    if deleted != *first && deleted != *last {
        return Err(named(TopologyFailure::EdgeNotOnVertex));
    }
    let survivor = if *first == deleted { *last } else { *first };
    // Reject closed edges before `apply_vertex_join` mutates `survivor`: `squeeze_edge`
    // refuses closed loops (`TopologyFailure::ClosedEdge`), and failing after
    // `set_joined_edge_curve` would leave `survivor` with a replaced curve and cleared UV
    // trims (#30924).
    if crate::topology::edge::is_closed(b, deleted)?
        || crate::topology::edge::is_closed(b, survivor)?
    {
        return Err(named(TopologyFailure::ClosedEdge));
    }
    let join_survivor = crate::topology::edge::start_vertex(b, survivor)? != Some(vertex);
    let join_deleted = crate::topology::edge::start_vertex(b, deleted)? != Some(vertex);
    let max_gap = crate::math::max3(
        b.edge(survivor)?.tolerance,
        b.edge(deleted)?.tolerance,
        b.vertex(vertex)?.tolerance,
    );
    let survivor_interval = b.edge(survivor)?.interval;
    let deleted_interval = b.edge(deleted)?.interval;
    // Not upstream (#30988): between curves, two edges not both straight must be one curve
    // through the vertex ([`junction_speeds`]) at any parameters, unless the survivor's own
    // curve runs on over the deleted edge (`same_geometry` below).
    let curved = between_curves && !(is_straight(k, b, deleted)? && is_straight(k, b, survivor)?);
    // Not upstream (#30988): the surviving curve is read at the deleted edge's parameters,
    // which are its own only where both edges meet at one parameter (or both are straight,
    // as upstream reads them).
    let one_parameter = !curved || {
        let at_vertex = |join_end: bool, interval: Extent1d| {
            if join_end {
                interval.max()
            } else {
                interval.min()
            }
        };
        crate::geom::tol::are_same(
            at_vertex(join_deleted, deleted_interval),
            at_vertex(join_survivor, survivor_interval),
        )
    };
    // Curves in separate arena records are distinct owned values. Equal owner
    // metadata does not prove native pointer identity. Shared native geometry
    // cannot currently be represented by these slots; do not guess aliasing from
    // that metadata. Coincidence classification still handles equal geometry.
    let mut same_geometry = false;
    if one_parameter {
        let delete_curve = edge_curve_with_tolerance(b, deleted)?;
        let survive_curve = edge_curve_with_tolerance(b, survivor)?;
        let deleted_range = delete_curve.natural_interval();
        let survivor_range = survive_curve.natural_interval();
        // The native overload defaults bSnapToEnds to TRUE. Its additional-work
        // output is unused by this caller.
        let coincidence = delete_curve.global_coincidence_checker::<JoinCurve>(
            k,
            &deleted_range,
            &survive_curve,
            &survivor_range,
            0.001,
            true,
            [
                Some(JoinCurve::Deleted(deleted_range)),
                Some(JoinCurve::Survivor(survivor_range)),
            ],
        )?;
        if let [solution] = coincidence.solutions.as_slice() {
            if solution.solution_type == crate::geom::solution_array::SolutionType::RangeOfValues {
                // each end's parameters on the deleted and the surviving curve
                let [ds0, ss0, ..] = solution.start.parameters;
                let [ds1, ss1, ..] = solution.end.parameters;
                if (ds1 - ds0) * (ss1 - ss0) > 0.0 {
                    let far = if join_deleted {
                        deleted_interval.min()
                    } else {
                        deleted_interval.max()
                    };
                    if survivor_range.contains_value(far, crate::math::EFF_ZERO) {
                        let far_vertex =
                            crate::topology::edge::other_vertex(b, deleted, Some(vertex))?
                                .ok_or_else(|| broken_link(NO_FAR_VERTEX))?;
                        let point = b.vertex(far_vertex)?.point;
                        // Native ignores EvaluatePoint's status (SM_UNDEF_DOUBLE on
                        // failure); it is passed on here (WR-658).
                        let evaluated = survive_curve.evaluate_point(k, far)?;
                        if evaluated.closer_than(max_gap, point) {
                            same_geometry = true;
                        }
                    }
                }
            }
        }
    }
    let (curve, interval) = if same_geometry {
        let far = if join_survivor {
            deleted_interval.max()
        } else {
            deleted_interval.min()
        };
        let mut interval = survivor_interval;
        interval.add_value(far);
        (None, interval)
    } else {
        // Upstream casts each copy to `SmBSplineCurve` and calls `Trim` through the
        // result unchecked, so an edge curve of another kind (an `SmCrvOnSurf`) is a null
        // dereference (WR-598). Here such a curve is not joined: the routine's silent
        // error, with nothing changed yet (the fork's tangency-labs/smlib@829b982). A curve
        // on a B-spline surface along a constant-u or constant-v UV line is joined as that
        // iso curve. The joined edge is the survivor, with its tolerance.
        let joined_tolerance = b.edge(survivor)?.tolerance;
        let Some(mut deleted_copy) =
            exact_bspline_of_edge(k, b, deleted, deleted_interval, joined_tolerance)?
        else {
            return Err(named(TopologyFailure::EdgeCurveNotJoinable {
                entity: Some(crate::error::EntityRef::Edge(deleted)),
            }));
        };
        let Some(mut surviving_copy) =
            exact_bspline_of_edge(k, b, survivor, survivor_interval, joined_tolerance)?
        else {
            return Err(named(TopologyFailure::EdgeCurveNotJoinable {
                entity: Some(crate::error::EntityRef::Edge(survivor)),
            }));
        };
        if !one_parameter {
            surviving_copy = plain_bspline(surviving_copy)?;
            deleted_copy = plain_bspline(deleted_copy)?;
            let speeds = junction_speeds(
                &surviving_copy,
                join_survivor,
                &deleted_copy,
                join_deleted,
                edge_length(k, b, deleted, deleted_interval)?,
                max_gap,
            )?;
            match_speed(&mut deleted_copy, speeds)?;
        } else if curved {
            // at one parameter, where the survivor's curve does not run on over the deleted
            // edge: a line and an arc met there tangent are two curves all the same. The
            // copies checked are the ones joined, as plain B-splines, so a circle's arc joins
            // a spline piece of its circle as where the parameters differ.
            surviving_copy = plain_bspline(surviving_copy)?;
            deleted_copy = plain_bspline(deleted_copy)?;
            junction_speeds(
                &surviving_copy,
                join_survivor,
                &deleted_copy,
                join_deleted,
                edge_length(k, b, deleted, deleted_interval)?,
                max_gap,
            )?;
        }
        let mut join_failure = None;
        if ignored_keeping(
            join_copied_curves(
                k,
                &mut surviving_copy,
                join_survivor,
                &mut deleted_copy,
                join_deleted,
                max_gap,
            ),
            &mut join_failure,
        )?
        .is_none()
        {
            return Err(caused(TopologyFailure::CurvesNotJoined, join_failure));
        }
        remove_join_knot(&mut surviving_copy, b.vertex(vertex)?.point, max_gap)?;
        if let Some(analytic) =
            surviving_copy.create_analytic_curve(k, &surviving_copy.natural_interval())?
        {
            surviving_copy = analytic;
        }
        // Not upstream (#30988): between curves, where a piece is not straight, a joined curve
        // that is would have dropped it (the B-spline join's line test, made at the gap, takes
        // a short arc running on from a line for a line and joins the chord): two curves
        if curved {
            let strict =
                crate::math::min2(b.edge(survivor)?.tolerance, b.edge(deleted)?.tolerance) / 1000.0;
            if surviving_copy
                .is_line(k, vertex::IS_LINE_SAMPLES, strict)?
                .is_some()
            {
                return Err(named(TopologyFailure::CurvesNotOneCurve));
            }
        }
        let interval = surviving_copy.natural_interval();
        (Some(surviving_copy), interval)
    };
    Ok(VertexJoin {
        survivor,
        deleted,
        curve,
        interval,
    })
}

pub fn joined_line_ends(k: &Kernel, curve: &Curve, interval: Extent1d) -> Result<Option<[Point3; 2]>> {
    if !matches!(curve.kind(), crate::curve::curve::CurveKind::Line(_)) {
        return Ok(None);
    }
    Ok(Some([
        curve.evaluate_point(k, interval.min())?,
        curve.evaluate_point(k, interval.max())?,
    ]))
}

/// The outward-rounded distance an edge must cover, and the vertex tolerance that covers it.
pub fn joined_line_end_gaps(k: &Kernel, point: Point3, ends: [Point3; 2]) -> (f64, f64) {
    let rounded = |q: Point3| {
        point.distance(q) + crate::nurbs::math::gamma(8) * (point.length() + q.length())
    };
    let gap = rounded(ends[0]).min(rounded(ends[1]));
    (gap, crate::geom::tol::zone_tol3d(k, 2.0 * gap))
}

/// Not upstream (#15718): an edge that took over a deleted topological vertex's two edges
/// (`DeleteTopologicalVertex`), when its curve is a line, covers the gaps the join left.
/// Both joins accept a far vertex within the largest of the three tolerances: the extension
/// of the survivor's curve to it, and the join of the two curves' copies, which
/// `CreateAnalyticCurve` may read back as one line through neither copy's far end exactly.
/// Its tolerance grows to the distance from each of its vertices to the nearer end of its
/// curve, and each vertex's tolerance to twice its gap (`AssertValid` checks half of it).
/// Each gap is a distance between two computed points plus its rounding
/// (`docs/validity-and-tolerances.md` §8, a construction's bound). An edge within its
/// tolerances, or no longer in the B-rep, is left as it is. The cleanups run it once their
/// deletions are done, so a grown tolerance never lets a later join accept a farther vertex.
///
/// # Errors
///
/// [`TopologyFailure::JoinedVertexReaches`](crate::error::topology::TopologyFailure::JoinedVertexReaches)
/// at the vertex when a grown vertex tolerance would reach the far vertex of one of its
/// edges (a tube may not reach an entity it does not bound), that vertex taken at its own
/// grown tolerance when it grows too, naming the tolerance needed and the one that fits;
/// nothing is grown then; those of the topology walks and the curve evaluations.
pub fn cover_joined_line_gaps(k: &Kernel, b: &mut Brep, e: EdgeId) -> Result<()> {
    use crate::boolean::topology_intersector::p1::{first_reaching, Growth};
    use crate::nurbs::math::gamma;
    if !b.edge_list().contains(&e) {
        return Ok(());
    }
    let ed = b.edge(e)?;
    let Some(curve) = ed.curve.as_ref() else {
        return Ok(());
    };
    let Some(ends) = joined_line_ends(k, curve, ed.interval)? else {
        return Ok(());
    };
    let edge_tolerance = ed.tolerance;
    let (Some(start), Some(end)) = (
        crate::topology::edge::start_vertex(b, e)?,
        crate::topology::edge::end_vertex(b, e)?,
    ) else {
        return Ok(());
    };
    if start == end {
        return Ok(());
    }
    let mut grow = Vec::new();
    let mut edge_gap: f64 = 0.0;
    for v in [start, end] {
        let point = b.vertex(v)?.point;
        let (gap, tolerance) = joined_line_end_gaps(k, point, ends);
        edge_gap = edge_gap.max(gap);
        if tolerance > b.vertex(v)?.tolerance {
            grow.push((v, point, tolerance));
        }
    }
    let gapped = edge_gap > edge_tolerance;
    if !gapped && grow.is_empty() {
        return Ok(());
    }
    let mut growths = Vec::new();
    for &(v, point, tolerance) in &grow {
        let mut reach = Vec::new();
        for other in vertex::edges(b, v, None)? {
            let far = crate::topology::edge::other_vertex(b, other, Some(v))?;
            if let Some(far) = far.filter(|&f| f != v) {
                let f = b.vertex(far)?;
                // the distance less its rounding: a lower bound
                let apart =
                    point.distance(f.point) - gamma(8) * (point.length() + f.point.length());
                reach.push((Some(far), apart, f.tolerance));
            }
        }
        growths.push(Growth {
            vertex: v,
            tolerance,
            reach,
        });
    }
    // both ends may grow: each is judged against the other's grown tolerance, and both
    // apply or neither (a NaN distance passes no test and refuses)
    if let Some((v, needed, fits_below)) = first_reaching(&growths) {
        return Err(SolidError::topology_at(
            OP,
            TopologyFailure::JoinedVertexReaches { needed, fits_below },
            crate::EntityRef::Vertex(v),
        ));
    }
    crate::topology::edge::set_tolerance(b, e, edge_gap, true, false)?;
    for (v, _, tolerance) in grow {
        vertex::set_tolerance(b, v, tolerance, true, true)?;
    }
    Ok(())
}

/// The edge's curve as a B-spline over the edge's interval, running the curve's way, to
/// join it with its neighbour (the fork's `sm_ExactBSplineOfEdge`, tangency-labs/smlib@829b982):
/// a curve of an `SmBSplineCurve` kind (lines and conics included) copied and trimmed, as
/// upstream does. A curve on a B-spline-kind surface whose UV curve is a line of exactly
/// constant u or v (the seam an extrusion leaves on its wall) is that surface's iso
/// curve over the stretch, which is the same curve exactly (WR-598); on a procedural
/// blend, which evaluates its definition rather than its net, only while the net's
/// certified bound is within `tolerance`, the joined edge's. Any other curve is `None`;
/// upstream dereferences the null cast instead. Import seam completion also uses this
/// extraction at tolerance zero, then maps the iso's parameter back onto its edge interval.
pub fn exact_bspline_of_edge(
    k: &Kernel,
    b: &Brep,
    edge: EdgeId,
    interval: Extent1d,
    tolerance: f64,
) -> Result<Option<Curve>> {
    use crate::curve::curve::p2::{BSPLINE_CURVE_TYPE, LINE_TYPE};
    use crate::curve::curve::CurveKind;
    let curve = edge_curve(b, edge)?;
    if curve.is_kind_of(BSPLINE_CURVE_TYPE) {
        let mut copy = curve.copy(k)?;
        let mut interval = interval;
        // may snap the interval by tol to existing knots
        copy.trim(
            k,
            &mut interval,
            crate::nurbs::b_spline_curve_n_lib::TrimMode::Notify,
        )?;
        return Ok(Some(copy));
    }
    let CurveKind::CrvOnSurf(cos) = curve.kind() else {
        return Ok(None);
    };
    let uv_curve = cos.uv_curve();
    if !uv_curve.is_kind_of(LINE_TYPE) {
        return Ok(None);
    }
    let surface = cos.surface();
    if !surface.is_kind_of(crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE)? {
        return Ok(None);
    }
    // The iso curve is cut from the surface's net. A curve on a surface evaluates what the
    // surface evaluates: a procedural blend its definition S (`Surface::evaluate` reads the
    // net only inside a `NetScope`), every other B-spline kind its net, a screw sweep's
    // wall and a blend face kept beside a B-spline net included (`SurfaceKind::BSpline`).
    // On a net the iso curve is the edge's curve exactly. On a procedural blend it lies
    // within the net's certified bound `|B - S| <= bound` of the edge, so it is joined only
    // while that bound is within the joined edge's tolerance; the tolerance is never
    // widened to admit it.
    if let crate::surface::surface::SurfaceKind::ProceduralBlend(blend) = surface.kind() {
        if !bound_within_tolerance(blend.def.bound, tolerance) {
            return Ok(None);
        }
    }
    let a = uv_curve.evaluate_point(k, interval.min())?;
    let bb = uv_curve.evaluate_point(k, interval.max())?;
    // Only an exactly constant coordinate makes the iso curve the edge's curve: a UV
    // line that drifts by du moves up to |dS/du| du in space, which nothing here bounds
    // (the fork accepted a drift of EFF_ZERO times the domain's length).
    let (iso, iso_value, from, to) = if a.x == bb.x {
        (
            crate::nurbs::b_spline_surface::SurfParamType::U,
            a.x,
            a.y,
            bb.y,
        )
    } else if a.y == bb.y {
        (
            crate::nurbs::b_spline_surface::SurfParamType::V,
            a.y,
            a.x,
            bb.x,
        )
    } else {
        return Ok(None);
    };
    let trim = if iso == crate::nurbs::b_spline_surface::SurfParamType::U {
        crate::geom::extent2d::Extent2d::from_bounds(
            iso_value,
            crate::math::min2(from, to),
            iso_value,
            max2(from, to),
        )
    } else {
        crate::geom::extent2d::Extent2d::from_bounds(
            crate::math::min2(from, to),
            iso_value,
            max2(from, to),
            iso_value,
        )
    };
    let mut iso_curve = surface
        .create_iso_parametric_curve(k, iso, iso_value, 0.0, Some(&trim), false)?
        .curve;
    if to < from {
        let natural = iso_curve.natural_interval();
        iso_curve.reverse_parameterization(k, &natural)?;
    }
    Ok(Some(iso_curve))
}

/// Whether a net's certified distance `bound` from its definition is within `tolerance`
/// (WR-598's join on a procedural blend). Both are compared as they are: the bound is
/// already an outward-rounded enclosure, and `<=` on two finite doubles is exact. A NaN
/// on either side is not within.
pub fn bound_within_tolerance(bound: f64, tolerance: f64) -> bool {
    bound
        .partial_cmp(&tolerance)
        .is_some_and(std::cmp::Ordering::is_le)
}

/// The curve of `edge`.
pub fn edge_curve(b: &Brep, edge: EdgeId) -> Result<&Curve> {
    b.edge(edge)?
        .curve
        .as_ref()
        .ok_or_else(|| named(TopologyFailure::EdgeWithoutCurve))
}

/// An evaluation copy of the edge's curve carrying the edge's tolerance
/// ([`Curve::set_owner_zone_tol_3d`]), so the caches its solves build use it as
/// upstream's over the edge-owned curve (`SmTol::GetApproxTol3d(&m_crCurve)`).
fn edge_curve_with_tolerance(b: &Brep, edge: EdgeId) -> Result<Curve> {
    let mut curve = edge_curve(b, edge)?.clone_for_evaluation()?;
    curve.set_owner_zone_tol_3d(Some(b.edge(edge)?.tolerance));
    Ok(curve)
}

/// The two curves of `DeleteTopologicalVertex`'s coincidence check as its solutions
/// name them (upstream's `pDeleteCurve`, `pSurviveCurve`), with the natural interval
/// `IdenticalSolutions` reads through them (`SmCurve::GetNaturalInterval`).
#[derive(Clone, Copy, PartialEq)]
pub enum JoinCurve {
    Deleted(Extent1d),
    Survivor(Extent1d),
}
impl crate::geom::solution_array::SolutionObject for JoinCurve {
    fn kind(&self) -> crate::geom::solution_array::ObjectKind {
        crate::geom::solution_array::ObjectKind::Curve
    }
    fn natural_interval(&self) -> Option<Extent1d> {
        match self {
            Self::Deleted(range) | Self::Survivor(range) => Some(*range),
        }
    }
}
/// Whether the edge's curve is straight, as [`vertex::is_topological_vertex`] tells a line.
fn is_straight(k: &Kernel, b: &Brep, e: EdgeId) -> Result<bool> {
    let tolerance = b.edge(e)?.tolerance;
    Ok(edge_curve(b, e)?
        .is_line(k, vertex::IS_LINE_SAMPLES, tolerance / 1000.0)?
        .is_some())
}

/// Not upstream (#30988): `curve`, a copy of a B-spline kind (a line, a conic, a B-spline), as
/// a plain B-spline on its NURB, so that [`join_copied_curves`] joins it whatever kind the
/// other curve is (a line joins only a line running on from it, a conic only a conic).
fn plain_bspline(mut curve: Curve) -> Result<Curve> {
    Ok(Curve::from(bspline_curve_base_mut(&mut curve)?.copy()))
}

/// The approximate length of `edge` over `interval`, as [`junction_speeds`] reads it.
fn edge_length(k: &Kernel, b: &Brep, edge: EdgeId, interval: Extent1d) -> Result<f64> {
    Ok(edge_curve(b, edge)?
        .approximate_length(k, &interval, 5, false)?
        .0)
}

/// Not upstream (#30988): checks that the plain B-spline copies `survivor` and `deleted`
/// ([`plain_bspline`]) run on as one curve through their junction (`survivor_end`,
/// `deleted_end`: whether each meets it at its end), and gives their speeds there (the
/// survivor's, the deleted copy's). Over the deleted edge's `length`, the deleted curve strays
/// from the survivor's osculating circle by about `|Δt| length + |Δκ| length² / 2` (`Δt`
/// between their unit tangents through the junction, `Δκ` between their curvature vectors);
/// that must be within `gap`. So their tangents may differ by up to `gap / length` radians: a
/// turn the joined edge's tolerance covers, not a C1 junction. A line running tangent into an
/// arc, or a kink within the vertex test's angle, is not one curve:
/// [`TopologyFailure::CurvesNotOneCurve`]. Two curves alike to second order there pass; their
/// join is exact all the same.
fn junction_speeds(
    survivor: &Curve,
    survivor_end: bool,
    deleted: &Curve,
    deleted_end: bool,
    length: f64,
    gap: f64,
) -> Result<(f64, f64)> {
    let (s1, s2) = junction_derivatives(survivor, survivor_end)?;
    let (d1, d2) = junction_derivatives(deleted, deleted_end)?;
    let not_one = || named(TopologyFailure::CurvesNotOneCurve);
    let (Some((s_speed, s_unit)), Some((d_speed, d_unit))) =
        (s1.length_and_unit(), d1.length_and_unit())
    else {
        return Err(not_one());
    };
    // the curvature vector `(d1 x d2) x d1 / |d1|^4`, the same either way along the curve
    let curvature = |d1: Vec3, d2: Vec3, speed: f64| {
        let square = speed * speed;
        d1.cross(d2).cross(d1) / (square * square)
    };
    // both unit tangents pointing from the survivor into the deleted curve
    let s_out = if survivor_end { s_unit } else { -s_unit };
    let d_in = if deleted_end { -d_unit } else { d_unit };
    let turn = s_out.distance(d_in) * length;
    let bend =
        curvature(s1, s2, s_speed).distance(curvature(d1, d2, d_speed)) * length * length / 2.0;
    if !bound_within_tolerance(turn + bend, gap) {
        return Err(not_one());
    }
    Ok((s_speed, d_speed))
}

/// A copy [`plain_bspline`] made of the first and second derivatives at its end (`at_end`) or
/// start.
fn junction_derivatives(c: &Curve, at_end: bool) -> Result<(Vec3, Vec3)> {
    use crate::curve::curve::CurveKind;
    let CurveKind::BSpline(c) = c.kind() else {
        return Err(broken_link(NOT_PLAIN));
    };
    let interval = c.natural_interval();
    let t = if at_end {
        interval.max()
    } else {
        interval.min()
    };
    match c.evaluate(t, 2, at_end, false)?.as_slice() {
        [_, d1, d2] => Ok((*d1, *d2)),
        _ => Err(defect(
            "a B-spline evaluation asked for two derivatives gave another number",
        )),
    }
}

/// Not upstream (#30988): the plain B-spline copy `deleted` with its knots rescaled so its speed
/// at the junction is the survivor's (`speeds`: the survivor's, its own, from
/// [`junction_speeds`]). The join keeps each span's length, so the joined curve's first
/// derivative there differs only by the turn [`junction_speeds`] admits (none where the two are
/// one curve), and [`remove_join_knot`] can merge two pieces of one span.
fn match_speed(deleted: &mut Curve, (s_speed, d_speed): (f64, f64)) -> Result<()> {
    use crate::curve::curve::CurveKind;
    let CurveKind::BSpline(d) = deleted.kind_mut() else {
        return Err(broken_link(NOT_PLAIN));
    };
    let interval = d.natural_interval();
    let Some(nurb) = d.gw_nurb() else {
        return Err(broken_link(NOT_PLAIN));
    };
    let mut nurb = nurb.clone();
    let start = interval.min();
    nurb.reparam_to_interval(crate::nurbs::geom::Interval {
        ul: start,
        ur: start + interval.length() * d_speed / s_speed,
    })?;
    d.set_from_gw_nurb(Some(&nurb))
}

/// The defect where a copy [`junction_speeds`] or [`match_speed`] takes is of another kind.
const NOT_PLAIN: &str =
    "a copy the junction check takes is not a plain B-spline, though plain_bspline made it";

fn join_copied_curves(
    k: &Kernel,
    survivor: &mut Curve,
    survivor_end: bool,
    deleted: &mut Curve,
    deleted_end: bool,
    gap: f64,
) -> Result<()> {
    use crate::curve::curve::CurveKind;
    let owner = survivor.owner();
    match survivor.kind_mut() {
        CurveKind::Line(line) => line.join_with(
            u64::from(survivor_end),
            deleted,
            u64::from(deleted_end),
            Some(gap),
        ),
        CurveKind::Ellipse(ellipse) => ellipse.join_with(
            k,
            u64::from(survivor_end),
            deleted,
            u64::from(deleted_end),
            Some(gap),
            owner,
        ),
        _ => bspline_curve_base_mut(survivor)?.join_with(
            k,
            survivor_end,
            bspline_curve_base_mut(deleted)?,
            deleted_end,
            Some(gap),
        ),
    }
}
/// Not upstream: merges the two Bezier spans a join of two B-spline curves left at the
/// deleted vertex `at` into one when they are pieces of one polynomial (or rational)
/// span, so the joined curve has no knot there.
///
/// `CreateByJoining` keeps the junction as a knot of full multiplicity. Where the two
/// edges were pieces of one curve (an operand edge split by the imprint, the piece past
/// the split merged back once the split vertex is redundant) that knot is removable: the
/// joined curve is the original one. Left in, it bounds a span as short as the deleted
/// edge, which can be shorter than the tolerance: its control points then coincide
/// (`SmBSplineCurve` test 15) and the UV trim curves made from it fail the polar
/// conversion test, so the merged body is not valid.
///
/// Knot removal (Tiller 1992; The NURBS Book, algorithm A5.8) divides by the short
/// span's length and cannot tell a removable knot from a corner when that span is
/// 1e-7 of the curve. The merge here extrapolates the longer span over the shorter one
/// instead (de Casteljau at a parameter just outside the span, well conditioned since
/// the step is small), and keeps it only when the shorter span is its piece: the same
/// weights to 1e-9 and control points within a thousandth of `max_gap`. Only spans that
/// are whole Bezier segments are merged (the knots at their far ends have full
/// multiplicity, as the canonical arcs and the intersection curves have them); a
/// junction that is a real corner keeps its knot.
fn remove_join_knot(curve: &mut Curve, at: Point3, max_gap: f64) -> Result<()> {
    use crate::curve::curve::CurveKind;
    let CurveKind::BSpline(base) = curve.kind_mut() else {
        return Ok(());
    };
    let Some(nurb) = base.gw_nurb() else {
        return Ok(());
    };
    let p = nurb.degree();
    let knots = nurb.knots();
    // the interior knot of full multiplicity nearest `at`, within `max_gap` of it
    let mut junction: Option<(usize, f64)> = None;
    let mut first = p + 1;
    while first + p < knots.len() {
        let u = knots.get(first).copied().unwrap_or(f64::NAN);
        let run = knots.iter().skip(first).take_while(|&&x| x == u).count();
        if run == p && first + p + 1 < knots.len() {
            let distance = base.evaluate_point(u)?.distance(at);
            if distance <= max_gap && junction.is_none_or(|(_, d)| distance < d) {
                junction = Some((first, distance));
            }
        }
        first += run.max(1);
    }
    let Some((first, _)) = junction else {
        return Ok(());
    };
    if let Some(merged) = merge_bezier_spans(nurb, first, 1e-3 * max_gap)? {
        base.set_from_gw_nurb(Some(&merged))?;
    }
    Ok(())
}

/// The curve with the two Bezier spans meeting at the knot of multiplicity `p` that
/// starts at index `first` merged into one ([`remove_join_knot`]), or `None` when they
/// are not one span to `tol` or are not whole Bezier segments.
fn merge_bezier_spans(
    nurb: &crate::nurbs::crv_basic::Curve,
    first: usize,
    tol: f64,
) -> Result<Option<crate::nurbs::crv_basic::Curve>> {
    use crate::nurbs::math::{CPoint, NOW};
    let p = nurb.degree();
    let knots = nurb.knots();
    let pw = nurb.cpts();
    // the junction's control point, the first of the left segment's and the knot run
    // after the junction's
    let (Some(junction), Some(hi)) = (first.checked_sub(1), first.checked_add(2 * p)) else {
        return Ok(None);
    };
    let Some(left_start) = junction.checked_sub(p) else {
        return Ok(None);
    };
    let (Some(&u), Some(&ul), Some(&ur)) =
        (knots.get(first), knots.get(junction), knots.get(first + p))
    else {
        return Ok(None);
    };
    // whole Bezier segments: the knots before and after the junction's run are runs of
    // at least the degree
    let full = |range: std::ops::Range<usize>, value: f64| {
        knots
            .get(range)
            .is_some_and(|run| run.iter().all(|&x| x == value))
    };
    if !full(left_start + 1..first, ul) || !full(first + p..hi, ur) {
        return Ok(None);
    }
    let (left_len, right_len) = (u - ul, ur - u);
    if left_len.is_nan() || right_len.is_nan() || left_len <= 0.0 || right_len <= 0.0 {
        return Ok(None);
    }
    let (Some(left), Some(right)) = (
        pw.get(left_start..=junction),
        pw.get(junction..=junction + p),
    ) else {
        return Ok(None);
    };
    // de Casteljau's triangle of `seg` at `t`: the polygons of [0, t] and [t, 1]
    let split = |seg: &[CPoint], t: f64| {
        let mut level = seg.to_vec();
        let mut before = Vec::new();
        let mut after = Vec::new();
        while let (Some(&head), Some(&tail)) = (level.first(), level.last()) {
            before.push(head);
            after.push(tail);
            level = level
                .windows(2)
                .filter_map(|w| match w {
                    [a, b] => Some(CPoint::combine2(1.0 - t, *a, t, *b)),
                    _ => None,
                })
                .collect();
        }
        after.reverse();
        (before, after)
    };
    let s = left_len / (left_len + right_len);
    let (merged, short_again, short) = if right_len >= left_len {
        // the right span run back over the left one: its polygon on [t0, 1]
        let (_, merged) = split(right, -left_len / right_len);
        let (piece, _) = split(&merged, s);
        (merged, piece, left)
    } else {
        let (merged, _) = split(left, (left_len + right_len) / left_len);
        let (_, piece) = split(&merged, s);
        (merged, piece, right)
    };
    if merged.len() != p + 1 || short_again.len() != short.len() {
        return Ok(None);
    }
    for (a, b) in short_again.iter().zip(short) {
        let distance = a.to_euclid().distance(b.to_euclid());
        let weights = if a.w == NOW || b.w == NOW {
            0.0
        } else {
            (a.w / b.w - 1.0).abs()
        };
        if distance.is_nan() || distance > tol || weights.is_nan() || weights > 1e-9 {
            return Ok(None);
        }
    }
    // the merged polygon, its ends the neighbours' points as they are
    let mut cpts = Vec::new();
    cpts.extend_from_slice(pw.get(..=left_start).unwrap_or(&[]));
    cpts.extend(merged.iter().skip(1).take(p.saturating_sub(1)).copied());
    cpts.extend_from_slice(pw.get(junction + p..).unwrap_or(&[]));
    let mut new_knots = Vec::new();
    new_knots.extend_from_slice(knots.get(..first).unwrap_or(&[]));
    new_knots.extend_from_slice(knots.get(first + p..).unwrap_or(&[]));
    Ok(Some(crate::nurbs::crv_basic::Curve::new(
        cpts, p, new_knots,
    )?))
}

/// The `SmBSplineCurve` part of a curve of that kind. A line's NURB is made first when it
/// has none, as upstream's `SmBSplineCurve` methods make it (`GetOrCreateGwNurbPointer`).
pub fn bspline_curve_base_mut(curve: &mut Curve) -> Result<&mut BSplineCurve> {
    use crate::curve::curve::CurveKind;
    let owner = curve.owner();
    match curve.kind_mut() {
        CurveKind::BSpline(base) => Ok(base),
        CurveKind::Line(line) => {
            line.ensure_nurb(owner)?;
            Ok(line.base_mut())
        }
        CurveKind::Ellipse(ellipse) => Ok(ellipse.base_mut()),
        CurveKind::Hyperbola(hyperbola) => Ok(hyperbola.base_mut()),
        CurveKind::Parabola(parabola) => Ok(parabola.base_mut()),
        _ => Err(broken_link(
            "a curve the join takes is of no B-spline kind, though both are copies that \
             exact_bspline_of_edge made of B-spline kinds",
        )),
    }
}
/// `pCurveSurviveCopy->SetOwner(pSurvivingEdge)`: the owner is the edge, named by `b`'s
/// own scheme ([`Brep::owner_identity`]) when that is fixed (`Notify`, `Arena`), else by
/// its identity in the notification environment. The curve's own `SM_NO_CHANGE_OWNER`
/// notification (`SmObject::Notify` on the curve) is not delivered: the curve has no
/// identity to notify under (the module's Deviations; as `topology.brep_p2`'s `SetCurve`
/// helpers).
pub fn set_edge_curve_owner(
    b: &mut Brep,
    edge: EdgeId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    let brep = ObjectRef {
        type_code: crate::geom::a_object::BREP_TYPE,
        key: b.key(),
    };
    with_notifications(b, notifications, None, |b, env, _| {
        let entity = crate::error::EntityRef::Edge(edge);
        let owner = match b.naming() {
            crate::topology::NamingScheme::Notify | crate::topology::NamingScheme::Arena => {
                b.owner_identity(entity)
            }
            crate::topology::NamingScheme::Caller | crate::topology::NamingScheme::Unknown => {
                (env.key_of)(entity)
            }
        };
        let curve = b.edge_mut(edge)?.curve.as_mut().ok_or_else(|| {
            broken_link(
                "the edge has no curve to own, though both callers have just set one on it \
                 (set_joined_edge_curve with a curve)",
            )
        })?;
        let _ = curve.set_owner(Some(owner), Some(brep));
        b.set_geometry_owner_key(crate::error::EntityRef::Edge(edge), Some(owner));
        Ok(())
    })
}
/// `SER(pEU->GetOrCreateUVTrimCurve(pNewCurve))` with the declaration's defaults:
/// no distance or deviation outputs, `bOKToMakeUVTrimCurve = TRUE`.
pub fn get_or_create_uv_trim_curve(
    k: &Kernel,
    b: &mut Brep,
    eu: crate::topology::EdgeuseId,
) -> Result<()> {
    crate::topology::edgeuse::p3::get_or_create_uv_trim_curve(k, b, eu, false, false, true)?.status
}

pub fn shell_is_faceuse_shell(b: &Brep, shell: ShellId) -> Result<bool> {
    Ok(b.shell(shell)?.is_faceuse_shell())
}
pub fn notify_vertex_pre_edit(
    k: &mut Kernel,
    b: &mut Brep,
    vertex: VertexId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    notify_vertex_pre_edit_with_body(k, b, vertex, notifications, None)
}

pub fn notify_vertex_pre_edit_with_body(
    k: &mut Kernel,
    b: &mut Brep,
    vertex: VertexId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    body: Option<ObjectRef>,
) -> Result<()> {
    let brep = body.unwrap_or_else(|| brep_p2::brep_ref(b));
    with_notifications(
        b,
        notifications,
        Some(&mut k.context),
        |b, env, fallback| {
            let this = (env.key_of)(crate::error::EntityRef::Vertex(vertex));
            vertex::notify(
                b,
                vertex,
                env.records,
                env.attributes,
                env.context.as_deref_mut().or(fallback),
                NotifyOperation::PreEdit,
                this,
                [Some(this), Some(brep), None],
                &|vu| (env.key_of)(crate::error::EntityRef::Vertexuse(vu)),
            )
        },
    )
}
/// `pFace->Notify(SM_NO_PRE_EDIT, pFace, this, NULL)` ([`crate::topology::face::p3::notify`]);
/// no caller holds the surface's trimmed surface cache.
pub fn notify_face_pre_edit(
    k: &mut Kernel,
    b: &mut Brep,
    face: FaceId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    notify_face_pre_edit_with_body(k, b, face, notifications, None)
}

pub fn notify_face_pre_edit_with_body(
    k: &mut Kernel,
    b: &mut Brep,
    face: FaceId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    body: Option<ObjectRef>,
) -> Result<()> {
    let brep = body.unwrap_or_else(|| brep_p2::brep_ref(b));
    with_notifications(
        b,
        notifications,
        Some(&mut k.context),
        |b, env, fallback| {
            let this = (env.key_of)(crate::error::EntityRef::Face(face));
            let mut forwarded = crate::topology::edge::NotifyEnv {
                records: env.records,
                attributes: env.attributes,
                context: env.context.as_deref_mut().or(fallback),
                key_of: env.key_of,
            };
            crate::topology::face::p3::notify(
                b,
                face,
                &mut forwarded,
                None,
                NotifyOperation::PreEdit,
                [Some(this), Some(brep), None],
            )
        },
    )
}
pub fn shell_vertexuse(b: &Brep, shell: ShellId) -> Result<Option<VertexuseId>> {
    let shell = b.shell(shell)?;
    Ok(if shell.is_vertex_shell() {
        match shell.members {
            crate::topology::shell::ShellMembers::Vertexuse(vu) => Some(vu),
            _ => None,
        }
    } else {
        None
    })
}
pub fn remove_region_shell(b: &mut Brep, region: RegionId, shell: ShellId) -> Result<()> {
    crate::topology::shell::region_remove_shell(b, region, shell)
}
/// `delete pShell` after detachment from its region ([`crate::topology::shell::destroy`]:
/// `~SmShell`'s `SM_NO_DESTRUCTION` and `~SmAObject`'s `ClearAttributes`) under the
/// edit's notification environment.
pub fn destroy_shell(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut EditNotifyEnv<'_>,
    shell: ShellId,
) -> Result<()> {
    crate::topology::shell::destroy(k, b, shell, env)
}

/// A plain `delete` after detachment from the topology graph: the record leaves its
/// arena (`topology.brep_p4`'s record removal, which keeps every other typed id
/// valid). It does not call `DeleteVertex` (that would repeat the notifications and
/// list removals) and deletes only the named record. Vertex and vertex use
/// destructors send no notification upstream; their `~SmAObject` attribute cleanup is
/// not modelled.
pub fn destroy_topology_record(b: &mut Brep, entity: crate::error::EntityRef) -> Result<()> {
    use crate::error::EntityRef as E;
    match entity {
        E::Vertexuse(id) => b.remove_vertexuse_record(id).map(drop),
        E::Vertex(id) => b.remove_vertex_record(id).map(drop),
        _ => Err(SolidError::invalid_input(
            OP,
            "unexpected record to destroy",
        )),
    }
}
pub fn clear_shell_list(b: &mut Brep, shell: ShellId) -> Result<()> {
    // GlueVertices clears only the head and size, retaining m_tShellType.
    b.shell_mut(shell)?.members = crate::topology::shell::ShellMembers::Empty;
    Ok(())
}
pub fn shell_wire_edges(k: &mut Kernel, b: &Brep, shell: ShellId) -> Result<Vec<EdgeId>> {
    crate::topology::shell::wire_edges(k, b, shell)
}
pub fn transfer_shell_children(
    k: &mut Kernel,
    b: &mut Brep,
    source: ShellId,
    target: ShellId,
    wire_edges: &[EdgeId],
) -> Result<()> {
    let wires: Vec<_> = wire_edges.iter().copied().map(Some).collect();
    crate::topology::shell::transfer_children(k, b, source, target, Some(&wires))
}
/// `m_pVertexListHead->Remove(pVertexToDelete)`.
pub fn remove_owned_vertex(b: &mut Brep, vertex: VertexId) {
    b.remove_from_vertex_list(vertex);
}

/// Outputs of `MakeEdgeInFace`, initialized to null after its editing and face checks.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct EdgeInFace {
    /// The inserted edge.
    pub edge: Option<EdgeId>,
    /// The new loop when insertion splits an existing loop.
    pub loop_: Option<LoopId>,
    /// The new face when insertion splits the face.
    pub face: Option<FaceId>,
}

/// `SmFace::FindVertexSector(vertex, curve, uv, start, end, orientation, tolerance,
/// all_sectors, ...)` with upstream's default `bUVSpaceOkay = TRUE`
/// ([`face_p4::find_vertex_sector`]); only the sector's vertex use is read.
#[allow(clippy::too_many_arguments)]
pub fn find_vertex_sector(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    v: Option<VertexId>,
    curve: &Curve,
    uv: Option<&Curve>,
    start: f64,
    end: f64,
    orientation: OrientType,
    tolerance: f64,
    all_sectors: bool,
) -> Result<Option<VertexuseId>> {
    // NER(cpVertex)
    let vertex = v.ok_or_else(|| named(TopologyFailure::NoVertexGiven))?;
    let sector = face_p4::find_vertex_sector(
        k,
        b,
        f,
        face_p4::FindVertexSectorArgs {
            vertex,
            curve,
            uv_curve: uv,
            param_at_vertex: start,
            param_ivl_end: end,
            orientation,
            zone_tol_3d: tolerance,
            validate_sector: all_sectors,
            uv_space_okay: true,
        },
    )?;
    Ok(sector.vertexuse)
}

/// A call-local identity for an edge's curve: the type code above the edge index,
/// outside the arena identities' key space (bare indices), as `heal::stitch` does.
pub fn edge_curve_identity(edge: EdgeId, type_code: i64) -> ObjectRef {
    ObjectRef {
        type_code,
        key: crate::geom::attribute::ObjectKey(
            (type_code.unsigned_abs() << 32) | u64::from(edge.index()),
        ),
    }
}

/// (not upstream, #18570) Whether each region of `b` is void, read from its faces: in a
/// solid every face has material on one side and void on the other, so the flags
/// alternate across faces, starting from the infinite region (void). A region of a
/// hollowed body that only the cavity's faces bound is void; one that faces reach from
/// the outside in one step is material. Regions no face reaches are left out. `None`
/// where there is no infinite region, or where the faces do not alternate: a face with
/// one region on both sides, or two regions a face divides that would both be void or
/// both material.
///
/// # Errors
///
/// Those of the face, face use and shell queries.
pub fn alternating_void_flags(b: &Brep) -> Result<Option<BTreeMap<RegionId, bool>>> {
    let Some(infinite) = b.infinite_region() else {
        return Ok(None);
    };
    let mut across: BTreeMap<RegionId, Vec<RegionId>> = BTreeMap::new();
    for face in brep_faces(b)? {
        let (first, last) = face_shells(b, face)?;
        let (Some(r1), Some(r2)) = (b.shell(first)?.region, b.shell(last)?.region) else {
            return Ok(None);
        };
        if r1 == r2 {
            return Ok(None);
        }
        across.entry(r1).or_default().push(r2);
        across.entry(r2).or_default().push(r1);
    }
    let mut void = BTreeMap::from([(infinite, true)]);
    let mut todo = vec![infinite];
    while let Some(region) = todo.pop() {
        let flag = void.get(&region).copied().unwrap_or(true);
        for &next in across.get(&region).map_or(&[][..], Vec::as_slice) {
            match void.get(&next) {
                Some(&other) if other == flag => return Ok(None),
                Some(_) => {}
                None => {
                    void.insert(next, !flag);
                    todo.push(next);
                }
            }
        }
    }
    Ok(Some(void))
}

/// (not upstream, #18570) Sets each region's void flag as [`alternating_void_flags`]
/// reads it, where it reads one; a region it does not reach, and every region where it
/// reads none, keeps its flag. Whether any flag changed.
///
/// # Errors
///
/// Those of [`alternating_void_flags`].
pub fn set_alternating_void_flags(b: &mut Brep) -> Result<bool> {
    let Some(flags) = alternating_void_flags(b)? else {
        return Ok(false);
    };
    let mut changed = false;
    for (region, is_void) in flags {
        let value = i32::from(is_void);
        if b.region(region)?.is_void() != value {
            b.region_mut(region)?.set_is_void(value);
            changed = true;
        }
    }
    Ok(changed)
}

/// Sets `m_bEditingEnabled`, returning the previous value.
pub fn set_editing_enabled(b: &mut Brep, enabled: bool) -> bool {
    let previous = b.editing_enabled();
    b.set_editing_enabled(enabled);
    previous
}

pub fn brep_regions(b: &Brep) -> Result<Vec<RegionId>> {
    crate::topology::brep::p1::regions(b, None)
}
pub fn face_shells(b: &Brep, face: FaceId) -> Result<(ShellId, ShellId)> {
    let (a, z) = crate::topology::face::p2::faceuses(b, face)?;
    let a = a.ok_or_else(|| broken_link(FACE_NO_FU))?;
    let z = z.ok_or_else(|| broken_link(FACE_NO_FU))?;
    Ok((
        b.faceuse(a)?
            .shell
            .ok_or_else(|| broken_link(FU_NO_SHELL))?,
        b.faceuse(z)?
            .shell
            .ok_or_else(|| broken_link(FU_NO_SHELL))?,
    ))
}
pub fn set_region_is_void(b: &mut Brep, region: RegionId, is_void: bool) -> Result<()> {
    b.region_mut(region)?.set_is_void(i32::from(is_void));
    Ok(())
}

/// `SmFace::GetEdges(rEdges)` (unit `topology.face_p4`; default arguments).
pub fn face_edges(b: &Brep, face: FaceId) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, face, None, false, None)
}
/// `SmFace::GetVertices(rVertices)` (unit `topology.face_p4`; default arguments).
pub fn face_vertices(b: &Brep, face: FaceId) -> Result<Vec<VertexId>> {
    crate::topology::face::p4::vertices(b, face, None, false, None)
}

/// Stitching and orientation options with the native defaults.
#[derive(Debug, Clone, PartialEq)]
pub struct StitchAndOrientOptions {
    /// The raw stitching tolerance; nonpositive values select twice the B-rep tolerance.
    pub stitch_tolerance: f64,
    /// Allows formation of spine edges.
    pub allow_spine_edges: bool,
    /// Optional faces to swap UV after import.
    pub faces_to_swap: Option<Vec<FaceId>>,
    /// Overrides the lamina-count-based decision when present, including `Some(false)`.
    pub just_unify: Option<bool>,
}

impl Default for StitchAndOrientOptions {
    fn default() -> Self {
        Self {
            stitch_tolerance: -0.1,
            allow_spine_edges: false,
            faces_to_swap: None,
            just_unify: None,
        }
    }
}

/// Computes the first stitching tolerance exactly as `StitchAndOrient` does.
/// Only a nonpositive requested tolerance is capped at `100 * SM_ZONE_TOL_3D`.
pub fn initial_stitch_tolerance(brep_tolerance: f64, requested: f64) -> f64 {
    let local = 2.0 * brep_tolerance;
    if requested <= 0.0 {
        if local > 100.0 * ZONE_TOL_3D {
            100.0 * ZONE_TOL_3D
        } else {
            local
        }
    } else {
        requested
    }
}

/// Not upstream (#18166): the edge tolerances of a B-rep before [`stitch_and_orient`]'s
/// stitch, to find the edges the stitch raised. The stitch covers the faces its joins give an
/// edge when it ends ([`crate::heal::stitch::p1::Stitch::finish_joins`]); the orientation
/// that follows reverses surfaces (`OrientTrimmedSurfaces`), on which a face's proved bound
/// comes out a rounding apart, so each raised edge's covered trimless faces are taken before
/// the orientation ([`crate::topology::edgeuse::p3::covered_trimless_faces`]) and kept
/// covered after it ([`crate::topology::edgeuse::p3::keep_trimless_faces_covered`]). Each
/// edge the stitch joined (it holds more edge uses than before, or is new with two or more)
/// covers its UV trims after the orientation, on the trims the B-rep ends with
/// ([`crate::topology::edgeuse::p3::cover_joined_trims`], #20373).
pub struct StitchRaises(pub BTreeMap<EdgeId, (u64, usize)>);

impl StitchRaises {
    /// The tolerance and the number of edge uses of every edge of `b`.
    pub fn before(b: &Brep) -> Self {
        Self(
            b.edges()
                .iter()
                .map(|(e, rec)| (e, (rec.tolerance.to_bits(), rec.edgeuses.len())))
                .collect(),
        )
    }

    /// The edges of `b` the stitch joined, holding more edge uses than
    /// [`StitchRaises::before`] (a new edge: two or more), whatever their tolerance did, in
    /// the B-rep's edge order: an edge the join raised (`UpdateObjectTolerance`) but no face
    /// bound did covers its trims nowhere else, and one a face bound raised covered them on
    /// the trims before the orientation; covering again only raises where a trim needs it.
    pub fn joined(&self, b: &Brep) -> Vec<EdgeId> {
        b.edges()
            .iter()
            .filter(|(e, rec)| match self.0.get(e) {
                Some(&(_, uses)) => rec.edgeuses.len() > uses,
                None => rec.edgeuses.len() >= 2,
            })
            .map(|(e, _)| e)
            .collect()
    }

    /// The faces each edge of `b` raised since [`StitchRaises::before`] (or made since)
    /// covers without a trim; empty where they cannot be bounded (left as upstream).
    ///
    /// # Errors
    ///
    /// The kernel's unported and cancelled statuses.
    pub fn covered(&self, k: &Kernel, b: &Brep) -> Result<Vec<(EdgeId, FaceId)>> {
        let raised: Vec<EdgeId> = b
            .edges()
            .iter()
            .filter(|(e, rec)| {
                self.0
                    .get(e)
                    .is_none_or(|&(was, _)| rec.tolerance > f64::from_bits(was))
            })
            .map(|(e, _)| e)
            .collect();
        Ok(
            crate::error::ignored(crate::topology::edgeuse::p3::covered_trimless_faces(
                k, b, &raised,
            ))?
            .unwrap_or_default(),
        )
    }
}

/// Output lists of `SqueezeFace`. All are reset even when editing is disabled.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct SqueezedFace {
    /// Deleted vertices, as stale identities.
    pub deleted_vertices: Vec<VertexId>,
    /// New edges.
    pub new_edges: Vec<EdgeId>,
    /// Deleted edges, as stale identities.
    pub deleted_edges: Vec<EdgeId>,
}

/// Removes from both lists every edge that is in both: an edge the stitch made and then
/// deleted again was only temporary. Each list keeps its order. Looks edges up in sets, so
/// the cost is `O((n + d) log(n + d))`, not `O(n d)` (#35731).
pub fn drop_shared_edges(new_edges: &mut Vec<EdgeId>, deleted_edges: &mut Vec<EdgeId>) {
    let made: BTreeSet<EdgeId> = new_edges.iter().copied().collect();
    let deleted: BTreeSet<EdgeId> = deleted_edges.iter().copied().collect();
    new_edges.retain(|edge| !deleted.contains(edge));
    deleted_edges.retain(|edge| !made.contains(edge));
}

pub fn shell_size(b: &Brep, shell: ShellId) -> Result<usize> {
    crate::topology::shell::shell_list_size(b, shell)
}
pub fn region_size(b: &Brep, region: RegionId) -> Result<usize> {
    Ok(b.region(region)?.shells.len())
}
pub fn region_is_infinite(b: &Brep, region: RegionId) -> Result<bool> {
    Ok(b.region(region)?.is_infinite_region(b, region))
}

/// Whether `a` and `b` are the same point bit for bit.
pub fn same_bits(a: Vec3, b: Vec3) -> bool {
    a.x.to_bits() == b.x.to_bits()
        && a.y.to_bits() == b.y.to_bits()
        && a.z.to_bits() == b.z.to_bits()
}

// Geometry may retain a constructor's caller keys while plain-edit or temporary
// transform notifications use distinct identities. Match only a proven producer
// key or the issued notification identity; foreign and unowned geometry keep the
// native filter.
pub fn transform_owner_key(
    b: &Brep,
    entity: crate::EntityRef,
    kernel_key: ObjectRef,
) -> ObjectRef {
    let owner = match entity {
        crate::EntityRef::Edge(edge) => b
            .edges()
            .get(edge)
            .and_then(|e| e.curve.as_ref())
            .and_then(Curve::owner),
        crate::EntityRef::Face(face) => b
            .faces()
            .get(face)
            .and_then(|f| f.surface.as_ref())
            .and_then(crate::surface::surface::Surface::owner),
        _ => None,
    };
    if owner == Some(kernel_key) {
        kernel_key
    } else {
        b.geometry_owner_key(entity).unwrap_or(kernel_key)
    }
}

pub fn transformed_surface_base(
    k: &Kernel,
    surface: &mut crate::surface::surface::Surface,
) -> Result<Option<crate::nurbs::b_spline_surface::BSplineSurface>> {
    use crate::surface::surface::SurfaceKind;
    Ok(match surface.kind_mut() {
        SurfaceKind::BSpline(base) => Some(base.clone()),
        SurfaceKind::ProceduralBlend(pb) => {
            let base = pb.net();
            Some(base.clone())
        }
        SurfaceKind::BallPatch(bp) => Some(bp.net().clone()),
        SurfaceKind::Plane(plane) => {
            if plane.base().gw_nurb().is_none() {
                crate::error::ignore_status(plane.make_nurb())?;
            }
            Some(plane.base().clone())
        }
        SurfaceKind::SurfOfRevolution(revolution) => {
            if revolution.base().gw_nurb().is_none() {
                crate::error::ignore_status(revolution.make_nurb(k))?;
            }
            Some(revolution.base().clone())
        }
        SurfaceKind::Cone(cone) => {
            if cone.rev().base().gw_nurb().is_none() {
                crate::error::ignore_status(cone.make_nurb(k))?;
            }
            Some(cone.rev().base().clone())
        }
        SurfaceKind::Sphere(sphere) => {
            if sphere.base().base().gw_nurb().is_none() {
                crate::error::ignore_status(sphere.make_nurb(k))?;
            }
            Some(sphere.base().base().clone())
        }
        SurfaceKind::Torus(torus) => {
            if torus.base().base().gw_nurb().is_none() {
                crate::error::ignore_status(torus.make_nurb(k))?;
            }
            Some(torus.base().base().clone())
        }
        SurfaceKind::SurfOfExtrusion(extrusion) => {
            if extrusion.base().gw_nurb().is_none() {
                crate::error::ignore_status(extrusion.make_nurb(k))?;
            }
            Some(extrusion.base().clone())
        }
        SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::SrfInVolume(_) => None,
    })
}
pub fn reverse_reflection_edgeuses(b: &mut Brep, edge: EdgeId) -> Result<()> {
    crate::topology::brep::p1::reverse_reflection_edgeuses(b, edge)
}
pub fn swap_reflection_shells(b: &mut Brep, face: FaceId) -> Result<()> {
    crate::topology::brep::p1::swap_reflection_shells(b, face)
}
pub fn set_face_tolerance(
    b: &mut Brep,
    face: FaceId,
    tolerance: f64,
    only_larger: bool,
    cascade: bool,
) -> Result<()> {
    crate::topology::face::p3::set_tolerance(b, face, tolerance, only_larger, cascade)
}
