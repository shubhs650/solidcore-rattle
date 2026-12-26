// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::brep::p5::*;
pub(crate) use ::solidcore_brep2::topology::brep::p5::*;
pub(crate) use ::solidcore_brep3::topology::brep::p5::*;
pub(crate) use ::solidcore_brep4::topology::brep::p5::*;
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
use crate::heal::stitch::p2::ClosedGap;
use crate::kernel::Kernel;
use crate::math::{max2, Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::BrepQuery;
use crate::topology::brep::p1::SetRegionVoidType;
use crate::topology::brep::p2 as brep_p2;
use crate::topology::face::p4 as face_p4;
use crate::topology::VertexuseId;
use crate::topology::{
    vertex, Brep, EdgeId, FaceId, FaceuseId, LoopId, RegionId, ShellId, VertexId,
};
use std::collections::{BTreeMap, BTreeSet};

/// Combines coincident vertices. Clears the deleted-edge output before reading
/// either vertex, including failure paths. The target stage is available, but
/// successful deletion and gluing remain dependency limited.
pub fn combine_coincident_vertices(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: VertexId,
    deleted: VertexId,
    deleted_edge: &mut Option<EdgeId>,
) -> Result<()> {
    combine_with_notifications(k, b, survivor, deleted, deleted_edge, None)
}

/// The existing topology notification environment: real records, attributes,
/// context and entity-to-object mapping, shared with edge editing.
pub(crate) use crate::topology::edge::NotifyEnv as EditNotifyEnv;

/// `CombineCoincidentVertices` with the actual notification environment needed
/// by `SmVertex::SetPoint`. The arena-only entry defers when it reaches this
/// environment boundary; supplying it never bypasses an unported native callee.
pub fn combine_with_notifications(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: VertexId,
    deleted: VertexId,
    deleted_edge: &mut Option<EdgeId>,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    combine_vertices(k, b, survivor, deleted, deleted_edge, notifications, false)
}

/// Combine vertices in a fillet's imprinted intermediate body. An open lamina
/// edge whose two ends were already placed at the same point may be squeezed
/// if its entire curve lies inside the retained vertex zone plus the edge zone.
/// The point and tolerance are the same as for the ordinary vertex combine.
///
/// # Errors
///
/// Those of combining and enclosing the edge, including cancellation.
pub fn combine_imprinted_vertices(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: VertexId,
    deleted: VertexId,
    deleted_edge: &mut Option<EdgeId>,
    notifications: &mut EditNotifyEnv<'_>,
) -> Result<()> {
    combine_vertices(
        k,
        b,
        survivor,
        deleted,
        deleted_edge,
        Some(notifications),
        true,
    )
}

fn combine_vertices(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: VertexId,
    deleted: VertexId,
    deleted_edge: &mut Option<EdgeId>,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    imprinted: bool,
) -> Result<()> {
    let Some(env) = notifications else {
        return plain_edit(k, b, |k, b, env| {
            combine_vertices(k, b, survivor, deleted, deleted_edge, Some(env), imprinted)
        });
    };
    let mut notifications = Some(&mut *env);
    *deleted_edge = None;
    let target = coincident_vertex_target(b, survivor, deleted)?;
    let edges = vertex::edges(b, survivor, None)?;
    let edges2 = vertex::edges(b, deleted, None)?;
    if edges2.is_empty() {
        // Upstream ignores Notify's status here.
        crate::error::ignore_status(notify_merge(
            k,
            b,
            survivor,
            deleted,
            notifications.as_deref_mut(),
        ))?;
        set_vertex_point(k, b, survivor, target.point, notifications.as_deref_mut())?;
        crate::error::ignore_status(vertex::set_tolerance(
            b,
            survivor,
            target.tolerance,
            true,
            true,
        ))?;
        delete_vertex(k, b, deleted, notifications.as_deref_mut())?;
        return Ok(());
    } else if edges.is_empty() {
        let first_uses = vertex::vertexuses(b, survivor)?;
        let last_uses = vertex::vertexuses(b, deleted)?;
        for vu in first_uses {
            remove_vertexuse(b, survivor, vu)?;
            post_insert_vertexuse(b, deleted, vu)?;
        }
        for vu in last_uses {
            remove_vertexuse(b, deleted, vu)?;
            post_insert_vertexuse(b, survivor, vu)?;
        }
        // Upstream ignores Notify's status here.
        crate::error::ignore_status(notify_merge(
            k,
            b,
            survivor,
            deleted,
            notifications.as_deref_mut(),
        ))?;
        set_vertex_point(k, b, survivor, target.point, notifications.as_deref_mut())?;
        crate::error::ignore_status(vertex::set_tolerance(
            b,
            survivor,
            target.tolerance,
            true,
            true,
        ))?;
        delete_vertex(k, b, deleted, notifications.as_deref_mut())?;
        return Ok(());
    }
    let mut common = None;
    for &e in &edges {
        if crate::topology::edge::other_vertex(b, e, Some(survivor))? != Some(deleted) {
            continue;
        }
        let eus = &b.edge(e)?.edgeuses;
        let lamina = if let [head, _] = eus.as_slice() {
            crate::topology::edgeuse::p1::is_loop_edgeuse(b, *head)?
        } else {
            false
        };
        if crate::topology::edge::is_manifold(b, e)? || lamina {
            common = Some(e);
            break;
        }
    }
    if let Some(e) = common {
        let record = b.edge(e)?;
        let curve = record
            .curve
            .as_ref()
            .ok_or_else(|| SolidError::invalid_input(OP, "common edge without curve"))?;
        let length = curve.length_with_zone_tol(
            k,
            &record.interval,
            target.tolerance,
            Some(record.tolerance),
        )?;
        let short_imprint = imprinted
            && length > target.minimum_edge_length
            && survivor != deleted
            && b.vertex(survivor)?.point == b.vertex(deleted)?.point
            && !edges
                .iter()
                .any(|other| *other != e && edges2.contains(other))
            && keep_edge_on_error(crate::topology::edge::is_lamina(b, e))?
            && keep_edge_on_error(imprinted_edge_in_vertex_zone(
                k,
                curve,
                &record.interval,
                record.tolerance,
                target,
            ))?;
        if length > target.minimum_edge_length && !short_imprint {
            // Retain a long common edge; GlueVertices will close it.
            common = None;
        } else {
            *deleted_edge = Some(e);
        }
        // A long common edge is retained as a closed edge by GlueVertices.
    } else {
        let faces = vertex::faces(b, survivor)?;
        let faces2 = vertex::faces(b, deleted)?;
        if let Some(face) = faces.into_iter().find(|f| faces2.contains(f)) {
            for vu in vertex::vertexuses(b, survivor)? {
                let faceuse = crate::topology::vertexuse::faceuse(b, vu)?;
                let owning_face = match faceuse {
                    Some(fu) => b.faceuse(fu)?.face,
                    None => None,
                };
                if owning_face == Some(face)
                    && matches!(
                        b.vertexuse(vu)?.owner,
                        crate::topology::VertexuseOwner::Loopuse(_)
                    )
                {
                    return Err(named(TopologyFailure::VertexLoopInSharedFace));
                }
            }
            let start = b.vertex(survivor)?.point;
            let mut end = b.vertex(deleted)?.point;
            if crate::geom::tol::in_tol(
                start.distance(end),
                crate::geom::tol::scaled_zero2(&start, &end),
            ) {
                end = start + Vec3::new(target.tolerance, target.tolerance, target.tolerance);
            }
            // Preserve failures from the temporary line before the edit metadata is
            // consulted.
            let line = BSplineCurve::create_line_segment(3, start, end)?;
            let interval = line.natural_interval();
            let editing = b.editing_enabled();
            let mut output = EdgeInFace::default();
            make_edge_in_face(
                k,
                b,
                editing,
                Some(face),
                Some(survivor),
                Some(deleted),
                Curve::from(line),
                None,
                interval,
                OrientType::Same,
                crate::math::EFF_ZERO,
                &mut output,
                notifications.as_deref_mut(),
            )?;
            common = output.edge;
        }
    }
    if let Some(edge) = common {
        squeeze_edge(k, b, notifications.as_deref_mut(), edge, survivor)?;
    } else {
        glue_with_notifications(
            k,
            b,
            Some(survivor),
            Some(deleted),
            None,
            notifications.as_deref_mut(),
        )?;
    }
    set_vertex_point(k, b, survivor, target.point, notifications)?;
    crate::error::ignore_status(vertex::set_tolerance(
        b,
        survivor,
        target.tolerance,
        true,
        true,
    ))?;
    crate::topology::brep::p1::update_vertex_edge_intervals(k, b, env, survivor)
}

/// Finds the infinite region (part 9's `FindInfiniteRegion`, whose ray fires use
/// `query`: the B-rep's identities and cache), then makes it the infinite region and
/// sets the void flags as `void_setting` asks (part 1's `ResetInfiniteRegion`). A
/// face-use shell to test always swaps the flags (`SM_VS_INFINITEREGION_SWAP`), as
/// upstream.
///
/// # Errors
///
/// Those of both callees; [`TopologyFailure::InfiniteRegionNotFound`] with upstream's
/// null-pointer status when no region is found (upstream's `NER`).
pub fn find_and_set_infinite_region(
    k: &mut Kernel,
    b: &mut Brep,
    query: &BrepQuery<'_>,
    shell: Option<ShellId>,
    mut void_setting: SetRegionVoidType,
    bbox: Option<&Extent3d>,
) -> Result<()> {
    let region = crate::topology::brep::p9::find_infinite_region(k, b, query, shell, bbox)?
        .ok_or_else(|| named(TopologyFailure::InfiniteRegionNotFound))?;
    if let Some(shell) = shell {
        if shell_is_faceuse_shell(b, shell)? {
            void_setting = SetRegionVoidType::InfiniteRegionSwap;
        }
    }
    crate::topology::brep::p1::reset_infinite_region(k, b, Some(region), void_setting)
}

/// Finds both vertex sectors then inserts an edge into a face. The native output
/// lifecycle is preserved: editing-disabled/null-face failures leave outputs alone;
/// a valid face clears all three before sector classification.
pub fn make_edge_in_face(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    face: Option<FaceId>,
    start: Option<VertexId>,
    end: Option<VertexId>,
    curve: Curve,
    uv_curve: Option<BSplineCurve>,
    interval: Extent1d,
    orientation: OrientType,
    max_gap_3d: f64,
    output: &mut EdgeInFace,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    make_edge_in_face_with_uv_curve(
        k,
        b,
        editing_enabled,
        face,
        start,
        end,
        curve,
        uv_curve.map(Curve::from),
        interval,
        orientation,
        max_gap_3d,
        output,
        notifications,
    )
}

/// [`make_edge_in_face`] accepting a polymorphic UV trim, including the native
/// `SmBSplineCurve`-derived line and conic kinds, without replacing their geometry.
/// Editing checks and output lifetime are identical to the original entry point.
pub fn make_edge_in_face_with_uv_curve(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    face: Option<FaceId>,
    start: Option<VertexId>,
    end: Option<VertexId>,
    curve: Curve,
    uv_curve: Option<Curve>,
    interval: Extent1d,
    orientation: OrientType,
    max_gap_3d: f64,
    output: &mut EdgeInFace,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    with_p3_notifications(k, b, notifications, |k, b, env| {
        make_edge_with_backend(
            &mut ArenaFaceEdge {
                k,
                b,
                env,
                curve_ref: &edge_curve_identity,
            },
            editing_enabled,
            face,
            start,
            end,
            curve,
            uv_curve,
            interval,
            orientation,
            max_gap_3d,
            output,
        )
    })
}

/// [`make_edge_in_face_with_uv_curve`] inside a caller's edit: notifying through the
/// caller's `env`, with the new edge's curve identified by the caller's `curve_ref`
/// (as [`super::p9::make_edge_in_face_with_vu`] takes it). The editing check reads
/// `b`'s own `m_bEditingEnabled` ([`Brep::editing_enabled`]), as upstream's member does.
///
/// # Errors
///
/// Those of [`make_edge_in_face_with_uv_curve`].
pub fn make_edge_in_face_in(
    k: &Kernel,
    b: &mut Brep,
    face: Option<FaceId>,
    start: Option<VertexId>,
    end: Option<VertexId>,
    curve: Curve,
    uv_curve: Option<Curve>,
    interval: Extent1d,
    orientation: OrientType,
    max_gap_3d: f64,
    output: &mut EdgeInFace,
    env: &mut EditNotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
) -> Result<()> {
    let editing_enabled = b.editing_enabled();
    make_edge_with_backend(
        &mut ArenaFaceEdge {
            k,
            b,
            env,
            curve_ref,
        },
        editing_enabled,
        face,
        start,
        end,
        curve,
        uv_curve,
        interval,
        orientation,
        max_gap_3d,
        output,
    )
}

/// Handle adapter for the shared owned control flow. Missing sector/insertion
/// primitives remain calls to their actual owning units for either handle model.
pub trait FaceEdgeBackend {
    type Face: Copy;
    type Vertex: Copy;
    type Curve;
    type UvCurve;
    type Vertexuse: Copy;
    type Output: Default;
    fn validate_face(&self, face: Self::Face) -> Result<()>;
    fn tolerance(&self) -> Result<f64>;
    fn sector(
        &mut self,
        face: Self::Face,
        vertex: Option<Self::Vertex>,
        curve: &Self::Curve,
        uv: Option<&Self::UvCurve>,
        start: f64,
        end: f64,
        orientation: OrientType,
        tolerance: f64,
        all_sectors: bool,
    ) -> Result<Option<Self::Vertexuse>>;
    fn insert(
        &mut self,
        face: Self::Face,
        first: Self::Vertexuse,
        last: Self::Vertexuse,
        curve: Self::Curve,
        uv: Option<Self::UvCurve>,
        interval: Extent1d,
        orientation: OrientType,
        max_gap: f64,
        output: &mut Self::Output,
    ) -> Result<()>;
}

pub fn make_edge_with_backend<B: FaceEdgeBackend>(
    b: &mut B,
    editing_enabled: bool,
    face: Option<B::Face>,
    start: Option<B::Vertex>,
    end: Option<B::Vertex>,
    curve: B::Curve,
    uv_curve: Option<B::UvCurve>,
    interval: Extent1d,
    orientation: OrientType,
    max_gap_3d: f64,
    output: &mut B::Output,
) -> Result<()> {
    require_editing(editing_enabled)?;
    let f = face.ok_or_else(|| named(TopologyFailure::NoFaceGiven))?;
    b.validate_face(f)?;
    *output = B::Output::default();
    let (t_start, t_end, end_orientation) = if orientation == OrientType::Opposite {
        (interval.max(), interval.min(), OrientType::Same)
    } else {
        (interval.min(), interval.max(), OrientType::Opposite)
    };
    let first = b
        .sector(
            f,
            start,
            &curve,
            uv_curve.as_ref(),
            t_start,
            t_end,
            orientation,
            b.tolerance()?,
            false,
        )?
        .ok_or_else(|| {
            SolidError::topology(
                NO_VERTEX_SECTOR_OP,
                TopologyFailure::NoVertexSector { at_end: false },
            )
        })?;
    let last = b
        .sector(
            f,
            end,
            &curve,
            uv_curve.as_ref(),
            t_end,
            t_start,
            end_orientation,
            b.tolerance()?,
            false,
        )?
        .ok_or_else(|| {
            SolidError::topology(
                NO_VERTEX_SECTOR_OP,
                TopologyFailure::NoVertexSector { at_end: true },
            )
        })?;
    b.insert(
        f,
        first,
        last,
        curve,
        uv_curve,
        interval,
        orientation,
        max_gap_3d,
        output,
    )
}

pub struct ArenaFaceEdge<'a, 'e> {
    k: &'a Kernel,
    b: &'a mut Brep,
    env: &'a mut EditNotifyEnv<'e>,
    curve_ref: &'a dyn Fn(EdgeId, i64) -> ObjectRef,
}
impl FaceEdgeBackend for ArenaFaceEdge<'_, '_> {
    type Face = FaceId;
    type Vertex = VertexId;
    type Curve = Curve;
    type UvCurve = Curve;
    type Vertexuse = VertexuseId;
    type Output = EdgeInFace;
    fn validate_face(&self, f: FaceId) -> Result<()> {
        self.b.face(f).map(|_| ())
    }
    fn tolerance(&self) -> Result<f64> {
        Ok(self.b.tolerance())
    }
    fn sector(
        &mut self,
        f: FaceId,
        v: Option<VertexId>,
        c: &Curve,
        uv: Option<&Curve>,
        start: f64,
        end: f64,
        orientation: OrientType,
        tolerance: f64,
        all: bool,
    ) -> Result<Option<VertexuseId>> {
        find_vertex_sector(
            self.k,
            self.b,
            f,
            v,
            c,
            uv,
            start,
            end,
            orientation,
            tolerance,
            all,
        )
    }
    fn insert(
        &mut self,
        f: FaceId,
        first: VertexuseId,
        last: VertexuseId,
        c: Curve,
        uv: Option<Curve>,
        interval: Extent1d,
        orientation: OrientType,
        gap: f64,
        out: &mut EdgeInFace,
    ) -> Result<()> {
        make_edge_in_face_with_vu(
            self.k,
            self.b,
            self.env,
            f,
            first,
            last,
            c,
            uv,
            interval,
            orientation,
            gap,
            out,
            self.curve_ref,
        )
    }
}

/// Removes redundant edges/vertices, preserving optional keep lists. The native
/// owning-list traversal is required even for apparently empty arena contents.
pub fn remove_topological_edges_and_vertices(
    k: &mut Kernel,
    b: &mut Brep,
    keep_edges: Option<&[EdgeId]>,
    keep_vertices: Option<&[VertexId]>,
) -> Result<()> {
    remove_topological_with_notifications(k, b, keep_edges, keep_vertices, None)
}

/// Not upstream (#23441): [`remove_topological_edges_and_vertices`] where two faces on one cone,
/// torus or surface of revolution with a planar generator cover each other past their own sweeps
/// (`Caches::cover_across_sweeps`), so the split between two pieces of one such surface, each a
/// part of its turn (a cone in two halves along a generator), comes out. For a caller that knows
/// the edges it lets go are such splits: the blend corner's Roll-over at a cusp. Every other
/// removal keeps upstream's cover, within the covering surface's own sweep.
///
/// # Errors
///
/// Those of [`remove_topological_edges_and_vertices`].
pub fn remove_splits_of_one_sweep(
    k: &mut Kernel,
    b: &mut Brep,
    keep_edges: Option<&[EdgeId]>,
    keep_vertices: Option<&[VertexId]>,
) -> Result<()> {
    let was = k.caches.cover_across_sweeps.replace(true);
    let r = remove_topological_edges_and_vertices(k, b, keep_edges, keep_vertices);
    k.caches.cover_across_sweeps.set(was);
    r
}

/// Not upstream (tangency-labs/solidcraft#23831): [`remove_splits_of_one_sweep`] where also a
/// face whose surface is not analytic (a piece of a cove a blend refitted as a B-spline) comes
/// out into an analytic face it lies on, the analytic surface covering it
/// (`Caches::cover_spline_by_analytic`). For a caller that knows the edges it lets go are
/// splits of one surface: a blend's picks meeting where a cove is split between two blocks.
///
/// # Errors
///
/// Those of [`remove_topological_edges_and_vertices`].
pub fn remove_splits_of_one_surface(
    k: &mut Kernel,
    b: &mut Brep,
    keep_edges: Option<&[EdgeId]>,
    keep_vertices: Option<&[VertexId]>,
) -> Result<()> {
    let was = k.caches.cover_spline_by_analytic.replace(true);
    let r = remove_splits_of_one_sweep(k, b, keep_edges, keep_vertices);
    k.caches.cover_spline_by_analytic.set(was);
    r
}

/// Removes topological entities using the actual edit-notification environment.
pub fn remove_topological_with_notifications(
    k: &mut Kernel,
    b: &mut Brep,
    keep_edges: Option<&[EdgeId]>,
    keep_vertices: Option<&[VertexId]>,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    let Some(env) = notifications else {
        return plain_edit(k, b, |k, b, env| {
            remove_topological_with_notifications(k, b, keep_edges, keep_vertices, Some(env))
        });
    };
    remove_topological_in(k, b, keep_edges, keep_vertices, None, false, env).map(drop)
}

/// Removes only the named redundant joins and their vertices. A local extension
/// must leave the trims and isolated loop vertices of unrelated faces in place.
pub fn remove_topological_joins(
    k: &mut Kernel,
    b: &mut Brep,
    edges: &[EdgeId],
    vertices: &[VertexId],
) -> Result<()> {
    remove_named_joins(k, b, edges, vertices, false)
}

/// Not upstream (#30988): [`remove_topological_joins`] of the named `vertices` alone, where
/// two edges other than lines may also meet at different parameters of their curves, their
/// tangents agreeing there ([`vertex::is_topological_vertex_between_curves`]): two pieces of
/// one arc sewn from two sheets, each curve held its own way. Their curves' copies are joined
/// into the surviving edge's curve. As there, a join that would grow a tolerance leaves the
/// B-rep as it was.
///
/// # Errors
///
/// As [`remove_topological_joins`].
pub fn remove_topological_joins_between_curves(
    k: &mut Kernel,
    b: &mut Brep,
    vertices: &[VertexId],
) -> Result<()> {
    remove_named_joins(k, b, &[], vertices, true)
}

/// [`remove_topological_joins`], the vertices tested as `between_curves` says.
fn remove_named_joins(
    k: &mut Kernel,
    b: &mut Brep,
    edges: &[EdgeId],
    vertices: &[VertexId],
    between_curves: bool,
) -> Result<()> {
    if edges.is_empty() && vertices.is_empty() {
        return Ok(());
    }
    // A missing trim can also be created on another edge of the face while testing a
    // rim or completing a seam. A refusal restores the geometry, topology and attributes
    // together, after the edit has returned its notification records to the body.
    let edge_budgets: Vec<_> = b.edges().iter().map(|(e, r)| (e, r.tolerance)).collect();
    let vertex_budgets: Vec<_> = b.vertices().iter().map(|(v, r)| (v, r.tolerance)).collect();
    b.with_rollback_untouched(
        |b| {
            let fits = plain_edit(k, b, |k, b, env| {
                remove_topological_in(
                    k,
                    b,
                    None,
                    None,
                    Some((edges, vertices)),
                    between_curves,
                    env,
                )
            })?;
            Ok(fits
                && edge_budgets
                    .iter()
                    .all(|&(e, t)| b.edges().get(e).is_none_or(|r| r.tolerance <= t))
                && vertex_budgets
                    .iter()
                    .all(|&(v, t)| b.vertices().get(v).is_none_or(|r| r.tolerance <= t)))
        },
        |result| matches!(result, Ok(true)),
    )
    .map(drop)
}

fn remove_topological_in(
    k: &mut Kernel,
    b: &mut Brep,
    keep_edges: Option<&[EdgeId]>,
    keep_vertices: Option<&[VertexId]>,
    joins: Option<(&[EdgeId], &[VertexId])>,
    between_curves: bool,
    env: &mut EditNotifyEnv<'_>,
) -> Result<bool> {
    let previous = set_editing_enabled(b, true);
    let mut joined = Vec::new();
    let result = (|| {
        let edges = match joins {
            Some((edges, _)) => edges.to_vec(),
            None => brep_edges(b)?,
        };
        for edge in edges {
            // An edge of the list a seam completion below removed is gone.
            if b.edge(edge).is_err() {
                continue;
            }
            // Not upstream (#17616): an edge on the keep list stays, so it is not tested.
            // IsTopological's coverage test expands the covering face's surface in place
            // and drops that face's UV trims, leaving its UV domain on the old
            // parameterisation; only the merge below sets the domain anew. Upstream tests
            // first, and the face of a kept edge keeps the expanded surface under its old
            // domain: on two bends of one cylinder its trims dropped off the domain.
            if keep_edges.is_some_and(|keep| keep.contains(&edge)) {
                continue;
            }
            // A constructed join already lies on its support. Keep the two faces
            // separate if covering them would require either tolerance to grow.
            let topological = if joins.is_some() {
                crate::topology::edge::is_topological_without_growth(k, b, edge)
            } else {
                crate::topology::edge::is_topological(k, b, edge, 1.0)
            };
            let Some(topological) = crate::error::ignored(topological)? else {
                continue;
            };
            if !topological.is_topological {
                continue;
            }
            // is_topological finds only a manifold edge (four edge uses) topological, with
            // the face to keep, after reading both faces and their surfaces
            let keep = topological.surf_to_keep.ok_or_else(|| {
                broken_link(
                    "is_topological found the edge topological without the face to keep, \
                     though it names that face whenever it finds an edge topological",
                )
            })?;
            let edgeuses = crate::topology::edge::edgeuses(b, edge, None, None)?;
            let [first, _, third, ..] = *edgeuses.as_slice() else {
                return Err(defect(
                    "an edge is_topological found topological has fewer than three edge uses, \
                     though it finds only an edge with four topological",
                ));
            };
            let face0 = crate::topology::edgeuse::p1::face(b, first)?.ok_or_else(|| {
                broken_link(
                    "an edge use of a topological edge has no face, though is_topological \
                     has just read the faces of both",
                )
            })?;
            let face1 = crate::topology::edgeuse::p1::face(b, third)?.ok_or_else(|| {
                broken_link(
                    "an edge use of a topological edge has no face, though is_topological \
                     has just read the faces of both",
                )
            })?;
            // A face owns one surface value. Equal owner metadata on two
            // values cannot establish pointer identity.
            let same_surface = face0 == face1;
            if !same_surface {
                let domain = b
                    .face(keep)?
                    .surface
                    .as_ref()
                    .ok_or_else(|| {
                        broken_link(
                            "the face to keep has no surface, though is_topological has just \
                             read the surfaces of both faces",
                        )
                    })?
                    .natural_uv_domain_with_nurb(k)?;
                crate::topology::face::p2::set_uv_domain(b, keep, &domain)?;
                let tolerance = b.face(keep)?.tolerance;
                if joins.is_none() && topological.dist_between > tolerance / 10.0 {
                    set_face_tolerance(b, keep, tolerance + topological.dist_between, true, true)?;
                }
            }
            // Return the kept surface's current owner after the deletion. Its
            // former face id can become stale when DeleteEdge merges the faces.
            let current_face = delete_edge_keep_surface(k, b, edge, keep, Some(env))?;
            let domain = topological.merged_face_domain.unwrap_or_default();
            crate::topology::face::p2::set_uv_domain(b, current_face, &domain)?;
            // (#16866) `IsTopological`'s cover may have taken in a face straddling the kept
            // surface's seam, the merged domain staying the period it spans: the merged face
            // gets the seam a face on a periodic surface has, or its loops' UV trims jump by
            // the period and the check finds their orientation wrong. A merged face with no
            // seam crossed or missing is left as it is.
            crate::topology::face::p1::complete_merged_face_seam(k, b, Some(env), current_face)?;
        }
        let vertices = match joins {
            Some((_, vertices)) => vertices.to_vec(),
            None => brep_vertices(b)?,
        };
        for vertex in vertices {
            if b.vertex(vertex).is_err() {
                continue;
            }
            // Not upstream: a named join's vertex may also carry a vertex loop on a face
            // whose edge loops run through it (a cut protrusion's footprint, collapsed to
            // the corner where it touched its support's edge): it marks nothing, and keeps
            // the vertex from being joined
            if joins.is_some() {
                let mut d = crate::topology::brep::p4::DeleteEnv::from_notify(env);
                crate::topology::brep::p4::delete_redundant_vertex_loops(k, b, &mut d, vertex)?;
            }
            if vertex::is_loop_vertex(b, vertex)? {
                delete_vertex(k, b, vertex, Some(env))?;
                continue;
            }
            // Not upstream: a vertex on the keep list stays whatever the test finds, so it is
            // not tested (the test drops points onto the surfaces of the faces around it).
            if keep_vertices.is_some_and(|keep| keep.contains(&vertex)) {
                continue;
            }
            let topological = if between_curves {
                vertex::is_topological_vertex_between_curves(k, b, vertex)
            } else {
                vertex::is_topological_vertex(k, b, vertex)
            };
            if crate::error::ignored(topological)?.unwrap_or(false) {
                if joins.is_some() {
                    if !join_vertex_without_growth(k, b, vertex, between_curves, env)? {
                        return Ok(false);
                    }
                } else if let Some(survivor) = crate::error::ignored(
                    delete_topological_vertex_joining(k, b, true, Some(vertex), None, Some(env)),
                )? {
                    joined.push(survivor);
                }
            }
        }
        for e in joined {
            cover_joined_line_gaps(k, b, e)?;
        }
        Ok(true)
    })();
    // Upstream restores in a destructor.
    set_editing_enabled(b, previous);
    result
}

/// Stitches twice if needed, then orients surfaces. Upstream ignores the stitch and
/// orientation statuses; they are passed on here, as the fork does (60a8a51, WR-658), so
/// a failed first stitch pass returns before the second pass and the orientation.
///
/// The stitch passes run outside an edit of their own: the stitch's glue and squeeze
/// helpers notify through their own kernel-context edits
/// ([`crate::topology::brep::p3::with_kernel_callbacks`]), which the guard refuses
/// inside another edit, and upstream's `SmBrep::StitchFaces` has no edit scope to
/// nest. Only the orientation pass needs the caller's notification environment.
pub fn stitch_and_orient(
    k: &mut Kernel,
    b: &mut Brep,
    options: &StitchAndOrientOptions,
) -> Result<()> {
    stitch_and_orient_with_identity(k, b, options, None)
}

/// [`stitch_and_orient`] with the identity its B-rep cache gives the body's objects: a
/// caller that built the faces under its own topology names (such as
/// [`super::p2::caller_cache_key`] over a notification naming) passes them, so the cache
/// resolves geometry owners under those names; `None` is [`stitch_and_orient`].
///
/// # Errors
///
/// Those of [`stitch_and_orient`].
pub fn stitch_and_orient_with_identity(
    k: &mut Kernel,
    b: &mut Brep,
    options: &StitchAndOrientOptions,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
) -> Result<()> {
    stitch_and_orient_searching(k, b, options, identity, None, true)
}

/// [`stitch_and_orient_with_identity`] of the faces of one solid, in a B-rep that held
/// nothing else, of which `outside` is a face use on the solid's outside. The glue that
/// closes the solid's shell makes the half of the split region that face use is in the
/// infinite one, where upstream's fires a ray to find it
/// ([`crate::heal::stitch::p1::Stitch::outside`]); the stitch's end reads the infinite
/// region off the same face use where the B-rep is then that one closed solid. Not
/// upstream. The caller answers for the premise, which is why this is not an option of
/// [`StitchAndOrientOptions`]: a B-rep that already holds a face, a wire or a loose
/// vertex has shells the closing glue's search places, and a face use that is not on the
/// outside names the wrong half.
///
/// # Errors
///
/// Those of [`stitch_and_orient`].
pub fn stitch_and_orient_one_solid(
    k: &mut Kernel,
    b: &mut Brep,
    options: &StitchAndOrientOptions,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
    outside: FaceuseId,
) -> Result<()> {
    stitch_and_orient_searching(k, b, options, identity, Some(outside), true)
}

/// [`stitch_and_orient_with_identity`] of faces whose lamina edges are the body's open
/// boundary by construction: the first pass only. Upstream runs a second pass, at ten or
/// twenty times the first's tolerance, whenever the first leaves more than one lamina
/// edge, and that pass squeezes out every open edge shorter than its tolerance that is
/// lamina or wire (`squeeze_small_edges`, with `making_manifold_solid` as the primitives
/// stitch). For the walls of an uncapped sweep the lamina edges are the profile's copies
/// at its ends, so the first pass's count says nothing about a gap. There the second pass
/// squeezed out a profile edge between the two tolerances, and its wall's loop was left
/// open by the edge's length in 3D and the wall's whole width in UV. Walls whose edges lie
/// apart by more than the first tolerance stay apart, as an open slit; the second pass
/// glued them without covering the gap, and the check refused the sheet. Not upstream
/// (WR-18515); the caller answers for the premise.
///
/// # Errors
///
/// Those of [`stitch_and_orient`].
pub fn stitch_and_orient_open(
    k: &mut Kernel,
    b: &mut Brep,
    options: &StitchAndOrientOptions,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
) -> Result<()> {
    stitch_and_orient_searching(k, b, options, identity, None, false)
}

/// Stitches a linear sweep whose walls and caps are built from identical profile curves: matches
/// vertices and edges strictly within `b.tolerance()` without squeezing profile edges or splitting
/// edges at nearby vertices.
pub fn stitch_and_orient_exact_sweep(
    k: &mut Kernel,
    b: &mut Brep,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
) -> Result<()> {
    stitch_and_orient_exact_sweep_with(k, b, identity, None, false, true)
}

/// Stitches a sweep whose walls and caps are built from identical profile curves strictly within
/// `stitch_tolerance` (defaulting to `b.tolerance()`), without widening to `tol_a + tol_b` or
/// squeezing small profile edges.
///
/// # Errors
///
/// Those of [`stitch_and_orient`].
pub fn stitch_and_orient_exact_sweep_with(
    k: &mut Kernel,
    b: &mut Brep,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
    stitch_tolerance: Option<f64>,
    split_edges_with_vertices: bool,
    remove_laminar_slivers: bool,
) -> Result<()> {
    k.check_cancelled(OP)?;
    let raises = StitchRaises::before(b);
    let tol = match stitch_tolerance {
        Some(t) if t.is_finite() && t > 0.0 => t,
        _ if b.tolerance() > 0.0 => b.tolerance().min(100.0 * ZONE_TOL_3D),
        _ => initial_stitch_tolerance(b.tolerance(), -0.1),
    };
    let outcome = super::p4::stitch_faces_exact_sweep_with(
        k,
        b,
        tol,
        identity,
        split_edges_with_vertices,
        remove_laminar_slivers,
    )?;
    let lamina = outcome.lamina_edges as usize;
    let covered = raises.covered(k, b)?;
    let joined = raises.joined(b);
    plain_edit(k, b, |k, b, env| {
        orient_trimmed_surfaces(k, b, Some(env), true, lamina > 0, None)?;
        Ok(())
    })?;
    keep_stitch_raises(k, b, &covered, &joined)
}

/// The stitch passes and the orientation; with `second_pass`, a second pass at the larger
/// tolerance when the first leaves more than one lamina edge.
fn stitch_and_orient_searching(
    k: &mut Kernel,
    b: &mut Brep,
    options: &StitchAndOrientOptions,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
    outside: Option<FaceuseId>,
    second_pass: bool,
) -> Result<()> {
    k.check_cancelled(OP)?;
    let raises = StitchRaises::before(b);
    let mut lamina = 0;
    let mut tolerance = initial_stitch_tolerance(b.tolerance(), options.stitch_tolerance);
    stitch_faces(
        k,
        b,
        tolerance,
        options.allow_spine_edges,
        &mut lamina,
        identity,
        outside,
    )?;
    if second_pass && lamina > 1 {
        tolerance = if options.stitch_tolerance <= 0.0 {
            tolerance * 20.0
        } else {
            tolerance * 10.0
        };
        stitch_faces(
            k,
            b,
            tolerance,
            options.allow_spine_edges,
            &mut lamina,
            identity,
            outside,
        )?;
    }
    let covered = raises.covered(k, b)?;
    let joined = raises.joined(b);
    plain_edit(k, b, |k, b, env| {
        orient_trimmed_surfaces(
            k,
            b,
            Some(env),
            true,
            options.just_unify.unwrap_or(lamina > 0),
            options.faces_to_swap.as_deref(),
        )?;
        Ok(())
    })?;
    keep_stitch_raises(k, b, &covered, &joined)
}

/// [`stitch_and_orient`] inside the caller's edit: the stitch passes and the orientation
/// edit `b` through the caller's environment `env` (the stitch's glues, squeezes and
/// splits as [`crate::heal::stitch::p1::BorrowedStitchEdits`] naming new curves by
/// `curve_identity`), so no edit of their own nests in the caller's. A caller whose edit
/// has lent the kernel context's callbacks uses this: there [`stitch_and_orient`]'s own
/// edits are refused as nested.
///
/// # Errors
///
/// Those of [`stitch_and_orient`].
pub fn stitch_and_orient_notified(
    k: &mut Kernel,
    b: &mut Brep,
    options: &StitchAndOrientOptions,
    env: &mut EditNotifyEnv<'_>,
    curve_identity: crate::topology::brep::p9::CurveIdentity<'_>,
) -> Result<()> {
    k.check_cancelled(OP)?;
    let raises = StitchRaises::before(b);
    let mut lamina = 0;
    let mut tolerance = initial_stitch_tolerance(b.tolerance(), options.stitch_tolerance);
    stitch_faces_notified(
        k,
        b,
        tolerance,
        options.allow_spine_edges,
        &mut lamina,
        env,
        curve_identity,
    )?;
    if lamina > 1 {
        tolerance = if options.stitch_tolerance <= 0.0 {
            tolerance * 20.0
        } else {
            tolerance * 10.0
        };
        stitch_faces_notified(
            k,
            b,
            tolerance,
            options.allow_spine_edges,
            &mut lamina,
            env,
            curve_identity,
        )?;
    }
    let covered = raises.covered(k, b)?;
    let joined = raises.joined(b);
    orient_trimmed_surfaces(
        k,
        b,
        Some(env),
        true,
        options.just_unify.unwrap_or(lamina > 0),
        options.faces_to_swap.as_deref(),
    )?;
    keep_stitch_raises(k, b, &covered, &joined)
}

/// [`stitch_faces`] editing through `env` ([`stitch_and_orient_notified`]).
fn stitch_faces_notified(
    k: &mut Kernel,
    b: &mut Brep,
    tolerance: f64,
    allow_spine: bool,
    lamina: &mut usize,
    env: &mut EditNotifyEnv<'_>,
    curve_identity: crate::topology::brep::p9::CurveIdentity<'_>,
) -> Result<()> {
    let mut edits = crate::heal::stitch::p1::BorrowedStitchEdits {
        env,
        curve_identity,
    };
    let out = crate::topology::brep::p4::stitch_faces_with_context(
        k,
        b,
        tolerance,
        None,
        allow_spine,
        None,
        Some(&mut edits),
    )?;
    *lamina = usize::try_from(out.lamina_edges)
        .map_err(|_| SolidError::invalid_input(OP, "lamina edge count"))?;
    Ok(())
}

/// `StitchFaces(tol, lNumStitched, lNumLamina, dMaxVGap, dMaxEGap, NULL, bAllowSpine)`:
/// `lamina` receives the remaining lamina edge count; on failure it keeps its value.
pub fn stitch_faces(
    k: &mut Kernel,
    b: &mut Brep,
    tolerance: f64,
    allow_spine: bool,
    lamina: &mut usize,
    identity: Option<crate::query::brep::BrepIdentity<'_>>,
    outside: Option<FaceuseId>,
) -> Result<()> {
    let out = if let Some(outside) = outside {
        crate::topology::brep::p4::stitch_one_solid_with_identity(
            k,
            b,
            tolerance,
            allow_spine,
            identity,
            outside,
        )?
    } else {
        crate::topology::brep::p4::stitch_faces_with_identity(
            k,
            b,
            tolerance,
            None,
            allow_spine,
            identity,
        )?
    };
    *lamina = usize::try_from(out.lamina_edges)
        .map_err(|_| SolidError::invalid_input(OP, "lamina edge count"))?;
    Ok(())
}

/// [`stitch_faces`] that also returns what the stitch closed: each gap, the
/// entities, and the tolerance growth its closure applied (`solidcore#2975`).
///
/// # Errors
///
/// Those of [`stitch_faces`].
fn stitch_faces_reported(
    k: &mut Kernel,
    b: &mut Brep,
    tolerance: f64,
    allow_spine: bool,
    lamina: &mut usize,
    gaps: &mut Vec<ClosedGap>,
) -> Result<()> {
    let (out, pass_gaps) = crate::topology::brep::p4::stitch_faces_with_gap_report(
        k,
        b,
        tolerance,
        None,
        allow_spine,
        None,
    )?;
    gaps.extend(pass_gaps);
    *lamina = usize::try_from(out.lamina_edges)
        .map_err(|_| SolidError::invalid_input(OP, "lamina edge count"))?;
    Ok(())
}

/// [`stitch_and_orient`] that additionally reports what the stitch closed
/// (`solidcore#2975`): for every gap it closed, the entities it glued, the gap it
/// enclosed, and the tolerance growth its closure applied. Geometry bounds are
/// independent of the stitcher's sampled acceptance test and do not feed back
/// into the construction. A caller decides whether the returned bounds suffice.
/// On any error the B-rep is restored, including when certification fails after
/// earlier closures. Errors are never suppressed by legacy status flags. Not upstream
/// (#20373): the B-rep ends with [`stitch_and_orient`]'s covers after the orientation
/// (`StitchRaises`: the raised edges' trimless faces, the joined edges' trims), which the
/// report, of the closures only, does not list.
///
/// # Errors
///
/// As [`stitch_and_orient`], plus [`SolidError::Unsupported`] for curve kinds
/// without a proved enclosure and [`SolidError::InvalidInput`] for invalid data
/// or a non-finite enclosure. No partial report or partial edit is returned.
pub fn stitch_and_orient_reported(
    k: &mut Kernel,
    b: &mut Brep,
    options: &StitchAndOrientOptions,
) -> Result<Vec<ClosedGap>> {
    k.check_cancelled(OP)?;
    b.with_rollback(
        |b| stitch_and_orient_reported_inner(k, b, options),
        Result::is_ok,
    )
}

fn stitch_and_orient_reported_inner(
    k: &mut Kernel,
    b: &mut Brep,
    options: &StitchAndOrientOptions,
) -> Result<Vec<ClosedGap>> {
    let raises = StitchRaises::before(b);
    let mut lamina = 0;
    let mut gaps = Vec::new();
    let mut tolerance = initial_stitch_tolerance(b.tolerance(), options.stitch_tolerance);
    stitch_faces_reported(
        k,
        b,
        tolerance,
        options.allow_spine_edges,
        &mut lamina,
        &mut gaps,
    )?;
    if lamina > 1 {
        tolerance = if options.stitch_tolerance <= 0.0 {
            tolerance * 20.0
        } else {
            tolerance * 10.0
        };
        stitch_faces_reported(
            k,
            b,
            tolerance,
            options.allow_spine_edges,
            &mut lamina,
            &mut gaps,
        )?;
    }
    let covered = raises.covered(k, b)?;
    let joined = raises.joined(b);
    plain_edit(k, b, |k, b, env| {
        orient_trimmed_surfaces(
            k,
            b,
            Some(env),
            true,
            options.just_unify.unwrap_or(lamina > 0),
            options.faces_to_swap.as_deref(),
        )
    })?;
    keep_stitch_raises(k, b, &covered, &joined)?;
    Ok(gaps)
}

/// `SmBrep::OrientTrimmedSurfaces(bNormalsOutward, bJustUnifyNormals, pFacesToSwapUV)`
/// ([`crate::topology::brep::p3::orient_trimmed_surfaces`]), notifying as
/// [`with_p3_notifications`].
fn orient_trimmed_surfaces(
    k: &mut Kernel,
    b: &mut Brep,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    normals_outward: bool,
    just_unify: bool,
    faces_to_swap: Option<&[FaceId]>,
) -> Result<()> {
    with_p3_notifications(k, b, notifications, |k, b, env| {
        let mut marks = crate::topology::topology_traverser::Marks::default();
        crate::topology::brep::p3::orient_trimmed_surfaces(
            k,
            b,
            env,
            &mut marks,
            normals_outward,
            just_unify,
            faces_to_swap,
        )
        .map(drop)
    })
}

/// Deletes a degenerate face and stitches its former boundary topology.
pub fn squeeze_face(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    face: FaceId,
    stitch_tolerance: Option<f64>,
    output: &mut SqueezedFace,
) -> Result<()> {
    plain_edit(k, b, |k, b, env| {
        squeeze_face_in(k, b, editing_enabled, face, stitch_tolerance, output, env)
    })
}

/// [`squeeze_face`] under the edit's notification environment ([`plain_edit`]).
pub fn squeeze_face_in(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    face: FaceId,
    stitch_tolerance: Option<f64>,
    output: &mut SqueezedFace,
    env: &mut EditNotifyEnv<'_>,
) -> Result<()> {
    *output = SqueezedFace::default();
    require_editing(editing_enabled)?;
    b.face(face)?;
    // `SmLockBrepBox`: unlocks when it goes out of scope, whatever the result
    let mut lock = crate::topology::brep::p1::LockBrepBox::new(k, b)?;
    let b = lock.brep();
    let result = (|| {
        let tolerance = stitch_tolerance.unwrap_or_else(|| {
            crate::geom::tol::xsect_tol_3d_from_zones(k, b.tolerance(), b.tolerance())
        });
        // DoRegionNesting, FastEdgeCompare, IgnoreProblems, ValidateResult,
        // SqueezeSmallEdges, MakingManifoldSolid, RemoveLaminarSlivers.
        // SplitEdgesWithVertices retains the manager's native default TRUE.
        let mut callback = crate::heal::stitch::p1::DefaultStitchCallback::new();
        let mut stitch =
            crate::heal::stitch::p1::Stitch::new(&mut callback, tolerance, false, false);
        stitch.fast_edge_compare = true;
        stitch.ignore_problems = true;
        stitch.squeeze_small_edges = true;
        stitch.making_manifold_solid = false;
        stitch.remove_laminar_slivers = false;
        let mut vertices: Vec<_> = face_vertices(b, face)?.into_iter().map(Some).collect();
        let mut edges: Vec<_> = face_edges(b, face)?.into_iter().map(Some).collect();
        let (shell1, shell2) = face_shells(b, face)?;
        let nest = (shell_size(b, shell1)? == 1 || shell_size(b, shell2)? == 1) && shell1 != shell2;
        let mut keep_region = None;
        if nest {
            let r1 = b
                .shell(shell1)?
                .region
                .ok_or_else(|| broken_link(SHELL_NO_REGION))?;
            let r2 = b
                .shell(shell2)?
                .region
                .ok_or_else(|| broken_link(SHELL_NO_REGION))?;
            let n1 = region_size(b, r1)?;
            let n2 = region_size(b, r2)?;
            let keep_first = if region_is_infinite(b, r1)? {
                true
            } else if region_is_infinite(b, r2)? {
                false
            } else if n1 > n2 {
                true
            } else if n2 > n1 {
                false
            } else {
                shell_size(b, shell1)? > shell_size(b, shell2)?
            };
            keep_region = Some(if keep_first { r1 } else { r2 });
        }
        delete_face(k, b, Some(&mut *env), face, false, true, keep_region)?;
        // The stitch's glues, squeezes and splits edit `b` within this edit, through its
        // environment. Its plain helpers would each start an edit of their own, which the
        // lent kernel context refuses as nested: with `ignore_problems` the refusal was
        // silent, and a sliver's two edges stayed apart where upstream glues them.
        let mut edits = crate::heal::stitch::p1::BorrowedStitchEdits {
            env: &mut *env,
            curve_identity: crate::topology::brep::p9::CurveIdentity::Actual(
                &crate::topology::brep::p9::issue_curve_identity,
            ),
        };
        stitch.edits = Some(&mut edits);
        // After face deletion, ordinary stitch failures record SM_ERR but do
        // not suppress the remaining cleanup calls or their partially filled outputs.
        let mut failed = None;
        let vlist_opt =
            ignored_keeping(stitch.stitch_vertex_list(k, b, &mut vertices), &mut failed)?;
        let (surviving, deleted_vertices, deleted_edges) = if let Some(vlist) = vlist_opt {
            (
                vlist.surviving.into_iter().map(Some).collect::<Vec<_>>(),
                vlist.deleted,
                vlist.deleted_edges,
            )
        } else {
            (Vec::new(), Vec::new(), Vec::new())
        };
        let gone: BTreeSet<EdgeId> = deleted_edges.iter().copied().collect();
        edges.retain(|edge| !edge.is_some_and(|e| gone.contains(&e)));
        output.deleted_edges.extend_from_slice(&deleted_edges);
        vertices.clone_from(&surviving);

        let split_opt = ignored_keeping(
            stitch.split_edges_with_vertices(k, b, &mut vertices, &mut edges),
            &mut failed,
        )?;
        let mut new_edges = if let Some(res) = split_opt {
            res.new_edges
        } else {
            Vec::new()
        };

        let edge_opt = ignored_keeping(
            stitch.stitch_edges_of_vertices(k, b, &surviving),
            &mut failed,
        )?;
        let mut deleted_edges = if let Some(res) = edge_opt {
            res.deleted
        } else {
            Vec::new()
        };

        drop_shared_edges(&mut new_edges, &mut deleted_edges);
        output.deleted_vertices.extend(deleted_vertices);
        output.deleted_edges.extend(deleted_edges);
        output.new_edges.extend(new_edges);
        match failed {
            Some(e) => Err(caused(TopologyFailure::FaceStitchFailed, Some(e))),
            None => Ok(()),
        }
    })();
    result
}
