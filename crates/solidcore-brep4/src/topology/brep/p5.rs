// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::brep::p5::*;
pub(crate) use ::solidcore_brep2::topology::brep::p5::*;
pub(crate) use ::solidcore_brep3::topology::brep::p5::*;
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
use crate::topology::brep::p1::SetRegionVoidType;
use crate::topology::brep::p2 as brep_p2;
use crate::topology::face::p4 as face_p4;
use crate::topology::VertexuseId;
use crate::topology::{
    vertex, Brep, EdgeId, FaceId, FaceuseId, LoopId, RegionId, ShellId, VertexId,
};
use std::collections::{BTreeMap, BTreeSet};

/// The existing topology notification environment: real records, attributes,
/// context and entity-to-object mapping, shared with edge editing.
pub(crate) use crate::topology::edge::NotifyEnv as EditNotifyEnv;

/// `Notify(SM_NO_MERGE_IN_BREP, pSurvivingVertex, pVertexToDelete, this)`
/// ([`brep_p2::notify`], no B-rep cache held by the caller).
pub fn notify_merge(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: VertexId,
    deleted: VertexId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    notify_merge_with_body(k, b, survivor, deleted, notifications, None)
}

fn notify_merge_with_body(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: VertexId,
    deleted: VertexId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    body: Option<ObjectRef>,
) -> Result<()> {
    let data = [
        Some(brep_p2::NotifyArg::Entity(crate::error::EntityRef::Vertex(
            survivor,
        ))),
        Some(brep_p2::NotifyArg::Entity(crate::error::EntityRef::Vertex(
            deleted,
        ))),
        Some(brep_p2::NotifyArg::Object(
            body.unwrap_or_else(|| brep_p2::brep_ref(b)),
        )),
    ];
    with_notifications(b, notifications, Some(&mut k.context), |b, env, _| {
        brep_p2::notify_with_body_identity(
            b,
            env,
            None,
            NotifyOperation::MergeInBrep,
            data,
            body.unwrap_or_else(|| brep_p2::brep_ref(b)),
        )
    })
}

/// `SmBrep::DeleteVertex(vertex)` with the caller's notification records, attributes
/// and identities, or (without them) on call-local records
/// ([`crate::topology::brep::p4::with_local_env`]). The context is the kernel's.
pub fn delete_vertex(
    k: &mut Kernel,
    b: &mut Brep,
    vertex: VertexId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    use crate::topology::brep::p4;
    match notifications {
        Some(env) => {
            let mut d = p4::DeleteEnv::from_notify(env);
            p4::delete_vertex(k, b, &mut d, vertex)
        }
        None => p4::with_local_env(|d| p4::delete_vertex(k, b, d, vertex)),
    }
}

/// `SmBrep::DeleteEdge(edge, pOptSurfaceToKeep)`, environment as [`delete_vertex`].
fn delete_edge_with(
    k: &mut Kernel,
    b: &mut Brep,
    edge: EdgeId,
    surface_to_keep: Option<FaceId>,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    use crate::topology::brep::p4;
    match notifications {
        Some(env) => {
            let mut d = p4::DeleteEnv::from_notify(env);
            p4::delete_edge(k, b, &mut d, edge, surface_to_keep)
        }
        None => p4::with_local_env(|d| p4::delete_edge(k, b, d, edge, surface_to_keep)),
    }
}

/// `SmBrep::SqueezeEdge(edge, survivor)` ([`crate::topology::brep::p3::squeeze_edge`]),
/// notifying as [`with_p3_notifications`].
pub fn squeeze_edge(
    k: &mut Kernel,
    b: &mut Brep,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    edge: EdgeId,
    survivor: VertexId,
) -> Result<()> {
    with_p3_notifications(k, b, notifications, |k, b, env| {
        crate::topology::brep::p3::squeeze_edge(k, b, env, edge, survivor)
    })
}

/// Makes a wire edge over the caller's curve interval. Evaluates start before end,
/// then needs the owning B-rep's infinite region; the owned curve drops on error.
pub fn create_wire_edge_from_curve(
    k: &mut Kernel,
    b: &mut Brep,
    curve: Curve,
    interval: Extent1d,
) -> Result<EdgeId> {
    plain_edit(k, b, |k, b, env| {
        create_wire_edge_from_curve_in(k, b, curve, interval, env)
    })
}

/// [`create_wire_edge_from_curve`] notifying through the caller's environment `env`
/// (a caller that keeps its own notification state, e.g. a copy into a store body).
///
/// # Errors
///
/// As [`create_wire_edge_from_curve`].
pub fn create_wire_edge_from_curve_notified(
    k: &mut Kernel,
    b: &mut Brep,
    curve: Curve,
    interval: Extent1d,
    env: &mut EditNotifyEnv<'_>,
) -> Result<EdgeId> {
    create_wire_edge_from_curve_in(k, b, curve, interval, env)
}

/// [`create_wire_edge_from_curve`] under the edit's notification environment ([`plain_edit`]).
fn create_wire_edge_from_curve_in(
    k: &mut Kernel,
    b: &mut Brep,
    curve: Curve,
    interval: Extent1d,
    env: &mut EditNotifyEnv<'_>,
) -> Result<EdgeId> {
    let start = curve.evaluate_point(k, interval.min())?;
    let end = curve.evaluate_point(k, interval.max())?;
    let region = b.infinite_region().ok_or_else(|| {
        Failure::new(OP, TopologyFailure::NoInfiniteRegion)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
    })?;
    let (first, edge, last) = with_p3_notifications(k, b, Some(&mut *env), |k, b, env| {
        let (_, first) = make_shell_vertex(b, region, start, env)?;
        let (edge, last) = make_wire_edge_vertex(
            k,
            b,
            env,
            region,
            first,
            curve,
            interval,
            OrientType::Same,
            end,
        )?;
        Ok((first, edge, last))
    })?;
    if start.distance(end) < b.tolerance() {
        glue_with_notifications(k, b, Some(first), Some(last), None, Some(&mut *env))?;
    }
    Ok(edge)
}

/// `SmBrep::MakeShellVertex(region, point)` ([`super::p9::make_shell_vertex`]).
fn make_shell_vertex(
    b: &mut Brep,
    r: RegionId,
    point: Point3,
    env: &mut EditNotifyEnv<'_>,
) -> Result<(ShellId, VertexId)> {
    super::p9::make_shell_vertex(b, Some(r), point, env)
}

/// `SmBrep::MakeWireEdgeVertex(region, first, curve, interval, orientation, end)`
/// ([`crate::topology::brep::p3::make_wire_edge_vertex`]).
#[allow(clippy::too_many_arguments)]
pub fn make_wire_edge_vertex(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut EditNotifyEnv<'_>,
    r: RegionId,
    first: VertexId,
    curve: Curve,
    interval: Extent1d,
    orientation: OrientType,
    end: Point3,
) -> Result<(EdgeId, VertexId)> {
    crate::topology::brep::p3::make_wire_edge_vertex(
        k,
        b,
        env,
        Some(r),
        first,
        curve,
        &interval,
        orientation,
        end,
    )
}

/// Deletes a degree-two topological vertex, optionally selecting the shorter edge.
/// The native editing-disabled refusal occurs before Notify and input checks.
pub fn delete_topological_vertex(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    vertex: Option<VertexId>,
    edge: Option<EdgeId>,
) -> Result<()> {
    delete_topological_vertex_with_notifications(k, b, editing_enabled, vertex, edge, None)
}

/// Deletes a topological vertex with the caller's real notification environment.
pub fn delete_topological_vertex_with_notifications(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    vertex: Option<VertexId>,
    edge: Option<EdgeId>,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    delete_topological_vertex_joining(k, b, editing_enabled, vertex, edge, notifications)
        .map(|_| ())
}

/// [`delete_topological_vertex_with_notifications`], returning the surviving edge that now
/// runs over both edges' stretch.
pub fn delete_topological_vertex_joining(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    vertex: Option<VertexId>,
    edge: Option<EdgeId>,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<EdgeId> {
    let Some(env) = notifications else {
        return plain_edit(k, b, |k, b, env| {
            delete_topological_vertex_joining(k, b, editing_enabled, vertex, edge, Some(env))
        });
    };
    require_editing(editing_enabled)?;
    crate::error::ignore_status(notify_pre_edit(k, b, Some(env)))?;
    let vertex = vertex.ok_or_else(|| named(TopologyFailure::NoVertexGiven))?;
    let join = prepare_vertex_join(k, b, vertex, edge, false)?;
    apply_vertex_join(k, b, vertex, join, env)
}

fn apply_vertex_join(
    k: &mut Kernel,
    b: &mut Brep,
    vertex: VertexId,
    join: VertexJoin,
    env: &mut EditNotifyEnv<'_>,
) -> Result<EdgeId> {
    let VertexJoin {
        survivor,
        deleted,
        curve,
        interval,
    } = join;
    let survivor_ref = (env.key_of)(crate::error::EntityRef::Edge(survivor));
    let removed_ref = (env.key_of)(crate::error::EntityRef::Edge(deleted));
    crate::geom::object::report_boundary_edit(
        env.context.as_deref_mut(),
        crate::geom::object::BoundaryEdit::BeginJoin {
            survivor: survivor_ref,
            removed: removed_ref,
        },
    );
    if let Some(curve) = curve {
        set_joined_edge_curve(k, b, survivor, None, true, Some(env))?;
        set_joined_edge_curve(k, b, survivor, Some(curve), true, Some(env))?;
        crate::topology::edge::set_interval(b, survivor, &interval)?;
        set_edge_curve_owner(b, survivor, Some(env))?;
    } else {
        crate::topology::edge::set_interval(b, survivor, &interval)?;
    }
    for eu in crate::topology::edge::edgeuses(b, survivor, None, None)? {
        let eu = b.edgeuse_mut(eu)?;
        eu.uv_trim_curve = None;
        eu.drop_curve_fail = None;
    }
    crate::error::ignore_status(notify_edge_merge(k, b, survivor, deleted, Some(env)))?;
    let surviving_vertex = crate::topology::edge::other_vertex(b, deleted, Some(vertex))?
        .ok_or_else(|| broken_link(NO_FAR_VERTEX))?;
    squeeze_edge(k, b, Some(env), deleted, surviving_vertex)?;
    crate::error::ignore_status(notify_edge_pre_edit(k, b, survivor, Some(env)))?;
    if !crate::topology::edge::is_wire(b, survivor)? {
        for eu in crate::topology::edge::edgeuses(b, survivor, None, None)? {
            get_or_create_uv_trim_curve(k, b, eu)?;
        }
    }
    crate::geom::object::report_boundary_edit(
        env.context.as_deref_mut(),
        crate::geom::object::BoundaryEdit::CommitJoin {
            survivor: survivor_ref,
            removed: removed_ref,
        },
    );
    Ok(survivor)
}

/// A constructed rim can keep its join only if remaking its UV trims and covering the
/// final line both fit its existing tolerances. `false` rolls the entire rim edit back.
pub fn join_vertex_without_growth(
    k: &mut Kernel,
    b: &mut Brep,
    vertex: VertexId,
    between_curves: bool,
    env: &mut EditNotifyEnv<'_>,
) -> Result<bool> {
    let Some(join) =
        crate::error::ignored(prepare_vertex_join(k, b, vertex, None, between_curves))?
    else {
        return Ok(true);
    };
    let budget = b.edge(join.survivor)?.tolerance;
    crate::error::ignore_status(notify_pre_edit(k, b, Some(env)))?;
    // Not upstream (#30988): between curves, the joined edge's curve is new to its faces, so
    // its trims are remade tightly where a fit at the edge's tolerance would raise the edge
    // (`Caches::refit_raising_trims`), as a cover test that grows no tolerance remakes them: a
    // fit at that tolerance lies up to it from the edge, and its proved distance raised the
    // edge of an arc joined to the rest of a half disc's rim (10 · 3π/4 and 10 · π/4 long)
    // from 1e-5 to 1.8e-5, so the join was refused.
    let refit = k
        .caches
        .refit_raising_trims
        .replace(between_curves || k.caches.refit_raising_trims.get());
    let joined = apply_vertex_join(k, b, vertex, join, env);
    k.caches.refit_raising_trims.set(refit);
    let e = joined?;
    let edge = b.edge(e)?;
    // Dropping a trim may widen the edge (and its vertices) or change its interval.
    if !bound_within_tolerance(edge.tolerance, budget) {
        return Ok(false);
    }
    let Some(ends) = joined_line_ends(k, edge_curve(b, e)?, edge.interval)? else {
        return Ok(true);
    };
    let (Some(a), Some(z)) = (
        crate::topology::edge::start_vertex(b, e)?,
        crate::topology::edge::end_vertex(b, e)?,
    ) else {
        return Ok(false);
    };
    for v in [a, z] {
        let v = b.vertex(v)?;
        let (gap, needed) = joined_line_end_gaps(k, v.point, ends);
        if !(gap <= budget && needed <= v.tolerance) {
            return Ok(false);
        }
    }
    Ok(a != z)
}
/// `pSurvivingEdge->SetCurve(pCurve, TRUE)` (status ignored upstream): notified, the
/// old curve deleted with `delete_old`. Curves carry no identity in the port (the
/// module's Deviations), so the notification's new/old curve data are null.
pub fn set_joined_edge_curve(
    k: &mut Kernel,
    b: &mut Brep,
    edge: EdgeId,
    curve: Option<Curve>,
    delete_old: bool,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    with_notifications(
        b,
        notifications,
        Some(&mut k.context),
        |b, env, fallback| {
            let mut forwarded = crate::topology::edge::NotifyEnv {
                records: env.records,
                attributes: env.attributes,
                context: env.context.as_deref_mut().or(fallback),
                key_of: env.key_of,
            };
            let options = crate::topology::edge::SetCurveOptions {
                delete_old_curve: delete_old,
                ..crate::topology::edge::SetCurveOptions::default()
            };
            crate::error::ignore_status(crate::topology::edge::set_curve(
                b,
                edge,
                curve,
                options,
                &mut forwarded,
                [None, None],
            ))
        },
    )
}

/// `Notify(SM_NO_MERGE_IN_BREP, pSurvivingEdge, pEdgeToDelete, this)`
/// ([`brep_p2::notify`], no B-rep cache held by the caller).
fn notify_edge_merge(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: EdgeId,
    deleted: EdgeId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    let data = [
        Some(brep_p2::NotifyArg::Entity(crate::error::EntityRef::Edge(
            survivor,
        ))),
        Some(brep_p2::NotifyArg::Entity(crate::error::EntityRef::Edge(
            deleted,
        ))),
        Some(brep_p2::NotifyArg::Object(brep_p2::brep_ref(b))),
    ];
    with_notifications(b, notifications, Some(&mut k.context), |b, env, _| {
        brep_p2::notify(b, env, None, NotifyOperation::MergeInBrep, data)
    })
}

/// Glues vertices, leaving the survivor in place. `wire_edges` is the optional
/// caller-supplied wire list, rather than an empty-list substitute for no list.
pub fn glue_vertices(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: Option<VertexId>,
    deleted: Option<VertexId>,
    wire_edges: Option<&[EdgeId]>,
) -> Result<()> {
    glue_with_notifications(k, b, survivor, deleted, wire_edges, None)
}

/// Glues vertices with the caller's real notification records and attributes.
/// Equal identities, including two null identities, succeed before notification.
pub fn glue_with_notifications(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: Option<VertexId>,
    deleted: Option<VertexId>,
    wire_edges: Option<&[EdgeId]>,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    glue_with_notification_identity(k, b, survivor, deleted, wire_edges, notifications, None)
}

/// Glue vertices with the caller's issued body identity, without changing `Brep::key`.
/// Both the body caller and body-valued notification payloads use `body`.
///
/// # Errors
/// The same ordered topology and notification errors as [`glue_with_notifications`].
pub fn glue_with_body_identity(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: Option<VertexId>,
    deleted: Option<VertexId>,
    wire_edges: Option<&[EdgeId]>,
    notifications: &mut EditNotifyEnv<'_>,
    body: ObjectRef,
) -> Result<()> {
    glue_with_notification_identity(
        k,
        b,
        survivor,
        deleted,
        wire_edges,
        Some(notifications),
        Some(body),
    )
}

fn glue_with_notification_identity(
    k: &mut Kernel,
    b: &mut Brep,
    survivor: Option<VertexId>,
    deleted: Option<VertexId>,
    wire_edges: Option<&[EdgeId]>,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    body: Option<ObjectRef>,
) -> Result<()> {
    let Some(env) = notifications else {
        return plain_edit(k, b, |k, b, env| {
            glue_with_notification_identity(k, b, survivor, deleted, wire_edges, Some(env), body)
        });
    };
    if survivor == deleted {
        return Ok(());
    }
    let survivor = survivor.ok_or_else(|| named(TopologyFailure::NoVertexGiven))?;
    let deleted = deleted.ok_or_else(|| named(TopologyFailure::NoVertexGiven))?;
    crate::error::ignore_status(notify_pre_edit_with_body(k, b, Some(&mut *env), body))?;
    crate::error::ignore_status(notify_vertex_pre_edit_with_body(
        k,
        b,
        survivor,
        Some(&mut *env),
        body,
    ))?;
    crate::error::ignore_status(notify_merge_with_body(
        k,
        b,
        survivor,
        deleted,
        Some(&mut *env),
        body,
    ))?;
    for face in vertex::faces(b, deleted)? {
        crate::error::ignore_status(notify_face_pre_edit_with_body(
            k,
            b,
            face,
            Some(&mut *env),
            body,
        ))?;
    }
    let distance = b.vertex(survivor)?.point.distance(b.vertex(deleted)?.point);
    let mut pair = None;
    // Not upstream (WR-607; SolidCraft change,
    // tangency-labs/smlib 661f79c): every region both vertices are in has its pair of
    // shells, all of which the glue joins (a solid's vertex is in a shell of the solid's
    // region and one of the infinite region's); one pair is kept apart below for the
    // vertex-shell cases.
    let mut pairs = Vec::new();
    for first in vertex::shells(b, survivor)? {
        let region = b.shell(first)?.region;
        for last in vertex::shells(b, deleted)? {
            if region == b.shell(last)?.region {
                pair = Some((first, last));
                pairs.push((first, last));
                break;
            }
        }
    }
    let (first, last) = pair.ok_or_else(|| named(TopologyFailure::VerticesShareNoRegion))?;
    let mut first = Some(first);
    let radius = distance + b.vertex(deleted)?.tolerance;
    if radius > b.vertex(survivor)?.tolerance {
        crate::error::ignore_status(vertex::set_tolerance(b, survivor, radius, true, true))?;
    }
    if vertex::is_shell_vertex(b, deleted)? {
        delete_vertex(k, b, deleted, Some(env))?;
        return Ok(());
    }
    // `IsShellVertex`: the primary vertex use is owned by a shell
    let shell_vertexuse_of_survivor = match vertex::primary_vertexuse(b, survivor)? {
        Some(vu) => match b.vertexuse(vu)?.owner {
            crate::topology::VertexuseOwner::Shell(shell) => Some((vu, shell)),
            _ => None,
        },
        None => None,
    };
    if let Some((vu, shell)) = shell_vertexuse_of_survivor {
        let shell = shell.ok_or_else(|| {
            broken_link(
                "a shell's vertex use names no shell, though the kernel makes a shell vertex's \
                 vertex use in its shell",
            )
        })?;
        if shell_vertexuse(b, shell)? != Some(vu) {
            return Err(defect(
                "the vertex shell does not hold its vertex's vertex use, though the kernel \
                 makes a vertex shell with its vertex use",
            ));
        }
        let region = b
            .shell(shell)?
            .region
            .ok_or_else(|| broken_link(SHELL_NO_REGION))?;
        remove_region_shell(b, region, shell)?;
        destroy_shell(k, b, &mut *env, shell)?;
        first = None;
        remove_vertexuse(b, survivor, vu)?;
        destroy_topology_record(b, crate::error::EntityRef::Vertexuse(vu))?;
    }
    let wires = if let Some(given) = wire_edges {
        given.to_vec()
    } else {
        // GetWireEdges always returns SM_SUCCESS upstream. Errors here mark
        // missing callees or undefined pointer accesses, not an ignored native
        // status; do not invent an empty/partial wire list on those errors.
        shell_wire_edges(k, b, last)?
    };
    // WR-607: the other regions' pairs of shells, and their wire edges, likewise.
    let mut others = Vec::new();
    for (surv, del) in pairs {
        if del == last || surv == del || b.shell(del)?.is_vertex_shell() {
            continue;
        }
        let other_wires = if let Some(given) = wire_edges {
            given.to_vec()
        } else {
            shell_wire_edges(k, b, del)?
        };
        others.push((surv, del, other_wires));
    }
    for vu in vertex::vertexuses(b, deleted)? {
        remove_vertexuse(b, deleted, vu)?;
        post_insert_vertexuse(b, survivor, vu)?;
        // The vertex use now sits on `survivor`'s point rather than `deleted`'s, so its
        // cached vertex/edge and vertex/face gaps are stale (#21432).
        let use_ = b.vertexuse_mut(vu)?;
        use_.vertex_edge_gap.reset();
        use_.vertex_face_gap.reset();
    }
    remove_owned_vertex(b, deleted);
    // `deleted` was just removed from `b.vertex_list` above, so avoid a redundant O(V) rescan.
    b.remove_vertex_record_unlisted(deleted)?;
    if let Some(first) = first.filter(|&first| first != last) {
        if let Some(vu) = shell_vertexuse(b, last)? {
            let vertex = b
                .vertexuse(vu)?
                .vertex
                .ok_or_else(|| broken_link(VU_NO_V))?;
            remove_vertexuse(b, vertex, vu)?;
            clear_shell_list(b, last)?;
            destroy_topology_record(b, crate::error::EntityRef::Vertexuse(vu))?;
        } else {
            transfer_shell_children(k, b, last, first, &wires)?;
        }
        let region = b
            .shell(last)?
            .region
            .ok_or_else(|| broken_link(SHELL_NO_REGION))?;
        remove_region_shell(b, region, last)?;
        destroy_shell(k, b, &mut *env, last)?;
    }
    // WR-607: join the other regions' pairs as well.
    for (surv, del, other_wires) in others {
        transfer_shell_children(k, b, del, surv, &other_wires)?;
        let region = b
            .shell(del)?
            .region
            .ok_or_else(|| broken_link(SHELL_NO_REGION))?;
        remove_region_shell(b, region, del)?;
        destroy_shell(k, b, &mut *env, del)?;
    }
    Ok(())
}

/// `Notify(SM_NO_PRE_EDIT, this, NULL, NULL)` ([`brep_p2::notify`], no B-rep cache
/// held by the caller).
pub fn notify_pre_edit(
    k: &mut Kernel,
    b: &mut Brep,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    notify_pre_edit_with_body(k, b, notifications, None)
}

fn notify_pre_edit_with_body(
    k: &mut Kernel,
    b: &mut Brep,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    body: Option<ObjectRef>,
) -> Result<()> {
    let data = [
        Some(brep_p2::NotifyArg::Object(
            body.unwrap_or_else(|| brep_p2::brep_ref(b)),
        )),
        None,
        None,
    ];
    with_notifications(b, notifications, Some(&mut k.context), |b, env, _| {
        brep_p2::notify_with_body_identity(
            b,
            env,
            None,
            NotifyOperation::PreEdit,
            data,
            body.unwrap_or_else(|| brep_p2::brep_ref(b)),
        )
    })
}

/// `SmBrep::MakeEdgeInFaceWithVU(face, first, last, curve, uv, interval, orientation,
/// max_gap_3d, ...)` without drop-curve state ([`super::p9::make_edge_in_face_with_vu`]).
/// The double gap becomes the `SmZoneTol3d` parameter. The new edge's curve takes its
/// identity from `curve_ref` (a call-local one for the plain entry points, module docs).
#[allow(clippy::too_many_arguments)]
pub fn make_edge_in_face_with_vu(
    k: &Kernel,
    b: &mut Brep,
    env: &mut EditNotifyEnv<'_>,
    f: FaceId,
    first: VertexuseId,
    last: VertexuseId,
    curve: Curve,
    uv: Option<Curve>,
    interval: Extent1d,
    orientation: OrientType,
    max_gap_3d: f64,
    output: &mut EdgeInFace,
    curve_ref: &dyn Fn(EdgeId, i64) -> ObjectRef,
) -> Result<()> {
    let made = super::p9::make_edge_in_face_with_vu(
        k,
        b,
        super::p9::EdgeInFaceInput {
            face: Some(f),
            vertices: [Some(first), Some(last)],
            curve: Some(curve),
            uv_trim: uv,
            drop_fail: None,
            interval,
            orientation,
            curve_zone_tol_3d: crate::geom::tol::zone_tol3d(k, max_gap_3d),
        },
        env,
        curve_ref,
    )?;
    *output = EdgeInFace {
        edge: Some(made.edge),
        loop_: made.loop_,
        face: made.face,
    };
    Ok(())
}

/// Makes the selected regions manifold. `None` means all non-infinite regions;
/// `Some(&[])` means no regions and returns the native `SM_ERR`.
pub fn make_manifold(
    k: &mut Kernel,
    b: &mut Brep,
    regions_to_keep: Option<&[RegionId]>,
    keep_interior_faces: bool,
) -> Result<()> {
    plain_edit(k, b, |k, b, env| {
        make_manifold_in(k, b, regions_to_keep, keep_interior_faces, env)
    })
}

/// [`make_manifold`] under the edit's notification environment ([`plain_edit`]).
fn make_manifold_in(
    k: &mut Kernel,
    b: &mut Brep,
    regions_to_keep: Option<&[RegionId]>,
    keep_interior_faces: bool,
    env: &mut EditNotifyEnv<'_>,
) -> Result<()> {
    // The temporary editing change has no lasting effect on this early return.
    if regions_to_keep.is_some_and(<[RegionId]>::is_empty) {
        return Err(named(TopologyFailure::NoRegionsToKeepGiven));
    }
    let previous = set_editing_enabled(b, true);
    let result = (|| {
        let mut regions = if let Some(given) = regions_to_keep {
            given.to_vec()
        } else {
            let mut all = brep_regions(b)?;
            let infinite = b.infinite_region();
            if let Some(index) = all.iter().position(|r| Some(*r) == infinite) {
                all.remove(index);
            }
            all
        };
        if regions.is_empty() {
            return Err(named(TopologyFailure::NoFiniteRegion));
        }
        let mut marks = crate::topology::topology_traverser::Marks::default();
        for face in brep_faces(b)? {
            let (first, last) = face_shells(b, face)?;
            let r1 = b
                .shell(first)?
                .region
                .ok_or_else(|| broken_link(SHELL_NO_REGION))?;
            let r2 = b
                .shell(last)?
                .region
                .ok_or_else(|| broken_link(SHELL_NO_REGION))?;
            let keep1 = regions.contains(&r1);
            let keep2 = regions.contains(&r2);
            if r1 != r2 && (keep1 != keep2 || (keep_interior_faces && keep1)) {
                continue;
            }
            delete_face_with_marks(k, b, Some(&mut *env), &mut marks, face, false, true, None)?;
        }
        for edge in brep_edges(b)? {
            if crate::topology::edge::is_wire(b, edge)? {
                delete_edge_with(k, b, edge, None, None)?;
            }
        }
        for vertex in brep_vertices(b)? {
            if vertex::is_shell_vertex(b, vertex)? {
                delete_vertex(k, b, vertex, None)?;
            }
        }
        regions = brep_regions(b)?;
        for region in regions {
            let is_infinite = Some(region) == b.infinite_region();
            set_region_is_void(b, region, is_infinite)?;
        }
        Ok(())
    })();
    // Upstream restores in a destructor.
    set_editing_enabled(b, previous);
    result
}
/// `SmBrep::DeleteFace(face, bDeleteEdgesVertices, bDoRegionNesting, NULL,
/// pOptRegionToKeep)` ([`crate::topology::brep::p3::delete_face`]), notifying as
/// [`with_p3_notifications`].
pub fn delete_face(
    k: &mut Kernel,
    b: &mut Brep,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    face: FaceId,
    delete_edges_vertices: bool,
    nest: bool,
    keep_region: Option<RegionId>,
) -> Result<()> {
    let mut marks = crate::topology::topology_traverser::Marks::default();
    delete_face_with_marks(
        k,
        b,
        notifications,
        &mut marks,
        face,
        delete_edges_vertices,
        nest,
        keep_region,
    )
}

/// [`delete_face`] reusing a caller-owned [`crate::topology::topology_traverser::Marks`]
/// across a batch of face deletions so mark tables are not reallocated per face.
#[allow(clippy::too_many_arguments)]
fn delete_face_with_marks(
    k: &mut Kernel,
    b: &mut Brep,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    marks: &mut crate::topology::topology_traverser::Marks,
    face: FaceId,
    delete_edges_vertices: bool,
    nest: bool,
    keep_region: Option<RegionId>,
) -> Result<()> {
    use crate::topology::brep::p3 as brep_p3;
    let options = brep_p3::DeleteFaceOptions {
        delete_edges_vertices,
        do_region_nesting: nest,
        region_to_keep: keep_region,
    };
    with_p3_notifications(k, b, notifications, |k, b, env| {
        brep_p3::delete_face(k, b, env, marks, face, options).map(drop)
    })
}

/// `DeleteEdge(pEdge, pSurfToKeep)` followed by `pSurfToKeep->GetFace()`: the face
/// holding the kept surface afterwards. A surface is named by its face here; when
/// `DeleteEdge` merges the faces and swaps the kept surface into the survivor, the
/// kept face's record is deleted and the survivor (the other face of the edge) holds
/// it; otherwise the kept face still does.
pub fn delete_edge_keep_surface(
    k: &mut Kernel,
    b: &mut Brep,
    edge: EdgeId,
    surface_face: FaceId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<FaceId> {
    let mut faces = Vec::new();
    for eu in crate::topology::edge::edgeuses(b, edge, None, None)? {
        if let Some(f) = crate::topology::edgeuse::p1::face(b, eu)? {
            if f != surface_face && !faces.contains(&f) {
                faces.push(f);
            }
        }
    }
    delete_edge_with(k, b, edge, Some(surface_face), notifications)?;
    if b.face(surface_face).is_ok() {
        return Ok(surface_face);
    }
    faces
        .into_iter()
        .find(|&f| b.face(f).is_ok_and(|r| r.surface.is_some()))
        .ok_or_else(|| {
            broken_link(
                "no face with a surface is left after deleting the edge, though the deletion \
                 keeps the kept surface on the face that survives",
            )
        })
}

/// Removes the requested faces then their wire edges and shell vertices.
/// Even an empty list advances and releases one unlocked context traversal mark.
/// Editing-disabled refusal occurs before the mark is acquired.
pub fn remove_faces(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    faces: &[FaceId],
) -> Result<()> {
    plain_edit(k, b, |k, b, env| {
        remove_faces_in(k, b, editing_enabled, faces, env)
    })
}

/// [`remove_faces`] under the caller's notification environment `env` (the objects'
/// `SmTopology` records and attributes), instead of the kernel's (`plain_edit`).
///
/// # Errors
///
/// Those of [`remove_faces`].
pub fn remove_faces_notified(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    faces: &[FaceId],
    env: &mut EditNotifyEnv<'_>,
) -> Result<()> {
    remove_faces_in(k, b, editing_enabled, faces, env)
}

/// [`remove_faces`] under the edit's notification environment ([`plain_edit`]).
fn remove_faces_in(
    k: &mut Kernel,
    b: &mut Brep,
    editing_enabled: bool,
    faces: &[FaceId],
    env: &mut EditNotifyEnv<'_>,
) -> Result<()> {
    require_editing(editing_enabled)?;
    let mut mark = MarkLock::new(core::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
    let result = (|| {
        let mut all_edges = Vec::new();
        let mut all_vertices = Vec::new();
        let mut marks = crate::topology::topology_traverser::Marks::default();
        for &face in faces {
            b.face(face)?;
            for edge in face_edges(b, face)? {
                if !all_edges.contains(&edge) {
                    all_edges.push(edge);
                }
            }
            for vertex in face_vertices(b, face)? {
                if !all_vertices.contains(&vertex) {
                    all_vertices.push(vertex);
                }
            }
            delete_face_with_marks(k, b, Some(&mut *env), &mut marks, face, false, true, None)?;
        }
        for edge in all_edges {
            if crate::topology::edge::is_wire(b, edge)? {
                delete_edge_with(k, b, edge, None, Some(&mut *env))?;
            }
        }
        for vertex in all_vertices {
            if vertex::is_shell_vertex(b, vertex)? {
                delete_vertex(k, b, vertex, Some(&mut *env))?;
            }
        }
        Ok(())
    })();
    // Upstream releases in a destructor; a release failure never hides `result`.
    let released = mark.release(core::slice::from_mut(&mut k.context));
    result.and(released)
}

/// Not upstream (#18166, #20373): [`StitchRaises`]' covers after the orientation: the
/// trimless faces of the raised edges (`covered`), then the UV trims of the joined edges
/// (`joined`).
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub fn keep_stitch_raises(
    k: &Kernel,
    b: &mut Brep,
    covered: &[(EdgeId, FaceId)],
    joined: &[EdgeId],
) -> Result<()> {
    crate::error::ignored(crate::topology::edgeuse::p3::keep_trimless_faces_covered(
        k, b, covered,
    ))?;
    crate::topology::edgeuse::p3::cover_joined_trims(k, b, joined)
}

/// Scales about the current origin then applies the placement. The identity exit
/// precedes notifications, geometry conversion and tolerance scaling, even with
/// `scale_tolerances = true`. Nonidentity transformation requires part 2's Notify
/// before any point or geometry is changed; those continuations are uncertified.
pub fn transform(
    k: &mut Kernel,
    b: &mut Brep,
    placement: &Axis2Placement,
    scale: Option<Vec3>,
    scale_tolerances: bool,
) -> Result<()> {
    transform_with_notifications(k, b, placement, scale, scale_tolerances, None)
}

/// Transforms a B-rep using the actual topology notification environment.
pub fn transform_with_notifications(
    k: &mut Kernel,
    b: &mut Brep,
    placement: &Axis2Placement,
    scale: Option<Vec3>,
    scale_tolerances: bool,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    if let Some(env) = notifications {
        transform_in(k, b, placement, scale, scale_tolerances, env, None, true)
    } else {
        plain_edit(k, b, |k, b, env| {
            transform_in(k, b, placement, scale, scale_tolerances, env, None, true)
        })
    }
}

/// Not upstream (tangency-labs/solidcraft#34228): [`transform_with_notifications`] for a step
/// of a matrix's transform that a mirror follows
/// ([`crate::topology::brep::mirror::transform_matrix`], which takes a reflection apart into
/// rigid moves and mirrors). The mirror replaces every face's surface and removes and makes
/// again every UV trim (`RemoveUVTrimCurves`, `CreateUVTrimCurves`), so the trims this step
/// moves are gone before anything reads them. A rigid move proves each of its trims covered
/// again ([`crate::topology::edgeuse::p3::cover_moved_trims`]); here that proof would be of
/// trims about to be dropped, and it was most of the time a reflection took on a body with
/// many curved faces (an imported part: seconds for each mirror). This step skips it; the
/// trims the mirror makes raise their edges as any new trim does, and the step after the last
/// mirror proves them as any rigid move does. Otherwise as [`transform_with_notifications`].
///
/// # Errors
///
/// As [`transform_with_notifications`].
pub fn transform_ahead_of_mirror(
    k: &mut Kernel,
    b: &mut Brep,
    placement: &Axis2Placement,
    scale: Option<Vec3>,
    scale_tolerances: bool,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    if let Some(env) = notifications {
        transform_in(k, b, placement, scale, scale_tolerances, env, None, false)
    } else {
        plain_edit(k, b, |k, b, env| {
            transform_in(k, b, placement, scale, scale_tolerances, env, None, false)
        })
    }
}

/// Not upstream (#22596): [`transform_with_notifications`] for one of the two moves of a
/// temporary move, the move away and then the move back, as a boolean moves its operands to
/// the origin and back (`boolean::merge::p1::temporary_brep_transform`). `kept` is empty before
/// the move away, which fills it, and the move back takes it ([`KeptGeometry`],
/// [`crate::topology::edgeuse::p3::TemporaryMove`]). The move back sets the geometry the
/// operation in between did not change back to what it was before the move away, bit for bit,
/// and proves the trims only where the operation changed an edge, where the round trip did not
/// bring it back bit for bit, or where an edge cannot be set back
/// ([`crate::topology::edgeuse::p3::prove_temporary_move`]); the move away proves only the
/// last. Otherwise as [`transform_with_notifications`].
///
/// # Errors
///
/// As [`transform_with_notifications`].
pub fn transform_temporarily(
    k: &mut Kernel,
    b: &mut Brep,
    placement: &Axis2Placement,
    scale: Option<Vec3>,
    scale_tolerances: bool,
    notifications: Option<&mut EditNotifyEnv<'_>>,
    kept: &mut crate::topology::edgeuse::p3::TemporaryMove,
) -> Result<()> {
    if let Some(env) = notifications {
        transform_in(
            k,
            b,
            placement,
            scale,
            scale_tolerances,
            env,
            Some(kept),
            true,
        )
    } else {
        plain_edit(k, b, |k, b, env| {
            transform_in(
                k,
                b,
                placement,
                scale,
                scale_tolerances,
                env,
                Some(&mut *kept),
                true,
            )
        })
    }
}

#[allow(clippy::too_many_arguments)] // `prove_trims`: #34228
fn transform_in(
    k: &mut Kernel,
    b: &mut Brep,
    placement: &Axis2Placement,
    scale: Option<Vec3>,
    scale_tolerances: bool,
    env: &mut EditNotifyEnv<'_>,
    kept: Option<&mut crate::topology::edgeuse::p3::TemporaryMove>,
    prove_trims: bool,
) -> Result<()> {
    let owner_keys = env.key_of;
    let mut notifications = Some(env);
    if placement.is_identity(crate::math::EFF_ZERO)
        && scale.is_none_or(|s| s.approx_eq(Vec3::new(1.0, 1.0, 1.0)))
    {
        return Ok(());
    }
    crate::error::ignore_status(notify_pre_edit(k, b, notifications.as_deref_mut()))?;
    if scale.is_some_and(|s| {
        !crate::geom::tol::are_same(s.x, s.y)
            || !crate::geom::tol::are_same(s.x, s.z)
            || s.x < crate::math::EFF_ZERO
    }) {
        turn_to_nurbs(k, b, notifications.as_deref_mut())?;
    }
    // #19910: a rigid move rounds every control point it moves, so a tolerance proved to cover
    // a trim can fall short of it after the move by that rounding; the trims as they are
    // before the move, to raise each edge that needs it after
    // ([`crate::topology::edgeuse::p3::cover_moved_trims`])
    // (#22596: a temporary move proves its trims once, on the move back:
    // [`crate::topology::edgeuse::p3::prove_temporary_move`])
    let mut kept = kept;
    let rigid = scale.is_none_or(|s| s.approx_eq(Vec3::new(1.0, 1.0, 1.0)));
    // (#22596: the move back of a temporary move sets back what the operation in between left
    // as the move away left it, so the round trip leaves it bit for bit as it was
    // ([`KeptGeometry`]); the move away keeps it)
    let (keep, restore) = match kept.as_deref_mut() {
        Some(kept) if rigid => match kept.geometry.take() {
            Some(geometry) => (None, Some(geometry)),
            None => (Some(KeptGeometry::before(b)?), None),
        },
        _ => (None, None),
    };
    let mut temporary_before = None;
    let trims_before = match kept.as_deref_mut() {
        Some(kept) if rigid => {
            temporary_before = Some(crate::topology::edgeuse::p3::before_temporary_move(
                k, b, kept,
            )?);
            None
        }
        // (#34228: not ahead of a mirror, which makes every trim again: `prove_trims` false,
        // [`transform_ahead_of_mirror`])
        _ if rigid && prove_trims => {
            crate::topology::edgeuse::p3::trims_before_move(k, b, &brep_edges(b)?)?
        }
        _ => None,
    };
    let vertices = brep_vertices(b)?;
    for &vertex in &vertices {
        let mut point = b.vertex(vertex)?.point;
        crate::error::ignore_status(notify_vertex_pre_edit(
            k,
            b,
            vertex,
            notifications.as_deref_mut(),
        ))?;
        match restore.as_ref().and_then(|g| g.vertices.get(&vertex)) {
            Some(&(before, after)) if same_bits(point, after) => point = before,
            _ => {
                if let Some(scale) = scale {
                    point.x *= scale.x;
                    point.y *= scale.y;
                    point.z *= scale.z;
                }
                point = placement.transform_point(point);
            }
        }
        set_vertex_point(k, b, vertex, point, notifications.as_deref_mut())?;
    }
    for edge in crate::topology::brep::p1::curve_owners(b, None, &|e| {
        transform_owner_key(
            b,
            crate::EntityRef::Edge(e),
            owner_keys(crate::EntityRef::Edge(e)),
        )
    })? {
        crate::error::ignore_status(notify_edge_pre_edit(
            k,
            b,
            edge,
            notifications.as_deref_mut(),
        ))?;
        let curve = b.edge_mut(edge)?.curve.as_mut().ok_or_else(|| {
            broken_link(
                "an edge curve_owners listed has no curve, though it lists only edges with \
                     a curve",
            )
        })?;
        match restore.as_ref().and_then(|g| g.curves.get(&edge)) {
            Some((before, after)) if curve.content_id() == Some(*after) => {
                curve.restore_kind(before.clone());
            }
            _ => curve.transform(k, placement, scale)?,
        }
    }
    let mut rectangular: Vec<_> = brep_faces(b)?.into_iter().map(Some).collect();
    for face in &mut rectangular {
        if let Some(id) = *face {
            if crate::topology::face::p2::rectangular_trim(b, id)? != 1 {
                *face = None;
            }
        }
    }
    for face in crate::topology::brep::p1::surface_owners(b, None, &|f| {
        transform_owner_key(
            b,
            crate::EntityRef::Face(f),
            owner_keys(crate::EntityRef::Face(f)),
        )
    })? {
        crate::error::ignore_status(notify_face_pre_edit(
            k,
            b,
            face,
            notifications.as_deref_mut(),
        ))?;
        let mut not_transformed = None;
        let surface = b
            .face_mut(face)?
            .surface
            .as_mut()
            .ok_or_else(|| broken_link(SURFACE_OWNER_NO_SURFACE))?;
        if let Some((before, after)) = restore.as_ref().and_then(|g| g.surfaces.get(&face)) {
            if surface.content_id() == Some(*after) && surface.restore_kind(before) {
                continue;
            }
        }
        if ignored_keeping(surface.transform(k, placement, scale), &mut not_transformed)?.is_none()
        {
            let Some(base) = transformed_surface_base(k, surface)? else {
                return Err(caused(
                    TopologyFailure::SurfaceNotTransformable {
                        entity: Some(crate::error::EntityRef::Face(face)),
                    },
                    not_transformed,
                ));
            };
            replace_surface(
                k,
                b,
                face,
                crate::surface::surface::Surface::from(base),
                false,
                None,
                true,
                notifications.as_deref_mut(),
            )?;
        }
    }
    for face in rectangular.into_iter().flatten() {
        b.face_mut(face)?.rectangular_trim = 1;
    }
    if scale.is_some_and(|s| (s.x < 0.0) ^ (s.y < 0.0) ^ (s.z < 0.0)) {
        for edge in brep_edges(b)? {
            reverse_reflection_edgeuses(b, edge)?;
        }
        for face in brep_faces(b)? {
            swap_reflection_shells(b, face)?;
        }
    }
    // #20939: a scale changes every distance, and a scale that is not uniform and positive
    // turns the geometry to NURBS with new parameters, so each edge use's cached largest
    // edge/face gap and gap to its counter-clockwise neighbour (value and parameters) is
    // wrong; they are cleared and measured again when next asked for. The vertex use gaps
    // were cleared as each vertex moved. A placement alone (rotation and translation) keeps
    // distances and parameters, so the caches stay. Upstream keeps them in every case.
    if scale.is_some_and(|s| !s.approx_eq(Vec3::new(1.0, 1.0, 1.0))) {
        for edge in brep_edges(b)? {
            for eu in b.edge(edge)?.edgeuses.clone() {
                let use_ = b.edgeuse_mut(eu)?;
                use_.max_edge_face_gap = crate::heal::gap::EdgeFaceGap::new();
                use_.edge_ccw_edge_gap = crate::heal::gap::EdgeEdgeGap::new();
            }
        }
    }
    if let Some(before) = trims_before {
        crate::topology::edgeuse::p3::cover_moved_trims(k, b, &before, placement.matrix())?;
    }
    if let (Some(keep), Some(kept)) = (keep, kept.as_deref_mut()) {
        kept.geometry = Some(keep.after(b));
    }
    if let (Some(before), Some(kept)) = (temporary_before, kept) {
        crate::topology::edgeuse::p3::prove_temporary_move(k, b, before, placement.matrix(), kept)?;
    }
    // WR-507 (#1520): a scale of 1 (a rotation or reflection) is no scale, and a scale s
    // keeps each tolerance at least its own times s; upstream sets every one to the body
    // tolerance whenever a scale is given.
    let tol_scale = scale.map_or(1.0, |s| max2(s.x.abs(), max2(s.y.abs(), s.z.abs())));
    if scale_tolerances && (tol_scale - 1.0).abs() > crate::math::EFF_ZERO {
        // WR-508 (#1521): the size is the scaled body's bounding box, so a body without
        // vertices (a lone torus) is not sized from an empty box; upstream sizes it from
        // its vertices alone.
        let model_box = crate::query::brep::calculate_bounding_box(
            k,
            &mut *b,
            crate::query::brep::BoundingBoxOptions {
                approx: false,
                tight: false,
                expand_by_zone_tol_3d: false,
            },
        )?;
        let size = model_box.size().length();
        // (the scaled body's size is its own: upstream also stores it on the body's
        // context, which here is every body's default)
        let zone = b.set_this_model_size_estimate(size);
        for vertex in vertices {
            let tol = max2(zone, vertex::tolerance(b, vertex)? * tol_scale);
            crate::error::ignore_status(vertex::set_tolerance(b, vertex, tol, false, false))?;
        }
        for edge in brep_edges(b)? {
            let tol = max2(zone, crate::topology::edge::tolerance(b, edge)? * tol_scale);
            crate::error::ignore_status(crate::topology::edge::set_tolerance(
                b, edge, tol, false, false,
            ))?;
        }
        for face in brep_faces(b)? {
            let tol = max2(
                zone,
                crate::topology::face::p2::tolerance(b, face)? * tol_scale,
            );
            set_face_tolerance(b, face, tol, false, false)?;
        }
    }
    Ok(())
}

/// `SmBrep::TurnToNURBS()` as a plain entry point (the caller keeps no notification
/// state of its own: `plain_edit`), with the geometry owners [`transform`]'s
/// conversion uses.
///
/// # Errors
///
/// Those of [`crate::topology::brep::p3::turn_to_nurbs`]; `InvalidInput` for a call
/// inside another lent edit (before anything changes).
pub fn turn_to_nurbs_plain(k: &mut Kernel, b: &mut Brep) -> Result<()> {
    turn_to_nurbs(k, b, None)
}

/// `SmBrep::TurnToNURBS()` ([`crate::topology::brep::p3::turn_to_nurbs`]), notifying as
/// [`with_p3_notifications`].
fn turn_to_nurbs(
    k: &mut Kernel,
    b: &mut Brep,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    with_p3_notifications(k, b, notifications, |k, b, env| {
        let key_of = env.key_of;
        let mut selection = BTreeMap::new();
        for entity in brep_faces(b)?
            .into_iter()
            .map(crate::EntityRef::Face)
            .chain(brep_edges(b)?.into_iter().map(crate::EntityRef::Edge))
        {
            selection.insert(entity, transform_owner_key(b, entity, key_of(entity)));
        }
        crate::topology::brep::p3::turn_to_nurbs_with_geometry_owners(k, b, env, &|entity| {
            selection
                .get(&entity)
                .copied()
                .unwrap_or_else(|| key_of(entity))
        })
    })
}
pub fn notify_edge_pre_edit(
    k: &mut Kernel,
    b: &mut Brep,
    edge: EdgeId,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    let brep = ObjectRef {
        type_code: crate::geom::a_object::BREP_TYPE,
        key: b.key(),
    };
    with_notifications(
        b,
        notifications,
        Some(&mut k.context),
        |b, env, fallback| {
            let this = (env.key_of)(crate::error::EntityRef::Edge(edge));
            let mut forwarded = crate::topology::edge::NotifyEnv {
                records: env.records,
                attributes: env.attributes,
                context: env.context.as_deref_mut().or(fallback),
                key_of: env.key_of,
            };
            crate::topology::edge::notify(
                b,
                edge,
                &mut forwarded,
                NotifyOperation::PreEdit,
                [Some(this), Some(brep), None],
            )
        },
    )
}
/// `SER(ReplaceSurface(pFace, pNewSurf, bAddToDeletedList, pOptFacesModified,
/// bCreateUVTrimCurves))` ([`brep_p2::replace_surface`]); the face is notified under
/// the caller's identity for it.
#[allow(clippy::too_many_arguments)] // one upstream call
pub fn replace_surface(
    k: &Kernel,
    b: &mut Brep,
    face: FaceId,
    surface: crate::surface::surface::Surface,
    add_to_deleted: bool,
    mut modified: Option<&mut Vec<FaceId>>,
    create_uv_trims: bool,
    notifications: Option<&mut EditNotifyEnv<'_>>,
) -> Result<()> {
    // init output
    if let Some(modified) = modified.as_deref_mut() {
        modified.clear();
    }
    let old = if add_to_deleted {
        brep_p2::OldSurface::AddToDeletedList
    } else {
        brep_p2::OldSurface::Delete
    };
    // The kernel is held immutably here (`SmSurface` evaluation), so an arena-only
    // caller's notifications reach no context callbacks.
    let (_, faces) = with_notifications(b, notifications, None, |b, env, _| {
        let face_ref = (env.key_of)(crate::error::EntityRef::Face(face));
        brep_p2::replace_surface(k, b, env, face, surface, face_ref, old, create_uv_trims)
    })?;
    if let Some(modified) = modified {
        modified.extend(faces);
    }
    Ok(())
}
