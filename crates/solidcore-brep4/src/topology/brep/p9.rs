// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p9` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::topology::brep::p9::*;
pub(crate) use ::solidcore_brep3::topology::brep::p9::*;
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

/// `MakeEdgeInFaceWithVU`'s defined null/editing/VU-compatibility failures.
///
/// # Errors
/// Null face/curve, disabled editing or incompatible VUs, then dependency errors
/// from curve projection/face editing. No topology success is simulated.
pub fn make_edge_in_face_with_vu(
    k: &Kernel,
    b: &mut Brep,
    input: EdgeInFaceInput,
    env: &mut edge::NotifyEnv<'_>,
    curve_ref: &dyn Fn(EdgeId, i64) -> crate::geom::object::ObjectRef,
) -> Result<EdgeInFaceOutput> {
    make_edge_in_face_with_vu_with_curve_identity(
        k,
        b,
        input,
        env,
        CurveIdentity::Legacy(curve_ref),
    )
}

/// Install the actual input Curve using checked identity issuance before `SetCurve`.
/// # Errors
/// Original construction/notification errors or checked identity issuance errors.
pub fn make_edge_in_face_with_vu_with_curve_identity(
    k: &Kernel,
    b: &mut Brep,
    input: EdgeInFaceInput,
    env: &mut edge::NotifyEnv<'_>,
    curve_identity: CurveIdentity<'_>,
) -> Result<EdgeInFaceOutput> {
    use crate::topology::{
        face::{p1 as fp1, p2 as fp2},
        loopuse as lu,
    };
    let face = input
        .face
        .ok_or_else(|| failure(TopologyFailure::NoFaceGiven))?;
    let mut curve = input.curve.ok_or_else(|| {
        Failure::new(OP, TopologyFailure::NoCurveGiven)
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
    })?;
    if !b.editing_enabled() {
        return Err(failure(TopologyFailure::EditingDisabled));
    }
    let [Some(start), Some(mut end)] = input.vertices else {
        return Err(failure(TopologyFailure::VertexusesNotGiven));
    };
    for vu in [start, end] {
        if !matches!(
            b.vertexuse(vu)?.owner,
            VertexuseOwner::Edgeuse(_) | VertexuseOwner::Loopuse(_)
        ) {
            return Err(Failure::new(OP, TopologyFailure::VertexUseNotOnFace)
                .with_status(SM_ERR)
                .into_error());
        }
    }
    let start_faceuse = vertexuse::faceuse(b, start)?;
    if start_faceuse != vertexuse::faceuse(b, end)? {
        return Err(failure(TopologyFailure::VertexusesOnDifferentFaces));
    }
    let fu = required(start_faceuse, "VU pair has no faceuse")?;
    let actual_face = required(b.faceuse(fu)?.face, "VU faceuse has no face")?;
    let face = if face == actual_face {
        face
    } else {
        actual_face
    };
    let listened = env
        .context
        .as_deref()
        .is_some_and(crate::geom::context::Context::has_notify_observers);
    let face_synced_before = !listened && b.is_face_cache_synced(face);
    let start_vertex = required(b.vertexuse(start)?.vertex, "start VU without vertex")?;
    let end_vertex = required(b.vertexuse(end)?.vertex, "end VU without vertex")?;
    let domain = required(b.face(face)?.surface.as_ref(), "face without surface")?
        .natural_uv_domain_with_nurb(k)?;
    let (end_orientation, t_start, t_end) = if input.orientation == OrientType::Same {
        (
            OrientType::Opposite,
            input.interval.min(),
            input.interval.max(),
        )
    } else {
        (OrientType::Same, input.interval.max(), input.interval.min())
    };
    // Decide before editing: a full periodic cut can split the boundary without
    // separating the face. A same-vertex/same-loop connection alone is insufficient.
    // Implementation restriction: only SmCrvOnSurf seams, as supplied by
    // SplitAtSeam, are recognized using their defining UV curves. Equivalent
    // SmCircle or SmBSplineCurve seams are not yet recognized and follow the
    // existing same-loop face-splitting path. This curve-type restriction is
    // an implementation limitation, not a requirement of the BRep topology.
    let new_loop_without_new_face = match curve.kind() {
        crate::curve::curve::CurveKind::CrvOnSurf(on_surf) => {
            super::p1::is_first_nonseparating_seam(
                k,
                b,
                face,
                start,
                end,
                on_surf,
                &input.interval,
            )?
        }
        _ => false,
    };

    let edge_id = b.add_edge_record(crate::topology::Edge::new([start_vertex, end_vertex]))?;
    let mut uses = Vec::new();
    let mut vertexuses = Vec::new();
    for _ in 0..4 {
        uses.push(b.add_edgeuse_record(crate::topology::Edgeuse::default())?);
    }
    for _ in 0..4 {
        vertexuses.push(b.add_vertexuse_record(Vertexuse::default())?);
    }
    register_entities(env, &[EntityRef::Edge(edge_id)]);
    // This actual allocation precedes the original first SetCurve notification.
    // An observer may track pending birth; it is not source/coverage evidence.
    if crate::geom::object::reserve_boundary_source_work(env.context.as_deref_mut(), 4) {
        let target = (env.key_of)(EntityRef::Edge(edge_id));
        crate::geom::object::report_boundary_edit(
            env.context.as_deref_mut(),
            crate::geom::object::BoundaryEdit::FreshAllocated { target },
        );
    }
    for &eu in &uses {
        register_entities(env, &[EntityRef::Edgeuse(eu)]);
    }
    for &vu in &vertexuses {
        register_entities(env, &[EntityRef::Vertexuse(vu)]);
    }
    let [eu1, eu2, eu3, eu4] = uses.as_slice() else {
        return Err(SolidError::invalid_input(
            OP,
            "insertion allocation incomplete",
        ));
    };
    let [eu1, eu2, eu3, eu4] = [*eu1, *eu2, *eu3, *eu4];
    let mut uv_trim = input.uv_trim;
    let mut drop_fail = input.drop_fail;
    let mut max_dist = 0.0;
    let mut deviation = 0.0;
    if uv_trim.is_none() {
        drop_fail = None;
        let face_record = b.face(face)?;
        let surface = required(face_record.surface.as_ref(), "face without surface")?
            .clone_for_evaluation()?;
        let uv_domain = face_record.uv_domain;
        let face_tolerance = face_record.tolerance;
        let dropped = drop_edge_curve_in_face(
            k,
            b,
            face,
            &surface,
            &uv_domain,
            &curve,
            &input.interval,
            face_tolerance,
        )?;
        let mut curves = dropped.uv_curves;
        max_dist = dropped.max_drop_to_surf;
        deviation = dropped.max_approx_dev;
        if curves.len() == 1 {
            uv_trim = curves.pop();
            // pThisUVDropCurveFail is NULL and passed by value in the pinned
            // native signature, so projection cannot populate this pointer.
        }
    }
    let curve_identity = curve_identity.resolve(edge_id, &mut curve, env)?;
    // The native excessive-distance SE(SM_ERR) is logging-only.
    ignore_status(edge::set_curve(
        b,
        edge_id,
        Some(curve),
        edge::SetCurveOptions {
            delete_old_curve: false,
            ..edge::SetCurveOptions::default()
        },
        env,
        [Some(curve_identity), None],
    ))?;
    set_curve_owner(b, edge_id, env, curve_identity)?;
    b.edge_mut(edge_id)?.interval = input.interval;
    let start_lu = required(vertexuse::loopuse(b, start)?, "start VU without loopuse")?;
    let end_lu = required(vertexuse::loopuse(b, end)?, "end VU without loopuse")?;
    let start_loop = required(b.loopuse(start_lu)?.loop_, "start loopuse without loop")?;
    let end_loop = required(b.loopuse(end_lu)?.loop_, "end loopuse without loop")?;
    for ((eu, vu), orientation) in uses.into_iter().zip(vertexuses).zip([
        input.orientation,
        end_orientation,
        input.orientation,
        end_orientation,
    ]) {
        b.edge_mut(edge_id)?.edgeuses.push(eu);
        let record = b.edgeuse_mut(eu)?;
        record.edge = Some(edge_id);
        record.vertexuse = Some(vu);
        record.orientation = orientation;
        b.vertexuse_mut(vu)?.owner = VertexuseOwner::Edgeuse(Some(eu));
    }
    let mut seam = SurfParamType::Neither;
    let mut original_trim_owner = None;
    if let Some(mut trim) = uv_trim {
        // The native parameter has static type SmBSplineCurve*, so other kinds
        // cannot be supplied safely through that interface.
        if !matches!(
            trim.kind(),
            crate::curve::curve::CurveKind::BSpline(_)
                | crate::curve::curve::CurveKind::Line(_)
                | crate::curve::curve::CurveKind::Ellipse(_)
                | crate::curve::curve::CurveKind::Hyperbola(_)
                | crate::curve::curve::CurveKind::Parabola(_)
        ) {
            return Err(SolidError::invalid_input(
                OP,
                "UV trim must derive from SmBSplineCurve",
            ));
        }
        // Attach the first curve before copying, matching the native lifecycle.
        let top = if b.edgeuse(eu1)?.orientation == OrientType::Same {
            eu1
        } else {
            eu2
        };
        // SetOwner(pEu): named by the caller's key, recorded as for the edge's curve
        // (`set_curve_owner`) so the B-rep's checks name the edge use alike
        let top_owner = (env.key_of)(EntityRef::Edgeuse(top));
        trim.set_owner(Some(top_owner), None);
        b.set_geometry_owner_key(EntityRef::Edgeuse(top), Some(top_owner));
        b.edgeuse_mut(top)?.uv_trim_curve = Some(trim);
        b.edgeuse_mut(top)?.drop_curve_fail = drop_fail;
        let mut copy =
            required(b.edgeuse(top)?.uv_trim_curve.as_ref(), "trim disappeared")?.copy(k)?;
        let fail_copy = b.edgeuse(top)?.drop_curve_fail.as_ref().map(|fail| {
            let mut copy = Box::new(crate::surface::surface::p2::DropCurveFail::default());
            copy.assign(fail);
            copy
        });
        seam = required(b.edgeuse(top)?.uv_trim_curve.as_ref(), "trim disappeared")?
            .is_domain_boundary(k, &domain, crate::math::EFF_ZERO)?;
        // Not upstream (WR-361): a domain boundary is a seam only where the surface
        // closes across it. Upstream takes every trim on the boundary for a seam, so
        // an edge along an open boundary (a sliver along a plane face's side) got its
        // other edge use's trim moved to the opposite side of the domain, off its edge
        seam = seam_if_closed(k, b, face, &domain, seam)?;
        if seam != SurfParamType::Neither {
            let translation = match seam {
                SurfParamType::UMin => Vec3::new(domain.x_length(), 0.0, 0.0),
                SurfParamType::UMax => Vec3::new(-domain.x_length(), 0.0, 0.0),
                SurfParamType::VMin => Vec3::new(0.0, domain.y_length(), 0.0),
                SurfParamType::VMax => Vec3::new(0.0, -domain.y_length(), 0.0),
                _ => Vec3::ZERO,
            };
            let mut transform = Axis2Placement::default();
            transform.translate(translation);
            copy.transform(k, &transform, None)?;
        }
        let bottom = if b.edgeuse(eu4)?.orientation == OrientType::Same {
            eu4
        } else {
            eu3
        };
        let bottom_owner = (env.key_of)(EntityRef::Edgeuse(bottom));
        copy.set_owner(Some(bottom_owner), None);
        b.set_geometry_owner_key(EntityRef::Edgeuse(bottom), Some(bottom_owner));
        b.edgeuse_mut(bottom)?.uv_trim_curve = Some(copy);
        b.edgeuse_mut(bottom)?.drop_curve_fail = fail_copy;
        original_trim_owner = Some(top);
    }
    b.edge_mut(edge_id)?.tolerance = crate::math::max3(
        (max_dist * max_dist + deviation * deviation).sqrt(),
        input.curve_zone_tol_3d,
        b.tolerance(),
    );
    face_notify(b, face, env, NotifyOperation::PreEdit)?;
    insert_brep_entity(b, EntityRef::Edge(edge_id))?;
    let mut output = EdgeInFaceOutput {
        edge: edge_id,
        loop_: None,
        face: None,
    };
    let cache_delta = if start_loop == end_loop {
        edge::insert_manifold_edge_end(b, edge_id, Some(start), true)?;
        let old_top = required(
            vertexuse::loopuse(b, start)?,
            "inserted start without loopuse",
        )?;
        remove_old_loop_vertices(b, start)?;
        if start_vertex == end_vertex {
            let fu1 = required(fp2::upward_faceuse(b, face)?, "face without upward use")?;
            let fu2 = required(b.faceuse(fu1)?.mate, "faceuse without mate")?;
            let lu1 = *required(b.faceuse(fu1)?.loopuses.first(), "face without top loopuse")?;
            let lu2 = *required(
                b.faceuse(fu2)?.loopuses.first(),
                "face without bottom loopuse",
            )?;
            for (eu, lu) in [(eu1, lu1), (eu4, lu1), (eu2, lu2), (eu3, lu2)] {
                b.edgeuse_mut(eu)?.owner = crate::topology::EdgeuseOwner::Loopuse(Some(lu));
            }
            let curve = required(
                b.edge(edge_id)?.curve.as_ref(),
                "inserted edge without curve",
            )?
            .clone();
            let tolerance = b.tolerance();
            end = find_vertex_sector(
                k,
                b,
                VertexSectorInput {
                    face,
                    vertex: end_vertex,
                    curve: &curve,
                    uv_trim: None,
                    parameter: t_end,
                    other_parameter: t_start,
                    orientation: end_orientation,
                    tolerance,
                    validate_sector: false,
                },
            )?
            .unwrap_or(end);
        }
        edge::insert_manifold_edge_end(b, edge_id, Some(end), false)?;
        let mut off_domain = None;
        let (new_face, new_fu1, new_fu2) = if new_loop_without_new_face {
            let fu1 = required(fp2::upward_faceuse(b, face)?, "face without upward use")?;
            let fu2 = required(b.faceuse(fu1)?.mate, "faceuse without mate")?;
            (None, fu1, fu2)
        } else {
            // separating cut: create one new face, in the split face's shell as `GetShell`
            // reads it, through its primary face use (the port's `Face::shell` is a cache
            // the native shell moves do not maintain)
            let cached_shell = b.face(face)?.shell;
            let shell = match b.face(face)?.faceuse {
                Some(fu) => b.faceuse(fu)?.shell.unwrap_or(cached_shell),
                None => cached_shell,
            };
            let new_face = b.add_face_record(crate::topology::Face::new(shell))?;
            let old_surface =
                required(b.face(face)?.surface.as_ref(), "split face without surface")?;
            // (WR-450: the copy keeps the old surface's parameterisation, so the trims of
            // the edge uses that move onto the new face stay on their edges)
            let mut surface = old_surface.copy_and_add_analytics(k)?;
            // (a copy of another kind is checked against the old surface on its natural
            // domain only: trims that leave it are dropped below)
            if std::mem::discriminant(old_surface.kind()) != std::mem::discriminant(surface.kind())
            {
                off_domain = Some(old_surface.natural_uv_domain_with_nurb(k)?);
            }
            let new_face_owner = (env.key_of)(EntityRef::Face(new_face));
            surface.set_owner(Some(new_face_owner));
            b.face_mut(new_face)?.surface = Some(surface);
            b.set_geometry_owner_key(EntityRef::Face(new_face), Some(new_face_owner));
            set_face_tolerance(b, new_face, b.tolerance(), true, true)?;
            b.face_mut(new_face)?.uv_domain = b.face(face)?.uv_domain;
            let new_fu1 = b.add_faceuse_record(crate::topology::Faceuse::default())?;
            let new_fu2 = b.add_faceuse_record(crate::topology::Faceuse::default())?;
            register_entities(
                env,
                &[
                    EntityRef::Face(new_face),
                    EntityRef::Faceuse(new_fu1),
                    EntityRef::Faceuse(new_fu2),
                ],
            );
            b.face_mut(new_face)?.faceuse = Some(new_fu1);
            for (fu, mate, orientation) in [
                (new_fu1, new_fu2, OrientType::Same),
                (new_fu2, new_fu1, OrientType::Opposite),
            ] {
                let record = b.faceuse_mut(fu)?;
                record.face = Some(new_face);
                record.mate = Some(mate);
                record.orientation = orientation;
            }
            let up = required(fp2::upward_faceuse(b, face)?, "face without upward use")?;
            let down = required(b.faceuse(up)?.mate, "faceuse without mate")?;
            let up_shell = required(b.faceuse(up)?.shell, "upward use without shell")?;
            let down_shell = required(b.faceuse(down)?.shell, "downward use without shell")?;
            shell_post_insert(b, up_shell, new_fu1)?;
            shell_post_insert(b, down_shell, new_fu2)?;
            insert_brep_entity(b, EntityRef::Face(new_face))?;
            (Some(new_face), new_fu1, new_fu2)
        };
        let new_loop = b.add_loop_record(Loop {
            face: new_face.unwrap_or(face),
            edges: Vec::new(),
            loopuse: None,
        })?;
        let new_lu1 = b.add_loopuse_record(Loopuse::default())?;
        let new_lu2 = b.add_loopuse_record(Loopuse::default())?;
        register_entities(
            env,
            &[
                EntityRef::Loop(new_loop),
                EntityRef::Loopuse(new_lu1),
                EntityRef::Loopuse(new_lu2),
            ],
        );
        b.loop_mut(new_loop)?.loopuse = Some(new_lu1);
        for (lu, mate, fu) in [(new_lu1, new_lu2, new_fu1), (new_lu2, new_lu1, new_fu2)] {
            *b.loopuse_mut(lu)? = Loopuse {
                loop_: Some(new_loop),
                mate: Some(mate),
                faceuse: Some(fu),
                orientation: OrientType::Same,
                ..Loopuse::default()
            };
            b.faceuse_mut(fu)?.loopuses.push(lu);
        }
        let old_bottom = required(b.loopuse(old_top)?.mate, "old loopuse without mate")?;
        for (lu, eu) in [
            (old_top, eu1),
            (old_bottom, eu2),
            (new_lu1, eu4),
            (new_lu2, eu3),
        ] {
            lu::collect_edgeuses(b, lu, Some(eu))?;
        }
        redistribute_seam_trims(k, b, edge_id, original_trim_owner, seam, &domain)?;
        ignore_status(edge::set_tolerance(
            b,
            edge_id,
            crate::math::max2(input.curve_zone_tol_3d, b.tolerance()),
            true,
            true,
        ))?;
        let delta = if let Some(new_face) = new_face {
            // separating cut
            // Not upstream: the loops' orientations are read from their UV trims first (the
            // sign of the trims' certified signed area, `face::p3::compute_loop_orientation`),
            // which every edge use here has: the new edge's were just set, the others' made
            // when their edges were. Upstream walks the loops' 3D curves (`TRUE`), dropping
            // each sample onto the surface, a point solve per sample: on a procedural round or
            // a spline wall that walk was a quarter of a cut. Trims that do not form a closed
            // connected loop, or whose area's sign the enclosure cannot decide, still go on to
            // that walk.
            let mut swapped = false;
            if !lu::is_outer_loop(b, start_loop)? {
                if let Some(orientation) = crate::error::ignored(compute_loop_orientation(
                    k, b, new_face, new_loop, None, false,
                ))? {
                    if orientation != OrientType::Same
                        && crate::error::ignored(compute_loop_orientation(
                            k, b, face, start_loop, None, false,
                        ))?
                        .is_some()
                    {
                        // The old-loop orientation is diagnostic only, even if opposite.
                        fp1::remove_loop(b, new_face, new_loop)?;
                        fp1::remove_loop(b, face, start_loop)?;
                        for (loop_, orientation) in [
                            (start_loop, OrientType::Same),
                            (new_loop, OrientType::Opposite),
                        ] {
                            let (a, z) = lu::loop_loopuses(b, loop_)?;
                            let z = required(z, "loop without mate")?;
                            b.loopuse_mut(a)?.orientation = orientation;
                            b.loopuse_mut(z)?.orientation = orientation;
                        }
                        fp1::insert_loop(b, new_face, start_loop)?;
                        fp1::insert_loop(b, face, new_loop)?;
                        swapped = true;
                    }
                }
            }
            // (the loops new_face has now, after the separating cut's swap, and again
            // after redistribute_inner_loops for the inner loops it moves over)
            if let Some(domain) = &off_domain {
                drop_trims_off_domain(k, b, new_face, domain)?;
            }
            let moved_loops =
                redistribute_inner_loops(k, b, face, new_face, start_loop, new_loop, env)?;
            if let Some(domain) = &off_domain {
                drop_trims_off_domain(k, b, new_face, domain)?;
            }
            FaceCacheDelta::SplitFace {
                new_face,
                swapped,
                start_loop,
                new_loop,
                moved_loops,
            }
        } else {
            // Both boundary cycles belong to this face. Put one seam side first;
            // the orthogonal seam will join the two cycles into its outer loop.
            faceuse_remove_loopuse(b, new_fu1, old_top)?;
            faceuse_remove_loopuse(b, new_fu2, old_bottom)?;
            faceuse_pre_insert_loopuse(b, new_fu1, old_top)?;
            faceuse_pre_insert_loopuse(b, new_fu2, old_bottom)?;
            for (i, loop_) in fp2::loops(b, face, false, None)?.into_iter().enumerate() {
                let orientation = if i == 0 {
                    OrientType::Same
                } else {
                    OrientType::Opposite
                };
                let (a, z) = lu::loop_loopuses(b, loop_)?;
                let z = required(z, "loop without mate")?;
                b.loopuse_mut(a)?.orientation = orientation;
                b.loopuse_mut(z)?.orientation = orientation;
            }
            FaceCacheDelta::SameFaceNewLoop {
                start_loop,
                new_loop,
            }
        };
        output.loop_ = Some(new_loop);
        output.face = new_face;
        delta
    } else {
        let (mut keep, mut delete) = if lu::is_outer_loop(b, start_loop)? {
            (start_loop, end_loop)
        } else {
            (end_loop, start_loop)
        };
        let keep_lu = required(b.loop_(keep)?.loopuse, "kept loop without loopuse")?;
        let delete_lu = required(b.loop_(delete)?.loopuse, "deleted loop without loopuse")?;
        if lu::is_vertex_loopuse(b, keep_lu)? && !lu::is_vertex_loopuse(b, delete_lu)? {
            core::mem::swap(&mut keep, &mut delete);
        }
        edge::insert_manifold_edge_end(b, edge_id, Some(start), true)?;
        edge::insert_manifold_edge_end(b, edge_id, Some(end), false)?;
        let (mut top, bottom) = lu::loop_loopuses(b, keep)?;
        let mut bottom = required(bottom, "kept loopuse without mate")?;
        let fu = required(b.loopuse(top)?.faceuse, "kept loopuse without faceuse")?;
        if b.faceuse(fu)?.orientation != OrientType::Same {
            core::mem::swap(&mut top, &mut bottom);
        }
        lu::collect_edgeuses(b, top, Some(eu1))?;
        lu::collect_edgeuses(b, bottom, Some(eu2))?;
        remove_old_loop_vertices(b, start)?;
        remove_old_loop_vertices(b, end)?;
        redistribute_seam_trims(k, b, edge_id, original_trim_owner, seam, &domain)?;
        let delete_removed_from_face = b.loop_(delete)?.face == face;
        fp1::remove_loop(b, face, delete)?;
        delete_loop_records(b, delete, env)?;
        FaceCacheDelta::MergedLoops {
            keep,
            delete_removed_from_face,
        }
    };
    brep_notify(
        b,
        env,
        NotifyOperation::AddToBrep,
        EntityRef::Edge(edge_id),
        None,
        Some(curve_identity),
    )?;
    if let Some(new_face) = output.face {
        brep_notify(
            b,
            env,
            NotifyOperation::SplitInBrep,
            EntityRef::Face(face),
            Some(EntityRef::Face(new_face)),
            None,
        )?;
    } else {
        brep_notify(
            b,
            env,
            NotifyOperation::TrimNoSplitInBrep,
            EntityRef::Face(face),
            Some(EntityRef::Edge(edge_id)),
            None,
        )?;
    }
    if original_trim_owner.is_some() {
        ignore_status(edge::set_tolerance(b, edge_id, 2.0 * max_dist, true, true))?;
        ignore_status(edge::set_tolerance(b, edge_id, 2.0 * max_dist, true, true))?;
    }
    vertex::refresh_tolerance(b, start_vertex, false)?;
    vertex::refresh_tolerance(b, end_vertex, false)?;
    // Not upstream (WR-469): each vertex's tolerance grows to twice the farthest edge end
    // at it (the new edge's and every other edge's), so each end lies within half of it
    // (`AssertValid`).
    {
        let record = b.edge(edge_id)?;
        let curve = required(record.curve.as_ref(), "new edge without curve")?;
        let (curve_start, curve_end) = (
            curve.evaluate_point(k, t_start)?,
            curve.evaluate_point(k, t_end)?,
        );
        // the farthest end at the vertex, of the new edge and of every other edge there,
        // so that every end at the vertex lies within half the grown tolerance
        let start_gap = curve_start
            .distance(vertex::point(b, start_vertex)?)
            .max(farthest_end_gap(k, b, start_vertex)?);
        let end_gap = curve_end
            .distance(vertex::point(b, end_vertex)?)
            .max(farthest_end_gap(k, b, end_vertex)?);
        vertex::set_tolerance(b, start_vertex, 2.0 * start_gap, true, true)?;
        vertex::set_tolerance(b, end_vertex, 2.0 * end_gap, true, true)?;
    }
    // These skeleton caches are derived from the authoritative use lists.
    if face_synced_before {
        match cache_delta {
            FaceCacheDelta::SplitFace {
                new_face,
                swapped,
                start_loop,
                new_loop,
                moved_loops,
            } => {
                if swapped || !moved_loops.is_empty() {
                    sync_face_loops_only(b, face)?;
                }
                sync_face_loops_only(b, new_face)?;
                if swapped {
                    sync_loop_cache(b, new_face, start_loop)?;
                    sync_loop_cache(b, face, new_loop)?;
                } else {
                    sync_loop_cache(b, face, start_loop)?;
                    sync_loop_cache(b, new_face, new_loop)?;
                }
                for moved in moved_loops {
                    b.loop_mut(moved)?.face = new_face;
                }
            }
            FaceCacheDelta::SameFaceNewLoop {
                start_loop,
                new_loop,
            } => {
                sync_face_loops_only(b, face)?;
                sync_loop_cache(b, face, start_loop)?;
                sync_loop_cache(b, face, new_loop)?;
            }
            FaceCacheDelta::MergedLoops {
                keep,
                delete_removed_from_face,
            } => {
                if !delete_removed_from_face {
                    sync_face_loops_only(b, face)?;
                }
                sync_loop_cache(b, face, keep)?;
            }
        }
    } else {
        sync_face_cache(b, face)?;
        if let Some(new_face) = output.face {
            sync_face_cache(b, new_face)?;
        }
    }
    sync_edge_cache(b, edge_id)?;
    b.mark_faces_cache_synced(face, output.face);
    Ok(output)
}
