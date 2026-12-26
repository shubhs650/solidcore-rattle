// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::topology::brep::p6::*;
pub(crate) use ::solidcore_brep3::topology::brep::p6::*;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::{MarkLock, MarkType, ALL_MARKS};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::intersect::point_class::PointClassification;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::surface::surface::Surface;
use crate::topology::brep::p1::SetRegionVoidType;
use crate::topology::brep::p2::{self as brep_p2, NotifyArg};
use crate::topology::brep::p5 as brep_p5;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{NotifyEnv, NotifyState};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p2::{self as eu2, StepOffOptions};
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::shell::{
    self, ShellMembers, ShellRayAttempt, ShellRayInput, ShellRayState, ShellType,
};
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{self as tr, Entity, Marks};
use crate::topology::{
    Brep, BrepId, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse, FaceuseId, Loop,
    Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId, VertexId, Vertexuse,
    VertexuseId, VertexuseOwner,
};

/// Copy edges to independent wires in `destination`, in input order, returning the new
/// edges (`pNewEdges`). An empty list succeeds without inspecting the destination. Each
/// edge's trimmed NURBS copy is made into a wire edge by part 5's
/// `CreateWireEdgeFromCurve` over the copy's natural interval; then the source edge and
/// its start vertex (and its end vertex, when both edges have two) report the copy
/// (`Notify(SM_NO_COPY, pNew, pDestinationBrep, this)`, statuses ignored; see the
/// module's Deviations).
///
/// # Errors
///
/// Those of `CreateTrimmedNURBSCurve` and `CreateWireEdgeFromCurve` (`SER`); a
/// null-pointer error for a null curve copy or a missing vertex, which upstream
/// dereferences.
pub fn copy_edges(
    destination_kernel: &mut Kernel,
    source: &Brep,
    edges: &[EdgeId],
    destination: &mut Brep,
) -> Result<Vec<EdgeId>> {
    let mut result = Vec::new();
    for &edge in edges {
        let curve = trimmed_bspline(destination_kernel, source, edge)?;
        let interval = curve.natural_interval();
        let new_edge = crate::topology::brep::p5::create_wire_edge_from_curve(
            destination_kernel,
            destination,
            curve,
            interval,
        )?;

        // Notify Copy Edge - propogates attributes and reports copy
        let mut state = brep_p2::ArenaNotifyState::new(source);
        state.seed(destination);
        let data = [brep_p2::brep_ref(destination), brep_p2::brep_ref(source)];
        let mut notify_copy = |old: EntityRef, new: EntityRef| {
            use crate::topology::loopuse::notify_ref;
            crate::error::ignore_status(crate::topology::topology::notify(
                &mut state.records,
                &mut state.attributes,
                Some(&mut destination_kernel.context),
                NotifyOperation::Copy,
                notify_ref(old),
                Some(notify_ref(new)),
                Some(data[0]),
                Some(data[1]),
            ))
        };
        notify_copy(EntityRef::Edge(edge), EntityRef::Edge(new_edge))?;

        // Notify Copy Vertices - propogates attributes and reports copy
        let new_start = crate::topology::edge::start_vertex(destination, new_edge)?
            .ok_or_else(|| broken_link(NEW_EDGE_NO_VERTEX))?;
        let new_end = crate::topology::edge::other_vertex(destination, new_edge, Some(new_start))?
            .ok_or_else(|| broken_link(NEW_EDGE_NO_VERTEX))?;
        let old_start = crate::topology::edge::start_vertex(source, edge)?
            .ok_or_else(|| broken_link(EDGE_NO_VERTEX))?;
        let old_end = crate::topology::edge::other_vertex(source, edge, Some(old_start))?
            .ok_or_else(|| broken_link(EDGE_NO_VERTEX))?;
        notify_copy(EntityRef::Vertex(old_start), EntityRef::Vertex(new_start))?;
        if old_start != old_end && new_start != new_end {
            notify_copy(EntityRef::Vertex(old_end), EntityRef::Vertex(new_end))?;
        }

        // set optional output
        result.push(new_edge);
    }
    Ok(result)
}

/// [`copy_edges`] notifying through the caller's environment: `env` names
/// `destination`'s objects (`env.key_of`) and `source` names those of `src`, as
/// [`crate::topology::brep::p3::copy_vertices_with_context`] does for `CopyVertices`.
/// Each new wire edge is made by `CreateWireEdgeFromCurve` under `env`, and each copy
/// is reported to `env` (`Notify(SM_NO_COPY, pNew, pDestinationBrep, this)`).
///
/// # Errors
///
/// As [`copy_edges`]; `InvalidInput` for a caller key in the kernel's reserved range.
pub fn copy_edges_with_context(
    destination_kernel: &mut Kernel,
    src: &Brep,
    edges: &[EdgeId],
    destination: &mut Brep,
    env: &mut NotifyEnv<'_>,
    source: crate::topology::brep::p3::CopySource<'_>,
) -> Result<Vec<EdgeId>> {
    use crate::topology::brep::p3;
    let p3::CopySource {
        key_of: source_key,
        context: mut source_context,
    } = source;
    p3::with_caller_identities_for(
        destination_kernel,
        destination,
        env,
        Some((src, source_key)),
        edges.len(),
        |k, destination, env| {
            let mut result = Vec::new();
            for &edge in edges {
                let curve = trimmed_bspline(k, src, edge)?;
                let interval = curve.natural_interval();
                let new_edge = brep_p5::create_wire_edge_from_curve_notified(
                    k,
                    destination,
                    curve,
                    interval,
                    env,
                )?;

                // Notify Copy Edge - propogates attributes and reports copy
                let data = (brep_p2::brep_ref(destination), brep_p2::brep_ref(src));
                let mut notify_copy = |env: &mut NotifyEnv<'_>, old: EntityRef, new: EntityRef| {
                    let this = source_key(old);
                    let to = (env.key_of)(new);
                    p3::notify_copy_with_context(
                        env,
                        source_context.as_deref_mut(),
                        this,
                        Some(to),
                        Some(data.0),
                        Some(data.1),
                    )
                };
                notify_copy(env, EntityRef::Edge(edge), EntityRef::Edge(new_edge))?;

                // Notify Copy Vertices - propogates attributes and reports copy
                let new_start = crate::topology::edge::start_vertex(destination, new_edge)?
                    .ok_or_else(|| broken_link(NEW_EDGE_NO_VERTEX))?;
                let new_end =
                    crate::topology::edge::other_vertex(destination, new_edge, Some(new_start))?
                        .ok_or_else(|| broken_link(NEW_EDGE_NO_VERTEX))?;
                let old_start = crate::topology::edge::start_vertex(src, edge)?
                    .ok_or_else(|| broken_link(EDGE_NO_VERTEX))?;
                let old_end = crate::topology::edge::other_vertex(src, edge, Some(old_start))?
                    .ok_or_else(|| broken_link(EDGE_NO_VERTEX))?;
                notify_copy(
                    env,
                    EntityRef::Vertex(old_start),
                    EntityRef::Vertex(new_start),
                )?;
                if old_start != old_end && new_start != new_end {
                    notify_copy(env, EntityRef::Vertex(old_end), EntityRef::Vertex(new_end))?;
                }

                // set optional output
                result.push(new_edge);
            }
            Ok(result)
        },
    )
}

/// Inside the mark lock: select one keeper shell (removing every other shell owned
/// by a loop's first edge use, its children moving to the keeper), build or reuse
/// the two edge uses connecting the new face to each input edge use's edge, and
/// link them into the new loop uses. Returns the keeper shell.
#[allow(clippy::too_many_lines)] // one upstream block
pub fn connect_edge_loops(
    k: &mut Kernel,
    brep: &mut Brep,
    marks: &mut Marks,
    env: &mut NotifyState<'_>,
    mark: MarkType,
    input: ConnectInput<'_, '_>,
    return_stat: &mut Result<()>,
) -> Result<Option<ShellId>> {
    let ConnectInput {
        region,
        face,
        options,
        loopuses,
        surface_key,
    } = input;
    let mut used_edges: Vec<EdgeId> = Vec::new();
    let mut used = 0usize;
    let mut keep_shell: Option<ShellId> = None;

    // for every input EdgeLoop
    for (kk, &count) in options.edge_loops.iter().enumerate() {
        let mut edgeuses1: Vec<EdgeuseId> = Vec::new();
        let mut edgeuses2: Vec<EdgeuseId> = Vec::new();
        let lu1 = *deref(loopuses.upper.get(kk))?;
        let lu2 = *deref(loopuses.lower.get(kk))?;

        // for every input edgeuse in this input loop
        for j in 0..count {
            let mut input_eu = *options.edgeuses.get(used).ok_or_else(|| {
                SolidError::invalid_input(OP, "edge loop exceeds input edge uses")
            })?;
            used += 1;

            // Use the first edge on the first loop to determine the shell to keep.
            if j == 0 {
                if kk == 0 {
                    // keep this edgeuses shell
                    keep_shell = eu::shell(brep, input_eu)?;
                } else {
                    // for subsequent loops - remove unique shells
                    let shell_of_eu = eu::shell(brep, input_eu)?;
                    if shell_of_eu != keep_shell {
                        let del_shell = deref(shell_of_eu)?;
                        let keep = deref(keep_shell)?;

                        // move all shell faceuses and edgesuses to pKeepShell
                        crate::topology::topology_traverser::remove_shell(
                            k, brep, del_shell, keep,
                        )?;

                        // remove shell from its Region->Shell list
                        let reg = deref(eu::shell_region(brep, del_shell)?)?;
                        region_remove(brep, reg, del_shell)?;

                        // delete the shell
                        delete_shell(k, brep, env, del_shell)?;
                    }
                }
            }

            // if the edge is an unmarked wire
            let edge = deref(brep.edgeuse(input_eu)?.edge)?;
            if crate::topology::edge::is_wire(brep, edge)?
                && !marks.is_marked(k, Entity::Edge(edge), mark)
            {
                // Place existing edgeuses into the edgeuse array
                edgeuses1.push(input_eu);
                edgeuses2.push(deref(eu::mate(brep, input_eu)?)?);
                // so that the second time we create new edgeuses for it
                marks.mark(k, Entity::Edge(edge), mark);
            } else {
                // Create and set new edgeuse/vertexuse pair
                let new_eu1 = brep.add_edgeuse_record(Edgeuse::default())?;
                let new_eu2 = brep.add_edgeuse_record(Edgeuse::default())?;
                let new_vu1 = brep.add_vertexuse_record(Vertexuse::default())?;
                let new_vu2 = brep.add_vertexuse_record(Vertexuse::default())?;
                for entity in [
                    EntityRef::Edgeuse(new_eu1),
                    EntityRef::Edgeuse(new_eu2),
                    EntityRef::Vertexuse(new_vu1),
                    EntityRef::Vertexuse(new_vu2),
                ] {
                    register(env, entity);
                }
                brep.edgeuse_mut(new_eu1)?.vertexuse = Some(new_vu1);
                brep.edgeuse_mut(new_eu2)?.vertexuse = Some(new_vu2);
                brep.vertexuse_mut(new_vu1)?.owner = VertexuseOwner::Edgeuse(Some(new_eu1));
                brep.vertexuse_mut(new_vu2)?.owner = VertexuseOwner::Edgeuse(Some(new_eu2));
                let input_mate = deref(eu::mate(brep, input_eu)?)?;
                let v1 = deref(
                    brep.vertexuse(deref(brep.edgeuse(input_eu)?.vertexuse)?)?
                        .vertex,
                )?;
                let v2 = deref(
                    brep.vertexuse(deref(brep.edgeuse(input_mate)?.vertexuse)?)?
                        .vertex,
                )?;
                let o1 = eu::orientation(brep, input_eu)?;
                let o2 = eu::orientation(brep, input_mate)?;
                eu::set_orientation(brep, new_eu1, o1)?;
                eu::set_orientation(brep, new_eu2, o2)?;
                post_insert_vertexuse(brep, v1, new_vu1)?;
                post_insert_vertexuse(brep, v2, new_vu2)?;

                // If we have a duplicate edge then we may have to insert it into a
                // different radial sector than that specified by the original. Also
                // its easy to pick the wrong radial sector in cases where a face is
                // being connected to an edge already connected to 2 or more faces.
                // So when bVerifyRadialSectors == TRUE, check those edges.
                if used_edges.contains(&edge)
                    || (options.verify_radial_sectors
                        && crate::topology::edge::edgeuse_count(brep, edge)? >= 4)
                {
                    let sector = SectorInput {
                        edge,
                        tmp: new_eu1,
                        loopuse: lu1,
                        region,
                        face,
                        surface_key,
                    };
                    match find_sector(k, brep, env, sector)? {
                        SectorFound::Found(found) => input_eu = found,
                        // Note the problem and carry on.
                        missed => {
                            let note = Failure::new(OP, TopologyFailure::NoSectorForNewEdgeuse);
                            *return_stat = Err(match missed {
                                SectorFound::Failed(e) => note.caused_by(e).into_error(),
                                _ => note.into_error(),
                            });
                            used_edges.push(edge);
                        }
                    }
                } else {
                    used_edges.push(edge);
                }

                // insert new mated edgeuse pair after pEU on the pE radial edgeuse list
                crate::topology::edge::add_oriented_eu_pair(
                    brep,
                    edge,
                    new_eu1,
                    new_eu2,
                    Some(input_eu),
                )?;
                edgeuses1.push(new_eu1);
                edgeuses2.push(new_eu2);
            }

            // Now connect up edgeuses with loopuses
            let eu1 = *deref(edgeuses1.last())?;
            let eu2 = *deref(edgeuses2.last())?;

            // Connect with Loopuse1, then with Loopuse2; the first edge use starts the
            // loop use (keeps order same for queries as input curves)
            for (e, lu) in [(eu1, lu1), (eu2, lu2)] {
                brep.edgeuse_mut(e)?.owner = EdgeuseOwner::Loopuse(Some(lu));
                if j == 0 {
                    brep.loopuse_mut(lu)?.start = LoopuseStart::Edgeuse(Some(e));
                }
            }
        }

        // Connect up clockwise/counter clockwise and loopuse pointers for each edgeuse.
        let (Some(&first_last1), Some(&first_last2)) = (edgeuses1.last(), edgeuses2.last()) else {
            break;
        };
        let mut last1 = first_last1;
        let mut last2 = first_last2;
        for (&eu1, &eu2) in edgeuses1.iter().zip(&edgeuses2) {
            // Connect CW and CCW pointers around loop
            brep.edgeuse_mut(eu1)?.cw = Some(last1);
            brep.edgeuse_mut(last1)?.ccw = Some(eu1);
            brep.edgeuse_mut(eu2)?.ccw = Some(last2);
            brep.edgeuse_mut(last2)?.cw = Some(eu2);

            // Set Last ones
            last1 = eu1;
            last2 = eu2;
        }
    }
    Ok(keep_shell)
}

/// Temporarily connect the new edge use with its loop and edge, give it a temporary
/// UV trim curve, and find the radial sector of the edge containing the new face.
/// Returns the sector's edge use, [`SectorFound::Empty`] when the sectoring found none,
/// and [`SectorFound::Failed`] with its error when it failed with a native status.
fn find_sector(
    k: &mut Kernel,
    brep: &mut Brep,
    env: &mut NotifyState<'_>,
    input: SectorInput,
) -> Result<SectorFound> {
    let SectorInput {
        edge,
        tmp,
        loopuse,
        region,
        face,
        surface_key,
    } = input;
    // Just temporarily connect this with loop and edge so sectoring will work
    {
        let record = brep.edgeuse_mut(tmp)?;
        record.owner = EdgeuseOwner::Loopuse(Some(loopuse));
        record.edge = Some(edge);
    }

    // Create a temporary UV curve to help in the sectoring; the surface loses its
    // owner to prevent trimmed surface cache creation before the face is fully created.
    set_surface_owner(k, brep, env, face, None, surface_key, true)?;

    // Note: don't exit here (status ignored).
    let created = crate::topology::edgeuse::p3::create_uv_trim_curve(k, brep, tmp, false, None);
    match created {
        Ok(created) => {
            // TRUE = delete existing UVTrimCurve; `sCleanUV` deletes the curve at the
            // end of the scope, after the field reset below
            eu::set_uv_trim_curve(
                brep,
                tmp,
                eu::UvTrimCurveArg::New(Box::new(created.curve)),
                0.0,
                true,
                None,
            )?;
        }
        // the status is ignored
        Err(e) if e.is_failed_routine() => {}
        Err(error) => return Err(error),
    }

    // Now do sectoring
    let found = crate::topology::edge::find_radial_sector(
        k,
        brep,
        edge,
        tmp,
        Some(region),
        OrientType::Same,
        None,
    );

    // Reset the temporary field changes
    let face_ref = (env.key_of)(EntityRef::Face(face));
    set_surface_owner(k, brep, env, face, Some(face_ref), surface_key, true)?;
    {
        let record = brep.edgeuse_mut(tmp)?;
        record.uv_trim_curve = None;
        record.owner = EdgeuseOwner::Loopuse(None);
        record.edge = None;
    }

    match found {
        Ok(sector) => Ok(sector
            .radial_edgeuse
            .map_or(SectorFound::Empty, SectorFound::Found)),
        Err(e) if e.upstream_status().is_some() => Ok(SectorFound::Failed(e)),
        Err(error) => Err(error),
    }
}
