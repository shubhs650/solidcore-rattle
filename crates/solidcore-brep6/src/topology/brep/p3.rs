// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry6::topology::brep::p3::*;
pub(crate) use ::solidcore_geometry10::topology::brep::p3::*;
pub(crate) use ::solidcore_brep1::topology::brep::p3::*;
pub(crate) use ::solidcore_brep2::topology::brep::p3::*;
pub(crate) use ::solidcore_brep3::topology::brep::p3::*;
pub(crate) use ::solidcore_brep4::topology::brep::p3::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeHandle, ObjectKey};
use crate::geom::context::{
    is_reserved_key, Context, IdentitySlot, MarkLock, MarkType, ALL_MARKS, MAX_BREP_SERIAL,
    TOPOLOGY_KEY_BASE,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p1::OffsetParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1;
use crate::topology::brep::p2::{self, NotifyArg, OldSurface};
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edge::{self, NotifyEnv, SetCurveOptions};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p1 as face1;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::shell::{self, ShellMembers, ShellType};
use crate::topology::topology as topo;
use crate::topology::topology_traverser::{self as tt, Entity, FaceTraversalMarks, Marks};
use crate::topology::trimming_tools;
use crate::topology::{
    vertex, vertexuse, Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId,
    LoopuseStart, Region, RegionId, ShellId, VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

// ---- unported callees -----------------------------------------------------------------------

// ---- shells and regions (topology.shell) ----------------------------------------------------

// `SmBoolean` `TRUE`.
use crate::error::SM_TRUE as TRUE;

/// Not upstream (tangency-labs/solidcore#746, the fork's
/// `SmBrep::RemoveSlitLoopsWhereSolidsTouch`): removes the inner loops of no area a
/// volumetric Boolean leaves where solids touch along a curve inside a face (a cylinder
/// resting on the top of a box, united), then splits the shells joined only through
/// them ([`split_disconnected_shells`]). An inner loop is removed only when each of its
/// edges is used exactly twice by the loop and also bounds another face, which keeps
/// it; its uses go as [`delete_face`] removes a face's (edge uses destroyed through
/// `env`, vertex uses taken off their vertices, the loop uses off their face uses).
/// `SmTrimmingTools::CheckFace` rejects such a loop (bad orientation, zero area), and it
/// bounds nothing: the regularized result is the solids touching there, each whole.
/// Returns whether a loop was removed.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` for a loop without both loop uses, an edge use without mate,
/// edge or vertex use, a vertex use without vertex (`NER`); those of the edge use
/// destruction, the topology reads and the shell split.
pub fn remove_slit_loops_where_solids_touch(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
) -> Result<bool> {
    let mut removed = false;
    for f in p1::faces(b, None)? {
        // inner loops only
        let loops = face2::loops(b, f, false, None)?;
        for &l in loops.iter().skip(1) {
            let lu = b.loop_(l)?.loopuse.ok_or_else(|| broken_link(LOOP_NO_LU))?;
            let uses = lu1::edgeuses(b, lu, None, None)?;
            if uses.len() < 2 {
                continue;
            }
            // every edge used twice by the loop, and bounding another face too
            let mut slit = true;
            for &eu in &uses {
                let e = eu1::edge(b, eu)?.ok_or_else(|| broken_link(EU_NO_EDGE))?;
                let mut in_loop = 0usize;
                for &other in &uses {
                    if eu1::edge(b, other)? == Some(e) {
                        in_loop += 1;
                    }
                }
                let other_face = edge::faces(b, e, None)?.iter().any(|&g| g != f);
                slit = in_loop == 2 && other_face;
                if !slit {
                    break;
                }
            }
            if !slit {
                continue;
            }

            // take the loop off its face, then its edge uses and vertex uses off their
            // edges and vertices
            let other_lu = lu1::other_loopuse(b, lu)?.ok_or_else(|| {
                broken_link("a loop use has no mate, though the kernel makes loop uses in pairs")
            })?;
            b.face_mut(f)?.loops.retain(|&x| x != l);
            for x in [lu, other_lu] {
                let fu = lu1::faceuse(b, x)?.ok_or_else(|| {
                    broken_link(
                        "a loop use of a face's loop has no face use, though the kernel puts \
                         every such loop use into the face use it bounds",
                    )
                })?;
                faceuse_remove_loopuse(b, fu, x)?;
            }
            for eu in uses {
                let mate = eu1::mate(b, eu)?.ok_or_else(|| broken_link(EU_NO_MATE))?;
                let e = eu1::edge(b, eu)?.ok_or_else(|| broken_link(EU_NO_EDGE))?;
                edge_remove_edgeuse(b, e, eu)?;
                edge_remove_edgeuse(b, e, mate)?;
                let (vu1, v1) = eu_vertex(b, eu)?;
                vertex_remove_vertexuse(b, v1, vu1)?;
                let (vu2, v2) = eu_vertex(b, mate)?;
                vertex_remove_vertexuse(b, v2, vu2)?;
                crate::topology::edgeuse::p2::destroy(k, b, eu, env)?;
                crate::topology::edgeuse::p2::destroy(k, b, mate, env)?;
            }
            removed = true;
        }
    }
    if removed {
        split_disconnected_shells(k, b)?;
    }
    Ok(removed)
}

/// Not upstream (tangency-labs/solidcore#746, the fork's
/// `SmBrep::SplitDisconnectedShells`): splits each shell into its connected parts, as
/// [`delete_face`] splits a shell a removed face leaves in pieces. The face uses
/// reached through the shell from the first face use's face's first vertex stay; the
/// rest move to a new face-use shell in the same region, which is split in its turn. At
/// most `MAX_SHELL_SPLITS` splits of each shell. A bounded region whose shells split is
/// then regrouped by nesting ([`regroup_split_region`]): the fork gives every part a
/// region of its own, which is right for solids touching along a curve but makes a
/// second solid of a cavity that touched the body's outside.
///
/// # Errors
///
/// Those of the shell traversal, the mark lock, the list edits and the regrouping.
pub fn split_disconnected_shells(k: &mut Kernel, b: &mut Brep) -> Result<()> {
    for r in p1::regions(b, None)? {
        let mut shells = region_shells(b, r)?;
        let mut split = false;
        let mut jj = 0;
        while let Some(&s) = shells.get(jj) {
            jj += 1;
            for _ in 0..MAX_SHELL_SPLITS {
                let all = match &b.shell(s)?.members {
                    ShellMembers::Faceuses(list) => list.clone(),
                    _ => Vec::new(),
                };
                let Some(&first) = all.first() else {
                    break;
                };
                if all.len() < 2 {
                    break;
                }
                let face = eu1::faceuse_face(b, first)?.ok_or_else(|| {
                    broken_link(
                        "a face use has no face, though the kernel makes every face use \
                             for its face",
                    )
                })?;
                let Some(&start) = face_vertices(b, face)?.first() else {
                    break;
                };
                let mut reached = Vec::new();
                let mut marks = Marks::default();
                let mut lock = MarkLock::new(core::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
                let traversed = tt::shell_traversal(
                    k,
                    b,
                    &mut marks,
                    start,
                    s,
                    None,
                    Some(&mut reached),
                    &lock,
                );
                lock.release(core::slice::from_mut(&mut k.context))?;
                traversed?;
                if reached.len() >= all.len() {
                    break;
                }

                // the face uses not reached go to a new shell in this region
                let new_s = b.add_shell_record(crate::topology::Shell::default())?;
                set_shell_type(b, new_s, ShellType::Faceuse)?;
                shell::region_post_insert_shell(b, r, new_s)?;
                split = true;
                let reached_set: std::collections::BTreeSet<FaceuseId> =
                    reached.into_iter().collect();
                let unreached: Vec<FaceuseId> = all
                    .into_iter()
                    .filter(|fu| !reached_set.contains(fu))
                    .collect();
                shell::shell_move_faceuses(b, s, new_s, &unreached)?;
                // the new shell may have parts of its own: it is split in its turn
                shells.push(new_s);
            }
        }
        if split && Some(r) != b.infinite_region() {
            regroup_split_region(k, b, r)?;
        }
    }
    Ok(())
}

/// Not upstream: the shells of bounded region `r` after [`split_disconnected_shells`] split
/// one of them, regrouped into regions as their nesting says. A region is bounded by one
/// outer shell and the voids that lie directly inside it. A void is a face-use shell the
/// region does not lie inside (closed, its face uses facing out of it, so
/// [`crate::topology::Shell::is_inner_shell`], which is true for the shell holding its
/// region, as [`shell::order_region_shells`] reads it, is false). A void lying directly
/// inside another of `r`'s shells that is not one ([`shell::is_inner_shell_of`]) bounds
/// that shell's region; every other shell is the outer shell of a solid of its own, as
/// solids touching along a curve are. The region of the group holding `r`'s first shell
/// stays `r`; each other group gets a new region with `r`'s void flag. Each group's outer
/// shell is listed first, its voids after it in `r`'s order.
///
/// # Errors
///
/// Those of the ray tests: [`crate::topology::Shell::is_inner_shell`]'s (its `SM_ERR` for
/// a shell its rays cannot classify, [`SolidError::Unported`], a cancelled call), and a
/// [`TopologyFailure::VoidOwnerUndecided`] for a void that no outer shell holds where a
/// nesting test was unsure (`SM_UNSURE`): which solid it bounds is not decided, so the
/// region is not regrouped on a guess. Those of the list edits and dangling ids.
fn regroup_split_region(k: &mut Kernel, b: &mut Brep, r: RegionId) -> Result<()> {
    let shells = region_shells(b, r)?;
    // a void of the region: a closed face-use shell the region does not lie inside (an
    // open shell encloses nothing, so it is no void)
    let mut void = Vec::new();
    for &s in &shells {
        let is_void = b.shell(s)?.is_faceuse_shell()
            && b.shell(s)?.is_closed(b, s)?
            && !crate::topology::Shell::is_inner_shell(k, b, s)?;
        void.push(is_void);
    }
    // each shell's outer shell: itself, or the outer shell a void lies directly inside
    let mut outer: Vec<usize> = (0..shells.len()).collect();
    for (i, &s) in shells.iter().enumerate() {
        if !void.get(i).copied().unwrap_or(false) {
            continue;
        }
        let mut held_by = None;
        let mut unsure = false;
        for (j, &t) in shells.iter().enumerate() {
            if i == j || void.get(j).copied().unwrap_or(true) {
                continue;
            }
            let nested = shell::is_inner_shell_of(k, b, s, Some(t))?;
            if nested == TRUE {
                held_by = Some(j);
                break;
            }
            unsure |= nested == crate::error::SM_UNSURE;
        }
        match held_by {
            Some(j) => {
                if let Some(slot) = outer.get_mut(i) {
                    *slot = j;
                }
            }
            None if unsure => {
                return Err(SolidError::topology(
                    OP,
                    TopologyFailure::VoidOwnerUndecided,
                ))
            }
            None => {}
        }
    }
    let keep = outer.first().copied().unwrap_or(0);
    for (o, &head) in shells.iter().enumerate() {
        if outer.get(o) != Some(&o) {
            continue;
        }
        let group: Vec<ShellId> = std::iter::once(head)
            .chain(
                shells
                    .iter()
                    .enumerate()
                    .filter(|&(i, _)| i != o && outer.get(i) == Some(&o))
                    .map(|(_, &s)| s),
            )
            .collect();
        let region = if o == keep {
            r
        } else {
            let new_r = b.add_region_record(Region::new())?;
            let is_void = b.region(r)?.is_void();
            region_set_is_void(b, new_r, is_void)?;
            b.post_insert_region(new_r)?;
            new_r
        };
        for &s in &group {
            shell::region_remove_shell(b, r, s)?;
        }
        for &s in &group {
            shell::region_post_insert_shell(b, region, s)?;
        }
    }
    Ok(())
}

/// `OrientTrimmedSurfaces`: orients the faces so that their normals point out of
/// (`normals_outward`) or into the solid. Unless `just_unify_normals`, each face's
/// orientation is voted by firing rays from points inside it; then the faces reached
/// from it across manifold edges are collected and the smaller set of differently
/// oriented faces is reversed (`SmFace::SwapUV`). `faces_to_swap_uv`
/// (`pOptFacesToSwapUV`) are swapped first and count reversed in the vote.
///
/// # Errors
///
/// `SM_ERR` for a face without edges; `SM_ERR_ASSERT_FAILURE` for a non-orientable
/// B-rep; [`SolidError::Unported`]: the ray votes need the B-rep box (`query.brep`) and
/// edge use evaluation (`topology.edgeuse_p3`), the angle-limited collection
/// `SmEdgeuse::EvaluateBinormal` (`topology.edgeuse_p3`), `SmFace::SwapUV` its
/// `face_p3`/`face_p4` callees; `InvalidInput` for a caller key in the kernel's
/// reserved range.
pub fn orient_trimmed_surfaces(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    marks: &mut Marks,
    normals_outward: bool,
    just_unify_normals: bool,
    faces_to_swap_uv: Option<&[FaceId]>,
) -> Result<OrientResult> {
    with_caller_identities(k, b, env, None, |k, b, env| {
        orient_trimmed_surfaces_in(
            k,
            b,
            env,
            marks,
            normals_outward,
            just_unify_normals,
            faces_to_swap_uv,
        )
    })
}

/// [`orient_trimmed_surfaces`] once the identities are checked and seeded ([`with_caller_identities`]).
#[allow(clippy::too_many_lines)]
fn orient_trimmed_surfaces_in(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    marks: &mut Marks,
    normals_outward: bool,
    just_unify_normals: bool,
    faces_to_swap_uv: Option<&[FaceId]>,
) -> Result<OrientResult> {
    let mut lock = MarkLock::new(core::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
    let mark = lock.mark_type();
    let res = orient_body(
        k,
        b,
        env,
        marks,
        mark,
        normals_outward,
        just_unify_normals,
        faces_to_swap_uv,
    );
    lock.release(core::slice::from_mut(&mut k.context))?;
    res
}

#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn orient_body(
    k: &Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    marks: &mut Marks,
    mark: MarkType,
    normals_outward: bool,
    just_unify_normals: bool,
    faces_to_swap_uv: Option<&[FaceId]>,
) -> Result<OrientResult> {
    // init output
    let mut maybe_not_closed = false;

    let tolerance = b.tolerance();
    let faces = p1::faces(b, None)?;
    let mut faceuses_processed = 0usize;
    let mut swap_faces: Vec<FaceId> = Vec::new();
    let in_swap = |f: FaceId| faces_to_swap_uv.is_some_and(|l| l.contains(&f));
    // The B-rep's bounding sphere radius, taken at the first ray vote. The loop only swaps
    // faces' UVs, which moves no vertex or edge curve, so the box is the same for every
    // face: one box per pass, not one per face (that was faces x faces on a large part).
    let mut radius: Option<f64> = None;

    // Check orientation of each face
    for &face in &faces {
        // if we have processed a faceuse from each face, we're done
        if faceuses_processed >= faces.len() {
            break;
        }

        // skipped processed faces
        if marks.is_marked(k, Entity::Face(face), mark) {
            continue;
        }

        // processing this face uses a faceuse
        faceuses_processed += 1;

        // init voting for rayfire
        let mut same_faces: Vec<FaceId> = Vec::new();
        let mut reverse_faces: Vec<FaceId> = Vec::new();

        // shouldn't be necessary, but avoid ever touching this face again
        marks.mark(k, Entity::Face(face), mark);

        // If this face needs swapping, do it. Aids in bookkeeping later.
        if in_swap(face) {
            // (no SER upstream; fork 60a8a51 passes the status on)
            face1::swap_uv_with_notifications(k, b, face, env)?;
        }

        let (reverse_votes, same_votes) = if just_unify_normals {
            (0u32, 10u32)
        } else {
            match orient_ray_votes(
                k,
                b,
                env,
                marks,
                mark,
                face,
                normals_outward,
                tolerance,
                &mut radius,
            )? {
                RayVotes::Skip => continue,
                RayVotes::Votes {
                    reverse,
                    same,
                    maybe_not_closed: m,
                } => {
                    maybe_not_closed |= m;
                    (reverse, same)
                }
            }
        };

        if reverse_votes == same_votes {
            maybe_not_closed = true;
            continue;
        }

        // votes for deciding which set of faces to flip
        let mut n_reverse = 0u32;
        let mut n_same = 0u32;

        let mut faceuses = Vec::new();
        let up = face2::upward_faceuse(b, face)?.ok_or(null_deref("face without face use"))?;
        let start = if reverse_votes > same_votes {
            // collect all connected downward faceuses
            eu1::faceuse_mate(b, up)?.ok_or(null_deref("face use without mate"))?
        } else {
            // collect all connected upward faceuses
            up
        };
        eu1::faceuse_collect_adjacent(k, b, start, &mut faceuses, None)?;

        // if we get too many faceuses, use a geometric contraint to pick off fewer
        let remaining = faces.len().wrapping_sub(faceuses_processed);
        if faceuses.len() > remaining {
            let angle = crate::math::PI * (11.0 / 12.0);
            faceuses.clear();
            eu1::faceuse_collect_adjacent(k, b, start, &mut faceuses, Some(angle))?;
            if faceuses.len() > remaining {
                // upstream's assert "Nonorientable Brep, gathered faceuses from both sides
                // of some face."
                return Err(SolidError::topology(OP, TopologyFailure::GatheredBothSides));
            }
        }
        faceuses_processed += faceuses.len();

        if reverse_votes > same_votes {
            if same_votes > 0 {
                maybe_not_closed = true;
            }
            reverse_faces.push(face);
            n_reverse += 1;
        } else {
            if reverse_votes > 0 {
                maybe_not_closed = true;
            }
            same_faces.push(face);
            n_same += 1;
        }

        // Faceuses collected are on the positive side and should have same orientation.
        for &fu in &faceuses {
            let swapping = eu1::faceuse_face(b, fu)?.ok_or(null_deref("face use without face"))?;
            marks.mark(k, Entity::Face(swapping), mark);
            if eu1::faceuse_orientation(b, fu)? == OrientType::Opposite {
                if in_swap(swapping) {
                    n_same += 1;
                } else {
                    n_reverse += 1;
                }
                reverse_faces.push(swapping);
            } else {
                if in_swap(swapping) {
                    n_reverse += 1;
                } else {
                    n_same += 1;
                }
                same_faces.push(swapping);
            }
        }

        // If more sReverse votes than sSame votes, we flip the sSameFaces
        if n_reverse > n_same {
            swap_faces.extend(same_faces);
        } else {
            swap_faces.extend(reverse_faces);
        }
    }

    // SwapUV on faces to be reversed
    ignore_soft(brep_notify(
        b,
        env,
        NotifyOperation::PreEdit,
        [brep_arg(b), None, None],
    ))?;
    for f in swap_faces {
        face1::swap_uv_with_notifications(k, b, f, env)?;
    }
    Ok(OrientResult {
        maybe_not_closed_solid: maybe_not_closed,
    })
}

/// The ray firing of [`orient_trimmed_surfaces`] for `face`: up to two consistent
/// ray pairs from points inside the face (on trimmed iso curves through test points
/// of its edge uses), each voting whether the face normal points into the solid. (Not
/// upstream) A pair with a face hit off its start that is a limit root gives no vote and
/// counts as no ray, consistent or not: the next test point is tried.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn orient_ray_votes(
    k: &Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    marks: &mut Marks,
    mark: MarkType,
    face: FaceId,
    normals_outward: bool,
    tolerance: f64,
    radius: &mut Option<f64>,
) -> Result<RayVotes> {
    // five more or less random points
    let test_param = [0.234_567, 0.567_891, 0.789_123, 0.156_789, 0.856_789];

    // Random vector
    let ray_vec = Vec3::new(1.23456, 2.34567, 3.45678).unitize()?;

    // Brep BoundingBox and BoundingSphere (once per orient pass: `radius` keeps it)
    let radius = if let Some(r) = *radius {
        r
    } else {
        k.work_counters.add_orient_box();
        let r = brep_bounding_box(k, b, true, false, true)?
            .sphere_bound()
            .radius;
        *radius = Some(r);
        r
    };

    let fu = face2::upward_faceuse(b, face)?.ok_or(null_deref("face without face use"))?;
    let other_fu = eu1::faceuse_mate(b, fu)?.ok_or(null_deref("face use without mate"))?;

    // When Faceuse is a boundary between two different Regions
    let r1 = eu1::faceuse_region(b, fu)?;
    let r2 = eu1::faceuse_region(b, other_fu)?;
    if r1 != r2 {
        // when upwardFaceuse is connected to infiniteRegion: no work needs to be done
        if r1 == b.infinite_region() {
            return Ok(RayVotes::Skip);
        }
        // (not upstream, #29713) a face of a cavity looks into the cavity's own void
        // region, which is as right as looking into the infinite one
        if let Some(r) = r1 {
            if region_is_void(b, r)? {
                return Ok(RayVotes::Skip);
            }
        }
        // point into different Regions and the first is NOT a void one
        face1::swap_uv_with_notifications(k, b, face, env)?;
        marks.mark(k, Entity::Face(face), mark);
        return Ok(RayVotes::Skip);
    }

    // Get upward facuse and its edgeuses
    let fu = face2::upward_faceuse(b, face)?.ok_or(null_deref("face without face use"))?;
    let edgeuses = eu1::faceuse_edgeuses(b, fu, false, None)?;
    if edgeuses.is_empty() {
        return Err(SolidError::topology(OP, TopologyFailure::FaceWithoutEdges));
        // Face needs to have at least one edge
    }

    let mut reverse = 0u32;
    let mut same = 0u32;
    let mut bad_count = 0u32;
    let mut maybe_not_closed = false;
    let mut rays_fired = 0u32;
    'edgeuses: for &eu in &edgeuses {
        if rays_fired >= 2 {
            break;
        }
        for &t in &test_param {
            if rays_fired >= 2 {
                break;
            }
            // get edgeuse testPoint on the face.
            let (pnt, tan) = normalized_evaluate(k, b, eu, t, true, true)?;

            // build temporary isoParam Curve through the testPoint
            let surface = b
                .face(face)?
                .surface
                .as_ref()
                .ok_or(null_deref("face without surface"))?;
            let (dir, at) = if tan.x.abs() > tan.y.abs() {
                (crate::nurbs::b_spline_surface::SurfParamType::U, pnt.x)
            } else {
                (crate::nurbs::b_spline_surface::SurfParamType::V, pnt.y)
            };
            let iso = surface
                .create_iso_parametric_curve(k, dir, at, b.tolerance(), None, false)?
                .curve;

            // trim isoParamCurve to Face
            let trimmed = face2::create_curves_by_trimming(
                k,
                b,
                face,
                Some(tolerance),
                Some(&[Some(iso)]),
                None,
                true,
                false,
            )?;
            let trimmed = trimmed.curves_3d.unwrap_or_default();

            // skip isoParamCurves outside of the face
            let Some(curve) = trimmed.first() else {
                continue;
            };

            // get a point on the face far from its trim edges
            let ivl = curve.natural_interval();
            let point_in_face = curve.evaluate_point(k, ivl.evaluate(test_param[1]))?;

            // Get Surface Normal for this point.
            let dom = b.face(face)?.uv_domain;
            // the face's surface reaches its face's cache (smsurf_GetSurfaceCache),
            // made on the B-rep: an exact evaluation copy of the surface meanwhile (the
            // face's surface, read again after the trimming's in-place edits)
            let surface = b
                .face(face)?
                .surface
                .as_ref()
                .ok_or(null_deref("face without surface"))?
                .clone_for_evaluation()?;
            let tolerance_3d = b.tolerance();
            let mut sols = crate::geom::solution_array::SolutionArray::new();
            surface.global_point_solve_into_with_context::<CacheObject>(
                k,
                Some(CacheObject::Surface(face)),
                None,
                &mut crate::query::brep::BrepFaceServices::new(b),
                &dom,
                crate::geom::global_solver::SolverOperation::Minimize,
                point_in_face,
                tolerance_3d,
                None,
                crate::geom::global_solver::SolutionRequested::Single,
                &mut sols,
            )?;
            let sol = *sols
                .get(0)
                .ok_or_else(|| SolidError::topology(OP, TopologyFailure::NoFootOnSurface))?;
            let uv = crate::math::Point2::new(sol.start.param(0)?, sol.start.param(1)?);
            let normal = surface.evaluate_normal(
                k,
                uv,
                crate::nurbs::knots::Side::Left,
                crate::nurbs::knots::Side::Left,
            )?;

            // for two rays leaving the surface in either direction
            let mut inside = [false; 2];
            let mut undecided = false;
            for (ll, slot) in inside.iter_mut().enumerate() {
                let mut direction = if ll == 0 { 1.0 } else { -1.0 };
                let new_ray_vec = if normal.dot(ray_vec) < 0.0 {
                    direction = -direction;
                    (ray_vec - normal).unitize()?
                } else {
                    (ray_vec + normal).unitize()?
                };

                // build a ray line segment
                if !normals_outward {
                    direction = -direction;
                }
                let end = point_in_face + direction * radius * 3.0 * new_ray_vec;
                let line = Curve::from(BSplineCurve::create_line_segment(3, point_in_face, end)?);

                // get all ray/brep intersections (editing off while solving)
                let solutions = brep_curve_solve(k, b, &line, tolerance)?;

                // Count the solutions to determine if we are inside or outside: the
                // face/curve intersections
                let mut hits: Vec<(Point3, bool)> = Vec::new();
                for (num_variables, param, limit_root) in solutions {
                    if num_variables == 3 {
                        hits.push((line.evaluate_point(k, param)?, limit_root));
                    }
                }
                match ray_inside(&hits, point_in_face, tolerance) {
                    Some(is_inside) => *slot = is_inside,
                    None => undecided = true,
                }
            }
            // (not upstream) a pair with a limit root votes nothing, and is no bad ray:
            // both rays were still solved, as before
            if undecided {
                continue;
            }

            // Make sure rays are consistent
            if inside[0] == inside[1] {
                bad_count += 1;
                if bad_count == 5 {
                    break;
                }
                maybe_not_closed = true;
                continue;
            }

            // Now let's see if the normal is in the right direction
            if inside[0] {
                reverse += 1;
            } else {
                same += 1;
            }

            // increment the successfully cast ray count
            rays_fired += 1;
        }
        if bad_count > 5 {
            break 'edgeuses;
        }
    }
    Ok(RayVotes::Votes {
        reverse,
        same,
        maybe_not_closed,
    })
}

/// `SmTopologySolver::BrepCurveSolve(this, line, its natural interval, SM_SO_INTERSECT,
/// SM_SR_ALL, tolerance, SM_BIG_DOUBLE, NULL)` with `m_bEditingEnabled` off during the
/// solve: the `(number of variables, curve parameter)` of every solution, with whether it is
/// a limit root (not upstream). The B-rep's spatial cache is built for the call (upstream's was dropped
/// by the pre-edit notification).
fn brep_curve_solve(
    k: &Kernel,
    b: &mut Brep,
    line: &Curve,
    tolerance: f64,
) -> Result<Vec<(usize, f64, bool)>> {
    use crate::intersect::topology_solver::p1::{CurveRef, TopologySolver};
    use crate::intersect::topology_solver::p2::TopologySolveOptions;
    let editing = b.editing_enabled();
    b.set_editing_enabled(false);
    let res = (|| -> Result<Vec<(usize, f64, bool)>> {
        let query = crate::query::brep::BrepQuery::of_brep(b);
        // (CacheMakeOrValidate: the cache with its vertex, curve and surface trees)
        let cache = query.cache(k, b)?;
        // the solve makes the face caches it reaches on the B-rep
        // (smsurf_GetSurfaceCache) and classifies on it
        let identity = query.effective_identity();
        let objects = crate::query::brep::LiveBrepObjects::new(b, &identity, Some(cache))?;
        let sols = TopologySolver::brep_curve_solve(
            k,
            &objects,
            Some(CacheObject::Brep),
            CurveRef {
                curve: line,
                handle: CacheObject::Other(ObjectRef {
                    type_code: BSplineCurve::TYPE,
                    key: ObjectKey(0),
                }),
            },
            &line.natural_interval(),
            TopologySolveOptions {
                operation: crate::geom::global_solver::SolverOperation::Intersect,
                requested: crate::geom::global_solver::SolutionRequested::All,
                tolerance_3d: tolerance,
                best_answer_so_far_sq: crate::math::BIG_DOUBLE,
                opt_vectors: &[],
            },
        )?;
        let mut out = Vec::new();
        for s in sols.as_slice() {
            out.push((s.num_variables, s.start.param(0)?, s.limit_root));
        }
        Ok(out)
    })();
    b.set_editing_enabled(editing);
    res
}
