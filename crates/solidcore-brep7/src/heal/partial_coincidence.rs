// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::partial_coincidence` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::heal::partial_coincidence::*;
use crate::methods::*;

use std::collections::{BTreeSet, HashSet};

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::object::NotifyOperation;
use crate::geom::vector2d::Point2;
use crate::heal::stitch::bounds;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::nurbs::b_spline_curve::p2::ControlPointForm;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_basic::Curve as Nurbs;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::query::curve_surface_gap::{
    curve_face_gap_bound_within, curve_surface_gap_bound_within,
};
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::p1;
use crate::topology::brep::p3::delete_face_preserving_edges_in_edit;
use crate::topology::brep::validation::{validate_pointers, PointerCheck};
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::assert_tests::loop_crosses_itself;
use crate::topology::face::p2 as face2;
use crate::topology::face::p3 as face3;
use crate::topology::loopuse as lu1;
use crate::topology::{
    owner_identity_of, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, LoopEdge, LoopId,
    LoopuseId, LoopuseStart, NamingScheme, VertexId, WriteStamps,
};

use super::coincident_edges;
use super::tolerance_defects::{
    affected_faces, b_spline_of, curve_of, face_incident_edges, grow_plane_domain_for_trim,
    invalid, local_check, midpoint, plane_map, positive, rebind_affected_edges,
    reset_vertex_gap_caches, within, Healed, GAP_SHARE, MAX_EDGES,
};
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};

/// Runs certified partial-coincidence, hairpin-folding, pinched-vertex-merge, and degenerate-trim
/// repair passes across `b` up to the bounded round count, recording edits in `healed`.
pub(super) fn heal_partial_coincidence_and_loops(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    healed: &mut Healed,
) -> Result<bool> {
    let mut any = false;
    let rounds = p1::faces(b, None)?.len().saturating_add(1).min(MAX_EDGES);
    for _ in 0..rounds {
        k.check_cancelled(OP)?;
        let trims_rebuilt = rebuild_degenerate_trims_on_valid_edges(k, b, healed)?;
        let poles_repaired = repair_trim_pole_spans_on_valid_edges(k, b, healed)?;
        let collapsed_two = collapse_certified_two_edge_faces_round(k, b, env, healed)?;
        let folded = fold_hairpins_round(k, b, env, healed)?;
        if !trims_rebuilt && !poles_repaired && !collapsed_two && !folded {
            break;
        }
        any = true;
    }
    Ok(any)
}

/// Runs `op` inside a standing snapshot of `b`, verifying `validate_pointers`, zero tolerance
/// growth, local check non-regression, and no newly introduced loop crossing or missing-seam
/// sector on `watch_faces`. Rolls `b` back cleanly when `op` returns `Ok(false)` or a check fails.
///
/// The checks of `b` as it was (the local check, loop crossings and missing seams of
/// `watch_faces`) are made only for an edit that `op` keeps and that passes the pointer and
/// tolerance checks (not upstream, #32995): most candidates are refused by `op` itself, and the
/// local check of `b` before each one was most of the heal's time on a body with many of them.
/// For a kept edit, `b` is put back as it was to make them, and the edit put back again after.
/// What those checks write to `b` (a missing UV trim they make, an edge tolerance they raise)
/// is therefore kept only when the edit is refused: a kept edit is the body `op` left, where
/// the checks made before `op` used to leave their trims and raises under it (an `exchange`
/// result change).
pub fn try_with_rollback<F>(
    k: &mut Kernel,
    b: &mut Brep,
    extra_edge_tol_cap: f64,
    extra_vertex_tol_cap: f64,
    watch_faces: &[FaceId],
    op: F,
) -> Result<bool>
where
    F: FnOnce(&mut Kernel, &mut Brep) -> Result<bool>,
{
    let mut tol_snap = TolSnapshot::capture(b)?;
    tol_snap.extra_max_edge_tol = extra_edge_tol_cap;
    tol_snap.extra_max_vertex_tol = extra_vertex_tol_cap;

    let backup = b.snapshot()?;
    k.work_counters.add_heal_candidate_snapshot();
    let applied = match op(k, b) {
        Ok(true) => true,
        Err(e) if e.is_cancelled() => {
            b.restore(backup);
            return Err(e);
        }
        Ok(false) | Err(_) => {
            b.restore(backup);
            return Ok(false);
        }
    };

    if !applied {
        b.restore(backup);
        return Ok(false);
    }

    let naming = match b.naming() {
        NamingScheme::Unknown => NamingScheme::Arena,
        other => other,
    };
    let recorded = b.geometry_owner_keys().clone();
    let key_fn = |e: EntityRef| owner_identity_of(naming, recorded.get(&e).copied(), e);
    match validate_pointers(k, b, None, 0, false, &key_fn) {
        Ok(PointerCheck::Passed) => {}
        // A stop while the pointers are read is the caller's stop, not a failed check.
        Err(e) if e.is_cancelled() => {
            b.restore(backup);
            return Err(e);
        }
        Ok(_) | Err(_) => {
            b.restore(backup);
            return Ok(false);
        }
    }
    if !tol_snap.verify_no_growth(b)? {
        b.restore(backup);
        return Ok(false);
    }

    // `b` as it was, for the checks that compare with it: the edit is set aside, the body put
    // back to make them, then set aside again so a refusal below can still put it back.
    let Ok(edited) = b.snapshot() else {
        b.restore(backup);
        return Ok(false);
    };
    b.restore(backup);
    k.work_counters.add_heal_candidate_check();
    let before = (|| -> Result<_> {
        let before_edges = face_incident_edges(b, watch_faces)?;
        let before_local = local_check(k, b, watch_faces, &before_edges)?;
        let mut before_state = Vec::new();
        for &f in watch_faces {
            if b.face(f).is_ok() {
                let crosses = loop_crosses_itself(k, b, f).unwrap_or(true);
                let missing_seam = face_has_missing_seam(k, b, f);
                before_state.push((f, crosses, missing_seam));
            }
        }
        Ok((before_edges, before_local, before_state))
    })();
    // (an error here is the one the checks before `op` returned, with `b` as it came in)
    let (before_edges, before_local, before_state) = before?;
    // The checks may have made a missing UV trim on `b` and raised an edge's tolerance. A
    // raise past the caps refuses the edit, as it did when they ran before it, and `b` stays
    // as the checks left it. A kept edit is put back below as `op` left it, without them.
    if !tol_snap.verify_no_growth(b)? {
        return Ok(false);
    }
    let backup = b.snapshot()?;
    b.restore(edited);

    for (f, before_crosses, before_seam) in before_state {
        if b.face(f).is_ok() {
            if !before_crosses && matches!(loop_crosses_itself(k, b, f), Ok(true)) {
                b.restore(backup);
                return Ok(false);
            }
            if !before_seam && face_has_missing_seam(k, b, f) {
                b.restore(backup);
                return Ok(false);
            }
        }
    }

    if let Some(before_local) = before_local.as_ref() {
        let live_after_edges: Vec<EdgeId> = before_edges
            .into_iter()
            .filter(|&e| b.edge(e).is_ok())
            .collect();
        let regressed = match local_check(k, b, watch_faces, &live_after_edges) {
            Ok(Some(after_local)) => after_local.regressed_from(before_local),
            Ok(None) => false,
            Err(e) if e.is_cancelled() => {
                b.restore(backup);
                return Err(e);
            }
            Err(_) => true,
        };
        if regressed {
            b.restore(backup);
            return Ok(false);
        }
    }
    // The checks above may have made the edit's missing UV trims, raising an edge's
    // tolerance after the gate before them.
    if !tol_snap.verify_no_growth(b)? {
        b.restore(backup);
        return Ok(false);
    }
    Ok(true)
}

/// [`try_with_rollback`] for an `op` that notifies through `env`: `env`'s records and
/// attributes are kept only when the candidate commits, and restored when it is rejected or
/// fails (an edge destroyed and then restored with `b` would otherwise come back without its
/// attributes).
pub fn try_with_rollback_env<F>(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    extra_edge_tol_cap: f64,
    extra_vertex_tol_cap: f64,
    watch_faces: &[FaceId],
    op: F,
) -> Result<bool>
where
    F: FnOnce(&mut Kernel, &mut Brep, &mut NotifyEnv<'_>) -> Result<bool>,
{
    let saved_records = env.records.clone();
    let saved_attributes = env.attributes.clone();
    // Observers hear of the candidate only once it is kept: a refused one is rolled back, and
    // a destruction already sent would name an edge the rollback restores.
    // An unwinding candidate is refused too: a caller that catches the panic and reuses the
    // context gets its enclosing scope back, not the candidate's held calls.
    let scope = env.context.as_deref_mut().map(Context::open_candidate);
    let outcome = catch_unwind(AssertUnwindSafe(|| {
        try_with_rollback(
            k,
            b,
            extra_edge_tol_cap,
            extra_vertex_tol_cap,
            watch_faces,
            |k, b| op(k, b, &mut *env),
        )
    }));
    let keep = matches!(outcome, Ok(Ok(true)));
    if let (Some(scope), Some(context)) = (scope, env.context.as_deref_mut()) {
        context.close_candidate(scope, keep);
    }
    if !keep {
        *env.records = saved_records;
        *env.attributes = saved_attributes;
    }
    match outcome {
        Ok(out) => out,
        Err(panic) => resume_unwind(panic),
    }
}

/// Rebuilds degenerate planar/curved UV trims on otherwise valid edges when certified without
/// tolerance growth.
fn rebuild_degenerate_trims_on_valid_edges(
    k: &mut Kernel,
    b: &mut Brep,
    healed: &mut Healed,
) -> Result<bool> {
    let mut rebuilt_any = false;
    let edges = p1::edges(b, None)?;
    for e in edges {
        k.check_cancelled(OP)?;
        if b.edge(e).is_err() {
            continue;
        }
        let mut has_degen = false;
        let mut faces = Vec::new();
        for eu in edge::edgeuses(b, e, None, None)? {
            if is_trim_degenerate(k, b, e, eu)? {
                has_degen = true;
            }
            if let Some(f) = eu1::face(b, eu)? {
                faces.push(f);
            }
        }
        if !has_degen || faces.is_empty() {
            continue;
        }
        let tol = edge::tolerance(b, e)?;
        let e_ivl = edge::interval(b, e)?;
        let c = curve_of(b, e)?.clone();
        let Some(gaps) = face_gaps_for_curve(k, b, &faces, &c, [e_ivl.min(), e_ivl.max()], tol)?
        else {
            continue;
        };
        let done = try_with_rollback(k, b, 0.0, 0.0, &faces, |k, b| {
            remake_trims_certified(k, b, e, &gaps)?;
            for eu in edge::edgeuses(b, e, None, None)? {
                if is_trim_degenerate(k, b, e, eu)? {
                    return Ok(false);
                }
            }
            Ok(true)
        })?;
        if done {
            healed.partial_rebuilt_trims += 1;
            rebuilt_any = true;
        }
    }
    Ok(rebuilt_any)
}

/// Collapses any single-loop 2-edge sliver face whose two distinct edges are certified coincident
/// without tolerance growth, including curved/line pairs that two-edge rigid curve bounds miss.
fn collapse_certified_two_edge_faces_round(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    healed: &mut Healed,
) -> Result<bool> {
    let mut any = false;
    for f in p1::faces(b, None)? {
        k.check_cancelled(OP)?;
        let Some(plan) = plan_two_edge_face_collapse(k, b, f)? else {
            continue;
        };
        let bound = plan.bound;
        let watch = [plan.other_keep, plan.other_drop];
        let mut plan_slot = Some(plan);
        let ok = try_with_rollback_env(k, b, env, 0.0, 0.0, &watch, |k, b, env| {
            let Some(plan) = plan_slot.take() else {
                return Ok(false);
            };
            delete_face_preserving_edges_in_edit(k, b, env, f)?;
            apply_three_face_stitch(k, b, env, plan)?;
            Ok(true)
        })?;
        if ok {
            healed.collapsed.push((f, bound));
            healed.largest_partial_bound = healed.largest_partial_bound.max(bound);
            any = true;
        }
    }
    Ok(any)
}

/// Attempts to merge two close opposite vertices `v_a != v_b` of consecutive edges `(eu_a, eu_b)`
/// meeting at `v_shared`, then immediately folds the resulting equal-endpoint hairpin.
#[allow(clippy::too_many_arguments)]
pub fn try_vertex_close_merge_and_fold(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    face: FaceId,
    loop_id: LoopId,
    eu_a: EdgeuseId,
    eu_b: EdgeuseId,
    refused: &mut RefusedReends,
) -> Result<Option<(f64, bool)>> {
    let (Some(e_a), Some(e_b)) = (eu1::edge(b, eu_a)?, eu1::edge(b, eu_b)?) else {
        return Ok(None);
    };
    if e_a == e_b {
        return Ok(None);
    }
    let (Some(v_shared), Some(v_a)) = (
        eu_vertex(b, eu_a)?,
        edge::other_vertex(b, e_a, eu_vertex(b, eu_a)?)?,
    ) else {
        return Ok(None);
    };
    // eu_a runs from eu_a's start vertex to eu_b's start vertex (`v_shared_mid`).
    let Some(v_mid_shared) = eu_vertex(b, eu_b)? else {
        return Ok(None);
    };
    let Some(eu_next) = eu1::ccw_edgeuse(b, eu_b)? else {
        return Ok(None);
    };
    let Some(v_b) = eu_vertex(b, eu_next)? else {
        return Ok(None);
    };
    let _ = (v_shared, v_a);
    let va = v_shared;
    let vb = v_b;
    if va == vb || va == v_mid_shared || vb == v_mid_shared {
        return Ok(None);
    }
    if has_edge_between(b, va, vb)? {
        return Ok(None);
    }

    let pa = vertex::point(b, va)?;
    let pb = vertex::point(b, vb)?;
    let ta = vertex::tolerance(b, va)?;
    let tb = vertex::tolerance(b, vb)?;
    let dist_ab = bounds::points(pa, pb)?;
    if !within(dist_ab, ta.max(tb)) {
        return Ok(None);
    }

    let (v_keep, v_drop) = if tb > ta { (vb, va) } else { (va, vb) };
    let p_mid = midpoint(pa, pb);
    let p_keep = vertex::point(b, v_keep)?;
    let p_drop = vertex::point(b, v_drop)?;
    let mut watch = affected_faces(b, &[e_a, e_b], &[va, vb])?;
    if !watch.contains(&face) {
        watch.push(face);
    }

    for target_p in [p_mid, p_keep, p_drop] {
        // Certified first, on `b` as it is: a target refused here (most are) costs no rollback
        // snapshot or check of `b` (#32995). An error refuses it, as one inside the guard did.
        // One refused on `b` as it is, from the other face's loop, is refused again unasked.
        let key = RefusedReends::key(v_keep, Some(v_drop), target_p, &[e_a, e_b]);
        if refused.was_refused(b, &key) {
            continue;
        }
        let plan = match plan_reend_vertex_group(k, b, v_keep, Some(v_drop), target_p, &[e_a, e_b])
        {
            Ok(Some(plan)) => plan,
            Err(e) if e.is_cancelled() => return Err(e),
            Ok(None) => {
                refused.note_refused(b, key);
                continue;
            }
            Err(_) => continue,
        };
        let mut bound_out = 0.0_f64;
        let ok = try_with_rollback_env(k, b, env, 0.0, 0.0, &watch, |k, b, env| {
            apply_reend_plan(k, b, env, plan)?;
            let Some(folded_bound) =
                try_fold_equal_pair(k, b, env, face, loop_id, eu_a, eu_b, true)?
            else {
                return Ok(false);
            };
            bound_out = folded_bound;
            Ok(true)
        })?;
        if ok {
            return Ok(Some((bound_out, true)));
        }
    }
    Ok(None)
}

/// Attempts an asymmetric split-hairpin fold on consecutive edges `(eu_a, eu_b)`: one edge
/// (`v_tip -> v_mid`) runs alongside part of the other (`v_tip -> v_far`), with `v_mid` near the
/// other's interior. The split, merge and fold are [`coincident_edges`]'s certified
/// construction ([`coincident_edges::certify_split_hairpin`]), which
/// [`coincident_edges::heal_coincident_hairpins`] has already tried on this face as found. This
/// pass adds what that one does not try, inside its own rollback (pointers, crossings, seams,
/// tolerance growth, held-back notifications):
/// - first moving `v_mid` onto the midpoint of its gap to the long edge (when that is within
///   [`GAP_SHARE`] of `v_mid`'s tolerance), re-ending its edges, so the gap left is half;
/// - a three-edge loop, whose fold leaves a two-edge face, collapsed in the same edit
///   ([`plan_two_edge_face_collapse`]). Returns the fold's bound and the collapse's, if any.
pub fn try_split_hairpin(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    face: FaceId,
    loop_id: LoopId,
    eu_a: EdgeuseId,
    eu_b: EdgeuseId,
) -> Result<Option<(f64, Option<f64>)>> {
    for sides in coincident_edges::split_hairpin_sides(b, face, loop_id, eu_a, eu_b)? {
        let coincident_edges::SplitHairpinSides {
            e_long,
            e_short,
            v_tip,
            v_far,
            v_mid,
            ..
        } = sides;
        let p_mid = vertex::point(b, v_mid)?;
        let ivl_long = edge::interval(b, e_long)?;
        let c_long = curve_of(b, e_long)?.clone();
        let Some(t_split) = coincident_edges::closest_interior_param(k, &c_long, &ivl_long, p_mid)?
        else {
            continue;
        };
        let p_split = c_long.evaluate_point(k, t_split)?;
        let long_tol = edge::tolerance(b, e_long)?;
        let mid_tol = vertex::tolerance(b, v_mid)?;

        let mut watch = vec![face];
        for e_watch in [e_long, e_short] {
            for f in edge::faces(b, e_watch, None)? {
                if !watch.contains(&f) {
                    watch.push(f);
                }
            }
        }
        for f in affected_faces(b, &[], &[v_mid, v_tip, v_far])? {
            if !watch.contains(&f) {
                watch.push(f);
            }
        }
        let (lu0_watch, _) = lu1::loop_loopuses(b, loop_id)?;
        let eus_watch = lu1::edgeuses(b, lu0_watch, None, None)?;
        if eus_watch.len() <= 3 {
            for eu in eus_watch {
                if let Some(ed) = eu1::edge(b, eu)? {
                    for f in edge::faces(b, ed, None)? {
                        if !watch.contains(&f) {
                            watch.push(f);
                        }
                    }
                }
            }
        }
        let max_v_tol = vertex::tolerance(b, v_tip)?
            .max(mid_tol)
            .max(vertex::tolerance(b, v_far)?)
            .max(long_tol);

        // As found first (which the coincident pass tried only on loops of four or more edges),
        // then with `v_mid` moved onto the midpoint of its gap to the long edge.
        let p_snap = midpoint(p_mid, p_split);
        let snap = p_snap != p_mid && within(bounds::points(p_mid, p_snap)?, GAP_SHARE * mid_tol);
        let tried_as_found = loop_has_at_least_four_edges(b, loop_id)?;
        for snap_to in [None, Some(p_snap)] {
            if (snap_to.is_some() && !snap) || (snap_to.is_none() && tried_as_found) {
                continue;
            }
            // Certified first, on `b` as it is, as the pinched-vertex merge does: as found, the
            // split's certification only reads `b`; snapped, the re-end of `v_mid`'s edges does,
            // and the split is certified on the re-ended edges inside the guard. A candidate
            // refused here costs no rollback snapshot (#32995). An error refuses it, as one
            // inside the guard did.
            let (reend, mut split) = match snap_to {
                Some(p) => match plan_reend_vertex_group(k, b, v_mid, None, p, &[]) {
                    Ok(Some(plan)) => (Some(plan), None),
                    Err(e) if e.is_cancelled() => return Err(e),
                    Ok(None) | Err(_) => continue,
                },
                None => match coincident_edges::certify_split_hairpin(k, b, face, &sides) {
                    Ok(Some(plan)) => (None, Some(plan)),
                    Err(e) if e.is_cancelled() => return Err(e),
                    Ok(None) | Err(_) => continue,
                },
            };
            let mut bound_out = 0.0_f64;
            let mut collapsed_bound_out: Option<f64> = None;
            let ok = try_with_rollback_env(k, b, env, long_tol, max_v_tol, &watch, |k, b, env| {
                if let Some(plan) = reend {
                    apply_reend_plan(k, b, env, plan)?;
                }
                // Snapped, the split is certified on the re-ended edges.
                let plan = if let Some(plan) = split.take() {
                    Some(plan)
                } else {
                    coincident_edges::certify_split_hairpin(k, b, face, &sides)?
                };
                let Some(plan) = plan else {
                    return Ok(false);
                };
                let Ok(d) = coincident_edges::apply_split_hairpin(k, b, env, face, loop_id, plan)?
                else {
                    return Ok(false);
                };
                let live: Vec<FaceId> = watch
                    .iter()
                    .copied()
                    .filter(|&f| b.face(f).is_ok())
                    .collect();
                rebind_affected_edges(b, env, &face_incident_edges(b, &live)?)?;
                if let Some(cplan) = plan_two_edge_face_collapse(k, b, face)? {
                    collapsed_bound_out = Some(cplan.bound);
                    delete_face_preserving_edges_in_edit(k, b, env, face)?;
                    apply_three_face_stitch(k, b, env, cplan)?;
                }
                bound_out = d;
                Ok(true)
            })?;
            if ok {
                return Ok(Some((bound_out, collapsed_bound_out)));
            }
        }
    }
    Ok(None)
}

/// Scans all multi-edge faces (`edgeuses.len() >= 4`) once and applies the first certified fold on
/// each touched face per round, returning whether any edit was performed.
fn fold_hairpins_round(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    healed: &mut Healed,
) -> Result<bool> {
    let mut any = false;
    let mut refused = RefusedReends::default();
    let faces = p1::faces(b, None)?;
    for f in faces {
        k.check_cancelled(OP)?;
        if b.face(f).is_err() {
            continue;
        }
        let loops = face2::loops(b, f, false, None)?;
        let mut edited_face = false;
        for loop_id in loops {
            if edited_face {
                break;
            }
            let (lu0, Some(_lu1)) = lu1::loop_loopuses(b, loop_id)? else {
                continue;
            };
            let eus = lu1::edgeuses(b, lu0, None, None)?;
            if eus.len() < 3 {
                continue;
            }
            for i in 0..eus.len() {
                let Some(&eu_a) = eus.get(i) else {
                    continue;
                };
                let next_i = if i + 1 < eus.len() { i + 1 } else { 0 };
                let Some(&eu_b) = eus.get(next_i) else {
                    continue;
                };
                if b.edgeuse(eu_a).is_err() || b.edgeuse(eu_b).is_err() {
                    continue;
                }
                if eus.len() >= 4 {
                    // 1. Equal-endpoint hairpin fold (`oa == ob` mutual slit OR `oa != ob` 3-face fold).
                    if edges_share_both_vertices(b, eu_a, eu_b)? {
                        let mut eq_edges = Vec::new();
                        let mut eq_verts = Vec::new();
                        for eu in [eu_a, eu_b] {
                            if let Some(ed) = eu1::edge(b, eu)? {
                                eq_edges.push(ed);
                                let (sa, ea) = edge::start_end_vertices(b, ed)?;
                                if let Some(v) = sa {
                                    eq_verts.push(v);
                                }
                                if let Some(v) = ea {
                                    eq_verts.push(v);
                                }
                            }
                        }
                        let mut watch = affected_faces(b, &eq_edges, &eq_verts)?;
                        if !watch.contains(&f) {
                            watch.push(f);
                        }
                        let mut bound_out = 0.0_f64;
                        let equal_ok =
                            try_with_rollback_env(k, b, env, 0.0, 0.0, &watch, |k, b, env| {
                                if let Some(d) =
                                    try_fold_equal_pair(k, b, env, f, loop_id, eu_a, eu_b, true)?
                                {
                                    bound_out = d;
                                    Ok(true)
                                } else {
                                    Ok(false)
                                }
                            })?;
                        if equal_ok {
                            healed.partial_folded_hairpins += 1;
                            healed.largest_partial_bound =
                                healed.largest_partial_bound.max(bound_out);
                            any = true;
                            edited_face = true;
                            break;
                        }
                    }

                    // 2. Pinched vertex-close merge + fold.
                    if let Some((d, skipped)) = try_vertex_close_merge_and_fold(
                        k,
                        b,
                        env,
                        f,
                        loop_id,
                        eu_a,
                        eu_b,
                        &mut refused,
                    )? {
                        healed.partial_folded_hairpins += 1;
                        if skipped {
                            healed.collapsed_sliver_vertices += 1;
                        }
                        healed.largest_partial_bound = healed.largest_partial_bound.max(d);
                        any = true;
                        edited_face = true;
                        break;
                    }
                }

                // 3. Asymmetric partial-coincidence split + fold (works on >= 3 edges because splitting increases edge count by 1 before folding 2).
                if let Some((d, collapsed_bound)) =
                    try_split_hairpin(k, b, env, f, loop_id, eu_a, eu_b)?
                {
                    healed.partial_folded_hairpins += 1;
                    healed.collapsed_sliver_vertices += 1;
                    healed.largest_partial_bound = healed.largest_partial_bound.max(d);
                    if let Some(cbound) = collapsed_bound {
                        healed.collapsed.push((f, cbound));
                        healed.largest_partial_bound = healed.largest_partial_bound.max(cbound);
                    }
                    any = true;
                    edited_face = true;
                    break;
                }
            }
        }
    }
    Ok(any)
}

/// Repairs 2D UV trims that fail `SmBSplineCurve::Test #15` (degenerate Bézier pole spans
/// produced by trimming just before/after an internal knot) without growing tolerances.
fn repair_trim_pole_spans_on_valid_edges(
    k: &mut Kernel,
    b: &mut Brep,
    healed: &mut Healed,
) -> Result<bool> {
    use crate::topology::brep::validation::{check_brep_local, CheckLevel, FailureClass};

    let pole_tol = 2.0 * (crate::geom::tol::ZONE_TOL_3D / 10.0);
    let mut repaired_any = false;
    for e in p1::edges(b, None)? {
        k.check_cancelled(OP)?;
        if b.edge(e).is_err() {
            continue;
        }
        let e_tol = edge::tolerance(b, e)?;
        let (vs, ve) = edge::start_end_vertices(b, e)?;
        let mut max_move_cap = GAP_SHARE * e_tol;
        for v in [vs, ve].into_iter().flatten() {
            max_move_cap = max_move_cap.min(vertex::tolerance(b, v)?);
        }
        for eu in edge::edgeuses(b, e, None, None)? {
            if b.edgeuse(eu).is_err() {
                continue;
            }
            let Some(f) = eu1::face(b, eu)? else {
                continue;
            };
            let (Some(trim), _) = eu1::uv_trim_curve(b, eu)? else {
                continue;
            };
            let Some(bs) = b_spline_of(trim) else {
                continue;
            };
            let Some(surf) = b.face(f)?.surface.clone() else {
                continue;
            };
            let Some(edge_curve) = b.edge(e)?.curve.clone() else {
                continue;
            };
            let e_ivl = edge::interval(b, e)?;
            let Some(cur_curve) = plan_trim_pole_cuts(
                k,
                &surf,
                bs,
                &edge_curve,
                [e_ivl.min(), e_ivl.max()],
                PoleCutLimits {
                    pole_tol,
                    max_move: max_move_cap,
                    edge_gap: GAP_SHARE * e_tol,
                },
            )?
            else {
                continue;
            };
            let use_local_check = b.naming() != NamingScheme::Unknown;
            let before_local = if use_local_check {
                let rep = check_brep_local(k, b, CheckLevel::Level2, &[f], &[e])?;
                let before_15 = rep.failures().filter(|r| r.test_index == 15).count();
                if before_15 == 0 {
                    continue;
                }
                Some((rep, before_15))
            } else {
                None
            };
            let mut replaced_trim = Some(cur_curve);
            let done = try_with_rollback(k, b, 0.0, 0.0, &[f], |k, b| {
                let Some(new_trim) = replaced_trim.take() else {
                    return Ok(false);
                };
                eu1::set_uv_trim_curve(
                    b,
                    eu,
                    eu1::UvTrimCurveArg::New(Box::new(new_trim)),
                    0.0,
                    true,
                    None,
                )?;
                if let Some((ref before_rep, before_15)) = before_local {
                    let after_local = check_brep_local(k, b, CheckLevel::Level2, &[f], &[e])?;
                    let after_15 = after_local
                        .failures()
                        .filter(|r| r.test_index == 15)
                        .count();
                    let regressed =
                        after_local
                            .failures_beyond(before_rep)
                            .into_iter()
                            .any(|(cls, _)| {
                                !matches!(cls, FailureClass::Report { test_index: 15, .. })
                            });
                    Ok(after_15 < before_15 && !regressed)
                } else {
                    Ok(true)
                }
            })?;
            if done {
                healed.partial_rebuilt_trims += 1;
                repaired_any = true;
            }
        }
    }
    Ok(repaired_any)
}
