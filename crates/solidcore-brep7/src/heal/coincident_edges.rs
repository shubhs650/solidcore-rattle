// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::coincident_edges` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep5::heal::coincident_edges::*;

use std::collections::BTreeSet;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::ZONE_TOL_3D;
use crate::heal::stitch::bounds;
use crate::heal::tolerance_defects::{
    affected_faces, b_spline_of, curve_of, end_on_vertex, face_gaps_on_edge,
    grow_plane_domain_for_trim, invalid, local_check, positive, re_end_curve, try_certified_edit,
    try_remake_trims, within, EditCheckScope, Healed, Refusal, GAP_SHARE, MAX_EDGES,
};
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::NOW;
use crate::topology::brep::p1;
use crate::topology::brep::p3::{fold_two_edge_hairpin, merge_vertex_into};
use crate::topology::brep::p9::{self, make_vertex_split_edge_with_curve_identity, CurveIdentity};
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::{vertex, Brep, EdgeId, EdgeuseId, FaceId, LoopId, ObjectHandle, VertexId};

/// Rebuilds degenerate (zero-length) UV trim curves on valid-length edges whose 3D curves are
/// certified within half their edge tolerance of every adjacent face, keeping tolerances fixed
/// and expanding planar domains when needed.
pub(crate) fn rebuild_degenerate_trims_on_valid_edges(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    healed: &mut Healed,
) -> Result<bool> {
    let edges = p1::edges(b, None)?;
    if edges.len() > MAX_EDGES {
        return Err(invalid("more edges than a heal pass takes"));
    }
    let mut any = false;
    for e in edges {
        k.check_cancelled(OP)?;
        if !edge_is_non_short(b, e)? {
            continue;
        }
        let mut needs_rebuild = false;
        for eu in edge::edgeuses(b, e, None, None)? {
            if eu1::face(b, eu)?.is_none() {
                continue;
            }
            if let Some(trim) = eu1::uv_trim_curve(b, eu)?.0 {
                if trim_is_zero_length(trim)? {
                    needs_rebuild = true;
                    break;
                }
            }
        }
        if !needs_rebuild {
            continue;
        }
        let Ok(gaps) = face_gaps_on_edge(k, b, e)? else {
            continue;
        };
        let check_faces = affected_faces(b, &[e], &[])?;
        let rebuilt = b.with_rollback(
            |b| {
                let before_local = local_check(k, b, &check_faces, &[e])?;
                let tol_before = edge::tolerance(b, e)?;
                let (sv, ev) = edge::start_end_vertices(b, e)?;
                let sv_tol_before = sv.map(|v| vertex::tolerance(b, v)).transpose()?;
                let ev_tol_before = ev.map(|v| vertex::tolerance(b, v)).transpose()?;
                let eus = edge::edgeuses(b, e, None, None)?;
                let mut rebuilt_for_domains: Vec<(FaceId, Curve)> = Vec::new();
                for &eu in &eus {
                    eu1::delete_uv_trim_curve(b, eu)?;
                }
                for &eu in &eus {
                    if eu1::uv_trim_curve(b, eu)?.0.is_some() {
                        continue;
                    }
                    let Some(f) = eu1::face(b, eu)? else {
                        continue;
                    };
                    match eu3::get_or_create_uv_trim_curve(k, b, eu, false, false, true) {
                        Ok(res) if res.status.is_ok() => {}
                        Err(err) if err.is_unported_or_cancelled() => return Err(err),
                        Ok(_) | Err(_) => return Ok(false),
                    }
                    let Some(trim) = eu1::uv_trim_curve(b, eu)?.0.cloned() else {
                        return Ok(false);
                    };
                    if trim_is_zero_length(&trim)? {
                        return Ok(false);
                    }
                    rebuilt_for_domains.push((f, trim));
                }
                let edge_tol_now = edge::tolerance(b, e)?;
                if edge_tol_now > tol_before || edge_tol_now.is_nan() {
                    return Ok(false);
                }
                for (v_opt, old_opt) in [(sv, sv_tol_before), (ev, ev_tol_before)] {
                    if let (Some(v), Some(old)) = (v_opt, old_opt) {
                        let now_v = vertex::tolerance(b, v)?;
                        if now_v > old || now_v.is_nan() {
                            return Ok(false);
                        }
                    }
                }
                for (f, trim) in rebuilt_for_domains {
                    grow_plane_domain_for_trim(b, f, &trim)?;
                }
                let after_local = match local_check(k, b, &check_faces, &[e]) {
                    Ok(c) => c,
                    Err(err) if err.is_unported_or_cancelled() => return Err(err),
                    Err(_) => return Ok(false),
                };
                let regressed = match (before_local.as_ref(), after_local.as_ref()) {
                    (Some(before), Some(after)) => after.regressed_from(before),
                    _ => false,
                };
                Ok(!regressed)
            },
            |r| matches!(r, Ok(true)),
        )?;
        let _ = env;
        if rebuilt {
            let _ = gaps;
            healed.rebuilt_trims.push(e);
            any = true;
        }
    }
    Ok(any)
}

/// Tries to fold one consecutive coincident or partially coincident hairpin on `face`.
fn fold_face_hairpin_once(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    face: FaceId,
) -> Result<Option<f64>> {
    for loop_id in face2::loops(b, face, false, None)? {
        let lu0 = lu1::loop_loopuses(b, loop_id)?.0;
        let eus = lu1::edgeuses(b, lu0, None, None)?;
        if eus.len() < 4 {
            continue;
        }
        for i in 0..eus.len() {
            let Some(&eu_a) = eus.get(i) else {
                continue;
            };
            let next_i = match i.checked_add(1) {
                Some(n) if n < eus.len() => n,
                _ => 0,
            };
            let Some(&eu_b) = eus.get(next_i) else {
                continue;
            };
            let (Some(e_a), Some(e_b)) = (eu1::edge(b, eu_a)?, eu1::edge(b, eu_b)?) else {
                continue;
            };
            let (Some((v_a, v_tip_a)), Some((v_tip_b, v_b))) =
                (edgeuse_endpoints(b, eu_a)?, edgeuse_endpoints(b, eu_b)?)
            else {
                continue;
            };
            if v_tip_a != v_tip_b || v_a == v_tip_a || v_b == v_tip_a {
                continue;
            }
            let Some((other_a, other_b)) =
                verify_hairpin_manifold(b, face, loop_id, eu_a, eu_b, e_a, e_b)?
            else {
                continue;
            };
            let v_tip = v_tip_a;

            // Equal-endpoint hairpin (`v_a == v_b`, loop must retain at least 3 edges).
            if v_a == v_b && eus.len() >= 5 {
                let tol_a = edge::tolerance(b, e_a)?;
                let tol_b = edge::tolerance(b, e_b)?;
                let (keep, gone, other_keep, other_gone) = if within(tol_b, tol_a) {
                    (e_a, e_b, other_a, other_b)
                } else {
                    (e_b, e_a, other_b, other_a)
                };
                let tol_keep = edge::tolerance(b, keep)?;
                let Some([tk0, tk1]) = params_for_vertices(b, keep, v_tip, v_a)? else {
                    continue;
                };
                let Some([tg0, tg1]) = params_for_vertices(b, gone, v_tip, v_a)? else {
                    continue;
                };
                let Ok(d) = bounds::curves(
                    curve_of(b, keep)?,
                    [tk0, tk1],
                    curve_of(b, gone)?,
                    [tg0, tg1],
                ) else {
                    continue;
                };
                if !within(d, tol_keep) {
                    continue;
                }
                let ivl_keep = edge::interval(b, keep)?;
                let Ok(gaps) = face_gaps_against_interval(
                    k,
                    b,
                    curve_of(b, keep)?,
                    [ivl_keep.min(), ivl_keep.max()],
                    tol_keep,
                    &[other_keep, other_gone],
                )?
                else {
                    continue;
                };
                let check_faces = affected_faces(b, &[keep, gone], &[v_tip, v_a])?;
                let scope = EditCheckScope {
                    watched_edges: &[keep, gone],
                    extra_vertices: &[v_tip, v_a],
                    check_faces: &check_faces,
                    check_edges: &[keep, gone],
                    cut: false,
                };
                let folded = try_certified_edit(k, b, env, scope, |k, b, env| {
                    if edge::start_end_vertices(b, keep)? != edge::start_end_vertices(b, gone)? {
                        edge::reverse_orientation(k, b, gone)?;
                    }
                    let Some(unlink) = hairpin_edgeuses_on_face(b, face, loop_id, keep, gone)?
                    else {
                        return Ok(Err(Refusal::CheckRegressed { cut: false }));
                    };
                    if fold_two_edge_hairpin(k, b, env, face, loop_id, unlink, keep, gone)? {
                        try_remake_trims(k, b, keep, &gaps, false)
                    } else {
                        Ok(Err(Refusal::CheckRegressed { cut: false }))
                    }
                })?;
                if folded.is_ok() {
                    return Ok(Some(d));
                }
                continue;
            }

            // Asymmetric partially coincident hairpin: split `e_a` at `v_b`, or `e_b` at `v_a`.
            for sides in split_hairpin_sides(b, face, loop_id, eu_a, eu_b)? {
                let SplitHairpinSides {
                    e_long,
                    e_short,
                    v_far,
                    v_mid,
                    ..
                } = sides;
                if let Some(plan) = certify_split_hairpin(k, b, face, &sides)? {
                    let check_faces =
                        affected_faces(b, &[e_long, e_short], &[v_tip, v_far, v_mid])?;
                    let scope = EditCheckScope {
                        watched_edges: &[e_long, e_short],
                        extra_vertices: &[v_tip, v_far, v_mid],
                        check_faces: &check_faces,
                        check_edges: &[e_long, e_short],
                        cut: false,
                    };
                    let folded = try_certified_edit(k, b, env, scope, |k, b, env| {
                        apply_split_hairpin(k, b, env, face, loop_id, plan)
                    })?;
                    if let Ok(bound) = folded {
                        return Ok(Some(bound));
                    }
                }
            }
        }
    }
    Ok(None)
}

/// Folds consecutive coincident / partially coincident face edge hairpins across `b` until none
/// remain. Returns `true` if any hairpin was folded.
pub(crate) fn heal_coincident_hairpins(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    healed: &mut Healed,
) -> Result<bool> {
    let mut any = false;
    let mut seen_done: BTreeSet<FaceId> = BTreeSet::new();
    let max_rounds = p1::edges(b, None)?.len().min(MAX_EDGES).saturating_add(1);
    for _ in 0..max_rounds {
        k.check_cancelled(OP)?;
        let mut progress = false;
        for f in p1::faces(b, None)? {
            k.check_cancelled(OP)?;
            if seen_done.contains(&f) {
                continue;
            }
            if let Some(bound) = fold_face_hairpin_once(k, b, env, f)? {
                healed.folded_hairpins.push((f, bound));
                any = true;
                progress = true;
                // Adjacent faces may now expose a new fold, so clear the skip set.
                seen_done.clear();
                break;
            }
            seen_done.insert(f);
        }
        if !progress {
            break;
        }
    }
    Ok(any)
}
