// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::periodic_seams` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::heal::periodic_seams::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};

use crate::curve::curve::{Curve, CurveKind};
use crate::error::EntityRef;
use crate::error::{ignored, Result};
use crate::eval::form;
use crate::eval::geometry::{Frame, Surface as RecordSurface};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::heal::face_props::LoopObject;
use crate::kernel::Kernel;
use crate::math::{det, EFF_ZERO};
use crate::nurbs::b_spline_curve::p3::assert_no_periodic_jump_of;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, NOW};
use crate::query::face::p2::CurveOnClassifyCache;
use crate::surface::cone::Cone;
use crate::surface::face_surface::face_surface;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::procedural_blend::BlendRef;
use crate::surface::procedural_sweep::DefinitionRef;
use crate::surface::sphere::{Sphere, SphereOptions};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::{Torus, TorusOptions};
use crate::topology::brep::p1::HealLoopHandle;
use crate::topology::brep::p2::{self as brep_p2, OldSurface};
use crate::topology::brep::p3::{brep_copy_mapped, edit_brep};
use crate::topology::brep::p4 as brep_p4;
use crate::topology::brep::validation::{check_brep_local, CheckLevel};
use crate::topology::edge::{self, edge_form, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::assert_tests as face_assert;
use crate::topology::face::p1 as fp1;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::face::p4::{
    self as fp4, has_seam_problem_in_brep_cached, has_seam_problem_in_brep_mut,
    HasSeamProblemOptions,
};
use crate::topology::proto_topology::p1::CopyBrepMap;
use crate::topology::{
    vertexuse as tvu, Brep, EdgeId, EdgeuseId, FaceId, NamingScheme, VertexId, VertexuseId,
};

/// Repairs periodic-surface seam defects on `b` (`SmFace::Test #36`, `#29`, `#31`, and
/// `SmVertexuse::Test #5`) without growing any vertex, edge, or face tolerance.
///
/// # Errors
/// Propagates cancellation and hard topology/kernel errors. Soft candidate failures are rolled
/// back and recorded in [`PeriodicSeamHealed::refused_faces`].
pub fn heal_periodic_seams(k: &mut Kernel, b: &mut Brep) -> Result<PeriodicSeamHealed> {
    let faces = b.face_list().to_vec();
    heal_seams_of(k, b, &faces, Plans::All)
}

/// Moves the seam of each of `faces` that fails a seam or vertex-sector check (as
/// [`heal_periodic_seams`] finds them) into the widest gap its boundary leaves round the turn,
/// and nothing else: the face keeps its id, its edges and its vertices, and only its surface's
/// parameterisation and its trims change ([`SeamHealKind::MovedSeam`]). A face with no such gap,
/// or whose moved seam would not pass the checks or would grow a tolerance, is left as it was
/// and listed in [`PeriodicSeamHealed::refused_faces`]. For an operation whose result names its
/// faces and edges (a boolean, #4280): a seam is the surface's parameterisation, not a feature of
/// the body, so moving it changes no point of the body.
///
/// # Errors
/// As [`heal_periodic_seams`].
pub fn move_seams_of(k: &mut Kernel, b: &mut Brep, faces: &[FaceId]) -> Result<PeriodicSeamHealed> {
    heal_seams_of(k, b, faces, Plans::MoveOnly)
}

fn heal_seams_of(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    plans: Plans,
) -> Result<PeriodicSeamHealed> {
    let mut out = PeriodicSeamHealed::default();
    let initial_faces = faces.to_vec();
    let mut classify_cache = CurveOnClassifyCache::default();
    let mut detect_snap: Option<Brep> = None;

    for f in initial_faces {
        k.check_cancelled(OP)?;
        if b.face(f).is_err() || b.face(f)?.surface.is_none() {
            continue;
        }
        let Some(problem_dirs) =
            face_seam_problem_dirs(k, b, f, &mut classify_cache, &mut detect_snap)?
        else {
            continue;
        };
        if !can_edit_surface(b.face(f)?.surface.as_ref()) {
            out.refused_faces.push((f, SeamRefusal::UnsupportedSurface));
            continue;
        }

        detect_snap = None;
        classify_cache = CurveOnClassifyCache::default();
        match heal_face_seams(
            k,
            b,
            f,
            problem_dirs,
            plans,
            &mut classify_cache,
            &mut detect_snap,
        )? {
            Ok((kind, created)) => {
                detect_snap = None;
                classify_cache = CurveOnClassifyCache::default();
                out.healed_faces.push(HealedSeamFace {
                    face: f,
                    direction: problem_dirs,
                    kind,
                });
                for nf in created {
                    out.created_faces.push((nf, f));
                }
            }
            Err(refusal) => {
                out.refused_faces.push((f, refusal));
            }
        }
    }

    Ok(out)
}

/// Returns which periodic direction(s) of `f` have seam or vertex-sector problems, or `None` if clean.
pub fn face_seam_problem_dirs(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    cache: &mut CurveOnClassifyCache,
    detect_snap: &mut Option<Brep>,
) -> Result<Option<SurfParamType>> {
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    if matches!(surface.kind(), SurfaceKind::Plane(_)) {
        return Ok(None);
    }
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    if !surface.is_periodic(k, &domain, SurfParamType::U)?
        && !surface.is_periodic(k, &domain, SurfParamType::V)?
    {
        return Ok(None);
    }

    let Some(check) = ignored(has_seam_problem_in_brep_cached::<HealLoopHandle>(
        k,
        b,
        f,
        HasSeamProblemOptions::default(),
        cache,
    ))?
    else {
        return Ok(None);
    };
    let mut prob_u = has_dir(check.problem.crossed, SurfParamType::U)
        || has_dir(check.problem.missing, SurfParamType::U)
        || has_dir(check.problem.near_miss, SurfParamType::U);
    let mut prob_v = has_dir(check.problem.crossed, SurfParamType::V)
        || has_dir(check.problem.missing, SurfParamType::V)
        || has_dir(check.problem.near_miss, SurfParamType::V);

    if !(prob_u && prob_v) {
        let (vu_u, vu_v) = face_vertexuses_missing_seam(k, b, f, detect_snap)?;
        prob_u |= vu_u;
        prob_v |= vu_v;
    }

    Ok(sp_opt(prob_u, prob_v))
}

fn heal_face_seams(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    problem_dirs: SurfParamType,
    plans: Plans,
    cache: &mut CurveOnClassifyCache,
    detect_snap: &mut Option<Brep>,
) -> Result<std::result::Result<(SeamHealKind, Vec<FaceId>), SeamRefusal>> {
    let res = b.with_rollback(
        |b| heal_face_seams_inner(k, b, f, problem_dirs, plans, cache, detect_snap),
        |res| matches!(res, Ok(Ok(_))),
    );
    if matches!(res, Ok(Err(_))) {
        *detect_snap = None;
        *cache = CurveOnClassifyCache::default();
    }
    res
}

fn heal_face_seams_inner(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    problem_dirs: SurfParamType,
    plans: Plans,
    cache: &mut CurveOnClassifyCache,
    detect_snap: &mut Option<Brep>,
) -> Result<std::result::Result<(SeamHealKind, Vec<FaceId>), SeamRefusal>> {
    let mut dirs = Vec::new();
    if has_dir(problem_dirs, SurfParamType::U) {
        dirs.push(SurfParamType::U);
    }
    if has_dir(problem_dirs, SurfParamType::V) {
        dirs.push(SurfParamType::V);
    }

    let mut last_kind = SeamHealKind::MovedSeam;
    let mut created_faces = Vec::new();
    let mut active_faces = vec![f];

    for dir in dirs {
        let mut next_active = Vec::new();
        for &af in &active_faces {
            k.check_cancelled(OP)?;
            if b.face(af).is_err() {
                continue;
            }
            let Some(still) = face_seam_problem_dirs(k, b, af, cache, detect_snap)? else {
                next_active.push(af);
                continue;
            };
            if !has_dir(still, dir) {
                next_active.push(af);
                continue;
            }
            *detect_snap = None;
            *cache = CurveOnClassifyCache::default();
            match heal_face_direction(k, b, af, dir, plans)? {
                Ok((kind, new_faces)) => {
                    *detect_snap = None;
                    *cache = CurveOnClassifyCache::default();
                    last_kind = kind;
                    next_active.push(af);
                    for nf in new_faces {
                        created_faces.push(nf);
                        next_active.push(nf);
                    }
                }
                Err(refusal) => return Ok(Err(refusal)),
            }
        }
        active_faces = next_active;
    }

    Ok(Ok((last_kind, created_faces)))
}

pub fn heal_face_direction(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    dir: SurfParamType,
    allowed: Plans,
) -> Result<std::result::Result<(SeamHealKind, Vec<FaceId>), SeamRefusal>> {
    let mut plans = build_candidate_plans(k, b, f, dir)?;
    if allowed == Plans::MoveOnly {
        plans.retain(|(kind, step)| {
            *kind == SeamHealKind::MovedSeam && matches!(step, PlanStep::ReplaceSurface(_))
        });
    }
    if plans.is_empty() {
        return Ok(Err(SeamRefusal::NoClearPlacement));
    }

    let tol_snap = ToleranceSnapshot::capture(b)?;
    let orig_local = capture_local_baseline(k, b, f)?;
    let mut last_refusal = SeamRefusal::NoClearPlacement;

    for (kind, step) in plans {
        k.check_cancelled(OP)?;
        let (mut cand, map) = brep_copy_mapped(k, b)?;
        let Some(EntityRef::Face(cf)) = map.get_at(Some(EntityRef::Face(f)))? else {
            continue;
        };
        let Some(mapped_step) = map_plan_step(&step, &map)? else {
            continue;
        };
        let deleted_edge = match &mapped_step {
            PlanStep::DeleteSeamReplaceAndSplit(ce, _) => Some(*ce),
            _ => None,
        };

        let apply_res = edit_brep(k, &mut cand, |k, cand, scope| {
            apply_plan_step(k, cand, scope.env, cf, mapped_step)
        });

        let created_cand = match apply_res {
            Ok(created) => created,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(e) => {
                last_refusal = SeamRefusal::ValidationFailed(e.to_string());
                continue;
            }
        };

        if !tol_snap.verify_mapped(&cand, &map, deleted_edge) {
            last_refusal = SeamRefusal::ValidationFailed("tolerance would grow".into());
            continue;
        }

        let mut check_faces = vec![cf];
        check_faces.extend(created_cand);
        match verify_healed_faces(k, &mut cand, &check_faces, dir, &orig_local) {
            Ok(Ok(())) => {
                // Candidate passed all checks: apply the exact winning step to `b` atomically.
                let created = b.with_rollback(
                    |b| {
                        edit_brep(k, b, |k, b, scope| {
                            apply_plan_step(k, b, scope.env, f, step)
                        })
                    },
                    Result::is_ok,
                )?;
                b.refresh_cached_topology();
                return Ok(Ok((kind, created)));
            }
            Ok(Err(why)) => {
                last_refusal = SeamRefusal::ValidationFailed(why);
            }
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(e) => {
                last_refusal = SeamRefusal::ValidationFailed(e.to_string());
            }
        }
    }

    Ok(Err(last_refusal))
}

fn apply_plan_step(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    f: FaceId,
    step: PlanStep,
) -> Result<Vec<FaceId>> {
    match step {
        PlanStep::ReplaceSurface(new_surface) => {
            replace_surface_and_trims(k, b, env, f, new_surface)?;
            Ok(Vec::new())
        }
        PlanStep::SplitAtSeam => split_face_cleanly(k, b, env, f),
        PlanStep::ReplaceAndSplit(new_surface) => {
            replace_surface_and_trims(k, b, env, f, new_surface)?;
            split_face_cleanly(k, b, env, f)
        }
        PlanStep::DeleteSeamReplaceAndSplit(seam_edge, new_surface) => {
            let mut del_env = brep_p4::DeleteEnv::from_notify(env);
            brep_p4::delete_edge(k, b, &mut del_env, seam_edge, Some(f))?;
            replace_surface_and_trims(k, b, env, f, new_surface)?;
            split_face_cleanly(k, b, env, f)
        }
    }
}

fn split_face_cleanly(
    k: &mut Kernel,
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    f: FaceId,
) -> Result<Vec<FaceId>> {
    k.with_held_trim_raise(|k| {
        let prev_refit = k.caches.refit_raising_trims.replace(true);
        let res = (|| -> Result<Vec<FaceId>> {
            let check = has_seam_problem_in_brep_mut::<HealLoopHandle>(
                k,
                b,
                f,
                HasSeamProblemOptions::default(),
            )?;
            let problem = check.problem;
            if problem.crossed == SurfParamType::Neither
                && problem.missing == SurfParamType::Neither
            {
                return Ok(Vec::new());
            }
            let (mut class_u, mut class_v) = (check.class_u, check.class_v);
            let split = fp1::split_at_seam_notified(
                k,
                b,
                Some(env),
                f,
                &mut class_u,
                &mut class_v,
                problem,
                None,
                &|o: HealLoopHandle| o.as_topology(),
            )?;
            for &e in &split.edges {
                fp1::store_imported_seam_curve(k, b, e, &mut *env)?;
            }
            if face_missing_any_trim(b, f)? {
                fp3::create_uv_trim_curves_notified(k, b, f, false, None, Some(&mut *env))?;
            }
            for &nf in &split.faces {
                if b.face(nf).is_ok() && face_missing_any_trim(b, nf)? {
                    fp3::create_uv_trim_curves_notified(k, b, nf, false, None, Some(&mut *env))?;
                }
            }
            Ok(split.faces)
        })();
        k.caches.refit_raising_trims.set(prev_refit);
        res
    })
}

fn local_failure_counts(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    edges: &[EdgeId],
) -> Result<BTreeMap<FailureKey, usize>> {
    if b.naming() == NamingScheme::Unknown {
        return Ok(BTreeMap::new());
    }
    let check = check_brep_local(k, b, CheckLevel::Level2, faces, edges)?;
    let mut counts = BTreeMap::new();
    for r in check.failures() {
        *counts
            .entry((r.reporting_type, r.list_index, r.test_index))
            .or_insert(0) += 1;
    }
    Ok(counts)
}

fn capture_local_baseline(
    k: &mut Kernel,
    b: &Brep,
    f: FaceId,
) -> Result<BTreeMap<FailureKey, usize>> {
    let (mut snap, map) = brep_copy_mapped(k, b)?;
    let Some(EntityRef::Face(sf)) = map.get_at(Some(EntityRef::Face(f)))? else {
        return Ok(BTreeMap::new());
    };
    let edges = fp4::edges(&snap, sf, None, false, None)?;
    local_failure_counts(k, &mut snap, &[sf], &edges)
}

fn verify_healed_faces(
    k: &mut Kernel,
    b: &mut Brep,
    faces: &[FaceId],
    repaired_dir: SurfParamType,
    orig_local: &BTreeMap<FailureKey, usize>,
) -> Result<std::result::Result<(), String>> {
    let mut checked_edges = BTreeSet::new();
    let mut local_edges = Vec::new();
    for &f in faces {
        if b.face(f).is_err() {
            return Ok(Err("healed face disappeared".into()));
        }
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            return Ok(Err("healed face has no surface".into()));
        };
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let closed_u = surface
            .is_closed(k, &domain, SurfParamType::U, None, false)?
            .0;
        let closed_v = surface
            .is_closed(k, &domain, SurfParamType::V, None, false)?
            .0;

        let check = has_seam_problem_in_brep_mut::<HealLoopHandle>(
            k,
            b,
            f,
            HasSeamProblemOptions::default(),
        )?;
        if has_dir(check.problem.crossed, repaired_dir)
            || has_dir(check.problem.missing, repaired_dir)
            || has_dir(check.problem.near_miss, repaired_dir)
        {
            return Ok(Err(format!(
                "seam problem remains in {repaired_dir:?}: {:?}",
                check.problem
            )));
        }

        let mut points = tvu::UvPoints::default();
        for vu in face_vertexuses(b, f)? {
            let m = tvu::is_sector_missing_seam_with(k, b, vu, true, &mut points)?;
            if (repaired_dir == SurfParamType::U && m.u)
                || (repaired_dir == SurfParamType::V && m.v)
            {
                return Ok(Err("vertexuse sector still missing seam".into()));
            }
        }

        if let Some(fu) = fp2::upward_faceuse(b, f)? {
            for lu in b.faceuse(fu)?.loopuses.clone() {
                if matches!(
                    b.loopuse(lu)?.start,
                    crate::topology::LoopuseStart::Vertexuse(_)
                ) {
                    continue;
                }
                for eu in eu1::loopuse_edgeuses(b, lu)? {
                    let Some(trim) = eu1::uv_trim_curve(b, eu)?.0 else {
                        return Ok(Err("edgeuse missing UV trim curve".into()));
                    };
                    if !assert_no_periodic_jump_of(trim, closed_u, closed_v, &domain)? {
                        return Ok(Err("UV trim curve jumps across periodic boundary".into()));
                    }
                    if !trim_hull_within_domain(trim, &domain, closed_u, closed_v)? {
                        return Ok(Err("UV trim curve leaves surface domain".into()));
                    }
                    if let Some(e) = eu1::edge(b, eu)? {
                        if checked_edges.insert(e) {
                            local_edges.push(e);
                            let (ok, gap) = edge_form::assert_test_edge13(k, b, e)?;
                            if !ok {
                                return Ok(Err(format!("edge {e:?} off surface by {gap:e} mm")));
                            }
                        }
                    }
                }
            }
        }

        if !fp4::assert_test_face37(k, b, f)? {
            return Ok(Err("face inner loops fail nesting check".into()));
        }
        if !face_assert::assert_test_face38(k, b, f)? {
            return Ok(Err("face loops intersect in UV".into()));
        }
        if !face_assert::assert_test_face32(b, f)? {
            return Ok(Err("face has coincident vertices".into()));
        }
        if !face_assert::assert_test_face33(k, b, f)? {
            return Ok(Err("face has coincident edges".into()));
        }
    }

    let after_local = local_failure_counts(k, b, faces, &local_edges)?;
    for (key, after_n) in after_local {
        let before_n = orig_local.get(&key).copied().unwrap_or(0);
        // Never allow any new failure class or loop UV-gap regression (`reporting_type == 12225`).
        if after_n > before_n || (key.0 == 12225 && after_n > 0) {
            return Ok(Err(format!(
                "local check regression on {key:?}: before={before_n}, after={after_n}"
            )));
        }
    }

    Ok(Ok(()))
}
