// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::topology::face::p1::*;
pub(crate) use ::solidcore_brep1::topology::face::p1::*;
pub(crate) use ::solidcore_brep2::topology::face::p1::*;
pub(crate) use ::solidcore_brep3::topology::face::p1::*;
use crate::methods::*;

use core::cmp::Ordering;

use crate::curve::curve::p2::evaluate_geometric;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::topology::TopologyFailure;
use crate::error::{
    ignore_status, ignored, EntityRef, Failure, Result, SolidError, SM_ERR_ASSERT_FAILURE,
    SM_ERR_NULL_POINTER,
};
use crate::geom::attribute::ObjectKey;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::IdentitySlot;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::periodic_extent1d::PeriodicExtent1d;
use crate::geom::tol::are_same_to_tol;
use crate::geom::vector2d::Point2;
use crate::heal::face_props::{FaceProps, LoopObject, Tri};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{OrientType, TrimOptions};
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p2::{self as brep_p2, OldSurface};
use crate::topology::brep::p3 as brep_p3;
use crate::topology::brep::p4 as brep_p4;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::face::p4::BrepSeamObjects;
use crate::topology::loopuse as lu1;
use crate::topology::loopuse::QueryTopology;
use crate::topology::trimming_tools as tt;
use crate::topology::vertex as vx;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, VertexId, VertexuseId,
};

/// `SmFace::HasSeamProblem(rCrvClassU, rCrvClassV, eCrossed, eMissing, eNearMiss,
/// bTgtLoopsOnly)`: rebuilds the classifications and the problem.
///
/// The classifications name the face's own B-rep objects
/// ([`crate::topology::face::p4::has_seam_problem_in_brep_mut`]); the other optional
/// arguments keep their defaults (periodicity tested, local face properties).
fn has_seam_problem<O: LoopObject + 'static>(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    crv_class_u: &mut CurveClassification<O>,
    crv_class_v: &mut CurveClassification<O>,
    problem: &mut SeamProblem,
    tgt_loops_only: bool,
) -> Result<bool> {
    let check = crate::topology::face::p4::has_seam_problem_in_brep_mut(
        k,
        b,
        f,
        crate::topology::face::p4::HasSeamProblemOptions {
            outer_loop_only: tgt_loops_only,
            ..Default::default()
        },
    )?;
    *crv_class_u = check.class_u;
    *crv_class_v = check.class_v;
    *problem = check.problem;
    Ok(check.has_problem)
}

/// `pCrvClass->MergeIntervals(&faces, &edges, &vertices, this)` (unit
/// `intersect.curve_class_p5`; the original face is a debug-only argument there) on
/// face `f`'s own B-rep for its `dir` seam
/// ([`crate::topology::face::p4::merge_seam_intervals`]): the faces, edges and
/// vertices the merge made, resolved to ids by the face's objects, else by `resolve`.
fn merge_intervals<O: LoopObject + 'static>(
    k: &mut Kernel,
    c: &mut CurveClassification<O>,
    dir: SurfParamType,
    b: &mut Brep,
    env: Option<&mut crate::topology::edge::NotifyEnv<'_>>,
    f: FaceId,
    resolve: &dyn Fn(O) -> Option<EntityRef>,
) -> Result<SeamSplit> {
    // (SER: a failing merge returns its status; v1.0.1 checks `SplitAtSeam`'s MergeIntervals)
    let merged = crate::topology::face::p4::merge_seam_intervals(k, b, env, f, dir, c, false)?
        .map_err(|e| e.error)?;
    let objects = BrepSeamObjects::new(k, &*b, f)?;
    let resolve = |o: O| objects.entity(o).or_else(|| resolve(o));
    let mut out = SeamSplit::default();
    for o in merged.faces {
        match resolve(o) {
            Some(EntityRef::Face(f)) => out.faces.push(f),
            _ => return Err(null("MergeIntervals made a face the caller cannot resolve")),
        }
    }
    for o in merged.edges {
        match resolve(o) {
            Some(EntityRef::Edge(e)) => out.edges.push(e),
            _ => {
                return Err(null(
                    "MergeIntervals made an edge the caller cannot resolve",
                ));
            }
        }
    }
    for o in merged.vertices {
        match resolve(o) {
            Some(EntityRef::Vertex(v)) => out.vertices.push(v),
            _ => {
                return Err(null(
                    "MergeIntervals made a vertex the caller cannot resolve",
                ));
            }
        }
    }
    Ok(out)
}

/// `MoveSeam`: on a periodic B-spline surface whose seam the face's edges cross (or
/// nearly touch), moves the seam (rebuilding the surface split at a new parameter and
/// joined the other way round) out of the face, or into it when the face spans the
/// whole period (with `ok_to_move_to_center` or `ok_to_split`); with `ok_to_split` a
/// face that still has seam problems is then split at the seam ([`split_at_seam`]).
/// `crv_class_u` / `crv_class_v` and `problem` come from `HasSeamProblem` (and may be
/// rebuilt); `props` replaces the classifications' verdicts when given. `this` is the
/// face's identity (the owner of a new surface), `resolve` maps a classification
/// object to a vertex (for the split).
///
/// # Errors
///
/// `SM_ERR_INVALID_INPUT` for a surface that is not a B-spline kind; `SM_ERR` when the
/// surface cannot be split; [`SolidError::InvalidInput`] as in the module docs; those
/// of the surface join, the knot query, the closure test
/// ([`crate::nurbs::b_spline_surface::BSplineSurface::closes_within`]: a boundary
/// control point not finite) and the classification state;
/// [`SolidError::Unported`] (`GetUpwardLoopuses`, `IsCrossedByEdge`, `HasNearMisses`,
/// `GetUpwardVertexuses`, `GetBrep`, `SmFace::Notify` (also through `ReplaceSurface`),
/// `HasSeamProblem`, the split).
#[allow(clippy::too_many_arguments)] // one upstream routine
pub fn move_seam<O: LoopObject + 'static>(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    this: ObjectRef,
    crv_class_u: &mut CurveClassification<O>,
    crv_class_v: &mut CurveClassification<O>,
    problem: SeamProblem,
    opts: MoveSeamOptions,
    props: Option<&FaceProps<O>>,
    resolve: &dyn Fn(O) -> Option<EntityRef>,
) -> Result<MoveSeamResult> {
    move_seam_notified(
        k,
        b,
        None,
        f,
        this,
        crv_class_u,
        crv_class_v,
        problem,
        opts,
        props,
        resolve,
    )
}

/// [`move_seam`] with an optional notification environment `env` for its surface
/// replacement (`ReplaceSurface` / `SetSurface`), so callers such as
/// `SmHealData::Fix_MoveSeam` receive the face's `SM_NO_POST_EDIT` in their topology
/// change tracker while `this` stays the surface's owner identity.
///
/// # Errors
///
/// As [`move_seam`].
#[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one upstream routine
pub fn move_seam_notified<O: LoopObject + 'static>(
    k: &mut Kernel,
    b: &mut Brep,
    mut env: Option<&mut crate::topology::edge::NotifyEnv<'_>>,
    f: FaceId,
    this: ObjectRef,
    crv_class_u: &mut CurveClassification<O>,
    crv_class_v: &mut CurveClassification<O>,
    problem: SeamProblem,
    opts: MoveSeamOptions,
    props: Option<&FaceProps<O>>,
    resolve: &dyn Fn(O) -> Option<EntityRef>,
) -> Result<MoveSeamResult> {
    use SurfParamType as Sp;
    // (the seam problem is passed by value; HasSeamProblem updates this copy)
    let mut problem = problem;
    let mut out = MoveSeamResult {
        u: FixSeamPlanType::NoChanges,
        v: FixSeamPlanType::NoChanges,
        split: SeamSplit::default(),
    };

    // no work - no seam problems
    let quiet = match props {
        Some(p) => {
            matches!(p.bad_crossed_seam_dir, Sp::Neither | Sp::Unknown)
                && matches!(p.bad_missing_seam_dir, Sp::Neither | Sp::Unknown)
        }
        None => class_is_quiet(crv_class_u) && class_is_quiet(crv_class_v),
    };
    if quiet {
        return Ok(out);
    }

    // locals
    let lsmp_cnt: usize = 6;
    // (upstream reads the surface's domain before its null check)
    let surface0 = surface_deref(b, f)?;
    let uv_domain = surface0.natural_uv_domain_with_nurb(k)?;
    let ivl_u = uv_domain.u_interval();
    let ivl_v = uv_domain.v_interval();
    let mut periodic_u = PeriodicExtent1d::full(ivl_u.length());
    periodic_u.set_min_max(0.0, 0.0, None, true)?;
    let mut periodic_v = PeriodicExtent1d::full(ivl_v.length());
    periodic_v.set_min_max(0.0, 0.0, None, true)?;

    // check State - SmBSplineSurfaces only
    if !surface0.is_kind_of(B_SPLINE_SURFACE_TYPE)? {
        return Err(SolidError::invalid_input(
            OP,
            "MoveSeam: only B-spline surfaces are supported",
        ));
    }

    let loopuses = upward_loopuses(b, f)?;
    if loopuses.is_empty() {
        return Ok(out);
    }

    let surface_is_analytic = surface0.is_analytic()?;
    let zone_tol = crate::surface::surface::p1::zone_tol_3d(k, surface0)?;
    let mut surface = surface0.clone();
    *surface.owner_mut() = surface0.owner();
    // the copy reaches the same face, so it carries the face tolerance cached on the
    // original (a B-spline kind: no owned bases)
    surface.set_owner_zone_tol_3d(surface0.owner_zone_tol_3d());

    // (the classifications name the face's own B-rep objects)
    let (crosses_u, crosses_v, near_miss_u, near_miss_v) = if let Some(p) = props {
        (
            names(p.bad_crossed_seam_dir, Sp::U),
            names(p.bad_crossed_seam_dir, Sp::V),
            names(p.bad_near_miss_seam_dir, Sp::U),
            names(p.bad_near_miss_seam_dir, Sp::V),
        )
    } else {
        let objects = BrepSeamObjects::new(k, &*b, f)?;
        (
            is_crossed_by_edge(&objects, crv_class_u)?,
            is_crossed_by_edge(&objects, crv_class_v)?,
            has_near_misses(k, crv_class_u, &objects)?,
            has_near_misses(k, crv_class_v, &objects)?,
        )
    };
    // not upstream: a seam exists only where the surface closes on itself, so a seam
    // problem reported in a direction the surface does not close in is no seam problem
    // (upstream splits and rejoins the open ends there, gluing edges the surface no longer
    // passes through; UB-138's trigger). A direction is closed when its net certifies
    // that the two boundary curves lie within the face's tolerance of each other
    // everywhere, with equal weights on the two boundary lines
    // (`BSplineSurface::closes_within`, #21491): the join below then averages each pair of
    // boundary points at their common weight, so it moves the surface by at most half the
    // gap (the joint knot's removal after it is upstream's own `zone_tol` heuristic). The
    // final split below merges only across a direction this same check on the surface
    // as it came in closes. A creased (C0)
    // closure is closed: the surface still passes through its edges. No sample decides it
    // (§7.6): `IsPeriodic`'s six samples and the healer's sampled closure grade prove
    // nothing between their points.
    let closes = (
        net_closes(k, surface0, Sp::U, zone_tol)?,
        net_closes(k, surface0, Sp::V, zone_tol)?,
    );
    let closed_u = !(crosses_u || near_miss_u) || closes.0;
    let closed_v = !(crosses_v || near_miss_v) || closes.1;
    let (crosses_u, near_miss_u) = (crosses_u && closed_u, near_miss_u && closed_u);
    let (crosses_v, near_miss_v) = (crosses_v && closed_v, near_miss_v && closed_v);
    let fix_seam_both = (crosses_u || near_miss_u) && (crosses_v || near_miss_v);

    for ii in 0..2usize {
        let (ivl, surf_param, crosses_seam, near_miss_seam) = if ii == 0 {
            (ivl_u, Sp::U, crosses_u, near_miss_u)
        } else {
            (ivl_v, Sp::V, crosses_v, near_miss_v)
        };
        let ivl_length = ivl.length();
        let mut ok_to_snap = true;

        if !(crosses_seam || near_miss_seam) {
            continue;
        }

        // skip the walk for V when both are fixed (the U walk fills both)
        if !fix_seam_both || ii == 0 {
            // sPV[0] (first sample) and sPV[1] (the walk)
            let mut pv0 = [Vec3::UNDEF; 2];
            let mut pv1 = [Vec3::UNDEF; 2];
            let first_lu = *loopuses.first().ok_or_else(|| null("no loop uses"))?;
            let first_eus = eu1::loopuse_edgeuses(b, first_lu)?;
            let eu0 = *first_eus
                .first()
                .ok_or_else(|| null("loop use without edge uses"))?;
            let e0 = edge_deref(b, eu0)?;
            let norm0 = if eu1::orientation(b, eu0)? == OrientType::Same {
                0.0
            } else {
                1.0
            };
            let mut uv_prev = {
                let edge = b.edge(e0)?;
                let curve = edge
                    .curve
                    .as_ref()
                    .ok_or_else(|| null("edge without curve"))?;
                let param = edge.interval.evaluate(norm0);
                sample_uv(k, curve, &surface, &uv_domain, param, &mut pv0)?
            };

            // init the periodic interval at the first sample
            {
                let periodic = if ii == 0 {
                    &mut periodic_u
                } else {
                    &mut periodic_v
                };
                let s = comp(uv_prev, ii) - ivl.min();
                periodic.set_min_max(s, s, None, true)?;
            }
            // not upstream: the combined walk starts the V extent at the first sample too
            // (upstream leaves it the point at the V seam, so every span that does not
            // touch it is disjoint and dropped)
            if fix_seam_both && ii == 0 {
                let s = uv_prev.y - ivl_v.min();
                periodic_v.set_min_max(s, s, None, true)?;
            }

            'loops: for (j0, &lu) in loopuses.iter().enumerate() {
                if periodic_full(&periodic_u, &periodic_v, ii) {
                    break;
                }
                let eus = eu1::loopuse_edgeuses(b, lu)?;
                for (j1, &eu) in eus.iter().enumerate() {
                    if periodic_full(&periodic_u, &periodic_v, ii) {
                        break 'loops;
                    }
                    let orient = eu1::orientation(b, eu)?;
                    let e = edge_deref(b, eu)?;
                    let start = usize::from(j0 + j1 == 0);
                    for kk in start..=lsmp_cnt {
                        let norm = if orient == OrientType::Same {
                            if kk == lsmp_cnt {
                                1.0
                            } else {
                                kk as f64 / lsmp_cnt as f64
                            }
                        } else if kk == 0 {
                            1.0
                        } else {
                            (lsmp_cnt - kk) as f64 / lsmp_cnt as f64
                        };
                        let uv1 = {
                            let edge = b.edge(e)?;
                            let curve = edge
                                .curve
                                .as_ref()
                                .ok_or_else(|| null("edge without curve"))?;
                            let param = edge.interval.evaluate(norm);
                            sample_uv(k, curve, &surface, &uv_domain, param, &mut pv1)?
                        };

                        // add the sampled span the short way round
                        let (lo, hi) = order(comp(uv_prev, ii), comp(uv1, ii));
                        let periodic = if ii == 0 {
                            &mut periodic_u
                        } else {
                            &mut periodic_v
                        };
                        let no_seam = hi - lo;
                        let with_seam = periodic.period() - no_seam;
                        let forward = no_seam < with_seam;
                        let _ = periodic.add_interval(lo - ivl.min(), hi - ivl.min(), forward);

                        if fix_seam_both && ii == 0 {
                            let (lo, hi) = order(uv_prev.y, uv1.y);
                            let no_seam = hi - lo;
                            // not upstream: a V span is measured in V, against the V period
                            // and from the V minimum (upstream reads the U ones, right only
                            // when both directions share period and minimum)
                            let with_seam = periodic_v.period() - no_seam;
                            let forward = no_seam < with_seam;
                            let _ = periodic_v.add_interval(
                                lo - ivl_v.min(),
                                hi - ivl_v.min(),
                                forward,
                            );
                        }

                        uv_prev = uv1;
                    }
                }
            }
        }

        let periodic = if ii == 0 { periodic_u } else { periodic_v };
        if periodic.is_full_period() && !near_miss_seam {
            continue;
        }

        let mut new_param;
        if periodic.is_full_period() {
            // face uses all of the periodic surface: move to the vertex spacing
            let vus = upward_vertexuses(b, f)?;
            let mut params: Vec<f64> = Vec::new();
            let mut unique: Vec<f64> = Vec::new();
            let mut param_ivl = Extent1d::new();
            for &vu in &vus {
                let pt_uv = vertexuse_uv(k, b, vu)?;
                let p = comp(pt_uv, ii);
                params.push(p);
                param_ivl.add_value(p);
                let dup = unique.iter().any(|&q| {
                    are_same_to_tol(p, q, EFF_ZERO_PARAM)
                        || are_same_to_tol(p, q + ivl_length, EFF_ZERO_PARAM)
                        || are_same_to_tol(p, q - ivl_length, EFF_ZERO_PARAM)
                });
                if !dup {
                    unique.push(p);
                }
            }
            let by_value = |a: &f64, b: &f64| a.partial_cmp(b).unwrap_or(Ordering::Equal);
            params.sort_by(by_value);
            unique.sort_by(by_value);
            let _ = (params, param_ivl);

            let cnt = unique.len();
            let at = |i: usize| -> Result<f64> {
                unique
                    .get(i)
                    .copied()
                    .ok_or_else(|| null("MoveSeam: no vertex parameters"))
            };

            // the largest gap between parameters
            let mut max_span = (at(0)? + ivl_length) - at(cnt.wrapping_sub(1))?;
            let mut max_indx = cnt - 1;
            for jj in 0..cnt.saturating_sub(1) {
                let this_span = at(jj + 1)? - at(jj)?;
                if max_span < this_span {
                    max_span = this_span;
                    max_indx = jj;
                }
            }

            // the most spaced out parameter
            let span_of = |this: usize, next: usize| -> Result<f64> {
                Ok((at(next)? - at(this)?) + if next <= this { ivl_length } else { 0.0 })
            };
            let last_span0 = (at(0)? - at(cnt - 1)?) + ivl_length;
            let mut next_span = span_of(0, 1 % cnt)?;
            let mut max_spacing = smos_min(last_span0, next_span);
            let mut max_space_indx = 0usize;
            for jj in 1..cnt {
                let last_span = next_span;
                next_span = span_of(jj, (jj + 1) % cnt)?;
                let this_spacing = smos_min(last_span, next_span);
                if max_spacing < this_spacing {
                    max_spacing = this_spacing;
                    max_space_indx = jj;
                }
            }

            let mut use_max_point_spacing = false;
            if max_spacing > ivl_length / 10.0 {
                use_max_point_spacing = true;
                let target = at(max_space_indx)?;
                let mut paired: Vec<VertexuseId> = Vec::new();
                for &vu in &vus {
                    let pt_uv = vertexuse_uv(k, b, vu)?;
                    if are_same_to_tol(target, comp(pt_uv, ii), EFF_ZERO_PARAM) {
                        paired.push(vu);
                    }
                }
                'pairs: for (jj, &vu_a) in paired.iter().enumerate() {
                    if jj + 1 >= paired.len() {
                        break;
                    }
                    let v1 = vu1::vertex(b, vu_a)?;
                    let v1 = v1.ok_or_else(|| null("vertex use without vertex"))?;
                    for &vu2 in paired.get(jj + 1..).unwrap_or_default() {
                        let v2 = vu1::vertex(b, vu2)?;
                        if !vx::common_edges(b, v1, v2, Some(f))?.is_empty() {
                            use_max_point_spacing = false;
                            break 'pairs;
                        }
                    }
                }
            }

            if use_max_point_spacing {
                new_param = at(max_space_indx)?;
                ok_to_snap = false;
            } else {
                let min_param = at(max_indx)?;
                let max_param = at((max_indx + 1) % cnt)?;
                new_param = if max_indx != cnt {
                    (max_param + min_param) / 2.0
                } else if (min_param - ivl.min()) > (ivl.max() - max_param) {
                    min_param - ((max_param - min_param + ivl_length) / 2.0)
                } else {
                    max_param + ((max_param - min_param + ivl_length) / 2.0)
                };
            }
        } else {
            // face does not use all of the periodic surface
            let mut unused = periodic;
            unused.complement();
            new_param = unused.mid() + ivl.min();
        }

        // snap to a knot that keeps away from the face
        if ok_to_snap {
            let far = periodic.period() / 10.0;
            let mut best: Option<usize> = None;
            let mut dist = BIG_DOUBLE;
            let mut this_ivl = periodic;
            this_ivl.set_full_period(false);
            let knots = surface.knots_with_nurb(k, surf_param, None)?.0;
            let k0 = knots.first().copied().unwrap_or(0.0);
            for (jj, &knot) in knots.iter().enumerate() {
                let this_knot = knot - k0;
                let this_dist = (this_knot - new_param).abs();
                if this_dist < dist {
                    let lo = periodic.map_value(this_knot - ivl.min() - far);
                    let hi = periodic.map_value(this_knot - ivl.min() + far);
                    this_ivl.set_min_max(lo, hi, None, false)?;
                    if periodic.are_disjoint(&this_ivl) {
                        best = Some(jj);
                        dist = this_dist;
                    }
                }
            }
            if let Some(&knot) = best.and_then(|i| knots.get(i)) {
                new_param = knot;
            }
        }

        if ivl.classify_point(new_param, EFF_ZERO) == ExtentPointType::Inside
            && (!periodic.is_full_period() || opts.ok_to_move_to_center || opts.ok_to_split)
        {
            let (left, right) = surface.split_at(k, new_param, surf_param).map_err(|e| {
                if e.is_unported_or_cancelled() {
                    e
                } else {
                    Failure::new(OP, TopologyFailure::SeamSplitFailed)
                        .caused_by(e)
                        .into_error()
                }
            })?;
            // ((SmBSplineSurface*) casts, unchecked in release: the fork's
            // SmProceduralBlend halves are joined as their nets, and the joined surface
            // is a plain B-spline)
            let net = |half: Surface| match half.into_kind() {
                SurfaceKind::BSpline(b) => Some(b),
                SurfaceKind::ProceduralBlend(pb) => Some(pb.net),
                SurfaceKind::BallPatch(bp) => Some(bp.net),
                _ => None,
            };
            let (Some(left), Some(right)) = (net(left), net(right)) else {
                return Err(null("MoveSeam: the split halves are not B-spline surfaces"));
            };
            let (mut left, mut right) = (left, right);
            let joined = right.join_surface(&mut left, surf_param, zone_tol)?;
            let mut joined = Surface::from(joined);
            if surface_is_analytic {
                if let SurfaceKind::BSpline(j) = joined.kind() {
                    let a = j.copy_and_add_analytics(k)?;
                    if a.is_kind_of(B_SPLINE_SURFACE_TYPE)? {
                        joined = a;
                    }
                }
            }

            if ii == 0 {
                out.u = if periodic.is_full_period() {
                    FixSeamPlanType::MoveInFace
                } else {
                    FixSeamPlanType::MoveOutOfFace
                };
            } else {
                out.v = if periodic.is_full_period() {
                    FixSeamPlanType::MoveInFace
                } else {
                    FixSeamPlanType::MoveOutOfFace
                };
            }

            // replace the face surface
            surface = joined.clone();
            if let Some(env) = env.as_deref_mut() {
                if has_brep(b, f)? {
                    brep_p2::replace_surface(
                        k,
                        b,
                        env,
                        f,
                        joined,
                        this,
                        OldSurface::Delete,
                        false,
                    )?;
                } else {
                    set_surface_notified(k, b, env, f, this, joined, true, [None, None])?;
                }
            } else if has_brep(b, f)? {
                replace_surface(k, b, f, this, joined)?;
            } else {
                set_surface(k, b, f, this, joined, true)?;
            }
        }
    }

    // split the face at its seams when they are still a problem
    if opts.ok_to_split
        && (periodic_u.is_full_period() || periodic_v.is_full_period())
        && ignored(has_seam_problem(
            k,
            b,
            f,
            crv_class_u,
            crv_class_v,
            &mut problem,
            false,
        ))?
        .unwrap_or(false)
    {
        // not upstream: the split merges only across a seam the face's surface closes on
        // (`closes`, the gate's check on the surface as it came in: the join and its knot
        // removal since then moved the net by the gap's half and upstream's tolerance
        // heuristic, which must not reopen a direction the gate certified). `HasSeamProblem`
        // and the split read closure off `IsPeriodic`'s samples or the face properties,
        // which can name a direction the net does not close in; merging there glues the
        // open ends (#21491)
        // status ignored upstream, passed on by the fork (tangency-labs/smlib 6997962)
        out.split = split_at_seam_depth(
            k,
            b,
            env,
            f,
            crv_class_u,
            crv_class_v,
            problem,
            props,
            resolve,
            closes,
            0,
        )?;
    }
    Ok(out)
}

/// `SplitAtSeam`: inserts seam edges where the face's periodic surface has a crossed
/// or missing seam, splitting the face (first along U, then each resulting face along
/// V). `crv_class_u` / `crv_class_v` and `problem` come from `HasSeamProblem` (they are
/// rebuilt over all loops when they were made for target loops only); `props`
/// replaces the surface periodicity and missing-seam verdict when given; `resolve` maps
/// a classification object to the face, edge or vertex it names. A whole closed surface
/// that had only vertex loops ([`fp3::is_closed_surface_with_vertex_loops`]) needs no
/// pole vertices or loop orientation beforehand: afterwards its only edge loop is the
/// outer loop (heading the face uses' lists) and its vertex loops are inner.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a face without surface or a recursion deeper than
/// [`MAX_SPLIT_AT_SEAM_DEPTH`]; those of [`Surface::is_periodic`],
/// [`fp2::remove_suspect_split_at_seam_uv_trim_curves`] and `MergeIntervals`;
/// `SM_ERR_ASSERT_FAILURE` for a vertex-only closed surface left with two edge loops,
/// `SM_ERR_NULL_POINTER` for one left with none; [`SolidError::Unported`]
/// (`HasSeamProblem`; the deferrals of `MergeIntervals`' callees).
#[allow(clippy::too_many_arguments)] // one upstream routine
pub fn split_at_seam<O: LoopObject + 'static>(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    crv_class_u: &mut CurveClassification<O>,
    crv_class_v: &mut CurveClassification<O>,
    problem: SeamProblem,
    props: Option<&FaceProps<O>>,
    resolve: &dyn Fn(O) -> Option<EntityRef>,
) -> Result<SeamSplit> {
    split_at_seam_notified(
        k,
        b,
        None,
        f,
        crv_class_u,
        crv_class_v,
        problem,
        props,
        resolve,
    )
}

/// [`split_at_seam`] notifying its `MergeIntervals` edits through `env` when given
/// (upstream's `SmObject::Notify` reaches the context's system callback, e.g. a
/// healer's `SmTrackTopologyChanges`).
///
/// # Errors
///
/// As [`split_at_seam`].
#[allow(clippy::too_many_arguments)] // one upstream routine
pub fn split_at_seam_notified<O: LoopObject + 'static>(
    k: &mut Kernel,
    b: &mut Brep,
    env: Option<&mut crate::topology::edge::NotifyEnv<'_>>,
    f: FaceId,
    crv_class_u: &mut CurveClassification<O>,
    crv_class_v: &mut CurveClassification<O>,
    problem: SeamProblem,
    props: Option<&FaceProps<O>>,
    resolve: &dyn Fn(O) -> Option<EntityRef>,
) -> Result<SeamSplit> {
    split_at_seam_depth(
        k,
        b,
        env,
        f,
        crv_class_u,
        crv_class_v,
        problem,
        props,
        resolve,
        (true, true),
        0,
    )
}

/// WR-599 (the fork's tangency-labs/smlib@16bf1cb): a face just merged with a face its surface covers across a
/// seam the surface wraps completed as a face on a periodic surface has it: `HasSeamProblem`
/// (its classification status passed on, as the fork's `SER`), then, when a seam is crossed
/// or missing, [`split_at_seam_notified`] with its optional arguments left out, notifying
/// through `env` when given. The cover keeps the merged domain within the period it spans,
/// so the trims of the covered part cross the seam; without the seam edges the loops'
/// UV trims jump by the period where they cross it. `SmMerge::BooleanPostProcess`
/// ([`crate::boolean::merge::p1::boolean_post_process`]) calls this after each face merge,
/// and
/// `SmBrep::RemoveTopologicalEdgesAndVertices`
/// ([`crate::topology::brep::p5::remove_topological_edges_and_vertices`]) after each one
/// (#16866).
///
/// # Errors
///
/// Those of [`crate::topology::face::p4::has_seam_problem_in_brep_mut`] and
/// [`split_at_seam_notified`].
pub fn complete_merged_face_seam(
    k: &mut Kernel,
    b: &mut Brep,
    env: Option<&mut crate::topology::edge::NotifyEnv<'_>>,
    f: FaceId,
) -> Result<()> {
    use crate::topology::brep::p1::HealLoopHandle;
    let check = crate::topology::face::p4::has_seam_problem_in_brep_mut::<HealLoopHandle>(
        k,
        b,
        f,
        crate::topology::face::p4::HasSeamProblemOptions::default(),
    )?;
    let problem = check.problem;
    if problem.crossed == SurfParamType::Neither && problem.missing == SurfParamType::Neither {
        return Ok(());
    }
    let (mut class_u, mut class_v) = (check.class_u, check.class_v);
    split_at_seam_notified(
        k,
        b,
        env,
        f,
        &mut class_u,
        &mut class_v,
        problem,
        None,
        &|o: HealLoopHandle| o.as_topology(),
    )?;
    Ok(())
}

/// Complete an imported face after its trims have been lifted across periodic cuts.
/// An edge used on both sides by this face is an internal cut: if its trim crosses the
/// base-period cut or leaves a sector missing a seam, remove it before inserting the natural
/// seam. Real boundary edges stay; `SplitAtSeam` splits those edges, including every
/// adjacent face's uses, at the cut.
/// The returned faces are the pieces of `f`; no material or shell side is changed. `None`
/// means its trims and sectors already respect the base-period seam.
///
/// This belongs after trim construction: a trim builder has one edge use and returns one
/// curve, whereas a crossed cut requires a body edit. The existing seam classification and
/// interval merger supply that edit, rather than another curve or topology splitter.
///
/// # Errors
/// The typed errors of edge deletion, seam classification, splitting and trim construction.
/// A trim still crossing the period after the edit is a kernel defect.
pub fn complete_imported_face_seams(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
) -> Result<Option<Vec<FaceId>>> {
    let mut needs_completion = false;
    for eu in super::p4::upward_edgeuses(b, f, false, None)? {
        let trim = get_or_create_uv_trim_curve(k, b, eu)?;
        needs_completion |= imported_trim_shift(k, b, f, &trim)? != Some(Vec3::ZERO);
    }
    let mut redundant = Vec::new();
    for e in face_edges(b, f)? {
        if imported_internal_seam_needs_replacement(k, b, f, e)? {
            redundant.push(e);
        }
    }
    #[cfg(feature = "test-support")]
    if seam_faults::FAULTS.get().force_redundant {
        for e in face_edges(b, f)? {
            let uses = crate::topology::edge::edgeuses(b, e, None, None)?;
            let mut all_on_f = true;
            for &eu in &uses {
                all_on_f &= eu1::face(b, eu)? == Some(f);
            }
            if uses.len() > 1 && all_on_f && !redundant.contains(&e) {
                redundant.push(e);
            }
        }
        needs_completion = true;
    }
    if !needs_completion && redundant.is_empty() {
        return Ok(None);
    }

    if !redundant.is_empty() {
        // A removed internal seam is only worth removing when the seam classification then
        // puts a natural one back. When it finds nothing missing (the loops now run round
        // the period without a cut, their lifted trims continuing one another) nothing
        // would be inserted, and moving each trim piece into the base period on its own
        // would leave a loop's consecutive uses a whole period apart. The edit is then
        // undone and the seam kept, as it was imported.
        let replaced = b.with_rollback(
            |b| complete_face_seams_edit(k, b, f, &redundant, false),
            |r| matches!(r, Ok(Some((_, true)))),
        )?;
        if let Some((faces, true)) = replaced {
            return Ok(Some(faces));
        }
        if !needs_completion {
            return Ok(None);
        }
        // With its seam kept the face's trims may still not be movable one by one into the
        // base period (a loop continuing across the cut with no edge there): the face is
        // then left as imported, and the caller's own checks decide about the record. Any
        // other failure (a cancellation, say) is the caller's, and the body is put back.
        let kept = b.with_rollback(
            |b| complete_face_seams_edit(k, b, f, &[], true),
            |r| matches!(r, Ok(Some(_))),
        )?;
        return Ok(kept.map(|(faces, _)| faces));
    }
    Ok(complete_face_seams_edit(k, b, f, &[], false)?.map(|(faces, _)| faces))
}

/// The edit of [`complete_imported_face_seams`]: delete the `redundant` internal seams,
/// insert the natural seam where the classification finds one missing or crossed, and
/// translate every trim piece into the base period. Returns the pieces of `f` and whether a
/// seam was inserted; `None` where `untranslatable_is_none` and a trim cannot be moved into
/// the base period (the one failure that is not an error then).
fn complete_face_seams_edit(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    redundant: &[EdgeId],
    untranslatable_is_none: bool,
) -> Result<Option<(Vec<FaceId>, bool)>> {
    use crate::topology::brep::p1::HealLoopHandle;
    use crate::topology::brep::p4::{delete_edge, DeleteEnv};

    brep_p3::edit_brep(k, b, |k, b, scope| {
        for &e in redundant {
            if b.edge(e).is_err() {
                continue;
            }
            delete_edge(k, b, &mut DeleteEnv::from_notify(scope.env), e, Some(f))?;
        }

        let check = super::p4::has_seam_problem_in_brep_mut::<HealLoopHandle>(
            k,
            b,
            f,
            super::p4::HasSeamProblemOptions::default(),
        )?;
        let mut faces = vec![f];
        let mut seams = Vec::new();
        let mut inserted = false;
        if check.problem.crossed != SurfParamType::Neither
            || check.problem.missing != SurfParamType::Neither
        {
            let (mut cu, mut cv) = (check.class_u, check.class_v);
            let split = split_at_seam_notified(
                k,
                b,
                Some(&mut *scope.env),
                f,
                &mut cu,
                &mut cv,
                check.problem,
                None,
                &|o: HealLoopHandle| o.as_topology(),
            )?;
            for e in split.edges {
                store_imported_seam_curve(k, b, e, scope.env)?;
                seams.push(e);
                inserted = true;
            }
            for face in split.faces {
                if !faces.contains(&face) {
                    faces.push(face);
                }
            }
        }
        #[cfg(feature = "test-support")]
        let inserted =
            inserted && (!seam_faults::FAULTS.get().first_inserts_nothing || redundant.is_empty());
        if !redundant.is_empty() && !inserted {
            // Nothing replaces the deleted seams: the caller undoes this edit.
            return Ok(Some((faces, false)));
        }
        for &face in &faces {
            for eu in super::p4::upward_edgeuses(b, face, false, None)? {
                end_trim_on_seam(k, b, face, eu)?;
            }
        }
        for &face in &faces {
            for eu in super::p4::upward_edgeuses(b, face, false, None)? {
                let mut trim = get_or_create_uv_trim_curve(k, b, eu)?;
                let Some(shift) = imported_trim_shift(k, b, face, &trim)? else {
                    if untranslatable_is_none {
                        return Ok(None);
                    }
                    return Err(SolidError::topology(
                        OP,
                        TopologyFailure::Defect {
                            why: "the imported face's seam edit left a trim crossing the base \
                                  period, though the seam classification split its boundary",
                        },
                    ));
                };
                if shift != Vec3::ZERO {
                    let mut axis = Axis2Placement::default();
                    axis.set_canonical(shift, Vec3::X, Vec3::Y)?;
                    trim.transform(k, &axis, None)?;
                    trim.convert_to_2d(k)?;
                    eu1::set_uv_trim_curve(
                        b,
                        eu,
                        eu1::UvTrimCurveArg::New(Box::new(trim)),
                        0.0,
                        true,
                        None,
                    )?;
                }
            }
        }
        // Insertion distributes seam copies against the lifted neighbours. Moving a
        // boundary piece into the base period can change which copy it meets: e.g.
        // [4, 4.5] becomes [0, 0.5] and needs the U=0 copy, while [3.5, 4] needs U=4.
        // Redistribute only after every face's boundary pieces have been translated;
        // the kernel swaps both mated pairs together, preserving the two seam sides.
        for &face in &faces {
            let domain = surface_deref(b, face)?.natural_uv_domain_with_nurb(k)?;
            for eu in super::p4::upward_edgeuses(b, face, false, None)? {
                let Some(e) = eu1::edge(b, eu)? else {
                    continue;
                };
                if !seams.contains(&e) {
                    continue;
                }
                let trim = get_or_create_uv_trim_curve(k, b, eu)?;
                let direction = trim.is_domain_boundary(k, &domain, EFF_ZERO)?;
                crate::topology::brep::p1::redistribute_seam_uv_trim_curves(
                    k,
                    b,
                    e,
                    Some(&trim),
                    direction,
                    &domain,
                )?;
                seams.retain(|&seam| seam != e);
            }
        }
        for &face in &faces {
            // Closing the loop's UV gaps places vertices within this, not the old face's (#22638).
            let mut trims_box: Option<Extent2d> = None;
            for eu in super::p4::upward_edgeuses(b, face, false, None)? {
                let trim = get_or_create_uv_trim_curve(k, b, eu)?;
                let bx = Extent2d::from_extent3d(&uv_curve_box(k, &trim)?);
                trims_box = Some(trims_box.map_or(bx, |d| d.union(&bx)));
            }
            if let Some(bx) = trims_box {
                let surface_domain = surface_deref(b, face)?.natural_uv_domain_with_nurb(k)?;
                // A trims' box that misses the surface's domain leaves the face as it was.
                if !bx.are_disjoint(&surface_domain, 0.0) {
                    fp2::set_uv_domain(b, face, &bx.intersect(&surface_domain)?)?;
                }
            }
            let domain =
                calculate_uv_domain_from_uv_trim_curves(k, b, face, true, false, false)?.domain;
            fp2::set_uv_domain(b, face, &domain)?;
        }
        #[cfg(feature = "test-support")]
        if untranslatable_is_none && seam_faults::FAULTS.get().retained_cancelled {
            return Err(SolidError::Cancelled { operation: OP });
        }
        Ok(Some((faces, inserted)))
    })
}

#[allow(clippy::too_many_arguments)]
pub fn split_at_seam_depth<O: LoopObject + 'static>(
    k: &mut Kernel,
    b: &mut Brep,
    env: Option<&mut crate::topology::edge::NotifyEnv<'_>>,
    f: FaceId,
    crv_class_u: &mut CurveClassification<O>,
    crv_class_v: &mut CurveClassification<O>,
    mut problem: SeamProblem,
    props: Option<&FaceProps<O>>,
    resolve: &dyn Fn(O) -> Option<EntityRef>,
    closes: (bool, bool),
    depth: usize,
) -> Result<SeamSplit> {
    use SurfParamType as Sp;
    if depth > MAX_SPLIT_AT_SEAM_DEPTH {
        return Err(null("SplitAtSeam: recursion too deep"));
    }
    let out = SeamSplit::default();

    // no work - FaceProps says no missing seam
    if let Some(p) = props {
        if matches!(p.bad_missing_seam_dir, Sp::Neither | Sp::Unknown) {
            return Ok(out);
        }
    }

    let surface = surface_deref(b, f)?;
    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    let (periodic_u, periodic_v) = match props {
        // an UNSURE flag is not FALSE
        Some(p) => (p.closed_u != Tri::False, p.closed_v != Tri::False),
        // (IsPeriodic returns a flag upstream; its SER inside makes a failure TRUE)
        None => (
            ignored(surface.is_periodic(k, &uv_domain, Sp::U))?.unwrap_or(true),
            ignored(surface.is_periodic(k, &uv_domain, Sp::V))?.unwrap_or(true),
        ),
    };
    if !periodic_u && !periodic_v {
        return Ok(out);
    }

    // classify against all loops when the classifications were made for some only
    if crv_class_u.tgt_loops_only() || crv_class_v.tgt_loops_only() {
        crv_class_u.set_tgt_loops_only(false);
        crv_class_v.set_tgt_loops_only(false);
        // (result ignored upstream; HasSeamProblem returns a flag, not a status)
        ignore_status(has_seam_problem(
            k,
            b,
            f,
            crv_class_u,
            crv_class_v,
            &mut problem,
            false,
        ))?;
    }

    let any = |p: SurfParamType| matches!(p, Sp::Both | Sp::U | Sp::V);
    if !(any(problem.crossed) || any(problem.missing)) {
        return Ok(out);
    }

    let vertex_only_closed_surface = fp3::is_closed_surface_with_vertex_loops(k, b, f, props)?;

    // (`closes`: the directions a caller certified closed; `(true, true)` upstream)
    let merge_u = closes.0 && (names(problem.crossed, Sp::U) || names(problem.missing, Sp::U));
    let merge_v = closes.1 && (names(problem.crossed, Sp::V) || names(problem.missing, Sp::V));
    if !(merge_u || merge_v) {
        return Ok(out);
    }

    // allow Brep modifications (upstream's SmTemporaryChangeValue of
    // pBrep->m_bEditingEnabled and the context's DoingBoolean flag, restored on
    // every return)
    let editing = b.editing_enabled();
    let doing_boolean = k.context.doing_boolean();
    b.set_editing_enabled(true);
    k.context.set_doing_boolean(true);
    let r = split_at_seam_merges(
        k,
        b,
        env,
        f,
        crv_class_u,
        crv_class_v,
        props,
        resolve,
        depth,
        (merge_u, merge_v),
        vertex_only_closed_surface,
        closes,
    );
    b.set_editing_enabled(editing);
    k.context.set_doing_boolean(doing_boolean);
    r
}

/// The merges of [`split_at_seam_depth`] (`merge` = `(bMergeU, bMergeV)`), with the
/// B-rep's editing and the context's Boolean flag set; then, for a closed surface that
/// had only vertex loops, the inserted seams' loop becomes the outer loop.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn split_at_seam_merges<O: LoopObject + 'static>(
    k: &mut Kernel,
    b: &mut Brep,
    mut env: Option<&mut crate::topology::edge::NotifyEnv<'_>>,
    f: FaceId,
    crv_class_u: &mut CurveClassification<O>,
    crv_class_v: &mut CurveClassification<O>,
    props: Option<&FaceProps<O>>,
    resolve: &dyn Fn(O) -> Option<EntityRef>,
    depth: usize,
    (merge_u, merge_v): (bool, bool),
    vertex_only_closed_surface: bool,
    closes: (bool, bool),
) -> Result<SeamSplit> {
    use SurfParamType as Sp;
    if vertex_only_closed_surface {
        // Every loop on `f` is a vertex loop, so seam insertion replaces the entire
        // boundary with the surface's natural outer boundary. Refresh the cached UV
        // domain before merging so lazy seam-trim creation during `merge_intervals`
        // and after `remove_uv_trim_curves` never clamps against a stale or shifted
        // domain.
        let domain = surface_deref(b, f)?.natural_uv_domain_with_nurb(k)?;
        fp2::set_uv_domain(b, f, &domain)?;
    }
    let mut out = SeamSplit::default();
    let mut this_new = SeamSplit::default();
    if merge_u {
        fp2::remove_suspect_split_at_seam_uv_trim_curves(b, crv_class_u, |o| {
            seam_vertex(o, resolve)
        })?;
        this_new = merge_intervals(k, crv_class_u, Sp::U, b, env.as_deref_mut(), f, resolve)?;
        if !merge_v {
            out.faces.extend_from_slice(&this_new.faces);
            out.edges.extend_from_slice(&this_new.edges);
            out.vertices.extend_from_slice(&this_new.vertices);
        }
    }

    if merge_u && merge_v && !this_new.faces.is_empty() {
        let mut targets = this_new.faces.clone();
        if !targets.contains(&f) {
            targets.push(f);
        }
        for tgt in targets {
            let mut cu = CurveClassification::new(k);
            let mut cv = CurveClassification::new(k);
            let mut this_problem = SeamProblem {
                crossed: Sp::Unknown,
                missing: Sp::Unknown,
                near_miss: Sp::Unknown,
            };
            let has = ignored(has_seam_problem(
                k,
                b,
                tgt,
                &mut cu,
                &mut cv,
                &mut this_problem,
                false,
            ))?
            .unwrap_or(false);
            if has {
                // (status ignored upstream, passed on by the fork, tangency-labs/smlib
                // 6997962)
                let s = split_at_seam_depth(
                    k,
                    b,
                    env.as_deref_mut(),
                    f,
                    &mut cu,
                    &mut cv,
                    this_problem,
                    props,
                    resolve,
                    closes,
                    depth + 1,
                )?;
                out.faces.extend_from_slice(&s.faces);
                if tgt != f && !out.faces.contains(&tgt) {
                    out.faces.push(tgt);
                }
                out.edges.extend_from_slice(&s.edges);
                out.vertices.extend_from_slice(&s.vertices);
            }
        }
    } else if merge_v {
        // A nonseparating U seam leaves the face intact. Keep the known interior
        // classification of V and attach its ends to the shared seam vertex. Either seam
        // may be divided at existing vertices; carry the corner between the complete
        // walks without changing intermediate classifications. Reclassifying this
        // intermediate two-boundary face loses the V interior.
        if merge_u && !this_new.edges.is_empty() && crv_class_u.size() > 0 && crv_class_v.size() > 0
        {
            let first_u = &crv_class_u.at(0)?.start;
            let last_u = &crv_class_u.at(last_index(crv_class_u.size())?)?.end;
            if first_u.point_class() == PointClassType::Vertex
                && last_u.point_class() == PointClassType::Vertex
                && first_u.object() == last_u.object()
            {
                let corner = first_u.vertex_object();
                let this = O::from_face(f);
                let last_v = last_index(crv_class_v.size())?;
                for (interval, at_start) in [(0, true), (last_v, false)] {
                    let ivl = crv_class_v.at_mut(interval)?;
                    let end = if at_start {
                        &mut ivl.start
                    } else {
                        &mut ivl.end
                    };
                    if end.point_class() == PointClassType::Face && end.object() == this {
                        end.set_class_object(PointClassType::Vertex, corner);
                    }
                }
            }
        }
        if merge_u {
            out.edges.extend_from_slice(&this_new.edges);
            out.vertices.extend_from_slice(&this_new.vertices);
        }
        fp2::remove_suspect_split_at_seam_uv_trim_curves(b, crv_class_v, |o| {
            seam_vertex(o, resolve)
        })?;
        this_new = merge_intervals(k, crv_class_v, Sp::V, b, env, f, resolve)?;
        out.faces.extend_from_slice(&this_new.faces);
        out.edges.extend_from_slice(&this_new.edges);
        out.vertices.extend_from_slice(&this_new.vertices);
    }

    if vertex_only_closed_surface {
        // Seam insertion makes the only edge loop the natural outer boundary. Any
        // original vertices off the seams remain inner vertex loops.
        let loops = fp2::loops(b, f, false, None)?;
        let mut outer_loop: Option<LoopId> = None;
        for &l in &loops {
            let (lu, _) = lu1::loop_loopuses(b, l)?;
            if !lu1::is_vertex_loopuse(b, lu)? {
                // AERN(pOuterLoop == NULL, SM_ERR_ASSERT_FAILURE)
                if outer_loop.is_some() {
                    return Err(Failure::new(
                        OP,
                        TopologyFailure::Defect {
                            why: "the face has two edge loops after the seams were inserted; on \
                                a closed surface whose loops were all vertex loops the seam \
                                insertion makes exactly one edge loop, the outer boundary",
                        },
                    )
                    .with_status(SM_ERR_ASSERT_FAILURE)
                    .into_error());
                }
                outer_loop = Some(l);
            }
        }
        let Some(outer_loop) = outer_loop else {
            return Err(Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "the face has no edge loop after the seams were inserted; on a \
                        closed surface whose loops were all vertex loops the seam \
                        insertion makes one, the outer boundary",
                },
            )
            .with_status(SM_ERR_NULL_POINTER)
            .into_error());
        };
        face_notify(b, f, NotifyOperation::PreEdit)?;
        for &l in &loops {
            let (lu, mate) = lu1::loop_loopuses(b, l)?;
            let mate = mate.ok_or_else(|| null("SplitAtSeam: loop use without mate"))?;
            for side in [lu, mate] {
                let orientation = if l == outer_loop {
                    OrientType::Same
                } else {
                    OrientType::Opposite
                };
                lu1::set_orientation(b, side, orientation)?;
                if l == outer_loop {
                    // pUses[lSide]->GetFaceuse()->SetList(pUses[lSide]): the loop use
                    // heads its face use's circular list
                    let fu = lu1::faceuse(b, side)?
                        .ok_or_else(|| null("SplitAtSeam: loop use without face use"))?;
                    let list = &mut b.faceuse_mut(fu)?.loopuses;
                    let at = list
                        .iter()
                        .position(|&x| x == side)
                        .ok_or_else(|| null("SplitAtSeam: loop use not on its face use"))?;
                    list.rotate_left(at);
                }
            }
        }
        remove_uv_trim_curves(b, f)?;
        face_notify(b, f, NotifyOperation::PostEdit)?;
    }
    Ok(out)
}
