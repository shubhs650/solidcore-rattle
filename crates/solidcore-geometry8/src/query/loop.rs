// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Classification of a parameter-space point against one boundary loop of a face
//! (`SmLoop::ContainsUVPoint`): a winding-number walk along the loop's UV trim curves
//! with on-boundary detection, plus the loop corner / surface side test it uses for
//! poles.
//!
//! Upstream: `source/SMLib/src/SmLoop.cpp`, `source/SMLib/inc/SmLoop.h`.
//!
//! | Rust                         | Upstream                                       |
//! |------------------------------|------------------------------------------------|
//! | [`contains_uv_point`]        | `SmLoop::ContainsUVPoint`                      |
//! | [`UvContainment`]            | its return value and out-params                |
//! | `calc_quad_num` (private)    | `sm_CalcQuadNum` (file static, unit `topology.loopuse`) |
//! | `WindingHull` (crate)        | none (a shortcut for `sm_AssertTestFace37`)    |
//! | `WalkExclusion` (crate)      | none (a shortcut for `SmFace::PointClassify`)  |
//!
//! Deviations:
//! - **Topology.** The loop is a [`LoopId`] of a [`Brep`], taken mutably: upstream's
//!   `SmEdgeuse::GetOrCreateUVTrimCurve` (`topology.edgeuse_p3`) attaches the missing
//!   UV trim curves to the B-rep while the walk goes on, and edits the edge (interval,
//!   tolerance) it dropped the curve for. Every edge value is read from the B-rep where
//!   upstream reads it, after the creation. `SmLoop::GetUVCornerBoundaries` is
//!   [`crate::topology::loopuse::uv_corner_boundaries`]. `surface` is the caller's copy
//!   of the face's surface (`SmFace::PointClassify` evaluates with out-of-bounds
//!   evaluation enabled on it), else the face's own; the zone tolerance is the face's
//!   (`SmTol::GetZoneTol3d(pSurface)` of the face's own surface, whose owner is the
//!   face; the arena surfaces carry no owner). A face without surface gives
//!   [`PointContainment::Unknown`], as upstream.
//!   The same walk accepts prepared, read-only topology internally; a missing trim
//!   reports [`SolidError::Unported`] only when the walk needs it, without eager work.
//!   Temporary surface copies retain exact evaluation data and owner tolerances.
//! - **UV trim curves.** A failing status of `GetOrCreateUVTrimCurve` (a recorded drop
//!   failure of the existing curve, or a failed creation) or a missing curve gives
//!   `SM_POC_UNKNOWN`, as upstream.
//! - **Poles.** `SmSurface::GetSingularities` (unit `surface.surface_p3`) is only
//!   reached when the point lies on a side of the surface's natural domain and an edge
//!   use end of the loop does too.
//! - **Ignored statuses (WR-663).** Upstream ignores the status of `EvaluatePoint` /
//!   `Evaluate` of the surface and the trim curves and then reads the outputs they did
//!   not write (`sLastEndUV` at its `SM_UNDEF_DOUBLE` default, `sPtDer` as it was). The
//!   port answers as the fork does (tangency-labs/smlib 7a35f33): a failed surface or
//!   trim evaluation or local solve answers `SM_POC_UNKNOWN`. A trim curve whose basis
//!   fails to evaluate (degree 3 with 2 control points, from a STEP cylinder band)
//!   reaches it. `DropPoint` failures are "no answer" (it resets its success flag first
//!   upstream). [`SolidError::Unported`] from any callee is returned.
//! - `dTol3d` is unused upstream and is kept as `_tol_3d`.
//! - **On an edge curve.** Not upstream: the point is on an edge when it lies within the
//!   edge's tolerance of the curve, read at the tolerance or a rounding of the copies past
//!   it ([`zone_reach_3d`]), as the contact and coincidence rules read a distance
//!   (docs/booleans.md §5, "The coincidence rule"); upstream's drop takes only a point
//!   closer than the tolerance.
//! - **Winding hulls.** Not upstream: `WindingHull` bounds every UV point the walk can
//!   evaluate on a loop, so a caller that only asks whether a point is inside can leave
//!   out the walk for a point outside it (`SmFace::AssertValid` test 37, which tests every
//!   inner loop against every other). `WalkExclusion` adds what rules out an answer on
//!   the loop too (the point off the hull by the walk's UV tolerance, its surface point
//!   off every edge curve's box by the edge's), so a face's point classification, which
//!   stops only on those answers, can leave out its inner loops' walks.
//! - **Loops.** Both walk loops keep upstream's bounds (1000 steps per edge use and
//!   1000 re-evaluations per step, then `SM_POC_UNKNOWN`); the `goto Got_dThisParam`
//!   re-evaluations are an inner loop. No recursion.
pub(crate) use ::solidcore_geometry4::query::r#loop::*;
pub(crate) use ::solidcore_geometry5::query::r#loop::*;
pub(crate) use ::solidcore_geometry6::query::r#loop::*;
use crate::methods::*;

use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::global_solver::SolverOperation;
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::Solution;
use crate::geom::tol::zone_reach_3d;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::loopuse::{uv_corner_boundaries_with_topology, QueryTopology};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId};

/// `SmSurface::GetSingularities`: the sides of the natural domain that are poles.
pub fn surface_singularities(k: &Kernel, surface: &Surface) -> Result<u32> {
    Ok(surface.get_singularities(k, false, false)?.singular)
}

/// `DropPoint` of the test point onto an edge curve (`SM_SO_INTERSECT`, no snapping
/// vector, no guess): the parameter when it lies within `tol`. A failing drop is no
/// drop (its status is ignored upstream).
fn drop_on_edge(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    point: Point3,
    tol: f64,
) -> Result<Option<f64>> {
    match curve.drop_point(
        k,
        interval,
        point,
        None,
        tol,
        None,
        SolverOperation::Intersect,
    ) {
        Ok(d) => Ok(d.success.then_some(d.parameter)),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }),
        ) => Err(e),
        Err(_) => Ok(None),
    }
}

/// Not upstream: whether `point` may lie within `reach` of `curve` over `interval`, so
/// that [`drop_on_edge`] there can find it (a drop succeeds only for a solution closer than
/// its tolerance). `false` only when the point lies outside the box of the curve's points
/// over the interval, grown by `reach` and by an evaluation's rounding (`1e-6` of the box's
/// size and of the coordinates, as [`WindingHull::excludes`]), in some coordinate. That box
/// is, for a line, the box of its points at the interval's ends (its points between lie
/// between them); for a B-spline with positive weights whose basis is well made (as many
/// control points as its knots and degree call for, the knots in order) over an interval
/// inside its domain, the box of its control points (each point is a convex combination of
/// them). Every other curve may reach every point. Neither curve's copy for evaluation can
/// fail, so leaving out its copy and drop changes no result.
fn curve_box_reaches(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    point: Point3,
    reach: f64,
) -> bool {
    let Some((lo, hi)) = curve.interval_hull_box(k, interval) else {
        return true;
    };
    !crate::curve::curve::p6::boxes_apart(lo, hi, point, point, reach)
}

/// `LocalPointSolve(SM_SO_MINIMIZE)` of the test point on a UV trim curve: whether it
/// converged and the solution. A failing solve classifies nothing (`Err(())`, the
/// fork's `SM_POC_UNKNOWN`, tangency-labs/smlib 7a35f33; upstream ignores its status
/// and reads the success flag it resets first).
fn local_minimize(
    k: &Kernel,
    trim: &Curve,
    interval: &Extent1d,
    point: Point3,
    tol_uv: f64,
    guess: f64,
) -> Result<std::result::Result<Option<Solution<()>>, ()>> {
    let opts = PointSolveOptions {
        distance_tolerance: Some(tol_uv),
        ..PointSolveOptions::default()
    };
    match trim.local_point_solve::<()>(k, interval, SolverOperation::Minimize, point, &opts, guess)
    {
        Ok((true, sol)) => Ok(Ok(Some(sol))),
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }),
        ) => Err(e),
        Err(_) => Ok(Err(())),
        Ok((false, _)) => Ok(Ok(None)),
    }
}

/// The point and unit tangent (in the edge use's direction) of a trim curve at `t`,
/// with the tangent's length (`1` when below `SM_EFF_ZERO`), evaluated into `pt_der`
/// (upstream `sPtDer`). A failed evaluation is the error (upstream ignores the status
/// of `Evaluate`; the fork passes it on, tangency-labs/smlib 7a35f33).
pub fn eval_with_tangent(
    k: &Kernel,
    trim: &Curve,
    t: f64,
    orient: OrientType,
    pt_der: &mut [Vec3; 2],
) -> Result<(Point3, Vec3, f64)> {
    let der = trim.evaluate(k, t, 1, false, true)?;
    for (slot, v) in pt_der.iter_mut().zip(der) {
        *slot = v;
    }
    let [pt, mut tan] = *pt_der;
    if orient == OrientType::Opposite {
        tan = -tan;
    }
    let mut len = tan.length();
    if len < EFF_ZERO {
        len = 1.0;
    }
    tan /= len;
    Ok((pt, tan, len))
}

/// `SmLoop::ContainsUVPoint`: classifies the parameter-space point `uv` against loop
/// `l` of the B-rep only (other loops of the face are not looked at) by counting the
/// quadrant changes of the loop's UV trim curves around it: `±4` is inside
/// (counter-clockwise [`OrientType::Same`], clockwise [`OrientType::Opposite`]), `0`
/// outside, with one quadrant of noise allowed. The point is on the boundary when its
/// surface point lies on an edge curve within the edge's zone tolerance, when a trim
/// curve passes within the face's zone tolerance mapped to UV space, or when it lies
/// on a gap between consecutive edge uses (a pole); a point on a pole side shared by
/// the loop is on the boundary too. A vertex loop contains nothing. A UV trim curve
/// the edge use does not have is made (`GetOrCreateUVTrimCurve`) and attached to the
/// B-rep. `_tol_3d` is unused, as upstream.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] where upstream dereferences null (a loop without loop
/// use, a loop use without face use, a face use without face, an edge use without
/// edge, an edge without curve); [`SolidError::Unported`] from the callees (module
/// docs); the errors of the surface and trim curve evaluations (see the module
/// Deviations).
pub fn contains_uv_point(
    k: &Kernel,
    b: &mut Brep,
    l: LoopId,
    surface: Option<&Surface>,
    uv: Point2,
    tol_3d: f64,
) -> Result<UvContainment> {
    contains_uv_point_with_topology(
        k,
        &mut QueryTopology::Mutable(b.into()),
        l,
        surface,
        uv,
        tol_3d,
    )
}

/// Shared containment walk, with lazy trim creation limited to mutable topology.
pub fn contains_uv_point_with_topology(
    k: &Kernel,
    b: &mut QueryTopology<'_>,
    l: LoopId,
    surface: Option<&Surface>,
    uv: Point2,
    _tol_3d: f64,
) -> Result<UvContainment> {
    k.work_counters.add_loop_walk();
    // Work from Loopuses, because they will give us an ordered list of Edgeuses.
    let lu = b
        .loop_(l)?
        .loopuse
        .ok_or_else(|| null("ContainsUVPoint: loop without loop use"))?;
    let eus = eu1::loopuse_edgeuses(b, lu)?;
    let Some(&last_eu) = eus.last() else {
        // could be a vertex loopuse
        return Ok(UvContainment::of(PointContainment::Outside));
    };

    // check state - must have a Face and surface
    let fu = b
        .loopuse(lu)?
        .faceuse
        .ok_or_else(|| null("ContainsUVPoint: loop use without face use"))?;
    let f = b
        .faceuse(fu)?
        .face
        .ok_or_else(|| null("ContainsUVPoint: face use without face"))?;
    let face_rec = b.face(f)?;
    let own_surface;
    let surface: &Surface = match surface {
        Some(s) => s,
        None => match face_rec.surface.as_ref() {
            Some(s) => {
                // Keep the exact evaluation data and owner tolerance while the
                // mutable walk may attach trim curves to the B-rep.
                own_surface = s.clone_for_evaluation()?;
                &own_surface
            }
            None => return Ok(UvContainment::of(PointContainment::Unknown)),
        },
    };
    // `SmTol::GetZoneTol3d(pSurface)`: the surface is the face's (the face is its owner
    // upstream), so the face's tolerance
    let zone_tol = face_rec.tolerance;

    let srf_uv_domain = surface.natural_uv_domain_with_nurb(k)?;
    let Some(point_3d) = or_unknown(surface.evaluate_point(k, uv))? else {
        return Ok(UvContainment::of(PointContainment::Unknown));
    };
    let uv_pt = Point3::new(uv.x, uv.y, 0.0);

    // Get a tolerance in uv space.
    // Scale the input tolerance by the UV deriv size.
    let mut tol_uv = map_to_2d(k, zone_tol, uv, surface)?;

    // minimize pole checking - if UVPnt on boundary -then-> if Loop on boundary -then->
    // if GetSingularities -then-> expensive check

    // Is crUVPoint on Surface Natural UVBoundary (where poles are allowed)
    let uv_boundaries = srf_uv_domain.point_boundaries(uv, tol_uv);

    // When crUVPoint is on Surface UVBoundary - does Loop have any edgeuse ends on
    // Surface Natural UVBoundary
    let corners = if uv_boundaries != 0 {
        uv_corner_boundaries_with_topology(k, b, l, &srf_uv_domain, tol_uv)?
    } else {
        crate::topology::loopuse::UvCorners::default()
    };
    let loop_boundaries = corners.boundaries;

    // When point and loop touch the surface UVBoundaries - does surface have poles
    let poles = if uv_boundaries & loop_boundaries != 0 {
        surface_singularities(k, surface)?
    } else {
        0
    };

    // remember when checking for points on poles is required
    let common_poles = poles & loop_boundaries & uv_boundaries;

    // when crUVPoint and Loop share a common singular edge - classify the point
    if common_poles != 0 {
        let mut out = UvContainment::of(PointContainment::OnBoundary);
        // set output with first hit on a singluar boundary
        for ((edge, bnd), param) in corners
            .on_edges
            .iter()
            .zip(&corners.on_boundaries)
            .zip(&corners.on_params)
        {
            if bnd & common_poles != 0 {
                out.on_edge = *edge;
                out.edge_param = *param;
                break;
            }
        }

        // UVPoints on Singular boundaries shared by the loop are always classified
        // ON_BOUNDARY
        return Ok(out);
    }

    // check input:
    if tol_uv < EFF_ZERO * 100.0 {
        tol_uv = EFF_ZERO * 100.0;
    }

    // (not upstream, #12063) an edge use whose trim lies, with every point the walk can
    // evaluate on it, in the open quadrant around the point that the walk is already in
    // (`far_quadrant`), farther than the UV tolerance from it in both coordinates, adds no
    // quadrant change and cannot be on the boundary, so it is not stepped along (the drop
    // onto its edge curve is still tried first, as before). Only the quadrant of its end
    // carries over: when the next edge use starts in another quadrant, the chord test
    // there needs the end point the walk would have reached, and the walk starts over,
    // stepping along every edge use. A face whose outer loop holds n edge uses,
    // classified at n points, stepped along n^2 trims (a gear's teeth joined onto a blank).
    let mut skip_far = true;
    'walk: loop {
        // Locals:
        let mut accum: i32 = 0; // This is the main result: 0, 4 or -4 when done.
        let mut this_quad_num: i32 = 0; // Quadrant numbers: 0-3 going CCW.
        let mut this_param = 0.0;
        // Uninitialised upstream; first written by the walk of an edge use longer than
        // SM_EFF_ZERO.
        let mut this_uv = Vec3::UNDEF;

        // Start with the end of the final Edgeuse.
        let mut last_end_edge = edge_of(b, last_eu)?;
        let mut last_end_param = {
            let ivl = b.edge(last_end_edge)?.interval;
            if eu1::orientation(b, last_eu)? == OrientType::Same {
                ivl.max()
            } else {
                ivl.min()
            }
        };
        if !b.ensure_trim_curve(k, last_eu)? {
            // stat != SM_SUCCESS || pThisUVCurve == NULL
            return Ok(UvContainment::of(PointContainment::Unknown));
        }
        let mut last_end_uv = {
            let last_trim = eu1::uv_trim_curve(b, last_eu)?
                .0
                .ok_or_else(|| null("ContainsUVPoint: edge use without UV trim curve"))?;
            // (status ignored upstream, leaving sLastEndUV undefined; the fork answers
            // SM_POC_UNKNOWN, tangency-labs/smlib 7a35f33)
            match last_trim.evaluate_point(k, last_end_param) {
                Ok(p) => p,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(UvContainment::of(PointContainment::Unknown)),
            }
        };
        let mut last_end_quad_num = calc_quad_num(uv_pt, last_end_uv);
        // whether the edge use before was not stepped along: `last_end_edge`,
        // `last_end_param` and `last_end_uv` are then not its end, only the quadrant is
        let mut stale_end = false;

        // Now start the outer loop, on Edgeuses.
        for &this_eu in &eus {
            let this_edge = edge_of(b, this_eu)?;

            // low work: see if TgtPoint is on this EdgeCurve
            // (not upstream) only where the curve's box, grown by the edge's tolerance, reaches
            // the point: the drop finds the point only within that tolerance of the curve
            // ([`curve_box_reaches`]). Upstream copies and drops onto every edge of the loop, so
            // a face of n edges classified at n points made n^2 drops.
            let on_edge_curve = {
                let edge = b.edge(this_edge)?;
                let curve = edge
                    .curve
                    .as_ref()
                    .ok_or_else(|| null("ContainsUVPoint: edge without curve"))?;
                // (not upstream, #18235) the point is on the edge within the edge's tolerance
                // read at the tolerance or a rounding of the copies past it, as the contact
                // and coincidence rules read a distance (`zone_reach_3d`); upstream's drop
                // takes only a point closer than the tolerance
                let reach = zone_reach_3d(edge.tolerance, point_3d.max_dimension());
                if curve_box_reaches(k, curve, &edge.interval, point_3d, reach) {
                    k.work_counters.add_containment_edge_drop();
                    // the drop builds the edge curve's cache at the edge's tolerance
                    // (SmTol::GetApproxTol3d(&m_crCurve) reads pEdge->GetTolerance() through the
                    // owner)
                    let mut curve = curve.clone_for_evaluation()?;
                    curve.set_owner_zone_tol_3d(Some(edge.tolerance));
                    drop_on_edge(k, &curve, &edge.interval, point_3d, reach)?
                } else {
                    None
                }
            };
            if let Some(param) = on_edge_curve {
                // TgtPoint is on EdgeCurve - set output and return
                return Ok(UvContainment::on(this_edge, param));
            }

            if skip_far && far_quadrant(k, b, this_eu, uv_pt, tol_uv) == Some(last_end_quad_num) {
                stale_end = true;
                continue;
            }

            if !b.ensure_trim_curve(k, this_eu)? {
                // we can't work
                return Ok(UvContainment::of(PointContainment::Unknown));
            }
            k.work_counters.add_loop_walk_edge_use();
            let trim = eu1::uv_trim_curve(b, this_eu)?
                .0
                .ok_or_else(|| null("ContainsUVPoint: edge use without UV trim curve"))?;

            // Grab some info about this EU and its uv curve (the edge as the creation left
            // it).
            let orient = eu1::orientation(b, this_eu)?;
            let domain = b.edge(this_edge)?.interval;
            let (mut prev_param, end_param) = if orient == OrientType::Opposite {
                (domain.max(), domain.min())
            } else {
                (domain.min(), domain.max())
            };

            // These have to do with step size:
            // (dDefaultParamStep: every step below overwrites it, so it is never used)
            let _default_param_step = domain.length() / trim.number_control_points()? as f64;
            let min_param_step = domain.length() / 1000.0;
            let max_param_step = domain.length() / 20.0;
            let curve_is_linear = trim.is_linear(k, tol_uv, false)?.linear;

            // Eval info for start point of this EU.
            let mut pt_der = [Vec3::UNDEF; 2];
            let Some((mut prev_uv, mut prev_uv_tan, mut prev_uv_tan_len)) =
                or_unknown(eval_with_tangent(k, trim, prev_param, orient, &mut pt_der))?
            else {
                return Ok(UvContainment::of(PointContainment::Unknown));
            };
            let (prev_vec, mut prev_dist) = unit_from(uv_pt, prev_uv);
            let mut prev_cos = prev_vec.dot(prev_uv_tan);

            // Note: if dPrevDist < tol, then this uv pt is on the edge.
            if prev_dist < tol_uv {
                // We should refine the point.
                let Ok(sol) = local_minimize(k, trim, &domain, uv_pt, tol_uv, prev_param)? else {
                    return Ok(UvContainment::of(PointContainment::Unknown));
                };
                if let Some(sol) = sol {
                    // since the guess was good enough - we expect the refined solution to
                    // be as good or better
                    if sol.start.solution_value <= tol_uv {
                        // return the refined answer.
                        return Ok(UvContainment::on(this_edge, sol.start.param(0)?));
                    }
                }
                // Should not arrive here... (inconsistent classification; continue)
            }

            // Calculate the initial quadrant.
            let mut prev_quad_num = calc_quad_num(uv_pt, prev_uv);

            // Check here for non-closed loops.
            let delta = prev_quad_num - last_end_quad_num;
            if delta != 0 && stale_end {
                // the chord from the end of an edge use not stepped along: start over
                skip_far = false;
                continue 'walk;
            }
            stale_end = false;

            // Check for and accumulate any change in quadrant.
            if delta != 0 {
                // First check 'on'.
                let (seg_dist, seg_param) =
                    line_point_distance(last_end_uv, prev_uv - last_end_uv, uv_pt);
                if seg_dist <= tol_uv && seg_param > -EFF_ZERO && seg_param < 1.0 + EFF_ZERO {
                    // On. Return closer end point.
                    return Ok(if seg_param <= 0.5 {
                        UvContainment::on(last_end_edge, last_end_param)
                    } else {
                        UvContainment::on(this_edge, prev_param)
                    });
                }

                if delta == 1 || delta == -3 {
                    accum += 1;
                } else if delta == -1 || delta == 3 {
                    accum -= 1;
                } else {
                    // +- 2: diagonal.  Here, we're just shooting from one point to the
                    // next, so treat it as a straight line. See whether we're heading CW
                    // or CCW around the test point: use a cross product.
                    let cross = (prev_uv - last_end_uv).cross(uv_pt - last_end_uv);
                    if cross.z > 0.0 {
                        accum += 2; // CCW
                    } else {
                        accum -= 2; // CW
                    }
                }
            } // end check for change from end of last curve

            // A flag to be used in this next loop:
            let mut did_local_solve_last_time = false;

            // Now step along this Edgeuse.
            let mut loop_count1 = 0;
            while (end_param - prev_param).abs() > EFF_ZERO {
                loop_count1 += 1;
                if loop_count1 > MAX_LOOP_COUNT {
                    // Infinite Loop.
                    return Ok(UvContainment::of(PointContainment::Unknown));
                }

                // Get the parameter for the next sample point.
                let param_step = if curve_is_linear {
                    // For straight lines, we can shoot right to the end.
                    (end_param - prev_param).abs()
                } else {
                    // When we're far from the test point, we can take bigger steps.
                    // Also increase step size if we're moving away from the test point:
                    // a fraction of the distance to the test point, from 1/4 (directly
                    // towards) through 1/2 (perpendicular) to 1 (directly away).
                    // Fraction = 1/8 cos^2  +  3/8 cos  +  1/2.
                    let frac = prev_cos * (prev_cos + 3.0) / 8.0 + 0.5;
                    let move_dist = frac * prev_dist;
                    let mut param_step = move_dist / prev_uv_tan_len;

                    if param_step < min_param_step {
                        param_step = min_param_step;
                    }
                    if param_step > max_param_step {
                        param_step = max_param_step;
                    }
                    param_step
                };

                // Got param step, set dThisParam
                if orient == OrientType::Same {
                    this_param = prev_param + param_step;
                    if this_param > end_param {
                        this_param = end_param;
                    }
                } else {
                    this_param = prev_param - param_step;
                    if this_param < end_param {
                        this_param = end_param;
                    }
                }

                // Here we have the next candidate curve parameter, for a step. Evaluate
                // the curve and get all of the state variables we need; when a better
                // value is found, come back here (upstream `goto Got_dThisParam`).
                let mut loop_count2 = 0;
                let (this_uv_tan, this_uv_tan_len, this_dist, this_cos) = loop {
                    loop_count2 += 1;
                    if loop_count2 > MAX_LOOP_COUNT {
                        // Infinite Loop2.
                        return Ok(UvContainment::of(PointContainment::Unknown));
                    }

                    let Some((uv_at, this_uv_tan, this_uv_tan_len)) =
                        or_unknown(eval_with_tangent(k, trim, this_param, orient, &mut pt_der))?
                    else {
                        return Ok(UvContainment::of(PointContainment::Unknown));
                    };
                    this_uv = uv_at;
                    let (this_vec, this_dist) = unit_from(uv_pt, this_uv);
                    let this_cos = this_vec.dot(this_uv_tan);

                    // A check for too big a step: if the direction changed by more than,
                    // say, 90 degrees. But, if the curve is linear, and it doubles back on
                    // itself (it happens), we don't have to step along, can just shoot to
                    // the end. [Fillet regression 2:237]
                    if !curve_is_linear
                        && prev_uv_tan.dot(this_uv_tan) < 0.0
                        // Cusps happen.  In case of a turnaround in a very short interval,
                        // just continue on with the next parameter value.
                        && (this_param - prev_param).abs() > min_param_step
                    {
                        this_param = (this_param + prev_param) / 2.0;
                        continue;
                    }

                    // Here we need to check whether this segment contains the test point.
                    let mut check_on_curve = false;

                    // If we do check on-curve, we will use dSegParam to find a guess
                    // parameter for LocalPointSolve.
                    let mut seg_param = 0.5; // just in case nothing else sets it...

                    // First, if the current point equals the test point:
                    if this_dist <= tol_uv {
                        check_on_curve = true;
                        seg_param = 1.0; // end of segment
                    }

                    // If the previous point was approaching and this point is receding:
                    if !check_on_curve
                        && !did_local_solve_last_time
                        && (prev_cos < -0.001 && this_cos > 0.001)
                    {
                        let (seg_dist, sp) = line_point_distance(prev_uv, this_uv - prev_uv, uv_pt);
                        seg_param = sp;

                        // Check whether we should check whether the pt is on the curve.
                        check_on_curve = seg_dist <= tol_uv;

                        // tidy up a projection exterior to the line segment
                        seg_param = seg_param.clamp(0.0, 1.0);

                        // Check whether this curve segment could possibly reach the test pt.
                        if !check_on_curve && !curve_is_linear {
                            // Extend start & end tangents to see whether they could reach
                            // as far as the test point.

                            // We know that dPrevCos < 0...
                            let chk_pt = prev_uv
                                + prev_uv_tan * prev_uv_tan_len * (this_param - prev_param).abs();
                            let (chk_pt_dist, _) =
                                line_point_distance(prev_uv, this_uv - prev_uv, chk_pt);
                            check_on_curve = chk_pt_dist >= seg_dist;

                            // ... and that dThisCos > 0.
                            if !check_on_curve {
                                // Try other end of segment.
                                let chk_pt = this_uv
                                    - this_uv_tan
                                        * this_uv_tan_len
                                        * (this_param - prev_param).abs();
                                let (chk_pt_dist, _) =
                                    line_point_distance(prev_uv, this_uv - prev_uv, chk_pt);
                                check_on_curve = chk_pt_dist >= seg_dist;
                            }
                        } // end more-detailed check for possible on-curve.
                    } // end cosine-change check, for passing the test point.

                    did_local_solve_last_time = false;

                    if check_on_curve {
                        // We have a very good guess parameter for a local solve.
                        let guess_t = prev_param + seg_param * (this_param - prev_param);

                        // Interval: between prev pt and this pt.  Loosen up a bit.
                        let mut crv_ivl = Extent1d::default();
                        crv_ivl.add_value(prev_param);
                        crv_ivl.add_value(this_param);
                        crv_ivl.expand_absolute(EFF_ZERO);

                        let Ok(sol) = local_minimize(k, trim, &crv_ivl, uv_pt, tol_uv, guess_t)?
                        else {
                            return Ok(UvContainment::of(PointContainment::Unknown));
                        };
                        if let Some(sol) = sol {
                            if sol.start.solution_value <= tol_uv {
                                return Ok(UvContainment::on(this_edge, sol.start.param(0)?));
                            }

                            // We have a local min/max to the curve: do another point at
                            // the solution value, to avoid the case where the test point
                            // is between the segment chord and the actual curve. The
                            // solution will have a cosine of zero: use that fact to avoid
                            // getting stuck.
                            let solve_t = sol.start.param(0)?;
                            if crv_ivl.contains_value(solve_t, 0.0001) {
                                this_param = solve_t;
                                did_local_solve_last_time = true;
                                continue;
                            }
                        } // end if bFoundAnswer
                    } // end LocalPointSolve check for test pt on curve

                    // Got the next sample point, find its quadrant.
                    this_quad_num = calc_quad_num(uv_pt, this_uv);
                    let delta = this_quad_num - prev_quad_num;

                    // Check for and accumulate any change in quadrant.
                    if delta == 0 {
                    } else if delta == 1 || delta == -3 {
                        accum += 1;
                    } else if delta == -1 || delta == 3 {
                        accum -= 1;
                    } else {
                        // +- 2: diagonal. Just take a smaller step; is doesn't have to be
                        // much smaller.
                        this_param = prev_param + 0.75 * (this_param - prev_param);
                        continue;
                    }
                    break (this_uv_tan, this_uv_tan_len, this_dist, this_cos);
                };

                // Update This/Prev data.
                prev_param = this_param;
                prev_uv = this_uv;
                prev_uv_tan = this_uv_tan;
                prev_uv_tan_len = this_uv_tan_len;
                prev_dist = this_dist;
                prev_cos = this_cos;
                prev_quad_num = this_quad_num;
            } // end while stepping along this EU

            // Update the last-end stuff, for checking non-closed loops.
            last_end_edge = this_edge;
            last_end_param = this_param;
            last_end_uv = this_uv;
            last_end_quad_num = this_quad_num;
        } // end loop on all EU's

        // Check the result: iAccum
        if accum == 0 {
            return Ok(UvContainment::of(PointContainment::Outside));
        } else if accum == 4 || accum == -4 {
            return Ok(inside(accum));
        }

        // It's common for uv points to have 'exactly' the same u or v value as the input
        // point.  In that case, a single bit of noise can change the quadrant
        // classification by one. So we'll allow a one-quadrant error here.
        if accum == 1 || accum == -1 {
            return Ok(UvContainment::of(PointContainment::Outside));
        } else if accum == 3 || accum == -3 || accum == 5 || accum == -5 {
            return Ok(inside(accum));
        }

        // This is an error.  The only bit-noise error should be at the start/end of the
        // loop, and it can't be off by two.
        return Ok(UvContainment::of(PointContainment::Unknown));
    }
}

/// Methods of [`WindingHull`] that need more than its own crate has.
pub trait WindingHullInGeometry8: Sized {
    fn of(k: &Kernel, b: &Brep, l: LoopId) -> Option<Self>;
}

impl WindingHullInGeometry8 for WindingHull {
    /// The hull of loop `l` of `b`, or `None` where the conditions above do not hold.
    fn of(k: &Kernel, b: &Brep, l: LoopId) -> Option<Self> {
        let lu = b.loop_(l).ok()?.loopuse?;
        let fu = b.loopuse(lu).ok()?.faceuse?;
        let f = b.faceuse(fu).ok()?.face?;
        b.face(f).ok()?.surface.as_ref()?;
        let eus = eu1::loopuse_edgeuses(b, lu).ok()?;
        let mut lo = Point2::new(f64::INFINITY, f64::INFINITY);
        let mut hi = Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for &eu in &eus {
            let (a, z) = edge_use_hull(k, b, eu)?;
            lo = Point2::new(lo.x.min(a.x), lo.y.min(a.y));
            hi = Point2::new(hi.x.max(z.x), hi.y.max(z.y));
        }
        (lo.x <= hi.x && lo.y <= hi.y).then_some(Self { lo, hi, face: f })
    }
}

/// Not upstream (#12063): the quadrant ([`calc_quad_num`] around `origin`) that holds every
/// point the walk of [`contains_uv_point`] can evaluate on edge use `eu`'s trim
/// ([`edge_use_hull`]), each farther than `tol_uv` and an evaluation's rounding (`1e-6` of
/// the box's size and of the coordinates, as [`WindingHull::excludes`]) from `origin` in
/// both `u` and `v`; `None` where the box is not so placed or not known.
///
/// Stepping along such an edge use from a walk already in that quadrant changes no
/// quadrant number and adds nothing to the winding count, and no test of the walk finds the
/// point on it: every step's point, every chord between two of them and every local solve's
/// point lies in the box, farther than `tol_uv` from `origin`, so none of the on-boundary
/// tests (`dPrevDist < tol`, a point or a chord within `tol`, a solve's distance within
/// `tol`) passes. The quadrant of its end is the box's. The trim's evaluations cannot fail
/// ([`edge_use_hull`]); what is left out is a walk's own give-up on such a trim (a local
/// solve that fails, or more than 1000 steps), where it answered unknown.
fn far_quadrant(k: &Kernel, b: &Brep, eu: EdgeuseId, origin: Point3, tol_uv: f64) -> Option<i32> {
    let (lo, hi) = edge_use_hull(k, b, eu)?;
    if !(origin.x.is_finite() && origin.y.is_finite() && tol_uv.is_finite()) {
        return None;
    }
    let margin = |lo: f64, hi: f64, x: f64| {
        tol_uv + 1e-6 * (1.0 + (hi - lo) + lo.abs().max(hi.abs()) + x.abs())
    };
    let (mu, mv) = (margin(lo.x, hi.x, origin.x), margin(lo.y, hi.y, origin.y));
    let right = lo.x > origin.x + mu;
    let left = hi.x < origin.x - mu;
    let above = lo.y > origin.y + mv;
    let below = hi.y < origin.y - mv;
    match (right, left, above, below) {
        (true, _, true, _) => Some(0),
        (_, true, true, _) => Some(1),
        (_, true, _, true) => Some(2),
        (true, _, _, true) => Some(3),
        _ => None,
    }
}

/// The UV box `(lo, hi)` of every point the walk of [`contains_uv_point`] evaluates on
/// edge use `eu`'s trim, or `None` where the conditions of [`WindingHull`] fail for it: the
/// edge's interval is longer than `SM_EFF_ZERO` (the walk steps along it), its curve is a
/// B-spline, a line or an ellipse that copies for evaluation, the use has an orientation
/// and an existing UV trim with no recorded drop failure (so `GetOrCreateUVTrimCurve`
/// builds nothing and succeeds), and that trim is a line (its points at the widened
/// interval's ends) or a B-spline that evaluates everywhere over the widened interval,
/// within the convex hull of its control points (their box).
fn edge_use_hull(k: &Kernel, b: &Brep, eu: EdgeuseId) -> Option<(Point2, Point2)> {
    use crate::curve::curve::CurveKind;
    use crate::nurbs::math::NOW;
    let mut lo = Point2::new(f64::INFINITY, f64::INFINITY);
    let mut hi = Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    let edge = b.edge(edge_of(b, eu).ok()?).ok()?;
    // the walk steps along an edge use only while its parameters are more than
    // SM_EFF_ZERO apart (its own test, computed as it computes it); one that does
    // not step carries the previous `this_uv` (undefined on the first) into the
    // next edge use's chord, a point outside the box
    if (edge.interval.max() - edge.interval.min()).abs() <= EFF_ZERO {
        return None;
    }
    let curve = edge.curve.as_ref()?;
    if !matches!(
        curve.kind(),
        CurveKind::BSpline(_) | CurveKind::Line(_) | CurveKind::Ellipse(_)
    ) {
        return None;
    }
    // the walk's copy of the curve for evaluation can only fail, for these three
    // kinds, on its nesting check: the check alone, without the copy (an
    // ellipse's copy rebuilds its NURB, for every loop of every point a face
    // classifies)
    Surface::check_curve_evaluation_copy_depth(curve, 0).ok()?;
    eu1::orientation(b, eu).ok()?;
    let failed = b
        .edgeuse(eu)
        .ok()?
        .drop_curve_fail
        .as_deref()
        .is_some_and(|f| f.outcome != crate::surface::surface::p2::DropOutcome::Dropped);
    if failed {
        return None;
    }
    let trim_curve = eu1::uv_trim_curve(b, eu).ok()?.0?;
    let trim = match trim_curve.kind() {
        CurveKind::BSpline(trim) => trim,
        CurveKind::Line(_) => {
            // a line's points over the widened interval lie between its points
            // at the widened interval's ends
            let widened = with_solve_slack(&edge.interval);
            for t in [widened.min(), widened.max()] {
                let e = trim_curve.evaluate_point(k, t).ok()?;
                if !(e.x.is_finite() && e.y.is_finite()) {
                    return None;
                }
                lo = Point2::new(lo.x.min(e.x), lo.y.min(e.y));
                hi = Point2::new(hi.x.max(e.x), hi.y.max(e.y));
            }
            return Some((lo, hi));
        }
        _ => return None,
    };
    let nurb = trim.nurb.as_ref()?;
    let p = nurb.degree();
    let cpts = nurb.cpts();
    let well_made = p >= 1
        && cpts.len() > p
        && nurb.knots().len() == cpts.len() + p + 1
        && nurb
            .knots()
            .windows(2)
            .all(|w| matches!(w, [a, b] if a <= b));
    let domain = trim.natural_interval();
    let within = edge.interval.min() >= domain.min()
        && edge.interval.max() <= domain.max()
        && in_hull_domain(nurb, &edge.interval);
    if !(well_made && within && evaluates_everywhere(nurb.knots(), p))
        || trim.is_out_of_bounds_enabled()
    {
        return None;
    }
    for c in cpts {
        if !(c.w == NOW || (c.w > 0.0 && c.w.is_finite())) {
            return None;
        }
        let e = c.to_euclid();
        if !(e.x.is_finite() && e.y.is_finite()) {
            return None;
        }
        lo = Point2::new(lo.x.min(e.x), lo.y.min(e.y));
        hi = Point2::new(hi.x.max(e.x), hi.y.max(e.y));
    }
    (lo.x <= hi.x && lo.y <= hi.y).then_some((lo, hi))
}

/// Not upstream: what a point classification of face `f` at `uv` needs to leave out an
/// inner loop's walk ([`contains_uv_point`]) that cannot answer
/// [`PointContainment::Inside`] or [`PointContainment::OnBoundary`]: the face's surface
/// point at `uv`, the walk's UV tolerance there, and that `uv` lies off the sides of the
/// surface's natural domain (where the walk reads the loop's corners and the surface's
/// poles). Each is computed as the walk computes it, on the same copy of the surface, so a
/// walk left out would have computed the same values without failing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WalkExclusion {
    face: FaceId,
    uv: Point2,
    point: Point3,
    /// The walk's UV tolerance (the face's zone tolerance mapped to UV at `uv`, at least
    /// `100 SM_EFF_ZERO`).
    tol_uv: f64,
}

impl WalkExclusion {
    /// The values at `uv` for loops of face `f` walked on `surface` (the copy the walk is
    /// given), or `None` where one of them fails or `uv` lies on a side of the natural
    /// domain: every loop is then walked.
    pub fn at(
        k: &Kernel,
        b: &Brep,
        f: FaceId,
        surface: &Surface,
        uv: Point2,
    ) -> Option<Self> {
        if !(uv.x.is_finite() && uv.y.is_finite()) {
            return None;
        }
        let zone_tol = b.face(f).ok()?.tolerance;
        let domain = surface.natural_uv_domain_with_nurb(k).ok()?;
        let point = surface.evaluate_point(k, uv).ok()?;
        let tol_uv = map_to_2d(k, zone_tol, uv, surface).ok()?;
        let finite = point.x.is_finite() && point.y.is_finite() && point.z.is_finite();
        if !(finite && tol_uv.is_finite()) || domain.point_boundaries(uv, tol_uv) != 0 {
            return None;
        }
        Some(Self {
            face: f,
            uv,
            point,
            tol_uv: tol_uv.max(EFF_ZERO * 100.0),
        })
    }

    /// Whether the walk of loop `l` of `b` (a loop of this face) from the point cannot
    /// answer [`PointContainment::Inside`] or [`PointContainment::OnBoundary`], cannot
    /// fail and cannot edit the B-rep, so a classification that only stops on those
    /// answers need not walk it.
    ///
    /// Why: the loop has a [`WindingHull`] on this face (no failure, no edit, not
    /// `Inside`; the surface steps are this value's), and the walk's other answers are
    /// not on its boundary:
    /// - On a pole side: `uv` is off every side of the natural domain.
    /// - On a trim (`dPrevDist < tol`, the chord between edge uses `<= tol`, a step's
    ///   point or a local solve's distance `<= tol`): each measures the distance from
    ///   `uv` to an evaluated trim point or a chord between two of them, all in the hull,
    ///   and `uv` lies outside it by more than the floored UV tolerance in one coordinate.
    /// - On an edge curve (the 3D drop): the drop succeeds only with a distance below the
    ///   edge's tolerance, measured from the surface point to the curve at a parameter of
    ///   the edge's interval (a line's drop clamps into it) or of that interval widened
    ///   by the solves' slack (an ellipse's, through its NURB, which clamps into its
    ///   domain), or to the undefined point a failed evaluation leaves. The surface point
    ///   lies farther than the tolerance from every edge curve's box over those
    ///   parameters ([`drop_cannot_reach`]) and from the undefined point. Edge curves of
    ///   other kinds (whose drops may answer from an analytic replacement) keep the walk.
    pub fn excludes(&self, k: &Kernel, b: &Brep, l: LoopId) -> bool {
        let Some(hull) = WindingHull::of(k, b, l) else {
            return false;
        };
        if hull.face != self.face || !hull.excludes_by(self.uv, self.tol_uv) {
            return false;
        }
        let Some(lu) = b.loop_(l).ok().and_then(|lp| lp.loopuse) else {
            return false;
        };
        let Ok(eus) = eu1::loopuse_edgeuses(b, lu) else {
            return false;
        };
        eus.iter().all(|&eu| {
            edge_of(b, eu)
                .and_then(|e| b.edge(e))
                .is_ok_and(|edge| drop_cannot_reach(edge, self.point))
        })
    }
}
