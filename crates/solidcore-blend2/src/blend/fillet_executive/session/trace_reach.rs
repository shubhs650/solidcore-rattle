// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A live fillet solver's trace reach: how far its base surfaces' domains are extended
//! across the filleted edge, so that the trace reaches as far as its rails can lie.
//!
//! Upstream: not in SMLib at the pinned commit. SolidCraft's fork (tangency-labs/smlib,
//! rev `68fb9162`) adds the static `sm_ExtendTraceToItsRails` (`SmFilletExecutive.cpp`)
//! in commit `a9277fd` (WR-609) and calls it for every solver before the corners'
//! vertices in commit `6e77631` (WR-610). It runs only with the opt-in
//! `Kernel::fixes.fillet_trace_reaches_rails`.
//!
//! | Rust | Upstream (fork) |
//! |------|-----------------|
//! | `extend_trace_to_its_rails` (crate) | `sm_ExtendTraceToItsRails` |
//!
//! Deviations: the variable-radius cast (`SM_CAST_PTR(SmVariableRadiusFS, pFS)`) is a
//! match on the session's concrete solver. A failed law evaluation in
//! `SmVariableRadiusFS::GetFilletRadius` is returned as its error, where the fork's `SER`
//! inside that `double` function yields its status code (1001, 1007) as the radius
//! (#21908); a station where the law's continuation gives no usable radius
//! (`RoundRefusal::LawRadiusUnusable`, solidcore's, #2706) sets no reach.
//! A failed `GetOrCreateUVTrimCurve` skips that surface's across test, as the fork
//! does, but an `Unported` one propagates. There is no recursion and no unbounded
//! loop (7 and 65 fixed samples).
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover;
use crate::blend::fillet_solver::p5::{edge_bounds_material, is_concave_edge};
use crate::blend::round_room::RoundRefusal;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ANG_TOL_RAD;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO_RAD, EFF_ZERO_SQRT, PI};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, NOW};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep::trim_extend::is_straight;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p3::get_or_create_uv_trim_curve;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

pub const OP: &str = "blend::fillet_executive::session::trace_reach::extend_trace_to_its_rails";

/// `smos_Max` of two doubles.
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min` of two doubles.
pub fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// Unit tangent of `edge_id` leaving `vertex_id`, or `None` when `edge_id` is not
/// incident on `vertex_id` or its end tangent cannot be evaluated or unitized.
fn leaving_tangent(
    k: &Kernel,
    target: &Brep,
    edge_id: EdgeId,
    vertex_id: VertexId,
) -> Result<Option<Vec3>> {
    let (start_v, end_v) = edge::start_end_vertices(target, edge_id)?;
    let at_start = if start_v == Some(vertex_id) {
        true
    } else if end_v == Some(vertex_id) {
        false
    } else {
        return Ok(None);
    };
    let raw = match edge::end_tangent(k, target, edge_id, at_start) {
        Ok(t) => t,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    let dir = if at_start { raw } else { -raw };
    match dir.unitize() {
        Ok(unit) => Ok(Some(unit)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// A line or a B-spline with its whole control polygon on a line to roundoff.
pub fn straight_side(curve: &Curve, chord: f64) -> bool {
    match curve.kind() {
        CurveKind::Line(_) => true,
        CurveKind::BSpline(spline) if chord.is_finite() && chord > 0.0 => {
            // Positive rational weights keep the entire curve in the control hull.
            let Ok(points) = spline.control_points() else {
                return false;
            };
            if !points
                .iter()
                .all(|p| p.w == NOW || (p.w.is_finite() && p.w > 0.0))
            {
                return false;
            }
            // The hull check uses differences from its first point. Allow roundoff
            // at the side's scale for the difference, unit vector, projection and norm.
            matches!(is_straight(curve, gamma(32) * chord), Ok(true))
        }
        _ => false,
    }
}

/// Smooth continuation of `cur_edge` past `far_v` across a seam vertex: an unvisited open
/// edge incident on `far_v` between the same two faces whose tangent continues `cur_edge`
/// smoothly. Returns `None` when none or more than one matches.
fn seam_continuation(
    k: &Kernel,
    target: &Brep,
    cur_edge: EdgeId,
    far_v: VertexId,
    visited: &[Option<EdgeId>],
) -> Result<Option<EdgeId>> {
    // Cosine threshold for G1 continuation across a seam vertex (~0.8 deg).
    const SEAM_COS: f64 = 1.0 - 1.0e-4;
    let cur_faces = edge::faces(target, cur_edge, None)?;
    if cur_faces.len() != 2 {
        return Ok(None);
    }
    let Some(t_back) = leaving_tangent(k, target, cur_edge, far_v)? else {
        return Ok(None);
    };
    let mut found = None;
    for cand in vertex::edges(target, far_v, None)? {
        if cand == cur_edge || visited.contains(&Some(cand)) || edge::is_closed(target, cand)? {
            continue;
        }
        let cand_faces = edge::faces(target, cand, None)?;
        if cand_faces.len() != 2
            || !cand_faces.iter().all(|f| cur_faces.contains(f))
            || !cur_faces.iter().all(|f| cand_faces.contains(f))
        {
            continue;
        }
        let Some(t_next) = leaving_tangent(k, target, cand, far_v)? else {
            continue;
        };
        if (-t_back).dot(t_next) >= SEAM_COS {
            if found.is_some() {
                return Ok(None);
            }
            found = Some(cand);
        }
    }
    Ok(found)
}

/// How far backward along `-t_fil` from `v` a curved side edge (and any smooth seam
/// continuations of it between the same two faces) reaches before its transverse distance
/// from the blended edge's tangent line exceeds `d_rail` or turns back after its first peak.
fn curved_side_back_reach(
    k: &Kernel,
    target: &Brep,
    v: VertexId,
    t_fil: Vec3,
    side: EdgeId,
    d_rail: f64,
) -> Result<f64> {
    const SAMPLES: u32 = 64;
    const MAX_HOPS: usize = 8;
    let v_pt = vertex::point(target, v)?;
    let mut cur_edge = side;
    let mut cur_v = v;
    let mut visited = [None; MAX_HOPS];
    let mut best_back = 0.0_f64;
    let mut prev_perp = 0.0_f64;
    let mut prev_back = 0.0_f64;
    let mut peak_perp = 0.0_f64;

    for hop in 0..MAX_HOPS {
        if let Some(slot) = visited.get_mut(hop) {
            *slot = Some(cur_edge);
        }
        let Some(side_curve) = edge::curve(target, cur_edge)? else {
            break;
        };
        let (Some(a), Some(b)) = edge::start_end_vertices(target, cur_edge)? else {
            break;
        };
        let (from_start, far_v) = if a == cur_v {
            (true, b)
        } else if b == cur_v {
            (false, a)
        } else {
            break;
        };
        let ivl = edge::interval(target, cur_edge)?;
        let mut stopped = false;
        for i in 1..=SAMPLES {
            k.check_cancelled(OP)?;
            let u = f64::from(i) / f64::from(SAMPLES);
            let t = if from_start {
                ivl.evaluate(u)
            } else {
                ivl.evaluate(1.0 - u)
            };
            let p = side_curve.evaluate_point(k, t)?;
            let delta = p - v_pt;
            let back = delta.dot(-t_fil);
            let perp = (delta + t_fil * back).length();
            if !back.is_finite() || !perp.is_finite() {
                stopped = true;
                break;
            }
            if perp > d_rail {
                let denom = perp - prev_perp;
                let cross_back = if denom > 0.0 {
                    prev_back + (d_rail - prev_perp) / denom * (back - prev_back)
                } else {
                    back
                };
                if cross_back > 0.0 && cross_back.is_finite() {
                    best_back = smos_max(best_back, cross_back);
                }
                stopped = true;
                break;
            }
            if perp >= peak_perp {
                peak_perp = perp;
                if back > 0.0 && back.is_finite() {
                    best_back = smos_max(best_back, back);
                }
            } else if peak_perp > 0.0 {
                stopped = true;
                break;
            }
            prev_perp = perp;
            prev_back = back;
        }
        if stopped {
            break;
        }
        let Some(next) = seam_continuation(k, target, cur_edge, far_v, &visited)? else {
            break;
        };
        cur_edge = next;
        cur_v = far_v;
    }
    Ok(best_back)
}

/// How far past an end vertex a rail can project along `edge_id` when a straight
/// side edge of one of `edge_id`'s faces leaves that vertex obliquely backward
/// (past the end of `edge_id` at an obtuse interior corner). Returns `0.0` when
/// neither end has such a side edge, or when the filleted edge is closed.
pub fn oblique_end_reach(
    k: &Kernel,
    target: &Brep,
    edge_id: EdgeId,
    edge_faces: [Option<FaceId>; 2],
    d_rail: f64,
    radius: f64,
) -> Result<f64> {
    // Side edges collinear with the reversed filleted-edge tangent (within `EFF_ZERO_RAD`,
    // 1e-4 deg) are tangent continuations handled by smooth/tangent propagation rather than
    // oblique corner intersections; cap `cot(theta)` for near-collinear numerical jitter so
    // the projection stays finite and bounded (exact down to ~0.057 deg).
    const MIN_SLOPE_SIN: f64 = 1.0e-3;
    if edge::is_closed(target, edge_id)? {
        return Ok(0.0);
    }
    let (Some(start_v), Some(end_v)) = edge::start_end_vertices(target, edge_id)? else {
        return Ok(0.0);
    };
    if start_v == end_v {
        return Ok(0.0);
    }
    let [face0, face1] = edge_faces;
    let mut max_along = 0.0_f64;
    for v in [start_v, end_v] {
        let Some(t_fil) = leaving_tangent(k, target, edge_id, v)? else {
            continue;
        };
        for side in vertex::edges(target, v, None)? {
            k.check_cancelled(OP)?;
            if side == edge_id || edge::is_closed(target, side)? {
                continue;
            }
            let shares_face = edge::is_connected_to_face(target, side, face0)?
                || edge::is_connected_to_face(target, side, face1)?;
            if !shares_face {
                continue;
            }
            let Some(t_side) = leaving_tangent(k, target, side, v)? else {
                continue;
            };
            let cos_back = t_side.dot(-t_fil);
            let sin_theta = t_side.cross(t_fil).length();
            if cos_back > 0.0 && sin_theta > EFF_ZERO_RAD {
                // The cotangent gives the run along a straight side. Curved sides
                // can turn away from their tangent, so their trims are intersected
                // as curves in the rail solve.
                let Some(side_curve) = edge::curve(target, side)? else {
                    continue;
                };
                let (Some(a), Some(b)) = edge::start_end_vertices(target, side)? else {
                    continue;
                };
                let chord = vertex::point(target, a)?.distance(vertex::point(target, b)?);
                if !straight_side(side_curve, chord) {
                    continue;
                }
                let proj = d_rail * (cos_back / smos_max(sin_theta, MIN_SLOPE_SIN));
                if proj.is_finite() {
                    max_along = smos_max(max_along, proj);
                }
            }
        }
    }
    Ok(if max_along > 0.0 {
        2.0 * max_along + radius
    } else {
        0.0
    })
}

/// How far past an end vertex a rail can project along a straight concave `edge_id` when a
/// sharp curved side edge of one of its faces (e.g. a circular bore or barrel rim) bends
/// backward past the end within `d_rail` of the blended edge's line. Returns `0.0` for
/// convex, curved, or closed filleted edges, and skips smooth tangent side edges.
pub fn curved_concave_end_reach(
    k: &Kernel,
    target: &mut Brep,
    edge_id: EdgeId,
    fil_curve: &Curve,
    edge_faces: [Option<FaceId>; 2],
    d_rail: f64,
    radius: f64,
) -> Result<f64> {
    if edge::is_closed(target, edge_id)? {
        return Ok(0.0);
    }
    let (Some(start_v), Some(end_v)) = edge::start_end_vertices(target, edge_id)? else {
        return Ok(0.0);
    };
    if start_v == end_v {
        return Ok(0.0);
    }
    let fil_chord = vertex::point(target, start_v)?.distance(vertex::point(target, end_v)?);
    if !straight_side(fil_curve, fil_chord)
        || !edge_bounds_material(target, edge_id)?
        || !is_concave_edge(k, target, edge_id)?
    {
        return Ok(0.0);
    }
    let [face0, face1] = edge_faces;
    let mut max_along = 0.0_f64;
    for v in [start_v, end_v] {
        let Some(t_fil) = leaving_tangent(k, target, edge_id, v)? else {
            continue;
        };
        for side in vertex::edges(target, v, None)? {
            k.check_cancelled(OP)?;
            if side == edge_id || edge::is_closed(target, side)? {
                continue;
            }
            let shares_face = edge::is_connected_to_face(target, side, face0)?
                || edge::is_connected_to_face(target, side, face1)?;
            if !shares_face {
                continue;
            }
            let Some(side_curve) = edge::curve(target, side)? else {
                continue;
            };
            let (Some(a), Some(b)) = edge::start_end_vertices(target, side)? else {
                continue;
            };
            let chord = vertex::point(target, a)?.distance(vertex::point(target, b)?);
            if straight_side(side_curve, chord) {
                continue;
            }
            let sharp_side = match test_manifold_tangent_rollover(k, target, side, ANG_TOL_RAD) {
                Ok((tangent, _)) => !tangent,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => false,
            };
            if sharp_side {
                let back = curved_side_back_reach(k, target, v, t_fil, side, d_rail)?;
                if back > 0.0 {
                    max_along = smos_max(max_along, back);
                }
            }
        }
    }
    Ok(if max_along > 0.0 {
        2.0 * max_along + radius
    } else {
        0.0
    })
}
