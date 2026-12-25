// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::validation::assert_valid::brep` has in this crate, besides all that the crates below have under this name.

use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};

use super::super::PointerCheck;
use super::base;
use super::brep_object;
use super::class;
use super::edge;
use super::loops;
use super::seams;
use super::shell;
use super::vertex;
use super::Cx;
use super::Rep;
use super::Test;
use crate::curve::curve::CurveKind;
use crate::error::{EntityRef, Result};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol;
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::NOW;
use crate::surface::plane::Plane;
use crate::surface::surface::SurfaceKind;
use crate::topology::brep::{p1, p2, p9};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge as tedge, vertex as tvertex, vertexuse as tvu};
use crate::topology::{Brep, EdgeId, EdgeuseId, RegionId, VertexId, VertexuseId};

use super::super::pointers::{edge_tube_reaches, vertex_ball_reaches, GROWTH_PAST_RATIO};

/// Evaluates the clamped distance from `p` to `plane` within `face_dom` (and `eval_dom`,
/// when out-of-bounds evaluation is off), returning `(dist, max_dim)` or `None` when
/// degenerate or outside `eval_dom`.
fn plane_point_gap_in_domain(
    plane: &Plane,
    face_dom: Extent2d,
    eval_dom: Option<Extent2d>,
    p: Point3,
) -> Option<(f64, f64)> {
    if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
        return None;
    }
    let uv_raw = plane.project_point_to_uv_domain(p);
    if !(uv_raw.x.is_finite() && uv_raw.y.is_finite()) {
        return None;
    }
    let uv_c = face_dom.clamp_point(uv_raw);
    if !(uv_c.x.is_finite()
        && uv_c.y.is_finite()
        && face_dom.contains_point(uv_c, 0.0)
        && eval_dom.is_none_or(|ad| ad.contains_point(uv_c, 0.0)))
    {
        return None;
    }
    let p_srf = plane.evaluate_point_fast(uv_c);
    if !(p_srf.x.is_finite() && p_srf.y.is_finite() && p_srf.z.is_finite()) {
        return None;
    }
    let d = p.distance(p_srf);
    let scale = plane.uv_scale();
    let origin_dim = plane.position().origin().max_dimension();
    let uv_step_dim = (uv_c.x * scale.x).abs().max((uv_c.y * scale.y).abs());
    let max_dim = p
        .max_dimension()
        .max(p_srf.max_dimension())
        .max(origin_dim)
        .max(uv_step_dim);
    if !(d.is_finite() && max_dim.is_finite()) {
        return None;
    }
    Some((d, max_dim))
}

/// Checks that `plane` has finite, non-degenerate UV scales before projecting into its
/// analytic UV coordinates.
fn plane_has_valid_scale(plane: &Plane) -> bool {
    let scale = plane.uv_scale();
    scale.x.is_finite()
        && scale.y.is_finite()
        && scale.x.abs() > EFF_ZERO
        && scale.y.abs() > EFF_ZERO
}

/// Attempts to certify a single-point vertex-face gap `<= limit` on a planar face (via
/// exact clamped projection) or a procedural surface (via its certified B-spline net)
/// without mutating `b` or invoking a general surface drop-point solve.
pub fn try_certify_vertex_face_gap(
    k: &Kernel,
    b: &Brep,
    f: crate::topology::FaceId,
    v: VertexId,
    vu: VertexuseId,
    eu_hint: Option<EdgeuseId>,
    limit: f64,
    net_gaps: &mut super::NetGapCache,
) -> Result<Option<f64>> {
    if !(limit.is_finite() && limit >= 0.0) {
        return Ok(None);
    }
    if b.vertexuse(vu)?.vertex_face_gap.is_init() {
        return Ok(None);
    }
    // Never certify read-only when any sibling vertexuse of `v` on face `f` already carries
    // a cached `vertex_face_gap`: in the reference path, computing an uncached sibling
    // overwrites every sibling on `(v, f)`, so falling back preserves exact parity.
    for &sib in &b.vertex(v)?.vertexuses {
        if sib != vu
            && tvu::faceuse(b, sib)?.and_then(|fu| b.faceuse(fu).ok().and_then(|r| r.face))
                == Some(f)
            && b.vertexuse(sib)?.vertex_face_gap.is_init()
        {
            return Ok(None);
        }
    }
    if let Some(&upper) = net_gaps.certified_vertex_face.get(&vu) {
        if upper <= limit {
            return Ok(Some(upper));
        }
    }
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    if let SurfaceKind::Plane(plane) = surface.kind() {
        if !plane_has_valid_scale(plane) {
            return Ok(None);
        }
        let face_dom = b.face(f)?.uv_domain;
        let eval_dom = plane.evaluation_domain();
        let v_pt = b.vertex(v)?.point;
        let Some((d, max_dim)) = plane_point_gap_in_domain(plane, face_dom, eval_dom, v_pt) else {
            return Ok(None);
        };
        let margin = 16.0 * f64::EPSILON * (1.0 + max_dim);
        let upper = d + margin;
        if !(upper.is_finite() && upper <= limit) {
            return Ok(None);
        }
        net_gaps
            .certified_vertex_face
            .entry(vu)
            .and_modify(|u| *u = u.min(upper))
            .or_insert(upper);
        return Ok(Some(upper));
    }
    let Some(bound) = crate::heal::gap::certified_net_bound(k, surface) else {
        return Ok(None);
    };
    if bound > limit {
        return Ok(None);
    }
    let v_pt = b.vertex(v)?.point;
    let mut witnesses = Vec::new();
    let vu_uv = b.vertexuse(vu)?.uv_point;
    if vu_uv.x.is_finite() && vu_uv.y.is_finite() {
        witnesses.push(vu_uv);
    }
    let eu_opt = match eu_hint {
        Some(eu) => Some(eu),
        None => tvu::edgeuse(b, vu)?,
    };
    if let Some(eu) = eu_opt {
        if let (Some(e), Some(trim)) = (eu1::edge(b, eu)?, b.edgeuse(eu)?.uv_trim_curve.as_ref()) {
            let ivl = b.edge(e)?.interval;
            for t in [ivl.min(), ivl.max()] {
                if trim.natural_interval().contains_value(t, EFF_ZERO) {
                    if let Some(p) = crate::error::ignored(trim.evaluate_point(k, t))? {
                        witnesses.push(crate::geom::vector2d::Point2::new(p.x, p.y));
                    }
                }
            }
        }
    }
    let Some(upper) =
        crate::heal::gap::certified_pt_srf_upper_bound(k, surface, v_pt, &witnesses, bound, limit)?
    else {
        return Ok(None);
    };
    net_gaps
        .certified_vertex_face
        .entry(vu)
        .and_modify(|u| *u = u.min(upper))
        .or_insert(upper);
    Ok(Some(upper))
}

/// Certifies an upper bound `<= limit` for an edge-face gap on a planar face via affine
/// endpoint convexity (`Line`) or positive-weight B-spline control-polygon convexity
/// (`BSpline`/`Ellipse`/`Parabola`/`Hyperbola`), returning `None` to fall back to the
/// general gap sampler.
fn try_certify_plane_edge_face_gap(
    plane: &Plane,
    surf_dom: Extent2d,
    curve: &crate::curve::curve::Curve,
    interval: crate::geom::extent1d::Extent1d,
    limit: f64,
) -> Option<f64> {
    const SQRT3_UPPER: f64 = 1.732_050_807_568_877_4;

    if !(limit.is_finite() && limit >= 0.0 && plane_has_valid_scale(plane)) {
        return None;
    }
    let (t0, t1) = (interval.min(), interval.max());
    if !(t0.is_finite() && t1.is_finite() && t0 < t1) {
        return None;
    }
    let eval_dom = plane.evaluation_domain();
    match curve.kind() {
        CurveKind::Line(line) => {
            if !(line.base().is_out_of_bounds_enabled()
                || (line.natural_interval().contains_value(t0, 0.0)
                    && line.natural_interval().contains_value(t1, 0.0)))
            {
                return None;
            }
            let (d0, m0) =
                plane_point_gap_in_domain(plane, surf_dom, eval_dom, line.evaluate_point(t0))?;
            let (d1, m1) =
                plane_point_gap_in_domain(plane, surf_dom, eval_dom, line.evaluate_point(t1))?;
            let line_err = line.point_error(t0)?.max(line.point_error(t1)?)
                * SQRT3_UPPER
                * (1.0 + 32.0 * f64::EPSILON);
            let upper = d0.max(d1) + line_err + 32.0 * f64::EPSILON * (1.0 + m0.max(m1));
            (upper.is_finite() && upper <= limit).then_some(upper)
        }
        CurveKind::BSpline(_)
        | CurveKind::Ellipse(_)
        | CurveKind::Parabola(_)
        | CurveKind::Hyperbola(_) => {
            let bs = match curve.kind() {
                CurveKind::BSpline(c) => c,
                CurveKind::Ellipse(c) => c.base(),
                CurveKind::Parabola(c) => c.base(),
                CurveKind::Hyperbola(c) => c.base(),
                _ => return None,
            };
            let nurb = bs.nurb.as_ref()?;
            let cpts = nurb.cpts();
            let knots = nurb.knots();
            let p = nurb.degree();
            let expected_knots = cpts.len().checked_add(p)?.checked_add(1)?;
            if cpts.is_empty() || cpts.len() <= p || knots.len() != expected_knots {
                return None;
            }
            if !knots
                .windows(2)
                .all(|w| matches!(w, [a, b] if a.is_finite() && b.is_finite() && a <= b))
            {
                return None;
            }
            let &k_lo = knots.get(p)?;
            let &k_hi = knots.get(cpts.len())?;
            if !(k_lo < k_hi && k_lo <= t0 && t1 <= k_hi) {
                return None;
            }
            let mut d_max = 0.0f64;
            let mut max_dim = 0.0f64;
            for cp in cpts {
                if !(cp.w == NOW || (cp.w.is_finite() && cp.w > 0.0)) {
                    return None;
                }
                let (d, m) = plane_point_gap_in_domain(plane, surf_dom, eval_dom, cp.to_euclid())?;
                d_max = d_max.max(d);
                max_dim = max_dim.max(m);
            }
            let upper = d_max + 64.0 * f64::EPSILON * (1.0 + max_dim);
            (upper.is_finite() && upper <= limit).then_some(upper)
        }
        _ => None,
    }
}

/// Net-accelerated sampled upper bound for an edge-face gap check against `limit`: bounds
/// planar faces via exact affine/convex-hull plane projection or bounds each of the 20
/// sample parameters of `GapFunction::crv_srf` via a procedural face's certified B-spline
/// net `N` (`|C(u_i) - N(uv_i)| + bound <= limit`) without evaluating exact `S`.
///
/// For procedural faces this is a sampled measurement matching `max_edge_face_gap`'s sample
/// set, NOT a full-span edge-to-face certificate (`docs/validity-and-tolerances.md` §10).
pub fn try_bound_sampled_edge_face_gap_on_net(
    k: &Kernel,
    b: &Brep,
    f: crate::topology::FaceId,
    e: EdgeId,
    eu: EdgeuseId,
    mate: Option<EdgeuseId>,
    limit: f64,
    net_gaps: &mut super::NetGapCache,
) -> Result<Option<f64>> {
    if !(limit.is_finite() && limit >= 0.0) {
        return Ok(None);
    }
    if let Some(&upper) = net_gaps.sampled_edge_face.get(&eu) {
        if upper <= limit {
            return Ok(Some(upper));
        }
    }
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    if let SurfaceKind::Plane(plane) = surface.kind() {
        let edge = b.edge(e)?;
        let Some(curve) = edge.curve.as_ref() else {
            return Ok(None);
        };
        let Some(upper) = try_certify_plane_edge_face_gap(
            plane,
            plane.natural_uv_domain_without_keeping(),
            curve,
            edge.interval,
            limit,
        ) else {
            return Ok(None);
        };
        net_gaps
            .sampled_edge_face
            .entry(eu)
            .and_modify(|u| *u = u.min(upper))
            .or_insert(upper);
        if let Some(m) = mate {
            net_gaps
                .sampled_edge_face
                .entry(m)
                .and_modify(|u| *u = u.min(upper))
                .or_insert(upper);
        }
        return Ok(Some(upper));
    }
    let Some(bound) = crate::heal::gap::certified_net_bound(k, surface) else {
        return Ok(None);
    };
    if bound > limit {
        return Ok(None);
    }
    let edge = b.edge(e)?;
    let interval = edge.interval;
    if interval.min() == interval.max() {
        return Ok(None);
    }
    let Some(curve) = edge.curve.as_ref() else {
        return Ok(None);
    };
    let uv_trim = match b.edgeuse(eu)?.uv_trim_curve.as_ref() {
        Some(t) => Some(t),
        None => match mate {
            Some(m) => b.edgeuse(m)?.uv_trim_curve.as_ref(),
            None => None,
        },
    };
    let xsect_tol = tol::context_xsect_tol_3d(k, None, tol::SmallTopoType::NormalSize);
    let mut gf = crate::heal::gap::GapFunction::crv_srf(xsect_tol, curve, &interval, surface, 20);
    let Some(upper) = gf.sampled_crv_srf_upper_bound_on_net(k, uv_trim, bound, limit)? else {
        return Ok(None);
    };
    net_gaps
        .sampled_edge_face
        .entry(eu)
        .and_modify(|u| *u = u.min(upper))
        .or_insert(upper);
    if let Some(m) = mate {
        net_gaps
            .sampled_edge_face
            .entry(m)
            .and_modify(|u| *u = u.min(upper))
            .or_insert(upper);
    }
    Ok(Some(upper))
}
