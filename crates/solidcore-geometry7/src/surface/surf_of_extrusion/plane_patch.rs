// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion::plane_patch` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::surf_of_extrusion::plane_patch::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignore_status, Result};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::math::gamma;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::TsectCurveType;

use super::p1::gen_base;

/// The coincident patch's inputs: the generator, the extrusion vector and interval,
/// the plane and its domain, and the tolerance of the special case.
pub struct PatchInputs<'a> {
    /// The generator (with the surface's out-of-bounds flag).
    pub gen: &'a Curve,
    /// The extrusion vector `E`: the surface is `C(s) + v E`.
    pub extrusion_vec: Vec3,
    /// The generator interval of the caller's domain.
    pub gen_ivl: Extent1d,
    /// Whether the generator is closed over `gen_ivl` (a range end at one end of the
    /// interval continues at the other).
    pub gen_closed: bool,
    /// The extrusion interval `V` of the caller's domain.
    pub v_ivl: Extent1d,
    /// The plane.
    pub plane: &'a Plane,
    /// The plane's domain `D`.
    pub plane_domain: Extent2d,
    /// The special case's tolerance (`min(approx, SM_EFF_ZERO_SQRT)`).
    pub tol: f64,
}

/// The coincident patch: its boundary curves, and the generator ranges it covers
/// (the solver's, extended and merged; the point solutions inside them are absorbed).
pub struct Patch {
    /// The boundary curves, typed `RegionBoundary`.
    pub curves: Vec<(Curve, TsectCurveType)>,
    /// The generator ranges covered.
    pub ranges: Vec<(f64, f64)>,
    /// The maximum normal-distance bound of the generator ranges and boundaries,
    /// plus the in-plane distance of a corner merged outside the computed region
    /// (`close_ring`) from it.
    pub deviation: f64,
}

/// The control net of a generator piece: the split's rounding (at most `2p` knot
/// insertions of three operations each, on homogeneous coordinates) and the division
/// by the weight bound each point's error. `None` for non-finite data or a
/// non-positive weight (no NaN passes the comparisons).
pub fn net_points(piece: &Curve) -> Option<Net> {
    let base = gen_base(piece).ok()?;
    let canon = base.canonical().ok()?;
    let weights_of = |i: usize| -> f64 {
        if canon.weights.is_empty() {
            1.0
        } else {
            canon.weights.get(i).copied().unwrap_or(f64::NAN)
        }
    };
    let mut max_hom = 0.0_f64;
    let mut max_w = 0.0_f64;
    for (i, p) in canon.control_points.iter().enumerate() {
        let w = weights_of(i);
        let valid = w > 0.0 && w.is_finite();
        if !valid {
            return None;
        }
        max_hom = max_hom.max(w * norm1(*p));
        max_w = max_w.max(w);
    }
    let finite = max_hom.is_finite();
    if canon.control_points.is_empty() || !finite {
        return None;
    }
    let split_ops = 6 * canon.degree + 4;
    let mut pts = Vec::new();
    let mut weights = Vec::new();
    for (i, &p) in canon.control_points.iter().enumerate() {
        let w = weights_of(i);
        pts.push((p, gamma(split_ops) * (max_hom + norm1(p) * max_w) / w));
        weights.push(w);
    }
    let weight_err = if canon.weights.is_empty() {
        0.0
    } else {
        gamma(split_ops)
    };
    Some(Net {
        pts,
        weights,
        weight_err,
        degree: canon.degree,
    })
}

/// A bound on the error of each coordinate of `evaluate_point` of the generator
/// (ARGUED, from the operation count, not certified on the implementation): the
/// point is `sum N_i w_i P_i / sum N_i w_i`, each basis value within `gamma(5p)`
/// relative (`p` levels of two differences, a division, a product and a sum, all of
/// non-negative terms), the sums of `p + 1` products within `gamma(p + 2)` more, so
/// numerator and denominator within `gamma(6p + 2)` of the positive sums and the
/// quotient within `2 gamma(6p + 3) max |P_i|` (a weighted mean of the control
/// points: the weights cancel). An analytic evaluation (a conic's) rounds less.
///
/// Only evaluations at parameters in `[lo, hi]` are bounded, so only the control
/// points they read count: those whose basis support `[T_i, T_(i+p+1)]` meets
/// `[lo, hi]` (closed, a superset of the span's `p + 1`). `[lo, hi]` is clamped to
/// `[T_0, T_last]`, not to the valid domain `[T_p, T_n]`: for a clamped knot vector
/// the two agree, but for an unclamped (periodic-style) one an evaluation outside
/// the domain reads an end span with points not counted here, an underestimate,
/// which only keeps an edge. A line
/// (evaluated analytically) or a knot vector of unexpected length counts every
/// control point. `None` for non-finite data or a non-positive weight among the
/// points counted.
pub fn gen_eval_err(gen: &Curve, lo: f64, hi: f64) -> Option<f64> {
    let canon = gen_base(gen).ok()?.canonical().ok()?;
    let p = canon.degree;
    let n = canon.control_points.len();
    let mut knots: Vec<f64> = Vec::new();
    for (&t, &mult) in canon.knots.iter().zip(&canon.knot_multiplicities) {
        knots.extend(std::iter::repeat_n(t, mult));
    }
    let local =
        !matches!(gen.kind(), CurveKind::Line(_)) && n.checked_add(p + 1) == Some(knots.len());
    // (`[lo, hi]` clamped into `[T_0, T_last]`; see the doc for unclamped knots)
    let (lo, hi) = match (knots.first(), knots.last()) {
        (Some(&t0), Some(&t1)) => (lo.min(t1).max(t0), hi.max(t0).min(t1)),
        _ => (lo, hi),
    };
    let reads = |i: usize| -> bool {
        !local
            || matches!(
                (knots.get(i), i.checked_add(p + 1).and_then(|j| knots.get(j))),
                (Some(&a), Some(&b)) if a <= hi && b >= lo
            )
    };
    let mut max_p = 0.0_f64;
    let mut any = false;
    for (i, pt) in canon.control_points.iter().enumerate() {
        if !reads(i) {
            continue;
        }
        any = true;
        let w = if canon.weights.is_empty() {
            1.0
        } else {
            canon.weights.get(i).copied().unwrap_or(f64::NAN)
        };
        let valid = w > 0.0 && w.is_finite();
        if !valid {
            return None;
        }
        max_p = max_p.max(pt.max_dimension());
    }
    let err = 2.0 * gamma(6 * p + 3) * max_p;
    (any && err.is_finite()).then_some(err)
}

/// Only a certified coincident profile bypasses transverse planar classification:
/// distinct roots of a transverse profile may sweep overlapping pieces of one line.
pub fn generator_in_plane(gen: &Curve, e: Vec3, plane: &Plane) -> bool {
    net_points(gen).is_some_and(|net| certify_in_plane(&net, e, plane))
}

/// Proves a crossing of the complete generator at sweep parameter zero. Opposite
/// endpoint signs give a root by continuity; positive weights keep its plane UV
/// coordinates in the control hull, which must fit the requested plane domain.
pub fn generator_crosses_plane(
    gen: &Curve,
    e: Vec3,
    plane: &Plane,
    domain: &Extent2d,
) -> bool {
    let Ok(base) = gen_base(gen) else {
        return false;
    };
    let Ok(canon) = base.canonical() else {
        return false;
    };
    let ivl = gen.natural_interval();
    let clamped = canon.knots.first() == Some(&ivl.min())
        && canon.knots.last() == Some(&ivl.max())
        && canon
            .knot_multiplicities
            .first()
            .is_some_and(|&m| m > canon.degree)
        && canon
            .knot_multiplicities
            .last()
            .is_some_and(|&m| m > canon.degree);
    // Full interior multiplicity can jump between opposite signs without a root.
    let continuous = ivl.min() < ivl.max()
        && canon
            .knot_multiplicities
            .get(1..canon.knot_multiplicities.len().saturating_sub(1))
            .is_some_and(|interior| interior.iter().all(|&m| m <= canon.degree));
    if !clamped || !continuous {
        return false;
    }
    let Some(net) = net_points(gen) else {
        return false;
    };
    let Some(frame) = Frame::new(plane, e, 0.0) else {
        return false;
    };
    let normal = Affine {
        d: plane.position().z_axis(),
        o: frame.o,
        c: 0.0,
    };
    let (Some(&(a, ea)), Some(&(b, eb))) = (net.pts.first(), net.pts.last()) else {
        return false;
    };
    let (fa, ra) = normal.at(a, ea);
    let (fb, rb) = normal.at(b, eb);
    if !((fa > ra && fb < -rb) || (fb > rb && fa < -ra)) {
        return false;
    }
    net.pts.iter().all(|&(p, err)| {
        [
            (frame.du, domain.min().x, domain.max().x),
            (frame.dw, domain.min().y, domain.max().y),
        ]
        .into_iter()
        .all(|(d, lo, hi)| {
            let (value, error) = Affine {
                d,
                o: frame.o,
                c: 0.0,
            }
            .at(p, err);
            value - error >= lo && value + error <= hi
        })
    })
}

/// Methods of [`Plane`] that need more than its own crate has.
pub trait PlaneInGeometry7: Sized {
    fn curve_deviation(&self, curve: &Curve) -> Option<f64>;
}

impl PlaneInGeometry7 for Plane {
    /// Bounds the distance of the whole trimmed curve to this plane using its control net.
    fn curve_deviation(&self, curve: &Curve) -> Option<f64> {
        plane_deviation(&net_points(curve)?, self)
    }
}

/// Bounds the whole output curve's distance to the bounded source extrusion.
/// Each generator witness defines one segment wholly on the source. Distance to
/// that fixed convex segment is convex, so bounds at the certified output hull's
/// vertices also bound every point in its hull, hence every curve point. Each
/// segment supplies a whole-curve bound; the smallest of those bounds is valid.
pub fn curve_source_deviation(
    curve: &Curve,
    witnesses: &[(Point3, f64)],
    e: Vec3,
    sweep: Extent1d,
) -> Option<f64> {
    let finite_point = |p: Point3| [p.x, p.y, p.z].iter().all(|x| x.is_finite());
    let e2 = e.dot(e);
    if witnesses.is_empty()
        || !finite_point(e)
        || !e2.is_finite()
        || e2 <= 0.0
        || !sweep.min().is_finite()
        || !sweep.max().is_finite()
        || sweep.min() > sweep.max()
    {
        return None;
    }
    let hull = curve.piece_hull_points(&curve.natural_interval())?;
    if hull.is_empty() {
        return None;
    }
    let mut best = f64::INFINITY;
    for &(c, gen_err) in witnesses {
        if !finite_point(c) || !gen_err.is_finite() || gen_err < 0.0 {
            return None;
        }
        let mut worst = 0.0_f64;
        for &(p, hull_err) in &hull {
            if !finite_point(p) || !hull_err.is_finite() || hull_err < 0.0 {
                return None;
            }
            let projection = (p - c).dot(e) / e2;
            if !projection.is_finite() {
                return None;
            }
            // Any computed parameter inside the segment gives a valid witness;
            // its projection error cannot invalidate the distance upper bound.
            let v = projection.max(sweep.min()).min(sweep.max());
            let q = c + v * e;
            if !finite_point(q) {
                return None;
            }
            // L1 bounds Euclidean distance. Three coordinate errors cover each
            // certified point; gamma(16) covers the affine witness, subtraction
            // and absolute-coordinate sums. Widen the assembled bound as well.
            let scale = norm1(p) + norm1(c) + v.abs() * norm1(e);
            let bound =
                (norm1(p - q) + 3.0 * (gen_err + hull_err) + gamma(16) * scale) * (1.0 + gamma(8));
            if !bound.is_finite() {
                return None;
            }
            worst = worst.max(bound);
        }
        best = best.min(worst);
    }
    best.is_finite().then_some(best)
}

/// The directrix through the generator point `p`, swept over `V` and cut to the
/// domain: the line `uv + v (eu, ew)` from `p`'s UV point (`v` measured from `p`, so
/// its precision does not depend on `|V| |E|`), over `V` cut to its chord of the box.
/// An end cut by a side is that side's point at the directrix's `mu` (`side_vertex`:
/// the side's coordinate exactly, the same point as the side segments' ends at that
/// `mu`); an uncut end is `p + v E` (the copies' end there). `on_side`: the directrix
/// lies along that side parallel to the sweep, whose coordinate it keeps exactly.
/// `Edge::Nothing` outside the domain or of no length.
pub fn directrix(
    inputs: &PatchInputs<'_>,
    frame: &Frame,
    p: Point3,
    on_side: Option<Side>,
) -> Result<Edge> {
    let plane = inputs.plane;
    let dom = inputs.plane_domain;
    let e = inputs.extrusion_vec;
    let (vmin, vmax) = (inputs.v_ivl.min(), inputs.v_ivl.max());
    let mut uv = plane.project_point_to_uv_domain(p);
    let mut r = frame.uv_err(p);
    let fix = |q: &mut Point2, rq: &mut Point2| match on_side {
        Some(Side { axis: 0, value }) => {
            q.x = value;
            rq.x = 0.0;
        }
        Some(Side { value, .. }) => {
            q.y = value;
            rq.y = 0.0;
        }
        None => {}
    };
    fix(&mut uv, &mut r);
    let finite = uv.x.is_finite() && uv.y.is_finite();
    if !finite {
        return Ok(Edge::Nothing);
    }
    let Some((dlo, lo_side, dhi, hi_side)) = chord(frame, &dom, uv) else {
        return Ok(Edge::Nothing);
    };
    let mu = frame.mu(uv);
    let mu_err = frame.mu_err(uv, r);
    // (the UV end at `v`: the sum's rounding with `uv`'s error; for `p + v E` also
    // the error of `(eu, ew)` against `E` (each within `gamma(4) |d|_1 |E|_1`, its
    // rounding or its snap to zero) and the 3D sum's rounding, over `v`)
    let along = |v: f64, free: bool| -> (Point2, Point2) {
        let q = Point2::new(uv.x + v * frame.eu, uv.y + v * frame.ew);
        let sum = |x: f64, ex: f64| gamma(2) * (x.abs() + (v * ex).abs());
        let mut rq = Point2::new(r.x + sum(uv.x, frame.eu), r.y + sum(uv.y, frame.ew));
        if free {
            let e1 = norm1(e);
            let pe = p.max_dimension() + v.abs() * e.max_dimension();
            let spread = |d: Vec3| norm1(d) * (v.abs() * gamma(4) * e1 + gamma(2) * pe);
            rq.x += spread(frame.du);
            rq.y += spread(frame.dw);
        }
        (q, rq)
    };
    let end = |v: f64, cut: Option<Side>| -> Vertex {
        match (cut, on_side) {
            (Some(side), _) => {
                let mut x = side_vertex(frame, plane, &dom, side, mu, mu_err);
                fix(&mut x.uv, &mut x.r);
                Vertex::on_plane(plane, x.uv, x.r)
            }
            (None, Some(_)) => {
                let (mut q, mut rq) = along(v, false);
                fix(&mut q, &mut rq);
                Vertex::on_plane(plane, q, rq)
            }
            (None, None) => {
                let (q, rq) = along(v, true);
                Vertex {
                    p: p + e * v,
                    uv: q,
                    r: rq,
                }
            }
        }
    };
    let (v0, cut0) = if dlo > vmin {
        (dlo, lo_side)
    } else {
        (vmin, None)
    };
    let (v1, cut1) = if dhi < vmax {
        (dhi, hi_side)
    } else {
        (vmax, None)
    };
    let spans = v0 < v1;
    if !spans {
        return Ok(Edge::Nothing);
    }
    segment(end(v0, cut0), end(v1, cut1))
}

/// A straight boundary edge between two computed vertices.
pub enum Edge {
    /// The edge.
    Line(Box<Curve>),
    /// No edge: its ends merge (`merges`).
    Nothing,
    /// An end is not finite: the patch declines.
    Unbuildable,
}

/// The segment `a`-`b` of a monotone region (whose edges are separate curves:
/// dropping one leaves a gap its length). `Nothing` when its ends merge (`merges`:
/// the gap left is one the boundary always closed to, as before this change). Every
/// other segment is an edge of the region, however small against the coordinates:
/// a real closing edge of a small region far from the origin is kept, and an edge
/// that may be rounding noise but is longer than that gap closes the boundary
/// rather than open it. `Unbuildable` for non-finite data.
pub fn segment(a: Vertex, b: Vertex) -> Result<Edge> {
    let finite = a.finite() && b.finite();
    if !finite {
        return Ok(Edge::Unbuildable);
    }
    if merges(&a, &b) {
        return Ok(Edge::Nothing);
    }
    Ok(Edge::Line(Box::new(Curve::from(
        BSplineCurve::create_line_segment(3, a.p, b.p)?,
    ))))
}

/// Pushes `edge` onto `out`; `None` when it is `Unbuildable` (the region declines).
pub fn push_edge(out: &mut Vec<Curve>, edge: Edge) -> Option<()> {
    match edge {
        Edge::Line(c) => out.push(*c),
        Edge::Nothing => {}
        Edge::Unbuildable => return None,
    }
    Some(())
}

/// The boundary of the region of ranges whose `mu` ranges overlap, on the slab's
/// cover certificate (see the module documentation), or `None` without it. The
/// value is a bound on the in-plane distance of the boundary from the computed
/// region (the slab's cut polygon): nonzero only where `close_ring` merged two
/// vertices into a box corner outside it.
pub fn slab_region(
    inputs: &PatchInputs<'_>,
    frame: &Frame,
    group: &[&RangePiece],
    out: &mut Vec<Curve>,
) -> Result<Option<f64>> {
    let dom = inputs.plane_domain;
    let plane = inputs.plane;
    let (mut alpha, mut beta) = ((f64::INFINITY, 0.0), (f64::NEG_INFINITY, 0.0));
    let (mut nu_lo, mut nu_hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for rp in group {
        if rp.alpha < alpha.0 {
            alpha = (rp.alpha, rp.alpha_err);
        }
        if rp.beta > beta.0 {
            beta = (rp.beta, rp.beta_err);
        }
        nu_lo = nu_lo.min(rp.nu_lo);
        nu_hi = nu_hi.max(rp.nu_hi);
    }
    // the domain box cut to alpha <= mu <= beta (Sutherland-Hodgman; a vertex on a
    // side of the box keeps that side's coordinate exactly), each vertex with its UV
    // error (`cut_vertex`)
    let exact = Point2::new(0.0, 0.0);
    let mut poly = vec![
        (Point2::new(dom.min().x, dom.min().y), exact),
        (Point2::new(dom.max().x, dom.min().y), exact),
        (Point2::new(dom.max().x, dom.max().y), exact),
        (Point2::new(dom.min().x, dom.max().y), exact),
    ];
    for (bound, keep_above) in [(alpha, true), (beta, false)] {
        let inside = |p: Point2| {
            let mu = frame.mu(p);
            if keep_above {
                mu >= bound.0
            } else {
                mu <= bound.0
            }
        };
        let mut next = Vec::new();
        // (each vertex with its successor, the last with the first)
        for (&p, &q) in poly.iter().zip(poly.iter().cycle().skip(1)) {
            let (pin, qin) = (inside(p.0), inside(q.0));
            if pin {
                next.push(p);
            }
            if pin != qin {
                next.push(cut_vertex(frame, p, q, bound));
            }
        }
        poly = next;
    }
    if poly.is_empty() {
        // the slab misses the domain: no coincidence over it
        return Ok(Some(0.0));
    }
    let mut ring: Vec<Vertex> = Vec::new();
    for &(uv, r) in &poly {
        let v = Vertex::on_plane(plane, uv, r);
        if !v.finite() {
            return Ok(None);
        }
        ring.push(v);
    }
    let (ring, off) = close_ring(plane, &dom, ring);
    if !off.is_finite() {
        return Ok(None);
    }
    // a slab touching the domain along a side or at a point bounds no area
    let mut area2 = 0.0;
    let mut scale = 0.0_f64;
    // (each vertex with its successor, the last with the first)
    for (p, q) in ring.iter().zip(ring.iter().cycle().skip(1)) {
        let (p, q) = (p.uv, q.uv);
        area2 += p.x * q.y - q.x * p.y;
        scale = scale.max(p.x.abs()).max(p.y.abs());
    }
    let flat = ring.len() < 3 || area2.abs() <= EFF_ZERO * scale * scale;
    if flat {
        return Ok(None);
    }
    // the cover: every nu of the polygon (its vertices bound it) within
    // [nu_hi + vmin, nu_lo + vmax], so every slice of the image covers the domain's
    let (vmin, vmax) = (inputs.v_ivl.min(), inputs.v_ivl.max());
    for v in &ring {
        let nu = frame.nu(v.uv);
        let slack =
            REL_SLACK * (nu.abs() + nu_lo.abs().max(nu_hi.abs()) + vmin.abs().max(vmax.abs()));
        let covered = nu - nu_hi >= vmin - slack && nu - nu_lo <= vmax + slack;
        if !covered {
            return Ok(None);
        }
    }
    // (each vertex with its successor, the last with the first; no neighbours merge
    // after `close_ring`, so every segment is an edge and the polygon is closed, but
    // a `Nothing` would open it: decline rather than answer an open boundary)
    for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
        match segment(a, b)? {
            Edge::Line(c) => out.push(*c),
            Edge::Nothing | Edge::Unbuildable => return Ok(None),
        }
    }
    Ok(Some(off))
}
