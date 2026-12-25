// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The intersection of two exact surfaces over their parameter domains, as the pieces of
//! each exact curve inside both domains with their UV curves.
//!
//! Not upstream. An analytic special case of [`Surface::global_surface_intersect`] (a
//! sphere or cone with a plane, two spheres, ...) gives its exact line or conic made from
//! the analytic surfaces' numbers, clipped at most to an analytic domain, and no UV curves
//! (upstream's `AssociateOutputs`). Upstream's offset never meets them there: it intersects
//! fitted B-spline extensions, whose marched curves are bounded by the domains and carry UV
//! curves. A surface extended exactly keeps its analytic kind, so the special case answers,
//! and a curve may run across the other surface's seam or past its domain.
//! [`SurfaceIntersection::clip_exact_curves`] gives such a curve as the marched intersection
//! gives its boundary curves (`AddBoundaryCurve`): dropped and trimmed onto each surface over
//! its domain (the drop trace, which breaks the curve at the domain's boundaries and seams),
//! each overlap of the two surfaces' pieces one piece of the exact curve with its two UV
//! curves. A closed curve that crosses a seam or a domain boundary is first turned to start
//! at a crossing, so that its pieces end only at crossings and each is given once.
//!
//! What is checked, and how: each piece's control points are on both analytic surfaces to
//! the rounding of evaluating their implicit equations ([`curve_lies_on`]; not covering the
//! rounding of the knot insertion or the trim that made the piece). Each UV curve, as
//! stored after the trims, is lifted onto its surface's net (every analytic surface is its
//! net, and the drop gives UV curves in the net's parameters) and the distance of the lift
//! from the piece at the same parameter is enclosed in rounded intervals over the whole
//! piece ([`certified_lift`]): accepted when the enclosure is within the tolerance, which
//! is then the piece's deviation. Anything else is refused with its typed error.
//!
//! Deviations: none (no upstream counterpart). No recursion.
use crate::methods::*;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_piece, partials_hull, NurbsCurve,
};
use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::offset_box::{
    offset_crossed_knot_jumps, offset_partials_over_parts,
};
use crate::blend::fillet_section::series::{v_add, v_hull, v_scale, v_sub, V3, VZ};
use crate::blend::fillet_section::station::knot;
use crate::blend::fillet_section::station::span;
use crate::blend::fillet_section::station::Nurbs;
use crate::blend::fillet_section::station::Partials;
use crate::curve::ellipse::EllipseOptions;
use crate::error::blend::{BlendFailure, SectionProof};
use crate::error::nurbs::{BSplineFailure, NurbsFailure};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::ScaledZero as _;
use crate::math::{Point2, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{NOW, NOZ};
use crate::surface::implicit::curve_lies_on;
use crate::surface::implicit::Implicit;
use crate::surface::surface::p4::NoObject;
use std::borrow::Cow;

/// The operation [`SurfaceIntersection::clip_exact_curves`] names in its errors.
pub const OP: &str = "surface::surface::SurfaceIntersection::clip_exact_curves";

/// How many rounds [`common_trim_interval`] snaps the interval in before it is refused.
pub const TRIM_SNAP_ROUNDS: usize = 4;

/// Whether both ends are within the knot snap range of `ivl`.
pub fn within_trim_snap(trimmed: Extent1d, ivl: Extent1d) -> bool {
    let near = |a: f64, b: f64| (a - b).abs() < 100.0 * b.scaled_zero();
    near(trimmed.min(), ivl.min()) && near(trimmed.max(), ivl.max())
}

/// The deepest a part of [`certified_lift`] is halved before the lift is refused.
pub const LIFT_MAX_DEPTH: usize = 52;

/// The most parts [`certified_lift`] encloses before the lift is refused.
pub const LIFT_MAX_PARTS: usize = 1 << 16;

/// The refusal of a lift [`certified_lift`] cannot bound within the tolerance.
pub const fn lift_not_certified() -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason: "a UV curve's lift is not certified within the tolerance of its 3D curve",
    }
}

/// The refusal of a lift proved strictly farther than `tol` from its 3D curve.
pub const fn lift_too_far() -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason: "a UV curve's lift is farther than the tolerance from its 3D curve",
    }
}

/// The refusal of a surface whose B-spline net is only an approximation of its definition.
pub const APPROXIMATE_NET_REASON: &str =
    "a UV curve on a surface whose NURBS net is an approximation";

pub const IZ: Ivl = Ivl::new(0.0, 0.0);

/// A part's enclosure ([`certified_lift`]): the bound on the lift's distance over the part,
/// and a proved lower bound on it at the part's middle.
pub struct LiftPart {
    pub bound: f64,
    pub at_middle: f64,
}

/// Whether the parts of one direction of a box ([`net_parts`]) are on one piece of the
/// net: one part, or a point on a knot line given with the spans on both sides (the net
/// restricted to the line is the same function from either side).
fn one_piece(parts: &[(f64, f64, usize)]) -> bool {
    parts.len() == 1 || parts.iter().all(|&(a, b, _)| a == b)
}

/// The parts of `x` (one direction of a box) between the inner knots of `knots` (degree
/// `p`, `n` control points) strictly inside it, each with the span whose polynomial is the
/// net on it ([`span`]: past the knots' range, the end span continued). A point on an
/// inner knot is given twice, with the span on each side.
///
/// # Errors
///
/// [`SolidError::Unsupported`] for an `x` that is not an interval (a NaN end), or one
/// across an inner knot where the net is not continuous (a multiplicity above `p`).
fn net_parts(knots: &[f64], p: usize, n: usize, x: Ivl) -> Result<Vec<(f64, f64, usize)>> {
    // a NaN end fails it too
    let is_interval = x.lo <= x.hi;
    if !is_interval {
        return Err(lift_not_certified());
    }
    let (first, last) = (knot(knots, p as isize), knot(knots, n as isize));
    let inner = |y: f64| y > first && y < last;
    if x.lo == x.hi && inner(x.lo) && knots.contains(&x.lo) {
        let after = span(knots, p, n, x.lo);
        let mut before = after.checked_sub(1).ok_or_else(lift_not_certified)?;
        while before > p && knot(knots, before as isize) >= knot(knots, before as isize + 1) {
            before -= 1;
        }
        return Ok(vec![(x.lo, x.hi, before), (x.lo, x.hi, after)]);
    }
    let mut at = vec![x.lo];
    for &y in knots {
        if inner(y) && y > x.lo && y < x.hi && at.last().is_none_or(|&l| l < y) {
            if knots.iter().filter(|&&z| z == y).count() > p {
                return Err(SolidError::Unsupported {
                    operation: OP,
                    reason: "a UV curve across a knot line where its surface's net is not \
                             continuous",
                });
            }
            at.push(y);
        }
    }
    at.push(x.hi);
    Ok(at
        .windows(2)
        .filter_map(|w| match *w {
            [a, b] => Some((a, b, span(knots, p, n, 0.5 * (a + b)))),
            _ => None,
        })
        .collect())
}

/// The net's partials to total order `lk` over every part of the box `pu` x `pv`
/// ([`net_parts`]), each on its own piece ([`nurbs_partials_over_piece`]), hulled
/// ([`partials_hull`]).
///
/// # Errors
///
/// Those of [`nurbs_partials_over_piece`]; a port invariant for a box without parts.
fn net_partials(
    net: &Nurbs,
    pu: &[(f64, f64, usize)],
    pv: &[(f64, f64, usize)],
    lk: usize,
) -> Result<Partials<Ivl>> {
    let mut out: Option<Partials<Ivl>> = None;
    for &(ua, ub, ku) in pu {
        for &(va, vb, kv) in pv {
            let p = nurbs_partials_over_piece(net, ku, kv, ua, ub, va, vb, lk)?;
            out = Some(match out {
                None => p,
                Some(h) => partials_hull(h, &p, lk),
            });
        }
    }
    out.ok_or_else(|| SolidError::port_invariant(OP, "a box of a UV curve without parts"))
}

/// Whether `e` is [`Nurbs::of`]'s refusal of a surface's net: no NURB
/// ([`BSplineFailure::NoNurbsForm`]), a degree below one or a weight not positive
/// ([`BlendFailure::SectionUnsupported`]), or knots and a net that do not agree
/// ([`BlendFailure::Defect`]). Its other errors (an invalid knot vector) are not.
pub fn is_net_refused(e: &SolidError) -> bool {
    matches!(
        e.blend_failure(),
        Some(BlendFailure::SectionUnsupported(_) | BlendFailure::Defect { .. })
    ) || matches!(
        e.nurbs_failure(),
        Some(NurbsFailure::BSpline(BSplineFailure::NoNurbsForm))
    )
}

/// Whether `e` is the certificate's refusal of a wide box: a face's weights not proved
/// positive over it ([`SectionProof::FaceWeightPositive`], from the piece enclosures of
/// [`nurbs_partials_over_piece`] and the offset box's). Their other errors are not.
fn is_weight_not_proved(e: &SolidError) -> bool {
    matches!(
        e.blend_failure(),
        Some(BlendFailure::SectionNotProved(
            SectionProof::FaceWeightPositive
        ))
    )
}

/// Converts only `nurbs_partials_over_piece`'s wide-box non-positive-weight refusal into
/// `Ok(None)` so the caller subdivides the span; all other errors (`PortInvariant`,
/// `Unsupported`, `SpanOutsideNet`, `Cancelled`, `Unported`) propagate untouched.
pub fn partials_or_subdivide(r: Result<Partials<Ivl>>) -> Result<Option<Partials<Ivl>>> {
    match r {
        Ok(p) => Ok(Some(p)),
        Err(e) if is_weight_not_proved(&e) => Ok(None),
        Err(e) => Err(e),
    }
}

/// An upper bound on the length of every vector in `v`, rounded up (infinite or NaN for an
/// undefined enclosure, which no tolerance passes).
fn norm_above(v: V3<Ivl>) -> f64 {
    let m = |x: Ivl| Ivl::from(x.mag());
    let (x, y, z) = (m(v.x), m(v.y), m(v.z));
    (x * x + y * y + z * z).sqrt().hi
}

/// A lower bound on the length of every vector in `v`, rounded down (0 where it holds 0).
fn norm_below(v: V3<Ivl>) -> f64 {
    let m = |x: Ivl| Ivl::from(x.mig());
    let (x, y, z) = (m(v.x), m(v.y), m(v.z));
    let s = x * x + y * y + z * z;
    if s.lo.is_nan() {
        return 0.0;
    }
    s.sqrt().lo
}

pub fn clamp_ivl(x: Ivl, lo: f64, hi: f64) -> Ivl {
    if x.lo.is_nan() || x.hi.is_nan() {
        return Ivl::whole();
    }
    Ivl::new(cmax(cmin(x.lo, hi), lo), cmax(cmin(x.hi, hi), lo))
}

pub fn ivl_inside(x: Ivl, lo: f64, hi: f64) -> bool {
    x.lo >= lo && x.hi <= hi
}

fn ivl_disjoint(x: Ivl, lo: f64, hi: f64) -> bool {
    x.hi < lo || x.lo > hi
}

/// Keep the surface evaluator's full knot vectors. [`Nurbs::of`] checks
/// the control net and weights but its distinct-knot query groups nearby
/// parameters. That can discard an entire span and its derivative.
pub fn exact_nurbs_surface_data(bs: &BSplineSurface) -> Result<Nurbs> {
    let mut net = Nurbs::of(bs)?;
    let raw = bs.gw_nurb().ok_or_else(|| {
        SolidError::port_invariant(OP, "a surface that supplied its control net has no NURB")
    })?;
    if raw.u_knots().len() != net.u.len() || raw.v_knots().len() != net.v.len() {
        return Err(SolidError::port_invariant(
            OP,
            "a surface's full knot count differs from the sum of its multiplicities",
        ));
    }
    net.u = raw.u_knots().to_vec();
    net.v = raw.v_knots().to_vec();
    Ok(net)
}

/// Builds a [`NurbsCurve`] directly from `bs.gw_nurb()`'s raw homogeneous `CPoint`s
/// (along with its natural domain, whether out-of-bounds clamping applies, and its 2D
/// control-polygon bounding box on `natural_interval()`), avoiding `control_polygon()`'s
/// `(wx / w) * w` rational round-trip rounding loss.
pub fn exact_nurbs_curve_data(
    bs: &BSplineCurve,
    is_2d: bool,
) -> Result<(NurbsCurve, Extent1d, bool, Point2, Point2)> {
    let bad = || SolidError::Unsupported {
        operation: OP,
        reason: "a B-spline curve without a valid positive-weight NURBS net",
    };
    let nurb = bs.gw_nurb().ok_or_else(bad)?;
    let p = nurb.degree();
    let cpts = nurb.cpts();
    let n = cpts.len();
    let u = nurb.knots().to_vec();
    if p < 1 || n <= p || u.len() != n.checked_add(p + 1).ok_or_else(bad)? {
        return Err(bad());
    }
    if u.iter().any(|k| !k.is_finite()) {
        return Err(bad());
    }
    for (&a, &b) in u.iter().zip(u.iter().skip(1)) {
        if b < a {
            return Err(bad());
        }
    }
    let u0 = *u.get(p).ok_or_else(bad)?;
    let um = *u.get(n).ok_or_else(bad)?;
    if u0 >= um {
        return Err(bad());
    }

    let rational = nurb.is_rational();
    let mut pw = Vec::new();
    let (mut u_min, mut u_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut v_min, mut v_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for cp in cpts {
        if (cp.w != NOW) != rational {
            return Err(bad());
        }
        let w = if rational { cp.w } else { 1.0 };
        let z = if is_2d || cp.z == NOZ { 0.0 } else { cp.z };
        if !(w.is_finite() && w > 0.0 && cp.x.is_finite() && cp.y.is_finite() && z.is_finite()) {
            return Err(bad());
        }
        // Division by one is exact. Preserve a coordinate on a periodic seam when
        // a record stores a polynomial trim with explicit unit weights.
        let (ux, vy) = if w == 1.0 {
            (Ivl::from(cp.x), Ivl::from(cp.y))
        } else {
            (
                Ivl::from(cp.x) / Ivl::from(w),
                Ivl::from(cp.y) / Ivl::from(w),
            )
        };
        if !(ux.lo.is_finite() && ux.hi.is_finite() && vy.lo.is_finite() && vy.hi.is_finite()) {
            return Err(bad());
        }
        u_min = u_min.min(ux.lo);
        u_max = u_max.max(ux.hi);
        v_min = v_min.min(vy.lo);
        v_max = v_max.max(vy.hi);
        pw.extend_from_slice(&[cp.x, cp.y, z, w]);
    }
    if !(u_min <= u_max && v_min <= v_max) {
        return Err(bad());
    }
    Ok((
        NurbsCurve { p, n, u, pw },
        bs.natural_interval(),
        !bs.is_out_of_bounds_enabled(),
        Point2::new(u_min, v_min),
        Point2::new(u_max, v_max),
    ))
}

fn scale_exact_zero(v: V3<Ivl>, s: Ivl) -> V3<Ivl> {
    if s.lo.is_finite() && s.hi.is_finite() {
        let comp = |c: Ivl| {
            if c.lo == 0.0 && c.hi == 0.0 {
                IZ
            } else {
                c * s
            }
        };
        V3 {
            x: comp(v.x),
            y: comp(v.y),
            z: comp(v.z),
        }
    } else {
        v_scale(v, s)
    }
}

fn add_exact_zero(a: V3<Ivl>, b: V3<Ivl>) -> V3<Ivl> {
    let comp = |ac: Ivl, bc: Ivl| {
        if bc.lo == 0.0 && bc.hi == 0.0 {
            ac
        } else if ac.lo == 0.0 && ac.hi == 0.0 {
            bc
        } else {
            ac + bc
        }
    };
    V3 {
        x: comp(a.x, b.x),
        y: comp(a.y, b.y),
        z: comp(a.z, b.z),
    }
}

pub enum LineStepMode {
    Unbounded {
        inside_out: bool,
    },
    ZeroLength,
    Bounded {
        n_min: f64,
        n_max: f64,
        n_len: Ivl,
        a_min: f64,
        a_len: Ivl,
        inside_out: bool,
    },
}

pub struct LineEval {
    pub p0: V3<Ivl>,
    pub dir: V3<Ivl>,
    pub scale: Ivl,
    pub d1: V3<Ivl>,
    pub mode: LineStepMode,
}

impl LineEval {
    pub fn of(l: &crate::curve::line::Line, is_2d: bool) -> Result<Self> {
        let bad = || SolidError::Unsupported {
            operation: OP,
            reason: "a line curve with non-finite or degenerate parameterization",
        };
        let pt = l.line_point();
        let v = l.line_vector();
        let sc = l.line_scale();
        let pz = if is_2d || pt.z == NOZ { 0.0 } else { pt.z };
        let vz = if is_2d || v.z == NOZ { 0.0 } else { v.z };
        if !(pt.x.is_finite()
            && pt.y.is_finite()
            && pz.is_finite()
            && v.x.is_finite()
            && v.y.is_finite()
            && vz.is_finite()
            && sc.is_finite())
        {
            return Err(bad());
        }
        let p0 = V3 {
            x: Ivl::from(pt.x),
            y: Ivl::from(pt.y),
            z: Ivl::from(pz),
        };
        let dir = V3 {
            x: Ivl::from(v.x),
            y: Ivl::from(v.y),
            z: Ivl::from(vz),
        };
        let scale = Ivl::from(sc);
        let (mode, dstep_dt) = if l.is_bounded() {
            let nurb_ivl = l.natural_interval();
            if !(nurb_ivl.min().is_finite() && nurb_ivl.max().is_finite()) {
                return Err(bad());
            }
            if crate::geom::tol::is_zero(nurb_ivl.length()) {
                (LineStepMode::ZeroLength, Ivl::from(1.0))
            } else {
                let n_len = Ivl::from(nurb_ivl.max()) - Ivl::from(nurb_ivl.min());
                if !n_len.is_positive() {
                    return Err(bad());
                }
                let anal_ivl = l.step_interval();
                if !(anal_ivl.min().is_finite() && anal_ivl.max().is_finite()) {
                    return Err(bad());
                }
                let a_len = Ivl::from(anal_ivl.max()) - Ivl::from(anal_ivl.min());
                let rate = a_len / n_len;
                if !(rate.lo.is_finite() && rate.hi.is_finite()) {
                    return Err(bad());
                }
                let deriv = if l.inside_out() { IZ - rate } else { rate };
                (
                    LineStepMode::Bounded {
                        n_min: nurb_ivl.min(),
                        n_max: nurb_ivl.max(),
                        n_len,
                        a_min: anal_ivl.min(),
                        a_len,
                        inside_out: l.inside_out(),
                    },
                    deriv,
                )
            }
        } else {
            let inside_out = l.inside_out();
            (
                LineStepMode::Unbounded { inside_out },
                Ivl::from(if inside_out { -1.0 } else { 1.0 }),
            )
        };
        let d1 = scale_exact_zero(dir, dstep_dt * scale);
        Ok(Self {
            p0,
            dir,
            scale,
            d1,
            mode,
        })
    }

    pub fn eval_point(&self, t: Ivl) -> V3<Ivl> {
        let step = match self.mode {
            LineStepMode::Unbounded { inside_out } => {
                if inside_out {
                    IZ - t
                } else {
                    t
                }
            }
            LineStepMode::ZeroLength => t,
            LineStepMode::Bounded {
                n_min,
                n_max,
                n_len,
                a_min,
                a_len,
                inside_out,
            } => {
                let num = if inside_out {
                    Ivl::from(n_max) - t
                } else {
                    t - Ivl::from(n_min)
                };
                Ivl::from(a_min) + (num / n_len) * a_len
            }
        };
        add_exact_zero(self.p0, scale_exact_zero(self.dir, step * self.scale))
    }
}

#[derive(Clone, Copy)]
pub enum NurbsOobMode {
    /// `BSplineSurface::evaluate_point` evaluates end knot spans past `dom` without clamping.
    ExtrapolateEndSpans,
    /// `Cone::evaluate_point` wraps its sweep coordinate via `polar` outside `dom`, while its
    /// linear generator coordinate extrapolates when `linear_oob` and clamps otherwise.
    Cone { swap_uv: bool, linear_oob: bool },
}

#[derive(Clone, Copy)]
pub struct OffsetDomCfg {
    pub allow_ext: bool,
    pub periodic: [bool; 2],
    pub singularities: u32,
}

pub struct CurveSpanEval {
    pub w0: V3<Ivl>,
    pub w1: V3<Ivl>,
    pub w2: V3<Ivl>,
    pub wm0: V3<Ivl>,
    pub wm1: V3<Ivl>,
    pub c0: V3<Ivl>,
    pub c1: V3<Ivl>,
    pub c2: V3<Ivl>,
    pub cm0: V3<Ivl>,
    pub cm1: V3<Ivl>,
    pub dt: Ivl,
    pub half_r2: Ivl,
}

fn second_order_taylor(
    s_t: &Partials<Ivl>,
    s_m: &Partials<Ivl>,
    ev: &CurveSpanEval,
) -> (V3<Ivl>, V3<Ivl>) {
    let g_m = v_sub(s_m.at(0, 0), ev.cm0);
    let dg_m = v_sub(
        v_add(
            v_scale(s_m.at(1, 0), ev.wm1.x),
            v_scale(s_m.at(0, 1), ev.wm1.y),
        ),
        ev.cm1,
    );
    let (u1, v1) = (ev.w1.x, ev.w1.y);
    let two = Ivl::from(2.0);
    let ddg = v_sub(
        v_add(
            v_add(
                v_add(
                    v_scale(s_t.at(2, 0), u1 * u1),
                    v_scale(s_t.at(1, 1), two * u1 * v1),
                ),
                v_scale(s_t.at(0, 2), v1 * v1),
            ),
            v_add(
                v_scale(s_t.at(1, 0), ev.w2.x),
                v_scale(s_t.at(0, 1), ev.w2.y),
            ),
        ),
        ev.c2,
    );
    let g = v_add(v_add(g_m, v_scale(dg_m, ev.dt)), v_scale(ddg, ev.half_r2));
    (g, g_m)
}

fn clamp_singular_uv(mut ux: Ivl, mut vy: Ivl, dom: &Extent2d, singularities: u32) -> (Ivl, Ivl) {
    let (u0, u1) = (dom.min().x, dom.max().x);
    let (v0, v1) = (dom.min().y, dom.max().y);
    if (singularities & SS_UMIN) != 0 {
        ux = Ivl::new(cmax(ux.lo, u0), cmax(ux.hi, u0));
    }
    if (singularities & SS_VMIN) != 0 {
        vy = Ivl::new(cmax(vy.lo, v0), cmax(vy.hi, v0));
    }
    if (singularities & SS_UMAX) != 0 {
        ux = Ivl::new(cmin(ux.lo, u1), cmin(ux.hi, u1));
    }
    if (singularities & SS_VMAX) != 0 {
        vy = Ivl::new(cmin(vy.lo, v1), cmin(vy.hi, v1));
    }
    (ux, vy)
}

fn periodic_or_in_dom_parts(
    knots: &[f64],
    p: usize,
    n: usize,
    x: Ivl,
    dmin: f64,
    dmax: f64,
    is_periodic: bool,
) -> Result<Option<Vec<(f64, f64, usize)>>> {
    if ivl_inside(x, dmin, dmax) {
        return net_parts(knots, p, n, x).map(Some);
    }
    if !is_periodic {
        return Ok(None);
    }
    let len = dmax - dmin;
    if !(len > 0.0 && x.hi - x.lo < len && x.lo >= dmin - len && x.hi <= dmax + len) {
        return Ok(None);
    }
    let mut parts = Vec::new();
    if x.lo < dmin {
        let w_lo = cmax(
            (Ivl::from(dmax) + (Ivl::from(x.lo) - Ivl::from(dmin))).lo,
            dmin,
        );
        let w_hi = if x.hi < dmin {
            cmin(
                (Ivl::from(dmax) + (Ivl::from(x.hi) - Ivl::from(dmin))).hi,
                dmax,
            )
        } else {
            dmax
        };
        if w_lo <= w_hi {
            parts.extend(net_parts(knots, p, n, Ivl::new(w_lo, w_hi))?);
        }
    }
    let in_lo = cmax(x.lo, dmin);
    let in_hi = cmin(x.hi, dmax);
    if in_lo <= in_hi && x.hi >= dmin && x.lo <= dmax {
        parts.extend(net_parts(knots, p, n, Ivl::new(in_lo, in_hi))?);
    }
    if x.hi > dmax {
        let w_lo = if x.lo > dmax {
            cmax(
                (Ivl::from(dmin) + (Ivl::from(x.lo) - Ivl::from(dmax))).lo,
                dmin,
            )
        } else {
            dmin
        };
        let w_hi = cmin(
            (Ivl::from(dmin) + (Ivl::from(x.hi) - Ivl::from(dmax))).hi,
            dmax,
        );
        if w_lo <= w_hi {
            parts.extend(net_parts(knots, p, n, Ivl::new(w_lo, w_hi))?);
        }
    }
    Ok((!parts.is_empty()).then_some(parts))
}

fn eval_offset_allow_ext_oob(
    net: &Nurbs,
    d: Ivl,
    dom: &Extent2d,
    cfg: OffsetDomCfg,
    ev: &CurveSpanEval,
) -> Result<LiftPart> {
    let (ux, vy) = clamp_singular_uv(ev.w0.x, ev.w0.y, dom, cfg.singularities);
    let (umx, umy) = clamp_singular_uv(ev.wm0.x, ev.wm0.y, dom, cfg.singularities);
    if let (Some(pu), Some(pv), Some(pum), Some(pvm)) = (
        periodic_or_in_dom_parts(
            &net.u,
            net.p,
            net.nu,
            ux,
            dom.min().x,
            dom.max().x,
            cfg.periodic[0],
        )?,
        periodic_or_in_dom_parts(
            &net.v,
            net.q,
            net.nv,
            vy,
            dom.min().y,
            dom.max().y,
            cfg.periodic[1],
        )?,
        periodic_or_in_dom_parts(
            &net.u,
            net.p,
            net.nu,
            umx,
            dom.min().x,
            dom.max().x,
            cfg.periodic[0],
        )?,
        periodic_or_in_dom_parts(
            &net.v,
            net.q,
            net.nv,
            umy,
            dom.min().y,
            dom.max().y,
            cfg.periodic[1],
        )?,
    ) {
        let Some(s_m) = partials_or_subdivide(offset_partials_over_parts(net, d, &pum, &pvm, 0))?
        else {
            return Ok(LiftPart {
                bound: f64::INFINITY,
                at_middle: 0.0,
            });
        };
        let g_m = v_sub(s_m.at(0, 0), ev.cm0);
        let bound = partials_or_subdivide(offset_partials_over_parts(net, d, &pu, &pv, 0))?
            .map_or(f64::INFINITY, |s_t| norm_above(v_sub(s_t.at(0, 0), ev.c0)));
        return Ok(LiftPart {
            bound,
            at_middle: norm_below(g_m),
        });
    }
    if (!cfg.periodic[0] && ivl_disjoint(umx, dom.min().x, dom.max().x))
        || (!cfg.periodic[1] && ivl_disjoint(umy, dom.min().y, dom.max().y))
    {
        return Err(lift_not_certified());
    }
    let umx_c = clamp_ivl(umx, dom.min().x, dom.max().x);
    let umy_c = clamp_ivl(umy, dom.min().y, dom.max().y);
    let pum = net_parts(&net.u, net.p, net.nu, umx_c)?;
    let pvm = net_parts(&net.v, net.q, net.nv, umy_c)?;
    let at_mid = partials_or_subdivide(offset_partials_over_parts(net, d, &pum, &pvm, 0))?
        .map_or(0.0, |s_m| norm_below(v_sub(s_m.at(0, 0), ev.cm0)));
    Ok(LiftPart {
        bound: f64::INFINITY,
        at_middle: at_mid,
    })
}

fn eval_offset_on_net(
    net: &Nurbs,
    d: Ivl,
    dom: &Extent2d,
    cfg: OffsetDomCfg,
    ev: &CurveSpanEval,
) -> Result<LiftPart> {
    let (ux, vy) = (ev.w0.x, ev.w0.y);
    let (umx, umy) = (ev.wm0.x, ev.wm0.y);
    let in_dom =
        ivl_inside(ux, dom.min().x, dom.max().x) && ivl_inside(vy, dom.min().y, dom.max().y);
    if !in_dom {
        if cfg.allow_ext {
            return eval_offset_allow_ext_oob(net, d, dom, cfg, ev);
        }
        let ux_c = clamp_ivl(ux, dom.min().x, dom.max().x);
        let vy_c = clamp_ivl(vy, dom.min().y, dom.max().y);
        let umx_c = clamp_ivl(umx, dom.min().x, dom.max().x);
        let umy_c = clamp_ivl(umy, dom.min().y, dom.max().y);
        let pu = net_parts(&net.u, net.p, net.nu, ux_c)?;
        let pv = net_parts(&net.v, net.q, net.nv, vy_c)?;
        let pum = net_parts(&net.u, net.p, net.nu, umx_c)?;
        let pvm = net_parts(&net.v, net.q, net.nv, umy_c)?;
        let Some(s_m) = partials_or_subdivide(offset_partials_over_parts(net, d, &pum, &pvm, 0))?
        else {
            return Ok(LiftPart {
                bound: f64::INFINITY,
                at_middle: 0.0,
            });
        };
        let g_m = v_sub(s_m.at(0, 0), ev.cm0);
        let bound = partials_or_subdivide(offset_partials_over_parts(net, d, &pu, &pv, 0))?
            .map_or(f64::INFINITY, |s_t| norm_above(v_sub(s_t.at(0, 0), ev.c0)));
        return Ok(LiftPart {
            bound,
            at_middle: norm_below(g_m),
        });
    }

    let pu = net_parts(&net.u, net.p, net.nu, ux)?;
    let pv = net_parts(&net.v, net.q, net.nv, vy)?;
    if let ([(_, _, ku)], [(_, _, kv)]) = (pu.as_slice(), pv.as_slice()) {
        let Some(s_m) = partials_or_subdivide(offset_partials_over_parts(
            net,
            d,
            &[(umx.lo, umx.hi, *ku)],
            &[(umy.lo, umy.hi, *kv)],
            1,
        ))?
        else {
            return Ok(LiftPart {
                bound: f64::INFINITY,
                at_middle: 0.0,
            });
        };
        let g_m = v_sub(s_m.at(0, 0), ev.cm0);
        let bound = partials_or_subdivide(offset_partials_over_parts(net, d, &pu, &pv, 2))?
            .map_or(f64::INFINITY, |s_t| {
                norm_above(second_order_taylor(&s_t, &s_m, ev).0)
            });
        return Ok(LiftPart {
            bound,
            at_middle: norm_below(g_m),
        });
    }

    let pum = net_parts(&net.u, net.p, net.nu, umx)?;
    let pvm = net_parts(&net.v, net.q, net.nv, umy)?;
    let Some(s_m) = partials_or_subdivide(offset_partials_over_parts(net, d, &pum, &pvm, 0))?
    else {
        return Ok(LiftPart {
            bound: f64::INFINITY,
            at_middle: 0.0,
        });
    };
    let g_m = v_sub(s_m.at(0, 0), ev.cm0);
    let mono_u = ev.w1.x.lo > 0.0 || ev.w1.x.hi < 0.0;
    let mono_v = ev.w1.y.lo > 0.0 || ev.w1.y.hi < 0.0;
    let jump_opt = match offset_crossed_knot_jumps(net, d, &pu, &pv, mono_u, mono_v) {
        Ok(j) => Some(j),
        Err(e) if is_weight_not_proved(&e) => None,
        Err(e) => return Err(e),
    };
    let bound = match jump_opt {
        Some(Some(jump)) => partials_or_subdivide(offset_partials_over_parts(net, d, &pu, &pv, 1))?
            .map_or(f64::INFINITY, |s_t| {
                let dg = v_sub(
                    v_add(
                        v_scale(s_t.at(1, 0), ev.w1.x),
                        v_scale(s_t.at(0, 1), ev.w1.y),
                    ),
                    ev.c1,
                );
                norm_above(v_add(v_add(g_m, v_scale(dg, ev.dt)), jump))
            }),
        Some(None) => partials_or_subdivide(offset_partials_over_parts(net, d, &pu, &pv, 0))?
            .map_or(f64::INFINITY, |s_t| norm_above(v_sub(s_t.at(0, 0), ev.c0))),
        None => f64::INFINITY,
    };
    Ok(LiftPart {
        bound,
        at_middle: norm_below(g_m),
    })
}

pub fn eval_plane_part(
    origin: V3<Ivl>,
    su: V3<Ivl>,
    sv: V3<Ivl>,
    step_dom: &Extent2d,
    oob: bool,
    ev: &CurveSpanEval,
) -> LiftPart {
    let (ux, vy) = (ev.w0.x, ev.w0.y);
    let (umx, umy) = (ev.wm0.x, ev.wm0.y);
    let in_u = ivl_inside(ux, step_dom.min().x, step_dom.max().x);
    let in_v = ivl_inside(vy, step_dom.min().y, step_dom.max().y);
    if oob || (in_u && in_v) {
        let s_m_0 = v_add(origin, v_add(v_scale(su, umx), v_scale(sv, umy)));
        let g_m = v_sub(s_m_0, ev.cm0);
        let dg_m = v_sub(v_add(v_scale(su, ev.wm1.x), v_scale(sv, ev.wm1.y)), ev.cm1);
        let ddg = v_sub(v_add(v_scale(su, ev.w2.x), v_scale(sv, ev.w2.y)), ev.c2);
        let g = v_add(v_add(g_m, v_scale(dg_m, ev.dt)), v_scale(ddg, ev.half_r2));
        LiftPart {
            bound: norm_above(g),
            at_middle: norm_below(g_m),
        }
    } else {
        let umx_c = clamp_ivl(umx, step_dom.min().x, step_dom.max().x);
        let umy_c = clamp_ivl(umy, step_dom.min().y, step_dom.max().y);
        let s_m_0 = v_add(origin, v_add(v_scale(su, umx_c), v_scale(sv, umy_c)));
        let g_m = v_sub(s_m_0, ev.cm0);
        let su_eff = if ux.hi <= step_dom.min().x || ux.lo >= step_dom.max().x {
            VZ
        } else if in_u {
            su
        } else {
            v_hull(su, VZ)
        };
        let sv_eff = if vy.hi <= step_dom.min().y || vy.lo >= step_dom.max().y {
            VZ
        } else if in_v {
            sv
        } else {
            v_hull(sv, VZ)
        };
        let dg = v_sub(
            v_add(v_scale(su_eff, ev.w1.x), v_scale(sv_eff, ev.w1.y)),
            ev.c1,
        );
        LiftPart {
            bound: norm_above(v_add(g_m, v_scale(dg, ev.dt))),
            at_middle: norm_below(g_m),
        }
    }
}

pub fn eval_nurbs_part(
    net: &Nurbs,
    dom: &Extent2d,
    oob_mode: NurbsOobMode,
    ev: &CurveSpanEval,
) -> Result<LiftPart> {
    let (ux, vy) = (ev.w0.x, ev.w0.y);
    let (umx, umy) = (ev.wm0.x, ev.wm0.y);
    let in_u = ivl_inside(ux, dom.min().x, dom.max().x);
    let in_v = ivl_inside(vy, dom.min().y, dom.max().y);
    if !(in_u && in_v) {
        if let NurbsOobMode::Cone {
            swap_uv,
            linear_oob,
        } = oob_mode
        {
            let (sweep_in, sweep_mid, smin, smax) = if swap_uv {
                (in_v, umy, dom.min().y, dom.max().y)
            } else {
                (in_u, umx, dom.min().x, dom.max().x)
            };
            if !sweep_in {
                if ivl_disjoint(sweep_mid, smin, smax) {
                    return Err(lift_not_certified());
                }
                let umx_c = clamp_ivl(umx, dom.min().x, dom.max().x);
                let umy_c = clamp_ivl(umy, dom.min().y, dom.max().y);
                let pum = net_parts(&net.u, net.p, net.nu, umx_c)?;
                let pvm = net_parts(&net.v, net.q, net.nv, umy_c)?;
                let at_mid = partials_or_subdivide(net_partials(net, &pum, &pvm, 0))?
                    .map_or(0.0, |s_m| norm_below(v_sub(s_m.at(0, 0), ev.cm0)));
                return Ok(LiftPart {
                    bound: f64::INFINITY,
                    at_middle: at_mid,
                });
            }
            if !linear_oob {
                let ux_c = clamp_ivl(ux, dom.min().x, dom.max().x);
                let vy_c = clamp_ivl(vy, dom.min().y, dom.max().y);
                let umx_c = clamp_ivl(umx, dom.min().x, dom.max().x);
                let umy_c = clamp_ivl(umy, dom.min().y, dom.max().y);
                let pu = net_parts(&net.u, net.p, net.nu, ux_c)?;
                let pv = net_parts(&net.v, net.q, net.nv, vy_c)?;
                let pum = net_parts(&net.u, net.p, net.nu, umx_c)?;
                let pvm = net_parts(&net.v, net.q, net.nv, umy_c)?;
                let Some(s_m) = partials_or_subdivide(net_partials(net, &pum, &pvm, 0))? else {
                    return Ok(LiftPart {
                        bound: f64::INFINITY,
                        at_middle: 0.0,
                    });
                };
                let g_m = v_sub(s_m.at(0, 0), ev.cm0);
                let bound = partials_or_subdivide(net_partials(net, &pu, &pv, 1))?.map_or(
                    f64::INFINITY,
                    |s_t| {
                        let su = if ux.hi <= dom.min().x || ux.lo >= dom.max().x {
                            VZ
                        } else if in_u {
                            s_t.at(1, 0)
                        } else {
                            v_hull(s_t.at(1, 0), VZ)
                        };
                        let sv = if vy.hi <= dom.min().y || vy.lo >= dom.max().y {
                            VZ
                        } else if in_v {
                            s_t.at(0, 1)
                        } else {
                            v_hull(s_t.at(0, 1), VZ)
                        };
                        let dg = v_sub(v_add(v_scale(su, ev.w1.x), v_scale(sv, ev.w1.y)), ev.c1);
                        norm_above(v_add(g_m, v_scale(dg, ev.dt)))
                    },
                );
                return Ok(LiftPart {
                    bound,
                    at_middle: norm_below(g_m),
                });
            }
        }
    }

    let pu = net_parts(&net.u, net.p, net.nu, ux)?;
    let pv = net_parts(&net.v, net.q, net.nv, vy)?;
    if one_piece(&pu) && one_piece(&pv) {
        let pm = |parts: &[(f64, f64, usize)], x: Ivl| -> Vec<(f64, f64, usize)> {
            parts.iter().map(|&(_, _, s)| (x.lo, x.hi, s)).collect()
        };
        let Some(s_m) = partials_or_subdivide(net_partials(net, &pm(&pu, umx), &pm(&pv, umy), 1))?
        else {
            return Ok(LiftPart {
                bound: f64::INFINITY,
                at_middle: 0.0,
            });
        };
        let g_m = v_sub(s_m.at(0, 0), ev.cm0);
        let bound = partials_or_subdivide(net_partials(net, &pu, &pv, 2))?
            .map_or(f64::INFINITY, |s_t| {
                norm_above(second_order_taylor(&s_t, &s_m, ev).0)
            });
        Ok(LiftPart {
            bound,
            at_middle: norm_below(g_m),
        })
    } else {
        let pum = net_parts(&net.u, net.p, net.nu, umx)?;
        let pvm = net_parts(&net.v, net.q, net.nv, umy)?;
        let Some(s_m) = partials_or_subdivide(net_partials(net, &pum, &pvm, 0))? else {
            return Ok(LiftPart {
                bound: f64::INFINITY,
                at_middle: 0.0,
            });
        };
        let g_m = v_sub(s_m.at(0, 0), ev.cm0);
        let bound =
            partials_or_subdivide(net_partials(net, &pu, &pv, 1))?.map_or(f64::INFINITY, |s_t| {
                let dg = v_sub(
                    v_add(
                        v_scale(s_t.at(1, 0), ev.w1.x),
                        v_scale(s_t.at(0, 1), ev.w1.y),
                    ),
                    ev.c1,
                );
                norm_above(v_add(g_m, v_scale(dg, ev.dt)))
            });
        Ok(LiftPart {
            bound,
            at_middle: norm_below(g_m),
        })
    }
}

pub fn eval_offset_part(
    d: Ivl,
    base_net: &Nurbs,
    base_dom: &Extent2d,
    cfg: OffsetDomCfg,
    ext: Option<&(Nurbs, Extent2d)>,
    ev: &CurveSpanEval,
) -> Result<LiftPart> {
    let (ux, vy) = (ev.w0.x, ev.w0.y);
    let (umx, umy) = (ev.wm0.x, ev.wm0.y);
    let in_base = ivl_inside(ux, base_dom.min().x, base_dom.max().x)
        && ivl_inside(vy, base_dom.min().y, base_dom.max().y);
    if in_base {
        return eval_offset_on_net(base_net, d, base_dom, cfg, ev);
    }
    if let Some((ext_net, ext_dom)) = ext {
        let outside_base = ivl_disjoint(ux, base_dom.min().x, base_dom.max().x)
            || ivl_disjoint(vy, base_dom.min().y, base_dom.max().y);
        if outside_base {
            return eval_offset_on_net(ext_net, d, ext_dom, cfg, ev);
        }
        let part_ext = eval_offset_on_net(ext_net, d, ext_dom, cfg, ev)?;
        let ux_b = clamp_ivl(ux, base_dom.min().x, base_dom.max().x);
        let vy_b = clamp_ivl(vy, base_dom.min().y, base_dom.max().y);
        let pu_b = net_parts(&base_net.u, base_net.p, base_net.nu, ux_b)?;
        let pv_b = net_parts(&base_net.v, base_net.q, base_net.nv, vy_b)?;
        let bound_base =
            partials_or_subdivide(offset_partials_over_parts(base_net, d, &pu_b, &pv_b, 0))?
                .map_or(f64::INFINITY, |qb| norm_above(v_sub(qb.at(0, 0), ev.c0)));
        let mid_in_base = ivl_inside(umx, base_dom.min().x, base_dom.max().x)
            && ivl_inside(umy, base_dom.min().y, base_dom.max().y);
        let mid_out_base = ivl_disjoint(umx, base_dom.min().x, base_dom.max().x)
            || ivl_disjoint(umy, base_dom.min().y, base_dom.max().y);
        let at_mid = if mid_in_base {
            let pum = net_parts(&base_net.u, base_net.p, base_net.nu, umx)?;
            let pvm = net_parts(&base_net.v, base_net.q, base_net.nv, umy)?;
            partials_or_subdivide(offset_partials_over_parts(base_net, d, &pum, &pvm, 0))?
                .map_or(0.0, |q| norm_below(v_sub(q.at(0, 0), ev.cm0)))
        } else if mid_out_base {
            part_ext.at_middle
        } else {
            0.0
        };
        return Ok(LiftPart {
            bound: cmax(part_ext.bound, bound_base),
            at_middle: at_mid,
        });
    }
    eval_offset_on_net(base_net, d, base_dom, cfg, ev)
}

/// The parts [`certified_lift`] works out one after another before [`LiftAhead`] works parts
/// out beside it: most lifts end within them, and there handing parts to the workers costs
/// more than it saves.
pub const LIFT_AHEAD_AFTER: usize = 16;

/// The most parts [`LiftAhead`] works out together: the part needed now and those next on
/// the stack.
pub const LIFT_AHEAD_MOST: usize = 32;
