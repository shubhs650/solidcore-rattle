// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion::plane_patch` has in this crate, besides all that the crates below have under this name.


use crate::error::{ignore_status, Result};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::math::gamma;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::TsectCurveType;

/// `|x| + |y| + |z|`.
pub fn norm1(v: Vec3) -> f64 {
    v.x.abs() + v.y.abs() + v.z.abs()
}

/// The relative slack of the comparisons that decide ties and the slab's cover:
/// far above the rounding of the coordinates compared (a few `gamma(8)`), far below
/// any geometric tolerance. Within it a copy and a side of the domain coincide.
pub const REL_SLACK: f64 = 1e-12;

/// The most generator pieces the certified searches of one patch may split (each a
/// trim and a control net); past it the patch declines.
pub const PIECE_BUDGET: usize = 4000;

/// The narrowest piece (relative to its range) the root isolation halves; a piece
/// still undecided there gives a break at its middle (a break is harmless: it only
/// splits a run of the sweep).
pub const MIN_SPLIT: f64 = 1.0 / 68_719_476_736.0; // 2^-36

/// A generator piece's control net: its Euclidean control points with a bound on
/// each one's error from the exact split of the generator, its weights (1 for a
/// polynomial piece), the relative error bound of those weights, and its degree.
pub struct Net {
    pub pts: Vec<(Point3, f64)>,
    pub weights: Vec<f64>,
    pub weight_err: f64,
    pub degree: usize,
}

impl Net {
    /// The largest coordinate magnitude of the control points.
    pub fn scale(&self) -> f64 {
        self.pts
            .iter()
            .fold(0.0_f64, |m, &(p, _)| m.max(p.max_dimension()))
    }
}

/// A bound on the error of `d . (P - O)` computed for a control point `P` known to
/// `err`: the point's error and the rounding of the difference and the dot product.
pub fn functional_err(d: Vec3, p: Point3, o: Point3, err: f64) -> f64 {
    norm1(d) * (err + gamma(8) * (norm1(p) + norm1(o)))
}

/// The affine function `g(X) = d . (X - o) - c` of the plane's points.
#[derive(Clone, Copy)]
pub struct Affine {
    pub d: Vec3,
    pub o: Point3,
    pub c: f64,
}

impl Affine {
    /// `g` at a control point known to `err`, with a bound on the value's error.
    pub fn at(&self, p: Point3, err: f64) -> (f64, f64) {
        let x = self.d.dot(p - self.o);
        (
            x - self.c,
            functional_err(self.d, p, self.o, err) + gamma(1) * (x.abs() + self.c.abs()),
        )
    }

    /// `g` at a point.
    pub fn value(&self, p: Point3) -> f64 {
        self.d.dot(p - self.o) - self.c
    }
}

/// The certificate that the patch over the generator piece `net` lies in the plane,
/// in two parts. The sweep: `|n . E| + err <= SM_EFF_ZERO |E|` (`E` in the plane to
/// the working precision). The profile: every Euclidean control point `P` has
/// `|n . (P - O)| + err <= SM_EFF_ZERO s`, `s` the largest coordinate of the net (the
/// scale of the piece's coordinates, so the bound is relative at every model scale).
/// With positive weights a rational curve lies in the convex hull of its Euclidean
/// control points, so every point `C(s)` of the piece is within that bound of the
/// plane, and every patch point `C(s) + v E` within that plus `|v| SM_EFF_ZERO |E|`:
/// the scale of the point itself. `err` counts the rounding of the split, of `P - O`,
/// of the dot products and of the plane normal (`|n|_1`).
pub fn certify_in_plane(net: &Net, e: Vec3, plane: &Plane) -> bool {
    let n = plane.position().z_axis();
    let o = plane.position().origin();
    let n1 = norm1(n);
    let err_e = n1 * gamma(4) * norm1(e);
    let sweep_in_plane = n.dot(e).abs() + err_e <= EFF_ZERO * e.max_dimension();
    if !sweep_in_plane {
        return false;
    }
    let bound = EFF_ZERO * net.scale();
    net.pts.iter().all(|&(p, err)| {
        // (a NaN anywhere fails the check)
        n.dot(p - o).abs() + functional_err(n, p, o, err) <= bound
    })
}

/// Bounds distance to the plane on the whole positive-weight control net, by
/// convexity. Keep the profile's bound even for boundaries made on the plane:
/// those boundaries can still be that far from the extrusion. Dividing by the
/// largest normal component is conservative since it is at most the normal's
/// Euclidean length, without assuming the rounded unit normal has length 1.
/// `gamma(16)` encloses the positive sums/products in the error expression, the
/// final sum and division, and the inflation's rounding. Non-finite bounds decline.
pub fn plane_deviation(net: &Net, plane: &Plane) -> Option<f64> {
    let n = plane.position().z_axis();
    let o = plane.position().origin();
    let normal_scale = n.max_dimension();
    let valid = normal_scale > 0.0 && normal_scale.is_finite();
    if !valid {
        return None;
    }
    let mut bound = 0.0_f64;
    for &(p, err) in &net.pts {
        let distance =
            (n.dot(p - o).abs() + functional_err(n, p, o, err)) / normal_scale * (1.0 + gamma(16));
        if !distance.is_finite() {
            return None;
        }
        bound = bound.max(distance);
    }
    Some(bound)
}

/// The width within which `extreme` brackets an extreme of `mu` over a range whose
/// control net has `mus` (values and errors): the relative slack of the values and
/// twice their largest error (a piece's hull bound is within those of its values).
pub fn extreme_width(mus: &[(f64, f64)]) -> f64 {
    let (scale, err) = mus.iter().fold((0.0_f64, 0.0_f64), |(s, e), &(m, me)| {
        (s.max(m.abs()), e.max(me))
    });
    REL_SLACK * scale + 2.0 * err
}

/// The plane's UV frame of the sweep: `E` in UV (`(eu, ew)`, a component within its
/// rounding of zero taken as zero, so a side of the domain parallel to the sweep to
/// the working precision is parallel), and the 3D functionals of the UV coordinates
/// and of `mu = -ew u + eu w` (across the sweep). `pt_err` bounds the error of an
/// evaluated generator point (`gen_eval_err` over the range evaluated: each range's
/// frame carries its own, `with_pt_err`), `dmu1` is `|ew| |du|_1 + |eu| |dw|_1`.
#[derive(Clone)]
pub struct Frame {
    pub eu: f64,
    pub ew: f64,
    pub o: Point3,
    pub du: Vec3,
    pub dw: Vec3,
    pub dmu: Vec3,
    pub dnu: Vec3,
    pub pt_err: f64,
    pub dmu1: f64,
}

impl Frame {
    /// The frame, or `None` when the sweep has no UV component.
    pub fn new(plane: &Plane, e: Vec3, pt_err: f64) -> Option<Frame> {
        let position = *plane.position();
        let scale = plane.uv_scale();
        let du = position.x_axis() / scale.x;
        let dw = position.y_axis() / scale.y;
        // (a dot product of three terms and a division: within gamma(4) relative)
        let snap = |d: Vec3| {
            let x = d.dot(e);
            if x.abs() <= gamma(4) * norm1(d) * norm1(e) {
                0.0
            } else {
                x
            }
        };
        let (eu, ew) = (snap(du), snap(dw));
        let e2 = eu * eu + ew * ew;
        let usable = e2 > 0.0 && e2.is_finite();
        if !usable {
            return None;
        }
        Some(Frame {
            eu,
            ew,
            o: position.origin(),
            du,
            dw,
            dmu: dw * eu - du * ew,
            dnu: (du * eu + dw * ew) / e2,
            pt_err,
            dmu1: ew.abs() * norm1(du) + eu.abs() * norm1(dw),
        })
    }

    /// The frame with `pt_err` bounding the generator evaluations it is used for.
    pub fn with_pt_err(&self, pt_err: f64) -> Frame {
        Frame {
            pt_err,
            ..self.clone()
        }
    }

    /// A bound on the error of each UV coordinate of `project_point_to_uv_domain(p)`,
    /// `p` an evaluated generator point, against the generator's exact point: the
    /// evaluation's error (`pt_err`, per coordinate), the projection's rounding
    /// (`p - O` relative to each difference, a dot product of three terms and the
    /// division by the scale: `gamma(5)`, with `gamma(2)` for the frame's axes), and
    /// `gamma(3) |p|`, a modelling term (ARGUED) for a generator drawn through plane
    /// points such as a domain corner, taken to pass through them. It is not the
    /// plane map's rounding, about `gamma(4) (|O| + |u s x| + |w s y|)`, which it
    /// underestimates under cancellation (a far plane origin, the patch near the
    /// world origin). That is the safe side: a smaller bound only keeps an edge.
    pub fn uv_err(&self, p: Point3) -> Point2 {
        let e =
            (self.pt_err + gamma(3) * p.max_dimension() + gamma(5) * (p - self.o).max_dimension())
                * (1.0 + gamma(2));
        Point2::new(norm1(self.du) * e, norm1(self.dw) * e)
    }

    /// A bound on the error of `mu(uv)` for a UV point known to `r` (per coordinate):
    /// the propagated errors and the rounding of two products and a sum.
    pub fn mu_err(&self, uv: Point2, r: Point2) -> f64 {
        let (eu, ew) = (self.eu.abs(), self.ew.abs());
        ew * r.x + eu * r.y + gamma(2) * (ew * uv.x.abs() + eu * uv.y.abs())
    }

    /// A bound on the error of `mu` of any evaluated generator point `p` with
    /// `|p| <= p_max` and `|p - O| <= po_max` (largest coordinates): `mu_err` of
    /// `uv_err`, each UV coordinate within `|d|_1 po_max` (`d` its axis over its
    /// scale) up to rounding.
    pub fn mu_err_within(&self, p_max: f64, po_max: f64) -> f64 {
        self.dmu1 * (self.pt_err + gamma(3) * p_max + gamma(8) * po_max) * (1.0 + gamma(3))
    }

    /// `mu` of a UV point.
    pub fn mu(&self, uv: Point2) -> f64 {
        -self.ew * uv.x + self.eu * uv.y
    }

    /// `nu` of a UV point (the extrusion parameter along the sweep).
    pub fn nu(&self, uv: Point2) -> f64 {
        (self.eu * uv.x + self.ew * uv.y) / (self.eu * self.eu + self.ew * self.ew)
    }

    /// The UV component along a domain axis (0 = u, 1 = w).
    pub fn e_along(&self, axis: usize) -> f64 {
        if axis == 0 {
            self.eu
        } else {
            self.ew
        }
    }
}

/// A side of the domain box: its fixed axis (0 = u, 1 = w) and value.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Side {
    pub axis: usize,
    pub value: f64,
}

/// The four sides of the domain box, in the order `u min, u max, w min, w max`.
pub fn sides_of(dom: &Extent2d) -> [Side; 4] {
    [
        Side {
            axis: 0,
            value: dom.min().x,
        },
        Side {
            axis: 0,
            value: dom.max().x,
        },
        Side {
            axis: 1,
            value: dom.min().y,
        },
        Side {
            axis: 1,
            value: dom.max().y,
        },
    ]
}

/// The point of the (non-parallel) side `side` at `mu`, its running coordinate
/// clamped to the box (the side's fixed coordinate exact).
fn side_point(frame: &Frame, dom: &Extent2d, side: Side, mu: f64) -> Point2 {
    if side.axis == 0 {
        // mu = -ew u + eu w
        let w = ((mu + frame.ew * side.value) / frame.eu)
            .max(dom.min().y)
            .min(dom.max().y);
        Point2::new(side.value, w)
    } else {
        let u = ((frame.eu * side.value - mu) / frame.ew)
            .max(dom.min().x)
            .min(dom.max().x);
        Point2::new(u, side.value)
    }
}

/// The extrusion parameters `v` where the line `uv + v (eu, ew)` lies in the domain
/// box, with the side that bounds each end (`None` for an end bounded by no side),
/// or `None` when the line misses the box.
pub fn chord(
    frame: &Frame,
    dom: &Extent2d,
    uv: Point2,
) -> Option<(f64, Option<Side>, f64, Option<Side>)> {
    let sides = sides_of(dom);
    let mut lo = (f64::NEG_INFINITY, None);
    let mut hi = (f64::INFINITY, None);
    for axis in 0..2 {
        let (p, d) = if axis == 0 {
            (uv.x, frame.eu)
        } else {
            (uv.y, frame.ew)
        };
        let (s_min, s_max) = if axis == 0 {
            (sides.first()?, sides.get(1)?)
        } else {
            (sides.get(2)?, sides.get(3)?)
        };
        if d == 0.0 {
            let inside = s_min.value <= p && p <= s_max.value;
            if !inside {
                return None;
            }
            continue;
        }
        let (t_min, t_max) = ((s_min.value - p) / d, (s_max.value - p) / d);
        let ((enter, enter_side), (leave, leave_side)) = if d > 0.0 {
            ((t_min, *s_min), (t_max, *s_max))
        } else {
            ((t_max, *s_max), (t_min, *s_min))
        };
        if enter > lo.0 {
            lo = (enter, Some(enter_side));
        }
        if leave < hi.0 {
            hi = (leave, Some(leave_side));
        }
    }
    let meets = lo.0 <= hi.0;
    meets.then_some((lo.0, lo.1, hi.0, hi.1))
}

/// A boundary vertex: its point, its UV point and a bound on each UV coordinate's
/// error against the exact vertex of the computed data (`r`, `0` for a coordinate
/// that is exact, as a side's fixed coordinate or a domain corner).
#[derive(Clone, Copy, Debug)]
pub struct Vertex {
    pub p: Point3,
    pub uv: Point2,
    pub r: Point2,
}

impl Vertex {
    /// The vertex at the UV point `uv` known to `r`, its point the plane's.
    pub fn on_plane(plane: &Plane, uv: Point2, r: Point2) -> Vertex {
        Vertex {
            p: plane.evaluate_point_fast(uv),
            uv,
            r,
        }
    }

    /// Whether the vertex's data are finite.
    pub fn finite(&self) -> bool {
        let p = self.p.x.is_finite() && self.p.y.is_finite() && self.p.z.is_finite();
        let uv = self.uv.x.is_finite() && self.uv.y.is_finite();
        p && uv && self.r.x.is_finite() && self.r.y.is_finite()
    }

    /// The radius sum of the vertex (to keep the better known of two).
    fn spread(&self) -> f64 {
        self.r.x + self.r.y
    }
}

/// Whether `a` and `b` may be one point: each UV coordinate within the sum of the
/// two error bounds (and the rounding of the difference). The test counts each
/// coordinate's error where it was computed: a `mu` error `d` puts a side's point
/// `d / |e|` along the side (`e` the sweep's component along it), however far the
/// patch is from the origin and however oblique the sweep.
fn one_point(a: &Vertex, b: &Vertex) -> bool {
    let k = 1.0 + gamma(2);
    (a.uv.x - b.uv.x).abs() <= (a.r.x + b.r.x) * k && (a.uv.y - b.uv.y).abs() <= (a.r.y + b.r.y) * k
}

/// Whether the edge `a`-`b` is no edge: the one predicate of every drop (`segment`)
/// and merge (`close_ring`). Its ends are closer than `SM_EFF_ZERO` (no line that
/// short exists), or they are one point to their computed errors (`one_point`) and
/// within `SM_EFF_ZERO m` (`m` the ends' largest coordinate), a gap the boundary
/// always closed to. So an error bound decides only between keeping an edge (at
/// least `SM_EFF_ZERO` long, which builds) and dropping one within that gap: an
/// underestimate keeps an edge. Each call is capped at `SM_EFF_ZERO m`, but chained
/// merges in `close_ring` can remove a vertex up to `(n - 1) SM_EFF_ZERO m` from the
/// polygon (n <= 6), so an overestimate can drop an edge main kept, by at most that.
pub fn merges(a: &Vertex, b: &Vertex) -> bool {
    let d = a.p.distance(b.p);
    let m = a.p.max_dimension().max(b.p.max_dimension());
    d < EFF_ZERO || (one_point(a, b) && d <= EFF_ZERO * m)
}

/// The vertex of the (non-parallel) side `side` at `mu`, `mu` known to `mu_err`:
/// `side_point`, its running coordinate's error the `mu` error and the rounding of
/// `side_point`'s sum and division, over the sweep's component along the side
/// (clamping to the box does not increase it).
pub fn side_vertex(
    frame: &Frame,
    plane: &Plane,
    dom: &Extent2d,
    side: Side,
    mu: f64,
    mu_err: f64,
) -> Vertex {
    let uv = side_point(frame, dom, side, mu);
    let (along, fixed) = if side.axis == 0 {
        (frame.eu, frame.ew)
    } else {
        (frame.ew, frame.eu)
    };
    let run = (mu_err + gamma(3) * (mu.abs() + (fixed * side.value).abs())) * (1.0 + gamma(2))
        / along.abs();
    let r = if side.axis == 0 {
        Point2::new(0.0, run)
    } else {
        Point2::new(run, 0.0)
    };
    Vertex::on_plane(plane, uv, r)
}

/// A generator range, split from the generator and certified in the plane, with its
/// `mu` extent (its least and greatest `mu`, each with a bound on its error against
/// the exact extreme), whether its `mu` is certified monotone, bounds on its `nu`,
/// and the error bound of its generator evaluations (`gen_eval_err`).
pub struct RangePiece {
    pub ivl: Extent1d,
    pub pt_err: f64,
    pub alpha: f64,
    pub beta: f64,
    pub alpha_err: f64,
    pub beta_err: f64,
    pub monotone: bool,
    pub nu_lo: f64,
    pub nu_hi: f64,
    pub deviation: f64,
}

/// A generator range measured by [`range_piece`].
pub enum Measured {
    /// The range fails a certificate: the patch declines.
    Declined,
    /// The range is empty in the caller's interval.
    Empty,
    /// The range, certified in the plane.
    Piece(RangePiece),
}

/// Whether every maximal run of flat control-polygon steps (`mu` steps within the
/// values' errors `mus`) spans a `nu` extent (with the errors `nus`) below `sweep`.
pub fn flat_stretches_shorter_than(mus: &[(f64, f64)], nus: &[(f64, f64)], sweep: f64) -> bool {
    let flat = |i: usize| match (mus.get(i), mus.get(i + 1)) {
        (Some(&(m0, e0)), Some(&(m1, e1))) => (m1 - m0).abs() <= e0 + e1,
        _ => false,
    };
    let mut run: Option<(f64, f64)> = None;
    for (i, &(nu, err)) in nus.iter().enumerate() {
        let (lo, hi) = (nu - err, nu + err);
        // (a run holds the points of consecutive flat steps)
        let in_run = i > 0 && flat(i - 1);
        run = match (run, in_run) {
            (Some((a, b)), true) => Some((a.min(lo), b.max(hi))),
            _ => Some((lo, hi)),
        };
        if let Some((a, b)) = run {
            let long = in_run && b - a >= sweep * (1.0 - REL_SLACK);
            if long {
                return false;
            }
        }
    }
    true
}

/// What lies just past a range end along the generator, from [`past_end`].
pub enum Past {
    /// The next span, to this parameter, is certified in the plane: the range
    /// extends over it.
    Extends(f64),
    /// The generator leaves the plane: past a parameter whose generator point is
    /// within the tolerance of the end, it is farther from the plane than the
    /// in-plane bound. A point solution within `zone` of the end (in parameter) may
    /// be where the generator is within the solver's tolerance of the plane: that
    /// same departure (infinite: anywhere past the end).
    Departs { zone: f64 },
    /// No certificate either way: the patch declines.
    Declined,
}

/// The least `t` in `[0, 1]` past which `G(t) = (a t^j - eps t) / w - c > x` holds on
/// all of `[t, 1]` (`G` is convex for `j >= 2`, linear for `j = 1`, `G(0) = -c <= x`:
/// one crossing), or `None` when `G(1) <= x`. By bisection, rounded up.
pub fn crossing(g: impl Fn(f64) -> f64, x: f64) -> Option<f64> {
    let above = g(1.0) > x;
    if !above {
        return None;
    }
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    for _ in 0..200 {
        let m = lo + (hi - lo) / 2.0;
        let interior = lo < m && m < hi;
        if !interior {
            break;
        }
        if g(m) > x {
            hi = m;
        } else {
            lo = m;
        }
    }
    Some(hi)
}

/// What bounds a monotone region's slice from below or above: a copy of the
/// generator at an end of `V`, or a side of the domain.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Bound {
    Copy,
    Side(Side),
}

/// A run of the swept boundary: its bound over the generator parameters
/// `[a, b]`, with the `mu` at either end and its error (for a side's end points).
pub struct Run {
    pub bound: Bound,
    pub a: f64,
    pub b: f64,
    pub mu_a: (f64, f64),
    pub mu_b: (f64, f64),
}

/// Adds the interval `[a, b]` to the runs, extending the last run of the same bound
/// that ends at `a`.
pub fn push_run(runs: &mut Vec<Run>, bound: Bound, a: (f64, f64, f64), b: (f64, f64, f64)) {
    if let Some(last) = runs.last_mut() {
        if last.bound == bound && last.b == a.0 {
            last.b = b.0;
            last.mu_b = (b.1, b.2);
            return;
        }
    }
    runs.push(Run {
        bound,
        a: a.0,
        b: b.0,
        mu_a: (a.1, a.2),
        mu_b: (b.1, b.2),
    });
}

/// The point where the edge `p`-`q` of the clipped box (UV points with their errors)
/// crosses `mu = bound.0` (`bound.1` its error), with its error: from
/// `t = (bound - mu_p) / (mu_q - mu_p)` (numerator and denominator with the ends'
/// `mu` errors and their rounding) and `p + t (q - p)` (the ends' errors, `t`'s over
/// `|q - p|`, the rounding); a coordinate equal at both ends (a side's) is kept,
/// within the larger of the ends' errors.
pub fn cut_vertex(
    frame: &Frame,
    (p, rp): (Point2, Point2),
    (q, rq): (Point2, Point2),
    bound: (f64, f64),
) -> (Point2, Point2) {
    let (mp, mq) = (frame.mu(p), frame.mu(q));
    let (ep, eq) = (frame.mu_err(p, rp), frame.mu_err(q, rq));
    let den = mq - mp;
    let num = bound.0 - mp;
    let t = num / den;
    let e_den = ep + eq + gamma(1) * den.abs();
    let e_num = bound.1 + ep + gamma(1) * num.abs();
    // (`t` is in `[0, 1]`, the bound between the ends' `mu`: never off by more than
    // 1, the whole edge, as when `|den|` is within its error)
    let e_t = if den.abs() > e_den {
        let e =
            (e_num + t.abs() * e_den) / (den.abs() - e_den) * (1.0 + gamma(2)) + gamma(1) * t.abs();
        e.min(1.0)
    } else {
        1.0
    };
    let coord = |a: f64, b: f64, ra: f64, rb: f64| -> (f64, f64) {
        if a == b {
            return (a, ra.max(rb));
        }
        let x = a + t * (b - a);
        let err = (ra * (1.0 - t).abs() + rb * t.abs() + e_t * (b - a).abs()) * (1.0 + gamma(2))
            + gamma(3) * (a.abs() + (t * (b - a)).abs());
        (x, err)
    };
    let (x, ex) = coord(p.x, q.x, rp.x, rq.x);
    let (y, ey) = coord(p.y, q.y, rp.y, rq.y);
    (Point2::new(x, y), Point2::new(ex, ey))
}

/// Whether the vertex lies on a vertical (`axis` 0) or horizontal (`axis` 1) side of
/// the domain box `dom`: that coordinate is exact (`r` 0) and equal to the side's.
fn on_side(v: &Vertex, dom: &Extent2d, axis: usize) -> bool {
    let (c, r, lo, hi) = if axis == 0 {
        (v.uv.x, v.r.x, dom.min().x, dom.max().x)
    } else {
        (v.uv.y, v.r.y, dom.min().y, dom.max().y)
    };
    r == 0.0 && (c == lo || c == hi)
}

/// The box corner that the merging neighbours `a` and `b` of the slab's polygon
/// become when one lies on a vertical side of the domain box and the other on a
/// horizontal side: the corner where those sides meet (exact). Each of their other
/// edges runs along its side, which keeps its place; the slab's line between them
/// moves within its error to run through the corner. The corner is within both
/// vertices' bounds: it takes each coordinate exactly from the vertex on that
/// coordinate's side, and the other vertex is within the two bounds of it
/// (`one_point`), the first's bound being 0 there. `None` otherwise.
fn merged_corner(plane: &Plane, dom: &Extent2d, a: &Vertex, b: &Vertex) -> Option<Vertex> {
    let corner = if on_side(a, dom, 0) && on_side(b, dom, 1) {
        Point2::new(a.uv.x, b.uv.y)
    } else if on_side(a, dom, 1) && on_side(b, dom, 0) {
        Point2::new(b.uv.x, a.uv.y)
    } else {
        return None;
    };
    Some(Vertex::on_plane(plane, corner, Point2::new(0.0, 0.0)))
}

/// The largest of the bounds, NaN when one is (`slab_region` declines on it).
fn worst(bounds: &[f64]) -> f64 {
    bounds.iter().fold(0.0_f64, |m, &o| {
        if o.is_nan() || m.is_nan() {
            f64::NAN
        } else {
            m.max(o)
        }
    })
}

/// The slab's polygon (its vertices in order, the last joined to the first) with
/// neighbours that merge (`merges`, the predicate of `segment`) merged until none
/// is left, each merge replacing the two by `merged_corner` (a box corner when they lie
/// on two sides that meet there, else the better known of the two). Keeping one
/// of two such neighbours would move the other's side to a chord across the region
/// (an area of the merge distance times the side's length); the corner keeps every
/// side's edge on its side. The polygon stays closed by construction: `segment` of
/// any two neighbours is an edge. `merges` is not transitive (with `A`, `B`, `C` in
/// order, `A` and `B` apart, `B` and `C` merging into `C`, `A` and `C` may merge),
/// so a merge is followed by a new pass over every pair, the last with the first
/// included. Each merge drops a vertex: at most `n` passes of `n` pairs (`n <= 6`,
/// a box cut by two half-planes).
///
/// Also returns a bound on the distance of the merged polygon's boundary from the
/// cut polygon (the computed region, convex), carried per vertex as `off`. A kept
/// vertex keeps its own: the edges moved onto it join two vertices whose distances
/// bound every point between them (the distance to a convex set is convex along a
/// segment). A corner made from `a` and `b` is within `|C - a| + off(a)` and within
/// `|C - b| + off(b)` of the region (`a` and `b` within their `off` of it); the
/// smaller of the two counts, enlarged for the rounding of the distance (a
/// difference, three products, two sums and a square root: `gamma(5)`) and of the
/// sum. Each `off` of the input ring is 0 (its vertices are the cut polygon's).
pub fn close_ring(plane: &Plane, dom: &Extent2d, mut ring: Vec<Vertex>) -> (Vec<Vertex>, f64) {
    // (`ring` has at most 6 vertices, a box cut by two half-planes)
    let mut off = vec![0.0_f64; ring.len()];
    loop {
        let n = ring.len();
        if n < 2 {
            return (ring, worst(&off));
        }
        let pair = (0..n).find_map(|i| {
            // (the successor, the last's the first)
            let j = if i + 1 < n { i + 1 } else { 0 };
            let (a, b) = (ring.get(i)?, ring.get(j)?);
            (i != j && merges(a, b)).then_some((i, j))
        });
        let Some((i, j)) = pair else {
            return (ring, worst(&off));
        };
        let (keep, drop) = (i.min(j), i.max(j));
        if let (Some(&a), Some(&b), Some(&oa), Some(&ob)) =
            (ring.get(keep), ring.get(drop), off.get(keep), off.get(drop))
        {
            let (m, om) = match merged_corner(plane, dom, &a, &b) {
                Some(c) => {
                    let via = |v: &Vertex, o: f64| {
                        (c.p.distance(v.p) * (1.0 + gamma(5)) + o) * (1.0 + gamma(1))
                    };
                    let (va, vb) = (via(&a, oa), via(&b, ob));
                    // (NaN propagates rather than losing to the other side's value)
                    let om = if va.is_nan() || vb.is_nan() {
                        f64::NAN
                    } else {
                        va.min(vb)
                    };
                    (c, om)
                }
                None if b.spread() < a.spread() => (b, ob),
                None => (a, oa),
            };
            if let Some(x) = ring.get_mut(keep) {
                *x = m;
            }
            if let Some(x) = off.get_mut(keep) {
                *x = om;
            }
        }
        ring = ring
            .into_iter()
            .enumerate()
            .filter(|&(i, _)| i != drop)
            .map(|(_, v)| v)
            .collect();
        off = off
            .into_iter()
            .enumerate()
            .filter(|&(i, _)| i != drop)
            .map(|(_, o)| o)
            .collect();
    }
}
