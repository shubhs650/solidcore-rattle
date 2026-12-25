// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Not upstream (#20643): a proved bound on the distance from a cone's (or cylinder's) net to
//! the cone as it evaluates its point, at the same parameters, over the whole net.
//!
//! A cone evaluates its point by its STEP formula
//!
//! `S = O + r (cos x° X + sin x° Y) + v Z`, `r = R0 + t v` (`t` the tangent of its semi-angle),
//!
//! at the STEP parameters `(x, v)` it converts from the net's: the angle `x` from the sweep
//! parameter `σ` through its polar circle (`ConvertToPolarParameter`: an end of the circle's
//! NURB snaps to an end of its angular domain, other parameters are evaluated on the circle's
//! NURB and inverted by `atan2`, wrapped into that domain, snapped to its start at the seam
//! and moved by a turn at the ends of the angle table), the height `v` an affine map (or `±`)
//! of the linear parameter `λ`, and both clamped into the cone's domain while out-of-bounds
//! evaluation is off. The net's point is `N = Σ_j B_j(λ) Nw_j(σ) / Σ_j B_j(λ) W_j(σ)` from its
//! stored homogeneous control points (rows `j` along `σ`).
//!
//! With `F = [X Y Z]` the stored frame, `g ≥ ‖FᵀF − I‖` and `E` the formula above evaluated
//! exactly at the evaluation's `(x, v)` (and the stored `R0`, `t`):
//!
//! `|S − N| ≤ |S − E| + √(1+g) (T3 + (|t| + 1) |v − h_N| + |R(v)| min(Δα, 2)) + g |N − O|`,
//!
//! from `N − E = F (Fᵀ(N − O) − (R cos x°, R sin x°, v)) + (I − FFᵀ)(N − O)`:
//!
//! - `|S − E|` the rounding of the formula (each operation's, the radius's and the libm
//!   `cos`/`sin` of the rounded `x π / 180`, within 2 ulps);
//! - `h_N = Σ B_j zz_j / W` the net's height (`zz_j = Z·(Nw_j − O W_j)`): `|v − h_N|` is at
//!   most the map's rounding, the clamp's reach and `|G| / W`, `G = Σ_j B_j (h(λ) W_j − zz_j)`
//!   a polynomial in `(σ, λ)` formed before it is bounded (its near cancellation in its
//!   coefficients);
//! - `T3 = |q − R(h_N) â|`, `q` the net's point in the frame's `(X, Y)` and `â` the unit
//!   direction of the polar circle's exact point `a = ((P − C)·Xc, f (P − C)·Yc)` (`f` the
//!   stored `rx / ry`), whose angle `θ` the inversion computes: its component across `â` is
//!   `Σ B_j cross(a, b_j) / (|a| W)` and along it `Σ B_j (dot(a, b_j) − |a| c_j) / (|a| W)`
//!   (`b_j` the row's `(X, Y)` coordinates, `c_j = R0 W_j + t zz_j`), each bounded by the
//!   largest row's (a mediant: the `B_j` are non-negative and sum to one over the net), the
//!   along part through `dot² − |a|² c²` (a polynomial, so its cancellation is kept);
//! - `Δα` the angle between `â` and the evaluation's `x`: the rounding of the polar point's
//!   evaluation and of the inversion (`A2`, `A3`), the rounding of the wraps and turns
//!   (`A4`), and where the conversion may output a constant instead (a snap, the seam, a
//!   clamp), the farthest that constant is from `θ` over the piece. The atan2 output, made
//!   positive, is followed through each branch of the wrap (kept within `EFF_ZERO_DEG` of the
//!   domain, else wrapped by a turn: into it, down from its end, or left outside), the seam
//!   snap and the two table turns (each with its own end, angle and sign, as the circle is
//!   inside out or not), so only constants the conversion can reach from `θ` are counted.
//!   The seam snap (`Ellipse::step_inversion` on a full turn) needs the rounded polar point
//!   within `τ = zone_tol / 100` of the end point, which bounds its angle off `â` by
//!   `asin(D / rx) ≤ (π/3) D / rx` (`asin x ≤ (π/3) x` on `[0, 1/2]`), `D = L (τ + δP + δE) +
//!   |d|` (`seam_reach`, `L` the operator norm of the map to the circle's frame): a full turn's
//!   net is up to about `(π/3) τ R / rx` (1.05e-7 for a round cylinder at the default zone
//!   tolerance; 9e-8 measured 1e-7 before the end) off the surface it evaluates, a real tear
//!   the bound counts.
//!
//! Every quantity is enclosed in outward-rounded interval arithmetic from the stored data;
//! the polynomials are Taylor expansions about each piece's middle
//! ([`super::polynomial_pieces`]). The sweep direction is cut at the net's and the circle's
//! knots and at the snap windows, and bisected where the angle's hull is not proved or a
//! constant the conversion may output is far from `θ`; a piece left unproved at the caps
//! takes the loose bound `|N − O| + √(1+g)(|r| + |v|) + |S − E|`.
//!
//! | Rust                 | Upstream |
//! |----------------------|----------|
//! | [`cone_net_residual`] | none     |
//!
//! Deviations: none (new code). The bisection is bounded by [`MAX_DEPTH`] and
//! [`MAX_PIECES`]. The libm `atan2`, `atan`, `cos` and `sin` are taken within 2 ulps
//! (ARGUED, as the evaluation's own accuracy), the polar circle's evaluation within
//! `3 γ(8p + 8) max |P_i|` per coordinate (ARGUED: a homogeneous de Boor sum of non-negative
//! basis values, then one division).

use super::polynomial_pieces::{
    add_scaled, curve_taylor_with_ders, inverse_factorial, magnitude, mul, range, square_poly,
    stored_nurbs, with_ders_basis, zero, Poly,
};
use super::{AffineCurveEndpoints, OP};
use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::blend::fillet_section::interval::{sin_cos_certified, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::{knot, span, Nurbs};
use crate::geom::certificates::{self, Proof, Rigor};
use crate::geom::content::{Content, ContentId, Digest};
use crate::geom::tol::SmallTopoType;
use crate::math::det;
use crate::math::{Vec3, EFF_ZERO, EFF_ZERO_DEG};
use crate::Result;

/// The deepest bisection of the sweep direction.
pub const MAX_DEPTH: u32 = 60;

/// The most pieces the sweep direction is cut into.
pub const MAX_PIECES: usize = 4096;

/// The unit roundoff.
pub const U: f64 = f64::EPSILON / 2.0;

/// `γ_n = n u / (1 − n u)`, rounded up.
pub fn gamma(n: f64) -> f64 {
    let nu = Ivl::from(n) * Ivl::from(U);
    (nu / (Ivl::from(1.0) - nu)).hi
}

/// `π`, enclosed (`PI` is the double just below it).
pub fn pi() -> Ivl {
    Ivl::new(std::f64::consts::PI, std::f64::consts::PI + 4.5e-16)
}

/// The three coordinates of `v`, each held exactly.
pub fn ivl3(v: Vec3) -> [Ivl; 3] {
    [Ivl::from(v.x), Ivl::from(v.y), Ivl::from(v.z)]
}

/// `a · b`, enclosed.
pub fn dot3(a: &[Ivl; 3], b: &[Ivl; 3]) -> Ivl {
    a.iter().zip(b).fold(zero(), |acc, (&x, &y)| acc + x * y)
}

/// The circular distance of `d` degrees to a whole number of turns, in `[0, 180]`.
fn circular(d: f64) -> f64 {
    let r = d.rem_euclid(360.0);
    r.min(360.0 - r)
}

/// The rounding allowance of the degree arithmetic below on values of size `s`.
pub fn slack(s: f64) -> f64 {
    16.0 * U * (s.abs() + 720.0)
}

/// The farthest the angle `c` is, modulo 360, from an angle in `[lo, hi]` (degrees), rounded
/// up.
fn farthest(c: f64, [lo, hi]: [f64; 2]) -> f64 {
    let s = slack(c.abs() + lo.abs() + hi.abs());
    let short = hi - lo < 360.0 - s;
    if !short {
        return 180.0;
    }
    // (the antipode of `c` in the hull: 180 apart)
    let antipode = c + 180.0;
    let k = ((lo - antipode) / 360.0).ceil();
    if antipode + 360.0 * k <= hi + s {
        return 180.0;
    }
    (circular(c - lo).max(circular(c - hi)) + s).min(180.0)
}

/// The nearest the angle `c` is, modulo 360, to an angle in `[lo, hi]` (degrees), rounded
/// down.
fn nearest(c: f64, [lo, hi]: [f64; 2]) -> f64 {
    let s = slack(c.abs() + lo.abs() + hi.abs());
    if hi - lo >= 360.0 - s {
        return 0.0;
    }
    let r = (c - lo).rem_euclid(360.0);
    let d = if r <= hi - lo {
        0.0
    } else {
        (r - (hi - lo)).min(360.0 - r)
    };
    (d - s).max(0.0)
}

/// The angles in `[lo, hi]` modulo 360 that lie in `[jlo, jhi]`, conservatively: one hull
/// per turn, appended to `out` (all of `[jlo, jhi]` for a range of a turn or more).
fn representatives([lo, hi]: [f64; 2], [jlo, jhi]: [f64; 2], out: &mut Vec<[f64; 2]>) {
    let ordered = jlo <= jhi;
    if !ordered {
        return;
    }
    let s = slack(lo.abs() + hi.abs() + jlo.abs() + jhi.abs());
    // NaN takes the hull
    let short = hi - lo < 360.0 - s;
    if !short {
        out.push([jlo, jhi]);
        return;
    }
    let k0 = ((jlo - hi) / 360.0).floor() - 1.0;
    let k1 = ((jhi - lo) / 360.0).ceil() + 1.0;
    // NaN takes the hull
    let few = k1 - k0 <= 8.0;
    if !few {
        out.push([jlo, jhi]);
        return;
    }
    let mut k = k0;
    while k <= k1 {
        let (a, b) = (lo + 360.0 * k - s, hi + 360.0 * k + s);
        let (a, b) = (a.max(jlo), b.min(jhi));
        if a <= b {
            out.push([a, b]);
        }
        k += 1.0;
    }
}

/// How the cone maps its linear parameter to its height.
#[derive(Clone, Copy)]
pub enum HeightMap {
    /// `h = s0 + (λ − n0) / l · ls` (fp constants), rounded at each operation.
    Affine { s0: f64, n0: f64, l: f64, ls: f64 },
    /// `h = ±λ`, exact.
    Sign(f64),
}

impl HeightMap {
    /// The heights over `λ` in `lam`, enclosed.
    pub fn at(self, lam: Ivl) -> Ivl {
        match self {
            Self::Affine { s0, n0, l, ls } => {
                Ivl::from(s0) + (lam - Ivl::from(n0)) / Ivl::from(l) * Ivl::from(ls)
            }
            Self::Sign(s) => lam * Ivl::from(s),
        }
    }

    /// `dh / dλ`, enclosed.
    pub fn slope(self) -> Ivl {
        match self {
            Self::Affine { l, ls, .. } => Ivl::from(ls) / Ivl::from(l),
            Self::Sign(s) => Ivl::from(s),
        }
    }

    /// The evaluation's rounding of the heights `h` (`γ4 (|s0| + |h − s0|)`).
    pub fn rounding(self, h: Ivl) -> f64 {
        match self {
            Self::Affine { s0, .. } => {
                let off = (h - Ivl::from(s0)).mag();
                (Ivl::from(gamma(4.0)) * (Ivl::from(s0.abs()) + Ivl::from(off))).hi
            }
            Self::Sign(_) => 0.0,
        }
    }
}

/// One row of the net along the sweep direction, at a piece: its Taylor polynomials and the
/// bounds the row gives.
pub struct Row {
    /// The row's weight `W_j`.
    w: Poly,
    /// `zz_j = Z · (Nw_j − O W_j)`.
    zz: Poly,
    /// A lower bound of `W_j` over the piece.
    w_lo: f64,
    /// `(|cross(a, b_j)| + e_j) / (|a| W_j)` over the piece, rounded up.
    t3: f64,
    /// `|Nw_j − O W_j| / W_j` over the piece, rounded up.
    to_origin: f64,
}

/// What one piece of the sweep direction gives.
pub enum Piece {
    /// A bound over the piece.
    Bound(f64),
    /// Cut it in two.
    Split,
    /// No proof over it: the loose bound.
    Loose,
}

/// The knot span of `n` holding the piece `[s0, s1]`: the span of its middle `m`, or of `s0`
/// where the piece is a ulp wide and its middle rounds onto `s1`, a knot (as the net's and
/// the polar circle's knots a ulp apart cut it), whose span starts there; `None` where
/// neither holds the piece.
fn span_holding(n: &NurbsCurve, m: f64, [s0, s1]: [f64; 2]) -> Option<usize> {
    [m, s0]
        .into_iter()
        .map(|x| span(&n.u, n.p, n.n, x))
        .find(|&k| knot(&n.u, k as isize) <= s0 && s1 <= knot(&n.u, k as isize + 1))
}

/// The data of the bound, taken once from the cone and the net.
pub struct Setup<'a> {
    pub o: [Ivl; 3],
    pub x: [Ivl; 3],
    pub y: [Ivl; 3],
    pub z: [Ivl; 3],
    pub r0: f64,
    pub t: f64,
    pub map: HeightMap,
    /// The cone's angle and height domains, where it clamps into them.
    pub clamp: Option<([f64; 2], [f64; 2])>,
    /// `√(1 + g)` and `g`.
    pub frame: (f64, f64),
    /// The net's rows along the sweep direction (one per linear index).
    pub rows: Vec<NurbsCurve>,
    /// The linear direction's knots, degree and count.
    pub lam: (&'a [f64], usize, usize),
    /// The polar circle's NURB, centre, axes and `f`.
    pub polar: NurbsCurve,
    pub c: [Ivl; 3],
    pub xc: [Ivl; 3],
    pub yc: [Ivl; 3],
    pub f: f64,
    /// The circle NURB's natural interval.
    pub nat: [f64; 2],
    /// The circle's angular domain `[a0, a1]`, its length, and the snap angles of the
    /// interval's start and end.
    pub angular: [f64; 2],
    pub length: f64,
    pub snaps: [f64; 2],
    /// The farthest (degrees) the polar point's exact direction is from the domain end's
    /// where the inversion snaps to the seam ([`seam_reach`]), when proved.
    pub seam_reach: Option<f64>,
    /// The ends of the table's knots and angles, and its scaled zero.
    pub knot_ends: [f64; 2],
    /// The table's turns: near the knot, an angle within `EFF_ZERO_DEG` of the table's angle
    /// is moved by the shift (`ConvertToPolarParameter`'s `move_to_min` / `move_to_max`).
    pub turns: [(f64, f64, f64); 2],
    pub scaled_zero: f64,
    /// The rounding of the wraps and turns (degrees), and the largest angle magnitude.
    pub a4: f64,
    pub big: f64,
    /// The loose bound.
    pub loose: f64,
}

/// The rounding of the cone's STEP formula on the frame `[o, x, y, z]` (radius `r0`, tangent
/// of the semi-angle `t`) at angles of size at most `big` degrees and heights of size at most
/// `v`: `|S − E|`, rounded up ([`Setup::evaluation`], [`cone_curve_gap_bound`]).
pub fn formula_rounding(frame: [&[Ivl; 3]; 4], r0: f64, t: f64, big: f64, v: f64) -> f64 {
    let [o, x, y, z] = frame;
    let g8 = Ivl::from(gamma(8.0));
    let g3 = Ivl::from(gamma(3.0));
    let (r0, t, v) = (Ivl::from(r0.abs()), Ivl::from(t.abs()), Ivl::from(v));
    let radius = (r0 + t * v) * (Ivl::from(1.0) + g3);
    let trig = Ivl::from(big) * pi() / Ivl::from(180.0) * Ivl::from(4.04 * U)
        + Ivl::from(4.0 * U)
        + Ivl::from(1.0e-300);
    let mut sum = zero();
    for k in 0..3 {
        let get = |a: &[Ivl; 3]| Ivl::from(a.get(k).copied().unwrap_or_else(zero).mag());
        let (ok, xy, zk) = (get(o), get(x) + get(y), get(z));
        sum = sum
            + g8 * (ok + radius * xy + v * zk)
            + g3 * (r0 + t * v) * xy
            + radius * trig * xy * (Ivl::from(1.0) + g8);
    }
    if sum.is_finite() {
        sum.hi
    } else {
        f64::INFINITY
    }
}

/// The most degree [`cone_curve_gap_bound`] takes a Bézier piece of.
pub const CURVE_MAX_DEGREE: usize = 8;

/// Angular reach of the cone over its STEP domain for [`cone_curve_gap_bound`].
#[derive(Clone, Copy)]
pub enum ConeAngular {
    /// Partial turn (`a1 - a0 < 360 - slack`): each piece's sector (under half a turn) is
    /// measured against `[a0, a1]`.
    Partial { a0: f64, a1: f64 },
    /// Whole turn (`a1 - a0 >= 360 - slack`): every angle is reached by the polar converter
    /// except the seam-snap tear of width `seam_dx_deg` (degrees, rounded up).
    WholeTurn { seam_dx_deg: f64 },
}

/// Cone geometry shared across every Bézier piece bounded by [`cone_curve_gap_bound`].
pub struct ConeCurveCtx {
    pub o: [Ivl; 3],
    pub axes: [[Ivl; 3]; 3],
    pub g: f64,
    pub s1g: Ivl,
    pub r0: f64,
    pub t: f64,
    pub angular: ConeAngular,
    pub h0: f64,
    pub h1: f64,
    pub big: f64,
}

/// Bounds one rational Bézier piece `pts` (homogeneous enclosures `[x, y, z, w]`) against
/// `ctx`.
pub fn cone_bezier_piece_bound(ctx: &ConeCurveCtx, pts: &[[Ivl; 4]]) -> Option<f64> {
    let [ox, oy, oz] = ctx.o;
    let [ax, ay, az] = &ctx.axes;
    let mut cx = Vec::new();
    let mut cy = Vec::new();
    let mut cz = Vec::new();
    let mut w = Vec::new();
    let mut d_max = 0.0_f64;
    let mut v_lo = f64::INFINITY;
    let mut v_hi = f64::NEG_INFINITY;
    let need_sector = matches!(ctx.angular, ConeAngular::Partial { .. });
    let mut sector: Vec<(f64, f64)> = Vec::new();
    for &[px, py, pz, wv] in pts {
        if !(wv.is_finite() && wv.lo > 0.0 && px.is_finite() && py.is_finite() && pz.is_finite()) {
            return None;
        }
        let dh = [px - ox * wv, py - oy * wv, pz - oz * wv];
        let (xi, yi, zi) = (dot3(&dh, ax), dot3(&dh, ay), dot3(&dh, az));
        let height = zi / wv;
        v_lo = v_lo.min(height.lo);
        v_hi = v_hi.max(height.hi);
        let [dx, dy, dz] = dh;
        let dist = (dx * dx + dy * dy + dz * dz).sqrt() / wv;
        d_max = d_max.max(dist.hi);
        if need_sector {
            // the control point's angle (degrees) and how far its enclosure may turn it:
            // asin(s / r) <= (π / 2) s / r, in degrees, and the atan2's and conversion's rounding
            let (mx, my) = (0.5 * (xi.lo + xi.hi), 0.5 * (yi.lo + yi.hi));
            let r = (Ivl::from(mx) * Ivl::from(mx) + Ivl::from(my) * Ivl::from(my))
                .sqrt()
                .lo;
            let spread =
                (Ivl::from((xi.hi - xi.lo).max(0.0)) + Ivl::from((yi.hi - yi.lo).max(0.0))).hi;
            if !(r > 0.0 && spread.is_finite() && 2.0 * spread < r) {
                return None;
            }
            let turn = (Ivl::from(spread) / Ivl::from(r) * Ivl::from(90.0)).hi + slack(360.0);
            sector.push((det::atan2(my, mx).to_degrees(), turn));
        }
        cx.push(xi);
        cy.push(yi);
        cz.push(zi);
        w.push(wv);
    }
    let dx_deg = match ctx.angular {
        ConeAngular::WholeTurn { seam_dx_deg } => seam_dx_deg,
        ConeAngular::Partial { a0, a1 } => {
            // the sector, unwrapped about the first control point's angle
            let (&(first, _), _) = sector.split_first()?;
            let mut s_lo = f64::INFINITY;
            let mut s_hi = f64::NEG_INFINITY;
            for &(a, turn) in &sector {
                let rel = (a - first + 540.0).rem_euclid(360.0) - 180.0;
                s_lo = s_lo.min(first + rel - turn);
                s_hi = s_hi.max(first + rel + turn);
            }
            let width = s_hi - s_lo;
            if width.is_nan() || width >= 180.0 {
                return None;
            }
            let mid = 0.5 * (a0 + a1);
            let shift = ((mid - 0.5 * (s_lo + s_hi)) / 360.0).round() * 360.0;
            (a0 - (s_lo + shift)).max(s_hi + shift - a1).max(0.0) + slack(mid.abs() + 360.0)
        }
    };
    let dv = (ctx.h0 - v_lo).max(v_hi - ctx.h1).max(0.0);
    if !(dx_deg.is_finite() && dv.is_finite()) {
        return None;
    }
    // the radii over the heights
    let (tv, r0v) = (Ivl::from(ctx.t), Ivl::from(ctx.r0));
    let at_lo = r0v + tv * Ivl::from(v_lo);
    let at_hi = r0v + tv * Ivl::from(v_hi);
    let r_min = at_lo.lo.min(at_hi.lo);
    let r_max = at_lo.mag().max(at_hi.mag());
    if !(r_min > 0.0 && r_max.is_finite()) {
        return None;
    }
    // N = c_x² + c_y² − (R0 W + t c_z)², in Bernstein form
    let rw: Vec<Ivl> = w
        .iter()
        .zip(&cz)
        .map(|(&wi, &zi)| r0v * wi + tv * zi)
        .collect();
    let xx = super::bernstein_product(&cx, &cx)?;
    let yy = super::bernstein_product(&cy, &cy)?;
    let rr = super::bernstein_product(&rw, &rw)?;
    // M = N / W² = ρ² − R², within the hull of the coefficient ratios N_k / (W²)_k (a
    // rational Bézier function of positive denominator coefficients is a convex combination of
    // them); then |ρ − R| = |M| / (ρ + R), ρ ≥ √(R_min² + M_lo)
    let ww = super::bernstein_product(&w, &w)?;
    let mut m = None::<Ivl>;
    for (((&a, &b), &c), &d) in xx.iter().zip(&yy).zip(&rr).zip(&ww) {
        if d.lo.is_nan() || d.lo <= 0.0 {
            return None;
        }
        let ratio = (a + b - c) / d;
        m = Some(m.map_or(ratio, |h: Ivl| {
            Ivl::new(h.lo.min(ratio.lo), h.hi.max(ratio.hi))
        }));
    }
    let m = m?;
    let rmin = Ivl::from(r_min);
    let below = (rmin * rmin + Ivl::from(m.lo)).lo;
    let rho_min = if below > 0.0 {
        Ivl::from(below).sqrt().lo
    } else {
        0.0
    };
    let radial = Ivl::from(m.mag()) / (rmin + Ivl::from(rho_min));
    let clamped = Ivl::from(r_max) * Ivl::from(dx_deg) * pi() / Ivl::from(180.0)
        + (Ivl::from(1.0) + Ivl::from(ctx.t.abs())) * Ivl::from(dv);
    let v_mag = v_lo.abs().max(v_hi.abs());
    let rounding = formula_rounding([&ctx.o, ax, ay, az], ctx.r0, ctx.t, ctx.big, v_mag);
    let bound =
        ctx.s1g * (radial + clamped) + Ivl::from(ctx.g) * Ivl::from(d_max) + Ivl::from(rounding);
    (bound.is_finite() && bound.hi.is_finite()).then_some(bound.hi)
}

/// Reusable scratch buffers carried across pieces of [`enclose`] / [`bisect`] so
/// [`Setup::piece`], [`Setup::events`], and [`Setup::linear_span`] avoid per-piece heap
/// allocations while keeping every floating-point operation bit-for-bit identical.
#[derive(Default)]
pub struct PieceScratch {
    xs: Vec<[f64; 2]>,
    vs: Vec<[f64; 2]>,
    constants: Vec<f64>,
    exact: Vec<f64>,
    turned: Vec<[f64; 2]>,
    shifted: Vec<f64>,
    clamps: Vec<f64>,
    rows: Vec<Row>,
    basis: Vec<Poly>,
    g: Vec<Poly>,
}

/// Writes the `j`-th basis of the span `k` (degree `p`) as a polynomial about `m` into `out`.
fn basis_polys_into(knots: &[f64], k: usize, p: usize, m: f64, out: &mut Vec<Poly>) {
    out.clear();
    with_ders_basis(knots, k, p, Ivl::from(m), p, |ders, stride| {
        for i in 0..=p {
            let mut poly = Poly::zeros(p + 1);
            for d in 0..=p {
                let v =
                    ders.get(d * stride + i).copied().unwrap_or_else(zero) * inverse_factorial(d);
                if let Some(slot) = poly.get_mut(d) {
                    *slot = v;
                }
            }
            out.push(poly);
        }
    });
}

/// `Σ_k e_k c_k` of three polynomials.
fn combine(c: &[Poly], e: &[Ivl; 3]) -> Poly {
    let mut out = Poly::new();
    for (ck, &ek) in c.iter().zip(e) {
        add_scaled(&mut out, ck, ek);
    }
    out
}

/// `Σ|c_j| ρ^j`, every power counted.
fn size(c: &[Ivl], rho: f64) -> f64 {
    magnitude(c, rho, 0)
}

impl Setup<'_> {
    /// The rounding of the STEP formula at angles of size at most `big` degrees and heights
    /// of size at most `v`: `|S − E|`, rounded up.
    fn evaluation(&self, big: f64, v: f64) -> f64 {
        formula_rounding(
            [&self.o, &self.x, &self.y, &self.z],
            self.r0,
            self.t,
            big,
            v,
        )
    }

    /// The angle hull, angle error and the circle's `|a|` at a piece: `None` where the piece
    /// must be cut (the hull or the evaluation's accuracy not proved), else `(θ hull in
    /// degrees, |a|_lo, |a|_hi, a's polynomials, |a|² polynomial, the inversion's error in
    /// degrees)`.
    #[allow(clippy::type_complexity)]
    fn angle(
        &self,
        kp: usize,
        ders: &[Ivl],
        stride: usize,
        rho: f64,
    ) -> Option<([f64; 2], f64, f64, [Poly; 2], Poly, f64)> {
        let cp = &self.polar;
        let tp = curve_taylor_with_ders(cp, kp, ders, stride);
        let [px, py, pz, wp] = &tp;
        let shift_coord = |pk: &Poly, ck: Ivl| {
            let mut d = pk.clone();
            add_scaled(&mut d, wp, Ivl::from(0.0) - ck);
            d
        };
        let rel = [
            shift_coord(px, self.c[0]),
            shift_coord(py, self.c[1]),
            shift_coord(pz, self.c[2]),
        ];
        let ax = combine(&rel, &self.xc);
        let mut ay = Poly::new();
        add_scaled(&mut ay, &combine(&rel, &self.yc), Ivl::from(self.f));
        let w = range(wp, rho);
        if !(w.lo > 0.0 && w.is_finite()) {
            return None;
        }
        // the hull of the direction about the middle's
        let reference = [range(&ax, 0.0).mid(), range(&ay, 0.0).mid()];
        let [rx, ry] = reference;
        if !(rx.is_finite() && ry.is_finite()) || (rx == 0.0 && ry == 0.0) {
            return None;
        }
        let mut cr = Poly::new();
        add_scaled(&mut cr, &ay, Ivl::from(rx));
        add_scaled(&mut cr, &ax, Ivl::from(-ry));
        let mut dt = Poly::new();
        add_scaled(&mut dt, &ax, Ivl::from(rx));
        add_scaled(&mut dt, &ay, Ivl::from(ry));
        let (cr, dt) = (range(&cr, rho), range(&dt, rho));
        if !(dt.lo > 0.0 && cr.is_finite() && dt.is_finite()) {
            return None;
        }
        let q = cr / dt;
        if !q.is_finite() {
            return None;
        }
        // (libm atan within 2 ulps; atan2 likewise)
        let widen = |x: f64| 4.5e-16 * x.abs() + 1.0e-300;
        let (plo, phi) = (det::atan(q.lo), det::atan(q.hi));
        let phi_ivl = Ivl::new(plo - widen(plo), phi + widen(phi));
        let base = det::atan2(ry, rx);
        let theta = (Ivl::new(base - 9.0e-16, base + 9.0e-16) + phi_ivl) * Ivl::from(180.0) / pi();
        let norm_ref = (Ivl::from(rx) * Ivl::from(rx) + Ivl::from(ry) * Ivl::from(ry)).sqrt();
        let a_lo = (dt / norm_ref).lo;
        let mut aa = square_poly(&ax);
        let ay2 = square_poly(&ay);
        let a_hi = (range(&aa, rho) + range(&ay2, rho)).sqrt().hi;
        add_scaled(&mut aa, &ay2, Ivl::from(1.0));
        if !(a_lo > 0.0 && theta.is_finite() && a_hi.is_finite()) {
            return None;
        }
        // A2: the evaluated point's error, from the span's control points
        let p = cp.p;
        let gp = Ivl::from(3.0 * gamma(8.0 * p as f64 + 8.0));
        let mut xk = [0.0_f64; 3];
        for i in 0..=p {
            let base = 4 * (kp + i).checked_sub(p)?;
            let w = Ivl::from(*cp.pw.get(base + 3)?);
            for (k, slot) in xk.iter_mut().enumerate() {
                let c = Ivl::from(*cp.pw.get(base + k)?) / w;
                *slot = slot.max(c.mag());
            }
        }
        let u = Ivl::from(U);
        let g3 = Ivl::from(gamma(3.0));
        let (mut e_dx, mut e_dy, mut dy_size) = (zero(), zero(), zero());
        for (k, &x) in xk.iter().enumerate() {
            let eps = gp * Ivl::from(x);
            let ck = Ivl::from(self.c.get(k)?.mag());
            let size = Ivl::from(x) + eps + ck;
            let e_vec = eps + u * size;
            let (xa, ya) = (
                Ivl::from(self.xc.get(k)?.mag()),
                Ivl::from(self.yc.get(k)?.mag()),
            );
            e_dx = e_dx + e_vec * xa + g3 * size * xa;
            e_dy = e_dy + e_vec * ya + g3 * size * ya;
            dy_size = dy_size + size * ya;
        }
        let f = Ivl::from(self.f.abs());
        let e_y = f * e_dy + u * f * (dy_size + e_dy);
        let delta = (e_dx + e_y) * Ivl::from(1.01);
        // |a| Euclidean: the homogeneous one over the weight
        let a_euclid = Ivl::from(a_lo) / Ivl::from(w.hi);
        if !(delta.is_finite() && delta.hi <= 0.5 * a_euclid.lo) {
            return None;
        }
        // asin(Δ/|a|) ≤ (π/3) Δ/|a| radians (Δ ≤ |a|/2), in degrees 60 Δ/|a|; then A3 for
        // atan2, the turn and degrees
        let a2 = (Ivl::from(60.0) * delta / a_euclid * Ivl::from(1.03)).hi;
        let inversion = a2 + 3.0e-13;
        Some(([theta.lo, theta.hi], a_lo, a_hi, [ax, ay], aa, inversion))
    }

    /// Whether `[s0, s1]` meets the window `|σ − c| ≤ w`.
    fn meets([s0, s1]: [f64; 2], c: f64, w: f64) -> bool {
        s0 <= c + w && s1 >= c - w
    }

    /// The half-width of the end-snap window about `c` (inflated past rounding).
    fn snap_window(c: f64) -> f64 {
        EFF_ZERO + 1.0e-15 * (1.0 + c.abs())
    }

    /// The half-width of the table's turn window about `c`.
    fn turn_window(&self, c: f64) -> f64 {
        self.scaled_zero.abs() * (1.0 + 8.0 * U) + 8.0 * U * c.abs() + 1.0e-300
    }

    /// The window edges of the sweep direction: the pieces are cut there.
    pub fn window_cuts(&self) -> Vec<f64> {
        let mut out = Vec::new();
        // the end-snap windows cut at twice their half-width: far past the rounding of
        // `c ± w` (an ulp of `c`, under `1e-15 (1 + |c|) ≤ w`), so the piece next to a window
        // does not meet it (the window, `1e-12` wide, is under the bisection's floor, and a
        // neighbour meeting it would take the snap's constant over its whole width)
        for c in self.nat {
            let w = 2.0 * Self::snap_window(c);
            out.extend([c - w, c + w]);
        }
        for c in self.knot_ends {
            let w = self.turn_window(c) * (1.0 + 1.0e-6) + 1.0e-300;
            out.extend([c - w, c + w]);
        }
        out
    }

    /// The constants the conversion may output over the piece instead of the inverted angle,
    /// and the largest angle magnitude it may give: `(farthest constant from θ, angles' size,
    /// whether cutting the piece can narrow the farthest)`.
    fn events(
        &self,
        piece: [f64; 2],
        theta: [f64; 2],
        inversion: f64,
        scratch: &mut PieceScratch,
    ) -> (f64, f64, bool) {
        let z = EFF_ZERO_DEG * (1.0 + 1.0e-9) + self.a4;
        let [a0, a1] = self.angular;
        let e = self.a4;
        let err = inversion + e;
        let psi = [theta[0] - err, theta[1] + err];
        // the inverted angles: hulls of values congruent to an angle within `err` of `θ`
        // modulo 360 (`atan2` made positive: `[0, 360]` up to its rounding; kept where
        // within `EFF_ZERO_DEG` of the domain, else wrapped into `[a0, a0 + 360]` or a turn
        // below)
        scratch.xs.clear();
        // (`Extent1d::contains_periodic_value`: an angle within `EFF_ZERO_DEG` of the domain
        // is output as it is; any other is wrapped into `[a0, a0 + 360)`, then output there
        // when within `EFF_ZERO_DEG` of the domain, or a turn down from near `a0 + 360`, into
        // `[a0 − z, a1 + z]`, or else as wrapped, outside the domain)
        scratch.vs.clear();
        representatives(psi, [-e, 360.0 + e], &mut scratch.vs);
        let outside = [
            a1 + EFF_ZERO_DEG - 2.0 * e,
            a0 + 360.0 - EFF_ZERO_DEG + 2.0 * e,
        ];
        // `PolarConverter::convert_to_polar_parameter` (#34632) shifts an angle wrapped above
        // `a1` down by 360° whenever `a0 - (x - 360) < x - a1`, keeping it on the nearer side
        // of `[a0, a1]` (so linear clamping in `Cone::evaluate_step_into` clamps to `a0` instead
        // of jumping across the arc to `a1`). Split `outside` at its midpoint with slack `s_mid`
        // so both branches remain soundly enclosed near the tie.
        let mid_gap = 0.5 * (a1 + a0 + 360.0);
        let s_mid = slack(a0.abs() + a1.abs() + 360.0);
        let outside_ranges: [[f64; 2]; 2] = if outside[0] <= outside[1] && mid_gap.is_finite() {
            let hi = [outside[0], outside[1].min(mid_gap + s_mid)];
            let lo_start = outside[0].max(mid_gap - s_mid);
            let lo = if lo_start <= outside[1] {
                [lo_start - 360.0 - e, outside[1] - 360.0 + e]
            } else {
                [1.0, 0.0]
            };
            [hi, lo]
        } else {
            [outside, [1.0, 0.0]]
        };
        for &[lo, hi] in &scratch.vs {
            let (ilo, ihi) = (lo.max(a0 - z), hi.min(a1 + z));
            if ilo <= ihi {
                scratch.xs.push([ilo, ihi]);
            }
            let below = [lo, hi.min(a0 - EFF_ZERO_DEG + e)];
            let above = [lo.max(a1 + EFF_ZERO_DEG - e), hi];
            for part in [below, above] {
                if part[0] <= part[1] {
                    representatives(part, [a0 - z, a1 + z], &mut scratch.xs);
                    for range in outside_ranges {
                        representatives(part, range, &mut scratch.xs);
                    }
                }
            }
        }
        // the constants the conversion outputs exactly: the end snaps
        scratch.constants.clear();
        let [start, end] = self.nat;
        if Self::meets(piece, start, Self::snap_window(start)) {
            scratch.constants.push(self.snaps[0]);
        }
        if Self::meets(piece, end, Self::snap_window(end)) {
            scratch.constants.push(self.snaps[1]);
        }
        // the seam: the snap needs the evaluated point within the approximation tolerance of
        // the domain end's, so its output `a0` is at most the turn's gap `a0 − a1` and the
        // end's reach from `â`
        let mut seam = (0.0_f64, false);
        let mut seam_out = None;
        if (self.length - 360.0).abs() <= z && nearest(a1, psi) <= z {
            seam_out = Some(a0);
            let (f, n) = (farthest(a0, theta), nearest(a0, theta));
            seam = match self.seam_reach {
                Some(r) => (
                    f.min(circular(a0 - a1) + slack(a0.abs() + a1.abs()) + r),
                    false,
                ),
                None => (f, f > 2.0 * n + inversion + e),
            };
        }
        // the turns at the table's ends (the angle modulo 360 kept): an inverted angle within
        // `EFF_ZERO_DEG` of a table end moved a turn, an exact output moved likewise
        scratch.exact.clear();
        scratch.exact.extend(scratch.constants.iter().copied());
        if let Some(s) = seam_out {
            scratch.exact.push(s);
        }
        for (kt, a, shift) in self.turns {
            if !Self::meets(piece, kt, self.turn_window(kt)) {
                continue;
            }
            scratch.turned.clear();
            for &[lo, hi] in &scratch.xs {
                if lo <= a + z && hi >= a - z {
                    scratch
                        .turned
                        .push([lo.max(a - z) + shift - e, hi.min(a + z) + shift + e]);
                }
            }
            scratch.shifted.clear();
            for &c in &scratch.exact {
                if (c - a).abs() <= z {
                    scratch.shifted.push(c + shift);
                }
            }
            scratch.xs.extend(scratch.turned.iter().copied());
            scratch.exact.extend(scratch.shifted.iter().copied());
        }
        let mut big = 0.0_f64;
        for &[lo, hi] in &scratch.xs {
            big = big.max(lo.abs()).max(hi.abs());
        }
        for &c in &scratch.exact {
            big = big.max(c.abs());
        }
        if !big.is_finite() {
            big = self.big;
        }
        // the clamp into the cone's domain: an inverted angle below `cmin` (above `cmax`)
        // output as `cmin` (`cmax`), at most its farthest from the angles it replaces plus
        // their error from `θ`; an exact output clamped, at most its farthest from `θ`
        scratch.clamps.clear();
        if let Some(([cmin, cmax], _)) = self.clamp {
            for &[lo, hi] in &scratch.xs {
                if lo < cmin {
                    scratch.clamps.push(
                        farthest(cmin, theta).min(farthest(cmin, [lo, hi.min(cmin)]) + err + e),
                    );
                }
                if hi > cmax {
                    scratch.clamps.push(
                        farthest(cmax, theta).min(farthest(cmax, [lo.max(cmax), hi]) + err + e),
                    );
                }
            }
            for &c in &scratch.exact {
                if c < cmin {
                    scratch.constants.push(cmin);
                }
                if c > cmax {
                    scratch.constants.push(cmax);
                }
            }
            big = big.min(cmin.abs().max(cmax.abs()));
        }
        let (mut far, mut narrows) = seam;
        for &f in &scratch.clamps {
            far = far.max(f);
        }
        for &c in &scratch.constants {
            let (f, n) = (farthest(c, theta), nearest(c, theta));
            far = far.max(f);
            // cutting the piece can bring this constant's farthest down to its nearest
            narrows |= f > 2.0 * n + inversion + e;
        }
        (far, big, narrows)
    }

    /// The bound over the sweep piece `[s0, s1]` (inside one span of the net's rows and of
    /// the polar circle) and the whole linear direction.
    pub fn piece(&self, [s0, s1]: [f64; 2], can_split: bool, scratch: &mut PieceScratch) -> Piece {
        let m = if s0 == s1 { s0 } else { 0.5 * (s0 + s1) };
        let rho = (Ivl::from(s1) - Ivl::from(m))
            .hi
            .max((Ivl::from(m) - Ivl::from(s0)).hi);
        let [n0, n1] = self.nat;
        if !(s0 >= n0 && s1 <= n1 && rho.is_finite()) {
            return Piece::Loose;
        }
        let cp = &self.polar;
        let Some(kp) = span_holding(cp, m, [s0, s1]) else {
            return Piece::Loose;
        };
        with_ders_basis(
            &cp.u,
            kp,
            cp.p,
            Ivl::from(m),
            cp.p,
            |polar_ders, p_stride| {
                let Some((theta, a_lo, a_hi, [ax, ay], aa, inversion)) =
                    self.angle(kp, polar_ders, p_stride, rho)
                else {
                    return if can_split {
                        Piece::Split
                    } else {
                        Piece::Loose
                    };
                };
                let (far, big, narrows) = self.events([s0, s1], theta, inversion, scratch);
                let base = inversion + self.a4;
                if far > 2.0 * base
                    && narrows
                    && can_split
                    && s1 - s0 > 4.0 * EFF_ZERO * (1.0 + m.abs())
                {
                    return Piece::Split;
                }
                let alpha_deg = base.max(far + self.a4);
                let chord = (Ivl::from(alpha_deg) * pi() / Ivl::from(180.0)).hi.min(2.0);
                // the rows
                let Some(first) = self.rows.first() else {
                    return Piece::Loose;
                };
                let Some(ks) = span_holding(first, m, [s0, s1]) else {
                    return Piece::Loose;
                };
                let eval_rows =
                    |row_ders: &[Ivl], r_stride: usize, rows_out: &mut Vec<Row>| -> bool {
                        rows_out.clear();
                        let mut prev_cyl: Option<(Poly, Poly, Poly, f64)> = None;
                        for row in &self.rows {
                            let Some((r, cyl_key)) = self.row(
                                row,
                                ks,
                                row_ders,
                                r_stride,
                                rho,
                                &ax,
                                &ay,
                                &aa,
                                a_lo,
                                a_hi,
                                prev_cyl.as_ref(),
                            ) else {
                                return false;
                            };
                            if let Some(key) = cyl_key {
                                prev_cyl = Some(key);
                            }
                            rows_out.push(r);
                        }
                        true
                    };
                let same_basis = first.p == cp.p && ks == kp && first.u == cp.u;
                let rows_ok = if same_basis {
                    eval_rows(polar_ders, p_stride, &mut scratch.rows)
                } else {
                    with_ders_basis(
                        &first.u,
                        ks,
                        first.p,
                        Ivl::from(m),
                        first.p,
                        |row_ders, r_stride| eval_rows(row_ders, r_stride, &mut scratch.rows),
                    )
                };
                if !rows_ok {
                    return Piece::Loose;
                }
                // the linear direction's spans
                let (lk, q, nl) = self.lam;
                let (e0, e1) = (knot(lk, q as isize), knot(lk, nl as isize));
                let mut worst = 0.0_f64;
                let mut k = q;
                while k < nl {
                    let (l0, l1) = (knot(lk, k as isize), knot(lk, k as isize + 1));
                    k += 1;
                    if !(l0 < l1 && l0 >= e0 && l1 <= e1) {
                        continue;
                    }
                    match self.linear_span(scratch, k - 1, [l0, l1], rho, chord, big) {
                        Some(b) => worst = worst.max(b),
                        None => return Piece::Loose,
                    }
                }
                if worst.is_finite() {
                    Piece::Bound(worst)
                } else {
                    Piece::Loose
                }
            },
        )
    }

    /// One row's polynomials and bounds at a piece. For cylinders (`self.t == 0.0`), rows
    /// sharing identical `(bx, by, w)` reuse `t3` directly without recomputing `cross`,
    /// `dotp`, `dotp²`, `c²`, and `aa * c²`.
    #[allow(clippy::too_many_arguments, clippy::type_complexity)]
    fn row(
        &self,
        row: &NurbsCurve,
        ks: usize,
        ders: &[Ivl],
        stride: usize,
        rho: f64,
        ax: &[Ivl],
        ay: &[Ivl],
        aa: &[Ivl],
        a_lo: f64,
        a_hi: f64,
        prev_cyl: Option<&(Poly, Poly, Poly, f64)>,
    ) -> Option<(Row, Option<(Poly, Poly, Poly, f64)>)> {
        let tr = curve_taylor_with_ders(row, ks, ders, stride);
        let [nx, ny, nz, w] = &tr;
        let shift_coord = |nk: &Poly, ok: Ivl| {
            let mut d = nk.clone();
            add_scaled(&mut d, w, Ivl::from(0.0) - ok);
            d
        };
        let d = [
            shift_coord(nx, self.o[0]),
            shift_coord(ny, self.o[1]),
            shift_coord(nz, self.o[2]),
        ];
        let w_lo = range(w, rho).lo;
        let positive = w_lo > 0.0;
        if !positive {
            return None;
        }
        let (bx, by, zz) = (
            combine(&d, &self.x),
            combine(&d, &self.y),
            combine(&d, &self.z),
        );
        let is_cyl = self.t == 0.0;
        let cached_t3 = if is_cyl {
            prev_cyl.and_then(|(pbx, pby, pw, pt3)| {
                (*bx == **pbx && *by == **pby && **w == **pw).then_some(*pt3)
            })
        } else {
            None
        };
        let t3 = if let Some(t3) = cached_t3 {
            t3
        } else {
            // across: cross(a, b_j)
            let mut cross = mul(ax, &by);
            add_scaled(&mut cross, &mul(ay, &bx), Ivl::from(-1.0));
            let perp = range(&cross, rho).mag();
            // along: dot(a, b_j) − |a| c_j, through dot² − |a|² c²
            let mut dotp = mul(ax, &bx);
            add_scaled(&mut dotp, &mul(ay, &by), Ivl::from(1.0));
            let mut c = Poly::new();
            add_scaled(&mut c, w, Ivl::from(self.r0));
            add_scaled(&mut c, &zz, Ivl::from(self.t));
            let mut diff = square_poly(&dotp);
            add_scaled(&mut diff, &mul(aa, &square_poly(&c)), Ivl::from(-1.0));
            let big_m = size(&diff, rho);
            let (dr, crr) = (range(&dotp, rho), range(&c, rho));
            let mut e = (Ivl::from(dr.mag()) + Ivl::from(a_hi) * Ivl::from(crr.mag())).hi;
            let same = (dr.lo >= 0.0 && crr.lo >= 0.0) || (dr.hi <= 0.0 && crr.hi <= 0.0);
            if same && big_m.is_finite() {
                e = e.min(Ivl::from(big_m).sqrt().hi);
                let den = Ivl::from(dr.mig()) + Ivl::from(a_lo) * Ivl::from(crr.mig());
                if den.lo > 0.0 {
                    e = e.min((Ivl::from(big_m) / den).hi);
                }
            }
            ((Ivl::from(perp) + Ivl::from(e)) / (Ivl::from(a_lo) * Ivl::from(w_lo))).hi
        };
        let reach = d
            .iter()
            .fold(zero(), |acc, dk| {
                let r = Ivl::from(range(dk, rho).mag());
                acc + r * r
            })
            .sqrt();
        let to_origin = (reach / Ivl::from(w_lo)).hi;
        if !(t3.is_finite() && to_origin.is_finite()) {
            return None;
        }
        let next_cyl = (is_cyl && prev_cyl.is_none()).then(|| (bx, by, w.clone(), t3));
        Some((
            Row {
                w: w.clone(),
                zz,
                w_lo,
                t3,
                to_origin,
            },
            next_cyl,
        ))
    }

    /// The bound over a sweep piece (`scratch.rows`, `rho`, the chord of its angle error and the
    /// angles' size) and the linear span `k` over `[l0, l1]`.
    fn linear_span(
        &self,
        scratch: &mut PieceScratch,
        k: usize,
        [l0, l1]: [f64; 2],
        rho: f64,
        chord: f64,
        big: f64,
    ) -> Option<f64> {
        let (lk, q, _) = self.lam;
        let lm = 0.5 * (l0 + l1);
        let rl = (Ivl::from(l1) - Ivl::from(lm))
            .hi
            .max((Ivl::from(lm) - Ivl::from(l0)).hi);
        basis_polys_into(lk, k, q, lm, &mut scratch.basis);
        let h_mid = self.map.at(Ivl::from(lm));
        let h_poly = Poly::from_slice(&[h_mid, self.map.slope()]);
        // G = Σ_j B_j (h W_j − zz_j), by powers of μ
        let g_len = q + 2;
        if scratch.g.len() < g_len {
            scratch.g.resize_with(g_len, Poly::new);
        }
        for slot in scratch.g.iter_mut().take(g_len) {
            slot.clear();
        }
        let (mut w_lo, mut t3, mut to_origin) = (f64::INFINITY, 0.0_f64, 0.0_f64);
        for (i, b) in scratch.basis.iter().enumerate() {
            let j = (k + i).checked_sub(q)?;
            let row = scratch.rows.get(j)?;
            w_lo = w_lo.min(row.w_lo);
            t3 = t3.max(row.t3);
            to_origin = to_origin.max(row.to_origin);
            let bh = mul(b, &h_poly);
            for (pw, slot) in scratch.g.iter_mut().take(g_len).enumerate() {
                if let Some(&c) = bh.get(pw) {
                    add_scaled(slot, &row.w, c);
                }
                if let Some(&c) = b.get(pw) {
                    add_scaled(slot, &row.zz, Ivl::from(0.0) - c);
                }
            }
        }
        let mut g_size = zero();
        let mut power = Ivl::from(1.0);
        for slot in scratch.g.iter().take(g_len) {
            g_size = g_size + Ivl::from(size(slot, rho)) * power;
            power = power * Ivl::from(rl);
        }
        // the heights: the map's, its rounding, the clamp's reach
        let h = self.map.at(Ivl::new(l0, l1));
        let e_y = self.map.rounding(h);
        let mut v = h + Ivl::new(-e_y, e_y);
        let mut reach = 0.0_f64;
        if let Some((_, [b0, b1])) = self.clamp {
            reach = (b0 - h.lo).max(h.hi - b1).max(0.0);
            v = Ivl::new(v.lo.max(b0).min(b1), v.hi.min(b1).max(b0));
        }
        let dv = Ivl::from(e_y) + Ivl::from(reach) + g_size / Ivl::from(w_lo);
        let radius = (Ivl::from(self.r0) + Ivl::from(self.t) * v).mag();
        let (s1g, g) = self.frame;
        let total = Ivl::from(self.evaluation(big, v.mag()))
            + Ivl::from(s1g)
                * (Ivl::from(t3)
                    + (Ivl::from(self.t.abs()) + Ivl::from(1.0)) * dv
                    + Ivl::from(radius) * Ivl::from(chord))
            + Ivl::from(g) * Ivl::from(to_origin);
        total.is_finite().then_some(total.hi)
    }
}

/// The keys a piece `[s0, s1]` of the whole net's sweep partition keeps its bound and its
/// count of cuts under: [`residual_base`], then a word no window key writes there (a window
/// key writes one or eighteen bytes after the base, a piece key twenty-four, so the two never
/// share bytes), and the piece.
pub fn piece_keys(base: Digest, [s0, s1]: [f64; 2]) -> [ContentId; 2] {
    [PIECE_BOUND, PIECE_CUTS].map(|what| {
        let mut d = base;
        d.u64(what);
        d.f64(s0);
        d.f64(s1);
        d.finish()
    })
}

/// The words [`piece_keys`] writes after the base: a piece's bound, and how many times its
/// bisection cut a piece.
const PIECE_BOUND: u64 = 0x5049_4543_4542_4e44;
const PIECE_CUTS: u64 = 0x5049_4543_4543_5554;

/// The loose bound `|N − O| + √(1+g)(|r| + |v|) + |S − E|` over the whole net: `|N − O|` at
/// most the farthest control point's (positive weights, a convex combination), `|S − O|` at
/// most the frame's norm times `|(r cos, r sin, v)|`. `None` for a weight not positive.
pub fn loose_bound(setup: &Setup<'_>, net: &Nurbs) -> Option<f64> {
    let mut reach = 0.0_f64;
    for c in net.pw.chunks_exact(4) {
        let [px, py, pz, w] = [*c.first()?, *c.get(1)?, *c.get(2)?, *c.get(3)?];
        // (a NaN or infinite coordinate or weight gives no bound: `f64::max` drops a NaN)
        let finite = [px, py, pz, w].iter().all(|v| v.is_finite());
        if !(finite && w > 0.0) {
            return None;
        }
        let w = Ivl::from(w);
        let p = [Ivl::from(px) / w, Ivl::from(py) / w, Ivl::from(pz) / w];
        let d = p
            .iter()
            .zip(&setup.o)
            .fold(zero(), |acc, (&a, &b)| acc + (a - b) * (a - b))
            .sqrt()
            .hi;
        if !d.is_finite() {
            return None;
        }
        reach = reach.max(d);
    }
    let (lk, q, nl) = setup.lam;
    let h = setup
        .map
        .at(Ivl::new(knot(lk, q as isize), knot(lk, nl as isize)));
    let e_y = setup.map.rounding(h);
    let mut v = h + Ivl::new(-e_y, e_y);
    if let Some((_, [b0, b1])) = setup.clamp {
        v = Ivl::new(v.lo.max(b0).min(b1), v.hi.min(b1).max(b0));
    }
    let radius = (Ivl::from(setup.r0) + Ivl::from(setup.t) * v).mag();
    let total = Ivl::from(reach)
        + Ivl::from(setup.frame.0) * (Ivl::from(radius) + Ivl::from(v.mag()))
        + Ivl::from(setup.evaluation(setup.big, v.mag()));
    total.is_finite().then_some(total.hi)
}
