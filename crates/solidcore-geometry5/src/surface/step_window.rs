// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::step_window` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::LocationType;
use crate::nurbs::b_spline_surface_n_lib::EvaluateFlags;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::nurbs_crv::create_bez_segments;

pub const OP: &str = "surface::step_window::face_window";

/// The STEP period of an angle, in degrees.
pub const PERIOD: f64 = 360.0;

/// Levels a piece of an edge is halved to decide its turn round a period (each level
/// halves the piece's parameter range; a piece is decided once it turns by at most
/// half a period).
pub const MAX_SPLIT_DEPTH: usize = 12;

/// Halvings a piece of an edge always gets before its turn is read off its ends: a
/// whole turn has equal ends, its quarters do not.
pub const MIN_SPLIT_DEPTH: usize = 2;

/// Halvings of a bracket in the certified root isolation ([`roots`]): past them the
/// bracket is below the rounding of the piece's parameter (`2^-60`), and its middle
/// stands for the roots in it.
pub const MAX_ISOLATION_DEPTH: usize = 60;

/// Brackets the certified root isolation of one polynomial may visit
/// ([`roots`]); more is an error (`Unsupported`), never a silent loss.
pub const MAX_ISOLATION_BRACKETS: usize = 1 << 16;

/// Regula falsi steps for a stationary point without a closed form (each step keeps
/// at most 85 % of the bracket, so 200 steps reach the parameter's rounding).
const ROOT_STEPS: u64 = 200;

/// The margin [`face_window`] adds on each side of the face's box, in the surface's
/// STEP units per direction (degrees for an angle, lengths or the profile's own
/// parameter otherwise). Ops chooses it; the default is none.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WindowMargin {
    /// Added below the box's u minimum and above its maximum.
    pub u: f64,
    /// Added below the box's v minimum and above its maximum.
    pub v: f64,
}

/// A closed range, empty while `lo > hi`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Range {
    pub lo: f64,
    pub hi: f64,
}

impl Default for Range {
    fn default() -> Self {
        Self::empty()
    }
}

impl Range {
    pub const fn empty() -> Self {
        Self {
            lo: f64::INFINITY,
            hi: f64::NEG_INFINITY,
        }
    }

    pub fn is_set(&self) -> bool {
        self.lo <= self.hi
    }

    pub fn add(&mut self, x: f64) {
        self.lo = self.lo.min(x);
        self.hi = self.hi.max(x);
    }

    pub fn union(&self, other: &Self) -> Self {
        Self {
            lo: self.lo.min(other.lo),
            hi: self.hi.max(other.hi),
        }
    }

    pub fn length(&self) -> f64 {
        if self.is_set() {
            self.hi - self.lo
        } else {
            0.0
        }
    }

    fn mid(&self) -> f64 {
        0.5 * (self.lo + self.hi)
    }

    fn shift(&self, by: f64) -> Self {
        Self {
            lo: self.lo + by,
            hi: self.hi + by,
        }
    }

    /// This range moved by the whole periods that make the box over it and `other`
    /// smallest: of the shift that brings its middle nearest `other`'s and the periods
    /// either side, the first smallest.
    pub fn shifted_beside(&self, other: &Self) -> Self {
        let n = ((other.mid() - self.mid()) / PERIOD).round();
        let mut best = self.shift(n * PERIOD);
        let mut best_len = best.union(other).length();
        for m in [n - 1.0, n + 1.0] {
            let cand = self.shift(m * PERIOD);
            let len = cand.union(other).length();
            if len < best_len {
                best = cand;
                best_len = len;
            }
        }
        best
    }
}

/// A loop's ranges (unwound in the periodic directions; `None` where no point of the
/// loop has the parameter) and how many times it goes round each periodic direction.
pub struct LoopBox {
    pub ranges: [Option<Range>; 2],
    pub windings: [i64; 2],
}

impl LoopBox {
    pub fn winding(&self, d: usize) -> i64 {
        self.windings.get(d).copied().unwrap_or(0)
    }
}

/// The surface's frame: origin, unit X, Y and Z (the axis of a surface of revolution).
#[derive(Debug, Clone, Copy)]
pub struct Frame {
    pub o: Point3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Frame {
    pub fn of(p: &Axis2Placement) -> Self {
        Self {
            o: p.origin(),
            x: p.x_axis(),
            y: p.y_axis(),
            z: p.z_axis(),
        }
    }

    /// A frame about the origin whose Z is the unit `z`.
    pub fn across(z: Vec3) -> Self {
        // X along the axis `z` is least along, made perpendicular
        let pick = if z.x.abs() <= z.y.abs() && z.x.abs() <= z.z.abs() {
            Vec3::X
        } else if z.y.abs() <= z.z.abs() {
            Vec3::Y
        } else {
            Vec3::Z
        };
        let x = (pick - pick.dot(z) * z).unitize().unwrap_or(Vec3::X);
        Self {
            o: Vec3::ZERO,
            x,
            y: z.cross(x),
            z,
        }
    }

    /// The angle of `w` about Z from X, in degrees.
    pub fn angle(&self, w: Vec3) -> f64 {
        det::atan2(w.dot(self.y), w.dot(self.x)).to_degrees()
    }

    /// `w` without its component along Z.
    pub fn radial(&self, w: Vec3) -> Vec3 {
        w - w.dot(self.z) * self.z
    }
}

/// A surface of revolution's v.
#[derive(Debug, Clone, Copy)]
pub enum Along {
    /// A cone's or cylinder's height along the axis; the radius is `radius + v tan`.
    Height { radius: f64, tan: f64 },
    /// A sphere's latitude.
    Latitude,
    /// A torus's angle round its tube, about its major circle of radius `major`.
    Tube { major: f64 },
    /// A surface of revolution's profile parameter, by the kernel's inversion;
    /// periodic for a conic profile.
    Profile { periodic: bool },
}

/// The surface's shape, as far as the stationary points of its parameters along a
/// curve depend on it.
pub enum Shape {
    /// A plane: u and v along its X and Y.
    Plane { frame: Frame },
    /// A surface of revolution: u the angle about Z (undefined on the axis), v by
    /// `along`.
    Revolved { frame: Frame, along: Along },
    /// A linear extrusion along the unit `dir`: u the profile's parameter (periodic
    /// for a conic profile), v along `dir`; `flat` when the profile lies in a plane
    /// across `dir`.
    Extruded {
        dir: Vec3,
        flat: bool,
        periodic: bool,
    },
    /// Any other kind: no polynomial for its parameters' stationary points.
    Other,
}

/// A point's STEP parameters.
#[derive(Debug, Clone, Copy)]
pub struct Params {
    pub u: Option<f64>,
    pub v: f64,
}

impl Params {
    pub fn get(&self, d: usize) -> Option<f64> {
        if d == 0 {
            self.u
        } else {
            Some(self.v)
        }
    }
}

/// How a Bezier piece's `s` maps to the edge's parameter.
#[derive(Debug, Clone, Copy)]
pub enum PieceParam {
    /// `t0 + s (t1 - t0)`: a line's STEP parameter, a spline's own.
    Linear { t0: f64, t1: f64 },
    /// A conic arc of at most a quarter turn about the angle `mid` (degrees), `half`
    /// either side: the angle where `tan((t - mid) / 2) = (2 s - 1) tan(half / 2)`.
    Arc { mid: f64, half: f64 },
}

/// [`Bezier::coordinates`]: `w`, `q = w (P - O)` and the tangent numerator `d`, each
/// along the frame's X, Y and Z, as Bernstein coefficients.
pub struct Coordinates {
    pub w: Vec<f64>,
    pub q: [Vec<f64>; 3],
    pub d: [Vec<f64>; 3],
}

pub fn homogeneous(p: Point3, w: f64) -> [f64; 4] {
    [w * p.x, w * p.y, w * p.z, w]
}

/// A NURB control point as `[w x, w y, w z, w]` (weight 1 where it has none).
pub fn control(c: CPoint) -> [f64; 4] {
    if c.w == NOW {
        [c.x, c.y, c.z, 1.0]
    } else {
        [c.x, c.y, c.z, c.w]
    }
}

/// The de Casteljau split of Bernstein (or homogeneous) coefficients at `s`.
fn split<T: Copy + Lerp>(c: &[T], s: f64) -> (Vec<T>, Vec<T>) {
    let mut work = c.to_vec();
    let n = work.len();
    let mut left = Vec::with_capacity(n);
    let mut right = Vec::with_capacity(n);
    for level in 0..n {
        if let Some(&f) = work.first() {
            left.push(f);
        }
        if let Some(&l) = work.get(n - 1 - level) {
            right.push(l);
        }
        for i in 0..n - 1 - level {
            if let (Some(&a), Some(&b)) = (work.get(i), work.get(i + 1)) {
                if let Some(slot) = work.get_mut(i) {
                    *slot = a.lerp(b, s);
                }
            }
        }
    }
    right.reverse();
    (left, right)
}

/// The coefficients of the part `s0..s1` of `c`.
pub fn cut(c: &[[f64; 4]], s0: f64, s1: f64) -> Vec<[f64; 4]> {
    let (_, right) = split(c, s0);
    if s0 >= 1.0 {
        return right;
    }
    let (left, _) = split(&right, (s1 - s0) / (1.0 - s0));
    left
}

/// Linear interpolation, for [`split`].
trait Lerp {
    fn lerp(self, other: Self, s: f64) -> Self;
}

impl Lerp for f64 {
    fn lerp(self, other: Self, s: f64) -> Self {
        (1.0 - s) * self + s * other
    }
}

impl Lerp for [f64; 4] {
    fn lerp(self, other: Self, s: f64) -> Self {
        let mut out = self;
        for (o, (a, b)) in out.iter_mut().zip(self.iter().zip(other.iter())) {
            *o = (1.0 - s) * a + s * b;
        }
        out
    }
}

/// The Bernstein coefficients of the derivative (degree one lower; a constant's is
/// the zero constant).
pub fn derivative(c: &[f64]) -> Vec<f64> {
    let n = c.len().saturating_sub(1);
    if n == 0 {
        return vec![0.0];
    }
    c.windows(2)
        .map(|w| match w {
            [a, b] => n as f64 * (b - a),
            _ => 0.0,
        })
        .collect()
}

fn binomial(n: usize, r: usize) -> f64 {
    (0..r).fold(1.0, |acc, i| acc * (n - i) as f64 / (i + 1) as f64)
}

/// The Bernstein coefficients of a product.
pub fn product(a: &[f64], b: &[f64]) -> Vec<f64> {
    let (m, n) = (a.len().saturating_sub(1), b.len().saturating_sub(1));
    (0..=m + n)
        .map(|k| {
            let lo = k.saturating_sub(n);
            let hi = k.min(m);
            (lo..=hi)
                .map(|i| {
                    let (x, y) = (
                        a.get(i).copied().unwrap_or(0.0),
                        b.get(k - i).copied().unwrap_or(0.0),
                    );
                    binomial(m, i) * binomial(n, k - i) * x * y
                })
                .sum::<f64>()
                / binomial(m + n, k)
        })
        .collect()
}

/// The Bernstein coefficients raised to degree `n` (at least theirs).
fn elevate(c: &[f64], n: usize) -> Vec<f64> {
    let m = c.len().saturating_sub(1);
    if n <= m {
        return c.to_vec();
    }
    product(c, &vec![1.0; n - m + 1])
}

fn combine(a: &[f64], b: &[f64], f: impl Fn(f64, f64) -> f64) -> Vec<f64> {
    let n = a.len().max(b.len()).saturating_sub(1);
    let (a, b) = (elevate(a, n), elevate(b, n));
    a.iter().zip(b.iter()).map(|(x, y)| f(*x, *y)).collect()
}

pub fn sub(a: &[f64], b: &[f64]) -> Vec<f64> {
    combine(a, b, |x, y| x - y)
}

pub fn add(a: &[f64], b: &[f64]) -> Vec<f64> {
    combine(a, b, |x, y| x + y)
}

pub fn scaled(a: &[f64], s: f64) -> Vec<f64> {
    a.iter().map(|x| s * x).collect()
}

/// The largest coefficient's size.
pub fn size(c: &[f64]) -> f64 {
    c.iter().fold(0.0_f64, |m, x| m.max(x.abs()))
}

/// Whether the polynomial is zero to the rounding of its coefficients.
pub fn vanishes(c: &[f64], scale: f64) -> bool {
    size(c) <= EFF_ZERO * scale
}

/// The polynomial at `s` (de Casteljau).
fn value(c: &[f64], s: f64) -> f64 {
    let (left, _) = split(c, s);
    left.last().copied().unwrap_or(0.0)
}

/// The sign changes of the coefficients, those within `zero` of zero left out.
fn variations(c: &[f64], zero: f64) -> usize {
    let mut last: Option<bool> = None;
    let mut n = 0;
    for &x in c {
        if x.abs() <= zero {
            continue;
        }
        let pos = x > 0.0;
        if last.is_some_and(|l| l != pos) {
            n += 1;
        }
        last = Some(pos);
    }
    n
}

/// The roots in `(0, 1)` of the Bernstein polynomial `c`, certified: each bracket's
/// coefficients bound the polynomial on it, and their sign changes bound the number of
/// its roots there (Descartes' rule of signs in the Bernstein basis). A bracket
/// without a change has no root; one with exactly one change has exactly one, solved
/// by [`LocalSolve1d::solve_by_bisection`]; one with more is halved (de Casteljau).
/// A bracket whose coefficients are zero to rounding, or that is halved
/// [`MAX_ISOLATION_DEPTH`] times (below the parameter's rounding), gives its middle,
/// which stands for its roots. More than [`MAX_ISOLATION_BRACKETS`] brackets is an
/// error. A polynomial zero to rounding everywhere has no roots (it is constant).
pub fn roots(c: &[f64]) -> Result<Vec<f64>> {
    let scale = size(c);
    if !scale.is_finite() {
        return Err(SolidError::invalid_input(OP, "a rate not finite"));
    }
    let zero = EFF_ZERO * scale;
    if scale == 0.0 || vanishes(c, scale) {
        return Ok(Vec::new());
    }
    let mut out = Vec::new();
    let mut stack = vec![(c.to_vec(), 0.0_f64, 1.0_f64, 0_usize)];
    let mut brackets = 0_usize;
    while let Some((b, s0, s1, depth)) = stack.pop() {
        brackets += 1;
        if brackets > MAX_ISOLATION_BRACKETS {
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: "the stationary points of an edge did not separate",
            });
        }
        let mid = 0.5 * (s0 + s1);
        if size(&b) <= zero {
            out.push(mid);
            continue;
        }
        let changes = variations(&b, zero);
        if changes == 0 {
            continue;
        }
        let (first, last) = (
            b.first().copied().unwrap_or(0.0),
            b.last().copied().unwrap_or(0.0),
        );
        if changes == 1 && first.abs() > zero && last.abs() > zero {
            let mut f = PolyValue {
                c,
                sign: if first < 0.0 { 1.0 } else { -1.0 },
            };
            let (fl, fu) = (f.sign * first, f.sign * last);
            let (s, _) =
                LocalSolve1d::new().solve_by_bisection(&mut f, ROOT_STEPS, s0, s1, fl, fu)?;
            out.push(s);
            continue;
        }
        if depth >= MAX_ISOLATION_DEPTH {
            out.push(mid);
            continue;
        }
        let (left, right) = split(&b, 0.5);
        stack.push((right, mid, s1, depth + 1));
        stack.push((left, s0, mid, depth + 1));
    }
    out.sort_by(f64::total_cmp);
    Ok(out)
}

/// A Bernstein polynomial (times `sign`) for [`LocalSolve1d`].
pub struct PolyValue<'a> {
    c: &'a [f64],
    sign: f64,
}

impl EvalFunction for PolyValue<'_> {
    fn evaluate(&mut self, t: f64, out: &mut FunctionValue, _signal_errors: bool) -> Result<()> {
        out.f = self.sign * value(self.c, t);
        out.f_prime = 0.0;
        out.found_answer = false;
        Ok(())
    }
}

/// A direction's stationary parameters along a curve, in closed form.
pub enum Roots {
    /// None: the parameter is monotone (or constant) along the curve.
    Monotone,
    /// `base + i * step` for every whole `i`.
    Every { base: f64, step: f64 },
    /// Up to two roots, each repeating every turn.
    Turns([Option<f64>; 2]),
    /// One root (where a line meets the axis).
    Once(f64),
}

/// Pushes `base + i * step` strictly inside `lo..hi`.
pub fn push_every(ts: &mut Vec<f64>, base: f64, step: f64, lo: f64, hi: f64) {
    if !(step > 0.0 && base.is_finite()) {
        return;
    }
    let first = ((lo - base) / step).floor();
    // a conic's interval spans at most two turns: a handful of candidates
    let count = ((hi - lo) / step).ceil().clamp(0.0, 8.0) as usize + 1;
    for i in 0..=count {
        let t = base + (first + i as f64) * step;
        if t > lo && t < hi {
            ts.push(t);
        }
    }
}

/// The roots in degrees of `p cos t + q sin t + r = 0` (none where it holds for every
/// or no `t`).
pub fn sine_roots(p: f64, q: f64, r: f64) -> Roots {
    let amp = det::hypot(p, q);
    if amp == 0.0 {
        return Roots::Monotone;
    }
    let c = -r / amp;
    if c.abs() > 1.0 {
        return Roots::Monotone;
    }
    let phi = det::atan2(q, p).to_degrees();
    let delta = det::acos(c).to_degrees();
    Roots::Turns([Some(phi + delta), (delta != 0.0).then_some(phi - delta)])
}

/// A point of a loop: the edge it is on (an index into the loop), its parameter
/// there, and its STEP parameters.
pub struct Node {
    pub edge: usize,
    pub t: f64,
    pub params: Params,
}

/// `x` moved by whole periods into `(-180, 180]`.
pub fn nearest(x: f64) -> f64 {
    let r = x.rem_euclid(PERIOD);
    if r > PERIOD / 2.0 {
        r - PERIOD
    } else {
        r
    }
}

/// Whether the inversion answered that the point is off its surface: its cause,
/// [`SurfaceFailure::PointOffSurface`] (or the phrase form [`SurfaceFailure::OffSurface`]).
/// A point off a surface the B-spline inversion solves is no such answer: that miss
/// passes on as the error it is.
pub fn is_off_surface(error: &SolidError) -> bool {
    matches!(
        error.surface_failure(),
        Some(SurfaceFailure::PointOffSurface | SurfaceFailure::OffSurface(_))
    )
}
