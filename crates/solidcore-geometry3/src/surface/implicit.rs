// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Whether a NURBS surface lies on an analytic surface: the analytic surface's implicit
//! equation composed with the NURBS in homogeneous coordinates is a polynomial in Bernstein
//! form on each Bézier patch, which vanishes identically exactly when the patch lies on the
//! surface. Its coefficients are checked against their rounding (#2388: a support kept as
//! its analytic kind beside its NURBS form, the two refused when they disagree).
//!
//! Not upstream; the fork's `SmBallPatch::IsOnSphere` makes the sphere's check this way.
//!
//! Deviations: none (no upstream counterpart). No recursion.
pub(crate) use ::solidcore_geometry2::surface::implicit::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent2d::Extent2d;
use crate::kernel::CancelToken;
use crate::math::det;
use crate::math::{Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::nurbs::srf_tool::p1::decompose_to_bez;

const OP: &str = "surface::implicit::lies_on";
/// [`lies_on_conic`]'s operation, so its failures name it (#30695 review).
const OP_CONIC: &str = "surface::implicit::lies_on_conic";

/// A polynomial in Bernstein form over a patch, degrees `(p, q)`, `c[i (q + 1) + j]`.
#[derive(Debug, Clone, PartialEq)]
pub struct BPoly {
    pub p: usize,
    pub q: usize,
    pub c: Vec<f64>,
}

/// `C(n, k)` as a double.
fn binom(n: usize, k: usize) -> f64 {
    let mut r = 1.0_f64;
    for i in 0..k {
        #[allow(clippy::cast_precision_loss)]
        let f = (n - i) as f64 / (i + 1) as f64;
        r *= f;
    }
    r
}

impl BPoly {
    fn at(&self, i: usize, j: usize) -> f64 {
        self.c.get(i * (self.q + 1) + j).copied().unwrap_or(0.0)
    }

    /// The product, of degrees `(p + p', q + q')`.
    pub fn mul(&self, o: &Self) -> Self {
        let (p, q) = (self.p + o.p, self.q + o.q);
        let mut c = vec![0.0; (p + 1) * (q + 1)];
        for i in 0..=self.p {
            for j in 0..=self.q {
                for k in 0..=o.p {
                    for l in 0..=o.q {
                        let f = binom(self.p, i) * binom(o.p, k) / binom(p, i + k)
                            * (binom(self.q, j) * binom(o.q, l) / binom(q, j + l));
                        if let Some(x) = c.get_mut((i + k) * (q + 1) + j + l) {
                            *x += f * self.at(i, j) * o.at(k, l);
                        }
                    }
                }
            }
        }
        Self { p, q, c }
    }

    /// `a self + b o`, of the same degrees.
    pub fn combine(&self, a: f64, o: &Self, b: f64) -> Self {
        Self {
            p: self.p,
            q: self.q,
            c: self
                .c
                .iter()
                .zip(&o.c)
                .map(|(x, y)| a * x + b * y)
                .collect(),
        }
    }

    pub fn max_abs(&self) -> f64 {
        self.c.iter().fold(0.0_f64, |m, x| m.max(x.abs()))
    }

    /// Each coefficient's absolute value.
    fn abs(&self) -> Self {
        Self {
            p: self.p,
            q: self.q,
            c: self.c.iter().map(|x| x.abs()).collect(),
        }
    }

    /// Each coefficient times `s`.
    fn scaled(&self, s: f64) -> Self {
        Self {
            p: self.p,
            q: self.q,
            c: self.c.iter().map(|x| x * s).collect(),
        }
    }
}

/// Whether `form` lies on `a`: on every Bézier patch, every Bernstein coefficient of the
/// implicit equation in the patch's homogeneous coordinates `(X W, W)` (`X` from the
/// surface's origin) is within the rounding of computing it, `gamma_K` times the size of
/// its terms, `K` four times the operations of the products of the equation's degree d
/// (`K = 4 d (p + 1) (q + 1) + 16`), the stored points a few ulps each. One factor of that
/// size is the absolute one, `|H| + |O| W`: the points are stored, and moved to `O`, in
/// absolute coordinates, so a patch far from the origin is known only to the rounding there,
/// however small it is (a 1.8 mm hole at (150, 150) holds its points to ulp(150)).
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bézier decomposition.
pub fn lies_on(form: &BSplineSurface, a: &Implicit) -> Result<bool> {
    every_patch_on(form, a, OP)
}

/// Not upstream (#30689): whether `form` lies on the conic section `c`, as [`lies_on`] proves it
/// lies on an analytic surface: every Bernstein coefficient of `c`'s equation on every Bézier
/// patch within the rounding of computing it.
///
/// # Errors
///
/// `SM_ERR` without NURB data; `InvalidInput` for a section or stored control value that is not
/// a number; those of the Bézier decomposition.
pub fn lies_on_conic(form: &BSplineSurface, c: &ConicSection) -> Result<bool> {
    // A control point that is not a number, a weight that is not positive (no point where the
    // homogeneous denominator vanishes), or a section origin that is not a number lies on no
    // section: checked on the stored values first, since an axis the section does not read is
    // set aside patch by patch below, and without a size bound, so a long finite extent the
    // section ignores is still left to the residual (#30695 review). A section weight whose
    // `4 w^2` is not a normal double (it underflows or overflows) is refused too: the residual
    // reads that product, and once rounded to zero it would hold on patches off the conic.
    // A surface with no NURBS data goes on to the traversal, which reports it.
    //
    // Values that are not numbers (in the section or the stored controls) are a typed invalid
    // input, so a caller can tell them from finite geometry that is not on the section (#30695
    // review); finite data the check cannot certify (a weight not positive, a `4 w^2` that is
    // not normal) is `Ok(false)`.
    let finite3 = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
    let (origin, weight, forms_finite) = match *c {
        ConicSection::Sweep {
            origin,
            weight,
            forms,
            offsets,
        } => (
            origin,
            weight,
            forms.into_iter().all(finite3) && offsets.iter().all(|o| o.is_finite()),
        ),
        ConicSection::Turn {
            origin,
            axis,
            weight,
            forms,
        } => (
            origin,
            weight,
            finite3(axis) && forms.iter().flatten().all(|f| f.is_finite()),
        ),
    };
    let weight_of = |c: &crate::nurbs::math::CPoint| if c.w == NOW { 1.0 } else { c.w };
    let finite_control = |c: &crate::nurbs::math::CPoint| {
        let z = if c.z == NOZ { 0.0 } else { c.z };
        c.x.is_finite() && c.y.is_finite() && z.is_finite() && weight_of(c).is_finite()
    };
    if let Some(nurb) = form.gw_nurb() {
        let finite = finite3(origin)
            && weight.is_finite()
            && forms_finite
            && nurb.rows().flatten().all(finite_control);
        if !finite {
            return Err(SolidError::invalid_input(
                OP_CONIC,
                "a section or control point value that is not a number",
            ));
        }
        let checkable = (4.0 * weight * weight).is_normal()
            && nurb.rows().flatten().all(|c| weight_of(c) > 0.0);
        if !checkable {
            return Ok(false);
        }
        // The residual is homogeneous of degree 2 in the patch's `(X W, W)`: where the weights
        // are tiny, every product of two coordinates underflows, and each coefficient reads
        // zero within the underflow allowance however far the patch lies off the conic
        // (weights 1e-170 turn a point with F = 1 into coefficients of 1e-340, #30695 review).
        // A net whose least weight squared, times the double's epsilon, is not a normal double
        // is not certified. The canonical constructor keeps weights in [`WEIGHT_MIN`,
        // `WEIGHT_MAX`], but a net built with `from_nurb` is not checked there. The Bézier
        // patches' weights are convex combinations of the net's, so none is smaller, and a
        // product of two of them stays 2^52 above the least normal.
        let least = nurb
            .rows()
            .flatten()
            .map(weight_of)
            .fold(f64::INFINITY, f64::min);
        if !(least * least * f64::EPSILON).is_normal() {
            return Ok(false);
        }
        // Every coefficient's rounding is set at the scale of the heavy end of a patch, while
        // at its light end the coefficient is `W^d F`, `d` the residual's degree in the
        // weights (2 for a sweep, 4 for a turn's quartic; a turn even in rho, as a sphere's,
        // checks the quadratic `G` and is held to the same, stricter cap): with weights 1e-20 and 1 the strip
        // of the test below, 4 off the section at its light end, read `1e-40 x 4` against a
        // radius of 1e-31 and passed (#30695 review). What the check accepts at the light end
        // is the heavy end's rounding times `(wmax / least)^d`. That factor is capped at 2^13,
        // and a net past it is not certified: a conservative refusal, which keeps the
        // check's allowance within a fixed multiple of the rounding it computes. It is not a
        // bound on distance (the check bounds the residual, as for any weights). A sweep's
        // net then takes weights up to 2^6.5 apart, and a turn's up to 2^3.25.
        let heaviest = nurb.rows().flatten().map(weight_of).fold(0.0_f64, f64::max);
        let degree = match *c {
            ConicSection::Sweep { .. } => 2,
            ConicSection::Turn { .. } => 4,
        };
        let amplification = det::powi(heaviest / least, degree);
        if amplification.is_nan() || amplification > pow2(13) {
            return Ok(false);
        }
        // A bound on the work (#30695 review): a conic section swept along a line is of
        // degrees (2, 1) and one turned about an axis (2, 2); up to two degree elevations
        // each way are taken, and a higher degree is not certified here. A clamped
        // degree-17 patch would square a degree-34 polynomial per product, about 10^7
        // operations a patch, with nothing to stop it.
        let (p, q) = nurb.degrees();
        if p > CONIC_DEGREE_MAX || q > CONIC_DEGREE_MAX {
            return Ok(false);
        }
        // The residual scales the forms by a power of two near the largest; a nonzero one so
        // much smaller that its scaled value is not a normal double would be read as zero, and
        // a strip off the conic could pass (forms of 1 and 1e-200 against 1e200, #30695
        // review). Such a section is not certified.
        if !c.forms_survive_scaling() {
            return Ok(false);
        }
        // A turn's residual squares its radial forms before `rho^2` multiplies them back: a
        // nonzero one whose square, scaled as the residual scales it, falls below the normal
        // range reads zero, and a patch far off passed (forms of 2^-601 at 2^600 from the axis,
        // #30695 review). Such a turn is not certified.
        if !c.radial_forms_resolved() {
            return Ok(false);
        }
    }
    every_patch_on(form, c, OP_CONIC)
}

/// The least subnormal double, 2^-1074: a product that underflows is off by at most half of
/// it, an error no bound relative to the result holds (Higham, Accuracy and Stability of
/// Numerical Algorithms, 2002, §2.1, the model with underflow).
pub const UNDERFLOW: f64 = 5e-324;

/// The highest degree each way [`lies_on_conic`] certifies: a conic sweep's or turn's own
/// degrees (2, 1) or (2, 2), elevated twice.
const CONIC_DEGREE_MAX: usize = 4;

/// An equation a Bézier patch's points are checked against: its residual on a patch of degrees
/// `p`, `q` with control points `points` (row by row, homogeneous where rational).
trait PatchEquation {
    fn residual<'a>(
        &self,
        p: usize,
        q: usize,
        points: impl Iterator<Item = &'a crate::nurbs::math::CPoint>,
    ) -> Residual;
}

impl PatchEquation for Implicit {
    fn residual<'a>(
        &self,
        p: usize,
        q: usize,
        points: impl Iterator<Item = &'a crate::nurbs::math::CPoint>,
    ) -> Residual {
        bezier_residual(p, q, points, self)
    }
}

/// [`lies_on`] and [`lies_on_conic`]: every Bézier patch of `form`'s residual of `e` within its
/// rounding.
fn every_patch_on(form: &BSplineSurface, e: &impl PatchEquation, op: &'static str) -> Result<bool> {
    let nurb = form.gw_nurb().ok_or_else(|| {
        Failure::new(op, SurfaceFailure::NoNurb)
            .with_status(SM_ERR)
            .into_error()
    })?;
    for row in decompose_to_bez(nurb)? {
        for patch in row {
            let (p, q) = patch.degrees();
            if !e.residual(p, q, patch.rows().flatten()).within() {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Not upstream (#30689): the section of a fillet of two distances, the rational quadratic
/// through its feet, tangent there to the faces, its middle control point where the tangents
/// meet and its middle weight `w` (Piegl and Tiller, The NURBS Book, 1997, §7.2). In the
/// section's plane the barycentric coordinates `t` of its control triangle (foot, corner, foot)
/// meet `t_1^2 = 4 w^2 t_0 t_2` on it, a conic of the triangle's plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ConicSection {
    /// Between two planes, swept along the line they meet in: `t_i = forms[i] . X + offsets[i]`
    /// with `X` from `origin` (each form square to the line).
    Sweep {
        /// The triangle's corner.
        origin: Vec3,
        /// Each barycentric coordinate's gradient.
        forms: [Vec3; 3],
        /// Each barycentric coordinate at `origin`.
        offsets: [f64; 3],
        /// The middle weight `w`.
        weight: f64,
    },
    /// Turned about the unit `axis` through `origin`: in the half-plane of `rho` (from the
    /// axis) and `z` (along it from `origin`), `t_i = a_i rho + b_i z + c_i` (`forms[i] = [a_i,
    /// b_i, c_i]`). Writing `t_1^2 - 4 w^2 t_0 t_2 = G + rho H` with `G`, `H` polynomial in
    /// `X`, the surface is `G^2 = rho^2 H^2` (`rho^2 = |X|^2 - (X . axis)^2`), the conic and its
    /// mirror image across the axis, as the torus's equation holds both its circles.
    Turn {
        /// A point of the axis, where `z` is 0.
        origin: Vec3,
        /// The unit axis.
        axis: Vec3,
        /// Each barycentric coordinate's `[a, b, c]`.
        forms: [[f64; 3]; 3],
        /// The middle weight `w`.
        weight: f64,
    },
}

impl ConicSection {
    /// A first-order estimate of how far `x` is from the surface, `|F| / |grad F|` of the
    /// section's equation in its plane: exact to first order near the surface and 0 on it (the
    /// distance to a conic needs a quartic's roots). A turn holds the conic and its mirror image
    /// across the axis, so `x` is taken at `rho` and at `-rho` in the half-plane, and the nearer
    /// branch counts.
    #[must_use]
    pub fn distance(&self, x: Vec3) -> f64 {
        let d = self.distance_scaled(x, None);
        if d.is_finite() {
            return d;
        }
        // Forms near f64::MAX, or a query whose affine values or radius pass it, overflow
        // before `first_order` can scale (#30695 review). The query and the origin are scaled
        // by `sv`, a power of two, and `distance_scaled` brings the terms back to about 1.
        // Ordinary inputs never reach this.
        let origin = match *self {
            Self::Sweep { origin, .. } | Self::Turn { origin, .. } => origin,
        };
        let largest = |v: Vec3| v.x.abs().max(v.y.abs()).max(v.z.abs());
        let sv = power_of_two_near(1.0 / largest(x).max(largest(origin)));
        self.distance_scaled(x, Some(sv))
    }

    /// Whether every nonzero form and offset stays a normal double once scaled by the power of
    /// two near the largest ([`lies_on_conic`]'s residual scales them so).
    fn forms_survive_scaling(&self) -> bool {
        let m = power_of_two_near(1.0 / self.largest_form());
        let ok = |v: f64| v == 0.0 || (m * v).is_normal();
        match *self {
            Self::Sweep { forms, offsets, .. } => forms
                .iter()
                .flat_map(|v| [v.x, v.y, v.z])
                .chain(offsets)
                .all(ok),
            Self::Turn { forms, .. } => forms.iter().flatten().copied().all(ok),
        }
    }

    /// Whether every nonzero radial form of a turn, scaled by the power of two near the
    /// largest form, keeps its square times `4 w^2` and the double's epsilon a normal double
    /// ([`lies_on_conic`]). A sweep has no radial forms: true.
    fn radial_forms_resolved(&self) -> bool {
        let Self::Turn { forms, weight, .. } = *self else {
            return true;
        };
        let m = power_of_two_near(1.0 / self.largest_form());
        let k = 4.0 * weight * weight;
        forms.iter().all(|[a, _, _]| {
            let x = m * a;
            *a == 0.0 || (k * x * x * f64::EPSILON).is_normal()
        })
    }

    /// The largest magnitude among the section's forms and offsets.
    fn largest_form(&self) -> f64 {
        match *self {
            Self::Sweep { forms, offsets, .. } => forms
                .iter()
                .flat_map(|v| [v.x, v.y, v.z])
                .chain(offsets)
                .fold(0.0_f64, |a, v| a.max(v.abs())),
            Self::Turn { forms, .. } => forms.iter().flatten().fold(0.0_f64, |a, v| a.max(v.abs())),
        }
    }

    /// [`Self::distance`] with the query and the origin scaled by `scale` (a power of two), or
    /// the plain estimate for `None`. Scaled, each barycentric coordinate becomes `sv t` and
    /// `F / |grad F|` scales by `sv`, which is divided out. The coordinates and gradients are
    /// [`Wide`] numbers from the forms on, so no product, sum or cancellation loses a term to
    /// the range of a double (#30695 review).
    fn distance_scaled(&self, x: Vec3, scale: Option<f64>) -> f64 {
        let sv = scale.unwrap_or(1.0);
        let wide = |v: Vec3| [Wide::of(v.x), Wide::of(v.y), Wide::of(v.z)];
        let d = match *self {
            Self::Sweep {
                origin,
                forms,
                offsets,
                weight,
            } => {
                let v = x * sv - origin * sv;
                // each affine value kept with its own exponent: `B y` of 2^-1200 is no zero
                let t = |f: Vec3, o: f64| {
                    let ([fx, fy, fz], [vx, vy, vz]) = (wide(f), wide(v));
                    fx.mul(vx)
                        .add(fy.mul(vy))
                        .add(fz.mul(vz))
                        .add(Wide::of(o).mul(Wide::of(sv)))
                };
                let ([f0, f1, f2], [o0, o1, o2]) = (forms, offsets);
                first_order([t(f0, o0), t(f1, o1), t(f2, o2)], forms.map(wide), weight)
            }
            Self::Turn {
                origin,
                axis,
                forms,
                weight,
            } => {
                let v = x * sv - origin * sv;
                let z = v.dot(axis);
                // the radius as the length of `v x axis`, not of `v - axis z`: far along the
                // axis that subtraction puts the axial rounding into the radial vector
                // (#30695 review); scaled, so a radius past sqrt(f64::MAX) does not overflow
                let across = v.cross(axis);
                // a cross product past f64::MAX is no zero radius: unscaled, the scaled
                // retry in [`Self::distance`] takes it (#30695 review)
                if !(across.x.is_finite() && across.y.is_finite() && across.z.is_finite()) {
                    return f64::INFINITY;
                }
                let rho = across.length_and_unit().map_or(0.0, |(length, _)| length);
                let at = |r: f64| {
                    let term = |a: f64, b: f64, c: f64| {
                        Wide::of(a)
                            .mul(Wide::of(r))
                            .add(Wide::of(b).mul(Wide::of(z)))
                            .add(Wide::of(c).mul(Wide::of(sv)))
                    };
                    first_order(
                        forms.map(|[a, b, c]| term(a, b, c)),
                        forms.map(|[a, b, _]| [Wide::of(a), Wide::of(b), Wide::of(0.0)]),
                        weight,
                    )
                };
                at(rho).min(at(-rho))
            }
        };
        d / sv
    }
}

/// `|F| / |grad F|` of `t_1^2 - 4 w^2 t_0 t_2` from the barycentric coordinates `t` and their
/// gradients `g` ([`ConicSection::distance`]).
///
/// Worked out in [`Wide`] numbers, each with its binary exponent kept apart from the double, so
/// no product, sum or quotient over- or underflows whatever the weight, the forms or the query:
/// a subnormal weight (1e-310) or `f64::MIN_POSITIVE` keeps its exponent in `4 w^2`, and a
/// gradient term that `t` multiplies by zero sets no scale for the others (forms of 2^1020
/// beside 2^-10). Only the final quotient is rounded to a double (#30695 review). Each term
/// keeps the rounding of one double operation, as before.
fn first_order(t: [Wide; 3], g: [[Wide; 3]; 3], weight: f64) -> f64 {
    let finite = |w: &Wide| w.m.is_finite();
    if !(t.iter().all(finite) && g.iter().flatten().all(finite) && weight.is_finite()) {
        return f64::INFINITY;
    }
    let ([t0, t1, t2], [g0, g1, g2]) = (t, g);
    let w = Wide::of(weight);
    let k = Wide::of(4.0).mul(w).mul(w);
    let f = t1.mul(t1).sub(k.mul(t0).mul(t2)).abs();
    // grad F = 2 t_1 g_1 - k (t_2 g_0 + t_0 g_2), one component at a time, each with its own
    // exponent through the cancellation: X terms of 2^1000 that cancel leave a Y term of
    // 2^-101 whole (#30695 review)
    let (two_t1, k_t2, k_t0) = (Wide::of(2.0).mul(t1), k.mul(t2), k.mul(t0));
    let component = |a: Wide, b: Wide, c: Wide| b.mul(two_t1).sub(a.mul(k_t2)).sub(c.mul(k_t0));
    let ([x0, y0, z0], [x1, y1, z1], [x2, y2, z2]) = (g0, g1, g2);
    let grad = wide_length([
        component(x0, x1, x2),
        component(y0, y1, y2),
        component(z0, z1, z2),
    ]);
    if grad.m == 0.0 {
        // no gradient: `F` itself
        return f.value();
    }
    f.div(grad).value()
}

/// The length of a vector of [`Wide`] components: each brought to the largest exponent among
/// the nonzero ones only now, after any cancellation, so a component more than 2^1022 times
/// smaller than the largest is all that rounds away.
fn wide_length(v: [Wide; 3]) -> Wide {
    let Some(top) = v.iter().filter(|w| w.m != 0.0).map(|w| w.e).max() else {
        return Wide::of(0.0);
    };
    let squares: f64 = v
        .iter()
        .map(|w| {
            let x = ldexp(w.m, w.e.saturating_sub(top));
            x * x
        })
        .sum();
    Wide::normal(squares.sqrt(), top)
}

/// A number `m 2^e` with `|m|` in [1, 2), or zero (`m` 0, `e` 0): [`first_order`]'s terms with
/// their exponents kept apart, as in counting-mode arithmetic (Hauser, "Handling floating-point
/// exceptions in numeric programs", ACM TOPLAS 18(2), 1996), so they never leave the range of
/// a double before the last step.
#[derive(Debug, Clone, Copy)]
struct Wide {
    m: f64,
    e: i32,
}

impl Wide {
    /// `x`, exactly; a value that is not finite is kept as it is.
    fn of(x: f64) -> Self {
        let (m, e) = split(x);
        Self { m, e }
    }

    /// `m 2^e` brought back to the form (`m` may be any finite double).
    fn normal(m: f64, e: i32) -> Self {
        let w = Self::of(m);
        if w.m == 0.0 {
            return Self { m: 0.0, e: 0 };
        }
        Self {
            m: w.m,
            e: w.e.saturating_add(e),
        }
    }

    fn mul(self, o: Self) -> Self {
        Self::normal(self.m * o.m, self.e.saturating_add(o.e))
    }

    /// `self / o` for a nonzero `o`.
    fn div(self, o: Self) -> Self {
        Self::normal(self.m / o.m, self.e.saturating_sub(o.e))
    }

    fn neg(self) -> Self {
        Self {
            m: -self.m,
            e: self.e,
        }
    }

    fn abs(self) -> Self {
        Self {
            m: self.m.abs(),
            e: self.e,
        }
    }

    /// `self - o`, both brought to the larger exponent first: the smaller loses only what
    /// falls below the larger's last bit, as in a plain subtraction.
    fn sub(self, o: Self) -> Self {
        if o.m == 0.0 {
            return self;
        }
        if self.m == 0.0 {
            return o.neg();
        }
        let top = self.e.max(o.e);
        Self::normal(
            ldexp(self.m, self.e.saturating_sub(top)) - ldexp(o.m, o.e.saturating_sub(top)),
            top,
        )
    }

    fn add(self, o: Self) -> Self {
        self.sub(o.neg())
    }

    /// The double nearest, infinite or zero where the value leaves the range.
    fn value(self) -> f64 {
        ldexp(self.m, self.e)
    }
}

/// `x` as `(m, e)` with `x = m 2^e` and `|m|` in [1, 2), exactly, subnormals included; `(x, 0)`
/// for zero or a value that is not finite.
fn split(x: f64) -> (f64, i32) {
    if x == 0.0 || !x.is_finite() {
        return (x, 0);
    }
    if !x.is_normal() {
        // 2^64 brings every subnormal to a normal double, exactly
        let (m, e) = split(x * pow2(64));
        return (m, e.saturating_sub(64));
    }
    let bits = x.to_bits();
    let field = i32::try_from((bits >> 52) & 0x7ff).unwrap_or(1023);
    let m = f64::from_bits((bits & !(0x7ff_u64 << 52)) | (1023_u64 << 52));
    (m, field.saturating_sub(1023))
}

/// `m 2^e`, by steps of 2^1000 that are exact while the result is in range, so it is rounded
/// once, where it leaves the normal range (to a subnormal, zero or infinity).
fn ldexp(m: f64, e: i32) -> f64 {
    let (mut m, mut e) = (m, e);
    while e > 1000 && m.is_finite() && m != 0.0 {
        m *= pow2(1000);
        e = e.saturating_sub(1000);
    }
    while e < -1000 && m != 0.0 {
        m *= pow2(-1000);
        e = e.saturating_add(1000);
    }
    if m == 0.0 || !m.is_finite() {
        return m;
    }
    m * pow2(e)
}

/// `2^e` for `e` in [-1022, 1023], exactly; 1 outside it (never asked for by [`ldexp`]).
fn pow2(e: i32) -> f64 {
    match u64::try_from(e.saturating_add(1023)) {
        Ok(field) if (1..=2046).contains(&field) => f64::from_bits(field << 52),
        _ => 1.0,
    }
}

impl PatchEquation for ConicSection {
    /// The section's equation on the patch, each Bernstein coefficient with a bound on its error
    /// worked out alongside it ([`Bounded`]): from the stored points, the forms and the weight,
    /// each known to a few ulps, through every product and sum, so no size of the terms is
    /// derived by hand. Coordinates and forms are first scaled by powers of two, exactly, so no
    /// product overflows (#30689 review).
    fn residual<'a>(
        &self,
        p: usize,
        q: usize,
        points: impl Iterator<Item = &'a crate::nurbs::math::CPoint>,
    ) -> Residual {
        let points: Vec<&crate::nurbs::math::CPoint> = points.collect();
        // A turn's section far along its axis from `origin` is checked from a point of the
        // axis level with the patch: `t_i = a_i rho + b_i z + c_i` loses the cancellation of
        // its axial terms at `z ~ D` otherwise (#30695 review). Moved by `z0`, the forms keep
        // their meaning with `c_i + b_i z0`, and the rounded new origin is off the exact one by
        // `shift` per coordinate, carried as an error of every point.
        let (origin, z0, shift) = match *self {
            Self::Sweep { origin, .. } => (origin, 0.0, [0.0; 3]),
            Self::Turn { origin, axis, .. } => match level_with(&points, origin, axis) {
                Some(z0) => {
                    let along = axis * z0;
                    let shift = [
                        (origin.x, along.x),
                        (origin.y, along.y),
                        (origin.z, along.z),
                    ]
                    .map(|(o, a)| gamma(3) * (o.abs() + a.abs()));
                    (origin + along, z0, shift)
                }
                None => (origin, 0.0, [0.0; 3]),
            },
        };
        let Moved {
            xs,
            ws,
            size,
            absolute,
            absolutes,
            wmax,
            ..
        } = moved(p, q, points.into_iter(), origin);
        // the axes the equation reads: a sweep reads only those its forms have a component
        // along; a turn reads all three (its rho)
        let read: [bool; 3] = match *self {
            Self::Sweep { forms, .. } => {
                [0, 1, 2].map(|c| forms.iter().any(|v| [v.x, v.y, v.z].get(c) != Some(&0.0)))
            }
            Self::Turn { .. } => [true; 3],
        };
        // the homogeneous coordinates scaled by one power of two: the equation is homogeneous
        // in them, so its zero set is the same. The scale comes from the coordinates it reads:
        // an axis it does not read (a sweep's long extrusion) must not shrink the others until
        // their products underflow to a zero coefficient with a zero radius (#30695 review)
        let used = xs
            .iter()
            .zip(read)
            .filter(|(_, r)| *r)
            .fold(0.0_f64, |a, (x, _)| a.max(x.max_abs()));
        // the forms, each scaled by `m` (a power of two) to a largest term of about 1; a
        // turn's constant terms are `c_i + b_i z0` from the level of the patch
        // (a sweep has none: zeros, unread)
        let turn_forms = match *self {
            Self::Sweep { .. } => [[Scalar::exact(0.0); 3]; 3],
            Self::Turn { forms, .. } => forms.map(|[a, b, c]| {
                [
                    Scalar::near(a),
                    Scalar::near(b),
                    Scalar::near(c).add(Scalar::near(b).mul(Scalar::exact(z0))),
                ]
            }),
        };
        let m = power_of_two_near(
            1.0 / match *self {
                Self::Sweep { forms, offsets, .. } => forms
                    .iter()
                    .flat_map(|v| [v.x, v.y, v.z])
                    .chain(offsets)
                    .fold(0.0_f64, |a, v| a.max(v.abs())),
                Self::Turn { .. } => turn_forms
                    .iter()
                    .flatten()
                    .fold(0.0_f64, |a, v| a.max(v.v.abs())),
            },
        );
        // One scale for the coordinates, from the size of the barycentric terms they make, not
        // of the coordinates alone: forms of 1e-200 against coordinates of 1e200 make terms of
        // 1, which a scale from the coordinates took to 1e-200 and their products to zero, so
        // a patch off the conic passed (#30695 review). Capped, so no scaled coordinate (nor a
        // turn's squared one) overflows where a form is tiny.
        let (terms, cap) = match *self {
            Self::Sweep { forms, offsets, .. } => (
                forms
                    .iter()
                    .zip(offsets)
                    .map(|(f, o)| {
                        [f.x, f.y, f.z]
                            .iter()
                            .zip(&xs)
                            .map(|(c, x)| (m * c).abs() * x.max_abs())
                            .sum::<f64>()
                            + (m * o).abs() * wmax
                    })
                    .fold(0.0_f64, f64::max),
                det::powi(2.0, 1000),
            ),
            // |rho| and |z| are at most sqrt 3 `used`, under 2 `used`
            Self::Turn { .. } => (
                turn_forms
                    .iter()
                    .map(|[a, b, c]| {
                        ((m * a.v).abs() + (m * b.v).abs()) * 2.0 * used + (m * c.v).abs() * wmax
                    })
                    .fold(0.0_f64, f64::max),
                det::powi(2.0, 500),
            ),
        };
        let by_coordinates = power_of_two_near(1.0 / used.max(wmax));
        let s = if terms.is_finite() && terms > 0.0 {
            power_of_two_near(1.0 / terms).min(by_coordinates * cap)
        } else {
            by_coordinates
        };
        // Every nonzero term `form x coordinate`, at its largest on the patch and scaled, must
        // keep its square times `4 w^2` and the double's epsilon a normal double: a term whose
        // square underflows adds nothing the coefficients resolve, and where it is all the
        // equation has left, a patch far off passed (a turn's radial forms of 2^-600 beside 1,
        // at rho in [1, 2], #30695 review). Worked out with the exponents kept apart, so the
        // test itself does not underflow. Such a patch is not certified.
        let unresolved = {
            let weight = match *self {
                Self::Sweep { weight, .. } | Self::Turn { weight, .. } => weight,
            };
            let k = Wide::of(4.0)
                .mul(Wide::of(weight))
                .mul(Wide::of(weight))
                .mul(Wide::of(f64::EPSILON));
            let term = |form: f64, reach: f64| {
                Wide::of(m)
                    .mul(Wide::of(form))
                    .mul(Wide::of(reach))
                    .mul(Wide::of(s))
            };
            let lost = |t: Wide| t.m != 0.0 && !k.mul(t).mul(t).value().is_normal();
            match *self {
                Self::Sweep { forms, offsets, .. } => forms.iter().zip(offsets).any(|(f, o)| {
                    [f.x, f.y, f.z]
                        .iter()
                        .zip(&xs)
                        .zip(read)
                        .any(|((c, x), r)| r && lost(term(*c, x.max_abs())))
                        || lost(term(o, wmax))
                }),
                Self::Turn { .. } => turn_forms.iter().any(|[a, b, c]| {
                    lost(term(a.v, 2.0 * used))
                        || lost(term(b.v, 2.0 * used))
                        || lost(term(c.v, wmax))
                }),
            }
        };
        let xb: [Bounded; 3] = [0, 1, 2].map(|c| {
            if read.get(c) == Some(&false) {
                // not read: zero, so a scaled huge extent cannot overflow into a 0 x inf term
                return Bounded::with_radius(ws.scaled(0.0), 0.0);
            }
            let x = xs.get(c).map_or_else(|| ws.scaled(0.0), |x| x.scaled(s));
            // each stored coordinate a few ulps off at its absolute size, then moved to `O`;
            // a turn's origin moved level with the patch is off by `shift` more, times W
            let moved_by = shift.get(c).copied().unwrap_or(0.0) * wmax * (1.0 + gamma(2));
            let r = gamma(8) * s * absolutes.get(c).copied().unwrap_or(absolute) + s * moved_by;
            Bounded::with_radius(x, r)
        });
        let wb = {
            let w = ws.scaled(s);
            let r: Vec<f64> = w.c.iter().map(|v| gamma(4) * v.abs()).collect();
            Bounded { v: w, r }
        };
        let least_weight = ws.c.iter().copied().fold(f64::INFINITY, f64::min);
        let k = {
            let w = Scalar::near(match *self {
                Self::Sweep { weight, .. } | Self::Turn { weight, .. } => weight,
            });
            w.mul(w).mul(Scalar::exact(4.0))
        };
        let (f, slack, degree) = match *self {
            Self::Sweep { forms, offsets, .. } => {
                let t = |v: Vec3, o: f64| {
                    let [x, y, z] = &xb;
                    x.combine(Scalar::near(m * v.x), y, Scalar::near(m * v.y))
                        .combine(Scalar::exact(1.0), z, Scalar::near(m * v.z))
                        .combine(Scalar::exact(1.0), &wb, Scalar::near(m * o))
                };
                let [f0, f1, f2] = forms;
                let [o0, o1, o2] = offsets;
                let (t0, t1, t2) = (t(f0, o0), t(f1, o1), t(f2, o2));
                (
                    t1.mul(&t1)
                        .combine(Scalar::exact(1.0), &t0.mul(&t2), k.neg()),
                    0.0,
                    2,
                )
            }
            Self::Turn { axis, .. } => {
                let [x, y, z] = &xb;
                let along = x
                    .combine(Scalar::near(axis.x), y, Scalar::near(axis.y))
                    .combine(Scalar::exact(1.0), z, Scalar::near(axis.z));
                let one = Scalar::exact(1.0);
                // rho^2 from the components square to the axis, never |x|^2 - along^2: there the
                // radial part is the small difference of two large squares, and their rounding
                // hides it (a strip far along the axis of a long, thin turn passed off its section,
                // #30695 review). On an axis along a coordinate axis, `along` drops out of two of them.
                let perp = |c: &Bounded, a: f64| c.combine(one, &along, Scalar::near(a).neg());
                let (px, py, pz) = (perp(x, axis.x), perp(y, axis.y), perp(z, axis.z));
                let rho2 =
                    px.mul(&px)
                        .combine(one, &py.mul(&py), one)
                        .combine(one, &pz.mul(&pz), one);
                let [[a0, b0, c0], [a1, b1, c1], [a2, b2, c2]] =
                    turn_forms.map(|f| f.map(|v| Scalar::exact(m).mul(v)));
                // t_i = a_i rho + M_i, M_i = b_i z + c_i W
                let mi = |b: Scalar, c: Scalar| along.combine(b, &wb, c);
                let (m0, m1, m2) = (mi(b0, c0), mi(b1, c1), mi(b2, c2));
                let g = rho2
                    .combine(a1.mul(a1).sub(k.mul(a0).mul(a2)), &m1.mul(&m1), one)
                    .combine(one, &m0.mul(&m2), k.neg());
                let h = m1
                    .combine(a1.mul(Scalar::exact(2.0)), &m2, k.mul(a0).neg())
                    .combine(one, &m0, k.mul(a2).neg());
                // H = hz z + hw W. Where both vanish within their bounds (a section whose turn
                // is even in rho, as a circle about a centre on the axis: a sphere), the section
                // is G + rho H = 0 with rho H within `slack`, so G itself is checked: squared, a
                // patch 1e-7 off would pass (G^2 ~ 1e-14 under the quartic's rounding).
                let hz = a1
                    .mul(b1)
                    .mul(Scalar::exact(2.0))
                    .sub(k.mul(a0.mul(b2).add(a2.mul(b0))));
                let hw = a1
                    .mul(c1)
                    .mul(Scalar::exact(2.0))
                    .sub(k.mul(a0.mul(c2).add(a2.mul(c0))));
                if hz.vanishes() && hw.vanishes() {
                    // |rho| <= √3 size and |z| <= √3 size, both under 2 size (scaled by `s`)
                    let ss = s * size;
                    let slack = 2.0 * ss * (2.0 * ss * hz.magnitude() + s * wmax * hw.magnitude());
                    (g, slack * (1.0 + gamma(8)), 2)
                } else {
                    (
                        g.mul(&g).combine(one, &rho2.mul(&h.mul(&h)), one.neg()),
                        0.0,
                        4,
                    )
                }
            }
        };
        // an unresolved term bounds nothing: every coefficient's rounding is infinite
        let radii: Vec<f64> =
            f.r.iter()
                .map(|r| if unresolved { f64::INFINITY } else { r + slack })
                .collect();
        let tol = radii.iter().copied().fold(0.0_f64, f64::max);
        Residual {
            degree,
            coefficients: f.v.c,
            radii,
            tol,
            absolute,
            wmax,
            least_weight,
        }
    }
}

/// Where along `axis` from `origin` a patch lies, when it is far from `origin` against its own
/// length along the axis (more than four times it): the middle of the stored points' range,
/// or `None` (a point at infinity, a weight not positive, values that are not numbers, or a
/// patch near `origin`, which is checked from `origin` as before).
fn level_with(points: &[&crate::nurbs::math::CPoint], origin: Vec3, axis: Vec3) -> Option<f64> {
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for c in points {
        let w = if c.w == NOW { 1.0 } else { c.w };
        if !(w > 0.0 && w.is_finite()) {
            return None;
        }
        let z = if c.z == NOZ { 0.0 } else { c.z };
        let along = (Vec3::new(c.x / w, c.y / w, z / w) - origin).dot(axis);
        if !along.is_finite() {
            return None;
        }
        low = low.min(along);
        high = high.max(along);
    }
    let middle = low * 0.5 + high * 0.5;
    (middle.is_finite() && middle.abs() > 4.0 * (high - low)).then_some(middle)
}

/// `2^e` nearest `x` from below for a positive finite `x`, else 1: a scale that rounds nothing.
fn power_of_two_near(x: f64) -> f64 {
    if !(x.is_finite() && x > 0.0) {
        return 1.0;
    }
    let mut s = 1.0_f64;
    // at most about 1074 halvings or doublings: the exponent range of a double
    while s * 2.0 <= x && s < f64::MAX / 2.0 {
        s *= 2.0;
    }
    while s > x && s > f64::MIN_POSITIVE {
        s *= 0.5;
    }
    s
}

/// A number and a bound on its error (midpoint and radius), for the constants of a section's
/// equation: each operation adds the error its operands carry into it and its own rounding.
#[derive(Debug, Clone, Copy)]
pub struct Scalar {
    pub v: f64,
    pub r: f64,
}

impl Scalar {
    /// A value known exactly.
    pub fn exact(v: f64) -> Self {
        Self { v, r: 0.0 }
    }

    /// A value computed elsewhere, known to a few ulps.
    fn near(v: f64) -> Self {
        Self {
            v,
            r: gamma(4) * v.abs(),
        }
    }

    fn neg(self) -> Self {
        Self {
            v: -self.v,
            r: self.r,
        }
    }

    pub fn mul(self, o: Self) -> Self {
        let v = self.v * o.v;
        // a product that underflows is off by up to half the least subnormal, which no
        // relative bound holds (#30695 review): [`UNDERFLOW`] per product
        let r = (self.v.abs() * o.r + self.r * o.v.abs() + self.r * o.r + gamma(1) * v.abs())
            * (1.0 + gamma(4))
            + 4.0 * UNDERFLOW;
        Self { v, r }
    }

    fn add(self, o: Self) -> Self {
        let v = self.v + o.v;
        Self {
            v,
            r: (self.r + o.r + gamma(1) * v.abs()) * (1.0 + gamma(4)),
        }
    }

    fn sub(self, o: Self) -> Self {
        self.add(o.neg())
    }

    /// Zero within its bound.
    fn vanishes(self) -> bool {
        self.v.abs() <= self.r
    }

    /// Its largest possible size.
    fn magnitude(self) -> f64 {
        (self.v.abs() + self.r) * (1.0 + gamma(2))
    }
}

/// A Bernstein polynomial with a bound on each coefficient's error (running error analysis:
/// Higham, Accuracy and Stability of Numerical Algorithms, 2002, ch. 3; Jeannerod and Rump,
/// "Improved error bounds for inner products in floating-point arithmetic", 2013): every
/// operation carries its operands' bounds into the result and adds its own rounding,
/// `gamma_n` times the sum of the absolute terms it adds, so the bound of each coefficient is
/// worked out with it, not derived by hand.
#[derive(Debug, Clone)]
struct Bounded {
    v: BPoly,
    r: Vec<f64>,
}

impl Bounded {
    fn with_radius(v: BPoly, r: f64) -> Self {
        let r = vec![r; v.c.len()];
        Self { v, r }
    }

    fn radii(&self) -> BPoly {
        BPoly {
            p: self.v.p,
            q: self.v.q,
            c: self.r.clone(),
        }
    }

    /// The product: `|a| r_b + r_a |b| + r_a r_b` carried, plus the product's own rounding (a
    /// binomial weight of up to some 60 operations, two products and the sum of the terms).
    fn mul(&self, o: &Self) -> Self {
        let v = self.v.mul(&o.v);
        let (a, b) = (self.v.abs(), o.v.abs());
        let (ra, rb) = (self.radii(), o.radii());
        let carried = a
            .mul(&rb)
            .combine(1.0, &ra.mul(&b), 1.0)
            .combine(1.0, &ra.mul(&rb), 1.0);
        let size = a.mul(&b);
        let n = (self.v.p + 1) * (self.v.q + 1) * (o.v.p + 1) * (o.v.q + 1) + 64;
        let g = gamma(n);
        // each of the up to `n` products of a coefficient and of its carried bound may
        // underflow, off by up to [`UNDERFLOW`] each, which no relative bound holds: a residual
        // whose products all underflow read 0 within 0, though it was not 0 (#30695 review)
        let eta = 4.0 * UNDERFLOW * f64::from(u32::try_from(n).unwrap_or(u32::MAX));
        let r = carried
            .c
            .iter()
            .zip(&size.c)
            .map(|(c, m)| (c + g * m) * (1.0 + g) + eta)
            .collect();
        Self { v, r }
    }

    /// `a self + b o`, of the same degrees.
    fn combine(&self, a: Scalar, o: &Self, b: Scalar) -> Self {
        let v = self.v.combine(a.v, &o.v, b.v);
        let r = self
            .v
            .c
            .iter()
            .zip(&self.r)
            .zip(o.v.c.iter().zip(&o.r))
            .map(|((x, rx), (y, ry))| {
                let size = (a.v * x).abs() + (b.v * y).abs();
                let carried =
                    a.v.abs() * rx + a.r * (x.abs() + rx) + b.v.abs() * ry + b.r * (y.abs() + ry);
                (carried + gamma(3) * size) * (1.0 + gamma(4)) + 8.0 * UNDERFLOW
            })
            .collect();
        Self { v, r }
    }
}

/// Whether the rational curve `curve` lies on `a`, as [`lies_on`] checks it of a surface:
/// on every Bézier segment (a patch of degrees `(p, 0)`), every Bernstein coefficient of the
/// implicit equation is within the rounding of computing it from the segment's control
/// points as they are stored. Nothing is sampled.
///
/// What it shows is that the segments' points are on `a` to the rounding of evaluating
/// the equation at part scale, not exact containment: the bound does not cover the
/// rounding of the Bézier decomposition (its knot insertion), nor of any trim or
/// construction that made `curve`; a curve moved off `a` by more than that rounding is
/// refused.
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bézier decomposition.
pub fn curve_lies_on(curve: &BSplineCurve, a: &Implicit) -> Result<bool> {
    let nurb = curve
        .nurb
        .as_ref()
        .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::CurveWithoutNurb))?;
    for seg in nurb.decompose_bez()? {
        if !bezier_on(seg.degree(), 0, seg.cpts().iter(), a) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The plane `form` lies on, certified by [`lies_on`]: through its first control point,
/// normal to the two of its control points' chords from there that span the most (the
/// farthest point, then the one farthest off that chord), so the normal is as well
/// conditioned as the net allows. `None` where the net spans no plane (its points on one
/// line) or does not lie on that one: a net off a plane by more than the rounding of its
/// stored points is no plane.
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of [`lies_on`].
pub fn plane_of_net(form: &BSplineSurface) -> Result<Option<Implicit>> {
    let (net, _, _) = euclidean_net(form)?;
    let points: Vec<Vec3> = net.into_iter().flatten().collect();
    let Some(&origin) = points.first() else {
        return Ok(None);
    };
    let far = |a: &&Vec3, b: &&Vec3| (**a - origin).length().total_cmp(&(**b - origin).length());
    let Some(&along) = points.iter().max_by(far) else {
        return Ok(None);
    };
    let chord = along - origin;
    let off = |a: &&Vec3, b: &&Vec3| {
        let (x, y) = (chord.cross(**a - origin), chord.cross(**b - origin));
        x.length().total_cmp(&y.length())
    };
    let Some(&across) = points.iter().max_by(off) else {
        return Ok(None);
    };
    let Ok(normal) = chord.cross(across - origin).unitize() else {
        return Ok(None);
    };
    let plane = Implicit::Plane { origin, normal };
    Ok(lies_on(form, &plane)?.then_some(plane))
}

/// A Bezier patch's control points `points` moved to `origin` in homogeneous coordinates
/// (`X W = H - O W`), as [`bezier_residual`] and the conic sections' residual read them, with
/// their sizes: the largest coordinate (`size`), the largest absolute homogeneous term of the
/// move (`absolute`, `|H| + |O| W`, at least `size`) and the largest weight.
struct Moved {
    xs: [BPoly; 3],
    ws: BPoly,
    size: f64,
    absolute: f64,
    /// `absolute` of each coordinate: a coordinate's stored points are known to the rounding at
    /// its own size, so a coordinate no form uses adds nothing (#30689 review)
    absolutes: [f64; 3],
    wmax: f64,
}

fn moved<'a>(
    p: usize,
    q: usize,
    points: impl Iterator<Item = &'a crate::nurbs::math::CPoint>,
    origin: Vec3,
) -> Moved {
    let mut x = [Vec::new(), Vec::new(), Vec::new()];
    let mut w = Vec::new();
    // the largest absolute homogeneous term of the move to O, `|H| + |O| W`: the
    // stored points are known to their rounding at this size, and the move rounds
    // at it, however near O they lie
    let mut absolute = 0.0_f64;
    let mut absolutes = [0.0_f64; 3];
    let om = origin.x.abs().max(origin.y.abs()).max(origin.z.abs());
    for c in points {
        // (stored weighted when rational: H, homogeneous either way)
        let wi = if c.w == NOW { 1.0 } else { c.w };
        // a net in the XY plane stores no Z: it is 0, as for the net's other readers
        // (#30695 review)
        let cz = if c.z == NOZ { 0.0 } else { c.z };
        let hm = c.x.abs().max(c.y.abs()).max(cz.abs());
        absolute = absolute.max(hm + om * wi.abs());
        for (a, (h, o)) in
            absolutes
                .iter_mut()
                .zip([(c.x, origin.x), (c.y, origin.y), (cz, origin.z)])
        {
            *a = a.max(h.abs() + o.abs() * wi.abs());
        }
        // X W = H - O W
        let xw = Vec3::new(c.x, c.y, cz) - origin * wi;
        x[0].push(xw.x);
        x[1].push(xw.y);
        x[2].push(xw.z);
        w.push(wi);
    }
    let poly = |c: Vec<f64>| BPoly { p, q, c };
    let [x0, x1, x2] = x;
    let (xs, ws) = ([poly(x0), poly(x1), poly(x2)], poly(w));
    let sizes = xs.each_ref().map(BPoly::max_abs);
    let size = sizes.iter().copied().fold(0.0_f64, f64::max);
    let absolute = absolute.max(size);
    for (a, s) in absolutes.iter_mut().zip(sizes) {
        *a = a.max(s);
    }
    let wmax = ws.max_abs();
    Moved {
        xs,
        ws,
        size,
        absolute,
        absolutes,
        wmax,
    }
}

/// The [`Residual`] of `a`'s equation over the Bézier patch of degrees `(p, q)` with
/// homogeneous points `points` (row by row).
fn bezier_residual<'a>(
    p: usize,
    q: usize,
    points: impl Iterator<Item = &'a crate::nurbs::math::CPoint>,
    a: &Implicit,
) -> Residual {
    let origin = match *a {
        Implicit::Plane { origin, .. } | Implicit::Cone { origin, .. } => origin,
        Implicit::Sphere { centre, .. } | Implicit::Torus { centre, .. } => centre,
    };
    let Moved {
        xs,
        ws,
        size,
        absolute,
        wmax,
        ..
    } = moved(p, q, points, origin);
    let dot = |v: Vec3| xs[0].combine(v.x, &xs[1], v.y).combine(1.0, &xs[2], v.z);
    let norm2 = || {
        xs[0]
            .mul(&xs[0])
            .combine(1.0, &xs[1].mul(&xs[1]), 1.0)
            .combine(1.0, &xs[2].mul(&xs[2]), 1.0)
    };
    let w2 = ws.mul(&ws);
    let (f, scale, degree) = match *a {
        Implicit::Plane { normal, .. } => (dot(normal), absolute, 1),
        Implicit::Cone {
            axis,
            radius,
            tan_angle,
            ..
        } => {
            let along = dot(axis);
            let r = ws.combine(radius, &along, tan_angle);
            let f = norm2()
                .combine(1.0, &along.mul(&along), -1.0)
                .combine(1.0, &r.mul(&r), -1.0);
            let s = size + (radius + tan_angle.abs() * size) * wmax;
            let sa = absolute + (radius + tan_angle.abs() * absolute) * wmax;
            (f, s * sa, 2)
        }
        Implicit::Sphere { radius, .. } => {
            let f = norm2().combine(1.0, &w2, -radius * radius);
            let s = size + radius * wmax;
            (f, s * (absolute + radius * wmax), 2)
        }
        Implicit::Torus {
            axis, major, minor, ..
        } => {
            let n2 = norm2();
            let along = dot(axis);
            let g = n2.combine(1.0, &w2, major * major - minor * minor);
            let radial = n2.combine(1.0, &along.mul(&along), -1.0);
            let f = g
                .mul(&g)
                .combine(1.0, &radial.mul(&w2), -4.0 * major * major);
            let s = size + (major + minor) * wmax;
            (f, s * s * s * (absolute + (major + minor) * wmax), 4)
        }
    };
    let tol = gamma(4 * degree * (p + 1) * (q + 1) + 16) * scale;
    let least_weight = ws.c.iter().copied().fold(f64::INFINITY, f64::min);
    Residual {
        coefficients: f.c,
        radii: Vec::new(),
        tol,
        degree,
        absolute,
        wmax,
        least_weight,
    }
}

/// Whether the Bézier patch of degrees `(p, q)` with homogeneous points `points` (row by
/// row) lies on `a` ([`lies_on`]): every coefficient of its [`Residual`] within the
/// rounding of computing it.
fn bezier_on<'a>(
    p: usize,
    q: usize,
    points: impl Iterator<Item = &'a crate::nurbs::math::CPoint>,
    a: &Implicit,
) -> bool {
    bezier_residual(p, q, points, a).within()
}

/// [`lies_on`]'s acceptance turned into a distance, ARGUED (not checked by a certificate):
/// how far a point of the surface `form` describes can lie from `a`'s surface, where
/// [`lies_on`] accepts `form`; `None` where it does not, for a torus, for a weight that is
/// not positive, for a patch whose rounding `τ` is below `MIN_POSITIVE / ε` or whose weight
/// power `W₀^d` is below `MIN_POSITIVE`, or for a bound (any patch's) that is not finite.
/// The `γ` model of `τ` leaves out underflow: each of a coefficient's `n` operations
/// (`n = 4d(p+1)(q+1) + 16`) may add up to `2⁻¹⁰⁷⁴` absolutely, `n · 2⁻¹⁰⁷⁴` in all. With
/// `τ ≥ MIN_POSITIVE / ε = 2⁻⁹⁷⁰` that is at most `n · 2⁻¹⁰⁴ · τ`, far inside the final
/// growth by `8ε` for any `n` below `2⁴⁹`. Points of tiny weight, whose coefficients
/// underflow to zeros that pass on nothing, are refused that way.
///
/// On a Bézier patch with least weight `W₀ > 0` (a rational patch's weight is a convex
/// combination of its points' weights, so at least `W₀` everywhere), every coefficient of
/// `a`'s equation of degree `d` in `(X W, W)` is computed within `τ` ([`lies_on`]'s
/// rounding) and accepted within `τ`, so the exact coefficient is within `2τ`, and by the
/// convex hull property of the Bernstein basis `|W^d F(X)| ≤ 2τ` over the whole patch:
/// `|F(X)| ≤ 2τ / W₀^d`. For a plane `F` is the signed distance (over the normal's
/// length, a few roundings from 1). For a cone whose stored axis `a` has `|a|² = 1 + δ`
/// (`δ` enclosed in `delta` by the caller; [`AnalyticSupport::implicit`] need not give a
/// unit axis), with `s` the height along the unit axis `â`, `ρ` the distance from it and
/// `R = r + t |a| s`: `|X|² − (a · X)² = ρ² − δ s²`, so `F = ρ² − δ s² − R²`. The surface is
/// one of revolution about `â`, of radius `ρ_P = √(R² + δ s²)` at height `s` where
/// `R² + δ s² ≥ 0`; there `ρ² − ρ_P² = F` and `|ρ − ρ_P| ≤ ρ + ρ_P`, so the point is within
/// `|ρ − ρ_P| ≤ √|F|` of the surface, radially at its height. With `δ < 0` the surface has
/// no point at a height where `|R| < √|δ| |s|` (a band about the apex), and a point there
/// has no such bound: a patch whose heights reach that band gives `None` (conservative;
/// with `δ ≥ 0`, or `δ` exactly 0 for a cardinal axis, every height has a point). A sphere
/// is the same with `|X|` for `ρ` and `R = r`. The square root is the bound near a cone's
/// apex, where `ρ_P` is small; elsewhere `|F| / (ρ + ρ_P)` is far smaller, but the bound
/// does not need it.
///
/// [`lies_on`] does not cover the rounding of the Bézier decomposition (knot insertion,
/// a chain of at most `p + q` convex combinations per point, each a few roundings of the
/// homogeneous terms' size): a patch point is moved by at most `γ · 2 absolute` in `H`
/// and `γ · W_max` in `W` (`γ = γ_{4(p+q)+4}`, `absolute` the largest coordinate of
/// `|H| + |O| W`), so the Euclidean point `X = H / W` by at most
/// `(|δH| + |X| |δW|) / W₀ ≤ 2 γ absolute (1 + W_max / W₀) / W₀`. That slack is added to
/// each patch's bound. The whole is the largest over the patches, grown by a few roundings.
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bézier decomposition.
pub fn distance_bound(form: &BSplineSurface, a: &Implicit, delta: [f64; 2]) -> Result<Option<f64>> {
    if matches!(a, Implicit::Torus { .. }) {
        return Ok(None);
    }
    // the most negative `δ` may be (0 when it cannot be below 0)
    let below = match delta {
        [lo, hi] if lo <= hi => (-lo).max(0.0),
        _ => return Ok(None),
    };
    let nurb = form.gw_nurb().ok_or_else(|| {
        Failure::new(OP, SurfaceFailure::NoNurb)
            .with_status(SM_ERR)
            .into_error()
    })?;
    let mut bound = 0.0_f64;
    for row in decompose_to_bez(nurb)? {
        for patch in row {
            let (p, q) = patch.degrees();
            let points: Vec<_> = patch.rows().flatten().collect();
            let Some(patch_bound) = segment_distance_bound(p, q, &points, a, below, false) else {
                return Ok(None);
            };
            bound = bound.max(patch_bound);
        }
    }
    let bound = bound * (1.0 + 8.0 * f64::EPSILON);
    Ok(bound.is_finite().then_some(bound))
}

/// [`distance_bound`] of the rational curve `curve`: the same bound on every Bézier segment
/// of it (a patch of degrees `(p, 0)`, as [`curve_lies_on`] checks it), the decomposition's
/// rounding that of a chain of at most `p` convex combinations per point. On a cone the
/// distance is the smaller of `√|F|` and `|F| / ρ_P` (`|ρ − ρ_P| = |F| / (ρ + ρ_P)`), `ρ_P`
/// at least [`radius_floor`] over the segment's heights where it has one: away from the
/// apex a residual `|F|` of a circle of radius `ρ` moves it by about `|F| / 2ρ`, not `√|F|`.
/// `None` where [`curve_lies_on`] does not accept it, and as [`distance_bound`].
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bézier decomposition.
pub fn curve_distance_bound(
    curve: &BSplineCurve,
    a: &Implicit,
    delta: [f64; 2],
) -> Result<Option<f64>> {
    if matches!(a, Implicit::Torus { .. }) {
        return Ok(None);
    }
    let below = match delta {
        [lo, hi] if lo <= hi => (-lo).max(0.0),
        _ => return Ok(None),
    };
    let nurb = curve
        .nurb
        .as_ref()
        .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::CurveWithoutNurb))?;
    let mut bound = 0.0_f64;
    for seg in nurb.decompose_bez()? {
        let points: Vec<_> = seg.cpts().iter().collect();
        let Some(seg_bound) = segment_distance_bound(seg.degree(), 0, &points, a, below, true)
        else {
            return Ok(None);
        };
        bound = bound.max(seg_bound);
    }
    let bound = bound * (1.0 + 8.0 * f64::EPSILON);
    Ok(bound.is_finite().then_some(bound))
}

/// Not upstream: a certified bound on how far every point of the rational curve `curve` lies
/// from the plane or cone (a cylinder included) `a`, whether or not it lies on it, as
/// [`off_surface_bound`] bounds a surface; `None` for a sphere or torus, a weight that is not
/// positive, a cone segment reaching the band about the apex where the bound does not hold,
/// or a bound that is not finite (not a number included).
///
/// PROVEN, per Bézier segment (a patch of degrees `(p, 0)`, as [`curve_lies_on`] checks it):
/// every Bernstein coefficient of `a`'s equation of degree `d` in the segment's homogeneous
/// coordinates is computed within `τ`, so `|W^d F(X)| ≤ c + τ` over the segment by the convex
/// hull property, `c` the largest computed coefficient's size, and `|F(X)| ≤ (c + τ) / W₀^d`
/// with `W₀ > 0` the least control weight. For a plane `F` is the signed distance times the
/// normal's length; for a cone the point of the surface at the same height and angle lies
/// `d = |F| / (ρ + ρ_P) ≤ |F| / ρ_P = e₁` away, `ρ_P` bounded below by [`radius_floor`] (`None`
/// near the apex), and since `ρ ≥ ρ_P - d ≥ ρ_P - e₁`, `d ≤ |F| / (2 ρ_P - e₁)` where that
/// denominator is positive. The decomposition's rounding is [`segment_distance_bound`]'s slack, a chain of
/// at most `p` convex combinations per point. Where the curve lies on `a` the bound is that
/// rounding ([`curve_distance_bound`]); where it lies off by `e`, about `e`.
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bézier decomposition.
pub fn curve_off_bound(curve: &BSplineCurve, a: &Implicit) -> Result<Option<f64>> {
    let below = match *a {
        Implicit::Plane { .. } => 0.0,
        Implicit::Cone { axis, .. } => {
            let sq = |x: f64| Ivl::from(x) * Ivl::from(x);
            let delta = sq(axis.x) + sq(axis.y) + sq(axis.z) - Ivl::from(1.0);
            if !delta.is_finite() {
                return Ok(None);
            }
            (-delta.lo).max(0.0)
        }
        Implicit::Sphere { .. } | Implicit::Torus { .. } => return Ok(None),
    };
    let nurb = curve
        .nurb
        .as_ref()
        .ok_or_else(|| SolidError::surface(OP, SurfaceFailure::CurveWithoutNurb))?;
    let mut bound = 0.0_f64;
    for seg in nurb.decompose_bez()? {
        let p = seg.degree();
        let points: Vec<_> = seg.cpts().iter().collect();
        let r = bezier_residual(p, 0, points.iter().copied(), a);
        let w0 = r.least_weight;
        if !(w0 > 0.0 && w0.is_finite()) {
            return Ok(None);
        }
        let mut top = 0.0_f64;
        for c in &r.coefficients {
            // (not a number refuses: `max` would drop it)
            if !c.is_finite() {
                return Ok(None);
            }
            top = top.max(c.abs());
        }
        let power = match r.degree {
            1 => Ivl::from(w0),
            _ => Ivl::from(w0) * Ivl::from(w0),
        };
        // (as [`distance_bound`], the `γ` model leaves out underflow, inside the final growth
        // only with `τ ≥ MIN_POSITIVE / ε`)
        if !(power.lo >= f64::MIN_POSITIVE && r.tol >= f64::MIN_POSITIVE / f64::EPSILON) {
            return Ok(None);
        }
        let f = (Ivl::from(top) + Ivl::from(r.tol)) / power;
        let off = match *a {
            // the normal's length, a few roundings from its computed value
            Implicit::Plane { normal, .. } => {
                (f / Ivl::from(normal.length() * (1.0 - 4.0 * f64::EPSILON))).hi
            }
            Implicit::Cone {
                origin,
                axis,
                radius,
                tan_angle,
            } => {
                let Some(floor) = radius_floor(
                    points.iter().copied(),
                    origin,
                    axis,
                    radius,
                    tan_angle,
                    below,
                ) else {
                    return Ok(None);
                };
                // `|F| / ρ_P` bounds the radial distance `d = |ρ - ρ_P|` by `e₁`; then
                // `ρ ≥ ρ_P - e₁`, so `ρ + ρ_P ≥ 2 ρ_P - e₁` and `d ≤ |F| / (2 ρ_P - e₁)`, about
                // half (not upstream: the first bound alone is twice the distance)
                let first = (f / Ivl::from(floor)).hi;
                let across = Ivl::from(2.0) * Ivl::from(floor) - Ivl::from(first);
                if across.lo > 0.0 {
                    (f / across).hi.min(first)
                } else {
                    first
                }
            }
            Implicit::Sphere { .. } | Implicit::Torus { .. } => return Ok(None),
        };
        let g = gamma(4 * p + 4);
        // (`absolute` is a largest coordinate: a Euclidean length is under twice it)
        let slack = 2.0 * g * r.absolute * (1.0 + r.wmax / w0) / w0;
        let seg_bound = off + slack;
        if !seg_bound.is_finite() {
            return Ok(None);
        }
        bound = bound.max(seg_bound);
    }
    let bound = bound * (1.0 + 8.0 * f64::EPSILON);
    Ok(bound.is_finite().then_some(bound))
}

/// [`distance_bound`]'s bound over one Bézier patch of degrees `(p, q)` with homogeneous
/// points `points` (row by row), `below` the most negative a cone's `δ` may be, on a cone
/// with `radial` the smaller of `√|F|` and `|F|` over [`radius_floor`] ([`curve_distance_bound`]);
/// `None` where it has none.
fn segment_distance_bound(
    p: usize,
    q: usize,
    points: &[&crate::nurbs::math::CPoint],
    a: &Implicit,
    below: f64,
    radial: bool,
) -> Option<f64> {
    let r = bezier_residual(p, q, points.iter().copied(), a);
    let w0 = r.least_weight;
    if !(r.within() && w0 > 0.0 && w0.is_finite()) {
        return None;
    }
    if let Implicit::Cone {
        origin,
        axis,
        radius,
        tan_angle,
    } = *a
    {
        if below > 0.0
            && !clear_of_apex(
                points.iter().copied(),
                origin,
                axis,
                radius,
                tan_angle,
                below,
            )
        {
            return None;
        }
    }
    // `τ`'s rounding model leaves out underflow: with `τ ≥ MIN_POSITIVE / ε` the
    // coefficients' underflow (`n · 2⁻¹⁰⁷⁴`) is a relative `n · 2⁻¹⁰⁴` of `τ`, inside
    // the final growth; a smaller residual scale, or a weight power that underflows
    // (homogeneous points of tiny weight), has no bound
    let power = match r.degree {
        1 => w0,
        _ => w0 * w0,
    };
    if !(r.tol >= f64::MIN_POSITIVE / f64::EPSILON && power >= f64::MIN_POSITIVE) {
        return None;
    }
    let exact = 2.0 * r.tol;
    let residual = exact / power;
    let off = match *a {
        // the normal's length, a few roundings from 1
        Implicit::Plane { normal, .. } => residual / (normal.length() * (1.0 - 4.0 * f64::EPSILON)),
        Implicit::Cone {
            origin,
            axis,
            radius,
            tan_angle,
        } if radial => {
            let floor = radius_floor(
                points.iter().copied(),
                origin,
                axis,
                radius,
                tan_angle,
                below,
            );
            // (`|F| / ρ_P` rounded up; `min` keeps `√|F|` where there is no floor)
            let over = floor.map_or(f64::INFINITY, |f| residual / f * (1.0 + 2.0 * f64::EPSILON));
            residual.sqrt().min(over)
        }
        _ => residual.sqrt(),
    };
    let g = gamma(4 * (p + q) + 4);
    // (`absolute` is a largest coordinate: a Euclidean length is under twice it)
    let slack = 2.0 * g * r.absolute * (1.0 + r.wmax / w0) / w0;
    // (`max` would drop a value that is not a number)
    let patch_bound = off + slack;
    patch_bound.is_finite().then_some(patch_bound)
}

/// Not upstream (tangency-labs/solidcraft#18166): a certified bound on how far every point
/// of the surface `form` lies from the plane or cone (a cylinder included) `a`, whether or
/// not it lies on it; `None` for a sphere or torus, a weight that is not positive, a cone
/// patch reaching the band about the apex where the bound does not hold, or a bound that is
/// not finite (not a number included).
///
/// PROVEN, per Bézier patch (as [`distance_bound`], whose terms these are): every Bernstein
/// coefficient of `a`'s equation of degree `d` in the patch's homogeneous coordinates is
/// computed within `τ` ([`lies_on`]'s rounding), so the exact one is within `τ` of the
/// computed, and by the convex hull property of the Bernstein basis
/// `|W^d F(X)| ≤ c + τ` over the whole patch, `c` the largest computed coefficient's size.
/// The weight is at least the least control weight `W₀ > 0` (a convex combination of
/// them), so `|F(X)| ≤ (c + τ) / W₀^d`. For a plane `F` is the signed distance times the
/// normal's length. For a cone, with `s` the height along the unit axis, `ρ` the distance
/// from it and `R = r + t |a| s` (`|a|² = 1 + δ`, `δ` enclosed from the stored axis),
/// `F = ρ² − ρ_P²` with `ρ_P = √(R² + δ s²)` the surface's radius at that height, and the
/// point of the surface at the same height and angle lies `|ρ − ρ_P| = |F| / (ρ + ρ_P) ≤
/// |F| / ρ_P` away. `ρ_P` is bounded below over the patch's heights by [`radius_floor`]
/// (`None` near the apex, where it is not).
///
/// PROVEN, the rounding of the extraction and decomposition (`γ_n = n u / (1 − n u)`,
/// `u = ε / 2` the unit roundoff, [`gamma`]): the patches are made from the net of
/// `source` (the surface `form` was cut from, or `form` itself) by knot insertions, each a
/// level of
/// [`CPoint::combine2`](crate::nurbs::math::CPoint::combine2) `α a + (1 − α) b` per
/// homogeneous coordinate, `0 ≤ α ≤ 1`:
/// - the ratio `α` takes 3 roundings, two subtractions and a division, so
///   `α̂ = α (1 + θ₃)`: `alf = (ul − left) / (knot − left)` in
///   [`extract_patch`](crate::nurbs::srf_tool::p1::extract_patch), and
///   `x = num / (u[isu + i] − u[isu])` with `num = u[ieu] − u[isu]` in
///   [`decompose_to_bez`];
/// - its complement `1 − α̂` takes 1 (`oma = 1.0 − alf`, `1.0 − x`);
/// - `combine2` takes 3, two products and a sum;
/// - so, against `α a + (1 − α) b` of the computed `a` and `b`, the `a` term carries
///   `α (1 + θ₅)` (ratio, product, sum) and the `b` term
///   `(1 − α) (1 + θ₃) − α θ₃ (1 + θ₃)` (complement, product, sum, and the ratio's error
///   through the complement); with `|a|, |b| ≤ M̂`, the largest computed size, the level's
///   new error is at most `(α (γ₅ + γ₃ + γ₃²) + (1 − α) γ₃) M̂ ≤ γ₈ M̂`
///   (`γ_j + γ_k + γ_j γ_k ≤ γ_{j+k}`), and the earlier errors pass through with the
///   exact factors `α` and `1 − α`, so a level's error is at most the larger of its two
///   inputs' plus `γ₈ M̂`.
///
/// `M` is the size of the original net: every intermediate point is within its error of a
/// convex combination of its control points, so each homogeneous coordinate is within
/// `max |H|∞` and each weight within `W_max` up to that error. After a chain of `L` levels
/// the error is at most `L γ₈ M̂ ≤ γ_{8L} M̂`, and with `M̂ ≤ M + γ_{8L} M̂` at most
/// `γ_{8L} / (1 − γ_{8L}) M ≤ γ_{8L+1} M` (as `8L (8L + 1) u ≤ 1`).
///
/// `L`, the longest chain of levels behind one point of a patch, is at most
/// `L_u + L_v` with `L_u = 2p + p (p − 1) / 2` and `L_v` alike in `q`
/// (`insertion_levels`), counted from the loops that run (`nurbs/srf_tool/p1.rs`):
/// - the extraction in u ([`extract_patch`](crate::nurbs::srf_tool::p1::extract_patch),
///   per column): the left knot's round `i` (`1..=p − mul`) sets `aw[j]` from `aw[j]` and
///   `aw[j + 1]` of round `i − 1`, one level per round, so at most `p − mul`; the right
///   knot's round `i` (`1..=p − mur`) sets `aw[k]` from `aw[k]` and `aw[k − 1]`, which may
///   be left-inserted points, so at most `(p − mul) + (p − mur) ≤ 2p`; then in v, per
///   row of those points, `(q − mvl) + (q − mvr)` more;
/// - the decomposition in u ([`decompose_to_bez`], per column): at a knot of multiplicity
///   `μ < p` it runs `r = p − μ` rounds; round `i` sets `bw[j]` for `j = p` down to `μ + i`
///   from `bw[j]` and `bw[j − 1]`, and saves `bw[p]` as the next strip's point `r − i`
///   (`nbw[save]`), whose points `r..=p` come fresh from the net. So a chain runs on
///   through the saves of earlier knots: at the start of every strip the point at
///   position `x` is at most `B(x) = (p − x) (p − x − 1) / 2` levels past the net it is
///   decomposed from. Fresh points are 0; a saved point `r − i` is `bw[p]` after `i`
///   rounds, at most `i + B(p − i) = i (i + 1) / 2 ≤ B(r − i) = (μ + i) (μ + i − 1) / 2`
///   (`μ ≥ 1`, `B` falls with `x`). The strip's point `j`, set in `n` rounds
///   (`j − n ≥ μ`, so `k = p − (j − n) ≤ p − 1` and `n ≤ k`), is at most
///   `n + B(j − n) ≤ k (k + 1) / 2 ≤ p (p − 1) / 2`, and an untouched one at most
///   `B(0) = p (p − 1) / 2`. Simple knots reach it: the chain runs back through the saves
///   of `p − 1` earlier knots, `Σ_{i=1}^{p−1} i`;
/// - the decomposition in v, per row of each strip, the same on the strip's points:
///   `q (q − 1) / 2` more.
///
/// `γ_{8L+16}` covers `γ_{8L+1}` and `8` more roundings for the coefficients' scale. The
/// test `the_rounding_count_covers_the_insertion_chains` runs the loops above on tracked
/// points for degrees 1 to 10 (bit-equal to the real extraction and decomposition) and
/// checks the count against the deepest chain they make. In the coordinates moved to the equation's origin
/// `O` the error is at most `γ A` with `A = max |H|∞ + |O|∞ W_max`, and in the weight at
/// most `γ W_max`, so at a point with weight `W ≥ W₀`, `X − O = (H − O W) / W` moves by at
/// most `γ A / W₀ + A (1 + γ) γ W_max / (W₀ (W₀ − γ W_max))`, twice that as a Euclidean
/// length (`√3 < 2`); `None` where `W₀ ≤ γ W_max`. The net's size is the larger of
/// `source`'s and `form`'s and the patch's own (so `form` alone, as `source`, is sound when
/// it was not cut from another net). The margin against the uses is wide: the slack is a
/// relative `2 γ_{160} ≈ 3.6e-14` for a bicubic patch (`L = 18`), against bounds compared with
/// tolerances of `1e-6` and more. A patch whose rounding `τ` is below `MIN_POSITIVE / ε`
/// (where the coefficients' underflow is not inside the `γ` model, as [`distance_bound`])
/// has no bound. The whole is the largest over the patches, grown by a few roundings.
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bézier decomposition.
pub fn off_surface_bound(
    form: &BSplineSurface,
    a: &Implicit,
    source: &BSplineSurface,
) -> Result<Option<f64>> {
    let below = match *a {
        Implicit::Plane { .. } => 0.0,
        Implicit::Cone { axis, .. } => {
            let sq = |x: f64| Ivl::from(x) * Ivl::from(x);
            let delta = sq(axis.x) + sq(axis.y) + sq(axis.z) - Ivl::from(1.0);
            if !delta.is_finite() {
                return Ok(None);
            }
            (-delta.lo).max(0.0)
        }
        Implicit::Sphere { .. } | Implicit::Torus { .. } => return Ok(None),
    };
    let nurb = form.gw_nurb().ok_or_else(|| {
        Failure::new(OP, SurfaceFailure::NoNurb)
            .with_status(SM_ERR)
            .into_error()
    })?;
    let origin = match *a {
        Implicit::Plane { origin, .. } | Implicit::Cone { origin, .. } => origin,
        Implicit::Sphere { centre, .. } | Implicit::Torus { centre, .. } => centre,
    };
    let Some(net) = source.gw_nurb() else {
        return Ok(None);
    };
    let (Some(from), Some(own)) = (net_size(net, origin), net_size(nurb, origin)) else {
        return Ok(None);
    };
    let (net_absolute, net_wmax) = (from.0.max(own.0), from.1.max(own.1));
    let mut bound = 0.0_f64;
    for row in decompose_to_bez(nurb)? {
        for patch in row {
            let (p, q) = patch.degrees();
            let r = bezier_residual(p, q, patch.rows().flatten(), a);
            let w0 = r.least_weight;
            if !(w0 > 0.0 && w0.is_finite()) {
                return Ok(None);
            }
            let mut top = 0.0_f64;
            for c in &r.coefficients {
                // (not a number refuses: `max` would drop it)
                if !c.is_finite() {
                    return Ok(None);
                }
                top = top.max(c.abs());
            }
            let power = match r.degree {
                1 => Ivl::from(w0),
                _ => Ivl::from(w0) * Ivl::from(w0),
            };
            // (not a number refuses; as [`distance_bound`], the `γ` model leaves out
            // underflow, inside the final growth only with `τ ≥ MIN_POSITIVE / ε`)
            let normal = power.lo >= f64::MIN_POSITIVE && r.tol >= f64::MIN_POSITIVE / f64::EPSILON;
            if !normal {
                return Ok(None);
            }
            let f = (Ivl::from(top) + Ivl::from(r.tol)) / power;
            let off = match *a {
                // the normal's length, a few roundings from its computed value
                Implicit::Plane { normal, .. } => {
                    (f / Ivl::from(normal.length() * (1.0 - 4.0 * f64::EPSILON))).hi
                }
                Implicit::Cone {
                    origin,
                    axis,
                    radius,
                    tan_angle,
                } => {
                    let Some(floor) = radius_floor(
                        patch.rows().flatten(),
                        origin,
                        axis,
                        radius,
                        tan_angle,
                        below,
                    ) else {
                        return Ok(None);
                    };
                    (f / Ivl::from(floor)).hi
                }
                Implicit::Sphere { .. } | Implicit::Torus { .. } => return Ok(None),
            };
            let g = gamma(rounding_index(p, q));
            let absolute = net_absolute.max(r.absolute);
            let wmax = net_wmax.max(r.wmax);
            // (the true weight is at least `W₀ − γ W_max`)
            let low = w0 - g * wmax;
            if !(low > 0.0 && low.is_finite()) {
                return Ok(None);
            }
            // (`absolute` is a largest coordinate: a Euclidean length is under twice it)
            let slack = 2.0 * g * absolute * (1.0 / w0 + (1.0 + g) * wmax / (w0 * low));
            let patch_bound = off + slack;
            if !patch_bound.is_finite() {
                return Ok(None);
            }
            bound = bound.max(patch_bound);
        }
    }
    let bound = bound * (1.0 + 8.0 * f64::EPSILON);
    Ok(bound.is_finite().then_some(bound))
}

/// A lower bound of the cone's radius `ρ_P = √(R² + δ s²)` over the heights `s` of the
/// Bézier patch with homogeneous points `points` ([`off_surface_bound`]), `δ ≥ −below`:
/// `ρ_P ≥ √(R_min² − below s_max²)`, `R_min` the least `|R|` over the heights (`R` linear
/// in `s`, of one sign over them, so reached at an end) and `s_max` the largest `|s|`. The
/// heights lie between the Euclidean points' (the patch is in their convex hull, `s`
/// linear), widened by their rounding as [`clear_of_apex`]'s ([`radius_at_height_ends`]).
/// `None` where `R` changes sign over them, the floor is not positive, or a value is not a
/// number.
fn radius_floor<'a>(
    points: impl Iterator<Item = &'a crate::nurbs::math::CPoint>,
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    tan_angle: f64,
    below: f64,
) -> Option<f64> {
    let (r_lo, r_hi, s_max) = radius_at_height_ends(points, origin, axis, radius, tan_angle, 0.0)?;
    let r_min = if r_lo.lo > 0.0 && r_hi.lo > 0.0 {
        r_lo.lo.min(r_hi.lo)
    } else if r_lo.hi < 0.0 && r_hi.hi < 0.0 {
        (-r_lo.hi).min(-r_hi.hi)
    } else {
        return None;
    };
    let floor2 = Ivl::from(r_min) * Ivl::from(r_min)
        - Ivl::from(below) * Ivl::from(s_max) * Ivl::from(s_max);
    let floor = floor2.sqrt().lo;
    (floor > 0.0 && floor.is_finite()).then_some(floor)
}

/// The cone's `R = r + t |a| s` enclosed at the least and at the largest height `s` along
/// its unit axis of the homogeneous points `points`, and the largest `|s|` there: the
/// heights of their Euclidean points, widened by their rounding as [`clear_of_apex`]'s and
/// by `moved`, how far each point may lie from the one it stands for. `None` where a weight
/// is not positive or a value is not a number.
fn radius_at_height_ends<'a>(
    points: impl Iterator<Item = &'a crate::nurbs::math::CPoint>,
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    tan_angle: f64,
    moved: f64,
) -> Option<(Ivl, Ivl, f64)> {
    let length = axis.length();
    if !(length > 0.0 && length.is_finite()) {
        return None;
    }
    let unit = axis * (1.0 / length);
    let (mut lo, mut hi, mut size) = (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64);
    for c in points {
        let w = if c.w == NOW { 1.0 } else { c.w };
        // (not a number is not positive)
        if w.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
            return None;
        }
        let x = Vec3::new(c.x, c.y, c.z) * (1.0 / w) - origin;
        let s = x.dot(unit);
        lo = lo.min(s);
        hi = hi.max(s);
        size = size.max(x.x.abs().max(x.y.abs()).max(x.z.abs()));
    }
    // (a point moved by `moved` moves its height along the unit axis, of length within a
    // few ε of 1, by at most that)
    let spread =
        32.0 * f64::EPSILON * (size + origin.x.abs().max(origin.y.abs()).max(origin.z.abs()))
            + moved * (1.0 + 4.0 * f64::EPSILON);
    let (lo, hi) = (lo - spread, hi + spread);
    if !(lo <= hi && spread.is_finite()) {
        return None;
    }
    // `R = r + t |a| s` at the ends, enclosed (the unit axis's length rounds within a few ε)
    let slope = Ivl::from(tan_angle)
        * Ivl::new(
            length * (1.0 - 4.0 * f64::EPSILON),
            length * (1.0 + 4.0 * f64::EPSILON),
        );
    let r_at = |s: f64| Ivl::from(radius) + slope * Ivl::from(s);
    Some((r_at(lo), r_at(hi), lo.abs().max(hi.abs())))
}

/// Not upstream (solidcore#3472): a lower bound of the cone `a`'s radius function
/// `R = r + t |a| s` over every point of the surface `form`, `s` the point's height along
/// `a`'s unit axis, `source` the net `form` was cut from (or `form` itself) as
/// [`off_surface_bound`] takes it. Positive where all of `form` stands at heights of the
/// cone's own nappe (the half where `R` is its radius, not the other half through its
/// apex), and at least the bound in radius from the apex. `None` for an `a` that is not a
/// cone, a weight that is not positive, or a value that is not a number.
///
/// PROVEN: `R` is linear in `s`, and the surface lies in the convex hull of its Euclidean
/// control points (its weights positive), so over the surface `R` lies between its values
/// at the least and at the largest of their heights ([`radius_at_height_ends`]). Each
/// height is widened by its rounding and by how far a control point of a net cut from
/// `source` may lie from the exact one: [`off_surface_bound`]'s slack
/// `2 γ A (1 / W₀ + (1 + γ) W_max / (W₀ (W₀ − γ W_max)))`, `γ = γ_{8L+16}` of the net's
/// degrees, which counts the extraction's knot insertions and more.
///
/// # Errors
///
/// `SM_ERR` without NURB data.
pub fn cone_radius_floor(
    form: &BSplineSurface,
    a: &Implicit,
    source: &BSplineSurface,
) -> Result<Option<f64>> {
    let Implicit::Cone {
        origin,
        axis,
        radius,
        tan_angle,
    } = *a
    else {
        return Ok(None);
    };
    let nurb = form.gw_nurb().ok_or_else(|| {
        Failure::new(OP, SurfaceFailure::NoNurb)
            .with_status(SM_ERR)
            .into_error()
    })?;
    let Some(net) = source.gw_nurb() else {
        return Ok(None);
    };
    let (Some(from), Some(own)) = (net_size(net, origin), net_size(nurb, origin)) else {
        return Ok(None);
    };
    let (absolute, wmax) = (from.0.max(own.0), from.1.max(own.1));
    // the least weight (a weight not a number fails the test below, which `min` would not)
    let mut w0 = f64::INFINITY;
    for c in nurb.rows().flatten() {
        let w = if c.w == NOW { 1.0 } else { c.w };
        if w.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
            return Ok(None);
        }
        w0 = w0.min(w);
    }
    let (p, q) = nurb.degrees();
    let g = gamma(rounding_index(p, q));
    // (the true weight is at least `W₀ − γ W_max`)
    let low = w0 - g * wmax;
    if !(low > 0.0 && low.is_finite()) {
        return Ok(None);
    }
    let slack = 2.0 * g * absolute * (1.0 / w0 + (1.0 + g) * wmax / (w0 * low));
    let Some((r_lo, r_hi, _)) = radius_at_height_ends(
        nurb.rows().flatten(),
        origin,
        axis,
        radius,
        tan_angle,
        slack,
    ) else {
        return Ok(None);
    };
    let least = r_lo.lo.min(r_hi.lo);
    Ok(least.is_finite().then_some(least))
}

/// Whether every height `s` of the Bézier patch with homogeneous points `points` along
/// the cone's unit axis keeps `|R(s)| > √below |s|` (`R = r + t |a| s`): the cone with
/// `|a|² = 1 + δ`, `δ ≥ −below`, has a point at each of them ([`distance_bound`]). The
/// heights lie between the Euclidean points' (the patch is in their convex hull, `s`
/// linear), widened by their rounding; `R` keeps one sign over them, so `|R(s)| − √below |s|`
/// is linear between the ends and 0 and is checked there. Not a number fails.
fn clear_of_apex<'a>(
    points: impl Iterator<Item = &'a crate::nurbs::math::CPoint>,
    origin: Vec3,
    axis: Vec3,
    radius: f64,
    tan_angle: f64,
    below: f64,
) -> bool {
    let length = axis.length();
    if !(length > 0.0 && length.is_finite()) {
        return false;
    }
    let unit = axis * (1.0 / length);
    let (mut lo, mut hi, mut size) = (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64);
    for c in points {
        let w = if c.w == NOW { 1.0 } else { c.w };
        // (not a number is not positive)
        if w.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
            return false;
        }
        let x = Vec3::new(c.x, c.y, c.z) * (1.0 / w) - origin;
        let s = x.dot(unit);
        lo = lo.min(s);
        hi = hi.max(s);
        size = size.max(x.x.abs().max(x.y.abs()).max(x.z.abs()));
    }
    // each height's rounding: the division, the move to the origin, the unit axis and the
    // dot product, a few roundings of the coordinates' size each
    let spread =
        32.0 * f64::EPSILON * (size + origin.x.abs().max(origin.y.abs()).max(origin.z.abs()));
    let (lo, hi) = (lo - spread, hi + spread);
    if !(lo <= hi && spread.is_finite()) {
        return false;
    }
    let slope = tan_angle * length;
    let r_of = |s: f64| radius + slope * s;
    // `R`'s own rounding at a height
    let r_err = |s: f64| 4.0 * f64::EPSILON * (radius.abs() + (slope * s).abs());
    let (r_lo, r_hi) = (r_of(lo), r_of(hi));
    let same_sign = (r_lo - r_err(lo) > 0.0 && r_hi - r_err(hi) > 0.0)
        || (r_lo + r_err(lo) < 0.0 && r_hi + r_err(hi) < 0.0);
    if !same_sign {
        return false;
    }
    let root = below.sqrt() * (1.0 + 4.0 * f64::EPSILON);
    let clear = |s: f64| r_of(s).abs() - r_err(s) > root * s.abs();
    clear(lo) && clear(hi) && (!(lo < 0.0 && hi > 0.0) || clear(0.0))
}

/// `a`'s equation over a Bézier patch in its homogeneous coordinates ([`lies_on`]).
struct Residual {
    /// Its Bernstein coefficients.
    coefficients: Vec<f64>,
    /// Each coefficient's own bound, where it was worked out with it ([`Bounded`]); empty
    /// where `tol` bounds them all.
    radii: Vec<f64>,
    /// The rounding each is computed within (the largest of `radii` where those are given).
    tol: f64,
    /// The equation's degree.
    degree: usize,
    /// The largest absolute homogeneous term, `|H| + |O| W`.
    absolute: f64,
    /// The largest weight.
    wmax: f64,
    /// The least weight.
    least_weight: f64,
}

impl Residual {
    /// Every coefficient within its rounding (not a number is not). A rounding that overflowed
    /// bounds nothing, so an infinite one, or an infinite coefficient, is not within.
    fn within(&self) -> bool {
        let within = |v: f64, tol: f64| {
            tol.is_finite()
                && matches!(
                    v.abs().partial_cmp(&tol),
                    Some(core::cmp::Ordering::Less | core::cmp::Ordering::Equal)
                )
        };
        if self.radii.is_empty() {
            self.coefficients.iter().all(|v| within(*v, self.tol))
        } else {
            self.radii.len() == self.coefficients.len()
                && self
                    .coefficients
                    .iter()
                    .zip(&self.radii)
                    .all(|(v, r)| within(*v, *r))
        }
    }
}

pub const OP_EXACT: &str = "surface::implicit::check_exact_net";

/// A quadric `x.A.x + 2 b.x + c = 0` as `(A, b, c)`.
pub type QuadricEquation = ([[f64; 3]; 3], [f64; 3], f64);

/// The size of the terms a quadric's linear part `b` and constant `c` were computed from,
/// `[b, c]` (the largest over `b`'s components): where they cancel, each is rounded at that
/// size, not at its own.
pub type QuadricSizes = [f64; 2];

/// The surface an exact class lies on (#2485), derived from its supports: an analytic
/// surface by its implicit equation (the line, circle and point classes), or the canal
/// surface of a rational spine (the conic, conic-pair and nodal-quartic classes): the
/// points at the ball's radius from the spine, the spine on both faces' offsets.
#[derive(Debug, Clone)]
pub enum ClassSurface {
    /// An analytic surface.
    Implicit(Implicit),
    /// A canal surface of a rational spine.
    Canal {
        /// The spine, the round's centre line.
        spine: Box<BSplineCurve>,
        /// How the net's parameter runs along the spine.
        map: LeaderMap,
        /// The faces' offsets by the ball's radius, which the spine lies on.
        offsets: [QuadricEquation; 2],
        /// The size of the terms each offset's linear part `b` and constant `c` were computed
        /// from, `[b, c]` ([`QuadricSizes`]): a cylinder's `b = -A p` and `c = p.A.p - R^2`
        /// cancel to far below their rounding where its axis point `p` lies far along the axis
        /// from the round (#23148).
        sizes: Box<[QuadricSizes; 2]>,
        /// The ball's radius.
        radius: f64,
    },
}

/// What an exact net is checked against (#2485): the class its definition names, the
/// class its supports give when classified again, and the surface that class lies on,
/// derived from the supports alone (`None`: none could be).
#[derive(Debug, Clone)]
pub struct ExactNetCheck {
    /// The class the definition names.
    pub class: &'static str,
    /// The class of the supports classified again (`None`: no class kept as a definition).
    pub reclassified: Option<&'static str>,
    /// The class's surface.
    pub surface: Option<ClassSurface>,
}

/// A Bezier segment of a rational curve, Bernstein polynomials of degree `(p, 0)`: the
/// homogeneous `(Y - O V)` components and the weight `V`.
pub type CurveSegment = ([BPoly; 3], BPoly);

/// A rational curve's Bezier segments ([`CurveSegment`]), `O` the curve's first point.
pub fn curve_segments(curve: &BSplineCurve) -> Result<(Vec<CurveSegment>, Vec3)> {
    let nurb = curve
        .nurb
        .as_ref()
        .ok_or_else(|| SolidError::surface(OP_EXACT, SurfaceFailure::CurveWithoutNurb))?;
    let w_of = |w: f64| if w == NOW { 1.0 } else { w };
    let origin = nurb
        .cpts()
        .first()
        .map(|c| Vec3::new(c.x, c.y, c.z) * (1.0 / w_of(c.w)))
        .ok_or_else(|| SolidError::surface(OP_EXACT, SurfaceFailure::CurveWithoutControlPoints))?;
    let mut out = Vec::new();
    for seg in nurb.decompose_bez()? {
        let p = seg.degree();
        let mut y = [Vec::new(), Vec::new(), Vec::new()];
        let mut v = Vec::new();
        for c in seg.cpts() {
            let wi = w_of(c.w);
            let yw = Vec3::new(c.x, c.y, c.z) - origin * wi;
            y[0].push(yw.x);
            y[1].push(yw.y);
            y[2].push(yw.z);
            v.push(wi);
        }
        let poly = |c: Vec<f64>| BPoly { p, q: 0, c };
        let [y0, y1, y2] = y;
        out.push(([poly(y0), poly(y1), poly(y2)], poly(v)));
    }
    Ok((out, origin))
}

/// Whether the rational curve `spine` lies on both quadrics `offsets`: on every Bezier
/// segment, every Bernstein coefficient of `Y.A.Y + 2 (b + A O).Y V + q(O) V^2` (the
/// quadric about the spine's first point `O`, homogeneous `(Y, V)`) is within the
/// rounding of computing it, `gamma_K` times the size of its terms in the spine's
/// absolute points (the move to `O` is exact algebra; its rounding is theirs), as
/// [`lies_on`]. Each quadric's linear part and constant count at the larger of their own
/// size and `sizes`, the size of the terms they were computed from.
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bezier decomposition.
pub fn spine_on_offsets(
    spine: &BSplineCurve,
    offsets: &[QuadricEquation; 2],
    sizes: [QuadricSizes; 2],
) -> Result<bool> {
    let (segs, o) = curve_segments(spine)?;
    let oa = [o.x, o.y, o.z];
    let dot3 = |x: &[f64; 3], y: &[f64; 3]| x.iter().zip(y).map(|(p, q)| p * q).sum::<f64>();
    for (&(a, b, c), [b_terms, c_terms]) in offsets.iter().zip(sizes) {
        // the quadric about O: A, b' = b + A O, c' = O.A.O + 2 b.O + c
        let ao = a.map(|row| dot3(&row, &oa));
        let b1 = [b[0] + ao[0], b[1] + ao[1], b[2] + ao[2]];
        let c1 = c + dot3(&oa, &ao) + 2.0 * dot3(&b, &oa);
        let amax = a.iter().flatten().fold(0.0_f64, |m, x| m.max(x.abs()));
        let bmax = b.iter().fold(0.0_f64, |m, x| m.max(x.abs()));
        let omax = oa.iter().fold(0.0_f64, |m, x| m.max(x.abs()));
        for (y, v) in &segs {
            let p = v.p;
            let vv = v.mul(v);
            let mut f = vv.combine(c1, &vv, 0.0);
            for (yi, (bi, arow)) in y.iter().zip(b1.iter().zip(a.iter())) {
                f = f.combine(1.0, &yi.mul(v), 2.0 * bi);
                for (yj, aij) in y.iter().zip(arow) {
                    f = f.combine(1.0, &yi.mul(yj), *aij);
                }
            }
            let ys = y.iter().map(BPoly::max_abs).fold(0.0_f64, f64::max);
            let vs = v.max_abs();
            // the terms of the quadric in the spine's own (absolute) homogeneous points: the
            // move to O is exact algebra, its rounding that of these terms
            let ya = ys + omax * vs;
            // b and c are rounded at the size of the terms they were computed from, not at
            // their own size
            let scale =
                amax * ya * ya + 2.0 * bmax.max(b_terms) * ya * vs + c.abs().max(c_terms) * vs * vs;
            let tol = gamma(8 * (p + 1) + 16) * scale;
            if !f.c.iter().all(|x| x.abs() <= tol) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Whether the rational curve `curve` lies on both quadrics `q` (each `X.A.X + 2 b.X + c = 0`),
/// to the rounding of checking it: an exact class's proof for a conic, on its plane and its
/// sphere or elliptic cylinder ([`crate::curve::from_parameters`]).
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bezier decomposition.
pub fn curve_on_quadrics(curve: &BSplineCurve, q: &[QuadricEquation; 2]) -> Result<bool> {
    spine_on_offsets(curve, q, [[0.0; 2]; 2])
}

/// As [`curve_on_quadrics`], with each quadric's constant `c` rounded at the size `constants`
/// of the terms it was computed from: a sphere's `c = |centre|^2 - r^2` cancels to far below
/// its rounding when the world origin is near the circle (#3384).
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bezier decomposition.
pub fn curve_on_quadrics_with_constants(
    curve: &BSplineCurve,
    q: &[QuadricEquation; 2],
    constants: [f64; 2],
) -> Result<bool> {
    spine_on_offsets(curve, q, constants.map(|c| [0.0, c]))
}

/// How many halvings [`conic_turn`] makes of one Bézier segment before it gives up: a
/// segment whose angular speed it cannot prove positive after this many is refused.
const TURN_DEPTH: usize = 24;

/// The angle, degrees, that the rational curve `curve` turns about the conic of centre `o`,
/// unit axes `x`, `y` and radii `rx`, `ry` (its angle `atan2((P - o).y / ry, (P - o).x / rx)`),
/// certified anticlockwise, or `None` where it cannot be: for a curve proved on the conic
/// ([`curve_on_quadrics`]), the sweep of its parameter over the conic.
///
/// On each Bézier segment, homogeneous `(Xh, Yh, W)` in the conic's scaled frame, the sign
/// of the angular speed is that of `N = Xh Yh' - Yh Xh'` (the weight's terms cancel:
/// `dθ/dt = N / (Xh² + Yh²)`), a polynomial in Bernstein form whose coefficients are
/// computed with their rounding bound (`gamma_K` times their absolute terms). The segment
/// turns strictly anticlockwise when every coefficient is above its bound (the first and
/// last may be zero to rounding: a speed vanishing at a segment's end). Where the
/// coefficients do not decide, the segment is halved (de Casteljau), at most
/// [`TURN_DEPTH`] times; one coefficient below minus its bound everywhere is a turn back,
/// refused at once. A segment so proved and whose control points (all weights positive)
/// lie in the open half plane its chord's bisector faces turns less than half a turn, so
/// its angle is exactly that between its end points, and the total is the sum of these.
/// Nothing is sampled.
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bézier decomposition.
pub fn conic_turn(
    curve: &BSplineCurve,
    o: Vec3,
    x: Vec3,
    y: Vec3,
    rx: f64,
    ry: f64,
) -> Result<Option<f64>> {
    let (segs, first) = curve_segments(curve)?;
    // the move from the curve's first point to the conic's centre, and its size
    let shift = first - o;
    let mut total = 0.0_f64;
    for seg in segs {
        let mut todo = vec![(seg, 0_usize)];
        while let Some((piece, depth)) = todo.pop() {
            match piece_turn(&piece, shift, x, y, rx, ry) {
                Turn::Anticlockwise(deg) => total += deg,
                Turn::Back => return Ok(None),
                Turn::Undecided => {
                    if depth >= TURN_DEPTH {
                        return Ok(None);
                    }
                    todo.push((sub_segment(&piece, 0.0, 0.5), depth + 1));
                    todo.push((sub_segment(&piece, 0.5, 1.0), depth + 1));
                }
            }
        }
    }
    Ok(Some(total))
}

/// What [`piece_turn`] proves of one Bézier piece.
pub enum Turn {
    /// It turns anticlockwise by this many degrees, less than half a turn.
    Anticlockwise(f64),
    /// It turns back somewhere, or a weight is not positive.
    Back,
    /// Its coefficients do not decide.
    Undecided,
}

/// The derivative of a Bernstein polynomial of degree `p >= 1` in one variable, degree
/// `p - 1`, and of its absolute terms `a` (`p (|c_{i+1}| + |c_i|)`).
fn derivative(c: &[f64], a: &[f64]) -> (BPoly, BPoly) {
    let p = c.len().saturating_sub(1);
    #[allow(clippy::cast_precision_loss)]
    let pf = p as f64;
    let step = |v: &[f64], absolute: bool| -> Vec<f64> {
        v.iter()
            .zip(v.iter().skip(1))
            .map(|(l, r)| {
                if absolute {
                    pf * (l.abs() + r.abs())
                } else {
                    pf * (r - l)
                }
            })
            .collect()
    };
    let q = p.saturating_sub(1);
    (
        BPoly {
            p: q,
            q: 0,
            c: step(c, false),
        },
        BPoly {
            p: q,
            q: 0,
            c: step(a, true),
        },
    )
}

/// [`conic_turn`] on one Bézier piece `(Y, W)` (about the curve's first point, `shift` from
/// it to the conic's centre).
fn piece_turn(piece: &CurveSegment, shift: Vec3, x: Vec3, y: Vec3, rx: f64, ry: f64) -> Turn {
    let (ys, w) = piece;
    if w.p == 0 || !w.c.iter().all(|wi| *wi > 0.0) {
        return Turn::Back;
    }
    // Xh = (Y + shift W) . x / rx, Yh likewise, and their absolute terms
    let n = w.c.len();
    let at = |axis: Vec3, r: f64, absolute: bool| -> Vec<f64> {
        (0..n)
            .map(|i| {
                let yi = Vec3::new(
                    ys[0].c.get(i).copied().unwrap_or(0.0),
                    ys[1].c.get(i).copied().unwrap_or(0.0),
                    ys[2].c.get(i).copied().unwrap_or(0.0),
                );
                let wi = w.c.get(i).copied().unwrap_or(0.0);
                if absolute {
                    let a = Vec3::new(axis.x.abs(), axis.y.abs(), axis.z.abs());
                    let ya = Vec3::new(yi.x.abs(), yi.y.abs(), yi.z.abs());
                    let sa = Vec3::new(shift.x.abs(), shift.y.abs(), shift.z.abs());
                    (ya + sa * wi).dot(a) / r
                } else {
                    (yi + shift * wi).dot(axis) / r
                }
            })
            .collect()
    };
    let (xh, yh) = (at(x, rx, false), at(y, ry, false));
    let (xa, ya) = (at(x, rx, true), at(y, ry, true));
    let p = w.p;
    let poly = |c: Vec<f64>| BPoly { p, q: 0, c };
    let (dx, dxa) = derivative(&xh, &xa);
    let (dy, dya) = derivative(&yh, &ya);
    let num = poly(xh.clone())
        .mul(&dy)
        .combine(1.0, &poly(yh.clone()).mul(&dx), -1.0);
    let size = poly(xa.clone())
        .mul(&dya)
        .combine(1.0, &poly(ya.clone()).mul(&dxa), 1.0);
    let k = 16 * (2 * p + 2) + 32;
    let bound = |i: usize| gamma(k) * size.c.get(i).copied().unwrap_or(0.0);
    let last = num.c.len().saturating_sub(1);
    let mut decided = true;
    for (i, c) in num.c.iter().enumerate() {
        let b = bound(i);
        let end = i == 0 || i == last;
        let positive = if end { *c >= -b } else { *c > b };
        if !positive {
            decided = false;
        }
    }
    if num.c.iter().enumerate().all(|(i, c)| *c < -bound(i)) {
        return Turn::Back;
    }
    if !decided {
        return Turn::Undecided;
    }
    // the half plane the chord's bisector m faces: every control point, (Xh, Yh) / W with
    // W > 0, strictly in it, so the piece turns less than half a turn
    let (Some(&w0), Some(&w1)) = (w.c.first(), w.c.last()) else {
        return Turn::Undecided;
    };
    let (Some(&x0), Some(&y0), Some(&x1), Some(&y1)) =
        (xh.first(), yh.first(), xh.last(), yh.last())
    else {
        return Turn::Undecided;
    };
    let (sx, sy, ex, ey) = (x0 / w0, y0 / w0, x1 / w1, y1 / w1);
    let (mx, my) = (sx + ex, sy + ey);
    let inside = xh
        .iter()
        .zip(&yh)
        .zip(xa.iter().zip(&ya))
        .all(|((cx, cy), (ax, ay))| mx * cx + my * cy > gamma(k) * (mx.abs() * ax + my.abs() * ay));
    if !inside {
        return Turn::Undecided;
    }
    Turn::Anticlockwise(det::atan2(sx * ey - sy * ex, sx * ex + sy * ey).to_degrees())
}

/// How a net's parameter runs along its spine (#2485): the spine's parameter is
/// `a + b w`, `w` the net's u, or its v when `along_v`. Built as the identity in u; the
/// net's reversals, reparametrisations and swaps move it as they move the net.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeaderMap {
    /// The offset a.
    pub a: f64,
    /// The scale b.
    pub b: f64,
    /// Whether the spine runs along the net's v.
    pub along_v: bool,
}

impl Default for LeaderMap {
    fn default() -> Self {
        Self {
            a: 0.0,
            b: 1.0,
            along_v: false,
        }
    }
}

impl LeaderMap {
    /// The net's parameter in `u` (or v) became `w'` with `w = alpha + beta w'`.
    pub fn reparametrize(&mut self, u: bool, alpha: f64, beta: f64) {
        if u != self.along_v {
            self.a += self.b * alpha;
            self.b *= beta;
        }
    }

    /// The net's u and v swapped.
    pub fn swap(&mut self) {
        self.along_v = !self.along_v;
    }
}

/// A homogeneous Bernstein curve `(Y, V)` cut to `[lo, hi]` of its `[0, 1]` (de
/// Casteljau at `hi`, then the left part at `lo / hi`), reversed when `lo > hi`.
fn sub_segment(seg: &CurveSegment, lo: f64, hi: f64) -> CurveSegment {
    let (y, v) = seg;
    let rows: Vec<Vec<f64>> = y
        .iter()
        .map(|c| c.c.clone())
        .chain(core::iter::once(v.c.clone()))
        .collect();
    let split = |rows: &[Vec<f64>], tau: f64, left: bool| -> Vec<Vec<f64>> {
        rows.iter()
            .map(|c| {
                let mut level = c.clone();
                let mut l = Vec::new();
                let mut r = Vec::new();
                while let (Some(&f), Some(&e)) = (level.first(), level.last()) {
                    l.push(f);
                    r.push(e);
                    level = level
                        .windows(2)
                        .map(|w| match w {
                            [x, y] => x * (1.0 - tau) + y * tau,
                            _ => 0.0,
                        })
                        .collect();
                }
                r.reverse();
                if left {
                    l
                } else {
                    r
                }
            })
            .collect()
    };
    let (from, to, reversed) = if lo <= hi {
        (lo, hi, false)
    } else {
        (hi, lo, true)
    };
    let mut cut = if to < 1.0 {
        split(&rows, to, true)
    } else {
        rows
    };
    if from > 0.0 && to > 0.0 {
        cut = split(&cut, from / to, false);
    }
    if reversed {
        for c in &mut cut {
            c.reverse();
        }
    }
    let p = v.p;
    let poly = |c: Vec<f64>| BPoly { p, q: 0, c };
    let mut it = cut.into_iter();
    let mut next = || poly(it.next().unwrap_or_default());
    let ys = [next(), next(), next()];
    (ys, next())
}

/// The breakpoints of a knot vector.
fn breaks(knots: &[f64]) -> Vec<f64> {
    let mut b: Vec<f64> = Vec::new();
    for &x in knots {
        if b.last().is_none_or(|l| *l < x) {
            b.push(x);
        }
    }
    b
}

/// The spine's piece over the net's span `[w0, w1]` (through `map`), cut from the one of the
/// spine's segments `segs` (between its breakpoints `spine_breaks`) that holds it and oriented
/// as the net runs. `None` for a span that runs over a joint of the spine's segments, or off
/// the spine.
fn spine_piece(
    segs: &[CurveSegment],
    spine_breaks: &[f64],
    map: &LeaderMap,
    w0: f64,
    w1: f64,
) -> Option<CurveSegment> {
    // the rounding of placing a span on the spine: of a + b w and of the spine's knots
    let span_tol = |s: f64| 8.0 * f64::EPSILON * (map.a.abs() + (map.b * s).abs() + s.abs());
    let (s0, s1) = (map.a + map.b * w0, map.a + map.b * w1);
    let mid = 0.5 * (s0 + s1);
    let m = spine_breaks.windows(2).position(|w| match w {
        [ka, kb] => *ka <= mid && mid <= *kb,
        _ => false,
    })?;
    let (&ka, &kb, seg) = (spine_breaks.get(m)?, spine_breaks.get(m + 1)?, segs.get(m)?);
    let local = |s: f64| -> Option<f64> {
        let t = (s - ka) / (kb - ka);
        let slack = span_tol(s) / (kb - ka);
        (t >= -slack && t <= 1.0 + slack).then(|| t.clamp(0.0, 1.0))
    };
    let (t0, t1) = (local(s0)?, local(s1)?);
    Some(if t0 == 0.0 && t1 == 1.0 {
        seg.clone()
    } else {
        sub_segment(seg, t0, t1)
    })
}

/// Whether `form` lies on the canal surface of `spine` of radius `radius`: on each of the
/// net's Bezier patches, the spine's piece over the patch's span (through `map`, within one
/// of the spine's segments, cut from it and oriented as the net runs) gives `(Y, V)`, and
/// every Bernstein coefficient of `|X V - W Y|^2 - r^2 W^2 V^2` (homogeneous `(X, W)` of
/// the net, both about the spine's first point) is within the rounding of computing it,
/// `gamma_K` times the size of its terms in the absolute points, as [`lies_on`]. A patch
/// whose span runs over a joint of the spine's segments, or off the spine, is not on it.
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bezier decompositions.
pub fn lies_on_canal(
    form: &BSplineSurface,
    spine: &BSplineCurve,
    map: &LeaderMap,
    radius: f64,
) -> Result<bool> {
    let nurb = form.gw_nurb().ok_or_else(|| {
        Failure::new(OP_EXACT, SurfaceFailure::NoNurb)
            .with_status(SM_ERR)
            .into_error()
    })?;
    let (segs, o) = curve_segments(spine)?;
    // `curve_segments` above has returned `CurveWithoutNurb` for a spine without its NURB
    let spine_breaks = spine
        .nurb
        .as_ref()
        .map_or_else(Vec::new, |n| breaks(n.knots()));
    let (ub, vb) = (breaks(nurb.u_knots()), breaks(nurb.v_knots()));
    let along = if map.along_v { &vb } else { &ub };
    let patches = decompose_to_bez(nurb)?;
    for (i, row) in patches.iter().enumerate() {
        for (j, patch) in row.iter().enumerate() {
            let k_at = if map.along_v { j } else { i };
            let (Some(&w0), Some(&w1)) = (along.get(k_at), along.get(k_at + 1)) else {
                return Ok(false);
            };
            let Some(piece) = spine_piece(&segs, &spine_breaks, map, w0, w1) else {
                return Ok(false);
            };
            let (y, v) = if map.along_v {
                let turn = |c: &BPoly| BPoly {
                    p: 0,
                    q: c.p,
                    c: c.c.clone(),
                };
                let (ys, vs) = &piece;
                ([turn(&ys[0]), turn(&ys[1]), turn(&ys[2])], turn(vs))
            } else {
                piece
            };
            let (p, q) = patch.degrees();
            let mut x = [Vec::new(), Vec::new(), Vec::new()];
            let mut w = Vec::new();
            for prow in patch.rows() {
                for c in prow {
                    let wi = if c.w == NOW { 1.0 } else { c.w };
                    let xw = Vec3::new(c.x, c.y, c.z) - o * wi;
                    x[0].push(xw.x);
                    x[1].push(xw.y);
                    x[2].push(xw.z);
                    w.push(wi);
                }
            }
            let poly = |c: Vec<f64>| BPoly { p, q, c };
            let [x0, x1, x2] = x;
            let (xs, ws) = ([poly(x0), poly(x1), poly(x2)], poly(w));
            let mut f: Option<BPoly> = None;
            for (xi, yi) in xs.iter().zip(&y) {
                let d = xi.mul(&v).combine(1.0, &ws.mul(yi), -1.0);
                let d2 = d.mul(&d);
                f = Some(match f {
                    None => d2,
                    Some(g) => g.combine(1.0, &d2, 1.0),
                });
            }
            let wv = ws.mul(&v);
            let Some(f) = f else {
                return Ok(false);
            };
            let f = f.combine(1.0, &wv.mul(&wv), -radius * radius);
            // the terms in the absolute homogeneous points (the move to O is exact algebra,
            // its rounding that of these terms)
            let om = o.x.abs().max(o.y.abs()).max(o.z.abs());
            let (wm, vm) = (ws.max_abs(), v.max_abs());
            let xa = xs.iter().map(BPoly::max_abs).fold(0.0_f64, f64::max) + om * wm;
            let ya = y.iter().map(BPoly::max_abs).fold(0.0_f64, f64::max) + om * vm;
            let size = xa * vm + wm * ya + radius * wm * vm;
            let spine_degree = v.p.max(v.q);
            let tol = gamma(8 * (p + spine_degree + 1) * (q + spine_degree + 1) + 16) * size * size;
            if !f.c.iter().all(|c| c.abs() <= tol) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// The canal surface of radius `moved` about `spine`, as a net in the parameters of `form`, a
/// net on the canal surface of radius `radius` about it ([`lies_on_canal`]): each point of the
/// net moved along its own radius, `c + (moved / radius) (S - c)`, `c` the spine's point at
/// the net's parameter (through `map`). A canal surface's normal lies along that radius, so
/// this is the net's offset by `moved - radius` away from the spine, exactly, at every
/// parameter. With the net's homogeneous `(X, W)` and the spine's `(Y, V)` over one span
/// (both about the spine's first point) it is `(lambda X V + (1 - lambda) W Y, W V)`,
/// `lambda = moved / radius`: products of Bernstein polynomials and no division, of the
/// net's degree plus the spine's along the spine and the net's own across it. The result
/// keeps the net's breakpoints along the spine (each interior one at the raised degree's
/// multiplicity: the net's lines and the spine's pieces join there) and its knots across.
///
/// `None` where the net is not paired with the spine span by span (a span that runs over a
/// joint of the spine's segments, or off the spine: [`lies_on_canal`] is false there too), or
/// where the raised degree passes [`MAX_DEGREE`].
///
/// # Errors
///
/// `SM_ERR` without NURB data; those of the Bezier decompositions and of the net's
/// construction.
pub fn canal_of_radius(
    form: &BSplineSurface,
    spine: &BSplineCurve,
    map: &LeaderMap,
    radius: f64,
    moved: f64,
) -> Result<Option<crate::nurbs::srf_basic::Surface>> {
    use crate::nurbs::crv_basic::Curve as NurbCurve;
    use crate::nurbs::math::CPoint;
    let nurb = form.gw_nurb().ok_or_else(|| {
        Failure::new(OP_EXACT, SurfaceFailure::NoNurb)
            .with_status(SM_ERR)
            .into_error()
    })?;
    let (segs, o) = curve_segments(spine)?;
    // `curve_segments` above has returned `CurveWithoutNurb` for a spine without its NURB
    let spine_breaks = spine
        .nurb
        .as_ref()
        .map_or_else(Vec::new, |n| breaks(n.knots()));
    let (p, q) = nurb.degrees();
    // along the spine: the net's v (its rows are the lines) or its u (its columns are)
    let (degree, knots, lines, points) = if map.along_v {
        (q, nurb.v_knots(), nurb.n() + 1, nurb.m() + 1)
    } else {
        (p, nurb.u_knots(), nurb.m() + 1, nurb.n() + 1)
    };
    let along = breaks(knots);
    // the spine's piece over each of the net's spans
    let mut pieces: Vec<CurveSegment> = Vec::new();
    for span in along.windows(2) {
        let [w0, w1] = span else {
            return Ok(None);
        };
        let Some(piece) = spine_piece(&segs, &spine_breaks, map, *w0, *w1) else {
            return Ok(None);
        };
        pieces.push(piece);
    }
    let Some(spine_degree) = pieces.first().map(|(_, v)| v.p) else {
        return Ok(None);
    };
    let raised = degree + spine_degree;
    if raised > MAX_DEGREE || pieces.iter().any(|(_, v)| v.p != spine_degree) {
        return Ok(None);
    }
    let lambda = moved / radius;
    let w_of = |w: f64| if w == NOW { 1.0 } else { w };
    let poly = |c: Vec<f64>| BPoly { p: degree, q: 0, c };
    let mut moved_lines: Vec<Vec<CPoint>> = Vec::new();
    for line in 0..lines {
        let mut cpts = Vec::new();
        for at in 0..points {
            cpts.push(if map.along_v {
                nurb.cpt(line, at)?
            } else {
                nurb.cpt(at, line)?
            });
        }
        let beziers = NurbCurve::new(cpts, degree, knots.to_vec())?.decompose_bez()?;
        if beziers.len() != pieces.len() {
            return Ok(None);
        }
        let mut moved_line: Vec<CPoint> = Vec::new();
        for (bezier, (y, v)) in beziers.iter().zip(&pieces) {
            let mut x = [Vec::new(), Vec::new(), Vec::new()];
            let mut w = Vec::new();
            for c in bezier.cpts() {
                let wi = w_of(c.w);
                let xw = Vec3::new(c.x, c.y, c.z) - o * wi;
                x[0].push(xw.x);
                x[1].push(xw.y);
                x[2].push(xw.z);
                w.push(wi);
            }
            let ws = poly(w);
            let wv = ws.mul(v);
            let [x0, x1, x2] = x.map(poly);
            let [y0, y1, y2] = y;
            let along_radius =
                |xi: &BPoly, yi: &BPoly| xi.mul(v).combine(lambda, &ws.mul(yi), 1.0 - lambda);
            let xs = [
                along_radius(&x0, y0),
                along_radius(&x1, y1),
                along_radius(&x2, y2),
            ];
            // a segment's first point is the last of the segment before it
            let first = usize::from(!moved_line.is_empty());
            for i in first..=raised {
                let wi = wv.at(i, 0);
                moved_line.push(CPoint::new(
                    xs[0].at(i, 0) + o.x * wi,
                    xs[1].at(i, 0) + o.y * wi,
                    xs[2].at(i, 0) + o.z * wi,
                    wi,
                ));
            }
        }
        moved_lines.push(moved_line);
    }
    let mut raised_knots: Vec<f64> = Vec::new();
    for (i, &b) in along.iter().enumerate() {
        let ends = i == 0 || i + 1 == along.len();
        raised_knots.extend(core::iter::repeat_n(b, raised + usize::from(ends)));
    }
    if map.along_v {
        return Ok(Some(crate::nurbs::srf_basic::Surface::new(
            moved_lines,
            p,
            raised,
            nurb.u_knots().to_vec(),
            raised_knots,
        )?));
    }
    // the lines are the net's columns: its rows are their points in turn
    let rows = moved_lines.first().map_or(0, Vec::len);
    let mut net: Vec<Vec<CPoint>> = Vec::new();
    for i in 0..rows {
        let mut row = Vec::new();
        for line in &moved_lines {
            let Some(&c) = line.get(i) else {
                return Ok(None);
            };
            row.push(c);
        }
        net.push(row);
    }
    Ok(Some(crate::nurbs::srf_basic::Surface::new(
        net,
        raised,
        q,
        raised_knots,
        nurb.v_knots().to_vec(),
    )?))
}

pub const OP_BUILD: &str = "surface::implicit::AnalyticSupport::build";
pub const OP_CHECK: &str = "surface::implicit::AnalyticSupport::check";

/// Which parametrisation [`AnalyticSupport::on_form`] carries a support's numbers on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reading {
    /// The one the kernel recognises in the form ([`recognise`]), a torus's read about its
    /// axis.
    Recognised,
    /// For a cylinder, cone or sphere, the one read off the form about the support's own axis.
    AboutAxis,
}

/// [`AnalyticSupport::build`]'s refusal of a surface that is not its form's parametrisation.
pub fn not_form() -> SolidError {
    SolidError::invalid_input(
        OP_BUILD,
        "a support's analytic surface is not its NURBS form's parametrisation",
    )
}

/// Not upstream (#3383): the sweep interval, in degrees, that a cone or cylinder's `form`
/// spans about `placement`'s axis, measured from `placement`'s x axis towards its y axis
/// (its STEP z: the sweep's NURBS parameter turns counter-clockwise about it, as the
/// recogniser and [`cone_conventions_on`] read a cone). Recognition fits the circle of the
/// form's first sweep row through three of its points, and on a short arc that circle's
/// centre is off the axis by the points' rounding over the square of the arc (2.3e-7 on a 0.1
/// degree arc of radius 1000); the angles it gives the sweep's ends are read about that
/// centre, and the end of that arc came out 2.3e-11 degrees short, 4e-10 along the surface, 30
/// times the rounding the label's proof allows.
///
/// A meridian lies in a half-plane through the axis, so each of its control points has the
/// meridian's angle about it; each end's angle is read at its control point farthest from
/// the axis (`atan2` in the placement's frame). The sweep starts at the form's first
/// meridian, in `(-180, 180]` degrees, and ends its counter-clockwise turn to the last
/// later, at 360 past the start where the two meet (within `SM_EFF_ZERO_SQRT` degrees, as
/// the recogniser closes a sweep). `None` where the form has no net or a meridian lies on the
/// axis.
///
/// # Errors
///
/// Those of the form's control net.
pub fn sweep_about(
    placement: &Axis2Placement,
    swap_uv: bool,
    form: &BSplineSurface,
) -> Result<Option<(f64, f64)>> {
    use crate::math::EFF_ZERO_SQRT;
    if form.gw_nurb().is_none() {
        return Ok(None);
    }
    let (net, _, _) = euclidean_net(form)?;
    let (origin, x, y, z) = (
        placement.origin(),
        placement.x_axis(),
        placement.y_axis(),
        placement.z_axis(),
    );
    // a meridian's angle about the axis, at its control point farthest from it, in degrees
    let angle = |column: &mut dyn Iterator<Item = Vec3>| -> Option<f64> {
        let r = column
            .map(|p| {
                let s = p - origin;
                s - z * s.dot(z)
            })
            .max_by(|a, b| a.length().total_cmp(&b.length()))?;
        (r.length() > 0.0).then(|| det::atan2(r.dot(y), r.dot(x)) * 180.0 / PI)
    };
    let meridian = |end: bool| -> Option<f64> {
        if swap_uv {
            angle(&mut net.iter().filter_map(|row| {
                if end {
                    row.last().copied()
                } else {
                    row.first().copied()
                }
            }))
        } else {
            let column = if end { net.last() } else { net.first() }?;
            angle(&mut column.iter().copied())
        }
    };
    let (Some(start), Some(end)) = (meridian(false), meridian(true)) else {
        return Ok(None);
    };
    let mut sweep = end - start;
    if sweep.abs() < EFF_ZERO_SQRT {
        sweep = 360.0;
    } else if sweep < 0.0 {
        sweep += 360.0;
    }
    Ok(Some((start, start + sweep)))
}

/// A surface of revolution's generator, for [`Rounding`]'s item 2 and 3.
#[derive(Debug, Clone, Copy)]
pub enum Generator {
    /// `R + r cos v`, `r sin v` about the circle of centre `c`.
    Torus { major: f64, minor: f64, c: f64 },
    /// `r cos v`, `r sin v` about the circle of centre `c`.
    Sphere { radius: f64, c: f64 },
    /// `r0 + v t`, `v` (the half angle `a` in radians), its STEP `v` over `[v0, v1]`.
    Cone {
        r0: f64,
        t: f64,
        a: f64,
        v0: f64,
        v1: f64,
    },
    /// A B-spline generator, its own evaluation's bound.
    Spline { e_gen: f64 },
}

/// The pieces of [`evaluates_as`]'s bound that do not depend on the point.
#[derive(Debug, Clone, Copy)]
pub struct Rounding {
    pub e_form: f64,
    pub origin: Vec3,
    /// The net's reach from the origin.
    pub reach: f64,
    pub generator: Generator,
    /// The sweep converter's circle: centre, axes.
    pub polar: (Vec3, Vec3, Vec3, f64, f64),
}

/// `|v|`'s largest coordinate.
fn max_coord(v: Vec3) -> f64 {
    v.x.abs().max(v.y.abs()).max(v.z.abs())
}

/// A rational (or polynomial) evaluation's bound of degrees summing to `n` over points of
/// size `size` ([`evaluates_as`] item 1).
pub fn eval_bound(rational: bool, n: usize, size: f64) -> f64 {
    let g = gamma(7 * n + 4);
    if rational {
        (2.0 * g + crate::nurbs::math::UNIT) * size
    } else {
        g * size
    }
}

impl Rounding {

    /// The bound at the STEP parameters `step` (degrees, and the generator's), the STEP
    /// point `s` and the form's point `f` ([`evaluates_as`] items 1 to 4).
    pub fn at(&self, step: Vec2, s: Vec3, f: Vec3) -> f64 {
        let u = crate::nurbs::math::UNIT;
        let rad = |deg: f64| deg * PI / 180.0;
        let dc = |deg: f64| 2.0 * u + gamma(3) * rad(deg).abs();
        let o = max_coord(self.origin);
        let size_f = f.length();
        // item 2 (per coordinate) and item 3 (as a length)
        let (coord, generator) = match self.generator {
            Generator::Torus { major, minor, c } => {
                let (m, h) = (major + minor, minor);
                let dm = gamma(3) * (major + minor) + 2.0 * minor * dc(step.y);
                let dh = gamma(1) * minor + 2.0 * minor * dc(step.y);
                (
                    gamma(3) * (o + m + h) + m * (gamma(2) + 2.0 * dc(step.x)) + dm + dh,
                    self.e_form + gamma(4) * (size_f + c) + gamma(4) * minor * rad(step.y).abs(),
                )
            }
            Generator::Sphere { radius, c } => {
                let dm = gamma(1) * radius + 2.0 * radius * dc(step.y);
                (
                    gamma(3) * (o + 2.0 * radius)
                        + radius * (gamma(2) + 2.0 * dc(step.x))
                        + 2.0 * dm,
                    self.e_form + gamma(4) * (size_f + c) + gamma(4) * radius * rad(step.y).abs(),
                )
            }
            Generator::Cone { r0, t, a, v0, v1 } => {
                let v = step.y;
                let m = r0.abs() + (v * t).abs();
                let dt = (1.0 + t * t) * gamma(3) * a.abs() + 2.0 * u * t.abs();
                let dm = gamma(2) * m + v.abs() * dt;
                (
                    gamma(3) * (o + m + v.abs()) + m * (gamma(2) + 2.0 * dc(step.x)) + dm,
                    gamma(6) * 2.0 * (v0.abs() + v1.abs()) * (1.0 + t.abs()),
                )
            }
            Generator::Spline { e_gen } => (
                gamma(8) * (o + 3.0 * self.reach) + 2.0 * self.reach * dc(step.x) + e_gen,
                0.0,
            ),
        };
        let e_step = 3.0_f64.sqrt() * coord;
        // item 4: the polar converter's inversion of its own circle's point
        let (c, x, y, rc, e_polar) = self.polar;
        let z = x.cross(y);
        let along = |v: Vec3| v - z * v.dot(z);
        let lever = along(s - c).length();
        let sweep = if rc > 0.0 {
            lever
                * ((e_polar + gamma(4) * (rc + 2.0 * c.length())) / rc
                    + gamma(4) * rad(step.x).abs()
                    + gamma(1) * 2.0 * PI)
        } else {
            // a circle of no radius has no angle: any, at the STEP point's lever
            lever * PI
        };
        self.e_form + e_step + generator + sweep
    }
}

pub const OP_DERIVE: &str = "surface::implicit::AnalyticSupport::derive";

/// The analytic kind of a support, without its parameters (#2388: a record's label beside
/// the support's NURBS form, which is the support's one geometric truth).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SupportKind {
    /// A plane.
    Plane,
    /// A cylinder.
    Cylinder,
    /// A cone.
    Cone,
    /// A sphere.
    Sphere,
    /// A torus.
    Torus,
}

/// A NURBS surface's control points, Euclidean, `[i along u][j along v]`, with its
/// degrees.
pub fn euclidean_net(form: &BSplineSurface) -> Result<(Vec<Vec<Vec3>>, usize, usize)> {
    use crate::nurbs::b_spline_surface::SurfParamType;
    let (nu, nv, cps) = form.control_points()?;
    let mut net = vec![Vec::new(); nu];
    for (i, row) in net.iter_mut().enumerate() {
        for j in 0..nv {
            let c = cps.get(i * nv + j).ok_or_else(|| {
                SolidError::surface(
                    OP_DERIVE,
                    SurfaceFailure::Defect {
                        why: "the net has no control point (i, j) with i < nu and j < nv, though `control_points` returns the (n + 1)(m + 1) points of the net's rows, each of which holds m + 1 points by `srf_basic::Surface`'s invariant",
                    },
                )
            })?;
            let w = if c.w == NOW { 1.0 } else { c.w };
            // a net in the XY plane stores no Z: it is 0, as the residual reads it (#30695 review)
            let z = if c.z == NOZ { 0.0 } else { c.z };
            row.push(Vec3::new(c.x, c.y, z) * (1.0 / w));
        }
    }
    Ok((
        net,
        form.degree(SurfParamType::U),
        form.degree(SurfParamType::V),
    ))
}

/// The circle of a rational quadratic arc from its control triangle `p0`, `p1`, `p2` (its
/// ends and its tangents' intersection): its centre and radius together from the endpoint
/// tangent and the chord, its plane's normal, and the triangle's doubled area, which says how
/// well the triangle fixes that plane (The NURBS Book, section 7.3). `None` for a degenerate
/// triangle.
pub fn control_circle(p0: Vec3, p1: Vec3, p2: Vec3) -> Option<(Vec3, f64, Vec3, f64)> {
    let leg = p1 - p0;
    let chord = p2 - p0;
    let tangent = leg.unitize().ok()?;
    let across = chord.unitize().ok()?;
    let normal = leg.cross(chord).unitize().ok()?;
    let radius = leg.length() * tangent.dot(across) / tangent.cross(across).length();
    let centre = p0 + normal.cross(tangent) * radius;
    (radius.is_finite() && radius > 0.0).then_some((
        centre,
        radius,
        normal,
        leg.cross(chord).length(),
    ))
}

/// The centre, CCW sweep axis and doubled control-triangle area of a rational quadratic
/// Bezier arc `(p0, w0), (p1, w1), (p2, w2)` (Euclidean points and weights). Wide spans
/// (`sin α >= 0.25`, about 15° and above) read the centre from the endpoint tangent and
/// project it onto the chord's perpendicular bisector; shallow spans read it from the chord
/// and the projective invariant `cos α = w1 / √(w0 w2)` (The NURBS Book, §7.3 and §7.5),
/// which stays exact under arbitrary knot insertion or weight scaling. The axis follows the
/// arc's traversal from `p0` to `p2` (reversing `leg × chord` when `w1` opposes `w0`, a
/// complementary span past 180°). `None` for a degenerate triangle or non-finite numbers.
pub fn bezier_arc_circle(
    (p0, w0): (Vec3, f64),
    (p1, w1): (Vec3, f64),
    (p2, w2): (Vec3, f64),
) -> Option<(Vec3, Vec3, f64)> {
    if !(w0 * w2 > 0.0 && w1.is_finite() && w1 != 0.0) {
        return None;
    }
    let leg = p1 - p0;
    let chord = p2 - p0;
    let cross = leg.cross(chord);
    let area = cross.length();
    let tangent = leg.unitize().ok()?;
    let across = chord.unitize().ok()?;
    let normal = cross.unitize().ok()?;
    let sine = tangent.cross(across).length();
    let mid = (p0 + p2) * 0.5;
    let bisector = normal.cross(across);
    let (centre, radius) = if sine >= 0.25 {
        let radius = leg.length() * tangent.dot(across) / sine;
        let raw = p0 + normal.cross(tangent) * radius;
        let centre = mid + bisector * (raw - mid).dot(bisector);
        (centre, radius)
    } else {
        let cos_half = w1 / (w0 * w2).sqrt();
        let sin_half = ((1.0 - cos_half) * (1.0 + cos_half)).sqrt();
        if !(sin_half.is_finite() && sin_half > 0.0) {
            return None;
        }
        let radius = chord.length() / (2.0 * sin_half);
        let centre = mid + bisector * (radius * cos_half.abs());
        (centre, radius)
    };
    let finite = [centre, normal]
        .iter()
        .all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite());
    if !finite || !radius.is_finite() || radius <= 0.0 || !area.is_finite() || area <= 0.0 {
        return None;
    }
    let axis = if w1 * w0 < 0.0 { -normal } else { normal };
    Some((centre, axis, area))
}

/// The Greville abscissae of a NURBS surface along u (`along_u`) or v: each control
/// point's average of its `degree` inner knots.
pub fn greville(form: &BSplineSurface, along_u: bool) -> Result<Vec<f64>> {
    use crate::nurbs::b_spline_surface::SurfParamType;
    let dir = if along_u {
        SurfParamType::U
    } else {
        SurfParamType::V
    };
    let p = form.degree(dir);
    let (knots, mults) = form.knots(dir, None)?;
    let mut full = Vec::new();
    for (&k, &m) in knots.iter().zip(&mults) {
        full.extend(std::iter::repeat_n(k, m));
    }
    let n = full.len().saturating_sub(p + 1);
    #[allow(clippy::cast_precision_loss)]
    let pf = p as f64;
    Ok((0..n)
        .map(|i| full.iter().skip(i + 1).take(p).sum::<f64>() / pf)
        .collect())
}

/// Whether `form` reproduces the affine plane parametrisation `(placement, uv_scale)`:
/// equal weights (or none), and each control point matching `origin + x * (u * su) + y * (v * sv)`
/// at its Greville parameters within rounding at the net's coordinate scale.
pub fn plane_matches_form(
    form: &BSplineSurface,
    net: &[Vec<Vec3>],
    p: usize,
    q: usize,
    placement: &Axis2Placement,
    uv_scale: Vec2,
) -> Result<bool> {
    let (_, _, cps) = form.control_points()?;
    let w0 = cps.first().map_or(NOW, |c| c.w);
    if cps.iter().any(|c| c.w != w0) {
        return Ok(false);
    }
    let (gu, gv) = (greville(form, true)?, greville(form, false)?);
    let (origin, x, y) = (placement.origin(), placement.x_axis(), placement.y_axis());
    let (su, sv) = (uv_scale.x, uv_scale.y);
    let size = net
        .iter()
        .flatten()
        .fold(0.0_f64, |a, pt| a.max(pt.length()))
        .max(origin.length());
    let tol = gamma(8 + p + q) * size;
    if !tol.is_finite() {
        return Ok(false);
    }
    for (i, row) in net.iter().enumerate() {
        for (j, pt) in row.iter().enumerate() {
            let (Some(&u), Some(&v)) = (gu.get(i), gv.get(j)) else {
                return Ok(false);
            };
            let affine = origin + x * (u * su) + y * (v * sv);
            let err = (*pt - affine).length();
            if !err.is_finite() || err > tol {
                return Ok(false);
            }
        }
    }
    Ok(true)
}
