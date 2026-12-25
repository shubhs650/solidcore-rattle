// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A certified test that a surface's continuation past its natural domain does not fold
//! over the domain a cover would merge onto: the acceptance half of
//! `CoverCoincidentSurface`'s fold rule (WR-407).
//!
//! Upstream: none (not in SMLib; the fork's rule, tangency-labs/smlib 1b6f5fa, only
//! samples a grid, which can step over a fold).
//!
//! | Rust                  | Upstream |
//! |-----------------------|----------|
//! | [`certify_no_fold`]   | none     |
//! | [`FoldCertificate`]   | none     |
//! | [`NotProvedReason`]   | none     |
//! | `NetNormals` (crate)  | none     |
//!
//! **What is proved.** A fold of the continuation is where its normal `N = Du x Dv`
//! vanishes (the map stops being an immersion there), or where `N` reverses across the
//! natural domain's side (the continuation turns back over the face at its edge, with
//! `N` zero along that edge) or across a knot line where the net is only `C0` (`N`
//! jumps there without vanishing). The certificate excludes these. Below, "the computed
//! `N . d > E`" means every Bernstein coefficient of `N . d`, as computed, is above its
//! arithmetic bound `E` (so the exact `N . d > 0` on the piece), and "the computed
//! `N . d >= -E`" means none is below `-E` (so the exact `N . d >= -2 E`); a coefficient
//! or bound that is not finite proves nothing:
//! - every piece of the merge domain outside the closed natural domain has the computed
//!   `N . d > E` for one direction `d` (so `N` never vanishes there);
//! - a piece that touches the natural domain, once split down to the last level, has the
//!   computed `N . d >= -E` on it instead (a zero of `N` on the natural domain's side, a
//!   degenerate edge or corner of the surface's own domain, is allowed);
//! - for every piece that touches the natural domain, the computed `N . d >= -E` also
//!   holds on its mirror across the sides it touches, inside the natural domain, with
//!   the same `d`: `N` does not reverse across the side;
//! - for every piece with a side on a `C0` knot line (a knot of multiplicity at least
//!   the degree) inside the merge domain, the computed `N . d >= -E` holds on the strip
//!   of the same width across that line, with the same `d`: `N` does not reverse across
//!   the knot line.
//!
//! The pieces start as the cells of the fold rule's `20 x 20` sample grid over the merge
//! domain, cut at knot lines and at the natural domain's sides; `d` is the normal at a
//! piece's centre (any direction is valid, the choice only makes the proof succeed or
//! not). A piece not proved is quartered, at most [`MAX_SPLITS`] times, each quarter
//! with its own `d`; past that the certificate refuses
//! ([`FoldCertificate::NotProved`]), as it does for a surface kind with no certificate
//! here. On the last split's pieces along the natural domain's sides (`1 / 16` of a
//! cell wide) only the computed `N . d >= -E` is shown: a zero of `N` there (an
//! even-order zero of `N . d` up to `1 / 16` of a cell off the face, for one), or a
//! reversal within `2 E`, is not excluded.
//!
//! **The normal's angle.** The same polynomial normals, in a cone per piece, give
//! `NetNormals` (for `query::face_normal_angle`): a proved interval of the angle between a
//! direction and a B-spline net's normal over a domain (see its docs).
//!
//! **What is not proved.** That the continuation does not come back over the face
//! without folding (a revolution swept past a full turn, a sheet curling round onto
//! itself): the certificate is local, it excludes folds, not overlaps at a distance.
//!
//! **How (B-spline nets).** The evaluated surface is its NURBS form, continued past its
//! knot range by its end spans' polynomials (NLib's span search clamps to the end span).
//! The form's Bezier patches ([`decompose_to_bez`]) are restricted to each piece by
//! blossoming, which extrapolates exactly past a patch's own interval. On a piece, with
//! homogeneous coordinates `H` and weight `w`, the normal's direction is that of
//! `H_u x H_v` (polynomial form) or `(w H_u - w_u H) x (w H_v - w_v H)` (rational form,
//! `w^4 N`; the weight must be shown positive on the piece), written in Bernstein form
//! ([`crate::offset::construction::bernstein`]); `N . d` lies within its coefficients'
//! hull (Farouki and Rajan 1987). The derivatives are taken on the whole patch and then
//! restricted (a restricted derivative is the piece's derivative over its positive
//! widths), so a piece only an ulp wide, where a knot or a side falls an ulp from a
//! grid line, keeps the precision its coefficients' differences would lose.
//!
//! **The arithmetic's bound.** Every coefficient is computed twice more, on absolute
//! values: with the net's magnitudes `|c|` (twin `T`) and with `|c| + e0` (twin `Te`),
//! `e0` the extraction's error per coefficient ([`decompose_to_bez`] inserts knots
//! within `gamma_(16 (p + q))` of the net's largest coefficient, the bound
//! [`crate::query::distance_bound`] takes). The computation is a tree of `K` levels of
//! roundings (`K` counted from the degrees: `3` per de Casteljau level of the
//! restriction, `2` per derivative, `N + 7` per Bernstein product of `N`-term sums, `1`
//! per difference, `3` for the dot with `d`), so a computed coefficient is within
//! `gamma_K T` of the exact coefficient of the extracted net (Higham, *Accuracy and
//! Stability of Numerical Algorithms*, 2nd ed., §3.1), and the extraction's error moves
//! it by at most `Te - T` (the twin is a polynomial with nonnegative coefficients in the
//! magnitudes). With the twins' own rounding, `E = (Te - T) + 3 gamma_(2K) Te`. A twin
//! that overflows gives a bound that is not finite, which proves nothing. Far past a
//! short end span the restriction's magnitude weights `|1 - t|`, `|t|` grow the twins
//! like `(2 |t| + 1)^degree`; a piece whose coefficients all have the right sign but not
//! by more than `E` is refused for precision ([`NotProvedReason::Precision`]), not as a
//! zero of the normal.
//!
//! **Other kinds.** A plane's STEP evaluation is affine, so its normal is constant:
//! proved. Spheres, cones and tori: the normal is a scalar closed form times a unit
//! normal field that never vanishes, so the continuation folds exactly where the scalar
//! changes sign (see [`analytic`]). Extrusions and revolutions: proved along the sweep,
//! along a line generator's continuation by a closed form ([`swept`]), and along an
//! extrusion's B-spline generator's continuation as the B-spline net of the extrusion
//! ([`extruded_net`]). Every other kind, and a continuation of any other generator
//! (a revolution's B-spline generator; an ellipse, parabola or hyperbola, whose
//! evaluation clamps to its own interval rather than continuing), is not proved.
//!
//! **Failures.** A construction the certificate cannot make (a Bezier extraction, a
//! net or a Bernstein product refused as invalid input) refuses the continuation
//! ([`NotProvedReason::Construction`]) rather than failing the caller: the certificate
//! is the acceptance half of a rule whose other answer is "not covered". Cancellation,
//! an unported call and the port's invariants still propagate.
//!
//! Deviations: none (no upstream counterpart). No recursion: pieces wait on a stack.
//! [`MAX_PIECES`] bounds the normals computed per call (each piece's own, and those of
//! its mirrors and its knot strips), and the cancel flag is polled before each.

use crate::error::Result;
use crate::geom::certified::above;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::math::det;
use crate::math::Vec3;
use crate::nurbs::b_spline_surface::p1::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Surface as NlSurface;
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::offset::construction::bernstein::{Bernstein2, Binomials, MAX_DEGREE};

/// The cells per side of the merge domain: the fold rule's `21 x 21` samples' cells.
pub const GRID: usize = 20;

/// The most times a piece the coefficients do not decide is quartered.
pub const MAX_SPLITS: usize = 4;

/// The most pieces one certificate computes (bounded work; past it, nothing is proved).
pub const MAX_PIECES: usize = 1 << 16;

/// The work of one piece of a bicubic polynomial net, `((p + 1) (q + 1))^2`: a piece of
/// a net of higher degree counts for more, so [`MAX_PIECES`] such pieces bound the
/// work at every degree (a net of very high degree is refused for it).
const UNIT_WORK: usize = 256;

/// The operation path of the certificate's cancel polls.
pub const OP: &str = "surface::fold_certificate::certify_no_fold";

/// The answer of [`certify_no_fold`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FoldCertificate {
    /// The continuation is proved free of folds over the merge domain.
    Proved,
    /// Nothing is proved near `uv` (the centre of the piece that failed, or of
    /// the merge domain): `reason` says why.
    NotProved {
        /// Where.
        uv: Point2,
        /// Why.
        reason: NotProvedReason,
    },
}

/// Why [`certify_no_fold`] proved nothing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NotProvedReason {
    /// The merge domain is not a finite rectangle of positive width.
    DomainNotFinite,
    /// No certificate for the surface kind (of the kinds that reach the fold rule, a
    /// procedural blend).
    KindNotCertified,
    /// A swept surface's generator is continued past its natural interval, and that
    /// generator's continuation has no certificate (a conic, or a revolution's B-spline
    /// generator).
    GeneratorNotCertified,
    /// A line generator's closed form is not finite.
    GeneratorNotFinite,
    /// A revolved line's normal turns back or vanishes along its continuation.
    GeneratorTurnsOrVanishes,
    /// The net is in power-basis form, has no NURBS form or is two-dimensional.
    NetForm,
    /// A control point is not finite or a weight not positive.
    NetNotFinite,
    /// The normal's degrees exceed the Bernstein products'.
    Degrees,
    /// The Bezier patches are empty or degenerate, or an end span is narrower than the
    /// span search's cut-off (whose continuation the patches would not follow).
    Patches,
    /// A construction of the certificate was refused as invalid input.
    Construction,
    /// The work bound ([`MAX_PIECES`] normals) was reached.
    WorkBound,
    /// A rational net's weight is not proved positive on a piece.
    WeightNotPositive,
    /// A coefficient or its bound overflowed (is not finite).
    NotFinite,
    /// Every coefficient has the right sign, but some not by more than its rounding
    /// bound: the arithmetic is not precise enough to decide (typically far past a
    /// short end span, where the twins grow like `(2 |t| + 1)^degree`).
    Precision,
    /// A zero of the normal on a piece of the continuation is not excluded.
    NormalZero,
    /// A turn back across the natural domain's side is not excluded.
    TurnBackAcrossSide,
    /// A turn back across a `C0` knot line of the continuation is not excluded.
    TurnBackAcrossKnot,
    /// A sphere's, cone's or torus's closed form is not finite.
    AnalyticNotFinite,
    /// A sphere's, cone's or torus's normal turns back.
    AnalyticTurnsBack,
    /// A sphere's, cone's or torus's normal vanishes past the natural domain.
    AnalyticVanishes,
    /// A sphere's, cone's or torus's normal sign is decided nowhere.
    AnalyticUndecided,
}

impl core::fmt::Display for NotProvedReason {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::DomainNotFinite => "the merge domain is not a finite rectangle",
            Self::KindNotCertified => "no fold certificate for this surface kind",
            Self::GeneratorNotCertified => "the generator's continuation is not proved",
            Self::GeneratorNotFinite => "the generator's closed form is not finite",
            Self::GeneratorTurnsOrVanishes => {
                "the normal turns back or vanishes along the generator's continuation"
            }
            Self::NetForm => "a power-basis, two-dimensional or missing NURBS form",
            Self::NetNotFinite => "a coefficient not finite or a weight not positive",
            Self::Degrees => "degrees past the certificate's",
            Self::Patches => "degenerate Bezier patches or a too narrow end span",
            Self::Construction => "a construction of the certificate was refused",
            Self::WorkBound => "the certificate's work bound",
            Self::WeightNotPositive => "the weight is not proved positive",
            Self::NotFinite => "the arithmetic overflowed",
            Self::Precision => "the arithmetic's bound does not decide the normal's sign",
            Self::NormalZero => "a zero of the normal is not excluded",
            Self::TurnBackAcrossSide => {
                "a turn back across the natural domain's side is not excluded"
            }
            Self::TurnBackAcrossKnot => "a turn back across a C0 knot line is not excluded",
            Self::AnalyticNotFinite => "a closed form not finite",
            Self::AnalyticTurnsBack => "the normal turns back",
            Self::AnalyticVanishes => "the normal vanishes past the natural domain",
            Self::AnalyticUndecided => "the normal's sign is not decided",
        })
    }
}

/// A polynomial with its two magnitude twins (see the module header).
#[derive(Debug, Clone)]
pub struct Net {
    pub v: Bernstein2,
    pub t: Bernstein2,
    pub te: Bernstein2,
}

impl Net {
    fn deriv_u(&self) -> Result<Self> {
        Ok(Self {
            v: self.v.deriv_u(),
            t: twin_deriv(&self.t, true)?,
            te: twin_deriv(&self.te, true)?,
        })
    }

    fn deriv_v(&self) -> Result<Self> {
        Ok(Self {
            v: self.v.deriv_v(),
            t: twin_deriv(&self.t, false)?,
            te: twin_deriv(&self.te, false)?,
        })
    }

    fn mul(&self, o: &Self, b: &Binomials) -> Result<Self> {
        Ok(Self {
            v: self.v.mul(&o.v, b)?,
            t: self.t.mul(&o.t, b)?,
            te: self.te.mul(&o.te, b)?,
        })
    }

    fn sub(&self, o: &Self, b: &Binomials) -> Result<Self> {
        Ok(Self {
            v: self.v.sub(&o.v, b)?,
            t: self.t.add(&o.t, b)?,
            te: self.te.add(&o.te, b)?,
        })
    }

    /// `x self + y o + z p`.
    pub fn combine(nets: &[Self; 3], d: Vec3, b: &Binomials) -> Result<Self> {
        let [nx, ny, nz] = nets;
        Ok(Self {
            v: nx
                .v
                .scale(d.x)
                .add(&ny.v.scale(d.y), b)?
                .add(&nz.v.scale(d.z), b)?,
            t: nx
                .t
                .scale(d.x.abs())
                .add(&ny.t.scale(d.y.abs()), b)?
                .add(&nz.t.scale(d.z.abs()), b)?,
            te: nx
                .te
                .scale(d.x.abs())
                .add(&ny.te.scale(d.y.abs()), b)?
                .add(&nz.te.scale(d.z.abs()), b)?,
        })
    }

    /// The bound `E` of each coefficient (see the module header), for `k` levels. A twin
    /// that overflowed gives a bound that is not finite (`inf - inf` stays NaN: a
    /// negative difference, the twins' rounding, is the only one taken as `0`).
    pub fn bounds(&self, k: usize) -> Vec<f64> {
        let g = 3.0 * gamma(2 * k);
        self.t
            .coefficients()
            .iter()
            .zip(self.te.coefficients())
            .map(|(&t, &te)| {
                let gap = te - t;
                let gap = if gap < 0.0 { 0.0 } else { gap };
                (gap + g * te) * (1.0 + gamma(4))
            })
            .collect()
    }
}

/// The derivative of a twin: `n (x + y)` for `n (y - x)`.
fn twin_deriv(t: &Bernstein2, in_u: bool) -> Result<Bernstein2> {
    let (du, dv) = t.degrees();
    let c = t.coefficients();
    let at = |i: usize, j: usize| c.get(i * (dv + 1) + j).copied().unwrap_or(0.0);
    if in_u {
        if du == 0 {
            return Bernstein2::new(0, dv, vec![0.0; dv + 1]);
        }
        let n = du as f64;
        let mut out = Vec::new();
        for i in 0..du {
            for j in 0..=dv {
                out.push(n * (at(i, j) + at(i + 1, j)));
            }
        }
        Bernstein2::new(du - 1, dv, out)
    } else {
        if dv == 0 {
            return Bernstein2::new(du, 0, vec![0.0; du + 1]);
        }
        let n = dv as f64;
        let mut out = Vec::new();
        for i in 0..=du {
            for j in 0..dv {
                out.push(n * (at(i, j) + at(i, j + 1)));
            }
        }
        Bernstein2::new(du, dv - 1, out)
    }
}

/// The Bernstein coefficients on `[a, b]` of the polynomial with coefficients `c` on
/// `[0, 1]` (any `a < b`: blossoming extrapolates): coefficient `k` is the blossom at
/// `n - k` copies of `a` and `k` of `b`. With `twin`, the same on magnitudes, with the
/// weights `|1 - t|` and `|t|`.
fn restrict_1d(c: &[f64], a: f64, b: f64, twin: bool) -> Vec<f64> {
    let n = c.len().saturating_sub(1);
    (0..=n)
        .map(|k| {
            let mut cur = c.to_vec();
            for step in 0..n {
                let t = if step < n - k { a } else { b };
                let (w0, w1) = if twin {
                    ((1.0 - t).abs(), t.abs())
                } else {
                    (1.0 - t, t)
                };
                cur = cur
                    .windows(2)
                    .map(|w| match *w {
                        [x, y] => w0 * x + w1 * y,
                        _ => 0.0,
                    })
                    .collect();
            }
            cur.first().copied().unwrap_or(0.0)
        })
        .collect()
}

/// [`restrict_1d`] of a tensor polynomial to `[u0, u1] x [v0, v1]`.
fn restrict_2d(p: &Bernstein2, r: [f64; 4], twin: bool) -> Result<Bernstein2> {
    let [u0, u1, v0, v1] = r;
    let (du, dv) = p.degrees();
    let c = p.coefficients();
    // row `i` holds the coefficients `i (dv + 1) ..= i (dv + 1) + dv`
    let rows: Vec<Vec<f64>> = (0..=du)
        .map(|i| {
            let row: Vec<f64> = (0..=dv)
                .map(|j| c.get(i * (dv + 1) + j).copied().unwrap_or(0.0))
                .collect();
            restrict_1d(&row, v0, v1, twin)
        })
        .collect();
    let mut out = vec![0.0; (du + 1) * (dv + 1)];
    for j in 0..=dv {
        let column: Vec<f64> = rows
            .iter()
            .map(|row| row.get(j).copied().unwrap_or(0.0))
            .collect();
        for (i, x) in restrict_1d(&column, u0, u1, twin).into_iter().enumerate() {
            if let Some(slot) = out.get_mut(i * (dv + 1) + j) {
                *slot = x;
            }
        }
    }
    Bernstein2::new(du, dv, out)
}

/// One Bezier patch of the NURBS form: its homogeneous coordinates (`x, y, z, w`) and
/// their magnitudes, and its knot intervals.
pub struct Patch {
    pub h: [Bernstein2; 4],
    pub abs: [Bernstein2; 4],
    pub u: [f64; 2],
    pub v: [f64; 2],
}

/// The polynomial pieces' common data.
pub struct Form {
    /// `patches[i][j]`: u index `i`, v index `j`.
    pub patches: Vec<Vec<Patch>>,
    pub rational: bool,
    pub degrees: (usize, usize),
    /// The extraction's error per coefficient.
    pub e0: f64,
    /// The rounding levels of a piece's `N . d`.
    pub levels: usize,
    /// The most normals computed ([`MAX_PIECES`] scaled by the degrees' work).
    pub max_pieces: usize,
    /// The `u` and `v` knots of multiplicity at least the degree (`C0` lines where they
    /// fall between two spans).
    pub c0_lines: (Vec<f64>, Vec<f64>),
    /// Whether the normal depends on `v`: if not (an extrusion's net), the pieces span
    /// the merge domain in `v` and are split in `u` only.
    pub split_v: bool,
}

/// The polynomial pieces' data ([`Form`]) of the NURBS net `nurb`, `extra` and `split_v` as
/// in [`net_certificate`]; why not, where the net has none here.
pub fn form_of(
    nurb: &NlSurface,
    extra: f64,
    split_v: bool,
) -> Result<core::result::Result<Form, NotProvedReason>> {
    let not = Err;
    let (p, q) = (nurb.p(), nurb.q());
    let mut rational = false;
    let mut net_size = 0.0_f64;
    for row in nurb.rows() {
        for c in row {
            if c.z == NOZ {
                return Ok(not(NotProvedReason::NetForm));
            }
            let w = if c.w == NOW {
                1.0
            } else {
                rational = true;
                c.w
            };
            if !(c.x.is_finite()
                && c.y.is_finite()
                && c.z.is_finite()
                && above(w, 0.0)
                && w.is_finite())
            {
                return Ok(not(NotProvedReason::NetNotFinite));
            }
            net_size = net_size.max(c.x.abs()).max(c.y.abs()).max(c.z.abs()).max(w);
        }
    }
    let (du, dv) = if rational {
        (4 * p, 4 * q)
    } else {
        (2 * p, 2 * q)
    };
    if du > MAX_DEGREE || dv > MAX_DEGREE || p == 0 || q == 0 {
        return Ok(not(NotProvedReason::Degrees));
    }
    // an interior knot below full multiplicity is where the extraction inserts
    let inserts = |knots: &[f64], degree: usize| {
        let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else {
            return false;
        };
        let mut i = 0;
        while let Some(&u) = knots.get(i) {
            let mut m = 1;
            while knots.get(i + m) == Some(&u) {
                m += 1;
            }
            if u > first && u < last && m < degree {
                return true;
            }
            i += m;
        }
        false
    };
    // the knots of multiplicity at least the degree: there the net is at most `C0`, and
    // its normal can jump (filtered to the lines between spans in `certify_pieces`)
    let c0 = |knots: &[f64], degree: usize| {
        let mut out = Vec::new();
        let mut i = 0;
        while let Some(&u) = knots.get(i) {
            let mut m = 1;
            while knots.get(i + m) == Some(&u) {
                m += 1;
            }
            if m >= degree {
                out.push(u);
            }
            i += m;
        }
        out
    };
    let c0_lines = (c0(nurb.u_knots(), p), c0(nurb.v_knots(), q));
    let extraction = if inserts(nurb.u_knots(), p) || inserts(nurb.v_knots(), q) {
        gamma(16 * (p + q)) * net_size
    } else {
        0.0
    };
    // (rounded up: the sum's own rounding)
    let e0 = if extra > 0.0 {
        (extraction + extra) * (1.0 + gamma(1))
    } else {
        extraction
    };
    if !e0.is_finite() {
        return Ok(not(NotProvedReason::NetNotFinite));
    }
    let mut patches = Vec::new();
    for column in decompose_to_bez(nurb)? {
        let mut out = Vec::new();
        for patch in column {
            let (pu, pv) = patch.degrees();
            let (uk, vk) = (patch.u_knots(), patch.v_knots());
            let (Some(&u0), Some(&u1), Some(&v0), Some(&v1)) =
                (uk.first(), uk.last(), vk.first(), vk.last())
            else {
                return Ok(not(NotProvedReason::Patches));
            };
            if !(above(u1, u0) && above(v1, v0)) {
                return Ok(not(NotProvedReason::Patches));
            }
            let mut c: [Vec<f64>; 4] = Default::default();
            for row in patch.rows() {
                for cp in row {
                    let w = if cp.w == NOW { 1.0 } else { cp.w };
                    for (dst, x) in c.iter_mut().zip([cp.x, cp.y, cp.z, w]) {
                        dst.push(x);
                    }
                }
            }
            let [cx, cy, cz, cw] = c;
            let abs = |v: &[f64]| v.iter().map(|x| x.abs()).collect::<Vec<_>>();
            out.push(Patch {
                abs: [
                    Bernstein2::new(pu, pv, abs(&cx))?,
                    Bernstein2::new(pu, pv, abs(&cy))?,
                    Bernstein2::new(pu, pv, abs(&cz))?,
                    Bernstein2::new(pu, pv, abs(&cw))?,
                ],
                h: [
                    Bernstein2::new(pu, pv, cx)?,
                    Bernstein2::new(pu, pv, cy)?,
                    Bernstein2::new(pu, pv, cz)?,
                    Bernstein2::new(pu, pv, cw)?,
                ],
                u: [u0, u1],
                v: [v0, v1],
            });
        }
        patches.push(out);
    }
    if patches.first().is_none_or(Vec::is_empty) {
        return Ok(not(NotProvedReason::Patches));
    }
    // NLib's span search skips an end span narrower than `1e-12` (it continues the next
    // one past the knot range), which the patches here would not: refused
    let narrow = |a: Option<[f64; 2]>| a.is_none_or(|s| !above(s[1] - s[0], 1e-12));
    let column = patches.first().map(Vec::as_slice).unwrap_or_default();
    if narrow(patches.first().and_then(|c| c.first()).map(|x| x.u))
        || narrow(patches.last().and_then(|c| c.first()).map(|x| x.u))
        || narrow(column.first().map(|x| x.v))
        || narrow(column.last().map(|x| x.v))
    {
        return Ok(not(NotProvedReason::Patches));
    }
    // rounding levels: restriction, derivative, products and differences, the dot
    let product = |a: (usize, usize)| (a.0 + 1) * (a.1 + 1) + 7;
    let mut levels = 3 * (p + q) + 2;
    if rational {
        levels += product((p, q)) + 1 + product((2 * p, 2 * q)) + 1;
    } else {
        levels += product((p, q)) + 1;
    }
    levels += 3 + 4;
    let (ep, eq) = if rational { (2 * p, 2 * q) } else { (p, q) };
    let cost = ((ep + 1) * (eq + 1)).saturating_pow(2);
    let form = Form {
        patches,
        rational,
        degrees: (p, q),
        e0,
        levels,
        max_pieces: MAX_PIECES
            .saturating_mul(UNIT_WORK)
            .checked_div(cost)
            .unwrap_or(0),
        c0_lines,
        split_v,
    };
    Ok(Ok(form))
}

/// A rectangle `[x0, x1] x [y0, y1]` of STEP parameters.
#[derive(Debug, Clone, Copy)]
pub struct Rect {
    pub x: [f64; 2],
    pub y: [f64; 2],
}

impl Rect {
    pub fn centre(&self) -> Point2 {
        Point2::new(0.5 * (self.x[0] + self.x[1]), 0.5 * (self.y[0] + self.y[1]))
    }

    /// Whether it meets the closed rectangle `e`.
    pub fn touches(&self, e: &Extent2d) -> bool {
        let (lo, hi) = (e.min(), e.max());
        self.x[0] <= hi.x && self.x[1] >= lo.x && self.y[0] <= hi.y && self.y[1] >= lo.y
    }

    /// Its quarters, or (without `split_v`) its halves in `x`.
    pub fn splits(&self, split_v: bool) -> Vec<Self> {
        let (xm, ym) = (0.5 * (self.x[0] + self.x[1]), 0.5 * (self.y[0] + self.y[1]));
        if !split_v {
            return vec![
                Self {
                    x: [self.x[0], xm],
                    y: self.y,
                },
                Self {
                    x: [xm, self.x[1]],
                    y: self.y,
                },
            ];
        }
        vec![
            Self {
                x: [self.x[0], xm],
                y: [self.y[0], ym],
            },
            Self {
                x: [xm, self.x[1]],
                y: [self.y[0], ym],
            },
            Self {
                x: [self.x[0], xm],
                y: [ym, self.y[1]],
            },
            Self {
                x: [xm, self.x[1]],
                y: [ym, self.y[1]],
            },
        ]
    }
}

/// How a computed `N . d` compares with its bounds ([`verdict`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// Every coefficient holds its bound.
    Holds,
    /// Every coefficient has the right sign, but some not by more than their bound.
    Precision,
    /// Some coefficient has the wrong sign.
    Fails,
    /// Some coefficient or bound is not finite.
    NotFinite,
}

/// The cuts of `[a, b]` at the values of `breaks` strictly inside it.
pub fn cuts(a: f64, b: f64, breaks: &[f64]) -> Vec<[f64; 2]> {
    let mut points = vec![a];
    let mut inner: Vec<f64> = breaks
        .iter()
        .copied()
        .filter(|&x| above(x, a) && above(b, x))
        .collect();
    inner.sort_by(f64::total_cmp);
    inner.dedup();
    points.extend(inner);
    points.push(b);
    points
        .windows(2)
        .filter_map(|w| match *w {
            [x, y] => Some([x, y]),
            _ => None,
        })
        .collect()
}

/// The index of the interval of `spans` holding `x`, the end ones taking everything
/// past them (the end spans continue the surface).
pub fn span_of(spans: &[[f64; 2]], x: f64) -> usize {
    spans
        .iter()
        .position(|s| x < s[1])
        .unwrap_or_else(|| spans.len().saturating_sub(1))
}

/// The normal's homogeneous direction (`H_u x H_v`, or `A x B` for a rational form) on
/// the piece `r` of `patch`; `None` when the weight is not proved positive there.
pub fn normal_on(form: &Form, patch: &Patch, r: &Rect, b: &Binomials) -> Result<Option<[Net; 3]>> {
    let (su, sv) = (patch.u[1] - patch.u[0], patch.v[1] - patch.v[0]);
    let local = [
        (r.x[0] - patch.u[0]) / su,
        (r.x[1] - patch.u[0]) / su,
        (r.y[0] - patch.v[0]) / sv,
        (r.y[1] - patch.v[0]) / sv,
    ];
    // Each coordinate on the whole patch, and its derivatives taken there and only then
    // restricted to the piece: the restriction of a derivative is the piece's derivative
    // divided by the piece's (positive) widths, so the directions are kept, and a thin
    // piece keeps its precision (a derivative of a thin piece's coefficients would be a
    // difference of nearly equal numbers, all of its size lost to their rounding).
    let restrict = |n: &Net| -> Result<Net> {
        Ok(Net {
            v: restrict_2d(&n.v, local, false)?,
            t: restrict_2d(&n.t, local, true)?,
            te: restrict_2d(&n.te, local, true)?,
        })
    };
    let mut h: Vec<[Net; 3]> = Vec::with_capacity(4);
    for (value, abs) in patch.h.iter().zip(&patch.abs) {
        let te = if form.e0 > 0.0 {
            let (pu, pv) = abs.degrees();
            let raised: Vec<f64> = abs.coefficients().iter().map(|x| x + form.e0).collect();
            Bernstein2::new(pu, pv, raised)?
        } else {
            abs.clone()
        };
        let whole = Net {
            v: value.clone(),
            t: abs.clone(),
            te,
        };
        h.push([
            restrict(&whole)?,
            restrict(&whole.deriv_u()?)?,
            restrict(&whole.deriv_v()?)?,
        ]);
    }
    let Ok([x, y, z, w]) = <[[Net; 3]; 4]>::try_from(h) else {
        return Ok(None);
    };
    let (hu, hv);
    if form.rational {
        let [w, wu, wv] = &w;
        // the weight positive on the piece
        let restriction_levels = 3 * (form.degrees.0 + form.degrees.1) + 4;
        let bound = w.bounds(restriction_levels);
        if w.v
            .coefficients()
            .iter()
            .zip(&bound)
            .any(|(&c, &e)| !above(c, e))
        {
            return Ok(None);
        }
        let a = |[c, cu, _]: &[Net; 3]| -> Result<Net> { w.mul(cu, b)?.sub(&wu.mul(c, b)?, b) };
        let bb = |[c, _, cv]: &[Net; 3]| -> Result<Net> { w.mul(cv, b)?.sub(&wv.mul(c, b)?, b) };
        hu = [a(&x)?, a(&y)?, a(&z)?];
        hv = [bb(&x)?, bb(&y)?, bb(&z)?];
    } else {
        let [[_, xu, xv], [_, yu, yv], [_, zu, zv]] = [x, y, z];
        hu = [xu, yu, zu];
        hv = [xv, yv, zv];
    }
    let [ax, ay, az] = &hu;
    let [bx, by, bz] = &hv;
    Ok(Some([
        ay.mul(bz, b)?.sub(&az.mul(by, b)?, b)?,
        az.mul(bx, b)?.sub(&ax.mul(bz, b)?, b)?,
        ax.mul(by, b)?.sub(&ay.mul(bx, b)?, b)?,
    ]))
}

/// How the computed `N . d` on a piece compares with its bounds `E`: with `strict`,
/// whether every coefficient is above its `E` (so the exact `N . d > 0` on the piece);
/// else whether none is below `-E` (so the exact `N . d >= -2 E`: the computed
/// coefficient is within `E` of the exact one). A coefficient or bound that is not
/// finite (an overflow, NaN) decides nothing.
pub fn verdict(f: &Net, levels: usize, strict: bool) -> Verdict {
    let bound = f.bounds(levels);
    let mut out = Verdict::Holds;
    for (&x, &e) in f.v.coefficients().iter().zip(&bound) {
        if !(x.is_finite() && e.is_finite()) {
            return Verdict::NotFinite;
        }
        let (holds, sign) = if strict {
            (above(x, e), above(x, 0.0))
        } else {
            (!above(-x, e), !above(-x, 0.0))
        };
        if !holds {
            out = if sign && out != Verdict::Fails {
                Verdict::Precision
            } else {
                Verdict::Fails
            };
        }
    }
    out
}

/// The half angle (radians) below which a piece of [`NetNormals::interval`] is not split
/// further: its cone is then within this of the piece's own normals.
pub const FINE_ANGLE: f64 = 0.02;

/// The most times a piece of [`NetNormals`] is split (a span's piece is then `1 / 256` of
/// it across).
pub const ANGLE_SPLITS: usize = 8;

/// The operation path of [`NetNormals`]' cancel polls.
pub const OP_ANGLE: &str = "surface::fold_certificate::NetNormals";

/// The least `N . a` a piece's cone is read from: below it a coefficient is near the
/// subnormal range, where the rounding bounds above do not hold.
const LEAST_ALONG: f64 = f64::MIN_POSITIVE / f64::EPSILON;

/// A [`Form`]'s patch intervals, and the pieces of a domain cut at them.
pub struct Spans {
    u: Vec<[f64; 2]>,
    v: Vec<[f64; 2]>,
}

impl Spans {
    pub fn of(form: &Form) -> Self {
        Self {
            u: form
                .patches
                .iter()
                .filter_map(|c| c.first().map(|p| p.u))
                .collect(),
            v: form
                .patches
                .first()
                .map(|c| c.iter().map(|p| p.v).collect())
                .unwrap_or_default(),
        }
    }

    /// `domain` cut at the spans' ends; empty for a domain not finite or of no width.
    pub fn rects(&self, domain: &Extent2d) -> Vec<Rect> {
        let (lo, hi) = (domain.min(), domain.max());
        if !(lo.x.is_finite()
            && lo.y.is_finite()
            && hi.x.is_finite()
            && hi.y.is_finite()
            && above(hi.x, lo.x)
            && above(hi.y, lo.y))
        {
            return Vec::new();
        }
        let ubreaks: Vec<f64> = self.u.iter().flat_map(|s| *s).collect();
        let vbreaks: Vec<f64> = self.v.iter().flat_map(|s| *s).collect();
        let mut out = Vec::new();
        for x in cuts(lo.x, hi.x, &ubreaks) {
            for y in cuts(lo.y, hi.y, &vbreaks) {
                out.push(Rect { x, y });
            }
        }
        out
    }

    /// The cone of the normals on the piece `r` ([`piece_cone`]); `None` where none is
    /// proved (no patch, a weight not proved positive, a normal not proved away from 0).
    pub fn cone(&self, form: &Form, r: &Rect, b: &Binomials) -> Result<Option<(Vec3, f64)>> {
        let Some(n) = self.normal(form, r, b)? else {
            return Ok(None);
        };
        piece_cone(form, &n, b)
    }

    /// The normal's polynomials on the piece `r` ([`normal_on`]), in the patch that holds its
    /// centre; `None` where there is none (no patch, a weight not proved positive).
    fn normal(&self, form: &Form, r: &Rect, b: &Binomials) -> Result<Option<[Net; 3]>> {
        let m = r.centre();
        let Some(patch) = form
            .patches
            .get(span_of(&self.u, m.x))
            .and_then(|col| col.get(span_of(&self.v, m.y)))
        else {
            return Ok(None);
        };
        normal_on(form, patch, r, b)
    }

    /// How the normals on the piece `r` stand against the angle whose cosine lies in
    /// `cos` (lower and upper bounds) from the direction `d`, whose length lies in `len`
    /// ([`NetNormals::past`]); `None` where no [`PieceFrame`] is proved.
    pub fn side(
        &self,
        form: &Form,
        r: &Rect,
        b: &Binomials,
        d: Vec3,
        cos: [f64; 2],
        len: [f64; 2],
    ) -> Result<Option<Side>> {
        let Some(n) = self.normal(form, r, b)? else {
            return Ok(None);
        };
        let Some(frame) = piece_frame(form, &n, b)? else {
            return Ok(None);
        };
        // a value at or past the exact result of the one or two roundings that made `x`
        let up = |x: f64| x + x.abs() * gamma(2);
        let down = |x: f64| x - x.abs() * gamma(2);
        // `|N|` between `N . a / |a|` and `sqrt((N . a)^2 + |N x a|^2) / |a|`, `a` unit up
        // to its rounding
        let alen = frame.a.length();
        let big = frame.most.max(frame.across);
        if !(alen.is_finite() && above(alen, 0.0) && big.is_finite() && above(big, 0.0)) {
            return Ok(None);
        }
        let (p, q) = (frame.most / big, frame.across / big);
        let hypot = big * (p * p + q * q).sqrt() * (1.0 + gamma(8));
        let nlo = down(frame.least / (alen * (1.0 + gamma(4))));
        let nhi = up(hypot / (alen * (1.0 - gamma(4))));
        // `|N| |d|`
        let (klo, khi) = (down(nlo * len[0]), up(nhi * len[1]));
        // the exact `N . d` on the piece, from its coefficients and their bounds
        let dot = Net::combine(&n, d, b)?;
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for (&x, &e) in dot.v.coefficients().iter().zip(&dot.bounds(form.levels)) {
            if !(x.is_finite() && e.is_finite()) {
                return Ok(None);
            }
            lo = lo.min((x - e) - gamma(2) * (x.abs() + e));
            hi = hi.max((x + e) + gamma(2) * (x.abs() + e));
        }
        if !(lo.is_finite() && hi.is_finite() && klo.is_finite() && khi.is_finite()) {
            return Ok(None);
        }
        // the angle between `N` and `d` is at most the angle where `N . d >= cos |N| |d|`
        // and past it where `N . d < cos |N| |d|`: compared with the most and the least
        // `cos |N| |d|` can be on the piece
        let [c_lo, c_hi] = cos;
        let most = if c_hi >= 0.0 {
            up(c_hi * khi)
        } else {
            up(c_hi * klo)
        };
        let least = if c_lo >= 0.0 {
            down(c_lo * klo)
        } else {
            down(c_lo * khi)
        };
        Ok(Some(if lo >= most {
            Side::Within
        } else if hi < least {
            Side::Past
        } else {
            Side::Open
        }))
    }
}

impl Rect {
    /// Whether it holds `uv` (closed).
    pub fn holds(&self, uv: Point2) -> bool {
        (self.x[0]..=self.x[1]).contains(&uv.x) && (self.y[0]..=self.y[1]).contains(&uv.y)
    }
}

/// `d` scaled by an exact power of two to its largest component in `[1, 2)`: the same direction
/// and sense, with a length that rounds as a unit vector's does (a direction stored far below or
/// above 1, whose squared components would underflow or overflow, included). `None` for a
/// direction with a component not finite, or of no length.
pub fn scaled_direction(d: Vec3) -> Option<Vec3> {
    let largest = |v: Vec3| v.x.abs().max(v.y.abs()).max(v.z.abs());
    let m = largest(d);
    if !(m.is_finite() && m > 0.0) {
        return None;
    }
    // a subnormal largest component first moved up by `2^600`, exactly; one in the top binade
    // (`2^1023` up to `f64::MAX`), whose `2^-1023` has no normal form, first halved
    let (d, m) = if m < f64::MIN_POSITIVE {
        let up = d * f64::from_bits((1023 + 600) << 52);
        (up, largest(up))
    } else if m >= f64::from_bits(2046 << 52) {
        let down = d * 0.5;
        (down, largest(down))
    } else {
        (d, m)
    };
    // `2^-e` for `m` in `[2^e, 2^(e + 1))`, from the biased exponent
    let biased = (m.to_bits() >> 52) & 0x7ff;
    if !(1..=2045).contains(&biased) {
        return None;
    }
    Some(d * f64::from_bits((2046 - biased) << 52))
}

/// What [`NetNormals::past`] finds over a domain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NetPast {
    /// No normal of the domain turns more than the angle from the direction.
    Nowhere,
    /// Every normal of a piece about this point (one `on_face` took) does.
    Somewhere(Point2),
    /// Neither is proved: a piece of the last split undecided or without a normal's frame,
    /// past the work bound, or a piece past the angle none of whose points offered `on_face`
    /// took.
    Unknown,
}

/// The most times a piece of [`NetNormals::past`] is split. Only pieces neither within the
/// angle nor past it are split (a piece past it is searched for a point of the face instead), so
/// the work grows with how close the normals come to the angle, not with the face.
pub const PAST_SPLITS: usize = 16;

/// The most pieces [`NetNormals::past`] judges (below the net's own work bound where that is
/// lower). Normals that reach the angle exactly (a face drafted by the angle before, a tie)
/// leave every piece undecided, so the search would otherwise quarter them up to the net's
/// bound, about a million pieces for a flat net: past this, nothing is proved.
pub const PAST_PIECES: usize = 1 << 13;

/// The most points [`NetNormals::past`] offers `on_face` in all (each a classification
/// against the face's trim).
pub const PAST_TRIES: usize = 64;

/// The most points [`NetNormals::past`] offers `on_face` for one piece past the angle: its share
/// of [`PAST_TRIES`], so that one piece mostly off the face leaves tries for the others.
pub const PIECE_TRIES: usize = 16;

/// The operation path of [`NetNormals::past`]'s cancel polls.
pub const OP_PAST: &str = "surface::fold_certificate::NetNormals::past";

/// The cone about `a`, the unit direction of the computed normal `n` at the piece's
/// centre, that holds every exact normal of the piece: `(a, h)`, its half angle `h` in
/// radians below a quarter turn, rounding included ([`NetNormals`]); `None` where none is
/// proved.
fn piece_cone(form: &Form, n: &[Net; 3], b: &Binomials) -> Result<Option<(Vec3, f64)>> {
    let Some(frame) = piece_frame(form, n, b)? else {
        return Ok(None);
    };
    let h = det::atan(frame.across / frame.least) * (1.0 + gamma(8)) + gamma(8);
    if !above(core::f64::consts::FRAC_PI_2, h) {
        return Ok(None);
    }
    Ok(Some((frame.a, h)))
}

/// What every exact normal `N` of a piece holds to about `a`, the direction (unit, up to its
/// rounding) of the computed normal at the piece's centre ([`NetNormals`]): `least <= N . a
/// <= most` and `|N x a| <= across`, rounding included.
struct PieceFrame {
    a: Vec3,
    least: f64,
    most: f64,
    across: f64,
}

/// The [`PieceFrame`] of the computed normal `n` on a piece; `None` where its bounds are not
/// finite, or `N . a` is not proved above [`LEAST_ALONG`] (a normal that may vanish there).
fn piece_frame(form: &Form, n: &[Net; 3], b: &Binomials) -> Result<Option<PieceFrame>> {
    let [nx, ny, nz] = n;
    let a = Vec3::new(
        nx.v.eval(0.5, 0.5),
        ny.v.eval(0.5, 0.5),
        nz.v.eval(0.5, 0.5),
    );
    let len = a.length();
    if !(len.is_finite() && above(len, 0.0)) {
        return Ok(None);
    }
    let a = a / len;
    // the largest exact `|f|` of the net `f`: each coefficient's magnitude plus its bound
    let largest = |f: &Net| {
        let mut top = 0.0_f64;
        for (&x, &e) in f.v.coefficients().iter().zip(&f.bounds(form.levels)) {
            if !(x.is_finite() && e.is_finite()) {
                return None;
            }
            top = top.max((x.abs() + e) * (1.0 + gamma(1)));
        }
        Some(top)
    };
    // the least exact `N . a`: each computed coefficient less its bound, and the
    // subtraction's own rounding
    let along = Net::combine(n, a, b)?;
    let mut least = f64::INFINITY;
    // and the largest, the same way rounded up
    let mut most = f64::NEG_INFINITY;
    for (&x, &e) in along
        .v
        .coefficients()
        .iter()
        .zip(&along.bounds(form.levels))
    {
        if !(x.is_finite() && e.is_finite()) {
            return Ok(None);
        }
        least = least.min((x - e) - gamma(2) * (x.abs() + e));
        most = most.max((x + e) + gamma(2) * (x.abs() + e));
    }
    // the largest exact `|N x a|`: its components are `N` dotted with exact vectors of
    // `a`'s components (copies and negations)
    let mut tops = Vec::new();
    for v in [
        Vec3::new(0.0, a.z, -a.y),
        Vec3::new(-a.z, 0.0, a.x),
        Vec3::new(a.y, -a.x, 0.0),
    ] {
        let Some(top) = largest(&Net::combine(n, v, b)?) else {
            return Ok(None);
        };
        tops.push(top);
    }
    // their length, as the largest times the length of the quotients (each at most 1): a
    // square that underflows is then below the rounding the factor covers
    let big = tops.iter().copied().fold(0.0_f64, f64::max);
    let across = if above(big, 0.0) {
        let s: f64 = tops.iter().map(|&t| (t / big) * (t / big)).sum();
        big * s.sqrt() * (1.0 + gamma(8))
    } else {
        0.0
    };
    if !(least.is_finite() && across.is_finite() && above(least, LEAST_ALONG)) {
        return Ok(None);
    }
    // (`most` is not checked here, so the cone reads exactly what it read before it; a
    // reader of `most` checks it)
    Ok(Some(PieceFrame {
        a,
        least,
        most,
        across,
    }))
}

/// How a piece's normals stand against an angle from a direction ([`NetNormals::past`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// None turns more than the angle from it.
    Within,
    /// Every one does.
    Past,
    /// Neither is proved on the piece.
    Open,
}
