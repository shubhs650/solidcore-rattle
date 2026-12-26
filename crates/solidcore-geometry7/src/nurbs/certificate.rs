// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::nurbs::certificate::*;

use std::collections::btree_map::Entry;
use std::collections::BTreeMap;

use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::offset::construction::bernstein::{Bernstein2, Binomials, MAX_DEGREE};
use crate::query::distance_bound::{BezierPatches, Piece};
use crate::surface::surface::Surface;

/// Whether every point `X` of the curve `nurb` lies within `tol` of the circle about `center`
/// of radius `radius` in the plane through `center` normal to `normal`: `| |X - center| -
/// radius | <= tol` and `|normal . (X - center)| / |normal| <= tol`, the two tests
/// [`crate::curve::curve::p5::is_arc_base`] makes at its samples, here over the whole curve.
/// Not upstream (solidcraft#17790's review: a sampled arc test decided that a surface of
/// revolution's offset collapses).
///
/// **How.** On each Bézier span, in homogeneous form about `center` ([`RailSpans::about`]),
/// `X - center = H / W`. Then `|X - center|^2 - radius^2 = F / W^2` with
/// `F = H . H - radius^2 W^2` (degree `2r`), and `normal . (X - center) = G / W` with
/// `G = normal . H` (degree `r`). By the convex hull property `|F|` and `|G|` are at most their
/// largest coefficient magnitude and `W` at least its least coefficient, so
/// `| |X - center|^2 - radius^2 | <= f` and, as `|X - center| - radius` is that divided by
/// `|X - center| + radius >= radius + sqrt(max(radius^2 - f, 0))`, the radial deviation is
/// at most `f / (radius + sqrt(max(radius^2 - f, 0)))`. For a rational arc of the circle
/// `F` and `G` vanish identically, so their coefficients are rounding and the bound is
/// rounding: an exact arc is proved at once, with no subdivision.
///
/// A span whose bound exceeds `tol` is read at its ends and middle: a point past `tol` by
/// more than its evaluation's rounding is a witness ([`OnCircle::Outside`]). Otherwise the
/// span is halved at its middle (de Casteljau at `1/2`, so the pieces' ends are exact
/// dyadic parameters and cover the span with no sliver) and each half bounded again, at
/// most [`MAX_CIRCLE_HALVINGS`] deep and [`MAX_CIRCLE_PIECES`] pieces in all; past them
/// the curve is [`OnCircle::Unproved`]. No recursion: the pieces wait on a work list, left
/// half first.
///
/// **The coefficients' error**, from the spans' own ([`RailSpans::about`]): each halving
/// `gamma_(2r + 4)` of the largest coefficient and its error (a de Casteljau split at `1/2`
/// rounds once per level, a convex combination passes the input error through); each
/// square as [`product`]; `F` a sum of four terms, one scaled by `radius^2`, within
/// `gamma_6` of the terms' sizes on top of their errors; `G` three scaled terms, `gamma_4`
/// of their size on top of `|normal|_1` times the error. The least weight is reduced by
/// its error and must stay positive. The final divisions and the square root are rounded
/// up by `1 + gamma_8`.
///
/// # Errors
///
/// `Unsupported` for a centre, normal, radius or tolerance that is not finite, a radius
/// that is not positive, a normal whose length is zero or not finite (a finite normal such
/// as `(0, 0, 1e200)` overflows it, and dividing by it would make every plane bound zero)
/// or a negative tolerance; those of [`RailSpans::about`] and of the products;
/// [`SolidError::Cancelled`] when `k`'s cancel token is set (polled once per piece).
pub fn on_circle(
    k: &Kernel,
    nurb: &NurbCurve,
    center: Point3,
    normal: Vec3,
    radius: f64,
    tol: f64,
) -> Result<OnCircle> {
    let finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !finite(center) || !finite(normal) || !(radius > 0.0) || !radius.is_finite() {
        return Err(failed("a circle that is not finite and positive"));
    }
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !(tol >= 0.0) || !tol.is_finite() {
        return Err(failed("a tolerance that is not finite and non-negative"));
    }
    let normal_len = normal.length();
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !(normal_len > 0.0) || !normal_len.is_finite() {
        return Err(failed(
            "a circle's normal whose length is zero or not finite",
        ));
    }
    let spans = RailSpans::about(nurb, center)?;
    let bi = Binomials::new();
    let mut work: Vec<CirclePiece> = spans
        .spans
        .iter()
        .enumerate()
        .rev()
        .map(|(i, (_, h))| (i, [0.0, 1.0], h.clone(), spans.err_xyz, spans.err_w, 0))
        .collect();
    let mut pieces = 0_usize;
    while let Some((i, [u0, u1], h, e_xyz, e_w, depth)) = work.pop() {
        k.check_cancelled(OP)?;
        pieces += 1;
        if pieces > MAX_CIRCLE_PIECES {
            return Ok(OnCircle::Unproved);
        }
        if circle_piece_within(&h, e_xyz, e_w, normal, normal_len, radius, tol, &bi)? {
            continue;
        }
        let Some(([a, b], _)) = spans.spans.get(i) else {
            return Err(failed("a span of the curve"));
        };
        for s in [0.0, 0.5, 1.0] {
            if circle_point_outside(&h, e_xyz, e_w, s, normal, normal_len, radius, tol) {
                return Ok(OnCircle::Outside(a + (u0 + s * (u1 - u0)) * (b - a)));
            }
        }
        if depth >= MAX_CIRCLE_HALVINGS {
            return Ok(OnCircle::Unproved);
        }
        let d = h[3].degrees().0;
        let e_xyz = e_xyz + gamma(2 * d + 4) * (largest_xyz(&h) + e_xyz);
        let e_w = e_w + gamma(2 * d + 4) * (h[3].max_abs_coefficient() + e_w);
        let halves = h.clone().map(|c| c.split_u(0.5));
        let left = halves.clone().map(|(l, _)| l);
        let right = halves.map(|(_, r)| r);
        let m = 0.5 * (u0 + u1);
        work.push((i, [m, u1], right, e_xyz, e_w, depth + 1));
        work.push((i, [u0, m], left, e_xyz, e_w, depth + 1));
    }
    Ok(OnCircle::Within)
}

/// Whether the offset by `along` towards the centres of curvature of the profile of a
/// surface of revolution, generatrix `nurb`, about the axis through `axis_point` along
/// `axis`, passes every point's centre of curvature (the profile's radius of curvature
/// `rho` less `along` below `tol` all along) or none (`rho - along >= tol` all along).
/// `center` is a point near the generatrix (its arc's centre) the coefficients are taken
/// about, to keep them small. Not upstream (solidcraft#17907's review: the collapse of a
/// revolved arc was decided from its circle's radius and one curvature sample).
///
/// **The profile.** A surface of revolution is the revolution of its profile: the curve
/// `(rho(t), z(t))` its generatrix traces in a half-plane through the axis (`rho` the
/// distance from the axis, `z` the height along it). Its meridians are copies of the
/// profile, and the offset folds where it passes their centres of curvature. The bounds
/// are taken about a point of the axis near `center` ([`axis_foot`], its rounding charged),
/// never about `axis_point`, so a far `axis_point` adds only its own coordinates' rounding.
///
/// **The side.** The caller reads at one point which side of the profile the offset moves
/// to (`along > 0` towards the centre of curvature). It holds all along when the profile
/// bends to one side and the surface's normal keeps to one side of the profile: with
/// `S_t x S_theta = rho (rho' a - z' e_rho)` (`e_rho` the unit radial direction), the
/// normal is a fixed sign (of the parametrisation) times the profile's left normal
/// wherever `rho > 0`. So the generatrix must keep off the axis (in a meridian plane, its
/// signed distance from the axis keeps one sign: the normal flips where it crosses).
///
/// **A generatrix in a plane through the axis** (the plane through the axis and the
/// control point farthest from it, normal `m`, `G = m . (X - foot) W` with no coefficient
/// above its rounding and the plane's tilt times the span's reach along the axis, as
/// [`on_circle`]'s plane test) is its own profile, to the rounding the test can show. Its
/// signed radial coordinate `x = (a x m) . (X - foot)` must keep one sign on every piece
/// ([`one_sign`]: some Bernstein coefficient beyond its error with that sign, none beyond it
/// with the other). **PROVEN:** then `x` keeps that sign along the whole generatrix to
/// rounding, and within `tol` of the axis at an end of the generatrix: for a positive sign,
/// `x >= -2 e / w` on every piece that does not end the generatrix and
/// `x >= -max(tol, 2 e / w)` everywhere (`e` the coefficients' error, `w` the weight's lower
/// bound; [`one_sign`], `meridian_piece`). So the generatrix may end on the axis (a pole) or
/// up to `tol` past it (a pole snapped with noise, decided to the tolerance; only that
/// depth is bounded, not how far along the axis the part past it runs), and may touch the
/// axis inside only where a piece ends with a zero (a horn torus, whose touch is a knot or a
/// halving point; an interior touch elsewhere leaves a coefficient of the other sign and is
/// refused). Where
/// `x` keeps its sign the normal `N ~ x (x' a - z' e)` keeps its side of the profile; past a
/// tangential touch it does not change. With
/// `A = W H' - W' H` (so `X' = A / W^2`) and `B = (A x A') . m` the curvature is
/// `B W^2 / |A|^3`, `rho = |A|^3 / (W^2 |B|)`; `B` keeps one strict sign, and
/// `rho < q` (`q = along + tol > 0`) exactly where `(A . A)^3 - q^2 W^4 B^2 < 0` (degree
/// `12 r - 6`).
///
/// **Any other generatrix** is decided on its profile. With the axis `v` as given (no
/// rounding of its direction), `Y = X - foot = H / W` (about the foot), `S = |v x Y|^2 =
/// sigma / W^2` and `Z = v . Y = zeta / W` are the profile scaled by `|v|`; `sigma` must be
/// strictly positive (off the axis). With `alpha = sigma' W - 2 sigma W'`,
/// `beta = zeta' W - zeta W'`, `alpha_2 = alpha' W - 3 alpha W'`, `beta_2 = beta' W - 2
/// beta W'` (so `S' = alpha / W^3`, `S'' = alpha_2 / W^4`, `Z' = beta / W^2`, `Z'' = beta_2
/// / W^3`), the profile's curvature `(rho' Z'' - Z' rho'') / |(rho', Z')|^3` with
/// `rho = sqrt S` is `2 K / D^(3/2)`, `K = 2 S S' Z'' - 2 S Z' S'' + Z' S'^2 = kappa / W^8`,
/// `D = S'^2 + 4 S Z'^2 = delta / W^6`, where `kappa = 2 sigma alpha beta_2 - 2 sigma beta
/// alpha_2 + beta alpha^2` and `delta = alpha^2 + 4 sigma beta^2`. `kappa` keeps one strict
/// sign, and `|v| rho < |v| q` exactly where `delta^3 - 4 |v|^2 q^2 kappa^2 W^2 < 0` (degree
/// `18 r - 6`). A generatrix that meets the axis is not proved this way (`sigma` comes to
/// zero), nor is a profile with an inflection or a straight one (a circle square to the
/// axis).
///
/// **Both.** For `q <= 0` (rounding keeps the sign of a sum, and gives zero only for an
/// exact zero) no point collapses: `rho - along >= rho + tol >= tol`. A piece whose test
/// polynomial has every coefficient below minus its error collapses, one with every
/// coefficient above its error does not, and pieces must agree (and on the signs above); an
/// undecided piece is halved (de Casteljau at `1/2`) at most [`MAX_COLLAPSE_HALVINGS`]
/// deep and [`MAX_COLLAPSE_PIECES`] pieces in all. No recursion: the pieces wait on a work
/// list. A degree past [`MAX_DEGREE`]'s reach is [`Collapse::Unproved`].
///
/// **The coefficients' error**, from the spans' own: each derivative (`n` times
/// differences) `2 n e + gamma_2 2 n` of the largest coefficient; each product as
/// [`product`]; each difference or sum of two `gamma_1`, of three `gamma_2`, a
/// combination of three scaled terms `gamma_3` (`B`'s, `x`'s and `G`'s, with the foot's
/// offset, `gamma_4`/`gamma_5`); a scaling by 3 `gamma_1` (by 2 or 4 exact); `q^2` and its
/// scaling `gamma_4` of `q^2 |W^4 B^2|`, and `4 |v|^2 q^2` and its scaling `gamma_9`; the
/// foot's distance from the axis times the weights; the direction of `a x m` (`gamma_6`
/// of `|a|_1 |m|_1` times the reach); each halving `gamma_(2r + 4)` as [`on_circle`]'s.
///
/// # Errors
///
/// `Unsupported` for an axis, a point, an offset or a tolerance that is not finite, an
/// axis whose length is zero or not finite, or a negative tolerance; those of
/// [`RailSpans::about`] and of the products; [`SolidError::Cancelled`] when `k`'s cancel
/// token is set (polled once per piece).
pub fn meridian_collapse(
    k: &Kernel,
    nurb: &NurbCurve,
    axis_point: Point3,
    axis: Vec3,
    center: Point3,
    along: f64,
    tol: f64,
) -> Result<Collapse> {
    let finite = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
    if !finite(axis_point) || !finite(axis) || !finite(center) || !along.is_finite() {
        return Err(failed("an axis, centre or offset that is not finite"));
    }
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !(tol >= 0.0) || !tol.is_finite() {
        return Err(failed("a tolerance that is not finite and non-negative"));
    }
    let axis_len = axis.length();
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
    if !(axis_len > 0.0) || !axis_len.is_finite() {
        return Err(failed("an axis whose length is zero or not finite"));
    }
    let a = axis / axis_len;
    // (finite control points and positive weights: checked here first)
    let spans = RailSpans::about(nurb, center)?;
    // the bounds are taken about a point of the axis near the generatrix, never about a far
    // `axis_point` (solidcraft#18018's review)
    let Some((foot, off)) = axis_foot(axis_point, axis, center) else {
        return Ok(Collapse::Unproved);
    };
    let bi = Binomials::new();
    let q = along + tol;
    if let Some(plane) = meridian_plane(nurb, &spans, a, foot, off, center, &bi)? {
        if 12 * nurb.degree() > MAX_DEGREE + 6 {
            return Ok(Collapse::Unproved);
        }
        return collapse_pieces(k, &spans, |h, e, ends| {
            meridian_piece(h, e, ends, &plane, q, tol, &bi)
        });
    }
    if 18 * nurb.degree() > MAX_DEGREE + 6 {
        return Ok(Collapse::Unproved);
    }
    let mut about_foot = RailSpans::about(nurb, foot)?;
    // `foot` is within `off` of a point of the axis in every coordinate: about that point
    // each coefficient moves by at most `off` times the weight's
    let w_max = about_foot
        .spans
        .iter()
        .map(|(_, h)| h[3].max_abs_coefficient())
        .fold(0.0_f64, f64::max);
    about_foot.err += gamma(2) * about_foot.err + off * (w_max + about_foot.err) * (1.0 + gamma(3));
    // `4 |v|^2 q^2`, its rounding charged in `profile_piece`
    let f = 4.0 * axis.length_squared() * (q * q);
    collapse_pieces(k, &about_foot, |h, e, _| {
        profile_piece(h, e, axis, q, f, &bi)
    })
}

/// [`meridian_collapse`]'s pieces: the spans' work list, each piece `decide`d (with whether
/// it starts the generatrix and whether it ends it), halved where undecided. Every decided
/// piece must agree on the signs it reports and on the collapse.
fn collapse_pieces(
    k: &Kernel,
    spans: &RailSpans,
    decide: impl Fn(&[Bernstein2; 4], f64, [bool; 2]) -> Result<PieceCollapse>,
) -> Result<Collapse> {
    let last = spans.spans.len().saturating_sub(1);
    let mut work: Vec<([Bernstein2; 4], f64, usize, [bool; 2])> = spans
        .spans
        .iter()
        .enumerate()
        .rev()
        .map(|(i, (_, h))| (h.clone(), spans.err, 0, [i == 0, i == last]))
        .collect();
    let mut side: Option<[bool; 2]> = None;
    let mut answer: Option<bool> = None;
    let mut pieces = 0_usize;
    while let Some((h, e, depth, ends)) = work.pop() {
        k.check_cancelled(OP)?;
        pieces += 1;
        if pieces > MAX_COLLAPSE_PIECES {
            return Ok(Collapse::Unproved);
        }
        match decide(&h, e, ends)? {
            PieceCollapse::Decided(signs, collapses) => {
                if side.is_some_and(|b| b != signs) || answer.is_some_and(|c| c != collapses) {
                    return Ok(Collapse::Unproved);
                }
                side = Some(signs);
                answer = Some(collapses);
            }
            PieceCollapse::Halve => {
                if depth >= MAX_COLLAPSE_HALVINGS {
                    return Ok(Collapse::Unproved);
                }
                let d = h[3].degrees().0;
                let e = e + gamma(2 * d + 4) * (largest(&h) + e);
                let halves = h.map(|c| c.split_u(0.5));
                let left = halves.clone().map(|(l, _)| l);
                let right = halves.map(|(_, r)| r);
                work.push((right, e, depth + 1, [false, ends[1]]));
                work.push((left, e, depth + 1, [ends[0], false]));
            }
            PieceCollapse::Unbounded => return Ok(Collapse::Unproved),
        }
    }
    Ok(match answer {
        Some(true) => Collapse::Everywhere,
        Some(false) => Collapse::Nowhere,
        None => Collapse::Unproved,
    })
}
