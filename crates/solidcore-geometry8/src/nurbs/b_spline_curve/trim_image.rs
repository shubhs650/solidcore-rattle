// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::trim_image` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::trim_image::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve::trim_image::*;
use crate::methods::*;

use std::collections::VecDeque;

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::{as_b_spline, ders_basis, span, Nurbs};
use crate::error::Result;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::curve_enclosure::{curve_derivs_over, curve_derivs_over_about, NurbsCurve};
use crate::surface::surface::{Surface, SurfaceKind};

/// Whether the image of the UV trim `trim` on `surface`, the 3D curve `S(c(t))`, has a
/// radius of curvature of at least `tol` at every parameter of `[lo, hi]` (from either side
/// of a knot of the trim or of the surface): certified as the module docs describe.
///
/// `false` (not certified: the caller reports as before) for a rational trim, a trim or
/// surface without a NURBS form, a procedural blend (its net only approximates it), a
/// piece that does not clear or whose range runs off the surface's knots after
/// [`MAX_HALVINGS`] halvings, more than [`MAX_PIECES`] pieces, or a bound that is not
/// finite.
///
/// # Errors
///
/// [`crate::error::SolidError::Unported`] and cancellation.
pub fn radius_clears_on_surface(
    k: &Kernel,
    trim: &BSplineCurve,
    surface: &Surface,
    lo: f64,
    hi: f64,
    tol: f64,
) -> Result<bool> {
    image_clears(k, trim, surface, lo, hi, ImageBound::Radius(tol), &mut 0)
}

/// Whether the image of the UV trim `trim` on `surface`, the 3D curve `S(c(t))`, moves at
/// a speed `|d/dt S(c(t))|` of at least `tol` at every parameter of `[lo, hi]` (from
/// either side of a knot of the trim or of the surface): certified as the module docs
/// describe ("The speed").
///
/// `false` (not certified: the caller reports as before) in the cases
/// [`radius_clears_on_surface`] lists, but for a C0 knot of the trim, which a speed bound
/// does not need to refuse.
///
/// # Errors
///
/// [`crate::error::SolidError::Unported`] and cancellation.
pub fn speed_clears_on_surface(
    k: &Kernel,
    trim: &BSplineCurve,
    surface: &Surface,
    lo: f64,
    hi: f64,
    tol: f64,
) -> Result<bool> {
    image_clears(k, trim, surface, lo, hi, ImageBound::Speed(tol), &mut 0)
}

/// [`radius_clears_on_surface`] and [`speed_clears_on_surface`]: the pieces, halved breadth
/// first, each enclosed on every surface piece it meets ([`piece_clears`]). `enclosed`
/// counts the pieces enclosed.
pub fn image_clears(
    k: &Kernel,
    trim: &BSplineCurve,
    surface: &Surface,
    lo: f64,
    hi: f64,
    bound: ImageBound,
    enclosed: &mut usize,
) -> Result<bool> {
    // (written to accept: a NaN fails)
    let ordered = lo <= hi;
    if !ordered || !bound.tol().is_finite() {
        return Ok(false);
    }
    let curve = match NurbsCurve::of(trim) {
        Ok(c) => c,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(false),
    };
    let polynomial = curve.pw.chunks(4).all(|c| c.get(3) == Some(&1.0));
    if !polynomial {
        return Ok(false);
    }
    // a knot of full multiplicity inside the trim can carry a tangent jump (a C0 corner)
    // that the pieces, cut at the knots, never see: not certified unless its two tangents
    // are certified parallel (a corner has a radius of 0; its speed on either side is
    // bounded by the pieces)
    if matches!(bound, ImageBound::Radius(_)) && has_corner_knot(&curve, lo, hi) {
        return Ok(false);
    }
    // a procedural blend's net only approximates its positions: a bound on the net is no
    // bound on the surface, so its trims are not certified
    match surface.kind_with_nurb(k) {
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Ok(SurfaceKind::ProceduralBlend(_)) | Err(_) => return Ok(false),
        Ok(_) => {}
    }
    let net = match as_b_spline(k, surface) {
        Ok(Some(bs)) => match Nurbs::of(&bs) {
            Ok(n) => n,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(false),
        },
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Ok(None) | Err(_) => return Ok(false),
    };
    let mut cuts = vec![lo];
    for &x in &curve.u {
        if x > lo && x < hi && cuts.last().is_some_and(|&l| x > l) {
            cuts.push(x);
        }
    }
    cuts.push(hi);
    let mut pieces: VecDeque<(f64, f64, u32)> = cuts
        .iter()
        .zip(cuts.iter().skip(1))
        .map(|(&a, &b)| (a, b, 0))
        .collect();
    while let Some((a, b, halvings)) = pieces.pop_front() {
        k.check_cancelled(OP)?;
        *enclosed += 1;
        if *enclosed > MAX_PIECES {
            return Ok(false);
        }
        // a piece whose rounded (u, v) range runs off the surface's knots (easy near a pole
        // on the domain's boundary) is halved like one that does not clear
        match piece_clears(&curve, &net, a, b, bound) {
            Verdict::Clears => continue,
            // both halves hold the middle, and so does one half of each piece halved from
            // them; none of those can clear ([`middle_refutes`]), so the halving would end
            // not certified too, only at the budget or the halvings
            Verdict::Refuted => return Ok(false),
            Verdict::Halve => {}
        }
        let m = 0.5 * (a + b);
        let splits = a < m && m < b;
        if halvings >= MAX_HALVINGS || !splits {
            return Ok(false);
        }
        pieces.push_back((a, m, halvings + 1));
        pieces.push_back((m, b, halvings + 1));
    }
    Ok(true)
}

/// Not upstream: whether the piece `[lo, hi]` of the trim `trim`, inside one of its knot
/// spans, is a sliver at rounding level, in UV and on `surface`:
/// - its UV diameter is at most `length`: a bound from the piece's power coefficients
///   about its middle, enclosed in rounded intervals as [`piece_clears`] encloses them
///   (every point is the middle's point plus the higher terms, each at most its
///   coefficient's magnitude over `s` in `[-1, 1]`);
/// - its image's 3D diameter, bounded by the UV diameter times an enclosure of the
///   surface's Jacobian norm `sqrt(|S_u|² + |S_v|²)` over the piece's UV box
///   ([`piece_range`]: within the span's control points, so a sliver on the top of the
///   surface's knot range does not pass it by the rounding of its coefficients) (from the
///   net's basis functions and their first derivatives over the box and the quotient rule,
///   in rounded intervals, on every polynomial patch the box meets), is at most
///   [`SLIVER_3D_ULPS`] `ε` times the larger of the surface net's largest coordinate and
///   the Jacobian bound times the trim's largest coordinate (the model's rounding, or the
///   trim's rounding carried to 3D). Given the UV bound this holds wherever the Jacobian
///   is enclosed; what it adds is that enclosure, so the sliver's 3D size is certified.
///
/// `false` for a rational trim, a piece that crosses a knot or is not ordered, a procedural
/// blend, and a bound that is not finite.
///
/// # Errors
///
/// A [`crate::error::SolidError::Unported`] or `Cancelled` of the trim's or the surface's
/// data.
pub fn sliver_within(
    k: &Kernel,
    trim: &BSplineCurve,
    surface: &Surface,
    lo: f64,
    hi: f64,
    length: f64,
) -> Result<bool> {
    sliver_within_impl(k, trim, Some(surface), lo, hi, length)
}

fn sliver_within_impl(
    k: &Kernel,
    trim: &BSplineCurve,
    surface: Option<&Surface>,
    lo: f64,
    hi: f64,
    length: f64,
) -> Result<bool> {
    // (written to accept: a NaN fails)
    let ordered = lo <= hi;
    if !ordered || !length.is_finite() {
        return Ok(false);
    }
    let curve = match NurbsCurve::of(trim) {
        Ok(c) => c,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(false),
    };
    let polynomial = curve.pw.chunks(4).all(|c| c.get(3) == Some(&1.0));
    if !polynomial {
        return Ok(false);
    }
    let m = 0.5 * (lo + hi);
    let gap = if hi - m > m - lo { hi - m } else { m - lo };
    let h = Ivl::from(round_up(gap));
    let span_t = span(&curve.u, curve.p, curve.n, m);
    let (Some(&k0), Some(&k1)) = (curve.u.get(span_t), curve.u.get(span_t + 1)) else {
        return Ok(false);
    };
    let inside = k0 <= lo && hi <= k1;
    if !inside {
        return Ok(false);
    }
    let Ok(d) = curve_derivs_over(&curve, Ivl::from(m), curve.p, Some(span_t)) else {
        return Ok(false);
    };
    let (Some(d0), mut ru, mut rv) = (d.first().copied(), Ivl::from(0.0), Ivl::from(0.0)) else {
        return Ok(false);
    };
    let mut rz = Ivl::from(0.0);
    let mut scale = Ivl::from(1.0);
    for (j, dj) in d.iter().enumerate().skip(1) {
        scale = scale * h / Ivl::from(j as f64);
        ru = ru + Ivl::from((dj.x * scale).mag());
        rv = rv + Ivl::from((dj.y * scale).mag());
        if surface.is_none() {
            rz = rz + Ivl::from((dj.z * scale).mag());
        }
    }
    let diameter = Ivl::from(2.0) * (ru * ru + rv * rv + rz * rz).sqrt();
    if !(diameter.hi.is_finite() && diameter.hi <= length) {
        return Ok(false);
    }
    let Some(surface) = surface else {
        return Ok(true);
    };
    // the image: the surface's Jacobian over the piece's UV box
    match surface.kind_with_nurb(k) {
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Ok(SurfaceKind::ProceduralBlend(_)) | Err(_) => return Ok(false),
        Ok(_) => {}
    }
    let net = match as_b_spline(k, surface) {
        Ok(Some(bs)) => match Nurbs::of(&bs) {
            Ok(n) => n,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(false),
        },
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Ok(None) | Err(_) => return Ok(false),
    };
    let taylor = (
        Ivl::checked((d0.x - ru).lo, (d0.x + ru).hi),
        Ivl::checked((d0.y - rv).lo, (d0.y + rv).hi),
    );
    let Some((ur, vr)) = piece_range(&curve, span_t, taylor) else {
        return Ok(false);
    };
    let Some(jacobian) = jacobian_over(&net, ur, vr) else {
        return Ok(false);
    };
    let net_max = net
        .pw
        .chunks(4)
        .map(|c| match c {
            [x, y, z, w] => (Ivl::from(*x) / Ivl::from(*w))
                .mag()
                .max((Ivl::from(*y) / Ivl::from(*w)).mag())
                .max((Ivl::from(*z) / Ivl::from(*w)).mag()),
            _ => f64::NAN,
        })
        .fold(0.0_f64, f64::max);
    let trim_max = curve
        .pw
        .chunks(4)
        .map(|c| match c {
            [x, y, ..] => {
                (Ivl::from(*x) * Ivl::from(*x) + Ivl::from(*y) * Ivl::from(*y))
                    .sqrt()
                    .hi
            }
            _ => f64::NAN,
        })
        .fold(0.0_f64, f64::max);
    let image = (diameter * Ivl::from(jacobian)).hi;
    let carried = (Ivl::from(jacobian) * Ivl::from(trim_max)).lo;
    let allowed = (Ivl::from(SLIVER_3D_ULPS * f64::EPSILON) * Ivl::from(net_max.max(carried))).lo;
    Ok(image.is_finite() && image <= allowed)
}

pub(crate) fn sliver_within_space(
    k: &Kernel,
    trim: &BSplineCurve,
    lo: f64,
    hi: f64,
    length: f64,
) -> Result<bool> {
    sliver_within_impl(k, trim, None, lo, hi, length)
}
