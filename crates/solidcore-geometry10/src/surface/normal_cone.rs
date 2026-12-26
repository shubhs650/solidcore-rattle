// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::normal_cone` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::normal_cone::*;
pub(crate) use ::solidcore_geometry7::surface::normal_cone::*;
use crate::methods::*;

use crate::curve::curve::Curve;
use crate::error::Result;
use crate::geom::certified::above;
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::math::gamma;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Surface as NlSurface;
use crate::surface::ball_patch::{BallPatch, ON_SPHERE_REL_TOL};
use crate::surface::surf_of_extrusion::p1::SurfOfExtrusion;
use crate::surface::surf_of_revolution::p1::SurfOfRevolution;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;

/// Not upstream (#19680): whether every point within `rho` of the segment `ends` lies
/// within `band` of `surface`, proved with its rounding: a plane by the signed distance
/// (affine, so read at the two ends); a cylinder by the distance from its axis and a
/// sphere by the distance from its centre, each convex along the segment, so at most that
/// at an end and at least the distance from the axis's (the centre's) foot to the segment;
/// a linear sweep (an extrusion, or a B-spline net linear in one direction: module docs) by
/// its ruling `A(u) + t D(u)` at a parameter `u` found by dropping the end `a` (moved along
/// `e` to `A`'s start) onto `A`: each end of the segment is read against the point of the
/// ruling its own `t` gives (within `0..=1` for a net), and the distance of a point of the
/// segment from the point of the ruling at the interpolated `t` is convex along it, so at
/// most that at an end. The drop only says where to look; the distances are read at the
/// points it gives. `false` for any other kind.
///
/// # Errors
///
/// The kernel's cancellation and the generator's evaluation.
pub fn tube_within_band(
    k: &Kernel,
    surface: &Surface,
    ends: [Vec3; 2],
    rho: f64,
    band: f64,
) -> Result<bool> {
    let mut surface = surface;
    for _ in 0..STEP_DEPTH {
        match surface.kind() {
            SurfaceKind::Step(s) => match s.surface() {
                Some(inner) => surface = inner,
                None => return Ok(false),
            },
            _ => break,
        }
    }
    let [a, b] = ends;
    // the band about a radius `r` held by distances `lo..=hi`, each read to `e`
    let between = |lo: f64, hi: f64, r: f64, e: f64| {
        let (lo, hi) = (lo - rho - e, hi + rho + e);
        lo.is_finite() && hi.is_finite() && r - band <= lo && hi <= r + band
    };
    Ok(match surface.kind() {
        SurfaceKind::Plane(p) => {
            let (o, n) = (p.position().origin(), p.position().z_axis());
            let e = gamma(16) * (a.length() + b.length() + o.length());
            let far = (a - o).dot(n).abs().max((b - o).dot(n).abs());
            between(0.0, far, 0.0, e)
        }
        SurfaceKind::Cone(c) if c.tan_semi_angle() == 0.0 => {
            let (o, ax) = (c.rev.position.origin(), c.rev.position.z_axis());
            let q = |p: Vec3| {
                let v = p - o;
                v - ax * v.dot(ax)
            };
            let (qa, qb) = (q(a), q(b));
            let r = c.base_radius().abs();
            let e = gamma(16) * (a.length() + b.length() + o.length() + r);
            let lo = to_segment(Vec3::new(0.0, 0.0, 0.0), qa, qb);
            between(lo, qa.length().max(qb.length()), r, e)
        }
        SurfaceKind::Sphere(sp) => {
            let c = sp.base.position.origin();
            let r = sp.radius().abs();
            let e = gamma(16) * (a.length() + b.length() + c.length() + r);
            let lo = to_segment(c, a, b);
            between(lo, (a - c).length().max((b - c).length()), r, e)
        }
        SurfaceKind::SurfOfExtrusion(_) | SurfaceKind::BSpline(_) => {
            let sweep = match surface.kind() {
                SurfaceKind::SurfOfExtrusion(x) => Sweep::of_extrusion(x),
                SurfaceKind::BSpline(s) => s.gw_nurb().and_then(Sweep::of_net),
                _ => None,
            };
            let Some(sweep) = sweep else {
                return Ok(false);
            };
            let domain = sweep.a.natural_interval();
            let first = sweep.a.evaluate_point(k, domain.min())?;
            let start = a - sweep.e * (a - first).dot(sweep.e);
            let Some((u, _)) = crate::curve::proximity::foot_on(k, &sweep.a, &domain, start)?
            else {
                return Ok(false);
            };
            let on = sweep.a.evaluate_point(k, u)?;
            let d = match &sweep.b {
                Some(curve) => curve.evaluate_point(k, u)? - on,
                None => sweep.e,
            };
            let dd = d.dot(d);
            if !(dd.is_finite() && dd > 0.0) {
                return Ok(false);
            }
            // the ruling through `on` along `d`, within the sweep's `t` range
            let t_of = |x: Vec3| {
                let t = (x - on).dot(d) / dd;
                if sweep.b.is_some() {
                    t.clamp(0.0, 1.0)
                } else {
                    t
                }
            };
            let far = [a, b]
                .iter()
                .map(|&x| (x - on - d * t_of(x)).length())
                .fold(0.0_f64, f64::max);
            let e = gamma(16) * (a.length() + b.length() + on.length() + d.length());
            between(0.0, far, 0.0, e)
        }
        _ => false,
    })
}

/// Not upstream (#19680): the width of a proved strip between the intersection curve
/// `curve` of `own` and `crossing` (over `interval`) and the piece of `seam` over
/// `seam_interval`, a seam of a face on `own` (docs/booleans.md, "Seams and poles").
/// The strip is proved when the whole seam piece lies within `band`, the band of both
/// tolerances, of `crossing` (enclosed by its tube, [`Curve::piece_tube`], and the closed
/// form of [`tube_within_band`]: a plane, cylinder, sphere or extrusion), and the two surfaces are
/// proved to cross along the curve, never tangent, by their normal cones: a point of `own`
/// within `band` of `crossing` there lies within `band / sin theta` of the curve
/// ([`intersection_reach`] at `band`), and that reach is the width returned. Between the
/// curve and the seam the gap between the surfaces grows with the distance across the
/// curve, so the whole strip lies within the band of both surfaces, and the seam, an edge
/// within that band of both, is the curve's edge there, once the two are proved within the
/// width of each other (`find_edge_proved_along`). `None` where any of it is not proved.
///
/// # Errors
///
/// The kernel's cancellation.
#[allow(clippy::too_many_arguments)] // the curve, its two surfaces, the seam piece, the band
pub fn seam_strip_width(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    own: &Surface,
    crossing: &Surface,
    seam: &Curve,
    seam_interval: &Extent1d,
    band: f64,
) -> Result<Option<f64>> {
    if !(band.is_finite() && band > 0.0) {
        return Ok(None);
    }
    let Some((ends, rho)) = seam.piece_tube(seam_interval.min(), seam_interval.max())? else {
        return Ok(None);
    };
    point_strip_width(k, curve, interval, own, crossing, ends, rho, band)
}

/// Not upstream (#19680): [`seam_strip_width`] for the segment `ends` widened by `rho` (a
/// point on a seam: both ends that point, `rho` zero).
///
/// # Errors
///
/// The kernel's cancellation.
#[allow(clippy::too_many_arguments)] // the curve, its two surfaces, the seam piece, the band
pub(crate) fn point_strip_width(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    own: &Surface,
    crossing: &Surface,
    ends: [Vec3; 2],
    rho: f64,
    band: f64,
) -> Result<Option<f64>> {
    if !(band.is_finite() && band > 0.0 && tube_within_band(k, crossing, ends, rho, band)?) {
        return Ok(None);
    }
    sweep_intersection_reach(k, curve, interval, own, crossing, band)
}
