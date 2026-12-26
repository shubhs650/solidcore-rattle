// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector::sphere_span` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_intersector::sphere_span::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_intersector::sphere_span::*;
use crate::methods::*;

use std::collections::VecDeque;

use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{ders_basis, Nurbs};
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::surface::surface::{Surface, SurfaceKind};

/// Not upstream (#16669): whether the image on `surface` of the UV Hermite span
/// `uv = [uv0, duv0, uv1, duv1]` (from `uv0` with derivative `duv0` to `uv1` with `duv1`,
/// its parameter in `[0, 1]`) lies within `tol` of the 3D Hermite span `xyz` (the same
/// layout) at every parameter, on an analytic sphere. The UV points are in `x`, `y` (`z`
/// zero); the derivatives are those the trace scales by its step, as its span test does.
///
/// Both spans are cubic Bezier curves (their control points enclosed in rounded intervals
/// from the Hermite data). The image is the one `Surface::evaluate` gives: it evaluates a
/// sphere through its rational net (its `SmBSplineSurface` base) at the UV point clamped to
/// the net's knot range, so the image is `S(c(N(t)))`, `c` the clamp. Let
/// `D(t) = S(N(t)) − H(t)` with `S` the net's patches, the end patches continued past the
/// knots' range. On each piece `[a, b]` of the parameter, of length `w`, each component of
/// `D` lies in `hull(D(a), D(b)) + D''([a, b]) [−w²/8, 0]` (`piece_bound`), with
/// `D'' = S_uu N_u'² + 2 S_uv N_u' N_v' + S_vv N_v'² + S_u N_u'' + S_v N_v'' − H''`, the net's
/// derivatives enclosed over a UV box holding `N([a, b])` and its clamp (the hull of the
/// piece's control points) and the spans' derivatives over the piece. Where that box leaves
/// the knots' range by `o_u` and `o_v`, `S(c(N)) − S(N)` adds `S_u [−o_u, o_u] +
/// S_v [−o_v, o_v]` per component (the mean value theorem along the segment to the clamped
/// point, which stays in the box). The bound is the length of the enclosure's farthest
/// corner, rounded up. Pieces that do not certify are bisected, at most [`MAX_DEPTH`] times;
/// a parameter where the clamped image's distance lies wholly over `tol` ends the search
/// ([`Refusal::Off`]).
///
/// At a knot of full multiplicity (a double knot of the sphere's quadratic net) the
/// patches meet only C⁰ in the homogeneous net. `joints` bounds, once per span, the jump
/// `J` of the rational first derivative across each such knot: the one-sided homogeneous
/// derivatives' difference on each row, less the multiple `λ P_i` of the row's control
/// point on the knot, bounds it by `max (|r_xyz| + |r_w| M) / w_min` (`M` bounding the net's
/// points, `w_min` its least weight), and a net with `J` over `1e-9 (1 + M)` is refused
/// ([`Refusal::Enclosure`]). Where the piece's UV box holds such a knot, `D'` may jump by
/// `J |N'|` at each of at most three crossings, which adds `3 J |N'| w / 4` per component.
///
/// PROVEN: the piece bound is the Peano kernel form of linear interpolation's remainder,
/// `D(t) − L(t) = −∫ G(t, s) D''(s) ds` with `0 ≤ G` and `∫ G(t, s) ds = (t − a)(b − t) / 2
/// ≤ w² / 8`, for the part of `D` that is C¹ and piecewise C² (the pieces of `D''` hulled
/// over every patch the box meets), plus the interpolation error of each kink
/// `J (t − s)₊`, at most `J w / 4`; the convex hull property; outward rounding throughout.
/// The canonical sphere's `J` is of rounding size (the unit test
/// `the_canonical_net_is_c1_at_its_double_knots`).
///
/// [`SpanImage::NotASphere`] for any other surface kind; [`SpanImage::NotCertified`] with
/// the [`Refusal`].
#[must_use]
pub fn sphere_span_image(surface: &Surface, uv: [Vec3; 4], xyz: [Vec3; 4], tol: f64) -> SpanImage {
    certify(surface, bezier(uv), bezier(xyz), tol)
}

/// Not upstream: [`sphere_span_image`] kept in the surface's sphere span memo
/// (`SphereSpanMemo`) by its inputs' bits, where the kernel memoises
/// ([`Kernel::memoize_curve_caches`]): the same span asked again is answered from the memo,
/// with what certifying it again gives. A surface other than a sphere is not kept.
#[must_use]
pub fn sphere_span_image_kept(
    k: &Kernel,
    surface: &Surface,
    uv: [Vec3; 4],
    xyz: [Vec3; 4],
    tol: f64,
) -> SpanImage {
    if !k.memoize_curve_caches || !matches!(surface.kind(), SurfaceKind::Sphere(_)) {
        return sphere_span_image(surface, uv, xyz, tol);
    }
    let mut key = [0_u64; 25];
    for (slot, x) in key.iter_mut().zip(
        uv.iter()
            .chain(xyz.iter())
            .flat_map(|v| [v.x, v.y, v.z])
            .chain([tol]),
    ) {
        *slot = x.to_bits();
    }
    let memo = surface.continuity_memo().sphere_spans();
    if let Some(image) = memo.get(&key).and_then(decode) {
        return image;
    }
    let image = sphere_span_image(surface, uv, xyz, tol);
    memo.put(key, encode(image));
    image
}

/// The certificate of [`sphere_span_image`] for enclosed Bezier control points.
pub fn certify(surface: &Surface, n: [Iv3; 4], h: [Iv3; 4], tol: f64) -> SpanImage {
    let SurfaceKind::Sphere(sphere) = surface.kind() else {
        return SpanImage::NotASphere;
    };
    let Ok(nurbs) = Nurbs::of(sphere.base().base()) else {
        return SpanImage::NotCertified(Refusal::Enclosure);
    };
    let domain = (
        knot_range(&nurbs.u, nurbs.p, nurbs.nu),
        knot_range(&nurbs.v, nurbs.q, nurbs.nv),
    );
    let (Some(du), Some(dv)) = domain else {
        return SpanImage::NotCertified(Refusal::Enclosure);
    };
    // both sides moved by the 3D span's start, so the enclosures of the net's quotients
    // are not widened by the size of the coordinates
    let [cx, cy, cz] = h[0].map(Ivl::mid);
    let origin = [Ivl::from(cx), Ivl::from(cy), Ivl::from(cz)];
    let mut pw = Vec::new();
    for c in nurbs.pw.chunks_exact(4) {
        if let [x, y, z, w] = *c {
            let w = Ivl::from(w);
            pw.extend([
                Ivl::from(x) - origin[0] * w,
                Ivl::from(y) - origin[1] * w,
                Ivl::from(z) - origin[2] * w,
                w,
            ]);
        }
    }
    let (Some(ju), Some(jv)) = (joints(&nurbs, &pw, true), joints(&nurbs, &pw, false)) else {
        return SpanImage::NotCertified(Refusal::Enclosure);
    };
    let net = Shifted {
        nurbs,
        pw,
        du,
        dv,
        ju,
        jv,
    };
    let h = h.map(|q| [q[0] - origin[0], q[1] - origin[1], q[2] - origin[2]]);
    let curves = Curves {
        dn: derivative(&n),
        ddn: derivative(&derivative(&n)),
        ddh: derivative(&derivative(&h)),
        n: n.to_vec(),
        h: h.to_vec(),
    };
    let ends = (
        point_value(&net, &curves, 0.0),
        point_value(&net, &curves, 1.0),
    );
    let (Some(d0), Some(d1)) = ends else {
        return SpanImage::NotCertified(Refusal::Enclosure);
    };
    if off(d0.clamped, tol) || off(d1.clamped, tol) {
        return SpanImage::NotCertified(Refusal::Off);
    }
    let mut worst = 0.0_f64;
    // breadth first: a span off the curve is found at a coarse piece's middle before the
    // pieces of a level are refined
    let mut queue = VecDeque::from([(0.0_f64, d0.continued, 1.0_f64, d1.continued, 0_u32)]);
    while let Some((a, da, b, db, depth)) = queue.pop_front() {
        // a missing bound (an enclosure that failed) does not certify
        if let Some(bound) = piece_bound(&net, &curves, a, da, b, db) {
            if bound <= tol {
                worst = worst.max(bound);
                continue;
            }
        }
        if depth >= MAX_DEPTH {
            return SpanImage::NotCertified(Refusal::Depth);
        }
        let m = 0.5 * (a + b);
        let Some(dm) = point_value(&net, &curves, m) else {
            return SpanImage::NotCertified(Refusal::Enclosure);
        };
        if off(dm.clamped, tol) {
            return SpanImage::NotCertified(Refusal::Off);
        }
        queue.push_back((a, da, m, dm.continued, depth + 1));
        queue.push_back((m, dm.continued, b, db, depth + 1));
    }
    SpanImage::Certified(worst)
}
