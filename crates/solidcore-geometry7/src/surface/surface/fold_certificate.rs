// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::fold_certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::fold_certificate::*;
pub(crate) use ::solidcore_geometry5::surface::surface::fold_certificate::*;
pub(crate) use ::solidcore_geometry6::surface::surface::fold_certificate::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::certified::above;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::Vec3;
use crate::nurbs::b_spline_surface::p1::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Surface as NlSurface;
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::offset::construction::bernstein::{Bernstein2, Binomials, MAX_DEGREE};
use crate::surface::surface::{Surface, SurfaceKind};

/// Whether `s` (evaluated with out-of-bounds evaluation on, in its STEP parameters) is
/// proved not to fold over `domain` past `natural`, its natural (current STEP) domain.
///
/// # Errors
///
/// Cancellation, and the errors [`crate::error::native_failure`] passes on (an
/// unported call, the port's invariants); every other failure of a construction the
/// certificate makes refuses ([`NotProvedReason::Construction`]).
pub fn certify_no_fold(
    k: &Kernel,
    s: &Surface,
    natural: &Extent2d,
    domain: &Extent2d,
) -> Result<FoldCertificate> {
    Ok(
        crate::error::native_failure(dispatch(k, s, natural, domain))?.unwrap_or_else(|| {
            FoldCertificate::NotProved {
                uv: domain.evaluate(0.5, 0.5),
                reason: NotProvedReason::Construction,
            }
        }),
    )
}

/// [`certify_no_fold`] by surface kind.
fn dispatch(
    k: &Kernel,
    s: &Surface,
    natural: &Extent2d,
    domain: &Extent2d,
) -> Result<FoldCertificate> {
    let centre = domain.evaluate(0.5, 0.5);
    let not = |reason| FoldCertificate::NotProved { uv: centre, reason };
    let (lo, hi) = (domain.min(), domain.max());
    if !(lo.x.is_finite()
        && lo.y.is_finite()
        && hi.x.is_finite()
        && hi.y.is_finite()
        && above(hi.x, lo.x)
        && above(hi.y, lo.y))
    {
        return Ok(not(NotProvedReason::DomainNotFinite));
    }
    match s.kind() {
        // `O + u sx X + v sy Y`: a constant normal
        SurfaceKind::Plane(_) => Ok(FoldCertificate::Proved),
        SurfaceKind::BSpline(b) => polynomial(k, b, natural, domain),
        SurfaceKind::BallPatch(bp) => polynomial(k, bp.net(), natural, domain),
        SurfaceKind::Sphere(_) | SurfaceKind::Cone(_) | SurfaceKind::Torus(_) => {
            analytic::certify(k, s, natural, domain)
        }
        // the normal depends on the generator parameter alone
        SurfaceKind::SurfOfExtrusion(_) | SurfaceKind::SurfOfRevolution(_) => {
            swept(k, s, natural, domain)
        }
        SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::OffsetSurface(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::SrfInVolume(_) => Ok(not(NotProvedReason::KindNotCertified)),
    }
}

/// The certificate of a swept surface: an extrusion `C(u) + v E` (generator parameter
/// `u`) or a revolution of `C(v)` about an axis (generator parameter `v`). Its normal is
/// a rigid copy of one that depends on the generator parameter alone: `C'(u) x E` for the
/// extrusion, and `M(v) = (a x (C(v) - A)) x C'(v)` turned by `u` about the axis (`A` a
/// point of it, `a` its unit direction; times `pi / 180` for degrees) for the revolution.
/// So a continuation along the sweep adds no normal, and no zero of one, the face does
/// not have: proved. A continuation of the generator is proved only for a line
/// generator, whose continuation is the line itself: the extrusion's normal is then
/// constant, and the revolution's `M` is linear in `v`, so `M . d` (`d = M` at the natural
/// domain's middle generator parameter) is positive over the merge domain's generator
/// interval when it is at that interval's ends and at the natural interval's ends inside
/// it (an undecided value is allowed only on the natural interval's closed ends: a pole
/// the face itself has). An extrusion's B-spline generator goes to [`extruded_net`].
/// Other generators' continuations are not proved.
///
/// # Errors
///
/// Those of [`extruded_net`].
fn swept(
    k: &Kernel,
    s: &Surface,
    natural: &Extent2d,
    domain: &Extent2d,
) -> Result<FoldCertificate> {
    let not = |reason| FoldCertificate::NotProved {
        uv: domain.evaluate(0.5, 0.5),
        reason,
    };
    let (generator, generator_is_u, revolution, extrusion) = match s.kind() {
        SurfaceKind::SurfOfExtrusion(e) => (e.gen_curve(), true, None, e.extrusion_vector()),
        SurfaceKind::SurfOfRevolution(r) => (
            r.gen_curve(),
            false,
            Some((r.position().origin(), r.position().z_axis())),
            Vec3::ZERO,
        ),
        _ => return Ok(not(NotProvedReason::KindNotCertified)),
    };
    let (d, n) = if generator_is_u {
        (domain.u_interval(), natural.u_interval())
    } else {
        (domain.v_interval(), natural.v_interval())
    };
    if d.min() >= n.min() && d.max() <= n.max() {
        return Ok(FoldCertificate::Proved);
    }
    let line = match (generator.map(Curve::kind), revolution) {
        (Some(CurveKind::Line(line)), _) => line,
        (Some(CurveKind::BSpline(c)), None) => {
            return extruded_net(k, c, extrusion, n, d);
        }
        _ => return Ok(not(NotProvedReason::GeneratorNotCertified)),
    };
    let Some((origin, axis)) = revolution else {
        // `C' x E`, the same everywhere
        return Ok(FoldCertificate::Proved);
    };
    // `M(t)` and the rounding bound of `M(t) . d`, from the evaluation's own terms
    // (`Line::evaluate_step`: `C = P + t V s`, `C' = V s`) in 1-norms `|.|_1`, which bound
    // every sum of products of components below. Each coordinate of `C` is within
    // `gamma_3 (|P|_1 + |t| |V|_1 |s|)` of `P + t V s` (two products and a sum), `C'`
    // within `gamma_1 |V|_1 |s|` of `V s`, and `C - A` adds `gamma_1 (|C|_1 + |A|_1)`. Each
    // cross product's coordinate is a difference of two products of these (`gamma_2` of
    // `|x|_1 |y|_1`) and the dot a sum of three products (`gamma_3`). Over the at most 11
    // rounding levels, the computed `M . d` is within `gamma_11 S |d|_1` of the exact
    // `M(t) . d` (Higham §3.1), `S = (|P|_1 + |t| |V|_1 |s| + |A|_1) |a|_1 |V|_1 |s|`;
    // `gamma_32` also covers the rounding of `S`, `|d|_1` and their product.
    let canonical = line.canonical_unit();
    let l1 = |v: Vec3| v.x.abs() + v.y.abs() + v.z.abs();
    let (p1, v1, s1) = (
        l1(canonical.point),
        l1(canonical.vector),
        canonical.scale.abs(),
    );
    let m = |t: f64| -> (Vec3, f64) {
        let pv = line.evaluate_step(t, 1);
        let (Some(&c), Some(&tangent)) = (pv.first(), pv.get(1)) else {
            return (Vec3::new(f64::NAN, f64::NAN, f64::NAN), f64::NAN);
        };
        let size = (p1 + t.abs() * v1 * s1 + l1(origin)) * l1(axis) * v1 * s1;
        (axis.cross(c - origin).cross(tangent), size)
    };
    let (middle, _) = m(0.5 * (n.min() + n.max()));
    let dlen = l1(middle);
    let mut ts = vec![d.min(), d.max()];
    ts.extend(
        [n.min(), n.max()]
            .into_iter()
            .filter(|&t| t > d.min() && t < d.max()),
    );
    for t in ts {
        let (mt, size) = m(t);
        let x = mt.dot(middle);
        let e = gamma(32) * size * dlen;
        if !(x.is_finite() && e.is_finite()) {
            return Ok(not(NotProvedReason::GeneratorNotFinite));
        }
        // positive, or undecided on the natural interval's closed ends
        let on_natural = t >= n.min() && t <= n.max();
        if !(above(x, e) || (on_natural && !above(-x, e))) {
            return Ok(not(NotProvedReason::GeneratorTurnsOrVanishes));
        }
    }
    Ok(FoldCertificate::Proved)
}

/// The certificate of an extrusion `C(u) + v E` of a B-spline generator past the
/// generator's natural interval `n`, over the merge domain's generator interval `d`.
/// The extrusion's evaluation continues `C` by its NURBS form's end spans (with
/// out-of-bounds evaluation on), as a B-spline surface's does, and its normal
/// `C'(u) x E` does not depend on `v`; so it is the certificate of the B-spline surface
/// whose net has, for each control point `c` of `C` (homogeneous, weight `w`), the
/// two columns `c` and `c + w E` (degree 1 in `v` over `[0, 1]`: exactly `C(u) + v E`),
/// over `n x [0, 1]` and `d x [0, 1]`. The second column's coordinates are rounded
/// sums, within `gamma_2 (|c| + |w| |E|)` of the exact ones: that is the net's
/// `extra` error ([`net_certificate`]). The normal does not depend on `v`, so the pieces
/// span `[0, 1]` in `v` and are split in `u` only.
fn extruded_net(
    k: &Kernel,
    c: &crate::nurbs::b_spline_curve::p1::BSplineCurve,
    e: Vec3,
    n: crate::geom::extent1d::Extent1d,
    d: crate::geom::extent1d::Extent1d,
) -> Result<FoldCertificate> {
    let not = |reason| FoldCertificate::NotProved {
        uv: Point2::new(0.5 * (d.min() + d.max()), 0.5),
        reason,
    };
    let Some(nurb) = c.gw_nurb() else {
        return Ok(not(NotProvedReason::NetForm));
    };
    let emax = e.x.abs().max(e.y.abs()).max(e.z.abs());
    let mut extra = 0.0_f64;
    let mut net = Vec::new();
    for &cp in nurb.cpts() {
        if cp.z == NOZ {
            return Ok(not(NotProvedReason::NetForm));
        }
        let w = if cp.w == NOW { 1.0 } else { cp.w };
        let moved = CPoint::new(cp.x + w * e.x, cp.y + w * e.y, cp.z + w * e.z, cp.w);
        let size = cp.x.abs().max(cp.y.abs()).max(cp.z.abs()) + w.abs() * emax;
        extra = extra.max(gamma(2) * size);
        net.push(vec![cp, moved]);
    }
    let surface = NlSurface::new(
        net,
        nurb.degree(),
        1,
        nurb.knots().to_vec(),
        vec![0.0, 0.0, 1.0, 1.0],
    )?;
    let natural = Extent2d::from_bounds(n.min(), 0.0, n.max(), 1.0);
    let domain = Extent2d::from_bounds(d.min(), 0.0, d.max(), 1.0);
    net_certificate(k, &surface, &natural, &domain, extra, false)
}

/// The certificate of a B-spline net's continuation.
fn polynomial(
    k: &Kernel,
    b: &BSplineSurface,
    natural: &Extent2d,
    domain: &Extent2d,
) -> Result<FoldCertificate> {
    let centre = domain.evaluate(0.5, 0.5);
    let not = |reason| FoldCertificate::NotProved { uv: centre, reason };
    if b.form() == BSplineSurfaceForm::Polynomial {
        return Ok(not(NotProvedReason::NetForm));
    }
    let Some(nurb) = b.gw_nurb() else {
        return Ok(not(NotProvedReason::NetForm));
    };
    net_certificate(k, nurb, natural, domain, 0.0, true)
}

/// The certificate of the NURBS net `nurb`'s continuation; `extra` bounds, per
/// coefficient, how far the net may be from the exact net of the surface certified
/// (added to the extraction's error `e0`: knot insertion takes convex combinations, so
/// it moves no coefficient by more than the largest input error). `split_v`: whether
/// the normal depends on `v` ([`Form::split_v`]).
fn net_certificate(
    k: &Kernel,
    nurb: &NlSurface,
    natural: &Extent2d,
    domain: &Extent2d,
    extra: f64,
    split_v: bool,
) -> Result<FoldCertificate> {
    match form_of(nurb, extra, split_v)? {
        Ok(form) => certify_pieces(k, &form, natural, domain),
        Err(reason) => Ok(FoldCertificate::NotProved {
            uv: domain.evaluate(0.5, 0.5),
            reason,
        }),
    }
}

/// The pieces of the continuation (see the module header).
fn certify_pieces(
    k: &Kernel,
    form: &Form,
    natural: &Extent2d,
    domain: &Extent2d,
) -> Result<FoldCertificate> {
    let b = Binomials::new();
    let uspans: Vec<[f64; 2]> = form
        .patches
        .iter()
        .filter_map(|c| c.first().map(|p| p.u))
        .collect();
    let vspans: Vec<[f64; 2]> = form
        .patches
        .first()
        .map(|c| c.iter().map(|p| p.v).collect())
        .unwrap_or_default();
    let (nlo, nhi) = (natural.min(), natural.max());
    let mut ubreaks: Vec<f64> = uspans.iter().flat_map(|s| *s).collect();
    ubreaks.extend([nlo.x, nhi.x]);
    let mut vbreaks: Vec<f64> = vspans.iter().flat_map(|s| *s).collect();
    vbreaks.extend([nlo.y, nhi.y]);
    let (lo, hi) = (domain.min(), domain.max());
    // (one cell in `v` when the normal does not depend on `v`)
    let vcells = if form.split_v { GRID } else { 1 };
    let at = |a: f64, b: f64, i: usize, cells: usize| {
        if i == cells {
            b
        } else {
            a + (b - a) * (i as f64 / cells as f64)
        }
    };
    // the `C0` knot lines strictly between the first span's start and the last's end
    let between = |lines: &[f64], spans: &[[f64; 2]]| -> Vec<f64> {
        let (Some(first), Some(last)) = (spans.first(), spans.last()) else {
            return Vec::new();
        };
        lines
            .iter()
            .copied()
            .filter(|&x| above(x, first[0]) && above(last[1], x))
            .collect()
    };
    let (c0u, c0v) = (
        between(&form.c0_lines.0, &uspans),
        between(&form.c0_lines.1, &vspans),
    );
    let inside =
        |r: &Rect| r.x[0] >= nlo.x && r.x[1] <= nhi.x && r.y[0] >= nlo.y && r.y[1] <= nhi.y;
    // a piece cut at knot lines and the natural domain's sides lies in one patch's
    // span (or past an end span, which continues the surface)
    let patch_of = |r: &Rect| {
        let m = r.centre();
        form.patches
            .get(span_of(&uspans, m.x))
            .and_then(|col| col.get(span_of(&vspans, m.y)))
    };
    // the normal on the piece `r`: one unit of the work bound, after a cancel poll
    let work = core::cell::Cell::new(0_usize);
    let normal = |r: &Rect| -> Result<core::result::Result<[Net; 3], NotProvedReason>> {
        k.check_cancelled(OP)?;
        work.set(work.get().saturating_add(1));
        if work.get() > form.max_pieces {
            return Ok(Err(NotProvedReason::WorkBound));
        }
        let Some(patch) = patch_of(r) else {
            return Ok(Err(NotProvedReason::Construction));
        };
        Ok(normal_on(form, patch, r, &b)?.ok_or(NotProvedReason::WeightNotPositive))
    };
    // `None` when the computed `N . d` holds its bound ([`verdict`]); else why not,
    // `failed` when a coefficient has the wrong sign
    let check = |n: &[Net; 3], d: Vec3, strict: bool, failed: NotProvedReason| {
        Ok::<_, crate::error::SolidError>(
            match verdict(&Net::combine(n, d, &b)?, form.levels, strict) {
                Verdict::Holds => None,
                Verdict::Precision => Some(NotProvedReason::Precision),
                Verdict::NotFinite => Some(NotProvedReason::NotFinite),
                Verdict::Fails => Some(failed),
            },
        )
    };
    // `None` when the computed `N . d >= -E` on every piece of the strip `s` (cut at
    // the knot lines and the natural domain's sides); else why not
    let strip = |s: &Rect, d: Vec3, failed: NotProvedReason| -> Result<Option<NotProvedReason>> {
        for x in cuts(s.x[0], s.x[1], &ubreaks) {
            for y in cuts(s.y[0], s.y[1], &vbreaks) {
                let n = match normal(&Rect { x, y })? {
                    Ok(n) => n,
                    Err(why) => return Ok(Some(why)),
                };
                if let Some(why) = check(&n, d, false, failed)? {
                    return Ok(Some(why));
                }
            }
        }
        Ok(None)
    };
    // the strips of `r`'s width across each `C0` knot line one of its sides lies on,
    // inside the merge domain
    let knot_strips = |r: &Rect| -> Vec<Rect> {
        let mut out = Vec::new();
        let (w, h) = (r.x[1] - r.x[0], r.y[1] - r.y[0]);
        for &x in &c0u {
            if x == r.x[1] && above(hi.x, x) {
                out.push(Rect {
                    x: [x, (x + w).min(hi.x)],
                    y: r.y,
                });
            }
            if x == r.x[0] && above(x, lo.x) {
                out.push(Rect {
                    x: [(x - w).max(lo.x), x],
                    y: r.y,
                });
            }
        }
        for &y in &c0v {
            if y == r.y[1] && above(hi.y, y) {
                out.push(Rect {
                    x: r.x,
                    y: [y, (y + h).min(hi.y)],
                });
            }
            if y == r.y[0] && above(y, lo.y) {
                out.push(Rect {
                    x: r.x,
                    y: [(y - h).max(lo.y), y],
                });
            }
        }
        out
    };
    // the mirror of `r` across the natural domain's sides it touches, inside it
    let mirror = |r: &Rect| -> Option<Rect> {
        let side = |x: [f64; 2], n0: f64, n1: f64| -> Option<[f64; 2]> {
            let w = x[1] - x[0];
            let m = if x[1] <= n0 {
                [n0, (n0 + w).min(n1)]
            } else if x[0] >= n1 {
                [(n1 - w).max(n0), n1]
            } else {
                x
            };
            above(m[1], m[0]).then_some(m)
        };
        Some(Rect {
            x: side(r.x, nlo.x, nhi.x)?,
            y: side(r.y, nlo.y, nhi.y)?,
        })
    };
    let mut stack: Vec<(Rect, usize)> = Vec::new();
    for i in 0..GRID {
        for j in 0..vcells {
            for x in cuts(
                at(lo.x, hi.x, i, GRID),
                at(lo.x, hi.x, i + 1, GRID),
                &ubreaks,
            ) {
                for y in cuts(
                    at(lo.y, hi.y, j, vcells),
                    at(lo.y, hi.y, j + 1, vcells),
                    &vbreaks,
                ) {
                    let r = Rect { x, y };
                    if !inside(&r) {
                        stack.push((r, 0));
                    }
                }
            }
        }
    }
    while let Some((r, depth)) = stack.pop() {
        let touching = r.touches(natural);
        let last = depth >= MAX_SPLITS;
        let failure = match normal(&r)? {
            Err(why) => Some(why),
            Ok(n) => {
                // the direction: the normal at the piece's centre (the restriction's
                // derivatives are the patch's scaled by the piece's positive widths, so
                // the direction at its centre (0.5, 0.5) is kept)
                let d = Vec3::new(
                    n[0].v.eval(0.5, 0.5),
                    n[1].v.eval(0.5, 0.5),
                    n[2].v.eval(0.5, 0.5),
                );
                if !(d.x.is_finite() && d.y.is_finite() && d.z.is_finite()) {
                    Some(NotProvedReason::NotFinite)
                } else if d == Vec3::ZERO {
                    Some(NotProvedReason::NormalZero)
                } else {
                    // away from the natural domain: a normal that never vanishes;
                    // touching it, the same unless the piece is down to the last split,
                    // and then a normal that does not turn back against `d`
                    let mut why = check(&n, d, !touching || !last, NotProvedReason::NormalZero)?;
                    // a touching piece's mirror inside the natural domain must not turn
                    // back against `d` either: no reversal across the natural domain's
                    // side (no mirror, a natural domain without width: nothing proved)
                    if why.is_none() && touching {
                        why = match mirror(&r) {
                            Some(m) => strip(&m, d, NotProvedReason::TurnBackAcrossSide)?,
                            None => Some(NotProvedReason::TurnBackAcrossSide),
                        };
                    }
                    // nor across a `C0` knot line, where the normal may jump
                    if why.is_none() {
                        for s in knot_strips(&r) {
                            why = strip(&s, d, NotProvedReason::TurnBackAcrossKnot)?;
                            if why.is_some() {
                                break;
                            }
                        }
                    }
                    why
                }
            }
        };
        let Some(why) = failure else {
            continue;
        };
        if last || why == NotProvedReason::WorkBound {
            return Ok(FoldCertificate::NotProved {
                uv: r.centre(),
                reason: why,
            });
        }
        for q in r.splits(form.split_v) {
            stack.push((q, depth + 1));
        }
    }
    Ok(FoldCertificate::Proved)
}

/// A point of `domain` that `on_face` takes, offered breadth first: its centre, then its
/// quarters' centres, then theirs, at most `budget` points in all (a trim depends on both
/// parameters, so the pieces are always quartered, whatever the normal depends on). The point
/// found, if any, and how many points were offered.
///
/// # Errors
///
/// Cancellation, and those of `on_face`.
pub fn witness_in_box(
    k: &Kernel,
    domain: &Extent2d,
    budget: usize,
    on_face: &mut dyn FnMut(Point2) -> Result<bool>,
) -> Result<(Option<Point2>, usize)> {
    let (lo, hi) = (domain.min(), domain.max());
    if !(lo.x.is_finite() && lo.y.is_finite() && hi.x.is_finite() && hi.y.is_finite()) {
        return Ok((None, 0));
    }
    witness_in(
        k,
        Rect {
            x: [lo.x, hi.x],
            y: [lo.y, hi.y],
        },
        budget,
        on_face,
    )
}

/// Closed-form certificates of the analytic kinds. In their STEP parameters (`u` the
/// angle about the axis, `v` the latitude, height or minor angle; angles in degrees)
/// `Du x Dv = lambda(v) n(u, v)` with `n` a normal field that never vanishes:
/// - sphere: `Du = r cos(v) t`, `Dv = r (-sin(v) rho + cos(v) z)`: `lambda = r^2 cos(v)`;
/// - cone: `Du = r(v) t`, `Dv = r' rho + z` (`|Dv| >= 1`): `lambda = r(v)`, linear;
/// - torus: `Du = (R + r cos(v)) t`, `Dv = r (-sin(v) rho + cos(v) z)`:
///   `lambda = r (R + r cos(v))`.
///
/// So the continuation folds exactly where `lambda` changes sign; `lambda` is shown not
/// to vanish over the merge domain except on the natural domain's closed `v` interval
/// (a pole or apex the face itself has). Its rounding is bounded by `gamma_16` of the
/// terms' sizes, a generous count of the operations in each closed form.
pub mod analytic {
pub(crate) use ::solidcore_geometry5::surface::surface::fold_certificate::analytic::*;

    use super::{FoldCertificate, NotProvedReason};
    use crate::error::Result;
    use crate::geom::certified::above;
    use crate::geom::extent2d::Extent2d;
    use crate::kernel::Kernel;
    use crate::math::det;
    use crate::nurbs::math::gamma;
    use crate::surface::surface::{Surface, SurfaceKind};

    /// The certificate of a sphere, cone or torus; nothing is proved for other kinds.
    ///
    /// # Errors
    ///
    /// None (a `Result` for the dispatcher's signature).
    pub fn certify(
        _k: &Kernel,
        s: &Surface,
        natural: &Extent2d,
        domain: &Extent2d,
    ) -> Result<FoldCertificate> {
        let not = |reason| FoldCertificate::NotProved {
            uv: domain.evaluate(0.5, 0.5),
            reason,
        };
        let (v0, v1) = (domain.min().y, domain.max().y);
        let (n0, n1) = (natural.min().y, natural.max().y);
        let on_natural = |v: f64| v >= n0 && v <= n1;
        // `lambda` at the ends and, for the trigonometric forms, at the extremes of
        // `cos(v)` inside the interval; each with its rounding bound
        let samples: Vec<(f64, f64, f64)> = match s.kind() {
            SurfaceKind::Sphere(sp) => {
                let r2 = sp.radius() * sp.radius();
                cos_extremes(v0, v1)
                    .into_iter()
                    .map(|(v, c)| (v, r2 * c, gamma(16) * r2))
                    .collect()
            }
            SurfaceKind::Cone(c) => [v0, v1]
                .into_iter()
                .map(|v| {
                    let r = c.radius(v);
                    let size = c.radius(0.0).abs() + (c.radius(v) - c.radius(0.0)).abs();
                    (v, r, gamma(16) * size)
                })
                .collect(),
            SurfaceKind::Torus(t) => {
                let (big, small) = (t.major_radius(), t.minor_radius());
                cos_extremes(v0, v1)
                    .into_iter()
                    .map(|(v, c)| {
                        (
                            v,
                            small * (big + small * c),
                            gamma(16) * small.abs() * (big.abs() + small.abs()),
                        )
                    })
                    .collect()
            }
            _ => return Ok(not(NotProvedReason::KindNotCertified)),
        };
        // the sign of `lambda` where it is decided; an undecided value only on the
        // natural domain's closed `v` interval
        let mut sign = 0.0_f64;
        for &(v, x, e) in &samples {
            if !(x.is_finite() && e.is_finite()) {
                return Ok(not(NotProvedReason::AnalyticNotFinite));
            }
            if above(x.abs(), e) {
                let here = x.signum();
                if sign != 0.0 && here != sign {
                    return Ok(not(NotProvedReason::AnalyticTurnsBack));
                }
                sign = here;
            } else if !on_natural(v) {
                return Ok(not(NotProvedReason::AnalyticVanishes));
            }
        }
        if sign == 0.0 {
            return Ok(not(NotProvedReason::AnalyticUndecided));
        }
        Ok(FoldCertificate::Proved)
    }
}
