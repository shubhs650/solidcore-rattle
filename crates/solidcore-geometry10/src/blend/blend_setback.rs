// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_setback` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry4::blend::blend_setback::*;
pub(crate) use ::solidcore_geometry5::blend::blend_setback::*;
pub(crate) use ::solidcore_geometry6::blend::blend_setback::*;
use crate::methods::*;
 // the fork's NaN-safe tests

use crate::error::blend::{BlendFailure, CornerInput, CornerStep, EaseStop};
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::surface::surface::assert_valid::grid_has_non_monotonic_points_to_rounding;
use crate::surface::surface::{Surface, SurfaceKind};
pub mod convexity;
pub mod curved;
pub mod face_plane;
pub mod graph;
pub(crate) mod qp {
    pub(crate) use ::solidcore_geometry4::blend::blend_setback::qp::*;
    pub(crate) use ::solidcore_geometry5::blend::blend_setback::qp::*;
}
pub mod saddle;
pub mod scale;
pub mod spring;

pub use curved::{no_more_concave, round_end_curvature};
pub use face_plane::{FacePlane, Hom2};
pub use spring::{spring_curve, SpringCurve, SpringHalf};

pub use scale::{bisect_thousandths, model_rounds, unequal_radii};
pub use scale::{certified_scale, CertifiedScale};

/// `SmBlendSetback::EaseSurface` (the fork's `sm_EaseSurface`, moved here unchanged): the
/// surface whose sections ease from `from`'s to `to`'s over the ramps along `along`, the
/// rails' direction, in which both run over the same interval with the same rail parameter: `P = (1 - w) From + w To` in homogeneous coordinates, `w` the C2 law,
/// so `P` is `From` to second order where `w` is 0 and `To` where it is 1. Exact: both
/// surfaces are raised to common degrees and knots, put in Bezier form along the rails, and
/// each span's net multiplied by the law's Bernstein form. The span ends keep their knots at
/// the new degree's multiplicity.
///
/// # Errors
/// `SM_ERR` where the fork `SER(SM_ERR)`s, each an [`EaseStop`]
/// ([`BlendFailure::EaseNotBuilt`]): other rail intervals, a turned `to` that does not
/// turn, a ramp end outside the surface, nets that do not match, an interior knot below full
/// multiplicity, two ramps over one span or a weight not above `SM_EFF_ZERO`; those of the
/// surface operations.
#[allow(clippy::too_many_lines)] // one fork routine
pub fn ease_surface(
    from: &BSplineSurface,
    to: &BSplineSurface,
    along: SurfParamType,
    ramps: &[EaseRamp],
) -> Result<BSplineSurface> {
    let across = if along == SurfParamType::U {
        SurfParamType::V
    } else {
        SurfParamType::U
    };
    let (a, b) = ease_prologue(
        EaseSide::Net(Box::new(from.clone())),
        EaseSide::Net(Box::new(to.clone())),
        along,
        across,
    )?;
    ease_nets(a, b, along, across, ramps)
}

/// [`ease_surface`] of two fillet surfaces that may be the fork's procedural blends
/// (`SmProceduralBlend`): the fork's `EaseSurface`
/// takes them as `SmBSplineSurface`s, and its copies' `Reparameterize`, `Reverse` and
/// `EvaluatePoint` are a blend's own (its map follows, its points are its
/// definition's); the ease itself is made of the nets. Surfaces that are not blends go
/// through [`ease_surface`] on their B-spline parts, as before.
///
/// # Errors
///
/// Those of [`ease_surface`]; `SM_ERR_NULL_POINTER` for a surface with no B-spline part.
pub fn ease_surface_of(
    k: &Kernel,
    from: &Surface,
    to: &Surface,
    along: SurfParamType,
    ramps: &[EaseRamp],
) -> Result<BSplineSurface> {
    let part = |s: &Surface| -> Result<BSplineSurface> {
        Ok(nurb_form(k, s)?
            .ok_or_else(|| {
                SolidError::blend(
                    OP,
                    BlendFailure::EaseGeometryNotBSpline(
                        crate::error::blend::EaseGeometry::RoundSurface,
                    ),
                )
            })?
            .into_owned())
    };
    let blend = |s: &Surface| matches!(s.kind(), SurfaceKind::ProceduralBlend(_));
    if !blend(from) && !blend(to) {
        return ease_surface(&part(from)?, &part(to)?, along, ramps);
    }
    let across = if along == SurfParamType::U {
        SurfParamType::V
    } else {
        SurfParamType::U
    };
    // (crFrom.Copy, crTo.Copy: a blend's copy keeps its definition)
    let side = |s: &Surface| -> Result<EaseSide<'_>> {
        Ok(if blend(s) {
            EaseSide::Blend(k, Box::new(s.copy(k)?))
        } else {
            EaseSide::Net(Box::new(part(s)?))
        })
    };
    let (a, b) = ease_prologue(side(from)?, side(to)?, along, across)?;
    ease_nets(a, b, along, across, ramps)
}

/// A surface `EaseSurface` orients: a B-spline, or a procedural blend whose
/// reparametrization, reversal and points are its own.
pub enum EaseSide<'k> {
    /// An `SmBSplineSurface` (or the B-spline part of an analytic one).
    Net(Box<BSplineSurface>),
    /// The fork's `SmProceduralBlend`.
    Blend(&'k Kernel, Box<Surface>),
}

impl EaseSide<'_> {
    fn natural_uv_domain(&self) -> Result<Extent2d> {
        match self {
            Self::Net(b) => Ok(b.natural_uv_domain()),
            Self::Blend(k, s) => s.natural_uv_domain_with_nurb(k),
        }
    }

    fn reparameterize(&mut self, domain: &Extent2d) -> Result<()> {
        match self {
            Self::Net(b) => b.reparameterize(domain),
            Self::Blend(k, s) => s.reparameterize(k, domain),
        }
    }

    fn reverse(&mut self, dir: SurfParamType) -> Result<()> {
        match self {
            Self::Net(b) => b.reverse(dir),
            Self::Blend(k, s) => s.reverse(k, dir),
        }
    }

    fn evaluate_point(&self, uv: Point2) -> Result<Point3> {
        match self {
            Self::Net(b) => b.evaluate_point(uv),
            Self::Blend(k, s) => s.evaluate_point(k, uv),
        }
    }

    /// The net the ease is made of.
    fn into_net(self) -> Result<BSplineSurface> {
        match self {
            Self::Net(b) => Ok(*b),
            Self::Blend(_, s) => match s.into_kind() {
                SurfaceKind::ProceduralBlend(pb) => Ok(pb.net),
                _ => Err(missing_defect(
                    "a blend side is made only of a procedural blend, and its copy keeps its kind",
                )),
            },
        }
    }
}

/// `EaseSurface`'s first block: `to` on `from`'s domain, turned across when it runs the
/// other way; returns the two nets.
fn ease_prologue(
    a: EaseSide<'_>,
    mut b: EaseSide<'_>,
    along: SurfParamType,
    across: SurfParamType,
) -> Result<(BSplineSurface, BSplineSurface)> {
    // the same domain: along, the rail parameter in both; across, crFrom's
    let dom_a = a.natural_uv_domain()?;
    let dom_b = b.natural_uv_domain()?;
    let along_a = interval_in(&dom_a, along);
    let along_b = interval_in(&dom_b, along);
    let param_tol = 1.0e-9 * (1.0 + along_a.length());
    if (along_a.min() - along_b.min()).abs() > param_tol
        || (along_a.max() - along_b.max()).abs() > param_tol
    {
        return Err(ease_stop(EaseStop::RailIntervalsDiffer));
    }
    let across_a = interval_in(&dom_a, across);
    let new_b = Extent2d::from_points(
        uv_at(along, along_a.min(), across_a.min()),
        uv_at(along, along_a.max(), across_a.max()),
    );
    b.reparameterize(&new_b)?;
    // the same rail at the across direction's start in both: crTo's turned if it runs the
    // other way
    {
        let t = along_a.evaluate(0.5);
        let at0 = uv_at(along, t, across_a.min());
        let at1 = uv_at(along, t, across_a.max());
        let a0 = a.evaluate_point(at0)?;
        let b0 = b.evaluate_point(at0)?;
        let b1 = b.evaluate_point(at1)?;
        if a0.distance(b1) < a0.distance(b0) {
            b.reverse(across)?;
            b.reparameterize(&new_b)?;
            let now = b.evaluate_point(at0)?;
            if now.distance(b1) > 1.0e-9 * (1.0 + b0.distance(b1)) {
                return Err(ease_stop(EaseStop::TurnedSurfaceNotTurned));
            }
        }
    }

    Ok((a.into_net()?, b.into_net()?))
}

/// `sm_SbRoundJets`: a round's homogeneous derivatives along its rails at its end section,
/// to order `k`, by the mean arc length of its rails, and its across degree; the rows in the
/// section's standard form across, so that they are the round's geometry's, not its
/// parametrization's (not the fork's, tangency-labs/solidcore#2697).
pub fn round_jets(
    kernel: &Kernel,
    round: &Round<'_>,
    k: usize,
) -> core::result::Result<RoundJets, Refusal> {
    let along = round.along;
    if along != SurfParamType::U && along != SurfParamType::V {
        return Err(Refusal::invalid(
            "SmBlendSetback: a round's rails run along u or v",
        ));
    }
    let across = if along == SurfParamType::U {
        SurfParamType::V
    } else {
        SurfParamType::U
    };
    // Copy, then SM_CAST_PTR(SmBSplineSurface, pCopy) (NER): an analytic round's NURB, a
    // procedural blend's net
    let mut s = nurb_form(kernel, round.surface)?
        .ok_or_else(|| {
            Refusal::from(
                Failure::new(
                    OP,
                    BlendFailure::CornerUnbuildable(CornerStep::RoundSurfaceNotBSpline),
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error(),
            )
        })?
        .into_owned();
    let p = s.degree(along);
    let dom = s.natural_uv_domain();
    let along_ivl = interval_in(&dom, along);
    let end = round.end;
    let param_tol = 1.0e-12 * (1.0 + along_ivl.length() + end.abs());
    // the round lies below its end when the corner lies above it
    let inside = if round.corner_above {
        end > along_ivl.min() + param_tol && end <= along_ivl.max() + param_tol
    } else {
        end >= along_ivl.min() - param_tol && end < along_ivl.max() - param_tol
    };
    if !inside {
        return Err(Refusal::invalid(
            "SmBlendSetback: a round's end section lies outside its rails' interval",
        ));
    }
    raise_knot(&mut s, along, end, p, param_tol)?;

    let find_end = |knots: &[f64]| knots.iter().position(|&x| !((x - end).abs() > param_tol));
    {
        let canonical = s.canonical()?;
        let knots = if along == SurfParamType::U {
            &canonical.u_knots
        } else {
            &canonical.v_knots
        };
        let ia = find_end(knots).ok_or_else(|| defect(WHY_END_KNOT))?;
        // the span on the round's side, raised to Bezier form at its other end
        let ib = if round.corner_above {
            ia.checked_sub(1).ok_or_else(|| defect(WHY_END_KNOT))?
        } else {
            ia + 1
        };
        let other = el(knots, ib)?;
        raise_knot(&mut s, along, other, p, param_tol)?;
    }
    let canonical = s.canonical()?;
    let (knots, mults, across_knots) = if along == SurfParamType::U {
        (
            &canonical.u_knots,
            &canonical.u_multiplicities,
            &canonical.v_knots,
        )
    } else {
        (
            &canonical.v_knots,
            &canonical.v_multiplicities,
            &canonical.u_knots,
        )
    };
    if across_knots.len() != 2 {
        return Err(Refusal::invalid(
            "SmBlendSetback: a round must be one Bezier span across its rails",
        ));
    }
    let ia = find_end(knots).ok_or_else(|| defect(WHY_END_KNOT))?;
    let row_of = |knot: usize| -> Result<usize> {
        if knot == 0 {
            return Ok(0);
        }
        let s: usize = mults.get(..knot).ok_or_else(past_table)?.iter().sum();
        s.checked_sub(1).ok_or_else(past_table)
    };
    let lq = s.degree(across);
    let pts = &canonical.control_points;
    let weights = &canonical.weights;
    let along_count = pts.len() / (lq + 1);
    let at_net = |i: usize, j: usize| -> Result<Hom> {
        let idx = if along == SurfParamType::U {
            i * (lq + 1) + j
        } else {
            j * along_count + i
        };
        let w = if weights.is_empty() {
            1.0
        } else {
            el(weights, idx)?
        };
        let pt = el(pts, idx)?;
        Ok([pt.x * w, pt.y * w, pt.z * w, w])
    };
    let row = row_of(ia)?;
    let delta = if round.corner_above {
        el(knots, ia)?
            - el(
                knots,
                ia.checked_sub(1).ok_or_else(|| defect(WHY_END_KNOT))?,
            )?
    } else {
        el(knots, ia + 1)? - el(knots, ia)?
    };
    let not_bezier = || {
        SolidError::blend(
            OP,
            BlendFailure::CornerUnbuildable(CornerStep::RoundEndSpanNotBezier),
        )
    };
    if !(delta > 0.0) {
        return Err(not_bezier().into());
    }
    // the span's rows in increasing rail parameter, Q[0 ..= p]
    let first_row = if round.corner_above {
        row.checked_sub(p).ok_or_else(past_table)?
    } else {
        row
    };
    let mut rows = vec![vec![HOM_ZERO; lq + 1]; p + 1];
    for (i, qi) in rows.iter_mut().enumerate() {
        for (j, qij) in qi.iter_mut().enumerate() {
            if first_row + i >= along_count {
                return Err(not_bezier().into());
            }
            *qij = at_net(first_row + i, j)?;
        }
    }
    let mut h = vec![vec![HOM_ZERO; lq + 1]; k + 1];
    for j in 0..=lq {
        // derivatives at the span's end the round meets its end section at: forward
        // differences from that end, signed by the parameter
        let at_top = round.corner_above;
        for d in 0..=k {
            if d > p {
                continue;
            }
            let mut hd = HOM_ZERO;
            let mut fall = 1.0;
            for l in 0..d {
                fall *= (p - l) as f64 / delta;
            }
            for l in 0..=d {
                let sign = if (d - l) % 2 == 0 { 1.0 } else { -1.0 };
                let c = fall * binomial(d, l)? * sign;
                // at the top: sum_l (-1)^(d-l) C(d,l) Q[p - d + l]; at the bottom:
                // sum_l (-1)^(d-l) C(d,l) Q[l]
                let qi = if at_top { p - d + l } else { l };
                hd = axpy(&hd, c, el_ref(el_ref(&rows, qi)?, j)?);
            }
            *el_mut(el_mut(&mut h, d)?, j)? = hd;
        }
    }

    // the weights' share: G = H / W, W the rails' mean weight (the fork's d1de555), once the
    // section is in its standard form across (tangency-labs/solidcore#2697)
    if k > 2 {
        // the jets are taken to second order
        return Err(defect(WHY_ORDER).into());
    }
    standard_form_across(&mut h, lq, k)?;
    let mut sw = [0.0; 3];
    for (d, swd) in sw.iter_mut().enumerate().take(k + 1) {
        let hd = el_ref(&h, d)?;
        *swd = 0.5 * (el_ref(hd, 0)?[3] + el_ref(hd, lq)?[3]);
    }
    if !(sw[0] > 0.0) {
        return Err(Refusal::invalid(
            "SmBlendSetback: a round's weights must be positive",
        ));
    }
    let rho0 = 1.0 / sw[0];
    let rho1 = -sw[1] / (sw[0] * sw[0]);
    let rho2 = (2.0 * sw[1] * sw[1] - sw[0] * sw[2]) / (sw[0] * sw[0] * sw[0]);
    let mut g = h.clone();
    for j in 0..=lq {
        let h0j = el(el_ref(&h, 0)?, j)?;
        let mut g0 = HOM_ZERO;
        let mut g1 = HOM_ZERO;
        let mut g2 = HOM_ZERO;
        g0 = axpy(&g0, rho0, &h0j);
        if k >= 1 {
            g1 = axpy(&g1, rho1, &h0j);
            g1 = axpy(&g1, rho0, el_ref(el_ref(&h, 1)?, j)?);
        }
        if k >= 2 {
            g2 = axpy(&g2, rho2, &h0j);
            g2 = axpy(&g2, 2.0 * rho1, el_ref(el_ref(&h, 1)?, j)?);
            g2 = axpy(&g2, rho0, el_ref(el_ref(&h, 2)?, j)?);
        }
        *el_mut(el_mut(&mut g, 0)?, j)? = g0;
        if k >= 1 {
            *el_mut(el_mut(&mut g, 1)?, j)? = g1;
        }
        if k >= 2 {
            *el_mut(el_mut(&mut g, 2)?, j)? = g2;
        }
    }
    // the rails' points and their first two derivatives by t, from the homogeneous ones
    let mut speed = 0.0;
    let mut accel = 0.0;
    for e in 0..2 {
        let c = if e == 0 { 0 } else { lq };
        let a0 = el(el_ref(&g, 0)?, c)?;
        let w0 = a0[3];
        let w1 = if k >= 1 {
            el(el_ref(&g, 1)?, c)?[3]
        } else {
            0.0
        };
        let w2 = if k >= 2 {
            el(el_ref(&g, 2)?, c)?[3]
        } else {
            0.0
        };
        let p0 = Vec3::new(a0[0] / w0, a0[1] / w0, a0[2] / w0);
        let mut p1 = Vec3::ZERO;
        let mut p2 = Vec3::ZERO;
        if k >= 1 {
            let a1 = el(el_ref(&g, 1)?, c)?;
            p1 = (Vec3::new(a1[0], a1[1], a1[2]) - p0 * w1) / w0;
        }
        if k >= 2 {
            let a2 = el(el_ref(&g, 2)?, c)?;
            p2 = (Vec3::new(a2[0], a2[1], a2[2]) - p1 * (2.0 * w1) - p0 * w2) / w0;
        }
        let len = p1.length();
        if !(len > 0.0) {
            return Err(Refusal::invalid(
                "SmBlendSetback: a round's rails do not move along it at its end",
            ));
        }
        speed += 0.5 * len;
        accel += 0.5 * p1.dot(p2) / len;
    }
    // the parameter along: s, ds/dt = speed; dt/ds = 1 / speed, d2t/ds2 = -accel / speed^3
    let ts = 1.0 / speed;
    let tss = -accel / (speed * speed * speed);
    for j in 0..=lq {
        let g0 = el(el_ref(&g, 0)?, j)?;
        *el_mut(el_mut(&mut h, 0)?, j)? = g0;
        if k >= 1 {
            let g1 = el(el_ref(&g, 1)?, j)?;
            *el_mut(el_mut(&mut h, 1)?, j)? = axpy(&HOM_ZERO, ts, &g1);
        }
        if k >= 2 {
            let g1 = el(el_ref(&g, 1)?, j)?;
            let g2 = el(el_ref(&g, 2)?, j)?;
            *el_mut(el_mut(&mut h, 2)?, j)? = axpy(&axpy(&HOM_ZERO, ts * ts, &g2), tss, &g1);
        }
    }
    Ok(RoundJets { h, q: lq })
}

/// Whether the built round runs across its end opposite to the model.
/// Returns no orientation if the boundary jets do not agree to working roundoff.
pub fn model_end_reversal(
    kernel: &Kernel,
    model: &Round<'_>,
    actual: &Round<'_>,
    origin: Point3,
) -> core::result::Result<Option<bool>, Refusal> {
    let model_jets = round_jets(kernel, model, 1)?;
    let actual_jets = round_jets(kernel, actual, 1)?;
    if model_jets.q != actual_jets.q {
        return Ok(None);
    }
    let at_origin = |h: &Hom| {
        [
            h[0] - origin.x * h[3],
            h[1] - origin.y * h[3],
            h[2] - origin.z * h[3],
            h[3],
        ]
    };
    let same = |a: &Hom, b: &Hom, direction: f64| {
        at_origin(a).into_iter().zip(at_origin(b)).all(|(x, y)| {
            x.is_finite()
                && y.is_finite()
                && (x - direction * y).abs() <= EFF_ZERO * (1.0 + x.abs().max(y.abs()))
        })
    };
    let direction = if model.corner_above == actual.corner_above {
        1.0
    } else {
        -1.0
    };
    Ok([false, true].into_iter().find(|&reverse| {
        model_jets
            .h
            .iter()
            .zip(&actual_jets.h)
            .enumerate()
            .all(|(order, (m, a))| {
                m.iter().enumerate().all(|(i, point)| {
                    let j = if reverse { model_jets.q - i } else { i };
                    a.get(j).is_some_and(|other| {
                        same(point, other, if order == 0 { 1.0 } else { direction })
                    })
                })
            })
    }))
}

/// `SmBlendSetback::FillHole`: the hole the rounds leave at a corner of the faces, filled to
/// `order` (1: G1, 2: G2) by the setback split (module docs). `tol`: the length the faces and
/// the rounds' ends are matched to (the rounds' rails on their faces, their end rows' first
/// columns on the faces' planes). The fill is not held to the faces' half-spaces here:
/// [`containment`] bounds that.
///
/// The cycle: round m between faces m (its setback patch's `v = 0`) and `m + 1`. The domain:
/// the regular n-gon with vertices `B_m = (cos 2 pi m / n, sin 2 pi m / n)`, `B_m` the base
/// point of face m; its edge m from `B_m` to `B_m+1` is the inner curve of setback patch m; at
/// `B_m` the direction field of edge m starts as `sigma_m = t_m + t_m-1` (t the edges' unit
/// directions) and that of edge `m - 1` ends as `-sigma_m`, so the two setback patches leave
/// face m's base point along one line (the spring curve is tangent there).
///
/// # Errors
/// [`Refusal`] with `SM_ERR_INVALID_INPUT` and its reason: rounds that do not close round the
/// vertex face to face, a round with more than one span across, a round that does not meet
/// its faces to `order` at its end, an order other than 1 or 2. With `SM_ERR` and its reason:
/// conditions on the interior map no degree up to 9 can meet, or a fill that folds. A failing
/// call's error, without a reason.
pub fn fill_hole(
    kernel: &Kernel,
    faces: &[Face],
    rounds: &[Round<'_>],
    order: usize,
    tol: f64,
) -> core::result::Result<Fill, Refusal> {
    fill_hole_to(
        kernel,
        faces,
        rounds,
        FillOrders {
            rounds: order,
            faces: order,
        },
        tol,
    )
}

/// [`fill_hole`] to the orders `orders`. A circular round meets its faces only to G1 (its
/// curvature across is `1/r` against a plane's 0), so where its end section meets a face a
/// patch through that section has normal curvature `1/r` along it (Meusnier) and cannot
/// meet the plane to G2 there: beside circular rounds a curvature-continuous fill is G2 to the
/// rounds and to itself and G1 to the faces (`rounds: 2, faces: 1`), as the rounds are. Its
/// rounds' rows then come from their geometry (`geometric_rows`: the arc about the ball's centre,
/// curvature `1/r` across). For a fill G2 everywhere, ease the rounds into a curvature-continuous
/// section before their ends ([`ease_surface`]) and fill to order 2 at the faces too.
///
/// # Errors
/// As [`fill_hole`]'s; [`Refusal`] with `SM_ERR_INVALID_INPUT` for orders other than 1 or 2
/// or a face order above the rounds', and for a round that does not meet its faces to
/// `orders.faces` at its end.
pub fn fill_hole_to(
    kernel: &Kernel,
    faces: &[Face],
    rounds: &[Round<'_>],
    orders: FillOrders,
    tol: f64,
) -> core::result::Result<Fill, Refusal> {
    fill_hole_with(
        kernel,
        faces,
        rounds,
        orders,
        tol,
        None,
        true,
        &[],
        &mut FillStats::default(),
    )
}

/// [`fill_hole`], with its work and whether a G1 fill was refused as uncertified
/// (`stats`; the fork's `Fill::m_bUncertified`, which the corner reads on refusal).
///
/// # Errors
/// As [`fill_hole`]'s.
pub fn fill_hole_counted(
    kernel: &Kernel,
    faces: &[Face],
    rounds: &[Round<'_>],
    order: usize,
    tol: f64,
    certify_convexity: bool,
    stats: &mut FillStats,
) -> core::result::Result<Fill, Refusal> {
    fill_hole_with_spring_lifts(
        kernel,
        faces,
        rounds,
        order,
        tol,
        certify_convexity,
        &[],
        stats,
    )
}

/// Build the fill with the axial changes certified on its cylindrical faces, in input face
/// order. An empty slice means the unshifted spring curves.
///
/// # Errors
/// As [`fill_hole`]'s, or a non-finite lift or a lift assigned to a non-cylindrical face.
#[allow(clippy::too_many_arguments)]
pub fn fill_hole_with_spring_lifts(
    kernel: &Kernel,
    faces: &[Face],
    rounds: &[Round<'_>],
    order: usize,
    tol: f64,
    certify_convexity: bool,
    spring_lifts: &[f64],
    stats: &mut FillStats,
) -> core::result::Result<Fill, Refusal> {
    let orders = FillOrders {
        rounds: order,
        faces: order,
    };
    fill_hole_with(
        kernel,
        faces,
        rounds,
        orders,
        tol,
        None,
        certify_convexity,
        spring_lifts,
        stats,
    )
}

/// Whether two round surfaces have the same NURBS form, number for number (degrees, knots,
/// points and weights): all a setback fill's rule takes of a round's surface
/// ([`SetbackFill::holds`](crate::surface::procedural_blend::corner::SetbackFill::holds)).
/// False where either has none.
///
/// # Errors
/// Those of making a surface's NURBS form.
pub fn same_nurb_form(k: &Kernel, a: &Surface, b: &Surface) -> Result<bool> {
    Ok(match (nurb_form(k, a)?, nurb_form(k, b)?) {
        (Some(a), Some(b)) => crate::surface::procedural_blend::corner::same_form(&a, &b),
        _ => false,
    })
}

/// A round surface's NURBS form (the B-rep layer's `with_nurb`): this module's
/// one way in to it.
fn nurb_form<'a>(
    k: &Kernel,
    s: &'a Surface,
) -> Result<Option<std::borrow::Cow<'a, BSplineSurface>>> {
    crate::topology::brep::p3::with_nurb(k, s)
}

/// `SmBlendSetback::FillHoleProbe`: the G1 fill (order 1) probed as `probe` asks, or built
/// (`probe.fill`). A probe that asks no fill returns an empty one.
///
/// # Errors
/// As [`fill_hole`]'s.
pub fn fill_hole_probe(
    kernel: &Kernel,
    faces: &[Face],
    rounds: &[Round<'_>],
    tol: f64,
    probe: &mut Probe,
    stats: &mut FillStats,
) -> core::result::Result<Fill, Refusal> {
    fill_hole_probe_with_spring_lifts(kernel, faces, rounds, tol, probe, &[], stats)
}

/// Probe the G1 fill using the selected cylindrical spring lifts in input face order.
///
/// # Errors
/// As [`fill_hole_with_spring_lifts`]'s.
pub fn fill_hole_probe_with_spring_lifts(
    kernel: &Kernel,
    faces: &[Face],
    rounds: &[Round<'_>],
    tol: f64,
    probe: &mut Probe,
    lifts: &[f64],
    stats: &mut FillStats,
) -> core::result::Result<Fill, Refusal> {
    let g1 = FillOrders {
        rounds: 1,
        faces: 1,
    };
    fill_hole_with(
        kernel,
        faces,
        rounds,
        g1,
        tol,
        Some(probe),
        true,
        lifts,
        stats,
    )
}

/// [`fill_hole_probe`] to `orders` (a corner's growth tries its own fill's order, not only
/// the G1's, #13775).
pub fn fill_hole_probe_orders(
    kernel: &Kernel,
    faces: &[Face],
    rounds: &[Round<'_>],
    orders: FillOrders,
    tol: f64,
    probe: &mut Probe,
    stats: &mut FillStats,
) -> core::result::Result<Fill, Refusal> {
    fill_hole_with(
        kernel,
        faces,
        rounds,
        orders,
        tol,
        Some(probe),
        true,
        &[],
        stats,
    )
}

/// `sm_SbFillHole`: [`fill_hole`] with the probe and the statistics.
#[allow(clippy::too_many_arguments)]
fn fill_hole_with(
    kernel: &Kernel,
    faces: &[Face],
    rounds: &[Round<'_>],
    orders: FillOrders,
    tol: f64,
    probe: Option<&mut Probe>,
    certify_convexity: bool,
    spring_lifts: &[f64],
    stats: &mut FillStats,
) -> core::result::Result<Fill, Refusal> {
    *stats = FillStats::default();
    let order = orders.rounds;
    if order != 1 && order != 2 {
        return Err(Refusal::invalid(
            "SmBlendSetback: a setback fill is of order 1 (G1) or 2 (G2)",
        ));
    }
    if (orders.faces != 1 && orders.faces != 2) || orders.faces > order {
        return Err(Refusal::invalid(
            "SmBlendSetback: a setback fill meets its faces to order 1 or 2, at most its rounds' order",
        ));
    }
    if !(tol > 0.0) || rounds.len() < 3 || faces.len() != rounds.len() {
        return Err(Refusal::invalid(
            "SmBlendSetback: a setback fill needs three or more rounds, as many faces, and a positive tolerance",
        ));
    }
    if !valid_spring_lifts(faces, spring_lifts) {
        return Err(Refusal::invalid(
            "a setback needs one finite spring lift per face, zero off cylinders",
        ));
    }
    let n = rounds.len();
    let k = order;
    let kf = orders.faces; // the order at the faces
    let big_n = 2 * k + 1; // the setback patches' degree across the hole
                           // beside a curved face the rounds' second derivatives along too (their k)
    let any_curved = faces.iter().any(Face::is_curved);

    // each round's jets at its end, and the faces its across ends lie on
    let mut jets: Vec<Vec<Vec<Hom>>> = Vec::with_capacity(n);
    let mut qs: Vec<usize> = Vec::with_capacity(n);
    let mut face_at = [vec![n; n], vec![n; n]];
    for (r, round) in rounds.iter().enumerate() {
        let RoundJets { h, q } =
            round_jets(kernel, round, if any_curved { smax_usize(k, 2) } else { k })?;
        // beside circular rounds a fill of a higher order than its faces' (G2 to the rounds,
        // G1 to the faces) takes their rows from their geometry
        let (h, q) = if kf < k {
            geometric_rows(&h, q, k)?
        } else {
            (h, q)
        };
        for (e, at_e) in face_at.iter_mut().enumerate() {
            let hp = el_ref(el_ref(&h, 0)?, if e == 0 { 0 } else { q })?;
            let p = euclid(hp);
            let slot = el_mut(at_e, r)?;
            for (f, face) in faces.iter().enumerate() {
                if face.distance(p).0.abs() <= tol {
                    if *slot != n {
                        return Err(Refusal::invalid(
                            "SmBlendSetback: a round's rail lies on two of the faces",
                        ));
                    }
                    *slot = f;
                }
            }
            if *slot == n {
                return Err(Refusal::invalid(
                    "SmBlendSetback: a round's rail lies on none of the faces",
                ));
            }
        }
        jets.push(h);
        qs.push(q);
    }
    // the cycle, face to face
    let mut cycle_round: Vec<usize> = Vec::with_capacity(n);
    let mut cycle_face: Vec<usize> = Vec::with_capacity(n);
    let mut cycle_rev: Vec<bool> = Vec::with_capacity(n);
    {
        let not_closed = || {
            Refusal::invalid(
                "SmBlendSetback: the rounds do not close round the vertex face to face",
            )
        };
        let [at0, at1] = &face_at;
        let mut used = vec![false; n];
        let mut r = 0;
        let mut rev = false;
        cycle_face.push(el(at0, 0)?);
        for m in 0..n {
            *el_mut(&mut used, r)? = true;
            cycle_round.push(r);
            cycle_rev.push(rev);
            let next = if rev { el(at0, r)? } else { el(at1, r)? };
            if m + 1 == n {
                if next != el(&cycle_face, 0)? {
                    return Err(not_closed());
                }
                break;
            }
            cycle_face.push(next);
            let mut found = n;
            for o in 0..n {
                if !el(&used, o)? && (el(at0, o)? == next || el(at1, o)? == next) {
                    if found != n {
                        return Err(Refusal::invalid(
                            "SmBlendSetback: a face lies between more than two of the rounds",
                        ));
                    }
                    found = o;
                }
            }
            if found == n {
                return Err(not_closed());
            }
            rev = el(at1, found)? == next;
            r = found;
        }
        let mut face_used = vec![false; n];
        for &f in &cycle_face {
            let slot = el_mut(&mut face_used, f)?;
            if *slot {
                return Err(not_closed());
            }
            *slot = true;
        }
    }
    if any_curved {
        if k != 1 || probe.as_ref().is_some_and(|p| !p.fill) {
            return Err(Refusal::invalid(
                "SmBlendSetback: beside a curved face only a G1 fill is built, and probed only as the fill itself",
            ));
        }
        stats.curved_fills += 1;
        let margin = probe.as_ref().is_some_and(|p| p.rounding_margin);
        return curved::graph_g1_curved(
            &curved::CurvedInput {
                faces,
                rounds,
                jets: &jets,
                qs: &qs,
                round: &cycle_round,
                face: &cycle_face,
                rev: &cycle_rev,
                spring_lifts,
                tol,
                margin,
            },
            stats,
        );
    }
    if k == 1 {
        return graph::graph_g1(
            &graph::GraphInput {
                faces,
                rounds,
                jets: &jets,
                qs: &qs,
                round: &cycle_round,
                face: &cycle_face,
                rev: &cycle_rev,
                tol,
            },
            stats,
            probe,
        );
    }
    let face_of = |m: usize| -> Result<&Face> { el_ref(faces, el(&cycle_face, m % n)?) };

    // the domain
    let nf = n as f64;
    let bs: Vec<Point2> = (0..n)
        .map(|m| {
            Point2::new(
                det::cos(2.0 * PI * m as f64 / nf),
                det::sin(2.0 * PI * m as f64 / nf),
            )
        })
        .collect();
    let mut ts: Vec<Vec2> = Vec::with_capacity(n);
    for m in 0..n {
        ts.push((el(&bs, (m + 1) % n)? - el(&bs, m)?).unitize()?);
    }
    let mut sigma: Vec<Vec2> = Vec::with_capacity(n);
    for m in 0..n {
        sigma.push(el(&ts, m)? + el(&ts, (m + n - 1) % n)?);
    }

    // the setback patches' first k + 1 rows, from the rounds: homogeneous Hermite data at
    // u = 0, the rail parameter run toward the corner at a speed lambda giving the patch a
    // speed across of its spoke (from its end section's middle to the middle of the end
    // sections' middles). Half that left saddles in the box corner's setback patches
    // (Gaussian curvature down to -0.82 at r 2, against the corner ball's 0.25); the whole
    // spoke, -0.25
    let mut round_rows: Vec<Vec<Vec<Hom>>> = Vec::with_capacity(n); // [m][i][j], i = 0 ..= k
    {
        let mut mids: Vec<Point3> = Vec::with_capacity(n);
        let mut centre = Vec3::ZERO;
        let mut speeds: Vec<f64> = Vec::with_capacity(n);
        for &r in &cycle_round {
            // the end section's middle and its speed along there on the rows the patch takes:
            // by s in the section's standard form, or `geometric_rows`' beside circles of a fill
            // G1 to its faces; the middle of the geometry's parameter across, not of the round's
            // own (tangency-labs/solidcore#2697)
            let jets_r = el_ref(&jets, r)?;
            let m0 = row_middle(el_ref(jets_r, 0)?)?;
            let m1 = row_middle(el_ref(jets_r, 1)?)?;
            let point = euclid(&m0);
            let speed = (xyz(&m1) - point * m1[3]) / m0[3];
            mids.push(point);
            speeds.push(speed.length());
            centre += point * (1.0 / nf);
        }
        for m in 0..n {
            let r = el(&cycle_round, m)?;
            let round = el_ref(rounds, r)?;
            let speed = el(&speeds, m)?;
            if !(speed > 0.0) {
                return Err(Refusal::invalid(
                    "SmBlendSetback: a round does not move along its rails at its end",
                ));
            }
            let mut lambda = (el(&mids, m)? - centre).length() / speed;
            if !round.corner_above {
                lambda = -lambda;
            }
            let q = el(&qs, r)?;
            let rev = el(&cycle_rev, m)?;
            let jets_r = el_ref(&jets, r)?;
            let mut hs = vec![vec![HOM_ZERO; q + 1]; k + 1];
            let mut scale = 1.0;
            for (j, hj) in hs.iter_mut().enumerate() {
                let jet = el_ref(jets_r, j)?;
                for (c, hjc) in hj.iter_mut().enumerate() {
                    let cc = if rev { q - c } else { c };
                    *hjc = el(jet, cc)?;
                    for x in hjc.iter_mut() {
                        *x *= scale;
                    }
                }
                scale *= lambda;
            }
            let mut rows = vec![vec![HOM_ZERO; q + 1]; k + 1];
            for c in 0..=q {
                let r0 = el(el_ref(&hs, 0)?, c)?;
                *el_mut(el_mut(&mut rows, 0)?, c)? = r0;
                if k >= 1 {
                    let r1 = axpy(&r0, 1.0 / big_n as f64, el_ref(el_ref(&hs, 1)?, c)?);
                    *el_mut(el_mut(&mut rows, 1)?, c)? = r1;
                    if k >= 2 {
                        let mut h = axpy(&HOM_ZERO, 2.0, &r1);
                        h = axpy(&h, -1.0, &r0);
                        let r2 = axpy(
                            &h,
                            1.0 / (big_n * (big_n - 1)) as f64,
                            el_ref(el_ref(&hs, 2)?, c)?,
                        );
                        *el_mut(el_mut(&mut rows, 2)?, c)? = r2;
                    }
                }
            }
            // they must meet the faces to the faces' order kf: their first and last kf + 1
            // columns on the faces' planes
            for row in &rows {
                for c in 0..=kf {
                    for e in 0..2 {
                        let col = if e == 0 {
                            c
                        } else {
                            q.checked_sub(c).ok_or_else(past_table)?
                        };
                        let h = el_ref(row, col)?;
                        let face = face_of(m + e)?;
                        if !(h[3] > 0.0) {
                            return Err(Refusal::invalid(
                                "SmBlendSetback: a round's weights must be positive",
                            ));
                        }
                        if (euclid(h) - face.point).dot(face.normal).abs() > tol {
                            return Err(Refusal::invalid(
                                "SmBlendSetback: a round does not meet its faces to the fill's order at its end (a G1 round is eased first for a G2 fill)",
                            ));
                        }
                    }
                }
            }
            round_rows.push(rows);
        }
    }

    // the corner's convexity and the certificate's axis e (the graph fill's rule): each
    // round's section midpoint against its faces, e into the material at a convex corner
    // and out of it at a concave one; a corner of mixed convexity has its own ruling (the
    // lifted normal field) and is not certified here
    let mut sum_axis = Vec3::ZERO;
    let mut convex = 0i32;
    for m in 0..n {
        let face = face_of(m)?;
        sum_axis += face.normal;
        let rows_m = el_ref(&round_rows, m)?;
        let h0 = el_ref(rows_m, 0)?;
        let q = h0.len() - 1;
        let mut mh = HOM_ZERO;
        for (c, hc) in h0.iter().enumerate() {
            mh = axpy(&mh, binomial(q, c)? / det::powf(2.0_f64, q as f64), hc);
        }
        let mid = Point3::new(mh[0] / mh[3], mh[1] / mh[3], mh[2] / mh[3]);
        let side = if (mid - face.point).dot(face.normal) < 0.0 {
            1i32
        } else {
            -1i32
        };
        if convex != 0 && side != convex {
            convex = 0;
            break;
        }
        convex = side;
    }
    let cert_axis = if convex != 0 {
        Some((sum_axis * if convex > 0 { -1.0 } else { 1.0 }).unitize()?)
    } else {
        None
    };

    // the interior map's degree: the least from 2k + 1 at which its conditions can be met
    // and no patch's control net turns back
    let mut turned_back = false;
    for d in big_n..=9 {
        let mono = monomials(d);
        let mc = mono.len();
        let unknowns = 3 * mc;

        // each edge's rows from F per monomial: D0, D1, D2 (degree d across)
        let mut edge_basis: Vec<Vec<Vec<Bern>>> = vec![vec![vec![Vec::new(); mc]; k + 1]; n];
        for (m, eb) in edge_basis.iter_mut().enumerate() {
            let b0 = el(&bs, m)?;
            let b1 = el(&bs, (m + 1) % n)?;
            let x = [b0.x, b1.x];
            let y = [b0.y, b1.y];
            let d0 = el(&sigma, m)?;
            let d1 = -el(&sigma, (m + 1) % n)?;
            let dx = [d0.x, d1.x];
            let dy = [d0.y, d1.y];
            let dxx = bern_mul(&dx, &dx)?;
            let dxy = bern_mul(&dx, &dy)?;
            let dyy = bern_mul(&dy, &dy)?;
            for (j, &(a, b)) in mono.iter().enumerate() {
                *el_mut(el_mut(eb, 0)?, j)? = along_line(a, b, &x, &y, d)?;
                // D1: x^a y^b differentiated along the field: a x^(a-1) y^b dx + b x^a
                // y^(b-1) dy
                let mut s1 = vec![0.0; d + 1];
                if a >= 1 {
                    let t =
                        bern_elevate(&bern_mul(&along_line(a - 1, b, &x, &y, d - 1)?, &dx)?, d)?;
                    for (si, &ti) in s1.iter_mut().zip(&t) {
                        *si += a as f64 * ti;
                    }
                }
                if b >= 1 {
                    let t =
                        bern_elevate(&bern_mul(&along_line(a, b - 1, &x, &y, d - 1)?, &dy)?, d)?;
                    for (si, &ti) in s1.iter_mut().zip(&t) {
                        *si += b as f64 * ti;
                    }
                }
                *el_mut(el_mut(eb, 1)?, j)? = s1;
                if k >= 2 {
                    let mut s2 = vec![0.0; d + 1];
                    if a >= 2 {
                        let t = bern_elevate(
                            &bern_mul(&along_line(a - 2, b, &x, &y, d - 2)?, &dxx)?,
                            d,
                        )?;
                        for (si, &ti) in s2.iter_mut().zip(&t) {
                            *si += (a * (a - 1)) as f64 * ti;
                        }
                    }
                    if a >= 1 && b >= 1 {
                        let t = bern_elevate(
                            &bern_mul(&along_line(a - 1, b - 1, &x, &y, d - 2)?, &dxy)?,
                            d,
                        )?;
                        for (si, &ti) in s2.iter_mut().zip(&t) {
                            *si += 2.0 * a as f64 * b as f64 * ti;
                        }
                    }
                    if b >= 2 {
                        let t = bern_elevate(
                            &bern_mul(&along_line(a, b - 2, &x, &y, d - 2)?, &dyy)?,
                            d,
                        )?;
                        for (si, &ti) in s2.iter_mut().zip(&t) {
                            *si += (b * (b - 1)) as f64 * ti;
                        }
                    }
                    *el_mut(el_mut(eb, 2)?, j)? = s2;
                }
            }
        }
        // each interior part's net per monomial, degree (d, d): corners (0, 0) the centre,
        // (1, 0) the middle of edge q, (1, 1) B_q, (0, 1) the middle of edge q - 1
        let mut part_basis: Vec<Vec<Tensor>> = Vec::with_capacity(n);
        for q in 0..n {
            let c = Point2::new(0.0, 0.0);
            let bq = el(&bs, q)?;
            let bn = el(&bs, (q + 1) % n)?;
            let bp = el(&bs, (q + n - 1) % n)?;
            let mq = Point2::new((bq.x + bn.x) * 0.5, (bq.y + bn.y) * 0.5);
            let mp = Point2::new((bq.x + bp.x) * 0.5, (bq.y + bp.y) * 0.5);
            let tx = Tensor {
                p: 1,
                q: 1,
                c: vec![c.x, mp.x, mq.x, bq.x],
            };
            let ty = Tensor {
                p: 1,
                q: 1,
                c: vec![c.y, mp.y, mq.y, bq.y],
            };
            let mut parts = Vec::with_capacity(mc);
            for &(a, b) in &mono {
                parts.push(over_patch(a, b, &tx, &ty, d)?);
            }
            part_basis.push(parts);
        }

        // the nets for a given vector of F's coefficients x[c M + j]
        let nets = |xs: &[f64]| -> Result<Vec<Net>> {
            let mut out: Vec<Net> = Vec::with_capacity(2 * n);
            for m in 0..n {
                let qv = el(&qs, el(&cycle_round, m)?)?.max(d);
                let mut net = Net {
                    p: big_n,
                    q: qv,
                    pts: vec![HOM_ZERO; (big_n + 1) * (qv + 1)],
                };
                // the round's rows, raised across to qv
                let rows_m = el_ref(&round_rows, m)?;
                for i in 0..=k {
                    let row = el_ref(rows_m, i)?;
                    for c in 0..4 {
                        let mut s: Bern = Vec::with_capacity(row.len());
                        for h in row {
                            s.push(el(h, c)?);
                        }
                        let s = bern_elevate(&s, qv)?;
                        for j in 0..=qv {
                            *el_mut(el_mut(&mut net.pts, i * (qv + 1) + j)?, c)? = el(&s, j)?;
                        }
                    }
                }
                // F's: E0 = D0, E1 = -D1, E2 = D2 at u = 1
                let eb = el_ref(&edge_basis, m)?;
                let mut es = vec![vec![HOM_ZERO; qv + 1]; k + 1];
                for (l, el_row) in es.iter_mut().enumerate() {
                    let ebl = el_ref(eb, l)?;
                    for c in 0..3 {
                        let mut s = vec![0.0; d + 1];
                        for j in 0..mc {
                            let x = el(xs, c * mc + j)?;
                            if x == 0.0 {
                                continue;
                            }
                            let ebj = el_ref(ebl, j)?;
                            for (i, si) in s.iter_mut().enumerate() {
                                *si += x * el(ebj, i)?;
                            }
                        }
                        let s = bern_elevate(&s, qv)?;
                        let sign = if l == 1 { -1.0 } else { 1.0 };
                        for (j, h) in el_row.iter_mut().enumerate() {
                            *el_mut(h, c)? = sign * el(&s, j)?;
                        }
                    }
                }
                for j in 0..=qv {
                    let mut pn = el(el_ref(&es, 0)?, j)?;
                    pn[3] = 1.0;
                    *el_mut(&mut net.pts, big_n * (qv + 1) + j)? = pn;
                    let pn1 = axpy(&pn, -1.0 / big_n as f64, el_ref(el_ref(&es, 1)?, j)?);
                    *el_mut(&mut net.pts, (big_n - 1) * (qv + 1) + j)? = pn1;
                    if k >= 2 {
                        let mut h = axpy(&HOM_ZERO, 2.0, &pn1);
                        h = axpy(&h, -1.0, &pn);
                        *el_mut(&mut net.pts, (big_n - 2) * (qv + 1) + j)? = axpy(
                            &h,
                            1.0 / (big_n * (big_n - 1)) as f64,
                            el_ref(el_ref(&es, 2)?, j)?,
                        );
                    }
                }
                out.push(net);
            }
            for parts in &part_basis {
                let mut net = Net {
                    p: d,
                    q: d,
                    pts: vec![[0.0, 0.0, 0.0, 1.0]; (d + 1) * (d + 1)],
                };
                for c in 0..3 {
                    for (j, part) in parts.iter().enumerate() {
                        let x = el(xs, c * mc + j)?;
                        if x == 0.0 {
                            continue;
                        }
                        for (h, &pc) in net.pts.iter_mut().zip(&part.c) {
                            *el_mut(h, c)? += x * pc;
                        }
                    }
                }
                out.push(net);
            }
            Ok(out)
        };
        // the conditions: F's rows of each setback patch, their first kf + 1 columns on face
        // m's plane and their last kf + 1 on face m + 1's
        let conditions = |nets: &[Net]| -> Result<Vec<f64>> {
            let mut out = Vec::new();
            for m in 0..n {
                let net = el_ref(nets, m)?;
                for i in big_n - k..=big_n {
                    for c in 0..=kf {
                        for e in 0..2 {
                            let col = if e == 0 {
                                c
                            } else {
                                net.q.checked_sub(c).ok_or_else(past_table)?
                            };
                            let h = el_ref(&net.pts, i * (net.q + 1) + col)?;
                            let face = face_of(m + e)?;
                            let nrm = face.normal;
                            out.push(
                                nrm.x * h[0] + nrm.y * h[1] + nrm.z * h[2]
                                    - nrm.dot(face.point) * h[3],
                            );
                        }
                    }
                }
            }
            Ok(out)
        };
        // the bending energy's terms, each squared and summed
        let energy = |nets: &[Net]| -> Result<Vec<f64>> {
            let mut out = Vec::new();
            for net in nets {
                for (&gx1, &gw1) in GX.iter().zip(&GW) {
                    for (&gx2, &gw2) in GX.iter().zip(&GW) {
                        let [ruu, ruv, rvv] = second(net, gx1, gx2)?;
                        let w = sqrt(gw1 * gw2);
                        for (uu, (uv, vv)) in [ruu.x, ruu.y, ruu.z]
                            .into_iter()
                            .zip([ruv.x, ruv.y, ruv.z].into_iter().zip([rvv.x, rvv.y, rvv.z]))
                        {
                            out.push(w * uu);
                            out.push(w * sqrt(2.0) * uv);
                            out.push(w * vv);
                        }
                    }
                }
            }
            Ok(out)
        };

        // both affine in x: their matrices column by column
        let mut bases = GaussBases::default();
        let x0 = vec![0.0; unknowns];
        let nets0 = nets(&x0)?;
        let c0 = conditions(&nets0)?;
        let e0 = energy(&nets0)?;
        let (lc, le) = (c0.len(), e0.len());
        let mut ac = vec![0.0; lc * unknowns];
        let mut ae = vec![0.0; le * unknowns];
        // the energy's change per unknown by each net's map (EnergyMap: the unknowns move
        // only coordinates, never a weight), not the energy worked out again at every unknown
        let maps = nets0
            .iter()
            .map(|net| EnergyMap::of(net, &mut bases))
            .collect::<Result<Vec<_>>>()?;
        let per_net = GX.len() * GX.len() * 9;
        if le != per_net * nets0.len() {
            return Err(past_table().into());
        }
        let mut col = vec![0.0; le];
        for u in 0..unknowns {
            let mut xs = vec![0.0; unknowns];
            *el_mut(&mut xs, u)? = 1.0;
            let nets_u = nets(&xs)?;
            let cu = conditions(&nets_u)?;
            for i in 0..lc {
                *el_mut(&mut ac, i * unknowns + u)? = el(&cu, i)? - el(&c0, i)?;
            }
            for (p, ((map, from), to)) in maps.iter().zip(&nets0).zip(&nets_u).enumerate() {
                let out = col
                    .get_mut(p * per_net..(p + 1) * per_net)
                    .ok_or_else(past_table)?;
                if map.change(from, to, out)?.is_none() {
                    // a weight moved (none does): the energy's difference, as worked out at both
                    let (e_to, e_from) = (
                        energy(core::slice::from_ref(to))?,
                        energy(core::slice::from_ref(from))?,
                    );
                    for ((o, &a), &b) in out.iter_mut().zip(&e_to).zip(&e_from) {
                        *o = a - b;
                    }
                }
            }
            for (i, &x) in col.iter().enumerate() {
                *el_mut(&mut ae, i * unknowns + u)? = x;
            }
        }
        let mut rhs = vec![0.0; lc];
        let mut size = 0.0;
        for (ri, &ci) in rhs.iter_mut().zip(&c0) {
            *ri = -ci;
            size = smax(size, ci.abs());
        }
        let Some(Affine { x0: xp, z }) =
            affine_solutions(ac, rhs, lc, unknowns, 1.0e-9 * (1.0 + size))?
        else {
            continue;
        };
        if z.is_empty() {
            continue;
        }
        // the energy over x = xp + Z y
        let free = z.len();
        let (mm, rr) = energy_over(&ae, &e0, &xp, &z, unknowns)?;
        let Some(y) = least_squares(mm, rr, le, free, 1.0e-12)? else {
            continue;
        };
        let mut xs = xp;
        for (zf, &yf) in z.iter().zip(&y) {
            for (xu, &zu) in xs.iter_mut().zip(zf) {
                *xu += zu * yf;
            }
        }
        let fill_nets = nets(&xs)?;
        let cs = conditions(&fill_nets)?;
        let mut worst = 0.0;
        for &c in &cs {
            worst = smax(worst, c.abs());
        }
        if !(worst <= 1.0e-3 * tol) {
            continue;
        }

        // no fold, at any convexity mix (owner, 2026-11-13): every patch's normal certified
        // regular and one-signed against the outward normal of its round (a setback patch:
        // the round's at its section's middle, the bisector of its faces' outward normals)
        // or of the corner (an interior part: the faces' outward normals summed), and of one
        // sign over the whole fill, so that its parts face one way (saddle::certified_side)
        let mut outward = Vec3::ZERO;
        for m in 0..n {
            outward += face_of(m)?.normal;
        }
        let outward = outward.unitize()?;
        let mut facing = 0.0;
        for (i, net) in fill_nets.iter().enumerate() {
            let d = if i < n {
                (face_of(i)?.normal + face_of(i + 1)?.normal).unitize()?
            } else {
                outward
            };
            let side = saddle::certified_side(net, d)?;
            if side == 0.0 || (facing != 0.0 && side != facing) {
                return Err(Refusal::unbuildable(
                    CornerStep::SetbackFillMayFold,
                    "SmBlendSetback: the fill's normal is not certified regular and to one side of its rounds' (the fill may fold)",
                ));
            }
            facing = side;
        }
        for m in 0..n {
            let (sp, _, _) = first(el_ref(&fill_nets, m)?, 1.0, 0.25)?;
            let (qp, _, _) = first(el_ref(&fill_nets, n + m)?, 1.0, 0.5)?;
            if !((sp - qp).length() <= tol) {
                return Err(Refusal::unbuildable(
                    CornerStep::SetbackPatchMissesInterior,
                    "SmBlendSetback: a setback patch does not meet the interior",
                ));
            }
        }

        // the fill's convexity certified (the issue's ask), as the G1 fill's is: every
        // patch's curvature forms positive semidefinite to the certificate's tolerance.
        // A degree that does not certify leaves the next to try; none does and the
        // refusal below names it. A corner of mixed convexity keeps the fold certificate
        // above (its ruling is the lifted normal field's, not this one).
        if let Some(e_axis) = cert_axis
            .filter(|_| certify_convexity && order == 2 && faces.iter().all(|f| !f.is_curved()))
        {
            let marks = certify::sides_on_planes(&fill_nets, n, faces, &cycle_face);
            if certify::certified_convex(&fill_nets, &marks, e_axis, 6)?.is_err() {
                stats.uncertified = true;
                continue;
            }
        }

        // the surfaces
        let mut patches = Vec::with_capacity(2 * n);
        for net in &fill_nets {
            let mut pts = Vec::with_capacity(net.pts.len());
            let mut ws = Vec::with_capacity(net.pts.len());
            let mut rational = false;
            for h in &net.pts {
                if !(h[3] > 0.0) {
                    return Err(SolidError::blend(
                        OP,
                        BlendFailure::CornerUnbuildable(CornerStep::SetbackPatchWeightNotPositive),
                    )
                    .into());
                }
                pts.push(euclid(h));
                ws.push(h[3]);
                if h[3] != 1.0 {
                    rational = true;
                }
            }
            let um = [net.p + 1, net.p + 1];
            let vm = [net.q + 1, net.q + 1];
            let knots = [0.0, 1.0];
            patches.push(BSplineSurface::create_canonical(&CanonicalSurfaceData {
                u_degree: net.p,
                v_degree: net.q,
                control_points: &pts,
                form: BSplineSurfaceForm::Unspecified,
                u_multiplicities: &um,
                v_multiplicities: &vm,
                u_knots: &knots,
                v_knots: &knots,
                knot_type: KnotType::Unspecified,
                weights: if rational { Some(ws.as_slice()) } else { None },
                uv_domain: None,
            })?);
        }
        // a patch whose control net turns back is not taken (#16408): `check_brep` refuses
        // the body it makes (its `SmBSplineSurface` test #5), so the next degree is tried, as
        // the G1 fill beside a curved face holds its nets to the same test
        // (`curved::net_monotone`)
        if !nets_never_turn_back(&patches)? {
            turned_back = true;
            continue;
        }
        return Ok(Fill {
            patches,
            round: cycle_round,
            face: cycle_face,
            reversed: cycle_rev,
            degree: d,
        });
    }
    Err(if turned_back {
        Refusal::unbuildable(CornerStep::SetbackG2NetTurnsBack, SETBACK_G2_NET_TURNS_BACK)
    } else if stats.uncertified {
        Refusal::unbuildable(
            CornerStep::SetbackNoInteriorMap,
            "SmBlendSetback: no G2 fill up to degree 9 is certified convex at these setbacks",
        )
    } else {
        Refusal::unbuildable(
            CornerStep::SetbackNoInteriorMap,
            "SmBlendSetback: no interior map up to degree 9 meets the setback patches' conditions",
        )
    })
}

/// `SmBlendSetback::Containment`: the most any patch of `fill` stands past a face out of the
/// corner (positive: past it): out of the material for a convex corner (`convex`), into it
/// for a concave one. A certified bound: every patch lies in the convex hull of its control
/// points (weights positive). Not the fork (solidcore#2904): where that hull stands more than
/// `tol` past a plane, the bound is tightened on the patch itself ([`plane_bound`], polling
/// `k`'s cancel token), so a fill on the material's side is not refused for its control net. Beside a curved face
/// (solidcore#2343): 0 where every patch is certified on the material's side of every face,
/// by the faces' implicit forms, else `f64::INFINITY` (the fork's `HUGE_VAL`, 37c9e1d).
///
/// # Errors
/// `SM_ERR_INVALID_INPUT` for an empty fill; [`CornerInput::FillNotFromSetbackSplit`]
/// (`SM_ERR`) for a patch with a weight not positive or with more control points than a
/// one-span net holds (beside a curved face also: of more than one span, with fewer control
/// points than that net, or of degree below 2 across a face it lies on).
pub fn containment(k: &Kernel, fill: &Fill, faces: &[Face], convex: bool, tol: f64) -> Result<f64> {
    if fill.patches.is_empty() {
        return Err(SolidError::invalid_input(
            OP,
            "SmBlendSetback: an empty fill",
        ));
    }
    if faces.iter().any(Face::is_curved) {
        return curved::containment_curved(fill, faces, convex);
    }
    let side = if convex { 1.0 } else { -1.0 };
    let mut worst = f64::NEG_INFINITY;
    for patch in &fill.patches {
        let canonical = patch.canonical()?;
        if canonical.weights.iter().any(|&w| !(w > 0.0)) {
            return Err(fill_not_from_split()); // a patch with a weight not positive
        }
        let one_span = canonical.u_knots.len() == 2 && canonical.v_knots.len() == 2;
        for face in faces {
            let mut hull = f64::NEG_INFINITY;
            for &pt in &canonical.control_points {
                hull = smax(hull, side * (pt - face.point).dot(face.normal));
            }
            if hull > tol && one_span {
                hull = plane_bound(k, &canonical, face, side, tol)?;
            }
            worst = smax(worst, hull);
        }
    }
    Ok(worst)
}

/// Not the fork's (owner, 2026-11-13): [`containment`] at a corner of any convexity mix, each
/// round's convexity read from the fill (its setback patch's end section's middle on the
/// material's side of its first face: convex). Where every round has one convexity, it is
/// [`containment`]'s. Else each face is held by the rounds beside it: past its plane on
/// their side ([`containment`]'s bound) where they agree; where a convex and a concave round
/// meet on it the fill has no side of it to keep to, and is certified off its kept part
/// instead (`saddle::clear_of_kept_face`), 0 where it is and `f64::INFINITY` where not. A
/// corner of mixed convexity beside a curved face is not taken (`f64::INFINITY`): its kept
/// parts have no test yet.
///
/// # Errors
/// As [`containment`]'s; [`CornerInput::FillNotFromSetbackSplit`] for a fill that is not the
/// setback split's (`2n` patches of one span, its faces among those given),
/// [`CornerStep::SetbackFacesMeetInNoPoint`] (`SM_ERR`) for faces that meet in no one point.
pub fn containment_kept(k: &Kernel, fill: &Fill, faces: &[Face], tol: f64) -> Result<f64> {
    let n = fill.round.len();
    if n < 3
        || fill.patches.len() != 2 * n
        || fill.face.len() != n
        || fill.face.iter().any(|&f| f >= faces.len())
    {
        return Err(fill_not_from_split());
    }
    let mut convex = Vec::new();
    for m in 0..n {
        let patch = el_ref(&fill.patches, m)?;
        let face = el_ref(faces, el(&fill.face, m)?)?;
        let middle = patch.evaluate_point(Point2::new(0.0, 0.5))?;
        convex.push(face.distance(middle).0 < 0.0);
    }
    let first_convex = el(&convex, 0)?;
    if convex.iter().all(|&c| c == first_convex) {
        return containment(k, fill, faces, first_convex, tol);
    }
    if faces.iter().any(Face::is_curved) {
        return Ok(f64::INFINITY);
    }
    let vertex = graph::faces_common_point(faces)
        .ok_or_else(|| corner_step(CornerStep::SetbackFacesMeetInNoPoint))?;
    let mut nets = Vec::new();
    for patch in &fill.patches {
        nets.push(net_of(patch)?);
    }
    let mut worst = f64::NEG_INFINITY;
    for m in 0..n {
        let face = el_ref(faces, el(&fill.face, m)?)?;
        // the round before face m in the cycle (n >= 3)
        let prev = if m == 0 { n - 1 } else { m - 1 };
        let (before, after) = (el(&convex, prev)?, el(&convex, m)?);
        if before == after {
            let side = if after { 1.0 } else { -1.0 };
            for patch in &fill.patches {
                let canonical = patch.canonical()?;
                let mut hull = f64::NEG_INFINITY;
                for &pt in &canonical.control_points {
                    hull = smax(hull, side * (pt - face.point).dot(face.normal));
                }
                if hull > tol {
                    hull = plane_bound(k, &canonical, face, side, tol)?;
                }
                worst = smax(worst, hull);
            }
        } else if saddle::clear_of_kept_face(k, &nets, m, face, vertex, tol)? {
            worst = smax(worst, 0.0);
        } else {
            return Ok(f64::INFINITY);
        }
    }
    Ok(worst)
}

/// A certified bound of how far a one-span patch (`canonical`, weights positive) stands past
/// the plane `face` on `side`, tighter than its control net's: the distance is `f / w`, `f`
/// the homogeneous form `w ((X - X0) . N) side` and `w` the weight, both in Bernstein form.
/// Each piece's coefficients bound it there (`f_k / w_k`, the weights positive); a piece
/// bounded past `tol` is halved each way by de Casteljau, up to [`graph::GRAPH_DEPTH`] times,
/// so the bound converges on the patch's own distance [48]. Past `tol` at that depth the bound
/// stands, and the fill is refused by its caller. The pieces are kept on a stack of at most
/// `3 GRAPH_DEPTH + 1`, each polling the kernel's cancel token.
///
/// The bound carries its rounding. With `M` the largest `w_k sum_c |P_kc - X0_c| |N_c|` and
/// `K = 8 + GRAPH_DEPTH (p + q)`: each coefficient of `f` is computed in 8 operations on
/// terms of at most `M`, and a halving's de Casteljau takes `n` rounded sums of convex pairs
/// along a direction of degree `n` (its products by 1/2 exact), so every piece's `f_k` is
/// within `gamma_K M` of its exact value and its `w_k`, convex combinations of the positive
/// weights, within a relative `gamma_K`, at least `w_min (1 - gamma_K)`. The ratio, its
/// division and the final sum then move at most `3 gamma_(K + 2) M / (w_min (1 - gamma_K))`.
/// A computed weight not positive refuses the bound (`f64::INFINITY`).
fn plane_bound(
    k: &Kernel,
    canonical: &crate::nurbs::b_spline_surface::p1::SurfaceCanonical,
    face: &Face,
    side: f64,
    tol: f64,
) -> Result<f64> {
    let (p, q) = (canonical.u_degree, canonical.v_degree);
    let rational = canonical.weights.len() == canonical.control_points.len();
    let mut f = certify::t_make(p, q);
    let mut w = certify::t_make(p, q);
    let (mut most, mut w_min) = (0.0f64, f64::INFINITY);
    for (i, &pt) in canonical.control_points.iter().enumerate() {
        let wi = if rational {
            el(&canonical.weights, i)?
        } else {
            1.0
        };
        let d = pt - face.point;
        let terms = d.x.abs() * face.normal.x.abs()
            + d.y.abs() * face.normal.y.abs()
            + d.z.abs() * face.normal.z.abs();
        most = smax(most, wi * terms);
        w_min = smin(w_min, wi);
        // more control points than a one-span net of degrees (p, q) holds: the caller's fill
        // (a NURBS net built as given does not bound a knot's multiplicity by the degree)
        *w.c.get_mut(i).ok_or_else(fill_not_from_split)? = wi;
        *el_mut(&mut f.c, i)? = wi * side * d.dot(face.normal);
    }
    let ops = 8 + graph::GRAPH_DEPTH * (p + q);
    let shrink = 1.0 - crate::nurbs::math::gamma(ops);
    if !(w_min > 0.0 && shrink > 0.0) {
        return Ok(f64::INFINITY);
    }
    let rounding = 3.0 * crate::nurbs::math::gamma(ops + 2) * most / (w_min * shrink);
    let mut worst = f64::NEG_INFINITY;
    let mut pieces = vec![(f, w, graph::GRAPH_DEPTH)];
    while let Some((f, w, depth)) = pieces.pop() {
        k.check_cancelled(OP)?;
        let mut hull = f64::NEG_INFINITY;
        for (&fi, &wi) in f.c.iter().zip(&w.c) {
            if !(wi > 0.0) {
                return Ok(f64::INFINITY);
            }
            hull = smax(hull, fi / wi);
        }
        if !(hull + rounding > tol) || depth == 0 {
            worst = smax(worst, hull);
            continue;
        }
        let (fa, fb) = certify::t_split(&f, 0)?;
        let (wa, wb) = certify::t_split(&w, 0)?;
        for (fh, wh) in [(&fb, &wb), (&fa, &wa)] {
            let (f0, f1) = certify::t_split(fh, 1)?;
            let (w0, w1) = certify::t_split(wh, 1)?;
            pieces.push((f1, w1, depth - 1));
            pieces.push((f0, w0, depth - 1));
        }
    }
    Ok(worst + rounding)
}
