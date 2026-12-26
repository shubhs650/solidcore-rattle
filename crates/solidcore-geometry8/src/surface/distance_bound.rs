// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::distance_bound` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::distance_bound::*;
pub(crate) use ::solidcore_geometry5::surface::distance_bound::*;
use crate::methods::*;

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use cad_geom::interval::norm3_upper;

use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::blend::fillet_section::station::as_b_spline;
use crate::error::query::QueryFailure;
use crate::geom::certified::above;
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::nurbs::knots::BEZIER_POLL_MASK;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::nurbs::srf_tool::p1::decompose_to_bez_with_poll;
use crate::offset::construction::bernstein::Bernstein2;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::p3::definition_bound;
use crate::{Result, SolidError};

/// The far point of an analytic surface's definition its NURB's constants are computed about:
/// the placement origin of a plane, cone, sphere or torus, the axis point of a revolution, the
/// origin of an extrusion; `None` for a surface that evaluates on its net (a B-spline, a
/// patch, a blend's net).
fn analytic_origin(k: &Kernel, surf: &Surface) -> Result<Option<Point3>> {
    use crate::surface::implicit::AnalyticSupport as A;
    Ok(match surf.kind_with_nurb(k)? {
        SurfaceKind::Plane(p) => Some(p.position().origin()),
        SurfaceKind::Cone(c) => Some(c.canonical().origin.origin()),
        SurfaceKind::Sphere(_) | SurfaceKind::Torus(_) => match A::of(surf) {
            Some(A::Sphere { placement, .. } | A::Torus { placement, .. }) => {
                Some(placement.origin())
            }
            // (a sphere or torus without its analytic data: refused by the caller)
            _ => None,
        },
        SurfaceKind::SurfOfRevolution(r) => Some(r.position.origin()),
        SurfaceKind::SurfOfExtrusion(e) => Some(e.origin),
        _ => None,
    })
}

pub fn measurable_with_poll(k: &Kernel, surf: &Surface, poll: impl Fn() -> Result<()>) -> Result<bool> {
    let Some(form) = as_b_spline(k, surf)? else {
        return Ok(false);
    };
    let Some(nurb) = form.gw_nurb() else {
        return Ok(false);
    };
    for row in nurb.rows() {
        for (i, q) in row.iter().enumerate() {
            if i & BEZIER_POLL_MASK == 0 {
                poll()?;
            }
            let w = if q.w == NOW { 1.0 } else { q.w };
            let finite = q.x.is_finite() && q.y.is_finite() && q.z.is_finite() && w.is_finite();
            if q.z == NOZ || !finite || !above(w, 0.0) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// A certified lower bound in the parameters used by a surface-point solve.
/// Curve-bounded wrappers evaluate their basis at the same parameters. A STEP
/// wrapper does so only for kinds whose STEP evaluation is their native evaluation;
/// the other parameter maps are not inferred. An unsupported or unproved domain
/// returns `None`, which must not authorize dropping a candidate.
///
/// Planes use their full affine point set, so unbounded/extrapolated domains are
/// covered too. Every other supported case uses the existing finite-patch bound.
///
/// # Errors
///
/// An invalid query point or requested bound, cancellation, missing dependencies and
/// preparation failures during certification.
pub fn surface_solve_distance_lower_bound(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    point: Point3,
    want: f64,
) -> Result<Option<f64>> {
    validate_distance_request(point, want)?;
    let mut surface = surface;
    for _ in 0..crate::surface::surface::p2::MAX_GEOMETRY_NESTING {
        surface = match surface.kind() {
            SurfaceKind::CurveBounded(boundary) => boundary.basis(),
            SurfaceKind::Step(step) => {
                let Some(base) = step.surface() else {
                    return Ok(None);
                };
                if matches!(
                    base.geometry().kind(),
                    SurfaceKind::Cone(_)
                        | SurfaceKind::Sphere(_)
                        | SurfaceKind::Torus(_)
                        | SurfaceKind::SurfOfRevolution(_)
                        | SurfaceKind::SurfOfExtrusion(_)
                ) {
                    return Ok(None);
                }
                base
            }
            SurfaceKind::Plane(plane) => return Ok(plane_distance_lower_bound(plane, point)),
            _ => {
                return crate::error::native_failure(surface_distance_lower_bound(
                    k,
                    surface,
                    Some(domain),
                    point,
                    want,
                ))
            }
        };
    }
    Ok(None)
}

/// A certified lower bound of the distance from `p` to `surf` over `uv_box` (its NURB
/// parameters; `None`, or an empty box, for the whole surface): no point of it is nearer to
/// `p`. The NURBS form's Bézier patches over the box are subdivided, nearest bound first,
/// until the nearest is at least `want` (then so is the bound returned), the nearest piece's
/// centre is nearer than `want`, or [`MAX_PATCHES`] pieces have been made; the bound returned
/// is the least over the pieces left, so it is certified whatever stopped the subdivision.
///
/// What the bound carries:
/// - a surface that evaluates on a definition its net is within a certified bound of (a
///   procedural blend, `sm_DefinitionBound`): that bound subtracted, clamped at 0;
/// - the Bézier extraction's knot insertions, when the net has interior knots below full
///   multiplicity: each insertion's `alpha = (u_b - u_a) / (u_k - u_a)` within `gamma_3`,
///   `1 - alpha` one more rounding and `alpha P + (1 - alpha) Q` three, at most `8 u M` with
///   `|P|, |Q| <= M`; a coefficient passes through at most `p - 1` insertions at each end of
///   its span in u and `q - 1` in v: `gamma_{16 (p + q)}` of the net's largest homogeneous
///   coefficient (`decompose_to_bez`, The NURBS Book A5.6);
/// - an analytic surface's form against its definition (the face evaluates on the analytic
///   surface): its constants are the definition's data through at most eight roundings per
///   coordinate (the circle weights' `cos`/`sin` an ulp each, two roundings, as
///   [`crate::geom::certified`] counts them; the products and sums with the frame), on sizes
///   at most the net's plus the distance of the definition's origin, and a generator's own
///   circle within twice the net's size: `gamma_32 (2 M + |O|)`;
/// - the translation to `p`, the restriction to the box (four de Casteljau levels, measured on
///   the coefficients before it) and each subdivision ([`Piece`]).
///
/// # Errors
///
/// `InvalidInput` for a point or `want` not finite, `want` negative, or a UV box not inside
/// the patches' knot range (to its rounding); [`QueryFailure::NoPatchInBox`] for a box inside
/// that rounding but past every patch; `Unsupported` for a surface without a NURBS
/// form, a 2D form, or weights not proved positive; those of making the form and of its
/// Bézier decomposition.
pub fn surface_distance_lower_bound(
    k: &Kernel,
    surf: &Surface,
    uv_box: Option<&Extent2d>,
    p: Point3,
    want: f64,
) -> Result<f64> {
    validate_distance_request(p, want)?;
    BezierPatches::of(k, surf)?.distance_lower_bound(uv_box, p, want)
}

/// Methods of [`BezierPatches`] that need more than its own crate has.
pub trait BezierPatchesInGeometry8: Sized {
    fn of(k: &Kernel, surf: &Surface) -> Result<Self>;
    fn of_with_poll(
        k: &Kernel,
        surf: &Surface,
        poll: impl Fn() -> Result<()>,
    ) -> Result<Self>;
}

impl BezierPatchesInGeometry8 for BezierPatches {
    /// The Bézier patches of `surf`'s NURBS form.
    ///
    /// # Errors
    ///
    /// `Unsupported` for a surface without a NURBS form, or one without a finite 3D NURBS form
    /// of positive weights, or an analytic surface without its analytic data; those of making
    /// the form and of its Bézier decomposition.
    fn of(k: &Kernel, surf: &Surface) -> Result<Self> {
        Self::of_with_poll(k, surf, || Ok(()))
    }

    fn of_with_poll(
        k: &Kernel,
        surf: &Surface,
        poll: impl Fn() -> Result<()>,
    ) -> Result<Self> {
        if !measurable_with_poll(k, surf, &poll)? {
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: "a surface without a finite 3D NURBS form of positive weights",
            });
        }
        let unsupported = SolidError::Unsupported {
            operation: OP,
            reason: "a surface without a NURBS form",
        };
        let form = as_b_spline(k, surf)?.ok_or_else(|| unsupported.clone())?;
        let nurb = form.gw_nurb().ok_or(unsupported)?;
        let slack = definition_bound(surf);
        // the net's largest homogeneous coefficient, for the extraction's and the form's rounding
        let mut net_size = 0.0_f64;
        for row in nurb.rows() {
            for (i, q) in row.iter().enumerate() {
                if i & BEZIER_POLL_MASK == 0 {
                    poll()?;
                }
                let w = if q.w == NOW { 1.0 } else { q.w };
                net_size = net_size
                    .max(q.x.abs())
                    .max(q.y.abs())
                    .max(q.z.abs())
                    .max(w.abs());
            }
        }
        let (np, nq) = (nurb.p(), nurb.q());
        // an interior knot below full multiplicity is where the extraction inserts
        let inserts = |knots: &[f64], degree: usize| -> Result<bool> {
            let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else {
                return Ok(false);
            };
            let mut i = 0;
            while let Some(&u) = knots.get(i) {
                poll()?;
                let mut m = 1;
                while knots.get(i + m) == Some(&u) {
                    m += 1;
                    if m & BEZIER_POLL_MASK == 0 {
                        poll()?;
                    }
                }
                if u > first && u < last && m < degree {
                    return Ok(true);
                }
                i += m;
            }
            Ok(false)
        };
        let mut form_err = 0.0;
        if inserts(nurb.u_knots(), np)? || inserts(nurb.v_knots(), nq)? {
            form_err += gamma(16 * (np + nq)) * net_size;
        }
        let kind = surf.kind_with_nurb(k)?;
        let analytic_kind = matches!(
            kind,
            SurfaceKind::Plane(_)
                | SurfaceKind::Cone(_)
                | SurfaceKind::Sphere(_)
                | SurfaceKind::Torus(_)
                | SurfaceKind::SurfOfRevolution(_)
                | SurfaceKind::SurfOfExtrusion(_)
        );
        let origin = analytic_origin(k, surf)?;
        if analytic_kind && origin.is_none() {
            return Err(SolidError::Unsupported {
                operation: OP,
                reason: "an analytic surface without its analytic data",
            });
        }
        if let Some(o) = origin {
            let far = o.x.abs().max(o.y.abs()).max(o.z.abs());
            form_err += gamma(32) * (2.0 * net_size + far);
        }
        let patches = decompose_to_bez_with_poll(nurb, &poll)?;
        // the patches' knot range
        let (mut ulo, mut uhi, mut vlo, mut vhi) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for patch in patches.iter().flatten() {
            poll()?;
            let (uk, vk) = (patch.u_knots(), patch.v_knots());
            for &u in uk {
                ulo = ulo.min(u);
                uhi = uhi.max(u);
            }
            for &v in vk {
                vlo = vlo.min(v);
                vhi = vhi.max(v);
            }
        }
        Ok(Self {
            patches,
            form_err,
            slack,
            range: [ulo, uhi, vlo, vhi],
        })
    }
}
