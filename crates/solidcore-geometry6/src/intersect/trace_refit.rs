// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::trace_refit` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::trace_refit::*;
pub(crate) use ::solidcore_geometry5::intersect::trace_refit::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_drop_lib::boundary_moves::{MoveBound, SpeedRefusal};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::crv_fit::shared::{fit_shared_knots_spaced, HeldKnot};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::surface::Surface;

/// A member of a traced family ([`refit_trace`]).
#[derive(Clone, Copy, Debug)]
pub enum TraceMember<'a> {
    /// A 3D curve, certified against its source in space.
    Space(&'a Curve),
    /// A UV curve on a surface, its 3D image bounded through the surface's partials.
    OnSurface(&'a Curve, &'a Surface),
}

impl<'a> TraceMember<'a> {
    pub const fn curve(&self) -> &'a Curve {
        match *self {
            Self::Space(c) | Self::OnSurface(c, _) => c,
        }
    }
}

/// A traced family refitted ([`refit_trace`]).
#[derive(Clone, Debug)]
pub struct TraceRefit {
    /// One fit per member, in order, all on one knot vector.
    pub curves: Vec<Curve>,
    /// For each member, a certified bound of how far its fit is from its source in space (for a
    /// UV member: its image on its surface from its source's image).
    pub bounds: Vec<f64>,
    /// The control points of each source curve.
    pub before: usize,
    /// The control points of each fit.
    pub after: usize,
}

/// The shortest span of the family's knot vector (infinite for none).
pub fn shortest_span(refit: &TraceRefit) -> f64 {
    refit
        .curves
        .first()
        .and_then(polynomial_form)
        .map_or(f64::INFINITY, |(c, _)| {
            let mut breaks = c.knots().to_vec();
            breaks.dedup();
            breaks
                .windows(2)
                .filter_map(|w| match w {
                    [a, b] => Some(b - a),
                    _ => None,
                })
                .fold(f64::INFINITY, f64::min)
        })
}

/// Whether `s` is an offset that evaluates a point past its base's domain at that point
/// clamped into it (`OffsetSurface::select_surface` without extension: extension not allowed,
/// none held, neither periodic nor singular), and that domain is `domain`.
pub fn clamps_past(s: &Surface, base: Option<Extent2d>, domain: &Extent2d) -> bool {
    use crate::surface::surface::SurfaceKind;
    let SurfaceKind::OffsetSurface(o) = s.kind() else {
        return false;
    };
    let same = base.is_some_and(|b| {
        b.u_min() == domain.u_min()
            && b.u_max() == domain.u_max()
            && b.v_min() == domain.v_min()
            && b.v_max() == domain.v_max()
    });
    same && !o.allow_extension()
        && o.is_periodic() == [0, 0]
        && o.singularities() == 0
        && o.with_extended_base_surface(|e| e.is_none())
}

/// `fit` with each member's charge for a clamped source added to its bound, within `budget`.
pub fn charged(
    mut fit: TraceRefit,
    charges: &[f64],
    budget: f64,
) -> core::result::Result<TraceRefit, TraceSkip> {
    for (member, (b, &c)) in fit.bounds.iter_mut().zip(charges).enumerate() {
        *b = up(*b + c);
        if b.is_nan() || *b > budget {
            return Err(TraceSkip::PastBudget {
                member,
                bound: *b,
                budget,
            });
        }
    }
    Ok(fit)
}

/// The curve as a polynomial NLib curve (2D points with [`NOZ`]), and its dimension; `None` for
/// any curve but a B-spline whose weights, if any, are all 1.
pub fn polynomial_form(c: &Curve) -> Option<(NlCurve, u64)> {
    let CurveKind::BSpline(b) = c.kind() else {
        return None;
    };
    let nl = b.nurb_ref().ok()?;
    let dim = b.dim();
    if nl.is_rational() && nl.cpts().iter().any(|q| q.w != 1.0) {
        return None;
    }
    let pw = nl
        .cpts()
        .iter()
        .map(|q| {
            let z = if dim == 2 { NOZ } else { q.z };
            CPoint::new(q.x, q.y, z, NOW)
        })
        .collect();
    Some((
        NlCurve::new(pw, nl.degree(), nl.knots().to_vec()).ok()?,
        dim,
    ))
}
