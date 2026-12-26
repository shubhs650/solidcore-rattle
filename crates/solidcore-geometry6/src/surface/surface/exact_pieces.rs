// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::exact_pieces` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry5::surface::surface::exact_pieces::*;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_piece, partials_hull, NurbsCurve,
};
use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::offset_box::{
    offset_crossed_knot_jumps, offset_partials_over_parts,
};
use crate::blend::fillet_section::series::{v_add, v_hull, v_scale, v_sub, V3, VZ};
use crate::blend::fillet_section::station::knot;
use crate::blend::fillet_section::station::span;
use crate::blend::fillet_section::station::Nurbs;
use crate::blend::fillet_section::station::Partials;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::error::blend::{BlendFailure, SectionProof};
use crate::error::nurbs::{BSplineFailure, NurbsFailure};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::ScaledZero as _;
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{NOW, NOZ};
use crate::surface::implicit::{curve_lies_on, AnalyticSupport, Implicit};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceIntersection, SurfaceKind};
use std::borrow::Cow;

/// A curve's UV pieces on each surface of a [`Pair`], each list in parameter order and
/// without overlaps.
pub struct Drops {
    pub on1: Vec<Curve>,
    pub on2: Vec<Curve>,
}

impl Drops {
    /// The first end of a piece on either surface inside `interval`: where the curve
    /// crosses a seam or a domain boundary other than at its own ends. An end nearer an
    /// end of `interval` than the drop's own break distance (`SM_EFF_ZERO_SQRT / 100`,
    /// below which `FindBoundaryStartPoints` takes a crossing for the end) is the end.
    pub fn first_inner_break(&self, interval: &Extent1d) -> Option<f64> {
        let near = EFF_ZERO_SQRT / 100.0;
        self.on1
            .iter()
            .chain(&self.on2)
            .flat_map(|c| {
                let ivl = c.natural_interval();
                [ivl.min(), ivl.max()]
            })
            .filter(|&t| t > interval.min() + near && t < interval.max() - near)
            .min_by(f64::total_cmp)
    }

    /// Each overlap of a piece on the first surface with one on the second, once, in
    /// parameter order: a sweep over both ordered lists.
    pub fn overlaps(&self) -> Vec<(Extent1d, &Curve, &Curve)> {
        let mut out = Vec::new();
        let (mut i, mut j) = (0, 0);
        while let (Some(p1), Some(p2)) = (self.on1.get(i), self.on2.get(j)) {
            let (i1, i2) = (p1.natural_interval(), p2.natural_interval());
            let (lo, hi) = (i1.min().max(i2.min()), i1.max().min(i2.max()));
            if hi > lo {
                out.push((Extent1d::from_min_max(lo, hi), p1, p2));
            }
            // the piece that ends first meets nothing further on the other list
            if i1.max() <= i2.max() {
                i += 1;
            } else {
                j += 1;
            }
        }
        out
    }
}

/// The implicit equation of an analytic `surface`.
pub fn implicit_of(surface: &Surface) -> Result<Implicit> {
    AnalyticSupport::of(surface)
        .map(|s| s.implicit())
        .ok_or(SolidError::Unsupported {
            operation: OP,
            reason: "an intersection curve without UV curves on a surface that is not analytic",
        })
}

/// Whether `curve`, a B-spline kind, lies on `implicit` ([`curve_lies_on`]).
pub fn on_implicit(curve: &Curve, implicit: &Implicit) -> Result<bool> {
    match curve.kind() {
        CurveKind::BSpline(b) => curve_lies_on(b, implicit),
        CurveKind::Line(l) => curve_lies_on(&*l.base_with_nurb()?, implicit),
        CurveKind::Ellipse(e) => curve_lies_on(e.base(), implicit),
        CurveKind::Hyperbola(h) => curve_lies_on(h.base(), implicit),
        CurveKind::Parabola(p) => curve_lies_on(p.base(), implicit),
        _ => Err(SolidError::Unsupported {
            operation: OP,
            reason: "an exact intersection curve that is not of a B-spline kind",
        }),
    }
}

/// Returns `true` when `s` (or an `OffsetSurface` base / extended base within nesting
/// depth 4) evaluates a procedural definition whose B-spline net is only a positional
/// approximation (`ProceduralBlend`, `ProceduralSweep`), so net-derivative bounds do not
/// bound the definition's derivatives. Iterative (`stack`): no recursion.
pub fn surface_uses_approximate_net(s: &Surface) -> bool {
    let mut stack = vec![(s, 0_usize)];
    while let Some((cur, depth)) = stack.pop() {
        if depth > 4 || cur.procedural_sweep().is_some() {
            return true;
        }
        match cur.kind() {
            SurfaceKind::ProceduralBlend(_) => return true,
            SurfaceKind::OffsetSurface(off) => {
                stack.push((off.base_surface(), depth + 1));
                let ext_approx = off.with_extended_base_surface(|e| {
                    e.is_some_and(|es| {
                        depth + 1 > 4
                            || es.procedural_sweep().is_some()
                            || matches!(
                                es.kind(),
                                SurfaceKind::ProceduralBlend(_) | SurfaceKind::OffsetSurface(_)
                            )
                    })
                });
                if ext_approx {
                    return true;
                }
            }
            _ => {}
        }
    }
    false
}

/// Methods of [`LiftCurve`] that need more than its own crate has.
pub trait LiftCurveInGeometry6: Sized {
    fn of(curve: &Curve, lo: f64, hi: f64, is_2d: bool) -> Result<Self>;
}

impl LiftCurveInGeometry6 for LiftCurve {
    fn of(curve: &Curve, lo: f64, hi: f64, is_2d: bool) -> Result<Self> {
        if let CurveKind::Line(l) = curve.kind() {
            return Ok(Self::Line(LineEval::of(l, is_2d)?));
        }
        let bs = match curve.kind() {
            CurveKind::BSpline(b) => b,
            CurveKind::Ellipse(e) => e.base(),
            CurveKind::Hyperbola(h) => h.base(),
            CurveKind::Parabola(p) => p.base(),
            _ => {
                return Err(SolidError::Unsupported {
                    operation: OP,
                    reason: "a curve that is not of a line or B-spline kind",
                });
            }
        };
        let (nc, dom, clamp_to_dom, uv_min, uv_max) = exact_nurbs_curve_data(bs, is_2d)?;
        let active_lo = if clamp_to_dom {
            cmax(lo, dom.min())
        } else {
            lo
        };
        let active_hi = if clamp_to_dom {
            cmin(hi, dom.max())
        } else {
            hi
        };
        // A natural endpoint evaluates to its end control point.
        // An unclamped spline can have a different polynomial limit.
        if (active_lo <= dom.min() && nc.u.first() != nc.u.get(nc.p))
            || (active_hi >= dom.max() && nc.u.last() != nc.u.get(nc.n))
        {
            return Err(lift_not_certified());
        }
        let mut s = nc.p + 1;
        while s < nc.n {
            let Some(&kv) = nc.u.get(s) else {
                break;
            };
            let mut end = s + 1;
            while end < nc.n && nc.u.get(end) == Some(&kv) {
                end += 1;
            }
            if end - s > nc.p && kv > active_lo && kv < active_hi {
                return Err(SolidError::Unsupported {
                    operation: OP,
                    reason: "a curve across an interior knot where its net is not continuous",
                });
            }
            s = end;
        }
        Ok(Self::Nurbs {
            nc,
            dom,
            clamp_to_dom,
            is_2d,
            uv_min,
            uv_max,
        })
    }
}
