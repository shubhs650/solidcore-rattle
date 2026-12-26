// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend::blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::extend::blend::*;

use super::{keeps, op_err, solve, Continuity, Extended, Local, Made, H, OP, REL};
use crate::blend::fillet_section::continuation::{
    growth, net_weights, section_degree, section_weight_range,
};
use crate::blend::fillet_section::recertify::net_distance;
use crate::blend::fillet_section::recertify::DefinitionSpan;
use crate::blend::fillet_section::section::{param, param_in, GN_THUMBWEIGHT_EQUAL_AREA};
use crate::blend::fillet_section::station::GnStation;
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::surface::implicit::AnalyticSupport;
use crate::surface::procedural_blend::ProceduralBlend;
use crate::surface::side::BoxSide;
use crate::surface::surface::{Surface, SurfaceKind};

/// The definition continued to `s_new` past its end station (`up`: its last), on the
/// source's net: its leader and law continued ([`continued_curve`]), and its seeds given a
/// station at `s_new`, their end span continued (the stations' Newton guesses there).
pub fn continued_definition(pb: &ProceduralBlend, s_new: f64, up: bool) -> Result<ProceduralBlend> {
    let mut next = pb.clone();
    let d = &mut next.def;
    d.leader = continued_curve(&d.leader, s_new, up)?;
    if let Some(l) = d.law.as_ref() {
        d.law = Some(continued_curve(l, s_new, up)?);
    }
    for sd in &mut d.seeds {
        *sd = continued_curve(sd, s_new, up)?;
    }
    next.renew();
    Ok(next)
}

/// The seeds as the feet's Hermite curves on the stations (as the construction makes
/// them): each seed's new span's three points from the end span's stations `[lo, hi]` (in
/// s), its own points before kept.
pub fn hermite_seeds(next: &mut ProceduralBlend, stations: &[GnStation], up: bool) -> Result<()> {
    let (Some(lo), Some(hi)) = (stations.first(), stations.get(1)) else {
        return Err(op_err());
    };
    let h = hi.s - lo.s;
    for (f, sd) in next.def.seeds.iter_mut().enumerate() {
        let v = |st: &GnStation| Vec3::new(param(st, 2 * f, 0, 0), param(st, 2 * f + 1, 0, 0), 0.0);
        let d = |st: &GnStation| Vec3::new(param(st, 2 * f, 1, 0), param(st, 2 * f + 1, 1, 0), 0.0);
        let d_in = |st: &GnStation| {
            Vec3::new(
                param_in(st, 2 * f, 1, 0),
                param_in(st, 2 * f + 1, 1, 0),
                0.0,
            )
        };
        let mut cps: Vec<CPoint> = sd.control_points()?.to_vec();
        let len = cps.len();
        // the span's inner points and its new end: the seed's own joint point kept
        let new = if up {
            [
                v(lo) + d(lo) * (h / 3.0),
                v(hi) - d_in(hi) * (h / 3.0),
                v(hi),
            ]
        } else {
            [
                v(lo),
                v(lo) + d(lo) * (h / 3.0),
                v(hi) - d_in(hi) * (h / 3.0),
            ]
        };
        let first = if up {
            len.checked_sub(3).ok_or_else(op_err)?
        } else {
            0
        };
        let at = [first, first + 1, first + 2];
        for (i, x) in at.into_iter().zip(new) {
            let c = cps.get_mut(i).ok_or_else(op_err)?;
            *c = CPoint::new(x.x, x.y, c.z, c.w);
        }
        let (knots, mult) = sd.knots(None)?;
        let mut all = Vec::new();
        for (&k, &m) in knots.iter().zip(&mult) {
            all.extend(std::iter::repeat_n(k, m));
        }
        let curve = crate::nurbs::crv_basic::Curve::new(cps, sd.degree()?, all)?;
        let mut out = BSplineCurve::from_gw_nurb(sd.dim(), &curve);
        out.set_out_of_bounds_enabled(true);
        *sd = out;
    }
    Ok(())
}

/// One marched span past the definition's end station, with the definition after its
/// certified Hermite seeds were installed.
pub struct MarchedSpan {
    pub s_start: f64,
    pub s_end: f64,
    pub span: DefinitionSpan,
    pub def_after: ProceduralBlend,
}
