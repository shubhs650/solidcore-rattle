// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::spline_seam` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::spline_seam::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::crv_basic::Curve as Nurb1;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::nurbs_srf::split_srf;
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surface::{Surface, SurfaceKind};

/// `surface` with its seam on the u isoline at `u`, inside its u domain: see the module docs.
/// `tol` is the distance within which the old seam's rows agree, and within which the rows next
/// to it are parallel (so G1). `None`, and nothing made, for a surface the construction does not
/// take: another kind, u knots not clamped, a net not closed or not G1 in u
/// within `tol`, or `u` not strictly inside the domain.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a `u` or `tol` that is not finite or a negative `tol`;
/// those of the split and of the extrusion's construction.
pub fn spline_seam_at(k: &Kernel, surface: &Surface, u: f64, tol: f64) -> Result<Option<Surface>> {
    if !(u.is_finite() && tol.is_finite() && tol >= 0.0) {
        return Err(SolidError::invalid_input(OP, "u or tolerance not finite"));
    }
    match surface.kind() {
        SurfaceKind::BSpline(bs) => {
            let Some(net) = bs.gw_nurb() else {
                return Ok(None);
            };
            Ok(net_seam_at(net, u, tol)?.map(|turned| {
                Surface::new(SurfaceKind::BSpline(BSplineSurface::from_nurb(
                    turned, false,
                )))
            }))
        }
        // the generator's seam moved, the extrusion made again on it over the shifted domain
        SurfaceKind::SurfOfExtrusion(e) if !e.swap_uv => {
            let Some(CurveKind::BSpline(generator)) = e.gen_curve.as_ref().map(Curve::kind) else {
                return Ok(None);
            };
            let Some(nurb) = generator.nurb.as_ref() else {
                return Ok(None);
            };
            let p = nurb.degree();
            let rows: Vec<Vec<CPoint>> = nurb.cpts().iter().map(|&c| vec![c]).collect();
            let split = |at: f64| {
                let (low, high) = nurb.split(at)?;
                let rows = |c: &Nurb1| c.cpts().iter().map(|&q| vec![q]).collect::<Vec<_>>();
                Ok((
                    rows(&low),
                    low.knots().to_vec(),
                    rows(&high),
                    high.knots().to_vec(),
                ))
            };
            let Some((rows, knots)) = moved(&rows, nurb.knots(), p, u, tol, split)? else {
                return Ok(None);
            };
            let (Some(&start), Some(&end)) = (knots.first(), knots.last()) else {
                return Ok(None);
            };
            let points: Vec<CPoint> = rows
                .into_iter()
                .filter_map(|r| r.first().copied())
                .collect();
            let turned = Curve::from(BSplineCurve::from_nurb(
                Nurb1::new(points, p, knots)?,
                generator.dim,
                false,
            ));
            let mut domain = e.anal_uv_domain;
            domain.set_u_interval(&Extent1d::from_min_max(start, end));
            let mut x = SurfOfExtrusion::new(k, turned, e.origin, e.extrusion_vec, domain, false)?;
            x.make_nurb(k)?;
            Ok(Some(Surface::new(SurfaceKind::SurfOfExtrusion(Box::new(
                x,
            )))))
        }
        _ => Ok(None),
    }
}
