// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::mixed::algebra` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::blend::blend_corner::mixed::algebra::*;
pub(crate) use ::solidcore_geometry2::blend::blend_corner::mixed::algebra::*;

use crate::error::blend::{BlendFailure, MixedStep};
use crate::error::{Result, SolidError};
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::{BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::b_spline_surface::BSplineSurface;

/// `sm_MxFromBSpline`: the B-spline curve's segments by knot insertion (homogeneous; a
/// 2D curve's z is 0).
pub fn from_bspline(curve: &BSplineCurve) -> Result<Crv> {
    let can = curve.canonical()?;
    let p = can.degree;
    let mut u_len = 0usize;
    for &m in &can.knot_multiplicities {
        u_len += m;
    }
    let mut pts = Vec::new();
    for (i, &pt) in can.control_points.iter().enumerate() {
        let w = if can.weights.is_empty() {
            1.0
        } else {
            *g(&can.weights, i)?
        };
        pts.push(point(pt, w));
    }
    if u_len != pts.len() + p + 1 {
        return Err(out_of_table());
    }
    boehm(pts, p, &can.knot_multiplicities, &can.knots)
}

/// `sm_MxSrfFromBSpline`: a surface's Bezier patches (each row a curve in v made
/// piecewise Bezier, then each column in u).
pub fn srf_from_bspline(surf: &BSplineSurface) -> Result<Srf> {
    let can = surf.canonical()?;
    let (du, dv) = (can.u_degree, can.v_degree);
    let nu = can
        .u_multiplicities
        .iter()
        .sum::<usize>()
        .checked_sub(du + 1)
        .ok_or_else(out_of_table)?;
    let nv = can
        .v_multiplicities
        .iter()
        .sum::<usize>()
        .checked_sub(dv + 1)
        .ok_or_else(out_of_table)?;
    if nu * nv != can.control_points.len() {
        return Err(out_of_table());
    }
    let weight = |i: usize| -> Result<f64> {
        if can.weights.is_empty() {
            Ok(1.0)
        } else {
            g(&can.weights, i).copied()
        }
    };
    let mut rows = Vec::new();
    for i in 0..nu {
        let mut row = Vec::new();
        for j in 0..nv {
            row.push(point(
                *g(&can.control_points, i * nv + j)?,
                weight(i * nv + j)?,
            ));
        }
        rows.push(boehm(row, dv, &can.v_multiplicities, &can.v_knots)?);
    }
    let row0 = g(&rows, 0)?;
    let nvs = row0.seg.len();
    let mut out = Srf {
        du,
        dv,
        vb: row0.brk.clone(),
        ub: can.u_knots.clone(),
        p: Vec::new(),
    };
    let nus = out.ub.len().checked_sub(1).ok_or_else(out_of_table)?;
    out.p = vec![vec![V4::default(); (du + 1) * (dv + 1)]; nus * nvs];
    for js in 0..nvs {
        for b in 0..=dv {
            let mut col = Vec::new();
            for row in &rows {
                col.push(*g(g(&row.seg, js)?, b)?);
            }
            let c = boehm(col, du, &can.u_multiplicities, &can.u_knots)?;
            for is in 0..nus {
                for a in 0..=du {
                    *gm(gm(&mut out.p, is * nvs + js)?, a * (dv + 1) + b)? = *g(g(&c.seg, is)?, a)?;
                }
            }
        }
    }
    Ok(out)
}

/// `sm_MxSrfToBSpline`: the patches as one rational B-spline surface (`SM_ERR` where a
/// weight is not positive).
pub fn srf_to_bspline(srf: &Srf) -> Result<BSplineSurface> {
    let nus = srf.ub.len().checked_sub(1).ok_or_else(out_of_table)?;
    let nvs = srf.vb.len().checked_sub(1).ok_or_else(out_of_table)?;
    if nus == 0 || nvs == 0 || srf.du == 0 || srf.dv == 0 {
        return Err(out_of_table());
    }
    let n_u = nus * srf.du + 1;
    let n_v = nvs * srf.dv + 1;
    let mut pts = Vec::new();
    let mut w = Vec::new();
    for ii in 0..n_u {
        for jj in 0..n_v {
            let i = (ii / srf.du).min(nus - 1);
            let j = (jj / srf.dv).min(nvs - 1);
            let q = *g(
                srf.at(i, j)?,
                (ii - i * srf.du) * (srf.dv + 1) + (jj - j * srf.dv),
            )?;
            if q[3].is_nan() || q[3] <= 0.0 {
                // Mixed corner: a face's weights are not all positive
                return Err(unbuildable(MixedStep::FaceWeightNotPositive));
            }
            pts.push(project(q));
            w.push(q[3]);
        }
    }
    let ends = |len: usize, d: usize| -> Vec<usize> {
        (0..len)
            .map(|i| if i == 0 || i + 1 == len { d + 1 } else { d })
            .collect()
    };
    let um = ends(srf.ub.len(), srf.du);
    let vm = ends(srf.vb.len(), srf.dv);
    BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: srf.du,
        v_degree: srf.dv,
        control_points: &pts,
        form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &um,
        v_multiplicities: &vm,
        u_knots: &srf.ub,
        v_knots: &srf.vb,
        knot_type: KnotType::Unspecified,
        weights: Some(&w),
        uv_domain: None,
    })
}

/// `sm_MxToUV`: a uv curve (B-spline, rational where its weights differ) from a 2D
/// piecewise Bezier curve.
pub fn to_uv(c: &Crv) -> Result<BSplineCurve> {
    let p = c.deg().ok_or_else(out_of_table)?;
    let mut pts = Vec::new();
    let mut w: Vec<f64> = Vec::new();
    let mut rational = false;
    for (s, seg) in c.seg.iter().enumerate() {
        for i in usize::from(s != 0)..=p {
            let q = *g(seg, i)?;
            pts.push(Point3::new(q[0] / q[3], q[1] / q[3], 0.0));
            w.push(q[3]);
            if q[3] != first(&w)? {
                rational = true;
            }
        }
    }
    let n = c.brk.len();
    let mults: Vec<usize> = (0..n)
        .map(|i| if i == 0 || i + 1 == n { p + 1 } else { p })
        .collect();
    BSplineCurve::create_canonical(&CanonicalData {
        dim: 2,
        degree: p,
        control_points: &pts,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &mults,
        knots: &c.brk,
        knot_type: KnotType::Unspecified,
        weights: if rational { Some(&w) } else { None },
        trim: None,
    })
}
