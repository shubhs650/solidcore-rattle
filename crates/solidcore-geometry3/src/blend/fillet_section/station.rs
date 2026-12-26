// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::station` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::station::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::station::*;

use std::borrow::Cow;
use std::sync::Arc;

use super::interval::Ivl;
use super::series::{inv_sqrt_scalar, GnScalar, InvSqrtSeries, Ser, Trunc, VSer, MAX_K, MAX_S, V3};
use super::shared_profile::StationRule;
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionLimit, SectionProof};
use crate::error::{Failure, Result, SolidError};
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::{NurbCell, SurfParamType};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
pub(crate) use crate::nurbs::curve_enclosure::{ders_basis_flat, knot, span, Mat};
pub(crate) use crate::nurbs::curve_enclosure::{ders_basis_into, MAX_STACK_DEG};
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOW;
use crate::nurbs::nurbs_crv::MAX_DERIV;

/// Methods of [`Nurbs`] that need more than its own crate has.
pub trait NurbsInGeometry3: Sized {
    fn of(s: &BSplineSurface) -> Result<Self>;
}

impl NurbsInGeometry3 for Nurbs {
    /// `sm_NurbsOf`: the data of a B-spline surface.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the surface has no NURB, its degrees, knots and net do not agree, or a
    /// weight is not positive.
    fn of(s: &BSplineSurface) -> Result<Self> {
        let (ku, mu) = s.knots(SurfParamType::U, None)?;
        let (kv, mv) = s.knots(SurfParamType::V, None)?;
        let (lnu, lnv, cps) = s.control_points()?;
        let p = s.degree(SurfParamType::U);
        let q = s.degree(SurfParamType::V);
        let u = full_knots(&ku, &mu);
        let v = full_knots(&kv, &mv);
        // "SmGnSectionFSG: a face's NURBS data do not agree"
        if p < 1 || q < 1 {
            return Err(SolidError::blend(
                OP,
                BlendFailure::SectionUnsupported(SectionLimit::DegreeBelowOne),
            ));
        }
        if u.len() != lnu + p + 1 || v.len() != lnv + q + 1 {
            return Err(SolidError::blend(
                OP,
                BlendFailure::Defect {
                    why: "a face's knots do not number its control points plus its order: a \
                          B-spline surface the kernel holds keeps the two consistent",
                },
            ));
        }
        if cps.len() != lnu * lnv {
            return Err(SolidError::blend(
                OP,
                BlendFailure::Defect {
                    why: "a face's control net is not its rows by its columns: a B-spline \
                          surface the kernel holds keeps its net that size",
                },
            ));
        }
        let mut pw = Vec::new();
        for c in &cps {
            let rational = c.w != NOW;
            let w = if rational { c.w } else { 1.0 };
            pw.extend_from_slice(&[c.x, c.y, c.z, w]);
            let positive = w > 0.0;
            if !positive {
                // "SmGnSectionFSG: a face's weights are not positive"
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::SectionUnsupported(SectionLimit::FaceWeightNotPositive),
                ));
            }
        }
        Ok(Self {
            p,
            q,
            nu: lnu,
            nv: lnv,
            u,
            v,
            pw,
        })
    }
}

/// `sm_LeaderSeries`: the leader (centre line) at `s` as series in sigma up to `tr.s`: its
/// point, and its unit tangent (which takes one derivative more).
///
/// # Errors
///
/// Those of the curve's evaluation; `SM_ERR` where its tangent vanishes.
pub fn leader_series(c: &BSplineCurve, s: f64, tr: Trunc) -> Result<(VSer<f64>, VSer<f64>)> {
    leader_series_sided(c, s, tr, false)
}

/// [`leader_series`] with its `bBefore` (3bc54a4): at a knot of the leader, its piece
/// before `s` (lower interval) instead of the one after it.
///
/// # Errors
///
/// As [`leader_series`].
pub fn leader_series_sided(
    c: &BSplineCurve,
    s: f64,
    tr: Trunc,
    before: bool,
) -> Result<(VSer<f64>, VSer<f64>)> {
    let sigma = Trunc::new(tr.s(), 0)?;
    // a polynomial leader's derivatives past its degree are zero; a rational one's are
    // evaluated (014f66f)
    let mut derivs = tr.s() + 1;
    if !c.is_rational()? {
        derivs = derivs.min(c.degree()?);
    }
    // "SmGnSectionFSG: the leader's derivatives of this order are not evaluated": a
    // rational leader's order can pass the most the curve evaluator takes
    if derivs > MAX_DERIV {
        return Err(SolidError::blend(
            OP,
            BlendFailure::SectionUnsupported(SectionLimit::OrderPastSeries {
                order: derivs,
                most: MAX_DERIV,
            }),
        ));
    }
    let mut d = c.evaluate(s, derivs, !before, false).map_err(|e| {
        Failure::new(
            OP,
            BlendFailure::Defect {
                why: "the leader's evaluation failed at an order within the most the curve \
                      evaluator takes, on a curve whose degree it just read",
            },
        )
        .caused_by(e)
        .into_error()
    })?;
    d.resize(tr.s() + 2, Vec3::ZERO);
    let zero = V3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    let mut l = VSer::constant(zero);
    let mut d1 = l;
    let mut fact = 1.0_f64;
    // (`d` holds the orders 0 to `tr.s() + 1`: each j and the next, j to `tr.s()`)
    for (j, (dj, dj1)) in d.iter().zip(d.iter().skip(1)).enumerate() {
        if j > 0 {
            fact *= j as f64;
        }
        let cl = [dj.x, dj.y, dj.z];
        let cd = [dj1.x, dj1.y, dj1.z];
        for ((la, da), (&x, &y)) in l.a.iter_mut().zip(d1.a.iter_mut()).zip(cl.iter().zip(&cd)) {
            la.set(j, 0, x / fact);
            da.set(j, 0, y / fact);
        }
    }
    let inv = d1.dot(&d1, sigma).inv_sqrt(sigma)?;
    let t = d1.times(&inv, sigma);
    Ok((l, t))
}
