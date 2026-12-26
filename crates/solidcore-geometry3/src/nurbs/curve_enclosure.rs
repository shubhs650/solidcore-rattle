// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::curve_enclosure` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::nurbs::curve_enclosure::*;
pub(crate) use ::solidcore_geometry2::nurbs::curve_enclosure::*;

use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::series::{v_hull, GnScalar, V3, VZ};
use crate::error::blend::{BlendFailure, SectionDegeneracy, SectionLimit};
use crate::error::{Result, SolidError};
use crate::geom::nurbs_enclosure::{at1, pw_at, IZ};
use crate::nurbs::b_spline_curve::BSplineCurve;

/// Methods of [`NurbsCurve`] that need more than its own crate has.
pub trait NurbsCurveInGeometry3: Sized {
    fn of(c: &BSplineCurve) -> Result<Self>;
}

impl NurbsCurveInGeometry3 for NurbsCurve {
    /// `sm_NurbsCurveOf`: the data of a B-spline curve.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the curve has no NURB, its degree, knots and control points do not
    /// agree, or a weight is not positive.
    fn of(c: &BSplineCurve) -> Result<Self> {
        let (knots, mult) = c.knots(None)?;
        let (cps, ws) = c.control_polygon()?;
        let p = c.degree()?;
        let n = cps.len();
        let mut u = Vec::new();
        for (&k, &m) in knots.iter().zip(&mult) {
            for _ in 0..m {
                u.push(k);
            }
        }
        // "SmGnSectionFSG: the centre line's NURBS data do not agree"
        if p < 1 {
            return Err(SolidError::blend(
                OP,
                BlendFailure::SectionUnsupported(SectionLimit::DegreeBelowOne),
            ));
        }
        if u.len() != n + p + 1 {
            return Err(SolidError::blend(
                OP,
                BlendFailure::Defect {
                    why: "the curve's knots do not number its control points plus its order: \
                          a B-spline curve the kernel holds keeps the two consistent",
                },
            ));
        }
        let rational = ws.len() == cps.len();
        let mut pw = Vec::new();
        for (i, cp) in cps.iter().enumerate() {
            let w = if rational {
                ws.get(i).copied().unwrap_or(f64::NAN)
            } else {
                1.0
            };
            let positive = w > 0.0;
            if !positive {
                return Err(SolidError::blend(
                    OP,
                    BlendFailure::SectionUnsupported(SectionLimit::CurveWeightNotPositive),
                ));
            }
            pw.extend_from_slice(&[cp.x * w, cp.y * w, cp.z * w, w]);
        }
        Ok(Self { p, n, u, pw })
    }
}
