// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::offset_curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::offset_curve::*;
pub(crate) use ::solidcore_geometry6::curve::offset_curve::*;
use crate::methods::*;

use crate::curve::curve::p2::{is_kind_of as curve_is_kind_of, Curve, OFFSET_CURVE_TYPE};
use crate::error::curve::CurveFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, UNDEF_DOUBLE};
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType, InputStream};
use crate::topology::geometry_write::write_curve_at;

// `UNSURE` (`SmTypes.h`), the initial `SmBoolean` members of the empty constructor.
use crate::error::SM_UNSURE as UNSURE;

/// Methods of [`OffsetCurve`] that need more than its own crate has.
pub trait OffsetCurveInGeometry8: Sized {
    fn evaluate_itself(
        &self,
        k: &Kernel,
        input_t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>>;
    fn evaluate_point_itself(&self, k: &Kernel, input_t: f64) -> Result<Point3>;
    fn knots(&self, k: &Kernel, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)>;
    fn number_natural_knots(&self, k: &Kernel) -> Result<usize>;
    fn calculate_continuities(
        &self,
        k: &Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)>;
}

impl OffsetCurveInGeometry8 for OffsetCurve {
    /// Position and derivatives `0..=num_derivs` at `t` (`Evaluate`). Up to three
    /// derivatives are computed, higher ones are zero. With `non_zero_tangents` a
    /// tiny first derivative is replaced by a tolerance-sized one along the second
    /// derivative.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the base curve's first derivative stays zero after a
    /// finite-difference retry; `SM_ERR_INVALID_INPUT` when the binormal is zero;
    /// `SM_ERR` (a defect) if the unit binormal derivatives fail after the binormal
    /// unitized; those of the base curve's evaluator.
    fn evaluate_itself(
        &self,
        k: &Kernel,
        input_t: f64,
        num_derivs: usize,
        from_left: bool,
        non_zero_tangents: bool,
    ) -> Result<Vec<Vec3>> {
        // The output holds `num_derivs + 1` vectors: bound the caller's order.
        crate::curve::check_eval_derivs(num_derivs, OP_EVAL)?;
        let base = self.base()?;
        let mut from_left = from_left;

        // Adjust parameter if reversed: mirror within the interval.
        let mut t = self.base_parameter(input_t);
        // A failure names this parameter, not the finite-difference retry's.
        let at = t;

        // If offset dist is zero, just evaluate base curve (upstream does not return
        // here: the result is overwritten below).
        if self.distance.abs() < EFF_ZERO {
            base.evaluate(k, t, num_derivs, from_left, true)?;
        }

        // init output.
        let mut out = vec![Vec3::new(0.0, 0.0, 0.0); num_derivs + 1];

        // How many can we actually calculate: 3.
        let num_calc = num_derivs.min(MAX_DERIVS);

        // Eval base curve: one more deriv than we need.
        let mut pv = [Vec3::UNDEF; MAX_DERIVS + 2];
        if is_zero(t - self.interval.max()) {
            from_left = false;
        }
        let ev = base.evaluate(k, t, num_calc + 1, from_left, true)?;
        for (dst, src) in pv.iter_mut().zip(ev) {
            *dst = src;
        }

        // Check for zero 1st deriv.
        if pv[1].length_squared() < EFF_ZERO_SQ {
            let mut sign = 1.0;
            if t > self.interval.max() - EFF_ZERO_SQRT * self.interval.length() {
                sign = -1.0;
                t -= EFF_ZERO_SQRT * self.interval.length();
            } else {
                t += EFF_ZERO_SQRT * self.interval.length();
            }
            let mut pv2 = [Vec3::UNDEF; 4];
            let ev2 = base.evaluate(k, t, num_calc, from_left, true)?;
            for (dst, src) in pv2.iter_mut().zip(ev2) {
                *dst = src;
            }
            pv[1] = (pv2[0] - pv[0]) / (sign * EFF_ZERO_SQRT * self.interval.length());
            if num_calc > 1 {
                pv[2] = (pv2[1] - pv[1]) / (sign * EFF_ZERO_SQRT * self.interval.length());
            }
            if num_calc > 2 {
                pv[3] = (pv2[2] - pv[2]) / (sign * EFF_ZERO_SQRT * self.interval.length());
            }

            if pv[1].length_squared() < EFF_ZERO_SQ {
                return Err(SolidError::curve(
                    OP_EVAL,
                    CurveFailure::NoOffsetDirection { t: at },
                ));
            }
        } // end zero-1st-deriv check.

        // Here we have a usable first derivative.

        // Offset curve is defined as:   O(t) = C(t) + D * UB(t)
        // where UB(t) is unitized binormal of C at t.

        // Position:
        let bin = pv[1].cross(self.normal); // Bin is right hand side of curve
        let ubin = bin.unitize()?;
        let p0 = pv[0] + ubin * self.distance;
        if let Some(o) = out.get_mut(0) {
            *o = p0;
        }

        if num_calc < 1 {
            return Ok(out);
        }

        // Derivatives: call only one of the UnitizedDerivative methods.
        let mut ubin_t = Vec3::UNDEF;
        let mut ubin_tt = Vec3::UNDEF;
        let mut ubin_ttt = Vec3::UNDEF;
        if num_calc == 1 {
            let bin_t = pv[2].cross(self.normal);
            ubin_t = bin.unitized_derivative(bin_t);
        } else if num_calc == 2 {
            let bin_t = pv[2].cross(self.normal);
            let bin_tt = pv[3].cross(self.normal);
            // `unitize` above refused |bin|^2 < EFF_ZERO_SQ; the helpers fail only for
            // |bin| < EFF_ZERO, the same binormals (sqrt is monotone and
            // sqrt(EFF_ZERO_SQ) == EFF_ZERO), so neither fails here. Kept an error, as on
            // main, so no path returns unchecked derivatives.
            let [a, b] = bin
                .unitized_derivative2(bin_t, bin_tt)
                .map_err(|_| binormal_defect())?;
            ubin_t = a;
            ubin_tt = b;
        } else if num_calc == 3 {
            let bin_t = pv[2].cross(self.normal);
            let bin_tt = pv[3].cross(self.normal);
            let bin_ttt = pv[4].cross(self.normal);
            // cannot fail, as for two derivatives; kept an error the same way
            let [a, b, c] = bin
                .unitized_derivative3(bin_t, bin_tt, bin_ttt)
                .map_err(|_| binormal_defect())?;
            ubin_t = a;
            ubin_tt = b;
            ubin_ttt = c;
        }

        // 1st deriv.
        let mut d1 = pv[1] + self.distance * ubin_t;
        if self.reversed != 0 {
            d1 = -d1;
        }
        if let Some(o) = out.get_mut(1) {
            *o = d1;
        }

        // 2nd deriv.
        if num_calc >= 2 {
            if let Some(o) = out.get_mut(2) {
                *o = pv[2] + self.distance * ubin_tt;
            }
        }

        // 3rd deriv.
        if num_calc >= 3 {
            let mut d3 = pv[3] + self.distance * ubin_ttt;
            if self.reversed != 0 {
                d3 = -d3;
            }
            if let Some(o) = out.get_mut(3) {
                *o = d3;
            }
        }

        // When asked, try to find a direction for zero-length first derivatives based
        // on the 2nd derivative value.
        if non_zero_tangents {
            let scaled_zero = EFF_ZERO * (1.0 + p0.max_dimension());
            let new_len = 1.1 * scaled_zero;

            // see if the 1st order derivative is smaller than dNewLen
            let d1 = out.get(1).copied().unwrap_or(Vec3::UNDEF);
            if num_derivs >= 1 && d1.length_squared() < new_len * new_len {
                // make sure 2nd order derivatives are available
                if num_derivs < 2 {
                    // recurse back to this function so the next section sets the 1st
                    // derivative (status ignored upstream)
                    // (fork 4803d6d passes this status on: `SER`)
                    let vals = self.evaluate(k, t, 2, from_left, true)?;

                    // save the 1st derivative
                    if let Some(o) = out.get_mut(1) {
                        *o = vals.get(1).copied().unwrap_or(Vec3::UNDEF);
                    }
                } else {
                    // fix the zero 1st derivative function here
                    let d2 = out.get(2).copied().unwrap_or(Vec3::UNDEF);
                    let len = d2.length();
                    if len > new_len {
                        let mut nd1 = (new_len / len) * d2;

                        // At the 'top' of the domain the degenerate derivative is
                        // shrinking, so it is opposite to the 2nd derivative.
                        if t > self.natural_interval().mid() {
                            nd1 *= -1.0;
                        }
                        if let Some(o) = out.get_mut(1) {
                            *o = nd1;
                        }
                    }
                }
            }
        }

        Ok(out)
    }

    /// The point at `t` (`EvaluatePoint`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the base curve's first derivative stays zero after a
    /// finite-difference retry or the binormal is zero; those of the base curve's
    /// evaluator.
    fn evaluate_point_itself(&self, k: &Kernel, input_t: f64) -> Result<Point3> {
        let base = self.base()?;

        // Adjust parameter if reversed: mirror within the interval.
        let mut t = self.base_parameter(input_t);
        // A failure names this parameter, not the finite-difference retry's.
        let at = t;

        if self.distance.abs() < EFF_ZERO {
            return base.evaluate_point(k, t);
        }
        let mut pv = [Vec3::UNDEF; 2];
        let mut from_left = true;
        if is_zero(t - self.interval.max()) {
            from_left = false;
        }
        let ev = base.evaluate(k, t, 1, from_left, true)?;
        for (dst, src) in pv.iter_mut().zip(ev) {
            *dst = src;
        }
        if pv[1].length_squared() < EFF_ZERO_SQ {
            let mut sign = 1.0;
            if t > self.interval.max() - EFF_ZERO_SQRT * self.interval.length() {
                sign = -1.0;
                t -= EFF_ZERO_SQRT * self.interval.length();
            } else {
                t += EFF_ZERO_SQRT * self.interval.length();
            }
            let mut pv2 = [Vec3::UNDEF; 2];
            let ev2 = base.evaluate(k, t, 1, from_left, true)?;
            for (dst, src) in pv2.iter_mut().zip(ev2) {
                *dst = src;
            }
            pv[1] = (pv2[0] - pv[0]) / (sign * EFF_ZERO_SQRT * self.interval.length());
            if pv[1].length_squared() < EFF_ZERO_SQ {
                return Err(SolidError::curve(
                    OP_EVAL_POINT,
                    CurveFailure::NoOffsetDirection { t: at },
                ));
            }
        }

        // Here we have a usable first derivative.
        let tan = pv[1];
        let bin = tan.cross(self.normal); // Bin is right hand side of curve
        if bin.length_squared() < EFF_ZERO_SQ {
            return Err(SolidError::curve(
                OP_EVAL_POINT,
                CurveFailure::NoOffsetDirection { t: at },
            ));
        }
        let bin = bin.unitize_or_z();
        Ok(pv[0] + bin * self.distance)
    }

    /// The base curve's unique knots and multiplicities, optionally limited to
    /// `interval` (`GetKnots`). When the offset curve is reversed, the interval is
    /// mapped to the base curve and the resulting knots and multiplicities are
    /// mirrored and returned in increasing order.
    ///
    /// # Errors
    ///
    /// Those of the base curve's `GetKnots`.
    fn knots(&self, k: &Kernel, interval: Option<&Extent1d>) -> Result<(Vec<f64>, Vec<usize>)> {
        let base = self.base()?;
        if self.reversed == 0 {
            return base.knots(k, interval);
        }
        let base_ivl = interval.map(|ivl| {
            let u0 = self.base_parameter(ivl.min());
            let u1 = self.base_parameter(ivl.max());
            let (min_u, max_u) = if u0 > u1 { (u1, u0) } else { (u0, u1) };
            Extent1d::from_min_max(min_u - EFF_ZERO, max_u + EFF_ZERO)
        });
        let (base_knots, base_mults) = base.knots(k, base_ivl.as_ref())?;
        let (knots, mults) = base_knots
            .into_iter()
            .rev()
            .zip(base_mults.into_iter().rev())
            .filter_map(|(u, m)| {
                let t = self.base_parameter(u);
                interval
                    .is_none_or(|ivl| ivl.contains_value(t, 0.0))
                    .then_some((t, m))
            })
            .unzip();
        Ok((knots, mults))
    }

    /// The base curve's natural knot count (`GetNumberNaturalKnots`).
    ///
    /// # Errors
    ///
    /// Those of the base curve.
    fn number_natural_knots(&self, k: &Kernel) -> Result<usize> {
        self.base()?.number_natural_knots(k)
    }

    /// The base curve's continuities (`CalculateContinuities`).
    ///
    /// # Errors
    ///
    /// Those of the base curve.
    fn calculate_continuities(
        &self,
        k: &Kernel,
        angle_tol: f64,
    ) -> Result<(ContinuityType, Vec<ContinuityType>)> {
        self.base()?.calculate_continuities(k, angle_tol)
    }
}
