// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::api_curves` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::primitive::api_curves::*;
pub(crate) use ::solidcore_geometry5::primitive::api_curves::*;
use crate::methods::*;

use crate::math::det;
use core::f64::consts::TAU;

use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{ignore_status, Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::zone_tol_3d_of_curve;
use crate::geom::vector3d::{is_valid_double, Point3, Vec3};
use crate::kernel::Kernel;
use crate::limits::try_reserve_total;
use crate::math::{BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BSplineCurveForm, CanonicalData, KnotType, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::HelixSpec;
use crate::nurbs::crv_fit::p1::ParamMethod;

/// Upstream `SmStatus` value `SM_ERR_NOT_WITHIN_TOLERANCE`, the comparison status of
/// [`PrimitiveFailure::HelixDeviates`].
pub(crate) use crate::error::SM_ERR_NOT_WITHIN_TOLERANCE;

/// The analytic circle of `radius` about `center` in the XY plane
/// (`SmApiCreateCircle`, `SmCircle` overload).
///
/// # Errors
///
/// `InvalidInput` when `SmApiCircleInputsValid` rejects the input; those of
/// [`Ellipse::create_canonical_circle`].
pub fn create_analytic_circle(k: &Kernel, center: Point3, radius: f64) -> Result<Ellipse> {
    if !circle_inputs_valid(center, radius) {
        return Err(SolidError::invalid_input(
            OP_ANALYTIC_CIRCLE,
            "invalid circle",
        ));
    }

    let frame = xy_frame(center);
    Ellipse::create_canonical_circle(k, &frame, radius, None, None)
}

/// The analytic ellipse about `origin` in the XY plane with `radius1` along X and
/// `radius2` along Y (`SmApiCreateEllipse`).
///
/// # Errors
///
/// `InvalidInput` when `SmApiConicInputsValid` rejects the input; those of
/// [`Ellipse::create_canonical`].
pub fn create_ellipse(k: &Kernel, origin: Point3, radius1: f64, radius2: f64) -> Result<Ellipse> {
    if !conic_inputs_valid(origin, radius1, radius2) {
        return Err(SolidError::invalid_input(OP_ELLIPSE, "invalid ellipse"));
    }

    let frame = xy_frame(origin);
    Ellipse::create_canonical(k, &frame, radius1, radius2, None, None)
}

/// Removes the knots of a curve's NURB that can go within its approximation tolerance,
/// keeping no end derivatives (`SmApiRemoveCurveKnots`, through
/// [`BSplineCurve::remove_knots`]); a curve that is not an `SmBSplineCurve` upstream is
/// left as it is.
///
/// # Errors
///
/// `SM_ERR` when the curve has (and gets) no NURB or the removal fails; those of the
/// tolerance ([`zone_tol_3d_of_curve`]) and of making the NURB.
pub fn remove_curve_knots(k: &Kernel, curve: &mut Curve) -> Result<()> {
    // double dTol = SmTol::GetApproxTol3d(pCurve);
    let tol = match curve.owner_zone_tol_3d() {
        Some(zone_tol_3d) => 0.5 * zone_tol_3d,
        None => 0.5 * zone_tol_3d_of_curve(k, curve)?,
    };
    let owner = curve.owner();
    // GetOrCreateGwNurbPointer: the virtual MakeNurb when there is no NURB (status
    // ignored)
    let base = match curve.kind_mut() {
        CurveKind::BSpline(c) => c,
        CurveKind::Line(l) => {
            if l.base().nurb.is_none() {
                ignore_status(l.make_nurb_owned(owner))?;
            }
            l.base_mut()
        }
        CurveKind::Ellipse(e) => {
            if e.base().nurb.is_none() {
                ignore_status(e.make_nurb_owned(k, owner))?;
            }
            e.base_mut()
        }
        CurveKind::Hyperbola(h) => {
            if h.base().nurb.is_none() {
                ignore_status(h.make_nurb(owner))?;
            }
            h.base_mut()
        }
        CurveKind::Parabola(p) => {
            if p.base().nurb.is_none() {
                ignore_status(p.make_nurb(owner))?;
            }
            p.base_mut()
        }
        // not an SmBSplineCurve: SM_SUCCESS
        _ => return Ok(()),
    };
    base.remove_knots(tol, false, 0)
}
