// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::tol` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::tol::*;
pub(crate) use ::solidcore_geom::geom::tol::*;
pub(crate) use ::solidcore_geometry6::geom::tol::*;
use crate::methods::*;

use crate::math::det;
use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::Curve;
use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::{Kernel, Tolerances};
use crate::math::{
    max2, max3, max4, min2, rad_to_deg, Vec3, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_RAD, EFF_ZERO_SQ,
    EFF_ZERO_SQRT, PI,
};
use crate::nurbs::math::gamma;
use crate::surface::volume::Volume;
use crate::topology::{Brep, EdgeId, FaceId, VertexId};

/// `SmTol::MapTo1d(SmTol3d&, double, const SmCurve&)`: [`map_to_1d`] at the first
/// derivative of `curve` at `param` (`Evaluate(param, 1, TRUE, ..)`, its status ignored
/// upstream) and the curve's natural interval. `tol` is the value of an `SmTol3d`.
///
/// # Errors
///
/// Those of the curve evaluation (upstream ignores its status and then reads the unset
/// derivative; [`SolidError::Unported`] always propagates).
pub fn map_to_1d_on_curve(k: &Kernel, tol: f64, param: f64, curve: &Curve) -> Result<f64> {
    // evaluate CurvePt
    let pd = curve.evaluate(k, param, 1, true, true)?;
    let deriv = pd.get(1).copied().ok_or(SolidError::InvalidInput {
        operation: "geom::tol::map_to_1d_on_curve",
        reason: "no first derivative",
    })?;

    // pass the call along
    Ok(map_to_1d(tol, deriv, &curve.natural_interval()))
}

/// `SmTol::GetScaledZero(const SmCurve&)`: the binary scaled zero of the curve's mid
/// point and its approximate length (3 samples) over its natural interval.
///
/// # Errors
///
/// Those of `ApproximateLength` and `EvaluatePoint` (upstream ignores the point's
/// status and then reads an unset point; [`SolidError::Unported`] always propagates).
pub fn scaled_zero_of_curve(k: &Kernel, curve: &Curve) -> Result<f64> {
    let ivl = curve.natural_interval();
    let length = curve.approximate_length(k, &ivl, 3, false)?.0;
    let pnt = curve.evaluate_point(k, ivl.evaluate(0.5))?;
    Ok(scaled_zero2(&pnt, &length))
}
