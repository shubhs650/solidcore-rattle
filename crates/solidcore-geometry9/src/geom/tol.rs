// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::tol` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::tol::*;
pub(crate) use ::solidcore_geom::geom::tol::*;
pub(crate) use ::solidcore_geometry6::geom::tol::*;
pub(crate) use ::solidcore_geometry8::geom::tol::*;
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

/// `SmTol::IsDegenerate(const SmCurve*, SmExtent1d, SmXSectTol3d*)`: the curve over
/// `interval` is shorter than the intersection tolerance (`override_xsect_tol`, else
/// twice-zone from [`zone_tol_3d_of_curve`]). A missing curve is degenerate.
///
/// # Errors
///
/// Those of [`zone_tol_3d_of_curve`] and [`Curve::is_degenerate`].
pub fn is_degenerate_curve(
    k: &Kernel,
    curve: Option<&Curve>,
    interval: &Extent1d,
    override_xsect_tol: Option<f64>,
) -> Result<bool> {
    let Some(curve) = curve else {
        return Ok(true);
    };
    let zone = zone_tol_3d_of_curve(k, curve)?;
    let xsect = override_xsect_tol.unwrap_or_else(|| xsect_tol_3d_from_zones(k, zone, zone));
    curve.is_degenerate(k, xsect, Some(interval))
}
