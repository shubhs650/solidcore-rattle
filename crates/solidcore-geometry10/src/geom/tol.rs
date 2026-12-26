// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::tol` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::tol::*;
pub(crate) use ::solidcore_geom::geom::tol::*;
pub(crate) use ::solidcore_geometry6::geom::tol::*;
pub(crate) use ::solidcore_geometry8::geom::tol::*;
pub(crate) use ::solidcore_geometry9::geom::tol::*;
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

/// `SmTol::GetScaledZero(const SmVolume&)`: `100 * SM_EFF_ZERO` for an unbounded
/// parameter domain; for a bounded one the scaled zero of the out-space bounding box
/// of the domain (`EvaluateBoundingBox`, status ignored: on a failure the box holds
/// whatever was written before it, possibly nothing, as upstream).
///
/// The bounded branch is compared on unit-weight trilinear B-spline volumes in
/// the `geom.tol` difftest unit. Those fixtures do not cover higher-degree or
/// rational volumes.
/// # Errors
///
/// [`SolidError::Unported`] from the volume; the undefined cases of
/// `EvaluateBoundingBox` ([`SolidError::Unsupported`]).
pub fn scaled_zero_of_volume(k: &Kernel, volume: &Volume) -> Result<f64> {
    let param_domain = volume.natural_param_domain()?;
    if param_domain.is_bounded() {
        let mut out_box = Extent3d::new();
        let r = volume.evaluate_bounding_box(
            k,
            &param_domain,
            None,
            Some(&mut out_box),
            None,
            None,
            None,
            true,
        );
        crate::surface::volume::p2::ignore_read(r)?;
        return Ok(out_box.scaled_zero());
    }
    Ok(tol3d(100.0 * EFF_ZERO))
}
