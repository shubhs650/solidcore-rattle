// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::b_spline_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::b_spline_volume::*;
pub(crate) use ::solidcore_geometry5::surface::b_spline_volume::*;

use crate::curve::curve::p2::Curve;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::transform::Transform;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ};
use crate::nurbs::knots::KnotVector;
use crate::nurbs::math::CPoint;
use crate::nurbs::nurbs_crv::{fixup_knot_vector, get_knots};
use crate::nurbs::spiral::Volume as NurbVolume;
use crate::surface::volume::p1::EvalOptions;
#[cfg(doc)]
use crate::surface::volume::VolumeKind;

/// Methods of [`BSplineVolume`] that need more than its own crate has.
pub trait BSplineVolumeInGeometry6: Sized {
    fn evaluate_iso_parametric_curve_simple(
        &self,
        constant_params: VolumeParams,
        iso_param1: f64,
        iso_param2: f64,
        tol3d: f64,
        param_domain: Option<&Extent3d>,
    ) -> Result<Curve>;
}

impl BSplineVolumeInGeometry6 for BSplineVolume {
    /// The projection-space iso-parametric curve with the two parameters of
    /// `constant_params` fixed (`EvaluateIsoParametricCurveSimple`): `SM_ERR` in
    /// upstream's build.
    ///
    /// # Errors
    ///
    /// Always `SM_ERR`.
    fn evaluate_iso_parametric_curve_simple(
        &self,
        constant_params: VolumeParams,
        iso_param1: f64,
        iso_param2: f64,
        tol3d: f64,
        param_domain: Option<&Extent3d>,
    ) -> Result<Curve> {
        let _ = (constant_params, iso_param1, iso_param2, tol3d, param_domain);
        Err(SolidError::surface(
            OP_ISO,
            SurfaceFailure::BSplineVolumeUnsupported,
        ))
    }
}
