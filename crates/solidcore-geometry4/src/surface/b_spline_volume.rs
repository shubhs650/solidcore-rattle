// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::b_spline_volume` has in this crate, besides all that the crates below have under this name.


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

pub const OP_EVAL: &str = "surface::b_spline_volume::BSplineVolume::evaluate_simple";
pub const OP_BOX: &str = "surface::b_spline_volume::BSplineVolume::evaluate_bounding_box_simple";
pub const OP_ISO: &str =
    "surface::b_spline_volume::BSplineVolume::evaluate_iso_parametric_curve_simple";
pub const OP_GUESS: &str = "surface::b_spline_volume::BSplineVolume::inv_evaluate_guess_point_simple";
pub const OP_READ: &str = "surface::b_spline_volume::BSplineVolume::read_from_db";
pub const OP_LOAD: &str = "surface::b_spline_volume::load_nlib_transform";

/// A parameter direction of a volume (`SmVolumeParamType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VolumeParam {
    /// `SM_VP_X_IN`.
    XIn,
    /// `SM_VP_Y_IN`.
    YIn,
    /// `SM_VP_Z_IN`.
    ZIn,
    /// `SM_VP_U`.
    U,
    /// `SM_VP_V`.
    V,
    /// `SM_VP_W`.
    W,
    /// `SM_VP_UNKNOWN`.
    Unknown,
    /// `SM_VP_ALL`.
    All,
    /// `SM_VP_NONE`.
    None,
}

impl VolumeParam {
    /// Every value, in upstream's enum order (`code` = index).
    pub const ALL_VALUES: [Self; 9] = [
        Self::XIn,
        Self::YIn,
        Self::ZIn,
        Self::U,
        Self::V,
        Self::W,
        Self::Unknown,
        Self::All,
        Self::None,
    ];

    /// The value with upstream enum code `code`.
    #[must_use]
    pub fn from_code(code: usize) -> Option<Self> {
        Self::ALL_VALUES.get(code).copied()
    }
}

/// A pair of constant parameters of an iso-parametric volume curve
/// (`SmVolumeParamsType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VolumeParams {
    /// `SM_VPS_XY_IN`: constant `x`, `y` in-space; `z` varies.
    XyIn,
    /// `SM_VPS_XZ_IN`.
    XzIn,
    /// `SM_VPS_YZ_IN`.
    YzIn,
    /// `SM_VPS_UV`: constant `u`, `v`; `w` varies.
    Uv,
    /// `SM_VPS_UW`.
    Uw,
    /// `SM_VPS_VW`.
    Vw,
    /// `SM_VPS_UNKNOWN`.
    Unknown,
    /// `SM_VPS_ALL`.
    All,
    /// `SM_VPS_NONE`.
    None,
}

/// Runs `sm_FixupKnotVector(.., SM_EFF_ZERO_PARAM)` on the three knot vectors.
pub fn fixup_knots(nurb: &mut NurbVolume) {
    // Edit knot values: close knots (knotSpacing<ScaledZero) become same and
    //                   near knots (ScaledZero<KnotSpacing<sTol2d) are seperated by more than sTol2d.
    for dir in 0..3 {
        fixup_knot_vector(nurb.knots_mut(dir), EFF_ZERO_PARAM);
    }
}

/// Equivalence of two NURBS volume records (`AreEqual_gw_VOLUME`): always `false`
/// in upstream's build (`N_VolumesAreEqual` needs `USE_VOLUMES`).
#[must_use]
pub const fn are_equal_nurb_volumes(
    vol1: &NurbVolume,
    vol2: &NurbVolume,
    tol3d: f64,
    tol1d: f64,
) -> bool {
    let _ = (vol1, vol2, tol3d, tol1d);
    false
}

/// `TO_EUCLID` of a control point (divides by `w`; a missing `z` becomes `0`).
pub fn to_euclid(c: CPoint) -> Point3 {
    crate::nurbs::nurbs_crv::to_euclid(c)
}
