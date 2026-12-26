// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::crv_in_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::crv_in_volume::*;

use crate::curve::curve::p2::at;
use crate::curve::curve::p2::is_kind_of as curve_is_kind_of;
use crate::curve::curve::p2::KnotsWithStatus;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::p2::CRV_IN_VOLUME_TYPE;
use crate::error::curve::{CurveEdit, CurveFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{max2, BIG_DOUBLE, BOUNDED_INFINITE_PARAM, EFF_ZERO};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::surface::srf_in_volume::transform_axis2_placement;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::volume::p1::{
    lift_first_derivative, lift_second_derivative, lift_third_derivative,
};
use crate::surface::volume::{EvalOptions, Volume, VolumeKind};
use crate::topology::database_io::{DatabaseReader, FileType};

// ---- back-edges ----------------------------------------------------------------------

/// `SmVolume::EvaluatePoint` (with compounding).
pub fn volume_evaluate_point(volume: &Volume, point: Point3) -> Result<Point3> {
    volume.evaluate_point(point, true)
}

/// `SmVolume::ReadFromDB` of a volume of type `volume_type`.
pub fn volume_read_from_db(volume_type: i64, db: &mut DatabaseReader, version: u64) -> Result<Volume> {
    Volume::read_from_db(volume_type, db, version)
}
