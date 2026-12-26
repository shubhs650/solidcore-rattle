// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::srf_in_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::srf_in_volume::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::determinate_4x4;
use crate::geom::object::NotifyOperation;
use crate::geom::tol::is_zero;
use crate::geom::transform::Transform;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::is_kind_of as surface_is_kind_of;
use crate::surface::surface::p2::B_SPLINE_SURFACE_TYPE;
use crate::surface::surface::p2::MAX_GEOMETRY_NESTING;
use crate::surface::surface::p2::SRF_IN_VOLUME_TYPE;
use crate::surface::volume::p1::{
    lift_first_derivative_srf, lift_second_derivative_srf, lift_third_derivative_srf,
};
use crate::surface::volume::{EvalOptions, Volume, VolumeKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

/// A copy of `volume` by its virtual `Copy`; when that fails (upstream ignores the
/// status and keeps the shared volume) the volume itself, cloned.
pub fn copy_volume(volume: &Volume) -> Result<Volume> {
    Ok(ignored(volume.copy(false))?.unwrap_or_else(|| volume.clone()))
}
