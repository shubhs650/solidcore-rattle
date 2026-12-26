// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::srf_in_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry5::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry6::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry8::surface::srf_in_volume::*;
pub(crate) use ::solidcore_geometry9::surface::srf_in_volume::*;
use crate::methods::*;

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
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::{
    check_geometry_nesting, is_kind_of as surface_is_kind_of, NestedGeometry, Surface, SurfaceKind,
    B_SPLINE_SURFACE_TYPE, MAX_GEOMETRY_NESTING, SRF_IN_VOLUME_TYPE,
};
use crate::surface::volume::p1::{
    lift_first_derivative_srf, lift_second_derivative_srf, lift_third_derivative_srf,
};
use crate::surface::volume::{EvalOptions, Volume, VolumeKind};
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};
use crate::topology::geometry_write::write_surface_at;

/// Methods of [`SrfInVolume`] that need more than its own crate has.
pub trait SrfInVolumeInGeometry10: Sized {
    fn reverse(&mut self, k: &Kernel, param: SurfParamType) -> Result<()>;
}

impl SrfInVolumeInGeometry10 for SrfInVolume {
    /// Reverses the base surface's parameterisation in `param`'s direction
    /// (`Reverse`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when this object does not own the surface; those of the base
    /// surface's `Reverse`.
    fn reverse(&mut self, k: &Kernel, param: SurfParamType) -> Result<()> {
        // check input - Can not Reverse an unowned surface
        self.require_owned_surface()?;
        self.surface.reverse(k, param)
    }
}
