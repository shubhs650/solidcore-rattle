// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::volume::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry4::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry5::surface::volume::p1::*;
pub(crate) use ::solidcore_geometry6::surface::volume::p1::*;
use crate::methods::*;

use crate::curve::crv_in_volume::CrvInVolume;
use crate::curve::curve::p2::Curve;
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::AttributeStore;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::Context;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::vol_directional_derivs;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::transform::{Transform, MAX_DERIV as GW_MAX_DERIV};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQ};
use crate::surface::b_spline_volume::{BSplineVolume, VolumeParam};
use crate::surface::bend_volume::BendVolume;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry, MAX_GEOMETRY_NESTING};
use crate::surface::twist_volume::TwistVolume;
use crate::surface::unbend_volume::UnbendVolume;

pub(crate) use crate::geom::assert_array::labels::{
    BEND_VOLUME_TYPE, B_SPLINE_VOLUME_TYPE, TRANSFORM_TYPE, TWIST_VOLUME_TYPE, UNBEND_VOLUME_TYPE,
    VOLUME_TYPE,
};

/// Methods of [`Volume`] that need more than its own crate has.
pub trait VolumeInGeometry8: Sized {
    fn has_discontinuities_simple(
        &self,
        k: &Kernel,
        disconts: Option<&mut Discontinuities3d>,
        calc_geometric: bool,
    ) -> Result<bool>;
}

impl VolumeInGeometry8 for Volume {
    /// Whether the simple map has internal discontinuities
    /// (`HasDiscontinuitiesSimple`, virtual): never for the base class and
    /// transforms, which reset `disconts` to "none"; a B-spline volume reports its
    /// knot planes ([`BSplineVolume::has_discontinuities_simple`]).
    /// `calc_geometric` is `bCalcGeometric` (upstream default `TRUE`; only the
    /// B-spline override reads it).
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from the B-spline override's callees.
    fn has_discontinuities_simple(
        &self,
        k: &Kernel,
        disconts: Option<&mut Discontinuities3d>,
        calc_geometric: bool,
    ) -> Result<bool> {
        match &self.kind {
            VolumeKind::Transform(t) => Ok(t.has_discontinuities_simple(disconts)),
            VolumeKind::BSpline(b) => b.has_discontinuities_simple(k, disconts, calc_geometric),
            VolumeKind::Base
            | VolumeKind::Bend(_)
            | VolumeKind::Unbend(_)
            | VolumeKind::Twist(_) => {
                // set output to be unbounded and continuous
                if let Some(d) = disconts {
                    d.init();
                }
                Ok(false)
            }
        }
    }
}
