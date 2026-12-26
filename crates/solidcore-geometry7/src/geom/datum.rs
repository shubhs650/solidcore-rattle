// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::datum` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::datum::*;
pub(crate) use ::solidcore_geom::geom::datum::*;
pub(crate) use ::solidcore_geometry4::geom::datum::*;
pub(crate) use ::solidcore_geometry5::geom::datum::*;

pub(crate) use crate::error::datum::DatumFailure;
use crate::geom::tol::{context_zone_tol_3d, model_size_estimate, SmallTopoType};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;

pub(crate) mod curve {
    pub(crate) use ::solidcore_geom::geom::datum::curve::*;
    pub(crate) use ::solidcore_geometry5::geom::datum::curve::*;
}
pub(crate) mod surface {
    pub(crate) use ::solidcore_geom::geom::datum::surface::*;
    pub(crate) use ::solidcore_geometry4::geom::datum::surface::*;
}

/// Methods of [`Tolerances`] that need more than its own crate has.
pub trait TolerancesInGeometry7: Sized {
    #[must_use]
    fn of_model(k: &Kernel) -> Self;
}

impl TolerancesInGeometry7 for Tolerances {
    /// The model's: its zone tolerance ([`context_zone_tol_3d`]) and its size estimate
    /// ([`model_size_estimate`]).
    #[must_use]
    fn of_model(k: &Kernel) -> Self {
        Self {
            linear: context_zone_tol_3d(k, None, SmallTopoType::NormalSize),
            reach: model_size_estimate(k),
        }
    }
}

// ---- the free constructions ------------------------------------------------------------

use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::geom_utility::p1;
use crate::math::det;
