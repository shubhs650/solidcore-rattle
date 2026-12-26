// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::datum` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::datum::*;
pub(crate) use ::solidcore_geom::geom::datum::*;
pub(crate) use ::solidcore_geometry4::geom::datum::*;

pub(crate) use crate::error::datum::DatumFailure;
use crate::geom::tol::SmallTopoType;
use crate::geom::vector3d::{Point3, Vec3};

pub mod curve;
pub(crate) mod surface {
    pub(crate) use ::solidcore_geom::geom::datum::surface::*;
    pub(crate) use ::solidcore_geometry4::geom::datum::surface::*;
}

// ---- the free constructions ------------------------------------------------------------

use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::geom_utility::p1;
use crate::math::det;
