// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `mass::integrator` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::mass::integrator::*;
pub(crate) use ::solidcore_geometry6::mass::integrator::*;
pub(crate) use ::solidcore_brep1::mass::integrator::*;
pub(crate) use ::solidcore_brep2::mass::integrator::*;
pub(crate) use ::solidcore_brep3::mass::integrator::*;
pub(crate) use ::solidcore_brep4::mass::integrator::*;

use crate::error::mass::MassFailure;
use crate::geom::tol::are_same;
use crate::math::det;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ};
use crate::{Kernel, Result, SolidError};

// Precise geometric and mass properties built on the integrator (documented by its
// inner docs, whose links resolve in the module itself).
pub mod properties;
