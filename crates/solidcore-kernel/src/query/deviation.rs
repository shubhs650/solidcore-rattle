// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::deviation` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep2::query::deviation::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::query::QueryFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::ZONE_TOL_3D;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;

#[cfg(test)]
pub mod tests;
