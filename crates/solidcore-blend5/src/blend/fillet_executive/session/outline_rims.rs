// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::outline_rims` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::FilletObject;
use super::SolverObject;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_outline::outline_supports;
use crate::blend::fillet_solver::p1::{
    FilletSurfaceGenerator, FilletSurfaceGeneratorType, OffsetSurfaceSlot,
};
use crate::blend::fillet_solver::p5::is_concave_edge;
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::surface::offset_surface::SS_UNKNOWN;
use crate::topology::edgeuse::p1 as eu1;

pub const OP: &str = "blend::fillet_executive::session::outline_rims";
