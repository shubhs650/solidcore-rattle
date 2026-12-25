// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::topology_solver::projected_bound` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_section::certificate::{knot_cuts, nurbs_partials_over_piece};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::Vec2;
use crate::math::Vec3;

use super::projected_metric::{norm_squared, projected};

/// The whole-domain proof is independent of the returned point's arithmetic.
pub use super::projected_residual::maximum_is_bounded;
