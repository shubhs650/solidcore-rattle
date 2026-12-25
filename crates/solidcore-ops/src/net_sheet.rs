// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `net_sheet` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops2::net_sheet::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::geom::assert_array::labels::{DEGENERATE_FACES, INTERNAL_POLES};
use solidcore::kernel::Kernel;
use solidcore::math::{EFF_ZERO_DEG, EFF_ZERO_PARAM};
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::knots::clamped_uniform;
use solidcore::nurbs::nurbs_crv::knots_fixup_would_move;
use solidcore::surface::surface::p1::DEGENERATE_TOL_3D;
use solidcore::surface::surface::Surface as KernelSurface;
use solidcore::topology::brep::{Finding, KinkedValidity};
use solidcore::topology::Brep;
use solidcore_nurbs::net::{record_spline, split_knots, tensor_net, NetFault, SpacingFault};
use solidcore_record::brep::{Brep as Record, Curve2, Loop, Surface};

use crate::body::Body;
use crate::session::run;
use crate::surface::sheet_starting;
use crate::surface_cvs::{kernel_surface, untrimmed, RecordNet};
use crate::sweep::coord_ok;
use crate::Error;

#[cfg(test)]
#[path = "net_sheet_tests.rs"]
pub mod tests;
