// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::railed` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::geom::geom_utility::p2::segment_segment_closest_point;
use solidcore::geom::tol::USE_DEFAULT;
use solidcore::sweep::loft_rails::{
    arc_nurbs as kernel_arc_nurbs, loft_rails as kernel_loft_rails,
    loft_rails_space as kernel_loft_rails_space, polyline, RailLoftOptions,
    RailSection as KernelSection, SpaceRailSection as KernelSpaceSection, DEFAULT_MAX_WIRES,
};
use solidcore::sweep::section_blend::{section_blend_surface, EndOrder, SectionFrame};
use solidcore::sweep::stations::RailFit as KernelRailFit;
use solidcore::topology::brep::p3::new_brep;
use solidcore::Vec3;

use super::{making, parse, Curve};
use crate::body::{finish_closed, Body, Expect};
use crate::error::status;
use crate::{Error, Result};
pub use solidcore::sweep::loft_rails::Tolerance;
