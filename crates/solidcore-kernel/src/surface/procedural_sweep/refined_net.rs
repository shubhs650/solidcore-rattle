// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::refined_net` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::surface::procedural_sweep::refined_net::*;
pub use ::solidcore_geometry4::surface::procedural_sweep::refined_net::*;
pub use ::solidcore_geometry6::surface::procedural_sweep::refined_net::*;

use super::{atan_ivl, lift_error_bound, ProceduralSweep, ScrewAxialLift};
use crate::blend::fillet_section::interval::box3::{
    add, boxed, cross, dot, norm, scale, subtract, Box3,
};
use crate::blend::fillet_section::interval::{sin_cos_certified, tan_certified, Ivl};
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::CPoint;
use crate::nurbs::srf_basic::Surface as Nurbs;
use std::f64::consts::TAU;

pub mod cubic;
