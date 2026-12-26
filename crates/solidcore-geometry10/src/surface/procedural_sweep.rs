// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::*;
pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::*;
pub(crate) use ::solidcore_geometry4::surface::procedural_sweep::*;
pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_sweep::*;
pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::*;

use crate::math::det;
use std::f64::consts::TAU;

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::recertify::transform_rounding;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::gamma;
use crate::nurbs::srf_adv::p6::SweepTrace;
use crate::surface::procedural_blend::{BlendRef, NetScope};

pub mod cylinder_section;
pub(crate) mod meridian_separator {
    pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::meridian_separator::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::meridian_separator::*;
}
pub mod record;
pub(crate) mod refined_net {
    pub(crate) use ::solidcore_geometry3::surface::procedural_sweep::refined_net::*;
    pub(crate) use ::solidcore_geometry4::surface::procedural_sweep::refined_net::*;
    pub(crate) use ::solidcore_geometry6::surface::procedural_sweep::refined_net::*;
}
pub(crate) mod section_order {
    pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::section_order::*;
    pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::section_order::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::section_order::*;
}

pub(crate) use path::PathMotion;
use screw_offset::ScrewOffsetSection;
