// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::network` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::network::*;
pub(crate) use ::solidcore_geometry5::nurbs::network::*;
pub(crate) use ::solidcore_geometry7::nurbs::network::*;

use crate::error::nurbs::NurbsFailure;
use crate::error::{Result, SolidError};
use crate::geom::certified::above;
use crate::geom::spline_space::{
    contract, embed, tensor_fit, Cond, Interpolant, Linear, Monotone, Space, MAX_END_FACTOR,
};
use crate::kernel::Kernel;
use crate::math::{clamp_to, det, Vec3, EFF_ZERO_PARAM};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, CPoint};
use crate::nurbs::srf_basic::Surface;
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::offset::construction::bernstein::{
    cross_bounded, deriv_u3_bounded, deriv_v3_bounded, dot_bounded, Bernstein2, Binomials, Bounded,
    Bounded3,
};
use crate::query::api_queries::point_distance;

pub mod sources;
