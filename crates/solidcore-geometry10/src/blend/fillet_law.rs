// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_law` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::blend::fillet_law::*;
pub(crate) use ::solidcore_geometry5::blend::fillet_law::*;
pub(crate) use ::solidcore_geometry7::blend::fillet_law::*;
pub(crate) use ::solidcore_geometry9::blend::fillet_law::*;

use crate::blend::round_room;
use crate::blend::round_room::RoundRefusal;
use crate::error::blend::trace::defect;
use crate::error::blend::BlendFailure;
use crate::error::{Failure, SM_ERR_NULL_POINTER};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::object;
use crate::geom::vector3d::Point3;
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_fit::p1::ParamMethod;

pub mod arc_length;
pub(crate) mod radii {
    pub(crate) use ::solidcore_geometry3::blend::fillet_law::radii::*;
    pub(crate) use ::solidcore_geometry5::blend::fillet_law::radii::*;
    pub(crate) use ::solidcore_geometry7::blend::fillet_law::radii::*;
    pub(crate) use ::solidcore_geometry9::blend::fillet_law::radii::*;
}

pub(crate) use arc_length::ArcLengthMap;
