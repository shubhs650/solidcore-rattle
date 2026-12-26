// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::form_fill` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::geom::form_fill::*;
pub(crate) use ::solidcore_geom::geom::form_fill::*;
pub(crate) use ::solidcore_geometry3::geom::form_fill::*;
pub(crate) use ::solidcore_geometry5::geom::form_fill::*;
use crate::error::nurbs::NurbsFailure;
use crate::{Result, SolidError, Vec3};

pub(crate) mod basis {
    pub(crate) use ::solidcore_base::geom::form_fill::basis::*;
    pub(crate) use ::solidcore_geom::geom::form_fill::basis::*;
}
pub(crate) mod linkage {
    pub(crate) use ::solidcore_base::geom::form_fill::linkage::*;
    pub(crate) use ::solidcore_geom::geom::form_fill::linkage::*;
    pub(crate) use ::solidcore_geometry5::geom::form_fill::linkage::*;
}
pub mod quad_cap;
pub(crate) mod regularity {
    pub(crate) use ::solidcore_geom::geom::form_fill::regularity::*;
    pub(crate) use ::solidcore_geometry3::geom::form_fill::regularity::*;
}

pub(crate) use solidcore_nurbs::form_fill::Refusal;
// the Coons corner join, which quad_cap qualifies its corners with
use solidcore_nurbs::form_fill::{compatible_corner, CORNER_JOIN_MM};
