// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::curve::*;
pub(crate) use ::solidcore_geom::curve::*;
pub(crate) use ::solidcore_geometry1::curve::*;
pub(crate) use ::solidcore_geometry2::curve::*;
pub(crate) use ::solidcore_geometry3::curve::*;
pub(crate) use ::solidcore_geometry4::curve::*;

pub mod arc_length_enclosure;
pub mod blend;
pub mod crv_in_volume;
#[allow(clippy::module_inception)]
pub mod curve;
pub(crate) mod curve_cache {
    pub(crate) use ::solidcore_geom::curve::curve_cache::*;
    pub(crate) use ::solidcore_geometry4::curve::curve_cache::*;
}
pub(crate) mod fit_projection {
    pub(crate) use ::solidcore_base::curve::fit_projection::*;
    pub(crate) use ::solidcore_geometry4::curve::fit_projection::*;
}
pub mod from_parameters;
pub mod geodesic_offset;
pub(crate) mod length_bound {
    pub(crate) use ::solidcore_geometry2::curve::length_bound::*;
    pub(crate) use ::solidcore_geometry4::curve::length_bound::*;
}
pub mod path;
pub mod proximity;
pub mod step_edge;

use crate::error::{Result, SolidError};
