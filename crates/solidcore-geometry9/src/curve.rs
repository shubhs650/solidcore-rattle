// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::curve::*;
pub(crate) use ::solidcore_geom::curve::*;
pub(crate) use ::solidcore_geometry1::curve::*;
pub(crate) use ::solidcore_geometry2::curve::*;
pub(crate) use ::solidcore_geometry3::curve::*;
pub(crate) use ::solidcore_geometry4::curve::*;
pub(crate) use ::solidcore_geometry5::curve::*;
pub(crate) use ::solidcore_geometry6::curve::*;
pub(crate) use ::solidcore_geometry7::curve::*;
pub(crate) use ::solidcore_geometry8::curve::*;

pub mod arc;
pub mod arc_length_enclosure;
pub(crate) mod blend {
    pub(crate) use ::solidcore_geometry5::curve::blend::*;
    pub(crate) use ::solidcore_geometry7::curve::blend::*;
}
pub mod composite_curve;
pub(crate) mod contact {
    pub(crate) use ::solidcore_geometry4::curve::contact::*;
    pub(crate) use ::solidcore_geometry6::curve::contact::*;
}
pub mod crv_in_volume;
pub mod crv_on_surf;
#[allow(clippy::module_inception)]
pub mod curve;
pub(crate) mod curve_cache {
    pub(crate) use ::solidcore_geom::curve::curve_cache::*;
    pub(crate) use ::solidcore_geometry4::curve::curve_cache::*;
    pub(crate) use ::solidcore_geometry6::curve::curve_cache::*;
    pub(crate) use ::solidcore_geometry8::curve::curve_cache::*;
}
pub mod ellipse;
pub(crate) mod fit_projection {
    pub(crate) use ::solidcore_base::curve::fit_projection::*;
    pub(crate) use ::solidcore_geometry4::curve::fit_projection::*;
}
pub(crate) mod from_parameters {
    pub(crate) use ::solidcore_geometry5::curve::from_parameters::*;
    pub(crate) use ::solidcore_geometry6::curve::from_parameters::*;
    pub(crate) use ::solidcore_geometry7::curve::from_parameters::*;
}
pub mod geodesic_offset;
pub mod hermite_curve;
pub mod hyperbola;
pub mod iso_curve;
pub mod length_bound;
pub mod line;
pub(crate) mod native_affine {
    pub(crate) use ::solidcore_geometry4::curve::native_affine::*;
    pub(crate) use ::solidcore_geometry6::curve::native_affine::*;
}
pub mod offset_curve;
pub mod parabola;
pub mod path;
pub mod projected_curve;
pub mod proximity;
pub(crate) mod step_edge {
    pub(crate) use ::solidcore_geometry5::curve::step_edge::*;
    pub(crate) use ::solidcore_geometry7::curve::step_edge::*;
}
pub mod tangent_field;

use crate::error::{Result, SolidError};
