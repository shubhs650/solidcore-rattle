// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::curve::*;
pub use ::solidcore_geom::curve::*;
pub use ::solidcore_geometry1::curve::*;
pub use ::solidcore_geometry2::curve::*;
pub use ::solidcore_geometry3::curve::*;
pub use ::solidcore_geometry4::curve::*;
pub use ::solidcore_geometry5::curve::*;
pub use ::solidcore_geometry6::curve::*;
pub use ::solidcore_geometry7::curve::*;
pub use ::solidcore_geometry8::curve::*;
pub use ::solidcore_geometry9::curve::*;
pub use ::solidcore_geometry10::curve::*;

pub mod arc;
pub mod arc_length_enclosure {
    pub use ::solidcore_geometry5::curve::arc_length_enclosure::*;
    pub use ::solidcore_geometry9::curve::arc_length_enclosure::*;
}
pub mod arc_of;
pub mod blend;
pub mod composite_curve;
pub mod conic;
pub mod conic_projection;
pub mod contact;
pub mod crv_in_volume;
pub mod crv_on_surf;
#[allow(clippy::module_inception)]
pub mod curve;
pub mod curve_cache;
pub mod ellipse;
pub mod fit_projection;
pub mod from_parameters;
pub mod geodesic_offset;
pub mod hermite_curve;
pub mod hyperbola;
pub mod iso_curve;
pub mod length_bound;
pub mod line;
pub mod native_affine;
pub mod offset_curve;
pub mod parabola;
pub mod path;
pub mod plane_of;
pub mod projected_curve;
pub mod proximity;
pub mod spline_projection;
pub mod step_edge;
pub mod stretch;
pub mod tangent_field;

use crate::error::{Result, SolidError};
