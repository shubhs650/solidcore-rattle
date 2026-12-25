// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry5::curve::*;

pub mod composite_curve;
pub mod contact;
pub mod crv_in_volume;
pub mod crv_on_surf;
#[allow(clippy::module_inception)]
pub mod curve;
pub mod curve_cache;
pub mod ellipse;
pub mod from_parameters;
pub mod hyperbola;
pub mod iso_curve;
pub mod line;
pub mod native_affine;
pub mod offset_curve;
pub mod projected_curve;
pub mod proximity;
pub mod tangent_field;

use crate::error::{Result, SolidError};
