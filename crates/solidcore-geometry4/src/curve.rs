// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::curve::*;
pub(crate) use ::solidcore_geom::curve::*;
pub(crate) use ::solidcore_geometry1::curve::*;
pub(crate) use ::solidcore_geometry2::curve::*;
pub(crate) use ::solidcore_geometry3::curve::*;

pub mod arc;
pub mod composite_curve;
pub mod contact;
pub mod crv_in_volume;
pub mod crv_on_surf;
#[allow(clippy::module_inception)]
pub mod curve;
pub mod curve_cache;
pub mod ellipse;
pub mod fit_projection;
pub mod iso_curve;
pub mod joint_copies;
pub mod length_bound;
pub mod native_affine;
pub mod offset_curve;
pub mod plane_of;
pub mod projected_curve;
pub mod proximity;
pub mod tangent_field;

use crate::error::{Result, SolidError};
