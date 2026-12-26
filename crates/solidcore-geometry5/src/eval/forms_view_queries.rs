// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::forms_view_queries` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::eval::forms_view_queries::*;
pub(crate) use ::solidcore_geometry1::eval::forms_view_queries::*;
pub(crate) use ::solidcore_geometry2::eval::forms_view_queries::*;
pub(crate) use ::solidcore_geometry3::eval::forms_view_queries::*;

/// Exact trimmed native-face region queries.
pub mod native_face;

use super::vec::VecExt;
use crate::math::det;
use crate::Vec3;

/// The watertight ray-triangle frame moved to `cad_geom::ray_frame`; this path keeps it.
pub(crate) use cad_geom::ray_frame::RayFrame;
