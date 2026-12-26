// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_wall` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry5::surface::offset_wall::*;
pub use ::solidcore_geometry7::surface::offset_wall::*;
pub use ::solidcore_geometry10::surface::offset_wall::*;

use crate::blend::fillet_section::station::as_b_spline;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::nurbs::srf_tool::p1::{extract_patch, insert_knots};
use crate::offset::construction::sheets::certified_offset;
use crate::surface::bspline_coincide::{
    certify_nurbs_full_coincidence_map, certify_nurbs_within_tolerance,
};
use crate::surface::face_evaluation as fe;
use crate::surface::face_surface::FaceSurface;
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_definition::OffsetDefinition;
use crate::surface::procedural_blend::BlendRef;
use crate::surface::surface::{Surface, SurfaceKind};

#[cfg(test)]
#[path = "offset_wall_tests.rs"]
pub mod tests;
