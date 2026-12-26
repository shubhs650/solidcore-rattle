// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::face_surface` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry5::surface::face_surface::*;
pub use ::solidcore_geometry7::surface::face_surface::*;
pub use ::solidcore_geometry10::surface::face_surface::*;

use crate::error::{Result, SolidError};
use crate::eval::form;
use crate::eval::sphere;
use crate::eval::Curve as RecordCurve;
use crate::eval::Surface as Record;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::surface::ball_patch::BallPatch;
use crate::surface::from_parameters::{from_parameters, square_plane_axis};
use crate::surface::implicit::{AnalyticSupport, SupportKind};
use crate::surface::surface::{Surface, SurfaceKind};

#[cfg(test)]
pub mod tests;
