// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry6::surface::procedural_blend::*;

pub mod convert;
pub mod offset;

use crate::math::det;
use std::cell::Cell;
use std::sync::Arc;

use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_section::shared_profile::SharedProfile;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use chamfer::{ChamferDefinition, ChamferSize};
use record::{ChamferKindRecord, ChamferRecord, ChamferSizeRecord};

/// Validates a section order and thumbweight for a definition: the chord (0, not the
/// fork's, #2486), the ball's circle (1), or a G^n section (2 to 4) whose thumbweight
/// [`GnSectionFsg::is_valid`] takes.
#[must_use]
pub fn order_is_valid(order: u32, thumbweight: f64) -> bool {
    order <= 1 || GnSectionFsg::is_valid(order as usize, thumbweight)
}
