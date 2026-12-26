// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::offset` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::procedural_blend::offset::*;

use super::exact::ExactRound;
use super::{BlendDefinitionInput, ProceduralBlend};
use crate::blend::fillet_section::section::GnSectionFsg;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::implicit::canal_of_radius;
use crate::surface::surface::{Surface, SurfaceKind};

/// The offset of a round by its definition.
#[derive(Debug)]
pub enum BlendOffset {
    /// The round of the moved radius on the offset supports.
    Round(Box<Surface>),
    /// The round collapses onto its spine (its radius moved to zero or past it).
    Collapsed,
}
