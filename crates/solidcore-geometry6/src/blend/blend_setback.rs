// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_setback` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry4::blend::blend_setback::*;
pub(crate) use ::solidcore_geometry5::blend::blend_setback::*;
 // the fork's NaN-safe tests

use crate::error::blend::{BlendFailure, CornerInput, CornerStep, EaseStop};
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::surface::surface::assert_valid::grid_has_non_monotonic_points_to_rounding;
use crate::surface::surface::{Surface, SurfaceKind};
pub(crate) mod qp {
    pub(crate) use ::solidcore_geometry4::blend::blend_setback::qp::*;
    pub(crate) use ::solidcore_geometry5::blend::blend_setback::qp::*;
}

/// `SmBlendSetback::Round`: a round at the corner, ending at its setback. The round must
/// meet its faces to the fill's order at the faces at its end section (a G1 round eased first
/// for a fill G2 to the faces).
#[derive(Debug, Clone, Copy)]
pub struct Round<'a> {
    /// Its surface, one Bezier span across its rails, any along them (`m_pSurface`, a
    /// `const SmBSplineSurface *`): a B-spline, or an analytic surface or procedural blend
    /// upstream derives from it, which evaluates as its own kind.
    pub surface: &'a Surface,
    /// Its rails' direction (`m_eAlong`).
    pub along: SurfParamType,
    /// The rail parameter of its end section (`m_dEnd`).
    pub end: f64,
    /// Whether the corner lies at rail parameters above `end`, the round below
    /// (`m_bCornerAbove`).
    pub corner_above: bool,
}
