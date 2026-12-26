// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_setback` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_geometry4::blend::blend_setback::*;
 // the fork's NaN-safe tests

use crate::error::blend::{BlendFailure, CornerInput, CornerStep, EaseStop};
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::surface::surface::assert_valid::grid_has_non_monotonic_points_to_rounding;
pub mod qp;

/// Whether no patch has a control net whose rows or columns turn back: the predicate of
/// `check_brep`'s `SmBSplineSurface` test #5
/// ([`grid_has_non_monotonic_points_to_rounding`]), each patch open both ways.
pub fn nets_never_turn_back(patches: &[BSplineSurface]) -> Result<bool> {
    for patch in patches {
        let net = patch.control_point_net()?;
        if grid_has_non_monotonic_points_to_rounding(&net.points, net.v_count, false, false)? {
            return Ok(false);
        }
    }
    Ok(true)
}
