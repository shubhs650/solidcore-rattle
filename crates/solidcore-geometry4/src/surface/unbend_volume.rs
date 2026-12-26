// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::unbend_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::unbend_volume::*;

use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::are_same;
use crate::geom::tol::is_zero;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::transform::Transform;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{
    max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_RAD, EFF_ZERO_SQ, INFINITE_PARAMETER,
    UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::knots::Side;
use crate::surface::volume::p1::concat_evals;
use crate::surface::volume::p1::is_kind_of as volume_is_kind_of;
use crate::surface::volume::p1::EvalOptions;
use crate::surface::volume::p2::ignore_read;
use crate::topology::database_io::{DatabaseReader, DatabaseWriter, FileType};

/// `lSmpSize` of `MakeExactBSpline1stOutSurface`: the sample grid is
/// `(SMP_SIZE + 1) x (SMP_SIZE + 1)`.
pub const SMP_SIZE: u32 = 5;

/// `lSmpSize` of `MakeExactBSpline1stOutCurve`: the curve is sampled at
/// `CRV_SMP_SIZE + 1` points.
pub const CRV_SMP_SIZE: u32 = 11;

pub(crate) use crate::surface::volume::p1::UNBEND_VOLUME_TYPE;

pub const OP_EVAL: &str = "surface::unbend_volume::UnbendVolume::evaluate";
pub const OP_EVAL_SIMPLE: &str = "surface::unbend_volume::UnbendVolume::evaluate_simple";
pub const OP_BOX: &str = "surface::unbend_volume::UnbendVolume::evaluate_bounding_box_simple";
pub const OP_GLOBAL: &str = "surface::unbend_volume::UnbendVolume::global_point_solve_simple";

/// The highest derivative the unbend evaluations accept (`GW_MAX_DERIV`); the
/// derivatives above the third are zero.
pub const MAX_DERIV: usize = 5;

/// `SmUnbendVolume::IsKindOf`: `SmUnbendVolume_TYPE` or a base class's type.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == UNBEND_VOLUME_TYPE || volume_is_kind_of(t)
}

/// `(n+1)^3` for `n <= MAX_DERIV`.
pub const fn eval_size(n: usize) -> usize {
    (n + 1) * (n + 1) * (n + 1)
}

/// Unitizes in place as `SmVector3d::Unitize`: the unit vector (or `(0, 0, 1)` for a
/// zero vector) and whether it succeeded.
pub fn unitize(v: Vec3) -> (Vec3, bool) {
    match v.unitize() {
        Ok(u) => (u, true),
        Err(_) => (Vec3::Z, false),
    }
}
