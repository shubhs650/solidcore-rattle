// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::bend_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::bend_volume::*;

use crate::curve::ellipse::EllipseOptions;
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::is_zero;
use crate::geom::tol::scaled_zero2;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::transform::Transform;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{
    is_infinite_param, max2, max4, min2, min4, rad_to_deg, EFF_ZERO, EFF_ZERO_DEG,
    INFINITE_PARAMETER, PI, UNDEF_DOUBLE,
};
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

pub(crate) use crate::surface::volume::p1::BEND_VOLUME_TYPE;

pub const OP_EVAL: &str = "surface::bend_volume::BendVolume::evaluate";
pub const OP_EVAL_SIMPLE: &str = "surface::bend_volume::BendVolume::evaluate_simple";
pub const OP_TRIM: &str = "surface::bend_volume::BendVolume::trim_param_bounding_box_simple";

/// The highest derivative the bend evaluations accept.
pub const MAX_DERIV: usize = 3;

/// `SmBendVolume::IsKindOf`: `SmBendVolume_TYPE` or a base class's type.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == BEND_VOLUME_TYPE || volume_is_kind_of(t)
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

/// `SM_IS_CONTAINED(c, a, b)`: `c` inside the closed interval between `a` and `b`
/// (either order), widened by `SmTol::GetScaledZero(a, b)`.
pub fn is_contained(c: f64, a: f64, b: f64) -> bool {
    let z = scaled_zero2(&a, &b);
    (a <= (c + z) && (c - z) <= b) || (b <= (c + z) && (c - z) <= a)
}

/// `SM_CLAMP_TO_ZERO_PERIOD(v, p)`: `v` reduced to `[0, p]` with `fmod`.
fn clamp_to_zero_period(v: f64, p: f64) -> f64 {
    if v < 0.0 {
        ((v % p) + p) % p
    } else if v > p {
        v % p
    } else {
        v
    }
}

/// `SM_CLAMP_TO_PERIOD(v, p1, p2)`: `v` reduced to the period `[p1, p2]`.
pub fn clamp_to_period(v: f64, p1: f64, p2: f64) -> f64 {
    clamp_to_zero_period(v - p1, p2 - p1) + p1
}
