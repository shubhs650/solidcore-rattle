// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::twist_volume` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::surface::twist_volume::*;

use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{Solution, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::{is_zero, ZONE_TOL_3D};
use crate::geom::transform::Transform;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::{max4, EFF_ZERO_DEG, INFINITE_PARAMETER, PI, UNDEF_DOUBLE};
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

pub(crate) use crate::surface::volume::p1::TWIST_VOLUME_TYPE;

pub const OP_EVAL: &str = "surface::twist_volume::TwistVolume::evaluate";
pub const OP_EVAL_SIMPLE: &str = "surface::twist_volume::TwistVolume::evaluate_simple";
pub const OP_BOX: &str = "surface::twist_volume::TwistVolume::evaluate_bounding_box_simple";

/// The highest derivative the twist evaluations support.
pub const MAX_DERIV: usize = 3;

/// `SmTwistVolume::IsKindOf`: `SmTwistVolume_TYPE` or a base class's type.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == TWIST_VOLUME_TYPE || volume_is_kind_of(t)
}

/// `SM_IS_CONTAINED_TO_TOL(c, a, b, tol)`: `c` in `[a, b]` (either order) grown by
/// `tol`.
pub fn is_contained_to_tol(c: f64, a: f64, b: f64, tol: f64) -> bool {
    ((a <= c + tol) && (c - tol <= b)) || ((b <= c + tol) && (c - tol <= a))
}

/// `(double)(long)x` on x86-64: truncation toward zero, `LONG_MIN` for NaN and
/// out-of-range values (undefined behaviour upstream).
pub fn trunc_long(x: f64) -> f64 {
    // the range of a 64-bit long: [-2^63, 2^63)
    const LIMIT: f64 = 9_223_372_036_854_775_808.0;
    if (-LIMIT..LIMIT).contains(&x) {
        x.trunc()
    } else {
        -LIMIT
    }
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
