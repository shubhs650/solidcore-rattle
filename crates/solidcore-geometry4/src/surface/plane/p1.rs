// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::p1` has in this crate, besides all that the crates below have under this name.


use std::borrow::Cow;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, plane_point_distance,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, scaled_zero, tol3d};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{
    max2, min2, rad_to_deg, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT,
    INFINITE_PARAMETER,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::nurbs::knots::Side;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::surface::surface::p1::{self as surface_p1, SecondDerivatives};
use crate::surface::surface::p2::PLANE_TYPE;

pub const OP_EVAL: &str = "surface::plane::p1::Plane::evaluate";
pub const OP_DROP: &str = "surface::plane::p1::Plane::drop_point_fast";
pub const OP_LINE: &str = "surface::plane::p1::Plane::global_line_intersect";

/// The result of [`Plane::coincidence_check`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coincidence {
    /// `rbAreCoincident`.
    pub are_coincident: bool,
    /// `rdMaxDistanceBetween`: the largest distance measured (`-1` when none was).
    pub max_distance: f64,
}

// ---- helpers ------------------------------------------------------------------------------

/// A solution handle naming nothing (the curve/curve solutions of
/// `CoincidenceCheck` only use their parameters).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NoObject;

impl SolutionObject for NoObject {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }
}

/// The uv of parameter `t` on boundary `index` of `domain` (0: v min, 1: u max,
/// 2: v max, 3: u min) and the inward binormal of that boundary.
pub fn boundary_uv(domain: &Extent2d, index: usize, t: f64) -> (Point2, Vec2) {
    match index {
        0 => (Point2::new(t, domain.v_min()), Vec2::new(0.0, 1.0)),
        1 => (Point2::new(domain.u_max(), t), Vec2::new(-1.0, 0.0)),
        2 => (Point2::new(t, domain.v_max()), Vec2::new(0.0, -1.0)),
        3 => (Point2::new(domain.u_min(), t), Vec2::new(1.0, 0.0)),
        // the switch upstream leaves the values unset; never more than 4 boundaries
        _ => (Point2::new(t, domain.v_min()), Vec2::new(0.0, 0.0)),
    }
}

/// Every derivative of `d2` lies in the plane of normal `norm0` within `ang_tol`.
pub fn in_plane(norm0: Vec3, d2: &SecondDerivatives, ang_tol: f64) -> bool {
    norm0.dot(d2.du).abs() < ang_tol
        && norm0.dot(d2.dv).abs() < ang_tol
        && norm0.dot(d2.duu).abs() < ang_tol
        && norm0.dot(d2.duv).abs() < ang_tol
        && norm0.dot(d2.dvv).abs() < ang_tol
}

/// Transposes the `num_rows` x `len / num_rows` row-major array `a` in place.
pub fn transpose<T: Copy>(a: &mut [T], num_rows: usize) {
    if num_rows < 1 {
        return;
    }
    let num_columns = a.len() / num_rows;
    let temp = a.to_vec();
    for ii in 0..num_rows {
        for jj in 0..num_columns {
            if let (Some(dst), Some(&src)) = (
                a.get_mut(ii * num_columns + jj),
                temp.get(jj * num_rows + ii),
            ) {
                *dst = src;
            }
        }
    }
}
