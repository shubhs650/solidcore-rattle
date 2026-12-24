// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::api_intersectors` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR};
use crate::eval::Frame;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::solution_array::{
    ObjectKind, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{zone_tol3d, USE_DEFAULT};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::query::face::p1::{point_3d_classify_at, Point3dClassifyOptions};
use crate::surface::plane::Plane;
use crate::surface::surface::{Surface, SurfaceIntersection, SurfaceKind, TsectCurveType};
use crate::surface::surface_cache::face_context::FaceQueries;
use crate::topology::brep_cache::CacheObject;
use crate::topology::Brep;
use crate::topology::FaceId;
use crate::EntityRef;
pub const OP_CURVES: &str = "intersect::api_intersectors::intersect_curves";

/// `SmApiIntersectCurves`' fixed tolerance (`dTol`).
pub const CURVE_TOLERANCE: f64 = 0.001;

/// The solution object of the unnamed curve solves here (their solutions name no
/// object).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Unnamed;

impl SolutionObject for Unnamed {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Other
    }
}

/// The outputs of [`intersect_curves`], one entry per solution.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CurveIntersections {
    /// `p3DPoints`: the points on the first curve at [`CurveIntersections::params1`]
    /// (when asked).
    pub points: Option<Vec<Point3>>,
    /// `parametersOnCurve1`: each solution's start parameter on the first curve.
    pub params1: Vec<f64>,
    /// `parametersOnCurve2`: each solution's start parameter on the second curve.
    pub params2: Vec<f64>,
}

/// `SmApiIntersectCurves`: the intersections of `curve1` and `curve2` over their natural
/// intervals within the fixed tolerance `0.001` (`GlobalCurveIntersect`), or the
/// self-intersections of `curve1` when both are the same curve
/// (`GlobalCurveSelfIntersect`). An overlap is reported by its start. With
/// `want_points` the points on `curve1` are evaluated too.
///
/// # Errors
///
/// `SM_ERR` when there is no intersection; those of the curve intersection.
pub fn intersect_curves(
    k: &Kernel,
    curve1: &Curve,
    curve2: &Curve,
    want_points: bool,
) -> Result<CurveIntersections> {
    let ivl1 = curve1.natural_interval();
    let solutions = if core::ptr::eq(curve1, curve2) {
        curve1.global_curve_self_intersect::<Unnamed>(k, &ivl1, CURVE_TOLERANCE, None, None)?
    } else {
        curve1.global_curve_intersect::<Unnamed>(
            k,
            &ivl1,
            curve2,
            &curve2.natural_interval(),
            CURVE_TOLERANCE,
            &crate::curve::curve::p8::CurveIntersectOptions::default(),
        )?
    };

    // If no intersections return error
    if solutions.is_empty() {
        // an empty search on valid curves (rule 7)
        return Err(SolidError::intersect(
            OP_CURVES,
            IntersectFailure::NoIntersection,
        ));
    }

    // Extract info from solution array
    let mut out = CurveIntersections {
        points: want_points.then(Vec::new),
        ..CurveIntersections::default()
    };
    let mut pt = Vec3::UNDEF;
    for sol in solutions.as_slice() {
        let t1 = sol.start.param(0)?;
        out.params1.push(t1);
        out.params2.push(sol.start.param(1)?);
        // get all points on curve1 (3d points on curve2 are the same)
        if let Some(points) = out.points.as_mut() {
            if let Some(p) = ignored(curve1.evaluate_point(k, t1))? {
                pt = p;
            }
            points.push(pt);
        }
    }
    Ok(out)
}
