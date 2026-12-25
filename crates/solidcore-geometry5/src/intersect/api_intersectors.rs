// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::api_intersectors` has in this crate, besides all that the crates below have under this name.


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
use crate::geom::tol::USE_DEFAULT;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::point_class::PointClassType;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::query::face::p1::Point3dClassifyOptions;
use crate::surface::plane::Plane;
use crate::surface::surface::TsectCurveType;
use crate::topology::brep_cache::CacheObject;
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
