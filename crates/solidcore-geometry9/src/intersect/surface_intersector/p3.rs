// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_intersector::p3` has in this crate, besides all that the crates below have under this name.


use crate::blend::blend_corner::on_face::Hom;
use crate::blend::fillet_law::FilletLaw;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::axes_are_orthonormal;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionEnd, SolutionObject, SolutionType,
};
use crate::geom::tol::{is_zero, ZONE_TOL_3D};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_drop_lib::knot_lines::{KnotLine, KnotLines};
use crate::kernel::Kernel;
use crate::math::{max2, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::nurbs::math::gamma;
use crate::surface::implicit::AnalyticSupport::{self, Cylinder, Torus};
use crate::surface::surface::p1::{
    evaluate_1st_derivatives, LentSurfaceCache, SurfaceSolveContext,
};
use crate::surface::surface::p2::surface_cache;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::face_context::FaceQueries;
use crate::surface::surface_cache::p1::{read_caches, CacheReader, SurfaceCacheState};
use crate::surface::surface_cache::{SolveModes, SurfaceCache};
use crate::topology::ObjectHandle;
use std::sync::Arc;

use super::p1::IntersectionPointType;
use super::p1::SrfIndex;
use super::p1::TsectPnt;
use super::p1::MAX_USER_DOUBLES;

/// Methods of [`TsectPnt`] that need more than its own crate has.
pub trait TsectPntInGeometry9: Sized {
    #[must_use]
    fn zeroed() -> Self;
}

impl TsectPntInGeometry9 for TsectPnt {
    /// A point as `m_vTSPntMgr.GetNewElement()` hands it out: zero-filled memory,
    /// never constructed (type `SM_IP_UNDEFINED`, parameter types `SM_EP_START`,
    /// every vector and value zero).
    #[must_use]
    fn zeroed() -> Self {
        Self {
            point_type: IntersectionPointType::Undefined,
            uv_param_type: [[ExtentPointType::Start; 2]; 2],
            uv_curve_pv: [[Vec2::new(0.0, 0.0); 2]; 2],
            surface_pv: [[[Vec3::ZERO; 3]; 3]; 2],
            curve_pv: [Vec3::ZERO; 2],
            curve_parameter: 0.0,
            tangent_plane_angle_rad: 0.0,
            deviation: 0.0,
            user_doubles: [0.0; MAX_USER_DOUBLES],
            user_pointer: [None, None],
            corner: false,
        }
    }
}
