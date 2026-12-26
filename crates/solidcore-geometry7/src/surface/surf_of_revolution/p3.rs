// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p3::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p3::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions, PolarConversion};
use crate::curve::iso_curve::IsoCurve;
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_point_distance, StartPlanePoint};
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::OperationCategory;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::tol::contact_tol_3d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::Direction;
use crate::surface::surface::p2::{Surface, SurfaceIntersection, TsectCurveType};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

use super::p1::gen_base;
use super::p1::gen_base_mut;
use super::p1::gen_with_out_of_bounds;
use super::p1::not_b_spline;
use super::p1::SurfOfRevolution;
use super::p1::SweepIsoFn;
use super::p1::OP_GEN;

/// Not upstream (#15049): the contact tolerance of a coaxial intersection
/// ([`intersect_revolved_into`]): [`contact_tol_3d`] where both surfaces are faces' (each
/// has its owner's zone tolerance), as the walls of parallel cylinders read it
/// (`Cone::intersect_with_cone_on_into`, WR-787); bare surfaces keep upstream's zero.
pub fn revolved_contact_tol(k: &Kernel, surfaces: [Option<&Surface>; 2]) -> f64 {
    if surfaces
        .iter()
        .all(|s| s.is_some_and(|s| s.owner_zone_tol_3d().is_some()))
    {
        contact_tol_3d(k)
    } else {
        0.0
    }
}
