// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p4::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError, SM_ERR};
use crate::geom::assert_array::labels::{EDGE_TYPE, FACE_TYPE};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, line_coplanar_circle_intersect_distinct,
    line_point_distance, vec_lin_comb_two_vectors, CircleCircle,
};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{compute_jacobian, EvalNFunctions};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{
    ObjectKind, OperandObject, Solution, SolutionArray, SolutionEnd, SolutionObject, MAX_TREES,
};
use crate::geom::tol::contact_tol_3d;
use crate::geom::vector3d::{asin, sqrt as sm_sqrt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI,
    UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use crate::surface::surface_point_solve::p3::{BoundedPointSolve, EmptyAnswer};
use super::p1::evaluate_normal_section;
use super::p2::convert_to_parameter_delta;
use super::p2::evaluate_geometric;
use super::p2::LocalSurfaceType;
use super::p2::SurfaceKind;
use super::p2::TsectCurveType;
use super::Surface;

/// The trim boundary test a caller holding a face gives
/// [`Surface::global_point_solve_face_tested`]: whether the solution at `uv` (classified
/// with the tolerance given) lies in or on the face; `None` for no test.
pub type FaceTest<'a> = Option<&'a mut dyn FnMut(&Kernel, Point2, f64) -> Result<bool>>;
