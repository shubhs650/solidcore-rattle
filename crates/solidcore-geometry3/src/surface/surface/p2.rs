// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::surface::p2::*;

use std::borrow::Cow;
use std::sync::{Arc, Mutex, PoisonError};
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::topology::DropStop;
use crate::error::{ignore_status, native_failure, EntityRef, Failure, Result, SolidError, SM_ERR};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::assert_array::labels::DERIV_SURF_DEFINITION_TYPE;
use crate::geom::assert_array::{AssertArray, AssertReport, ObjectKey, ReportSpec};
use crate::geom::attribute::AttributeStore;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, plane_drop_point, vec_lin_comb_two_vectors,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::polynomial::solve_quadratic;
use crate::geom::solution_array::{OperandObject, Solution, SolutionArray, SolutionObject};
use crate::geom::tol::{are_same, eff_zero_param, scaled_zero2, tol3d};
use crate::geom::tree::{AuxDataType, Tree, TreeNode, TreeOwner};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::PointClassType;
use crate::math::{EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, LocationType, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::b_spline_surface_n_lib::p2::TrimOptions;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::surface::procedural_sweep::ProceduralSweep;
use crate::topology::database_io::DatabaseReader;
use crate::topology::FaceId;

// ---- type codes ---------------------------------------------------------------------

/// `SURF_BASE_TYPE` (`SmSurfTypes.h`).
pub const SURF_BASE_TYPE: i64 = 15000;

/// `SmSurface_TYPE` (`SURF_BASE_TYPE + 1`).
pub const TYPE: i64 = SURF_BASE_TYPE + 1;

/// `SmSurface::IsKindOf`: `SmSurface_TYPE` or a base type of `SmSurface`.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    t == TYPE || a_object::is_kind_of(t)
}

/// `SmSurface::GetDerivativeLimit`: the smallest first derivative magnitude that is
/// not numerical noise at `pos`, `10 * SM_EFF_ZERO * (1 + max|pos|)`.
#[must_use]
pub fn derivative_limit(pos: Point3) -> f64 {
    // Have to multiply by 10.0.  [my_ssi_analytic_demo case 9; B163.]
    10.0 * EFF_ZERO * (1.0 + pos.max_dimension())
}

// ---- SmDropCurveFail ----------------------------------------------------------------------

/// `UNSURE` (`SmTypes.h`): the third value of an `SmBoolean`.
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// `SM_ERR_UNKNOWN` (`SmMessages.h`): the status of an unused failure record.
pub(crate) use crate::error::SM_ERR_UNKNOWN;
