// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p5` has in this crate, besides all that the crates below have under this name.


use super::p1::missing_defect;
use super::p1::EDGE_NO_VERTEX;
use super::p1::EVAL_1ST;
use super::p2::RefineCci;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::tol::USE_DEFAULT;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::math::{max3, Point2, Point3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::math::NOW;
use crate::EntityRef;

/// A read-only adapter: every edit defers.
pub struct ReadOnly<'g, G>(pub &'g G);

pub const OP: &str = "intersect::curve_class::p5";
