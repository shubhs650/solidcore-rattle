// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::curve::arc::ArcDefinition;
use solidcore::curve::blend::{self as kblend, BlendEnd};
use solidcore::curve::curve::Curve as KCurve;
use solidcore::curve::ellipse::Ellipse;
use solidcore::curve::from_parameters::{from_parameters, record_parameter, EdgeCurve};
use solidcore::geom::certified::Verdict;
use solidcore::geom::global_solver::SolverOperation;
use solidcore::intersect::api_intersectors;
use solidcore::intersect::views::{curves_from_views, views_do_not_meet};
use solidcore::kernel::Kernel;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::crv_adv::p1::{Continuity, CurveEnd};
use solidcore::nurbs::crv_geom::ToleranceKind;
use solidcore::nurbs::geom::Interval;
use solidcore::nurbs::knots::{clamped_uniform, MAX_DEGREE};
use solidcore::nurbs::math::{MatrixType, RealMatrix};
use solidcore::query::continuity;
use solidcore::{Point3, SolidError, Vec3};
use solidcore_record::brep::{check_curve, check_interval, Budget, Curve, Invalid, Natural};
use crate::{Error, Result};

pub use solidcore_record::curve_query::{
    Crossing, CubicPiece, CubicStanding, CurvePoint, CurveRayPoint, EllipseClosest, EllipseTarget,
    PlanePart, PlaneSection,
};

/// Which end of a curve a blend meets, and how ([`blend_curve`]).
pub(crate) use solidcore::curve::blend::{Contact, End};

pub(crate) use solidcore::curve::stretch::Stretch;
