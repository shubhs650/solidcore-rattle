// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_silhouette` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::circle_find_silhouette_points;
use crate::geom::global_solver::{Branch, GlobalSolver};
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{SolutionArray, SolutionObject};
use crate::geom::tol::are_same;
use crate::geom::tree::{AuxDataType, NodeData, SurfaceAux};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_tracer::BoundaryCurve;
use crate::intersect::surface_tracer::TracePoint;
use crate::intersect::surface_tracer::TracePointType;
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::curve_bounded_surface::NormalSection;
use crate::surface::surface::p2::{drop_vectors, evaluate_geometric, GeometricProperties};

pub const OP_CPV: &str = "intersect::surface_silhouette::SurfaceSilhouette::compute_point_values";
pub const OP_DROP: &str = "intersect::surface_silhouette::SurfaceSilhouette::local_point_solve";
pub const OP_EFO: &str = "intersect::surface_silhouette::FindSilSingEfo::evaluate";

/// `SM_PI - a` for angles past a right angle: parallel and anti-parallel are alike.
pub fn fold_angle(a: f64) -> f64 {
    if a > PI / 2.0 {
        PI - a
    } else {
        a
    }
}
