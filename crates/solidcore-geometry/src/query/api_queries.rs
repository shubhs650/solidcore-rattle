// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::api_queries` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, segment_point_distance, CircleCircle,
};
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{BrepStore, FaceKey, ObjectRef, Shape, ShapeMember};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{brep_zone_tol_3d, context_xsect_tol_3d, SmallTopoType};
use crate::heal::gap::GapFunction;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::MODEL_TOL;
use crate::query::brep as qbrep;
use crate::query::brep::LazyBrep;
use crate::surface::surface::p1::zone_tol_3d;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p3::{evaluate_binormal, evaluate_binormal_in, BinormalOptions};
use crate::topology::{
    edge, edgeuse::p1 as eu, face::p2 as face, Brep, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId,
    VertexId,
};

pub const OP: &str = "query::api_queries";

/// A closest spatial point and its upstream (unsquared) solution distance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosestPoint {
    /// Point on the queried entity.
    pub point: Point3,
    /// Distance supplied by the solver.
    pub distance: f64,
}

/// One spatial point and all returned UV representations of that point.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceClosestPoint {
    /// Spatial result.
    pub closest: ClosestPoint,
    /// UVs in solver order, including seam representations.
    pub uvs: Vec<Point2>,
}

/// Closest surface point and UV representations (`SmApiSurfaceClosestPoint`).
/// Strictly smaller distance replaces the selected solution; failed secondary
/// evaluations are ignored. UVs must evaluate within the surface zone tolerance.
pub fn surface_closest_point(
    k: &Kernel,
    surface: &Surface,
    point: Point3,
) -> Result<SurfaceClosestPoint> {
    let drop = surface.drop_point::<NoObject>(
        k,
        point,
        &surface.natural_uv_domain_with_nurb(k)?,
        &DropPointOptions {
            want_solutions: true,
            ..DropPointOptions::default()
        },
    )?;
    let (true, Some(mut best)) = (drop.success, drop.solutions.as_slice().first()) else {
        return Err(SolidError::query(OP, QueryFailure::NoClosestPoint));
    };
    let tolerance = zone_tol_3d(k, surface)?;
    for solution in drop.solutions.as_slice().iter().skip(1) {
        if solution.start.solution_value < best.start.solution_value {
            best = solution;
        }
    }
    let selected = Point2::new(best.start.param(0)?, best.start.param(1)?);
    let point = surface.evaluate_point(k, selected)?;
    let mut uvs = Vec::new();
    for solution in drop.solutions.as_slice() {
        let uv = Point2::new(solution.start.param(0)?, solution.start.param(1)?);
        if let Some(candidate) = ignored(surface.evaluate_point(k, uv))? {
            if candidate.closer_than(tolerance, point) {
                uvs.push(uv);
            }
        }
    }
    if uvs.is_empty() {
        return Err(SolidError::query(OP, QueryFailure::Defect { why: "the best solution's own parameters evaluate to the selected point, so at least they are within the zone tolerance of it" }));
    }
    Ok(SurfaceClosestPoint {
        closest: ClosestPoint {
            point,
            distance: best.start.solution_value,
        },
        uvs,
    })
}

/// A distance with a proved bound on its rounding: the exact distance between the
/// stated points is in `[value - bound, value + bound]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Distance {
    /// The distance as rounded, bit for bit `Vec3::distance` of the same points.
    pub value: f64,
    /// A proved bound on `|value - exact|`, finite and not negative.
    pub bound: f64,
}

/// The distance between `a` and `b` with a proved bound on its rounding (not
/// upstream). The value is `a.distance(b)` bit for bit; the bound comes from the same
/// sum of squares in rounded interval arithmetic
/// ([`crate::blend::fillet_section::interval`]), so it holds below the normal range
/// too, where a squared difference underflows.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a non-finite coordinate, or a distance that
/// overflows.
pub fn point_distance(a: Point3, b: Point3) -> Result<Distance> {
    use crate::blend::fillet_section::interval::{cmax, round_up, Ivl};
    let finite = |p: Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    if !finite(a) || !finite(b) {
        return Err(SolidError::invalid_input(OP, "non-finite point"));
    }
    let value = a.distance(b);
    let square = |x: f64, y: f64| {
        let d = Ivl::from(x) - Ivl::from(y);
        d * d
    };
    let exact = (square(a.x, b.x) + square(a.y, b.y) + square(a.z, b.z)).sqrt();
    // each difference rounded up: the bound is at least each end's distance from value
    let bound = cmax(round_up(exact.hi - value), round_up(value - exact.lo));
    if !value.is_finite() || !bound.is_finite() {
        return Err(SolidError::invalid_input(OP, "distance overflows"));
    }
    Ok(Distance {
        value,
        bound: cmax(bound, 0.0),
    })
}
