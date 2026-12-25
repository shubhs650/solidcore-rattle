// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p3` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::find_next_good_interval;
use super::p1::test_manifold_tangent_rollover;
use super::p1::FilletSolverType;
use crate::blend::fillet_classification::{FilletClassObject, LegacyClassificationObjects};
use crate::blend::fillet_geom::p1::BoundaryTrimmingType;
use crate::blend::fillet_geom::p1::FilStatus;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletGeomType;
use crate::blend::fillet_geom::p1::FilletVertex;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::error::blend::{BlendFailure, SolverFailure};
use crate::error::{ignored, EntityRef, Failure, Result, Site, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::geom::local_solve_nd::{BoundaryHandler, EvalNFunctions, LocalSolveNd};
use crate::geom::matrix::Matrix;
use crate::geom::tol;
use crate::geom::vector2d::Point2;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, PointClassType};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt, MAX_USER_DOUBLES};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p1::{cache_tolerances, make_surface_cache};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::{p1 as eu, p2 as edgeuse_p2};
use crate::topology::face::p2 as face_p2;
use crate::topology::{edge, loopuse, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId};

pub const OP: &str = "blend::fillet_solver::p3";

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

pub const fn srf(i: usize) -> SrfIndex {
    if i == 0 {
        SrfIndex::First
    } else {
        SrfIndex::Second
    }
}

// ---- StepSolve --------------------------------------------------------------------------

/// The flags [`FilletSolver::step_solve`] sets (`rbFoundGoodPoint`, `rbClipped`,
/// `rbBoundaryHit`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(clippy::struct_excessive_bools)] // upstream's three SmBoolean out-params
pub struct StepSolveOutcome {
    /// A next point was found.
    pub found_good_point: bool,
    /// The step was clipped to stay in the UV domains.
    pub clipped: bool,
    /// The current point is on a boundary: no step is possible.
    pub boundary_hit: bool,
}

/// Element `i` (0 or 1) of a pair; any other index is the second.
pub fn get2<T: Copy>(a: &[T; 2], i: usize) -> T {
    if i == 0 {
        a[0]
    } else {
        a[1]
    }
}

/// Mutable [`get2`].
pub fn get2_mut<T>(a: &mut [T; 2], i: usize) -> &mut T {
    if i == 0 {
        &mut a[0]
    } else {
        &mut a[1]
    }
}

/// `|new| < |old| - SM_EFF_ZERO |old|` or a direction change: the clip shortened the
/// step.
pub fn step_was_clipped(step_size: f64, old_step_size: f64) -> bool {
    step_size.abs() < old_step_size.abs() - EFF_ZERO * old_step_size.abs()
        || step_size * old_step_size < 0.0
}

// ---- SplitAndTrimFilletSurface ----------------------------------------------------------

/// The trim interval pair of two overlapping classification intervals: their
/// intersection (`SM_BT_MINIMAL`), their union (`SM_BT_MAXIMAL`), else each interval.
/// Upstream sets both from `rCIvl1.Intersect/Union(rCIvl2)`; an `Intersect` failure
/// (disjoint: excluded by the callers) leaves the "inside out" extent there; it is
/// returned here, as the fork does (WR-661).
pub fn trim_pair(
    trim_type: BoundaryTrimmingType,
    ivl1: &Extent1d,
    ivl2: &Extent1d,
) -> Result<Option<(Extent1d, Extent1d)>> {
    Ok(match trim_type {
        BoundaryTrimmingType::Minimal => {
            // fork 66b02de passes this on (SER)
            let i = ivl1.intersect(ivl2)?;
            Some((i, i))
        }
        BoundaryTrimmingType::Maximal => {
            let u = ivl1.union(ivl2);
            Some((u, u))
        }
        _ => None,
    })
}

/// `pCC->GetCurve()`, dereferenced.
pub fn class_curve<'g>(
    geometry: &'g (impl ClassGeometry<FilletClassObject> + 'g),
    cc: &CurveClassification<FilletClassObject>,
) -> Result<&'g Curve> {
    cc.curve()
        .and_then(|c| geometry.curve(c))
        .ok_or_else(|| invalid("classification without a curve"))
}

// ---- sm_RefineRailCurveClassification ---------------------------------------------------

/// `GetEdgeObject()` of a point classification: the target edge, `None` when the
/// point is not on an edge.
pub fn edge_object(
    pc: &crate::intersect::point_class::PointClassification<FilletClassObject>,
) -> Result<Option<EdgeId>> {
    match pc.edge_object() {
        None => Ok(None),
        Some(object) => match object.target_entity()? {
            EntityRef::Edge(e) => Ok(Some(e)),
            _ => Err(invalid("edge classification object is not an edge")),
        },
        // upstream casts the object to SmEdge* blindly
    }
}

/// `pCurve->GlobalPointSolve(crIvl, SM_SO_MINIMIZE, crPnt, SM_EFF_ZERO_SQRT, NULL, NULL,
/// SM_SR_SINGLE, rSolutions)`: the parameter of the first solution, `None` when there
/// is none. With `ignore_failure` (`SE(...)`) a failed solve finds nothing.
pub fn drop_param(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    pnt: Point3,
    ignore_failure: bool,
) -> Result<Option<(f64, f64)>> {
    let r = curve.global_point_solve::<NoObject>(
        k,
        interval,
        SolverOperation::Minimize,
        pnt,
        EFF_ZERO_SQRT,
        SolutionRequested::Single,
        &GlobalPointSolveOptions::default(),
    );
    let solutions = if ignore_failure {
        match ignored(r)? {
            Some(s) => s,
            None => return Ok(None),
        }
    } else {
        r?
    };
    match solutions.get(0) {
        Some(s) => Ok(Some((s.start.param(0)?, s.start.solution_value))),
        None => Ok(None),
    }
}

/// `pFace->GetSurface()`, dereferenced.
pub fn face_surface(target: &Brep, face: FaceId) -> Result<&Surface> {
    target
        .face(face)?
        .surface
        .as_ref()
        .ok_or_else(|| invalid("face without a surface"))
}

/// The station along an edge `curve` at which a variable round's law is read for the point
/// `pnt`, given the foot `t` that a point solve on the curve found for it.
///
/// Not upstream (tangency-labs/solidcore#3486). `FilletSolver::step_solve` reads the radius of a
/// step clipped at a face's boundary from the foot of the point on the edge's curve. Past the
/// curve's end, a B-spline's point solve stops at the end (a line's runs on), so the point got
/// the radius at the end, not the continued law's radius where the round has run on to; on a
/// drafted boss's edge, a B-spline, the trace then crept up to the boundary in ever smaller
/// steps. Upstream's `SmVariableRadiusFS::LoadInitialValues` takes the station of such a point
/// on the tangent at its foot, and so does this: a foot inside the curve's interval stands, one
/// on or past an end moves along the tangent at the foot (the end's, where the solve stopped
/// there) to the point's foot on it. A curve that cannot be evaluated there (a composite) is
/// the evaluation's error, as in `LoadInitialValues`. `VariableRadiusFs::load_initial_values`
/// (unit `blend.fillet_standard_solver_p2`) calls this for that step, so the two read the law
/// the same way.
pub fn law_station(k: &Kernel, curve: &Curve, t: f64, pnt: Point3) -> Result<f64> {
    // Negative tolerance: a foot on an end is past it too.
    if curve.natural_interval().contains_value(t, -EFF_ZERO) {
        return Ok(t);
    }
    let pv = curve.evaluate(k, t, 1, true, true)?;
    let (Some(&at), Some(&along)) = (pv.first(), pv.get(1)) else {
        return Err(invalid("an edge curve evaluation without its tangent"));
    };
    Ok(t + line_closest_point(at, along, pnt))
}
