// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::topology_solver::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::intersect::topology_solver::p1::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::Curve;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::error::intersect::IntersectFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::{Extent3d, LineHit};
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::{
    Branch, GlobalSolve, GlobalSolver, ObjectZoneTol, OperationCategory, PreferredSolution,
    SolutionPairType, SolutionRequested, SolverOperation, MAX_SOLVER_TREES,
};
use crate::geom::object::{Shape, ShapeMember};
use crate::geom::solution_array::{
    ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType, SortKey, MAX_TREES,
};
use crate::geom::tol::{zone_tol_3d, SmallTopoType};
use crate::geom::tree::Tree;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::intersect::point_class::PointClassification;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::query::face::p2::{
    point_classify_prepared, point_classify_requested, PointClassifyOptions,
};
use crate::surface::cone::ray::CylinderRay;
use crate::surface::surface::p2::{surface_cache, Surface, SurfaceKind, B_SPLINE_SURFACE_TYPE};
use crate::surface::surface_cache::p1::{AltCacheKey, AltSrfCacheType};
use crate::surface::trim_srf_cache::POINT_CLASS_UNKNOWN;

pub const OP_MAY: &str = "intersect::topology_solver::p1::TopologySolver::may_contain_answer";
pub const OP_TWO_TREES: &str = "intersect::topology_solver::p1::TopologySolver::solve_two_trees";
pub const OP_PV: &str = "intersect::topology_solver::p1::LocalSolver::solve_point_vertex";
pub const OP_PC: &str = "intersect::topology_solver::p1::LocalSolver::solve_point_curve";
pub const OP_PE: &str = "intersect::topology_solver::p1::LocalSolver::solve_point_edge";
pub const OP_VERTEX: &str = "intersect::topology_solver::p1::LocalSolver::load_vertex";
pub const OP_PF: &str = "intersect::topology_solver::p1::LocalSolver::solve_point_face";
pub const OP_CE: &str = "intersect::topology_solver::p1::LocalSolver::solve_curve_edge";
pub const OP_CC: &str = "intersect::topology_solver::p1::LocalSolver::solve_curve_curve";
pub const OP_EE: &str = "intersect::topology_solver::p1::LocalSolver::solve_edge_edge";
pub const OP_BASE: &str = "intersect::topology_solver::p1::LocalSolver::solve_it";
pub const OP_FACE_SIL: &str = "intersect::topology_solver::p1::face_silhouettes";

/// Error for a pointer upstream would dereference while null.
pub const fn null_deref(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::InvalidInput { operation, reason }
}

/// Error for a null object a solve checks for (upstream's `NER`, `SM_ERR_NULL_POINTER`):
/// a null object of the caller's trees, or a null handle the caller passed.
pub fn no_object(operation: &'static str) -> SolidError {
    SolidError::intersect(operation, IntersectFailure::NoObjectToSolve)
}

/// A curve a local solver works on (`m_pCurve`, `m_pCurve2`): the curve and the
/// handle naming it in solutions.
#[derive(Debug, Clone, Copy)]
pub struct CurveRef<'a, O> {
    /// The curve.
    pub curve: &'a Curve,
    /// Its handle.
    pub handle: O,
}

/// The class of a local solver (the `SmTopoLocalSolver` hierarchy).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum LocalSolverKind {
    /// `SmTopoLocalSolver` (its `SolveIt` fails with `SM_ERR`).
    #[default]
    Base,
    /// `SmTLSPoint` (its `SolveIt` fails with `SM_ERR`).
    Point,
    /// `SmTLSPointVertex`.
    PointVertex,
    /// `SmTLSVertexVertex`.
    VertexVertex,
    /// `SmTLSPointCurve`.
    PointCurve,
    /// `SmTLSPointEdge`.
    PointEdge,
    /// `SmTLSVertexEdge`.
    VertexEdge,
    /// `SmTLSPointFace`.
    PointFace,
    /// `SmTLSVertexFace`.
    VertexFace,
    /// `SmTLSCurve` (its `SolveIt` fails with `SM_ERR`).
    Curve,
    /// `SmTLSCurveVertex`.
    CurveVertex,
    /// `SmTLSEdgeVertex`.
    EdgeVertex,
    /// `SmTLSCurveCurve`.
    CurveCurve,
    /// `SmTLSCurveEdge`.
    CurveEdge,
    /// `SmTLSEdgeEdge`.
    EdgeEdge,
    /// `SmTLSCurveFace`.
    CurveFace,
    /// `SmTLSEdgeFace`.
    EdgeFace,
    /// `SmTLSFaceFace`.
    FaceFace,
}

/// `SmTopologySolver::GetBestAnswerSoFar` of the solver state `s`: the best answer
/// so far (`sqrt` of the squared one, negated for a negative signed one) when the
/// operation limits its solutions by it, `None` (upstream a null pointer and `0.0`)
/// otherwise.
#[must_use]
pub fn best_answer_so_far<O>(s: &GlobalSolver<'_, O>) -> Option<f64> {
    // init output
    let mut best = None;

    if s.best_answer_so_far_sq < BIG_DOUBLE && s.category == OperationCategory::Minimize {
        best = Some(sqrt(s.best_answer_so_far_sq));
    }

    if s.best_answer_so_far_sq > 0.0 && s.category == OperationCategory::Maximize {
        best = Some(sqrt(s.best_answer_so_far_sq));
    }

    if s.category == OperationCategory::Signed {
        best = Some(if s.best_answer_so_far_sq >= 0.0 {
            sqrt(s.best_answer_so_far_sq.abs())
        } else {
            -sqrt(s.best_answer_so_far_sq.abs())
        });
    }

    best
}

/// Optional vector `index` of the solver state (`m_cpOptVectors[index]`).
pub fn opt_vector<O: SolutionObject>(s: &GlobalSolver<'_, O>, index: usize) -> Result<Vec3> {
    s.opt_vector(index)
}

/// Appends `object` to the first `count` entries of `objects`
/// (`sSol.m_apObjects[lObjectCount++] = object`).
pub fn push_object<O: Copy>(
    objects: &mut [Option<O>; MAX_TREES],
    count: &mut usize,
    object: Option<O>,
) {
    if let Some(slot) = objects.get_mut(*count) {
        *slot = object;
    }
    *count += 1;
}

/// [`ParameterDomains`] of a topology solver's handles: the handle's own hooks, else
/// the edge interval, curve, face UV domain or surface its [`TopologyObjects`] give.
pub struct TopologyDomains<'a, O> {
    pub objects: &'a dyn TopologyObjects<O>,
}

impl<O: SolutionObject> ParameterDomains<O> for TopologyDomains<'_, O> {
    fn edge_interval(&self, edge: &O) -> Option<Extent1d> {
        edge.edge_interval()
            .or_else(|| self.objects.edge_interval(*edge).ok())
    }

    fn natural_interval(&self, curve: &O) -> Option<Extent1d> {
        curve
            .natural_interval()
            .or_else(|| self.objects.curve(*curve).ok().map(Curve::natural_interval))
    }

    fn face_uv_domain(&self, face: &O) -> Option<Extent2d> {
        face.face_uv_domain()
            .or_else(|| self.objects.face_uv_domain(*face).ok())
    }

    fn natural_uv_domain(&self, surface: &O) -> Option<Extent2d> {
        surface.natural_uv_domain().or_else(|| {
            self.objects
                .surface(*surface)
                .ok()
                // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
                .map(Surface::natural_uv_domain_if_built)
        })
    }
}

/// `pFace->GetSurface()->GlobalPointSolve(uv_domain, op, point, tol,
/// pdBestAnswer, SM_SR_ALL, solutions)`. `context` is the caller's owning-face
/// service: the fast drop's trim test reaches the face's cache and classifies
/// through it.
#[allow(clippy::too_many_arguments)]
pub fn surface_global_point_solve<O: SolutionObject>(
    kernel: &Kernel,
    handle: O,
    surface: &Surface,
    context: Option<&mut (dyn crate::surface::surface::p1::SurfaceSolveContext<O> + '_)>,
    uv_domain: &Extent2d,
    op: SolverOperation,
    point: Point3,
    tol: f64,
    best_answer: Option<f64>,
) -> Result<SolutionArray<O>> {
    let Some(context) = context else {
        return surface.global_point_solve::<O>(
            kernel,
            Some(handle),
            uv_domain,
            op,
            point,
            tol,
            best_answer,
            SolutionRequested::All,
        );
    };
    let mut solutions = SolutionArray::new();
    surface.global_point_solve_into_with_context(
        kernel,
        Some(handle),
        None,
        context,
        uv_domain,
        op,
        point,
        tol,
        best_answer,
        SolutionRequested::All,
        &mut solutions,
    )?;
    Ok(solutions)
}

/// The arguments of `SmCurve::GlobalCurveSolve` after the two curves and their
/// intervals.
pub struct CurveSolveArgs<'v> {
    /// `eSolverOperation` (`m_eSolverOperation`).
    pub operation: SolverOperation,
    /// `d3dTolerance` (`m_d3dTolerance`).
    pub tolerance_3d: f64,
    /// `pdBestAnswer` (`NULL` is `None`), already multiplied by the swap sign.
    pub best_answer: Option<f64>,
    /// `cpOptVectors` (`m_cpOptVectors`, `NULL` is `None`).
    pub opt_vectors: Option<&'v [Vec3]>,
    /// `eSolutionRequested` (always `SM_SR_ALL` here).
    pub requested: SolutionRequested,
}

/// `this->GlobalCurveSolve(this_interval, *other, other_interval, op, tol,
/// pdBestAnswer, cpOptVectors, SM_SR_ALL, solutions)`.
pub fn curve_global_curve_solve<O: SolutionObject>(
    k: &Kernel,
    this: CurveRef<'_, O>,
    this_interval: &Extent1d,
    other: CurveRef<'_, O>,
    other_interval: &Extent1d,
    temporary: bool,
    args: &CurveSolveArgs<'_>,
) -> Result<SolutionArray<O>> {
    this.curve.global_curve_solve(
        k,
        this_interval,
        other.curve,
        other_interval,
        args.operation,
        args.tolerance_3d,
        &CurveSolveOptions {
            target_distance: args.best_answer,
            opt_vectors: args.opt_vectors,
            handles: if temporary {
                [None, None]
            } else {
                [Some(this.handle), Some(other.handle)]
            },
        },
        args.requested,
    )
}

/// `SmTol::GetZoneTol3d(m_pPointVertex)` (`SM_USE_OLDTOL`): the system zone
/// tolerance without a vertex, the vertex's `GetTolerance` otherwise.
pub fn vertex_zone_tol_3d<O: Copy + PartialEq>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    vertex: Option<O>,
) -> Result<f64> {
    match vertex {
        Some(vertex) => objects.vertex_tolerance(vertex),
        None => Ok(zone_tol_3d(k, SmallTopoType::NormalSize)),
    }
}

/// Not upstream: the ray fire's surface solutions for `face` when its surface is a
/// cylinder it owns, from [`crate::surface::cone::Cone::ray_crossings`]; `None` where
/// the general line solve must run.
///
/// The general solve lends the face's cache from `context` (building the face's trimmed
/// cache the first time, which later solves on the face then share) and keeps the
/// nearest crossing ahead of the ray among those that cache's point test keeps. This
/// lends the same cache and runs the same point test on the nearest closed-form
/// crossing: when it is kept, it is the general solve's answer. Otherwise (and when the
/// cache cannot be lent) the general solve runs, over the cache already built.
#[allow(clippy::too_many_arguments)]
pub fn cylinder_ray_solutions<O: SolutionObject>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    context: &mut dyn crate::surface::surface::p1::SurfaceSolveContext<O>,
    face: O,
    face_surface: O,
    uv_domain: &Extent2d,
    point: Point3,
    line_vec: Vec3,
    distance_tolerance: f64,
) -> Result<Option<SolutionArray<O>>> {
    let surface = objects.surface(face_surface)?;
    let SurfaceKind::Cone(cone) = surface.kind() else {
        return Ok(None);
    };
    if objects.surface_owner(face_surface)? != Some(face) {
        return Ok(None);
    }
    let CylinderRay::Crossings(crossings) =
        cone.ray_crossings(k, uv_domain, point, line_vec, distance_tolerance)
    else {
        return Ok(None);
    };
    // the general solve's cache, with the side effects of lending it (the face's
    // trimmed cache is built now, against the face's current trims, as there)
    let cache = match context.lend_surface_cache(k, surface, Some(face_surface)) {
        Ok(cache) => cache,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    let Some(tree) = cache.tree() else {
        return Ok(None);
    };
    let mut solutions = SolutionArray::new();
    let Some(&(t, uv)) = crossings.first() else {
        return Ok(Some(solutions));
    };
    // the leaf solve's test (`sm_IsPointValid`), in the cache's own modes as there
    let in_face = crate::surface::surface::p1::is_point_valid_with(
        k,
        tree.owner(),
        &cache,
        cache.solve_modes(),
        uv,
        None,
        context.face_queries(),
    )?;
    if !in_face {
        return Ok(None);
    }
    let mut sol = Solution::new();
    sol.num_variables = 3;
    sol.solution_type = SolutionType::SingleValue;
    *sol.start.param_mut(0)? = t;
    *sol.start.param_mut(1)? = uv.x;
    *sol.start.param_mut(2)? = uv.y;
    sol.start.solution_value = 0.0;
    solutions.add(&sol);
    Ok(Some(solutions))
}

/// `SmTol::GetZoneTol3d(m_pCurve)` (`SM_USE_OLDTOL`): the tolerance of the curve's
/// edge (`SmCurve::GetEdge`), the system zone tolerance without a curve or for a
/// curve no edge owns.
pub fn curve_zone_tol_3d<O: Copy + PartialEq>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    curve: Option<O>,
) -> Result<f64> {
    let edge = match curve {
        Some(curve) => objects.curve_edge(curve)?,
        None => None,
    };
    match edge {
        Some(edge) => objects.edge_tolerance(edge),
        None => Ok(zone_tol_3d(k, SmallTopoType::NormalSize)),
    }
}

/// `pFace->PointClassify(uv, src_zone_tol, do_boundaries, use_uv, point_class)`
/// with a fresh `SmPointClassification(src_zone_tol, context)`: the point class
/// code (`SM_PC_*`).
///
/// Every caller (the `SmTLSPointFace::SolveIt` and `SmTLSCurveFace::SolveIt` paths)
/// ignores `PointClassify`'s status and reads only `GetPointClass()`, so a failing
/// `PointClassify` still returns `Ok` with the class the classification holds
/// afterwards (`SM_PC_UNKNOWN` when it set none). `Err` is only for
/// [`SolidError::Unported`] and [`SolidError::InvalidInput`] (harness-level failures
/// upstream cannot have); the callers propagate it with `?`.
///
/// The solver only reads its objects, so this is the read-only
/// [`point_classify_prepared`]: a classification that would have to create a UV trim
/// curve or build a trim-cache tree first is [`SolidError::Unported`]. An object view
/// may also record the visited edge use for its mutable caller to prepare. No trimmed
/// surface cache is passed (the solver's objects expose none), so upstream's cache
/// fast path is skipped and the loops classify the point.
pub fn face_point_classify<O: Copy + PartialEq>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    face: O,
    uv: Vec2,
    src_zone_tol: f64,
    do_boundaries: bool,
    use_uv: bool,
) -> Result<i32> {
    if let Some(result) =
        objects.classify_face_point(k, face, uv, src_zone_tol, do_boundaries, use_uv)
    {
        return result;
    }
    let Some((b, f)) = objects.face_entity(face) else {
        // DISPATCH GAP: SmFace::PointClassify is ported (`query::face::p2`, query.face_p2
        // partial; no UNPORTED marker), but this adapter cannot resolve the face handle
        // to its `Brep` and `FaceId`.
        return Err(SolidError::unported(
            "SmFace::PointClassify",
            "query.face_p2",
        ));
    };
    let mut pc = PointClassification::new(src_zone_tol);
    let options = PointClassifyOptions {
        src_zone_tol_3d: src_zone_tol,
        do_boundary_intersections: do_boundaries,
        use_uv_classification: use_uv,
        ..PointClassifyOptions::default()
    };
    let result = match objects.uv_trim_preparation() {
        Some(preparation) => point_classify_requested(k, b, f, uv, &mut pc, options, preparation),
        None => point_classify_prepared(k, b, f, uv, &mut pc, options),
    };
    match result {
        Err(
            e @ (SolidError::Unported { .. }
            | SolidError::Cancelled { .. }
            | SolidError::OutOfFuel { .. }
            | SolidError::InvalidInput { .. }
            | SolidError::PortInvariant { .. }
            | SolidError::PreparationRequired { .. }),
        ) => Err(e),
        // (status ignored, as upstream)
        Ok(()) | Err(_) => Ok(pc.point_class().code()),
    }
}

/// The `Point3DClassify` test of `SmTLSPointFace::SolveIt`: classify `point`
/// against the face within `tol` (boundary intersections on), retrying within
/// `100 * tol` when that fails; `false` when both fail or the class is not
/// `SM_PC_FACE`.
///
/// `SmFace::Point3DClassify` is [`crate::query::face::p1::point_3d_classify`] on a
/// copy of the B-rep [`TopologyObjects::face_entity`] names (the solver holds its
/// objects shared; upstream's `const` member may add UV trim curves and a trimmed
/// surface cache to the B-rep, which the copy does not keep). Both tries classify on
/// the same copy, as upstream's on the same face.
pub fn face_classifies_on_face<O: Copy + PartialEq>(
    k: &Kernel,
    objects: &dyn TopologyObjects<O>,
    face: O,
    point: Point3,
    tol: f64,
) -> Result<bool> {
    use crate::error::EntityRef;
    use crate::intersect::point_class::PointClassType;
    use crate::query::face::p1::{point_3d_classify, Point3dClassifyOptions};
    if let Some(result) = objects.classifies_on_face(k, face, point, tol) {
        return result;
    }
    let Some((b, f)) = objects.face_entity(face) else {
        // DISPATCH GAP: this adapter cannot resolve the face handle to its `Brep` and
        // `FaceId` (`TopologyObjects::face_entity`).
        return Err(SolidError::unported(
            "SmFace::Point3DClassify",
            "query.face_p1",
        ));
    };
    let mut copy = b.clone_standing_for_self()?;
    let mut pc = PointClassification::<EntityRef>::new(tol);
    let mut classify = |tol: f64, pc: &mut PointClassification<EntityRef>| -> Result<bool> {
        match point_3d_classify(
            k,
            &mut copy,
            f,
            point,
            tol,
            true,
            pc,
            Point3dClassifyOptions::default(),
        ) {
            Ok(()) => Ok(true),
            Err(
                e @ (SolidError::Unported { .. }
                | SolidError::Cancelled { .. }
                | SolidError::OutOfFuel { .. }),
            ) => Err(e),
            Err(_) => Ok(false),
        }
    };
    if !classify(tol, &mut pc)? && !classify(tol * 100.0, &mut pc)? {
        return Ok(false);
    }
    Ok(pc.point_class() == PointClassType::Face)
}
