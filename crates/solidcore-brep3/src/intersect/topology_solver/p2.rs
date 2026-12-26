// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::topology_solver::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep1::intersect::topology_solver::p2::*;
pub(crate) use ::solidcore_brep2::intersect::topology_solver::p2::*;
use crate::methods::*;

use super::p1::TopologyObjects;
use super::p1::{self, best_answer_so_far, no_object, CurveRef};
use super::p1::LocalSolverKind;
use crate::curve::curve::Curve;
use crate::error::intersect::IntersectFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::{
    GlobalSolve, OperationCategory, SolutionRequested, SolverOperation,
};
use crate::geom::object::{Shape, ShapeMember};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::solution_array::{Solution, SolutionArray, SolutionType, SortKey};
use crate::geom::tol::{are_same, zone_tol3d};
use crate::geom::tree::{AuxDataType, Tree, TreeOwner};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec2};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::query::face::p2 as qf2;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::surface::trim_srf_cache::POINT_CLASS_UNKNOWN;

pub const OP_LOCAL: &str = "intersect::topology_solver::p2::TopologySolver::local_solve_branch";
pub const OP_VF: &str = "intersect::topology_solver::p2::LocalSolver::solve_vertex_face";
pub const OP_CV: &str = "intersect::topology_solver::p2::LocalSolver::solve_curve_vertex";

/// (not upstream, #26758) A straight query of an intersection solve: the segment
/// between the line's ends over the solved interval, and the slack its answers may
/// have beyond `tolerance_3d` and the solved object's own tolerance.
pub struct QuerySegment {
    pub ends: [Point3; 2],
    /// The query curve's zone tolerance (its edge's, face's or the default zone the
    /// curve/face solve classifies with), plus the kernel's default zone tolerance (what
    /// a curve/vertex solve's zone may add), plus twice the rounding enclosure of the
    /// computed ends ([`crate::curve::line::Line::segment_over`]).
    pub slack: f64,
}

/// (not upstream, #26758) The sum of the tolerances an answer of the segment cull may
/// have, a negative one counted as zero; `None` when one is NaN or infinite, so the
/// caller keeps the object for its exact solve rather than cull on a value it cannot
/// trust.
pub fn sum_of_tolerances(tolerances: &[f64]) -> Option<f64> {
    if tolerances.iter().any(|t| !t.is_finite()) {
        return None;
    }
    let sum = tolerances.iter().map(|t| t.max(0.0)).sum::<f64>();
    sum.is_finite().then_some(sum)
}

pub fn segment_meets_box(segment: [Point3; 2], bbox: &Extent3d, tol: f64) -> bool {
    let [start, end] = segment;
    let (lo, hi) = (bbox.min(), bbox.max());
    let values = [
        start.x, start.y, start.z, end.x, end.y, end.z, lo.x, lo.y, lo.z, hi.x, hi.y, hi.z, tol,
    ];
    if values.iter().any(|v| !v.is_finite()) || lo.x > hi.x || lo.y > hi.y || lo.z > hi.z {
        return true;
    }
    let scale = values.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
    let margin = tol.max(0.0) + 64.0 * f64::EPSILON * scale;
    let (mut enter, mut leave) = (0.0_f64, 1.0_f64);
    for (from, to, low, high) in [
        (start.x, end.x, lo.x, hi.x),
        (start.y, end.y, lo.y, hi.y),
        (start.z, end.z, lo.z, hi.z),
    ] {
        let (low, high) = (low - margin, high + margin);
        let step = to - from;
        if step == 0.0 {
            if from < low || from > high {
                return false;
            }
            continue;
        }
        let (a, b) = ((low - from) / step, (high - from) / step);
        // finite ends far apart (near the double range) can overflow the step or the
        // parameters: what cannot be told is kept, as for input that is not finite
        if !step.is_finite() || !a.is_finite() || !b.is_finite() {
            return true;
        }
        enter = enter.max(a.min(b));
        leave = leave.min(a.max(b));
        // the parameters' rounding is far below the margin's share of the segment
        if enter > leave + 1e-12 {
            return false;
        }
    }
    true
}

/// The error for a silhouette with no UV curve at its index: `face_silhouettes` returns
/// copies of the trimmed 3D and UV silhouettes the kernel itself built, one UV curve per
/// 3D curve.
pub fn no_silhouette_uv(operation: &'static str) -> SolidError {
    SolidError::intersect(
        operation,
        IntersectFailure::Defect {
            why: "the face's trimmed silhouettes have fewer UV curves than 3D curves, though \
                  the trimming gives each 3D piece its UV piece",
        },
    )
}

pub const OP_EV: &str = "intersect::topology_solver::p2::LocalSolver::solve_edge_vertex";
pub const OP_CF: &str = "intersect::topology_solver::p2::LocalSolver::solve_curve_face";
pub const OP_EF: &str = "intersect::topology_solver::p2::LocalSolver::solve_edge_face";
pub const OP_FF: &str = "intersect::topology_solver::p2::LocalSolver::solve_face_face";

/// Moves the curve parameter of a curve/face solution behind the surface's two:
/// `[t, u, v]` becomes `[u, v, t]` (a solution holds `MAX_PARAMS` parameters, more than
/// three, so the pattern always matches).
pub fn swap_curve_surface_parameters<O>(solution: &mut Solution<O>) {
    let [a, b, c, ..] = &mut solution.start.parameters;
    (*a, *b, *c) = (*b, *c, *a);
    if solution.solution_type == SolutionType::RangeOfValues {
        let [a, b, c, ..] = &mut solution.end.parameters;
        (*a, *b, *c) = (*b, *c, *a);
    }
}

pub fn name_curve_face<O: Copy + PartialEq>(
    solution: &mut Solution<O>,
    objects: [Option<O>; 2],
    surface: O,
    face: O,
) {
    solution.objects[0] = if objects[0] == Some(surface) {
        Some(face)
    } else {
        objects[0]
    };
    solution.objects[1] = if objects[1] == Some(surface) {
        Some(face)
    } else {
        objects[1]
    };
    solution.num_objects = 2;
    solution.num_variables = 3;
}

/// The start ends of `pSurface->GlobalPointSolve(domain, SM_SO_INTERSECT, point, tol,
/// NULL, SM_SR_ALL, ..)` with the surface cache's point test switched off.
fn point_test_off_starts(
    kernel: &Kernel,
    surface: &Surface,
    face_domain: &Extent2d,
    point: Point3,
    tol: f64,
) -> Result<Vec<crate::geom::solution_array::SolutionEnd>> {
    let solutions = surface.global_point_solve_point_test_off::<NoObject>(
        kernel,
        Some(NoObject),
        face_domain,
        SolverOperation::Intersect,
        point,
        tol,
        None,
        SolutionRequested::All,
    )?;
    Ok(solutions.as_slice().iter().map(|s| s.start).collect())
}

pub fn untrimmed_range_endpoints<O>(
    kernel: &Kernel,
    surface: &Surface,
    _surface_handle: O,
    face_domain: &Extent2d,
    start: Point3,
    end: Point3,
    tol: f64,
) -> Result<Option<(Vec2, Vec2)>> {
    // Upstream switches the surface cache's point test off around both solves
    // (`SmTemporaryChangeValue` on `m_bPointTestEnabled`), so every point solution is
    // kept without classifying it against the face's trim boundaries.
    let first = point_test_off_starts(kernel, surface, face_domain, start, tol)?;
    let Some(s) = first.first() else {
        return Ok(None); // error - something is wrong here - quit
    };
    let uv_start = Vec2::new(s.param(0)?, s.param(1)?);
    let second = point_test_off_starts(kernel, surface, face_domain, end, tol)?;
    let Some(e) = second.first() else {
        return Ok(None);
    };
    Ok(Some((uv_start, Vec2::new(e.param(0)?, e.param(1)?))))
}

pub struct ShapeTreeViews<O> {
    vertices: Tree<O>,
    curves: Tree<O>,
    surfaces: Tree<O>,
}

impl<O: SolutionObject> ShapeTreeViews<O> {
    pub fn new(objects: &dyn TopologyObjects<O>, shape: &Shape) -> Result<Self> {
        Ok(Self {
            vertices: shape
                .vertex_tree()
                .map_objects(|key| objects.shape_geometry_object(ShapeMember::Vertex(key)))?,
            curves: shape
                .curve_tree()
                .map_objects(|key| objects.shape_geometry_object(ShapeMember::Edge(key)))?,
            surfaces: shape
                .surface_tree()
                .map_objects(|key| objects.shape_geometry_object(ShapeMember::Face(key)))?,
        })
    }
    pub fn views(&self) -> TopologyTrees<'_, O> {
        TopologyTrees {
            vertices: &self.vertices,
            curves: &self.curves,
            surfaces: &self.surfaces,
        }
    }
}

pub fn valid_point_operation(op: SolverOperation) -> bool {
    matches!(
        op,
        SolverOperation::Minimize
            | SolverOperation::Maximize
            | SolverOperation::Rayfire
            | SolverOperation::ProjectedMinimize
            | SolverOperation::ProjectedMaximize
            | SolverOperation::SignedDirectedMinimize
            | SolverOperation::Signed3dDirectedMinimize
            | SolverOperation::DirectedMinimize
            | SolverOperation::DirectedMaximize
            | SolverOperation::Intersect
            | SolverOperation::Normalize
    )
}

pub fn valid_curve_operation(op: SolverOperation, wireframe: bool) -> bool {
    (valid_point_operation(op) && op != SolverOperation::Rayfire)
        || (wireframe && op == SolverOperation::IntersectWireframe)
}

pub fn point_tree<O: Copy + PartialEq>(point: Point3) -> Tree<O> {
    Tree::from_point(point, 0.0, true)
}

pub fn curve_tree<O: SolutionObject>(
    k: &Kernel,
    curve: CurveRef<'_, O>,
    interval: &Extent1d,
) -> Result<Tree<O>> {
    const OP: &str = "intersect::topology_solver::p2::curve_tree";
    let mut tree = point_tree(Point3::new(0.0, 0.0, 0.0));
    let bbox = curve
        .curve
        .calculate_bounding_box(
            k,
            interval,
            BoundingBoxRequest {
                normal: true,
                ..BoundingBoxRequest::default()
            },
            true,
        )?
        .normal
        .ok_or_else(|| {
            SolidError::intersect(
                OP,
                IntersectFailure::Defect {
                    why: "the curve's box came back without the normal box, though every \
                          curve kind's box fills the boxes asked for and it was asked for",
                },
            )
        })?;
    // `point_tree` above built a one-node tree whose node holds one object-list item
    let one_node_tree = || {
        SolidError::intersect(
            OP,
            IntersectFailure::Defect {
                why: "the one-node point tree just built has no top node or no object list",
            },
        )
    };
    let root = tree.top_node().ok_or_else(one_node_tree)?;
    tree.node_mut(root)?.bbox = bbox;
    let list = tree.node(root)?.list_head().ok_or_else(one_node_tree)?;
    let item = tree.list_mut(list)?;
    item.bbox = bbox;
    item.object = Some(curve.handle);
    Ok(tree)
}

pub fn rewrite_endpoint_solutions<O: SolutionObject>(
    solutions: &mut SolutionArray<O>,
    curve: O,
    parameter: f64,
) {
    for i in 0..solutions.len() {
        if let Some(solution) = solutions.get_mut(i) {
            if solution.num_objects == 1 && solution.num_variables == 2 {
                solution.num_objects = 2;
                solution.objects[1] = solution.objects[0];
                solution.objects[0] = Some(curve);
                solution.start.parameters[2] = solution.start.parameters[1];
                solution.start.parameters[1] = solution.start.parameters[0];
                solution.start.parameters[0] = parameter;
                solution.num_variables = 3;
            }
        }
    }
}
