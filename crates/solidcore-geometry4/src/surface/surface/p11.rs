// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p11` has in this crate, besides all that the crates below have under this name.


use crate::curve::crv_on_surf::CONTINUITY_ANGLE;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd, TerminationReason};
use crate::geom::pseudo_box::{Projection, PseudoBox};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::tree::{NodeData, NodeId, Tree};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::math::{max2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface_cache::p1::BezierPatch;

use super::p1::surface_to_evaluate;
use super::p2::original_surface;
use super::p2::set_up_breaks;
use super::p5::DropPointOptions;

pub const OP_LSI: &str = "surface::surface::p11::Surface::local_surface_intersect";
pub const OP_CS: &str = "surface::surface::p11::CsGlobalSolver::local_solve_branch";
pub const OP_SS: &str = "surface::surface::p11::SsGlobalSolver::local_solve_branch";
pub const OP_LIFT: &str = "surface::surface::p11::Surface::lift_curve";
pub const OP_ISB: &str = "surface::surface::p11::Surface::intersect_surface_boundaries";

/// The deepest `LocalSurfaceIntersect` self call accepted (upstream reaches 1).
pub const MAX_RECURSION: usize = 16;

/// Three degrees, in radians (`3.0 * SM_PI / 180.0`).
pub fn three_degrees() -> f64 {
    3.0 * PI / 180.0
}

// ---- calls into units that are not ported yet ------------------------------------------------

/// What `sm_IntersectSrfBndryCrv` finds: the surface point and the iso curve
/// parameter (the deviation and tangency flag are not read by this unit).
#[derive(Debug, Clone, Copy)]
pub struct BoundaryHit {
    pub uv: Point2,
    pub t: f64,
}

// ---- LocalSurfaceIntersect -------------------------------------------------------------------

/// A surface/surface intersection point found by [`Surface::local_surface_intersect`]
/// (upstream's `rSolution`: four variables, single valued).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceIntersection {
    /// `m_vStart[0..2]`: the point on this surface.
    pub uv: Point2,
    /// `m_vStart[2..4]`: the point on the other surface.
    pub other_uv: Point2,
    /// `m_vStart.m_dSolutionValue`: the distance between the two surface points.
    pub deviation: f64,
}

/// The optional arguments of [`Surface::local_surface_intersect`].
#[derive(Debug, Clone, Copy, Default)]
pub struct LocalSurfaceIntersectOptions {
    /// `cpOptPlaneNormal`: the solution lies on the plane through the guess points
    /// with this normal (else the cross product of the surface normals, recomputed
    /// while iterating: steepest descent).
    pub plane_normal: Option<Vec3>,
    /// `cpOptPreviousUV`: the previous point on this surface when stepping, so a
    /// boundary solution right next to it is not preferred.
    pub previous_uv: Option<Point2>,
    /// `bDoBoundaryTesting`: look for intersections with the surfaces' boundaries.
    pub do_boundary_testing: bool,
}

/// `sSolutionVector[..]` as `Point2`s.
pub fn split(sv: &[f64; 4]) -> (Point2, Point2) {
    (Point2::new(sv[0], sv[1]), Point2::new(sv[2], sv[3]))
}

/// The four parameters of a local solve's solution vector.
pub fn four(x: &[f64]) -> Result<[f64; 4]> {
    match x {
        [a, b, c, d, ..] => Ok([*a, *b, *c, *d]),
        _ => Err(SolidError::surface(
            OP_LSI,
            SurfaceFailure::Defect {
                why: "the local solve returned fewer than four values, though its solution \
                      has the length of the four-value guess it starts from",
            },
        )),
    }
}

/// The intervals of the two UV domains (`SmExtentNd(4)`).
pub fn intervals(uv_domain: &Extent2d, other_uv_domain: &Extent2d) -> ExtentNd {
    let mut ivls = ExtentNd::new(4);
    let values = [
        Extent1d::from_min_max(uv_domain.min().x, uv_domain.max().x),
        Extent1d::from_min_max(uv_domain.min().y, uv_domain.max().y),
        Extent1d::from_min_max(other_uv_domain.min().x, other_uv_domain.max().x),
        Extent1d::from_min_max(other_uv_domain.min().y, other_uv_domain.max().y),
    ];
    for (i, ivl) in values.into_iter().enumerate() {
        if let Some(slot) = ivls.get_mut(i) {
            *slot = ivl;
        }
    }
    ivls
}

// ---- the global solvers' local solves -------------------------------------------------------

/// `SmContinuityType` order (`<=` compares the upstream values).
pub const fn ct(c: ContinuityType) -> i32 {
    c as i32
}

/// Copies the node ids of `branch` into `solution.nodes[0..2]`.
pub fn set_nodes<O>(solution: &mut Solution<O>, branch: &Branch) {
    for (slot, id) in solution
        .nodes
        .iter_mut()
        .zip(branch.iter().copied())
        .take(2)
    {
        *slot = id;
    }
}

/// The tight box test of the signed directed solves: the first box, grown by
/// `tol`, and the second projected along `vector` are disjoint
/// (`AreProjectDisjoint(.., SM_PT_PARALLEL, &center, &m_cpOptVectors[0], NULL)`).
pub fn project_disjoint(first: &PseudoBox, second: &PseudoBox, tol: f64, vector: Vec3) -> bool {
    let mut tmp = *first;
    tmp.expand_absolute(tol);
    let proj_point = tmp.evaluate(0.5, 0.5, 0.5);
    let proj = Projection::Parallel {
        point: proj_point,
        normal: vector,
    };
    tmp.are_project_disjoint(second, &proj)
}

/// `m_cpOptVectors[0]` (upstream dereferences `NULL` without vectors).
pub fn first_vector(op: &'static str, vectors: &[Vec3]) -> Result<Vec3> {
    vectors
        .first()
        .copied()
        .ok_or_else(|| SolidError::invalid_input(op, "signed directed solve without a vector"))
}

/// The minimize cull of both local solves: the boxes, each grown by half of the best
/// distance so far plus the tolerance, are disjoint.
pub fn best_answer_disjoint(first: &PseudoBox, second: &PseudoBox, best_sq: f64, tol: f64) -> bool {
    let mut b1 = *first;
    let mut b2 = *second;
    b1.expand_absolute((sqrt(best_sq) + tol) / 2.0);
    b2.expand_absolute((sqrt(best_sq) + tol) / 2.0);
    b1.are_disjoint(&b2, None)
}

/// A patch domain limited to a solve domain, with its `u` and `v` side continuities.
pub type LimitedDomain = (Extent2d, [ContinuityType; 2], [ContinuityType; 2]);

/// The patch domain limited to the solve domain with the patch side continuities
/// (sides on the solve domain's boundary become discontinuous); `None` when the
/// limited domain has a zero length side (no work), and, as the fork (WR-663;
/// tangency-labs/smlib 21dcf69), also when the patch lies outside the solve domain.
pub fn limit_domain(
    patch_domain: Extent2d,
    solve_domain: &Extent2d,
    mut u_conts: [ContinuityType; 2],
    mut v_conts: [ContinuityType; 2],
) -> Result<Option<LimitedDomain>> {
    let mut domain = patch_domain;
    if solve_domain.min().x >= domain.min().x {
        u_conts[0] = ContinuityType::Discontinuous;
    }
    if solve_domain.max().x <= domain.max().x {
        u_conts[1] = ContinuityType::Discontinuous;
    }
    if solve_domain.min().y >= domain.min().y {
        v_conts[0] = ContinuityType::Discontinuous;
    }
    if solve_domain.max().y <= domain.max().y {
        v_conts[1] = ContinuityType::Discontinuous;
    }
    if !domain.is_contained_by(solve_domain, EFF_ZERO) {
        // (SE: SmExtent2d::Intersect's status is ignored upstream, which leaves the
        // domain; a failure is no work)
        match ignored(domain.intersect(solve_domain))? {
            Some(d) => domain = d,
            None => return Ok(None),
        }
        // Check for zero in either domain bound
        if are_same(domain.max().x, domain.min().x) || are_same(domain.max().y, domain.min().y) {
            return Ok(None);
        }
    }
    Ok(Some((domain, u_conts, v_conts)))
}

/// One boundary iso curve solve of `SmSSGlobalSolver::LocalSolve`: which surface's
/// patch side (`own`), in which direction.
#[derive(Debug, Clone, Copy)]
pub enum Side4 {
    /// Surface 1, constant `u`.
    U1,
    /// Surface 1, constant `v`.
    V1,
    /// Surface 2, constant `u`.
    U2,
    /// Surface 2, constant `v`.
    V2,
}

/// The handles of the boundary curves in their curve/curve intersection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoundaryCurveHandle(pub u8, pub Extent1d);

impl SolutionObject for BoundaryCurveHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }

    fn natural_interval(&self) -> Option<Extent1d> {
        Some(self.1)
    }
}
