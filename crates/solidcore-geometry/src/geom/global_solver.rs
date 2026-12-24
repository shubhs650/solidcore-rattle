// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::global_solver` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::global_solver::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::context::ProofWork;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_closest_point, point_project_to_plane};
use crate::geom::solution_array::{
    Contact, EndClass, OwnDomains, ParameterDomains, Solution, SolutionArray, SolutionObject,
    SolutionType, SortKey,
};
use crate::geom::tol::is_zero;
use crate::geom::tree::{AuxDataType, NodeData, NodeId, Tree, TreeNode};
use crate::geom::vector3d::sqrt;
use crate::kernel::Kernel;
use crate::math::{max2, max3, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, UNDEF_DOUBLE};

/// Methods of [`GlobalSolver`] that need more than its own crate has.
pub trait GlobalSolverInGeometry<'t, O: SolutionObject>: Sized {
    #[must_use]
    fn new_with_kernel(k: &Kernel) -> Self;
    #[must_use]
    fn with_tree_and_kernel(k: &Kernel, tree: &'t Tree<O>, num_variables: usize) -> Self;
    #[must_use]
    fn with_trees_and_kernel(
        k: &Kernel,
        tree1: &'t Tree<O>,
        tree2: &'t Tree<O>,
        num_variables: usize,
    ) -> Self;
    fn branch_may_contain_answers(&self, branch: &Branch) -> Result<bool>;
    fn surface_projected_may_contain_answers(
        &self,
        branch: &Branch,
        owner: Option<(&Kernel, Option<&CrvOnSurf>)>,
    ) -> Result<bool>;
}

impl<'t, O: SolutionObject> GlobalSolverInGeometry<'t, O> for GlobalSolver<'t, O> {
    /// [`GlobalSolver::new`] with [`GlobalSolver::fixes`] and [`GlobalSolver::cancel`]
    /// copied from `k`.
    #[must_use]
    fn new_with_kernel(k: &Kernel) -> Self {
        let mut s = Self::new();
        s.fixes = k.fixes;
        s.cancel.clone_from(&k.cancel);
        s
    }

    /// [`GlobalSolver::with_tree`] with [`GlobalSolver::fixes`] and
    /// [`GlobalSolver::cancel`] copied from `k`.
    #[must_use]
    fn with_tree_and_kernel(k: &Kernel, tree: &'t Tree<O>, num_variables: usize) -> Self {
        let mut s = Self::with_tree(tree, num_variables);
        s.fixes = k.fixes;
        s.cancel.clone_from(&k.cancel);
        s
    }

    /// [`GlobalSolver::with_trees`] with [`GlobalSolver::fixes`] and
    /// [`GlobalSolver::cancel`] copied from `k`.
    #[must_use]
    fn with_trees_and_kernel(
        k: &Kernel,
        tree1: &'t Tree<O>,
        tree2: &'t Tree<O>,
        num_variables: usize,
    ) -> Self {
        let mut s = Self::with_trees(tree1, tree2, num_variables);
        s.fixes = k.fixes;
        s.cancel.clone_from(&k.cancel);
        s
    }

    /// `SmGlobalSolver::BranchMayContainAnswers`: false when the node boxes of
    /// `branch` prove that it holds no answer for the operation.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a null tree or node of `branch`, more than
    /// [`MAX_SOLVER_TREES`] trees or a missing optional vector;
    /// [`SolidError::Unported`] for a surface-projected intersection that needs
    /// the curve-on-surface owner.
    fn branch_may_contain_answers(&self, branch: &Branch) -> Result<bool> {
        // No natural optimization for single tree operations.
        // You'll have to do this by subclassing.
        if self.num_trees == 1 {
            return Ok(true);
        }
        self.check_num_trees("geom::global_solver::GlobalSolver::branch_may_contain_answers")?;
        let tol = self.tolerance_3d;

        // for each kind of Solver operation - return either TRUE=There may be solutions in this branch or FALSE=No Solutions
        match self.operation {
            SolverOperation::Intersect | SolverOperation::IntersectionTest => {
                for i in 0..self.num_trees.saturating_sub(1) {
                    let mut bbox = self.bbox(branch, i)?;
                    bbox.expand_absolute(tol);

                    for j in i + 1..self.num_trees {
                        let bbox2 = self.bbox(branch, j)?;
                        if bbox.are_disjoint(&bbox2, 0.0) {
                            return Ok(false); // No answers in this branch
                        }
                    }
                }
                Ok(true) // possible answers in this branch
            }

            SolverOperation::Minimize => {
                let b0 = self.bbox(branch, 0)?;
                let b1 = self.bbox(branch, 1)?;
                let min_dist_sq = b0.min_distance_squared(&b1);
                if min_dist_sq > self.best_answer_so_far_sq
                    && sqrt(min_dist_sq) - self.cull_tolerance() > sqrt(self.best_answer_so_far_sq)
                {
                    return Ok(false); // no answers in this branch
                }
                Ok(true) // possible answers in this branch
            }

            SolverOperation::Maximize => {
                let b0 = self.bbox(branch, 0)?;
                let b1 = self.bbox(branch, 1)?;
                let max_dist_sq = b0.max_distance_squared(&b1);
                if max_dist_sq < self.best_answer_so_far_sq
                    && sqrt(max_dist_sq) + tol < sqrt(self.best_answer_so_far_sq)
                {
                    return Ok(false); // no answers in this branch
                }
                Ok(true) // possible answers in this branch
            }

            SolverOperation::AtDistance => {
                let b0 = self.bbox(branch, 0)?;
                let b1 = self.bbox(branch, 1)?;
                let max_dist_sq = b0.max_distance_squared(&b1);
                if max_dist_sq < self.at_distance_sq
                    && sqrt(max_dist_sq) - tol < sqrt(self.at_distance_sq)
                {
                    return Ok(false); // no answers in this branch
                }
                let min_dist_sq = b0.min_distance_squared(&b1);
                if min_dist_sq > self.at_distance_sq
                    && sqrt(min_dist_sq) + tol > sqrt(self.at_distance_sq)
                {
                    return Ok(false); // no answers in this branch
                }
                Ok(true) // may be answers
            }

            SolverOperation::ProjectedMinimize
            | SolverOperation::ProjectedMaximize
            | SolverOperation::ProjectedIntersect
            | SolverOperation::RotatedProjectedIntersect
            | SolverOperation::PerspectiveIntersect => self.projected_may_contain_answers(branch),

            // If we are doing a directed minimization we can use the bounding
            // box information to eliminate additional comparisons
            SolverOperation::DirectedMinimize
            | SolverOperation::SignedDirectedMinimize
            | SolverOperation::DirectedMaximize => self.directed_may_contain_answers(branch),

            SolverOperation::SignedPivotMinimize => {
                // First, find projected distance from pivot pt to each center of bounding spheres.
                // If the difference of those two distances is greater than the sum of
                // the two radii, we can determine that no solutions will come from these two nodes.
                let s1 = self.bbox(branch, 0)?.sphere_bound();
                let s2 = self.bbox(branch, 1)?.sphere_bound();
                let v0 = self.opt_vector(0)?;
                let v1 = self.opt_vector(1)?;
                let vec1 = v0.cross(s1.center - v1).cross(v0);
                let vec2 = v0.cross(s2.center - v1).cross(v0);
                let sum_radius = s1.radius + s2.radius;
                if (vec1.length() - vec2.length()).abs() - tol > sum_radius {
                    return Ok(false); // These two nodes can not solve this pivot minimization
                }
                Ok(true) // possible answers in this branch
            }

            // Doing a ray firing - minimization of intersections along a vector.
            SolverOperation::Rayfire => self.rayfire_may_contain_answers(branch),

            SolverOperation::Signed3dDirectedMinimize => {
                let s1 = self.bbox(branch, 0)?.sphere_bound();
                let s2 = self.bbox(branch, 1)?.sphere_bound();
                let line_pnt = s1.center;
                let line_vec = self.opt_vector(0)?;
                let param = line_closest_point(line_pnt, line_vec, s2.center);
                let cl_pnt = line_pnt + param * line_vec;
                let dist = cl_pnt.distance(s2.center);
                let sum_radius = s1.radius + s2.radius;
                // If two spheres don't intersect as projected along the vector
                // return FALSE.
                if dist > sum_radius + tol {
                    return Ok(false); // No answers in this branch
                }

                let vec = cl_pnt - s1.center;
                let mut dist_to = vec.length();
                if vec.dot(line_vec) < 0.0 {
                    dist_to = -dist_to;
                }
                let min_dist = dist_to - s1.radius - s2.radius - tol;
                if min_dist * min_dist.abs() > self.best_answer_so_far_sq {
                    return Ok(false); // No answers in this branch
                }
                Ok(true) // possible answers in this branch
            }

            SolverOperation::SurfaceProjectedIntersect => {
                self.surface_projected_may_contain_answers(branch, None)
            }

            // SM_SO_NORMALIZE, SM_SO_FIND: no optimization here yet.
            // SM_SO_PROJECTED_TANGENT_THROUGH_POINT: the point could be arbitrarily
            // far from the curve, so no kind of boxing will work.
            // The rest are not handled yet (upstream: ERR(SM_ERR), a message only).
            // No special knowledge: can't rule out solutions in this branch.
            SolverOperation::Normalize
            | SolverOperation::Find
            | SolverOperation::ProjectedTangentThroughPoint
            | SolverOperation::IntersectWireframe
            | SolverOperation::Signed3dDirectedMaximize
            | SolverOperation::AngleMinimize
            | SolverOperation::SignedAngleMinimize
            | SolverOperation::ProjectedTangency => Ok(true),
        }
    }

    /// The box and offset-box tests of `BranchMayContainAnswers` for
    /// [`SolverOperation::SurfaceProjectedIntersect`].
    ///
    /// `owner` resolves the second tree's owner object (upstream
    /// `SM_CAST_PTR(SmCrvOnSurf, apBranch[1]->GetOwnerObject())`): the kernel and
    /// the second curve as a curve on a surface (`None` when it is not one). The
    /// base solver cannot reach the curve and passes `None`; the curve/curve
    /// solver passes its curves.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a null node, an owner object that `owner`
    /// does not resolve, or span data that is not curve data; the errors of the
    /// curve-on-surface evaluations upstream would leave its first sample
    /// undefined with; [`SolidError::Unported`] from those evaluations.
    fn surface_projected_may_contain_answers(
        &self,
        branch: &Branch,
        owner: Option<(&Kernel, Option<&CrvOnSurf>)>,
    ) -> Result<bool> {
        const OP: &str = "geom::global_solver::GlobalSolver::branch_may_contain_answers";
        let tol = self.tolerance_3d;

        // If the boxes actually intersect, then we can return True.
        // If they don't, we have to look at the surface offsets.
        let mut bbox1 = self.bbox(branch, 0)?;
        bbox1.expand_absolute(tol);
        let bbox2 = self.bbox(branch, 1)?;

        let min_dist = bbox1.min_distance(&bbox2);
        // If the min dist is 0, then they overlap.
        if min_dist < tol {
            return Ok(true);
        }

        // Now we have to see about offsetting sBBox2 along the surface normal.
        // We can find a reasonable offset distance by comparing BBoxes.
        let max_dist = bbox1.max_distance(&bbox2);

        // If we create a new box by offsetting the surface-curve points
        // along the normal by both the min and max distances,
        // then we will catch any case that could 'intersect'.
        // But we have to sample the surface curve.
        let node2 = branch
            .get(1)
            .copied()
            .flatten()
            .ok_or_else(|| null_node(OP))?;
        if self.tree(1)?.node_owner_object(node2)?.is_none() {
            return Ok(false);
        }
        let Some((k, cos)) = owner else {
            return Err(SolidError::InvalidInput {
                operation: OP,
                reason: "the base solver cannot reach the second tree's owner curve",
            });
        };
        let Some(cos) = cos else {
            return Ok(false);
        };

        // Get the vector from the surface box to the 3d curve box.
        // We'll use that to decide which surface normal (+/-) to use.
        let diff_vec = bbox1.mid() - bbox2.mid();

        let tree2 = self.tree(1)?;
        let node = tree2.node(node2)?;
        if matches!(node.data, NodeData::None) {
            return Ok(false);
        }
        let ivl2 = *tree2.curve_aux(node)?.interval();

        let mut off_box = Extent3d::new();
        // Upstream's out-parameters keep their previous value when an
        // evaluation fails (its status is ignored).
        let mut srf_pt: Option<Point3> = None;
        let mut norm: Option<Vec3> = None;

        let num_samples: u32 = 10;
        let d_num_samples = f64::from(num_samples);
        for ii in 0..=num_samples {
            let frac = f64::from(ii) / d_num_samples;
            let t = ivl2.evaluate(frac);
            match cos.evaluate_point(k, t) {
                Ok(p) => srf_pt = Some(p),
                Err(e) if e.is_unported_or_cancelled() || srf_pt.is_none() => return Err(e),
                Err(_) => {}
            }
            match cos.evaluate_surface_normal(k, t, false) {
                Ok(eval) => norm = Some(eval.normal),
                Err(e) if e.is_unported_or_cancelled() || norm.is_none() => return Err(e),
                Err(_) => {}
            }
            let (Some(pt), Some(n)) = (srf_pt, norm.as_mut()) else {
                return Err(null_node(OP));
            };
            if n.dot(diff_vec) < 0.0 {
                *n *= -1.0;
            }
            let n = *n;

            off_box.add_point(pt + min_dist * n);
            off_box.add_point(pt + max_dist * n);
        }

        // Expand offset box to account for sampling.
        off_box.expand_absolute(2.0 * tol);

        if off_box.are_disjoint(&bbox1, 0.0) {
            return Ok(false);
        }

        Ok(true) // possible answers in this branch
    }
}

/// `SmGlobalSolver::Subdivide`: two branches that replace the node chosen by
/// [`GlobalSolve::find_best_subdivision_node`] with its first and second
/// child (in swapped order when it asks for that).
///
/// # Errors
///
/// Errors of [`GlobalSolve::find_best_subdivision_node`]; [`SolidError::InvalidInput`]
/// for a null node of `original`.
pub fn subdivide<'t, O, S>(solver: &S, original: &Branch) -> Result<(Branch, Branch)>
where
    O: SolutionObject + 't,
    S: GlobalSolve<'t, O> + ?Sized,
{
    let (best, swap_traversal_order) = solver.find_best_subdivision_node(original)?;
    let base = solver.solver();
    base.check_num_trees("geom::global_solver::subdivide")?;

    // Do default subdivision
    let mut child_branch1: Branch = [None; MAX_SOLVER_TREES];
    let mut child_branch2: Branch = [None; MAX_SOLVER_TREES];
    for i in 0..base.num_trees {
        if let (Some(c1), Some(c2), Some(o)) = (
            child_branch1.get_mut(i),
            child_branch2.get_mut(i),
            original.get(i),
        ) {
            *c1 = *o;
            *c2 = *o;
        }
    }

    // Now make two subbranches take the children of the subdivision node.
    let node = base.branch_node(original, best)?;
    let mut first = node.child1;
    let mut second = node.child2;

    // If we need to swap the traversal order to take Child2 first
    if swap_traversal_order {
        std::mem::swap(&mut first, &mut second);
    }
    if let (Some(c1), Some(c2)) = (child_branch1.get_mut(best), child_branch2.get_mut(best)) {
        *c1 = first;
        *c2 = second;
    }

    Ok((child_branch1, child_branch2))
}

/// `SmGlobalSolver::SolveBranch`, the base behaviour of
/// [`GlobalSolve::solve_branch`] (callable from an override): culls `branch`,
/// locally solves it when ready and recurses into its subdivisions, all through
/// `solver`'s hooks.
///
/// # Errors
///
/// Those of the hooks; [`SolidError::InvalidInput`] past `MAX_SOLVE_DEPTH + 1`
/// nested calls.
pub fn solve_branch<'t, O, S>(solver: &mut S, branch: &Branch) -> Result<()>
where
    O: SolutionObject + 't,
    S: GlobalSolve<'t, O> + ?Sized,
{
    // Actual visits, not node counts: a DAG may revisit a shared subtree.
    // Branch records256 + bounded cull/readiness/ranking/copy/dispatch slots64.
    solver
        .solver()
        .charge_proof(Some(320), "geom::global_solver::solve_branch")?;
    let depth = solver.solver().solve_depth;
    if depth > MAX_SOLVE_DEPTH {
        return Err(SolidError::invalid_input(
            "geom::global_solver::solve_branch",
            "solve nesting exceeds MAX_SOLVE_DEPTH",
        ));
    }
    solver.solver_mut().solve_depth = depth + 1;
    let result = solve_branch_body(solver, branch);
    solver.solver_mut().solve_depth = depth;
    result
}

/// The body of [`solve_branch`] at one nesting level.
fn solve_branch_body<'t, O, S>(solver: &mut S, branch: &Branch) -> Result<()>
where
    O: SolutionObject + 't,
    S: GlobalSolve<'t, O> + ?Sized,
{
    // (not upstream) bound the work: see MAX_SOLVE_BRANCHES
    let s = solver.solver_mut();
    s.branches_visited += 1;
    if (s.branches_visited & 31) == 1 {
        if let Some(token) = &s.cancel {
            token.check("geom::global_solver::solve_branch")?;
        }
    }
    if s.branches_visited > MAX_SOLVE_BRANCHES {
        return Err(SolidError::invalid_input(
            BRANCH_LIMIT_OPERATION,
            BRANCH_LIMIT_REASON,
        ));
    }

    // no more work - these nodes no longer contain possible answer
    if !solver.branch_may_contain_answers(branch)? {
        return Ok(());
    }

    // check for leaf nodes
    if solver.are_ready_for_local_solve(branch)? {
        // make the leafNode/leafNode call to Local solver.
        let needs_more_subdivision = solver.local_solve(branch)?;

        // done with this branch when LocalSolver is done
        if !needs_more_subdivision {
            return Ok(());
        }
    }

    // get the children to this solverNode
    let (child1, child2) = solver.subdivide(branch)?;

    // recurse for each childNode
    solver.solve_branch(&child1)?;
    solver.solve_branch(&child2)
}

/// The overridable interface of a global solver (the virtual methods of
/// `SmGlobalSolver`). Implementors expose their [`GlobalSolver`] state and
/// override the hooks they specialise; the base behaviour of each hook is
/// the inherent method of the same name on [`GlobalSolver`].
pub trait GlobalSolve<'t, O: SolutionObject + 't> {
    /// The solver state.
    fn solver(&self) -> &GlobalSolver<'t, O>;

    /// The solver state, mutable.
    fn solver_mut(&mut self) -> &mut GlobalSolver<'t, O>;

    /// `SmTol::GetZoneTol3d(const SmObject*)` of a non-null solution object (read by
    /// `SmSolution::GetObjectTolerance` in [`GlobalSolve::add_sorted_solution`] for
    /// [`SolverOperation::Rayfire`]). The handles are opaque here: a solver whose
    /// caller can resolve them to their B-rep entities (the topology solver, or a
    /// curve or surface solve given [`ObjectZoneTol`]) overrides this.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] by default (no resolver for the handle).
    fn object_zone_tol_3d(&self, object: O) -> Result<f64> {
        resolve_object_zone_tol_3d(None, object)
    }

    /// `BranchMayContainAnswers`: false when `branch` provably holds no
    /// answer.
    fn branch_may_contain_answers(&mut self, branch: &Branch) -> Result<bool> {
        self.solver().branch_may_contain_answers(branch)
    }

    /// `AreReadyForLocalSolve`: true when `branch` is ready for
    /// [`GlobalSolve::local_solve`].
    fn are_ready_for_local_solve(&self, branch: &Branch) -> Result<bool> {
        self.solver().are_ready_for_local_solve(branch)
    }

    /// `FindBestSubdivisionNode`: the tree index to subdivide and whether to
    /// visit the second child first.
    fn find_best_subdivision_node(&self, branch: &Branch) -> Result<(usize, bool)> {
        self.solver().find_best_subdivision_node(branch)
    }

    /// `Subdivide`: the two child branches of `branch`.
    fn subdivide(&mut self, branch: &Branch) -> Result<(Branch, Branch)> {
        subdivide(self, branch)
    }

    /// `LocalSolve`: solve `branch` locally, adding solutions; returns whether
    /// the branch needs more subdivision.
    fn local_solve(&mut self, branch: &Branch) -> Result<bool> {
        self.solver_mut().local_solve(branch)
    }

    /// `IdenticalSolutions`: how `sol1` and `sol2` relate and, when
    /// identical, which one to keep (`None` for no preference).
    fn identical_solutions(
        &self,
        sol1: &Solution<O>,
        sol2: &Solution<O>,
    ) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
        self.solver().identical_solutions(sol1, sol2)
    }

    /// `SolveBranch`: recursively culls, subdivides and locally solves
    /// `branch`.
    fn solve_branch(&mut self, branch: &Branch) -> Result<()> {
        solve_branch(self, branch)
    }

    /// `SolveIt`: runs the solve described by `request` from the top nodes of
    /// the trees, accumulating into `solutions` (whose existing entries are
    /// kept).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for more than [`MAX_SOLVER_TREES`] trees, a
    /// missing tree or top node, or a null node the traversal would
    /// dereference; errors of the hooks are propagated.
    fn solve_it(
        &mut self,
        request: &SolveRequest<'_>,
        solutions: &mut SolutionArray<O>,
    ) -> Result<()> {
        const OP: &str = "geom::global_solver::GlobalSolve::solve_it";
        let SolveRequest {
            operation,
            solution_requested,
            tolerance_3d,
            best_answer_so_far_sq,
            opt_vectors,
        } = *request;
        let s = self.solver_mut();
        s.reserve_proof_setup(
            operation,
            solution_requested,
            opt_vectors.len(),
            solutions.len(),
        )?;

        // m_bProjectedOperation value from eSolverOperation
        s.projected_operation = matches!(
            operation,
            SolverOperation::SignedDirectedMinimize
                | SolverOperation::DirectedMinimize
                | SolverOperation::ProjectedMinimize
                | SolverOperation::SignedAngleMinimize
                | SolverOperation::DirectedMaximize
                | SolverOperation::ProjectedMaximize
                | SolverOperation::SignedPivotMinimize
                | SolverOperation::Signed3dDirectedMaximize
        );

        // m_eOperationCategory value from eSolverOperation
        s.category = match operation {
            SolverOperation::DirectedMinimize
            | SolverOperation::ProjectedMinimize
            | SolverOperation::Minimize
            | SolverOperation::AngleMinimize
            | SolverOperation::Rayfire => OperationCategory::Minimize,

            SolverOperation::DirectedMaximize
            | SolverOperation::ProjectedMaximize
            | SolverOperation::Maximize => OperationCategory::Maximize,

            SolverOperation::SignedDirectedMinimize
            | SolverOperation::SignedAngleMinimize
            | SolverOperation::SignedPivotMinimize
            | SolverOperation::Signed3dDirectedMinimize
            | SolverOperation::Signed3dDirectedMaximize => OperationCategory::Signed,

            _ => OperationCategory::Other,
        };

        // load input values into this SmGlobalSolver member values
        s.operation = operation;
        s.solution_requested = solution_requested;
        s.best_answer_so_far_sq = best_answer_so_far_sq;
        s.opt_vectors = opt_vectors.to_vec();
        s.tolerance_3d = tolerance_3d;

        // special case dBestAnswerSoFarSq. Not upstream (SCX catalogue 147): every maximising
        // operation starts from 0; upstream left ProjectedMaximize at the "none" sentinel, so
        // no answer could beat it.
        if s.best_answer_so_far_sq == BIG_DOUBLE && s.category == OperationCategory::Maximize {
            s.best_answer_so_far_sq = 0.0;
        }

        // init start branches with tree top nodes
        s.check_num_trees(OP)?;
        let mut start_branch: Branch = [None; MAX_SOLVER_TREES];
        for (i, slot) in start_branch.iter_mut().enumerate().take(s.num_trees) {
            *slot = Some(s.tree(i)?.top_node().ok_or_else(|| null_node(OP))?);
        }

        // bound the SolveBranch recursion (not upstream: see MAX_SOLVE_DEPTH)
        s.check_solve_depth(&start_branch)?;

        // store the output array, execute the solver tree/tree iteration
        std::mem::swap(&mut s.solutions, solutions);
        s.branches_visited = 0;
        let result = self.solve_branch(&start_branch);
        std::mem::swap(&mut self.solver_mut().solutions, solutions);
        result
    }

    /// `AddSortedSolution`: inserts `solution` into the solutions in
    /// `sort_key` order unless it is a `SM_BIG_DOUBLE` solution, a duplicate
    /// (which may replace the stored one) or farther than the tolerance from
    /// the best answer; then combines overlapping (and, when
    /// `combine_contiguous_ranges`, touching) ranges and absorbed points,
    /// keeps only the best for [`SolutionRequested::Single`], and for the
    /// minimising and maximising operations drops trailing solutions not
    /// within tolerance of the first.
    fn add_sorted_solution(
        &mut self,
        solution: &Solution<O>,
        sort_key: SortKey,
        combine_contiguous_ranges: bool,
    ) -> Result<()> {
        self.solver().charge_proof(
            Some(1),
            "geom::global_solver::GlobalSolve::add_sorted_solution",
        )?;
        // skip BigSolutions
        if solution.start.solution_value == BIG_DOUBLE {
            return Ok(());
        }
        self.solver().reserve_proof_single_add(solution)?;

        let s = self.solver_mut();
        let op = s.operation;
        let tol = s.tolerance_3d;

        // locals
        let sol_value = solution.start.solution_value;
        let this_sol_sq = sol_value * sol_value;
        let mut better_than_best = false;
        let mut far_from_best = false;

        // Note, using the squared value for BestAnswer (to avoid sqrt operations?)
        // causes several extra sqrt operations below, so do only one here:
        let best_so_far = sqrt(s.best_answer_so_far_sq.abs());

        // When looking for a best solution - compare this solution to best
        if s.category == OperationCategory::Signed {
            // remember if solution is better than the current best
            let sgn = if sol_value >= 0.0 { 1.0 } else { -1.0 };
            better_than_best = (sgn * this_sol_sq) < s.best_answer_so_far_sq;

            // remember if solution is worse than current best + tolerance
            let sign = if s.best_answer_so_far_sq < 0.0 {
                -1.0
            } else {
                1.0
            };
            let best_ans_with_tol = sign * best_so_far + tol;
            far_from_best = sol_value > best_ans_with_tol;
        }

        // remember Best solution values - cull solutions not within tol of best solution
        if better_than_best {
            s.best_answer_so_far_sq = this_sol_sq;
        } else if far_from_best {
            return Ok(());
        }

        match op {
            SolverOperation::Minimize
            | SolverOperation::DirectedMinimize
            | SolverOperation::ProjectedMinimize
            | SolverOperation::Rayfire => {
                better_than_best = this_sol_sq < s.best_answer_so_far_sq;
                let best_ans_with_tol = best_so_far + tol;
                far_from_best = sol_value > best_ans_with_tol;
            }
            SolverOperation::Maximize
            | SolverOperation::DirectedMaximize
            | SolverOperation::ProjectedMaximize => {
                better_than_best = this_sol_sq > s.best_answer_so_far_sq;
                let best_ans_with_tol = best_so_far - tol;
                far_from_best = sol_value < best_ans_with_tol;
            }
            _ => {}
        }

        // remember Best solution values - cull solutions not within tol of best solution
        if better_than_best {
            s.best_answer_so_far_sq = this_sol_sq;
        } else if far_from_best {
            return Ok(());
        }

        // Now do insertion sort
        let mut found_place = false;
        let mut insertion_index = self.solver().solutions.len();

        // for every current solution
        let num_sols = self.solver().solutions.len();
        for ii in 0..num_sols {
            // read in place: a copy per stored solution per insertion cost a memcpy each
            let test = self.solver().solutions.at(ii)?;

            // don't add duplicate solutions (SolValues within ZeroSqrt and ParamValues within ScaledZero)
            let (pair, preferred) = self.identical_solutions(solution, test)?;
            if pair == SolutionPairType::Identical {
                // save the preferred solution if possible, else better solution - improve tolerances
                let keep = match preferred {
                    Some(PreferredSolution::First) => true,
                    Some(PreferredSolution::Second) => false,
                    None => solution.start.solution_value.abs() < test.start.solution_value.abs(),
                };
                // (not upstream) the solution kept carries both contacts
                let mut kept = if keep { *solution } else { *test };
                kept.contact = test.contact.merged(solution.contact);
                kept.limit_root = test.limit_root || solution.limit_root;
                kept.shared_contact = None;
                // (a unique box is a crossing's, by the root it carries: a merged solution
                // that is not a crossing carries none, whichever of the two was kept)
                if kept.contact != Contact::Crossing {
                    kept.unique = None;
                }
                self.solver_mut().solutions.set_at(ii, &kept)?;
                return Ok(());
            }

            let mut by_parameters = false;
            match sort_key {
                SortKey::BySolutionValue => {
                    if op.is_plain_maximize() {
                        // Best answer is biggest
                        if test.start.solution_value < solution.start.solution_value {
                            insertion_index = ii;
                            found_place = true;
                        }
                    } else if test.start.solution_value > solution.start.solution_value {
                        // Best answer is the smallest
                        insertion_index = ii;
                        found_place = true;
                    }
                }

                SortKey::ByFirstTwoParameters => {
                    if test.start.param(0)? > solution.start.param(0)?
                        && test.start.param(1)? > solution.start.param(1)?
                    {
                        insertion_index = ii;
                        found_place = true;
                    }
                }

                SortKey::ByFirstParameter => {
                    let t0 = test.start.param(0)?;
                    let s0 = solution.start.param(0)?;
                    if t0 > s0 {
                        insertion_index = ii;
                        found_place = true;
                    }

                    // Do additional sorting based on intervals not just start and end values
                    // This should put single values in front of intervals with same start
                    // This will help us to process closed curves better
                    let scale = (1.0 + t0) * EFF_ZERO;
                    if (t0 - s0).abs() < scale && test.solution_type == SolutionType::RangeOfValues
                    {
                        insertion_index = ii;
                        found_place = true;
                    }
                }

                SortKey::ByValueWithParameter => {
                    // when values are different - sort by value else sort by parameter
                    if is_zero(test.start.solution_value - solution.start.solution_value) {
                        // else fall through to next case and sort by parameters
                        by_parameters = true;
                    } else if op.is_plain_maximize() {
                        // Best answer is biggest
                        if test.start.solution_value < solution.start.solution_value {
                            insertion_index = ii;
                            found_place = true;
                        }
                    } else if test.start.solution_value > solution.start.solution_value {
                        // best answer is smallest
                        insertion_index = ii;
                        found_place = true;
                    }
                }

                SortKey::ByAllParameters => by_parameters = true,
            }

            if by_parameters {
                // The following should sort consecutive things together even if there
                // is tangency and periodic cases.  Basically it says that if a tie
                // exists then look at the next parameter to settle the deal.
                let mut found_one = false;
                for j in 0..test.num_variables {
                    let tj = test.start.param(j)?;
                    let sj = solution.start.param(j)?;
                    // Take default answer for this parameter
                    if !found_one {
                        // keep first answer
                        if tj > sj {
                            found_one = true;
                            insertion_index = ii;
                            found_place = true;
                        } else if tj < sj {
                            found_one = true;
                            found_place = false;
                        }
                    }

                    // This tol is bigger than the IdenticalSolutions() tolerance.
                    let scale = (1.0 + tj) * EFF_ZERO_SQRT;
                    if (tj - sj).abs() > scale {
                        // If answers are close to being same continue looking until you find
                        // an answer with acceptable deviation or until we have compared all of them
                        break;
                    }

                    // If we make it here then we have a tie so far.
                    // Look to see if the next one exists differentiates the answers
                    if j + 1 < test.num_variables {
                        let tn = test.start.param(j + 1)?;
                        let sn = solution.start.param(j + 1)?;
                        let scale = (1.0 + tn) * EFF_ZERO_SQRT;
                        if (tn - sn).abs() > scale {
                            if tn > sn {
                                // answer differentiates and should be inserted
                                insertion_index = ii;
                                found_place = true;
                            } else {
                                // answer differentiates and should not be inserted
                                found_place = false;
                            }
                            break;
                        }
                    }
                }
            }

            // If found an answer get out of loop
            if found_place {
                break;
            }
        }

        let s = self.solver_mut();
        if found_place {
            // Insert it
            s.solutions.insert_at(insertion_index, solution, 1);
        } else {
            // Just add it to the end
            s.solutions.add(solution);
        }

        // Once done go back and combine sequential solutions
        // Note that because things are not necessarily sequential
        // we have to compare every thing in the list to every other
        // thing in the list.
        let mut done = false;
        while !done && s.solutions.len() < 100 && !s.solutions.is_empty() {
            done = true;

            // For every solution
            let mut k = 0;
            while k + 1 < s.solutions.len() {
                // for all other solutions
                let mut j = k + 1;
                while j < s.solutions.len() {
                    // try to combine the solutions.
                    //   contiguous and overlapping intervals get unioned.
                    //   points contained in intervals get absorbed.
                    //   disjoint intervals remain disjoint.
                    //   point solutions remain distinct.
                    // in place: combine_min_max changes the pair only on its split path,
                    // after every fallible step, so an error leaves both as they were, as
                    // the copies did
                    let (min, max) = s.solutions.pair_mut(k, j)?;
                    let combined = combine_min_max(op, min, max, combine_contiguous_ranges)?;
                    if let Some(combined) = combined {
                        s.solutions.set_at(k, &combined)?;
                        s.solutions.remove_at(j, 1);
                        done = false;
                        break;
                    }
                    // (the split of a range around a tight point is made in place)
                    j += 1;
                }

                // start over after combining solutions
                if !done {
                    break;
                }
                k += 1;
            }
        }

        // If requesting only a single answer just keep the best
        if s.solution_requested == SolutionRequested::Single {
            // This assumes that we sorted by a meaningful
            // value and that the first answer is the best.
            s.solutions.set_size(1);
        }

        // If we are minimizing or maximizing only keep those
        // solutions which are within tolerance of the best.
        if matches!(
            op,
            SolverOperation::Minimize
                | SolverOperation::Maximize
                | SolverOperation::Rayfire
                | SolverOperation::Signed3dDirectedMinimize
                | SolverOperation::DirectedMinimize
                | SolverOperation::DirectedMaximize
                | SolverOperation::ProjectedMinimize
                | SolverOperation::ProjectedMaximize
                | SolverOperation::SignedDirectedMinimize
                | SolverOperation::SignedPivotMinimize
        ) {
            let first = s.solutions.get_at(0)?;
            let mut last_index = s.solutions.len().saturating_sub(1);
            let mut this_tol = tol;

            // To match old behavior, we check the distance between
            // intersection points on the ray.
            if op == SolverOperation::Rayfire {
                let last = s.solutions.get_at(last_index)?;
                let first_tol = first.object_tolerance_with(0, |o| self.object_zone_tol_3d(o))?;
                let last_tol = last.object_tolerance_with(0, |o| self.object_zone_tol_3d(o))?;
                this_tol = max2(tol, first_tol + last_tol);
            }
            let s = self.solver_mut();

            while s.solutions.len() > 1
                && (first.start.solution_value
                    - s.solutions.get_at(last_index)?.start.solution_value)
                    .abs()
                    > this_tol
            {
                s.solutions.set_size(s.solutions.len() - 1);
                last_index = s.solutions.len() - 1;
            }
        }

        Ok(())
    }
}

impl<'t, O: SolutionObject + 't> GlobalSolve<'t, O> for GlobalSolver<'t, O> {
    fn solver(&self) -> &GlobalSolver<'t, O> {
        self
    }

    fn solver_mut(&mut self) -> &mut GlobalSolver<'t, O> {
        self
    }
}
