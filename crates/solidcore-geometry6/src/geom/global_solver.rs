// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::global_solver` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::global_solver::*;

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
pub trait GlobalSolverInGeometry6<'t, O: SolutionObject>: Sized {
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
}

impl<'t, O: SolutionObject> GlobalSolverInGeometry6<'t, O> for GlobalSolver<'t, O> {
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
}
