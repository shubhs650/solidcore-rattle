// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_all` has in this crate, besides all that the crates below have under this name.


use super::projected_pair::dot;
use super::projected_pair::norm_squared;
use super::projected_pair::project;
use super::projected_pair::sub;
use super::projected_pair::Candidate;
use super::projected_pair::Piece;
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::series::V3;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{
    OperandObject, ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::math::Vec3;

pub const OP: &str = "curve::curve::projected_pair_all";

pub fn refused(reason: &'static str) -> SolidError {
    SolidError::Unsupported {
        operation: OP,
        reason,
    }
}
