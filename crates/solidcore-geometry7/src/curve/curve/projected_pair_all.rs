// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::projected_pair_all` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::projected_pair_all::*;
pub(crate) use ::solidcore_geometry5::curve::curve::projected_pair_all::*;
pub(crate) use ::solidcore_geometry6::curve::curve::projected_pair_all::*;

use super::projected_pair::{
    bounded_domain, dot, norm_squared, project, sub, Candidate, Definition, Piece, Query,
};
use super::{Curve, CurveKind};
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
use crate::kernel::Kernel;
use crate::math::Vec3;

/// Classify a constrained corner by strict inward objective derivative signs.
/// An increasing inward direction excludes it; unresolved signs refuse.
pub fn corner_maximum(query: &Query<'_>, pieces: [Piece; 2], s: f64, t: f64) -> Result<bool> {
    let [a, b] = &query.definitions;
    let [pa, pb] = pieces;
    let (va, da) = a.jet(Ivl::from(s), pa.knot)?;
    let (vb, db) = b.jet(Ivl::from(t), pb.knot)?;
    let n = V3::from_vec3(query.normal);
    let delta = project(sub(va, vb), n);
    let ds = dot(delta, project(da, n)) * Ivl::from(if s == pa.range.lo { 2.0 } else { -2.0 });
    let dt = dot(delta, project(db, n)) * Ivl::from(if t == pb.range.lo { -2.0 } else { 2.0 });
    if ds.lo > 0.0 || dt.lo > 0.0 {
        return Ok(false);
    }
    if ds.hi < 0.0 && dt.hi < 0.0 {
        return Ok(true);
    }
    Err(refused(
        "corner inward derivatives do not isolate a constrained maximum",
    ))
}
