// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::tools` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::geom::tools::*;

use crate::curve::curve::Curve;
use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::vector3d::sqrt;
use crate::intersect::curve_class::p1::SourceReach;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::surface::normal_cone::{intersection_reach, seam_strip_width};
use crate::surface::surface::Surface;
use crate::topology::brep_cache::CacheObject;
use crate::topology::{Brep, BrepId, EdgeId, FaceId, VertexId};

/// Finds a face of `brep` that `point` lies on (`SmTools::FindFace`): the first
/// face among the B-rep point-solve solutions (tolerance `100 *` B-rep tolerance).
///
/// Returns `None` when no solution is a face (upstream `SM_ERR`).
/// The caller supplies its kernel, B-rep id, object keys and intermediate owners;
/// owner keys must use the same mapping that assigned the geometry's owner links.
///
/// # Errors
/// Errors from B-rep cache construction and `BrepPointSolve`, including
/// explicit deferrals for their unfinished dependencies.
pub fn find_face(
    kernel: &Kernel,
    brep: &mut Brep,
    brep_id: BrepId,
    point: Point3,
    keys: &dyn Fn(CacheObject) -> ObjectRef,
    owner_of: &dyn Fn(ObjectRef) -> Option<ObjectRef>,
) -> Result<Option<FaceId>> {
    let tol = brep.tolerance() * 100.0;
    let solution_faces = brep_point_solve_faces(kernel, brep, brep_id, point, tol, keys, owner_of)?;
    Ok(solution_faces.into_iter().flatten().next())
}

/// `SmTopologySolver::BrepPointSolve(brep, pt, SM_SO_MINIMIZE, SM_SR_ALL, tol,
/// SM_BIG_DOUBLE, NULL, solutions)`: per solution, its first object if it is a face.
fn brep_point_solve_faces(
    kernel: &Kernel,
    brep: &mut Brep,
    brep_id: BrepId,
    pt: Point3,
    tol: f64,
    keys: &dyn Fn(CacheObject) -> ObjectRef,
    owner_of: &dyn Fn(ObjectRef) -> Option<ObjectRef>,
) -> Result<Vec<Option<FaceId>>> {
    use crate::geom::global_solver::{SolutionRequested, SolverOperation};
    use crate::intersect::topology_solver::p2::TopologySolveOptions;
    use crate::query::brep::{solve_mutable_brep_point, BrepIdentity};
    use crate::topology::brep_cache::{make_brep_cache, CacheSource};
    let cache = make_brep_cache(kernel, CacheSource::Brep(brep), keys)?;
    // the solve builds the face caches it reaches (`smsurf_GetSurfaceCache`), which
    // creates their UV trim curves on the B-rep
    let identity = BrepIdentity {
        brep_id,
        keys,
        owner_of,
    };
    let solutions = solve_mutable_brep_point(
        kernel,
        brep,
        &identity,
        &cache,
        pt,
        TopologySolveOptions {
            operation: SolverOperation::Minimize,
            requested: SolutionRequested::All,
            tolerance_3d: tol,
            best_answer_so_far_sq: BIG_DOUBLE,
            opt_vectors: &[],
        },
    )?;
    Ok(solutions
        .as_slice()
        .iter()
        .map(|s| match s.objects.first().copied().flatten() {
            Some(CacheObject::Face(f)) => Some(f),
            _ => None,
        })
        .collect())
}
