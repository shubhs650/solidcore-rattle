// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::curve::curve::p2::*;

use crate::curve::conic::Conic;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::curve::{BaseCurveMethod, CurveFailure, FastDropBlock};
use crate::error::{ignored, Result, SolidError};
use crate::geom::a_object::{self, AObject, CacheStore};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{Context, IdentitySlot};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{
    line_line_closest_point, point_project_to_plane, segment_point_angle_deg_to_perp,
};
use crate::geom::geom_utility::p2::{
    evaluate_curve_continuity, frenet_from_derivatives, ContinuityType, CurveEval,
};
use crate::geom::global_solver::resolve_object_zone_tol_3d;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::GlobalSolver;
use crate::geom::global_solver::ObjectZoneTol;
use crate::geom::global_solver::PreferredSolution;
use crate::geom::global_solver::SolutionPairType;
use crate::geom::global_solver::SolutionRequested;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ParameterDomains, Solution, SolutionObject, SolutionType};
use crate::geom::tol::SmallTopoType;
use crate::geom::tree::{AuxDataType, NodeData, Tree, TreeNode};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{acos, Point3, Vec3};
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::math::gamma;
use crate::topology::database_io::DatabaseReader;

/// Reserves a query-only vector's logical growth before allocation or moves.
/// Logical capacity is independent of allocator/pointer width; None is unchanged.
pub fn proof_vec_capacity<T>(
    work: Option<&crate::geom::context::ProofWork>,
    values: &mut Vec<T>,
    logical_capacity: &mut usize,
    additional: usize,
    cell_bytes: u64,
    operation: &'static str,
) -> Result<()> {
    let Some(work) = work else {
        return Ok(());
    };
    let need = values.len().checked_add(additional);
    let Some(need) = need else {
        work.disable();
        return Err(work.stopped(operation));
    };
    if need > *logical_capacity {
        let grown = logical_capacity.checked_mul(2).map(|n| n.max(need).max(4));
        let storage = grown
            .and_then(|n| u64::try_from(n).ok())
            .and_then(|n| n.checked_mul(cell_bytes))
            .and_then(|n| n.checked_add(u64::try_from(values.len()).ok()?.checked_mul(cell_bytes)?))
            .and_then(|n| n.checked_add(24));
        if !work.charge(storage) {
            return Err(work.stopped(operation));
        }
        let Some(grown) = grown else {
            return Err(work.stopped(operation));
        };
        let Some(extra) = grown.checked_sub(values.len()) else {
            work.disable();
            return Err(work.stopped(operation));
        };
        if values.try_reserve_exact(extra).is_err() {
            work.disable();
            return Err(work.stopped(operation));
        }
        *logical_capacity = grown;
    }
    let writes = u64::try_from(additional)
        .ok()
        .and_then(|n| n.checked_mul(cell_bytes.checked_add(1)?));
    if !work.charge(writes) {
        return Err(work.stopped(operation));
    }
    Ok(())
}
