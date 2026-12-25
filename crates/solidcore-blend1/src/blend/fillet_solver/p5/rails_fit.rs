// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p5::rails_fit` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::OP;
use crate::blend::fillet_classification::FilletClassObject;
use crate::blend::fillet_geom::p1::FilletGeomType;
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover_at;
use crate::blend::fillet_standard_solver::p1::FilletSurfaceGeneratorType;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CrossingInput, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::intersect::api_intersectors::curve_plane_parameters;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::math::BIG_DOUBLE;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, edgeuse::p1 as eu, Brep, EdgeId, FaceId};

/// `SmFilletSolver::IsConcaveEdge` (fork, WR-631): whether the body's material wedge
/// at `edge` spans more than a half turn (a wall's foot), rather than less (a cliff's
/// rim). The first loop edge use of the edge on the material side (its shell's region
/// not void) is asked `IsConvexRadialSector(10)`. A tangent edge is not concave.
///
/// # Errors
///
/// `SM_ERR` for an edge with no loop edge use on the material side; those of the
/// sector test.
pub fn is_concave_edge(k: &Kernel, target: &mut Brep, edge_id: EdgeId) -> Result<bool> {
    match material_use(target, edge_id)? {
        Some(use_) => eu2::is_convex_radial_sector(k, target, use_, 10, false, 0.0),
        None => Err(SolidError::blend_solver(
            OP,
            SolverFailure::EdgeBoundsNoMaterial { edge: edge_id },
        )),
    }
}

/// The first use of the edge in a loop of a shell of a region that is not a void.
pub fn material_use(target: &Brep, edge_id: EdgeId) -> Result<Option<crate::topology::EdgeuseId>> {
    for use_ in edge::edgeuses(target, edge_id, None, None)? {
        if !eu::is_loop_edgeuse(target, use_)? {
            continue;
        }
        let Some(shell) = eu::shell(target, use_)? else {
            continue;
        };
        let Some(region) = crate::topology::shell::shell_region(target, shell)? else {
            continue;
        };
        // `IsVoid()` as a C++ boolean: any non-zero flag
        if target.region(region)?.is_void() != 0 {
            continue;
        }
        return Ok(Some(use_));
    }
    Ok(None)
}
