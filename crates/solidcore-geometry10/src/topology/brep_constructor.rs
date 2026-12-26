// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep_constructor` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::topology::brep_constructor::*;
use crate::methods::*;

use crate::curve::curve::p2::BSPLINE_CURVE_TYPE;
use crate::curve::curve::Curve;
use crate::error::topology::{ConstructorPart, TopologyFailure};
use crate::error::{ignored, EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::USE_DEFAULT;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::Surface;
use crate::topology::brep::p3;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p4 as face4;
use crate::topology::loopuse::{self, notify_ref};
use crate::topology::shell::{self, ShellType};
use crate::topology::{
    face, Brep, Edge, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, Face, FaceId, Faceuse, FaceuseId,
    Loop, LoopId, Loopuse, LoopuseId, LoopuseStart, Region, RegionId, Shell, ShellId, Vertex,
    VertexId, Vertexuse, VertexuseId, VertexuseOwner,
};

/// `pCurve->DropPoint(GetNaturalInterval(), point, NULL, tol, NULL, ...)` (default
/// `SM_SO_MINIMIZE`), retried with `100 * tol` when no point is found; then the
/// dropped parameter snaps to the natural interval end `at_max` selects when its
/// curve point lies within the edge's zone tolerance of that end's. Also the vertex
/// drop of [`crate::curve::step_edge::edge_interval`] on a closed curve, where `at_max`
/// picks the end of the seam the edge's sense needs.
pub fn drop_limit(
    k: &Kernel,
    curve: &Curve,
    point: Point3,
    tol: f64,
    zone_tol: f64,
    at_max: bool,
) -> Result<f64> {
    let natural = curve.natural_interval();
    let mut dropped = curve.drop_point(
        k,
        &natural,
        point,
        None,
        tol,
        None,
        SolverOperation::Minimize,
    )?;
    if !dropped.success {
        dropped = curve.drop_point(
            k,
            &natural,
            point,
            None,
            tol * 100.0,
            None,
            SolverOperation::Minimize,
        )?;
        if !dropped.success {
            return Err(SolidError::topology(OP, TopologyFailure::NoFootOnCurve));
        }
    }
    let mut t = dropped.parameter;

    // snap to the curve interval end when the 3d point is within tol
    // Accounts for dropped point falling on wrong side of seam
    let end = if at_max { natural.max() } else { natural.min() };
    let edge_end = curve.evaluate_point(k, t)?;
    let curve_end = curve.evaluate_point(k, end)?;
    if edge_end.distance_squared(curve_end) < zone_tol * zone_tol {
        t = end;
    }
    Ok(t)
}
