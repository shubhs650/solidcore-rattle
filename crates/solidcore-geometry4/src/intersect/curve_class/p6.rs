// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p6` has in this crate, besides all that the crates below have under this name.


use super::p1::missing_defect;
use super::p1::EDGE_NO_VERTEX;
use super::p1::EVAL_1ST;
use super::p3::Coincident;
use super::IntervalPosition;
use crate::error::boolean::BooleanFailure;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::tol::gap_past_bound;
use crate::geom::tol::ScaledZero;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::MergeOutputs;
use crate::intersect::point_class::PointClassType as Pc;
use crate::intersect::point_class::Precedence;
use crate::math::{Point3, BIG_DOUBLE};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::edge;
use crate::topology::edge as topo_edge;
use crate::topology::vertex as topo_vertex;
use crate::topology::EdgeId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

pub const OP: &str = "intersect::curve_class::p6";

/// `Unported` for an edit a read-only adapter cannot make.
pub fn read_only(upstream: &'static str) -> SolidError {
    // DISPATCH GAP: SmBrep mutable owning context (read-only adapter without a Brep)
    SolidError::unported(upstream, "topology.brep_p1")
}

pub fn unresolved_mut() -> SolidError {
    SolidError::invalid_input(OP, "topology handle does not resolve mutably")
}

pub fn wrong_target(kind: &'static str) -> SolidError {
    SolidError::invalid_input(OP, kind)
}

// ---- the objects MergeInterval casts its classification objects to ------------------------

pub fn null_object(what: &'static str) -> SolidError {
    SolidError::invalid_input(OP, what)
}

/// `SM_SUCCESS == sm_ComputeFacePointClass(...)`: a failed projection is a classify
/// error upstream only warns about; unported callees and undefined behaviour
/// (invalid input) still propagate.
pub fn face_point_classified(r: Result<()>) -> Result<bool> {
    match r {
        Ok(()) => Ok(true),
        Err(e)
            if matches!(
                e,
                SolidError::InvalidInput { .. } | SolidError::PortInvariant { .. }
            ) =>
        {
            Err(e)
        }
        Err(e) => Ok(ignored(Err::<(), _>(e))?.is_some()),
    }
}
