// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p1` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::EvalNFunctions;
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject};
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ZONE_TOL_3D;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::DropCurveFail;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::topology as topo;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::EdgeuseOwner;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopId;
use crate::topology::LoopuseId;
use crate::topology::ObjectHandle;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;
use crate::topology::VertexuseOwner;

pub const OP: &str = "topology::edgeuse::p1";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- gaps -------------------------------------------------------------------------------

/// The status of a gap calculation the `Get*Gap` callers ignore: a failed routine
/// ([`SolidError::is_failed_routine`]) or an NLib failure is dropped; every other error
/// propagates, among them [`SolidError::Unported`], [`SolidError::InvalidInput`] (a null
/// pointer upstream dereferences) and [`SolidError::NotFound`].
pub fn ignore_status<T>(r: Result<T>) -> Result<()> {
    match r {
        Err(e) if e.is_failed_routine() || e.is_nurbs_failure() => Ok(()),
        Err(e) => Err(e),
        Ok(_) => Ok(()),
    }
}

/// A round's rail on its own face, bounded by the net's certificate ([`blend_rail_gap`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BlendRailGap {
    /// A bound of the distance from every point of the edge's curve over its interval to the
    /// face's exact surface: the net's bound (the one the kernel holds it to) plus the curve's
    /// proved distance from the net's row.
    pub gap_3d: f64,
    /// The middle of the edge's interval, the parameter the gap names.
    pub edge_t: f64,
    /// The rail's point of the face's parameters at `edge_t`.
    pub face_uv: Point2,
}
