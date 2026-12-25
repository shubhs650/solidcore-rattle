// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::vertexuse` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::AttributeStore;
#[cfg(feature = "test-support")]
use crate::geom::attribute::ObjectKey;
use crate::geom::context::Context;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::math::{rad_to_deg, Point3, Vec3, EFF_ZERO_DEG, EFF_ZERO_PARAM, PI};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::topology::edgeuse::p1 as eu1;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertex;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::EdgeuseOwner;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopuseId;
use crate::topology::ShellId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;
use crate::topology::VertexuseOwner;

pub const OP: &str = "topology::vertexuse";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Ignores an ordinary upstream status; unported dependencies, cancellation and
/// unavailable face trims propagate.
pub fn ignored<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// Ignores the status of a topology call upstream ignores, letting
/// [`SolidError::Unported`] and [`SolidError::InvalidInput`] (a null pointer upstream
/// dereferences inside the call) through.
pub fn ignored_status<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() || matches!(e, SolidError::InvalidInput { .. }) => {
            Err(e)
        }
        Err(_) => Ok(None),
    }
}

/// A point solve's start end (`m_vStart`): the surface parameters and the solution
/// value (the distance for `SM_SO_MINIMIZE`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointDrop {
    pub uv: Point2,
    pub value: f64,
}

/// The 2D part of a 3D point (`SmPoint2d = SmPoint3d`).
pub fn xy(p: Vec3) -> Point2 {
    Point2::new(p.x, p.y)
}
