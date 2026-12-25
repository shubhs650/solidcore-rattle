// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::gap` has in this crate, besides all that the crates below have under this name.


use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{are_same_to_tol, eff_zero_param};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, UNDEF_DOUBLE};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOZ;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

use crate::error::heal::HealFailure;

/// `SmTopoTypes.h` type codes of the gap classes.
pub mod types {

    /// `SmGap_TYPE`.
    pub const GAP: i64 = 16640;
    /// `SmVertexEdgeGap_TYPE`.
    pub const VERTEX_EDGE_GAP: i64 = 16642;
    /// `SmVertexFaceTrimCurveGap_TYPE`.
    pub const VERTEX_FACE_TRIM_CURVE_GAP: i64 = 16644;
    /// `SmVertexFaceGap_TYPE`.
    pub const VERTEX_FACE_GAP: i64 = 16646;
    /// `SmEdgeEdgeGap_TYPE`.
    pub const EDGE_EDGE_GAP: i64 = 16647;
    /// `SmEdgeFaceTrimCurveGap_TYPE`.
    pub const EDGE_FACE_TRIM_CURVE_GAP: i64 = 16648;
    /// `SmEdgeFaceGap_TYPE`.
    pub const EDGE_FACE_GAP: i64 = 16650;
}
