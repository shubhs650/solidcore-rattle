// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::edge` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::error::query::QueryFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BoundingBoxRequest, BoundingBoxes};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::VertexId;
pub const OP_BBOX: &str = "query::edge::calculate_bounding_box";
pub const OP_TIGHT: &str = "query::edge::calculate_tight_bounding_box";
pub const OP_VERTICES: &str = "query::edge::edge_vertices";

/// A null pointer upstream dereferences.
pub fn null(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::invalid_input(operation, reason)
}
