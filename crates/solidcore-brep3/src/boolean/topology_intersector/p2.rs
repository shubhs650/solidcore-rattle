// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{SolutionObject, SolutionType};
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::intersect::topology_solver::p1::CurveRef;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, max3, min2, Point3, BIG_DOUBLE, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::gamma;
use crate::surface::surface::p2::TsectCurveType;
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::proto_topology::ProtoEdge;
use crate::topology::proto_topology::ProtoEdgeId;
use crate::topology::proto_topology::ProtoVertex;
use crate::topology::proto_topology::ProtoVertexId;
use crate::EntityRef;
use super::p1::add_unique;
use super::p1::can_imprint;
use super::p1::contains;
use super::p1::find_common_elements;
use super::p1::ignore_soft;
use super::p1::new_curve_classification;
use super::p1::split_soft;
use super::p1::FaceIntersectOutputs;
use super::p1::IntersectionCurves;
use super::p1::IntersectionResults;

/// The error for a handle or state upstream dereferences without checking (part 1's
/// `dangling`, with `op` naming the part 2 function).
pub const fn invalid(op: &'static str, reason: &'static str) -> SolidError {
    SolidError::InvalidInput {
        operation: op,
        reason,
    }
}

// ---- unported callees ----------------------------------------------------------------------

// ---- results ---------------------------------------------------------------------------------

/// What [`TopologyIntersector::check_for_squeeze_vertices`] appends to its out-lists.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SqueezeVertices<O> {
    /// `rDeletedV`.
    pub deleted_vertices: Vec<O>,
    /// `rSurvivingV`.
    pub surviving_vertices: Vec<O>,
    /// `rDeletedE`.
    pub deleted_edges: Vec<O>,
}

impl<O> Default for SqueezeVertices<O> {
    fn default() -> Self {
        Self {
            deleted_vertices: Vec::new(),
            surviving_vertices: Vec::new(),
            deleted_edges: Vec::new(),
        }
    }
}
