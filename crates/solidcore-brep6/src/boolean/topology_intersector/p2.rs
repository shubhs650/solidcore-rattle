// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p2::*;
pub(crate) use ::solidcore_brep4::boolean::topology_intersector::p2::*;
pub(crate) use ::solidcore_brep5::boolean::topology_intersector::p2::*;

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
use crate::intersect::topology_solver::p1::{CurveRef, TopologySolver};
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, max3, min2, Point3, BIG_DOUBLE, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::gamma;
use crate::surface::surface::p2::TsectCurveType;
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::proto_topology::p3::Mates;
use crate::topology::proto_topology::{
    ProtoBrep, ProtoEdge, ProtoEdgeId, ProtoTopologyManager, ProtoVertex, ProtoVertexId,
};
use crate::EntityRef;
use super::duplicate_edge_run::drop_duplicate_edge_runs;
use super::duplicate_edge_run::merge_runs_read_on_neighbour_edges;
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
use super::p1::IntersectorBrep;
use super::p3::IntersectorBrepP3;

// ---- what part 2 needs from the B-reps beyond part 1 -----------------------------------

/// The `SmVertex` walks of this part, on top of [`IntersectorBrep`]
/// (`SmEdge::GetFaces` is [`ProtoTopology::edge_faces`](crate::topology::proto_topology::p1::ProtoTopology::edge_faces)).
pub trait IntersectorBrepP2<O>: IntersectorBrep<O> {
    /// `SmVertex::GetEdges(rEdges)` (`topology::vertex::edges` with no face filter).
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn vertex_edges(&self, vertex: O) -> Result<Vec<O>>;
    /// `SmVertex::GetFaces(rFaces)` (`topology::vertex::faces`).
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn vertex_faces(&self, vertex: O) -> Result<Vec<O>>;
    /// The faces of `brep` in its list order (`SmBrep::GetFaces(rFaces)` with no
    /// attribute filter, unit `topology.brep_p1`: `topology::brep::p1::faces` on the
    /// B-rep behind the handle). Upstream's `pOptAttributeId` is dropped: both
    /// callers in this file pass the default; add it if a caller needs the filtered
    /// form.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an unknown B-rep.
    fn brep_faces(&self, brep: O) -> Result<Vec<O>>;
    /// `SmBrep::CombineCoincidentVertices(pSurvivingVertex, pVertexToDelete,
    /// rpDeletedEdge)` on B-rep `brep` (unit `topology.brep_p5`:
    /// `topology::brep::p5::combine_with_notifications` on the B-rep behind the
    /// handle): the deleted edge, if any (`rpDeletedEdge`, null on failure as well).
    ///
    /// # Errors
    ///
    /// Those of the combination; [`SolidError::InvalidInput`] for an unknown B-rep or
    /// a vertex of another B-rep.
    fn brep_combine_coincident_vertices(
        &mut self,
        k: &mut Kernel,
        brep: O,
        surviving: O,
        to_delete: O,
    ) -> Result<Option<O>>;
    /// `pEdge->GetPrimaryEdgeuse()->NormalizedEvaluate(t, FALSE, rPoint)`: the 3D point
    /// at normalized parameter `t` of the edge's primary edge use
    /// (`topology::edgeuse::p3::normalized_evaluate`, unit `topology.edgeuse_p3`).
    ///
    /// # Errors
    ///
    /// Those of the evaluation; [`SolidError::InvalidInput`] for an unknown edge or
    /// one without primary edge use.
    fn edge_normalized_evaluate(&mut self, k: &Kernel, edge: O, t: f64) -> Result<Point3>;
}
