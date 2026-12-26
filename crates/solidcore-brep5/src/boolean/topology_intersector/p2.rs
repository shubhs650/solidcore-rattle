// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p2::*;
pub(crate) use ::solidcore_brep4::boolean::topology_intersector::p2::*;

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
use crate::topology::proto_topology::p3::Mates;
use crate::topology::proto_topology::ProtoEdge;
use crate::topology::proto_topology::ProtoEdgeId;
use crate::topology::proto_topology::ProtoTopologyManager;
use crate::topology::proto_topology::ProtoVertex;
use crate::topology::proto_topology::ProtoVertexId;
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

/// Whether `~SmProtoTopologyManager` reads freed memory (UB-175): it deletes the listed
/// proto edges before the listed proto vertices, each `~SmProtoEdge` unlists itself
/// once from its start vertex and once from a different end vertex, and each
/// `~SmProtoVertex` then dereferences every edge it still lists. An edge whose ends
/// coincide is listed twice there (`AddProtoEdge`, DD1) and a combined vertex keeps
/// entries of edges that no longer end at it, so such an entry is a listed edge
/// already freed. Replays the unlisting on copies of the vertex lists.
///
/// Only the edge-phase unlisting is modelled: a proto vertex freed before the
/// manager's destructor would be a different use-after-free and is not flagged (no
/// such path exists in source for these operations).
pub fn teardown_reads_freed<O: ClassObject + 'static>(mgr: &ProtoTopologyManager<O>) -> bool {
    let mut lists: std::collections::BTreeMap<ProtoVertexId, Vec<Option<ProtoEdgeId>>> =
        std::collections::BTreeMap::new();
    for &pv in mgr.proto_vertices() {
        if let std::collections::btree_map::Entry::Vacant(slot) = lists.entry(pv) {
            if let Some(v) = mgr.proto_vertex(pv) {
                slot.insert(v.proto_edges().iter().copied().map(Some).collect());
            }
        }
    }
    let mut unlist = |pv: Option<ProtoVertexId>, pe: ProtoEdgeId| {
        if let Some(l) = pv.and_then(|pv| lists.get_mut(&pv)) {
            if let Some(slot) = l.iter_mut().find(|e| **e == Some(pe)) {
                *slot = None;
            }
        }
    };
    let mut freed: std::collections::BTreeSet<ProtoEdgeId> = std::collections::BTreeSet::new();
    for &pe in mgr.proto_edges() {
        // (a second listing is a second delete of the same edge, skipped as `destroy`)
        if freed.contains(&pe) {
            continue;
        }
        let Some(edge) = mgr.proto_edge(pe) else {
            continue;
        };
        freed.insert(pe);
        let (start, end) = (edge.start_proto_vertex(), edge.end_proto_vertex());
        unlist(start, pe);
        if end != start {
            unlist(end, pe);
        }
    }
    lists
        .values()
        .any(|l| l.iter().flatten().any(|e| freed.contains(e)))
}

pub fn pe_first_curve<O: ClassObject + 'static>(mgr: &ProtoTopologyManager<O>, pe: ProtoEdgeId) -> Option<O> {
    let e = mgr.proto_edge(pe)?;
    let &first = e.edge_definitions().first()?;
    mgr.edge_def(first)?.xsect_curve_3d()
}

pub fn pe_state<O: ClassObject + 'static>(
    mgr: &ProtoTopologyManager<O>,
    pe: ProtoEdgeId,
) -> Option<(Option<ProtoVertexId>, Option<ProtoVertexId>, u64, u64)> {
    let e = mgr.proto_edge(pe)?;
    let iv = e.xsect_interval();
    Some((
        e.start_proto_vertex(),
        e.end_proto_vertex(),
        iv.min().to_bits(),
        iv.max().to_bits(),
    ))
}
