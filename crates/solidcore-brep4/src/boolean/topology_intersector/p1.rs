// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::boolean::topology_intersector::p1::*;
pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p1::*;

use core::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::error::boolean::{
    BooleanFailure, BooleanStage, ClassificationStep, PlacedEntity, RelateSide,
};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ShapeMember;
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject, SolutionType};
use crate::geom::tol::{xsect_tol_3d_from_zones, zone_tol3d};
use crate::intersect::curve_class::p1::{src_zone_tol_3d_of, CurveClassification};
use crate::intersect::curve_class::ClassificationInit;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::intersect::topology_solver::p1::CurveRef;
use crate::intersect::topology_solver::p1::TopologyObjects;
use crate::intersect::topology_solver::p2::TopologySolveOptions;
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::math::gamma;
use crate::query::face::p2::{kept_face_tree, BrepCacheFace};
use crate::surface::surface::certified_line::LinePasses;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::surface_cache;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::p2::TsectCurveType;
use crate::surface::surface::p5::{DropPoint, DropPointOptions};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::face_context::{
    face_build_tolerances, prepare_face_surface_cache_state, prepare_face_trim_cache, FaceQueries,
    PreparedFaceQueries, PreparedTrimCache,
};
use crate::surface::surface_cache::{SurfaceCache, SurfaceCacheState};
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::topology::brep::p2::is_closed_manifold;
use crate::topology::proto_topology::VertexDefId;
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};
use crate::EntityRef;

/// Face, edge and vertex mates shared by the merge stages; every id is operand-local.
/// Curves and surfaces are owned by their edge and face in the arena model, so they
/// have no mates of their own (see `boolean.merge_p2`).
#[derive(Debug, Default, Clone)]
pub struct Relations {
    /// Face mates in both directions; face Relate has no tolerance update.
    pub faces: MateMap<FaceId>,
    /// Edge mates in both directions.
    pub edges: MateMap<EdgeId>,
    /// Vertex mates in both directions.
    pub vertices: MateMap<VertexId>,
    /// Not upstream (WR-361): the primary edges `MergeEdge` made as copies of an
    /// other-operand edge with no mate (that operand's own edges), as against edges the
    /// intersection related. Only an edge here takes the other face's UV trim over
    /// (`boolean.merge_p2`'s `MakeFaceuse`).
    pub copied_edges: BTreeSet<EdgeId>,
}

impl Relations {
    /// `Relate(pBrepTopo, pOtherTopo)` for two edges ([`TopologyIntersector::relate`]'s
    /// edge branch on arena ids; CO-PORTED by `boolean.merge_p2`): the conflict checks,
    /// then (`SM_USE_OLDTOL`) each edge gets the other's tolerance when that is larger
    /// (`SmEdge::SetTolerance` with its defaults `TRUE, TRUE`), then the pair is stored.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when either edge already has a different mate (nothing changes);
    /// [`SolidError::NotFound`] for a dangling id; those of `SetTolerance`.
    pub fn relate_edges(
        &mut self,
        brep: &mut Brep,
        brep_edge: EdgeId,
        other: &mut Brep,
        other_edge: EdgeId,
    ) -> Result<()> {
        // check for conflicting existing mate relationships (#16098: the refusal places
        // the entity, its mate and the one asked for by their points)
        if let Some(mate) = self.edges.other(brep_edge).filter(|&e| e != other_edge) {
            return Err(SolidError::boolean_relate_conflict(
                OP_RELATE,
                RelateSide::Brep,
                place_edge(brep, brep_edge),
                place_edge(other, mate),
                place_edge(other, other_edge),
            ));
        }
        if let Some(mate) = self.edges.primary(other_edge).filter(|&e| e != brep_edge) {
            return Err(SolidError::boolean_relate_conflict(
                OP_RELATE,
                RelateSide::Other,
                place_edge(other, other_edge),
                place_edge(brep, mate),
                place_edge(brep, brep_edge),
            ));
        }

        // when objects are edges - set object tolerances to max(object1 tol, object2 tol)
        let tol1 = brep.edge(brep_edge)?.tolerance;
        let tol2 = other.edge(other_edge)?.tolerance;
        if tol1 < tol2 {
            edge::set_tolerance(brep, brep_edge, tol2, true, true)?;
        }
        let tol1 = brep.edge(brep_edge)?.tolerance;
        if tol2 < tol1 {
            edge::set_tolerance(other, other_edge, tol1, true, true)?;
        }

        // add the pair to the Ptr to Ptr map
        self.edges.record(brep_edge, other_edge)
    }

    /// `Relate(pBrepTopo, pOtherTopo)` for two faces (CO-PORTED by
    /// `boolean.merge_p2`): the conflict checks, then the pair is stored. Faces have no
    /// tolerance branch upstream.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when either face already has a different mate (nothing changes);
    /// [`SolidError::NotFound`] for a dangling id.
    pub fn relate_faces(
        &mut self,
        brep: &Brep,
        brep_face: FaceId,
        other: &Brep,
        other_face: FaceId,
    ) -> Result<()> {
        brep.face(brep_face)?;
        other.face(other_face)?;
        self.faces.record(brep_face, other_face)
    }

    /// `Relate(pBrepTopo, pOtherTopo)` for two vertices of the concrete [`Brep`]
    /// operands of the merge stages: [`TopologyIntersector::relate`]'s vertex branch
    /// on arena ids. The conflict checks come first; then (`SM_USE_OLDTOL`) each vertex
    /// gets the other's tolerance when that is larger (`SetTolerance` with its
    /// defaults `bUpdateOnlyIfLarger = TRUE`, `bCascadeToBndries = TRUE`); then the
    /// pair is stored in both directions.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when either vertex already has a different mate (nothing changes);
    /// [`SolidError::NotFound`] for a dangling id (upstream's `NER` of a null vertex).
    pub fn relate_vertices(
        &mut self,
        brep: &mut Brep,
        brep_vertex: VertexId,
        other: &mut Brep,
        other_vertex: VertexId,
    ) -> Result<()> {
        // check for conflicting existing mate relationships
        let oth = self.vertices.other(brep_vertex);
        let brp = self.vertices.primary(other_vertex);
        // (#16098: the refusal places the entity, its mate and the one asked for)
        if let Some(mate) = oth.filter(|&v| v != other_vertex) {
            return Err(SolidError::boolean_relate_conflict(
                OP_RELATE,
                RelateSide::Brep,
                place_vertex(brep, brep_vertex),
                place_vertex(other, mate),
                place_vertex(other, other_vertex),
            ));
        }
        if let Some(mate) = brp.filter(|&v| v != brep_vertex) {
            return Err(SolidError::boolean_relate_conflict(
                OP_RELATE,
                RelateSide::Other,
                place_vertex(other, other_vertex),
                place_vertex(brep, mate),
                place_vertex(brep, brep_vertex),
            ));
        }

        // when objects are vertices - set object tolerances to max(object1 tol, object2 tol)
        let tol1 = vertex::tolerance(brep, brep_vertex)?;
        let tol2 = vertex::tolerance(other, other_vertex)?;
        if tol1 < tol2 {
            vertex::set_tolerance(brep, brep_vertex, tol2, true, true)?;
        }
        let tol1 = vertex::tolerance(brep, brep_vertex)?;
        if tol2 < tol1 {
            vertex::set_tolerance(other, other_vertex, tol1, true, true)?;
        }

        // add the pair to the Ptr to Ptr map
        self.vertices.record(brep_vertex, other_vertex)
    }
}
