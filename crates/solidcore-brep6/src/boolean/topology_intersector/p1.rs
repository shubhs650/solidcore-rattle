// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::boolean::topology_intersector::p1::*;
pub(crate) use ::solidcore_brep3::boolean::topology_intersector::p1::*;
pub(crate) use ::solidcore_brep4::boolean::topology_intersector::p1::*;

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
use crate::intersect::topology_solver::p1::{CurveRef, TopologyObjects, TopologySolver};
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
use crate::topology::proto_topology::p2::exactly_placed;
use crate::topology::proto_topology::{ProtoBrep, ProtoTopologyManager, VertexDefId};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};
use crate::EntityRef;

// ---- what the intersector needs from its B-reps -------------------------------------------

/// What the intersector reads from and writes to its two B-reps (the `SmBrep`,
/// `SmVertex`, `SmEdge` and `SmFace` members it calls), implemented by the owner of
/// the B-reps on top of [`ProtoBrep`] (whose [`ProtoTopology`](crate::topology::proto_topology::p1::proto::ProtoTopology) walks, `vertex_point`,
/// `edge_start_vertex` and `edge_other_vertex`, serve here too). Each method names the
/// upstream function and
/// the ported function that implements it. A method returns `Ok(None)` /
/// `Err(InvalidInput)` where upstream would dereference null.
pub trait IntersectorBrep<O>:
    ProtoBrep<O>
    + crate::topology::proto_topology::p3::BrepGlue<O>
    + crate::intersect::curve_class::p5::ClassGeometryMut<O>
    + crate::intersect::curve_class::p6::MergeIntervalBrep<O>
{
    /// `SmFace::Point3DClassify(rPnt, sSrcZoneTol3d, bDoBoundaryIntersections,
    /// rPointClass, pOptGuessUV)` with the remaining arguments at their defaults
    /// (`bTgtLoopsOnly = FALSE`, `pOptTgtLoops = NULL`, `bUVSpaceOkay = TRUE`; unit
    /// `query.face_p1`: `query::face::p1::point_3d_classify` on the B-rep behind the
    /// handle). Mutable: the classification may build missing UV trim curves.
    ///
    /// # Errors
    ///
    /// Those of `point_3d_classify`; [`SolidError::InvalidInput`] for a handle that is
    /// not a face of a known B-rep.
    #[allow(clippy::too_many_arguments)]
    fn face_point_3d_classify(
        &mut self,
        k: &Kernel,
        face: O,
        point: Point3,
        src_zone_tol_3d: f64,
        do_boundary_intersections: bool,
        pc: &mut PointClassification<O>,
        opt_guess_uv: Option<Point2>,
    ) -> Result<()>;
    /// `SmBrep::MakeVertexLoop` with its default opposite orientation, using the
    /// caller's mutable arenas and notification state (`topology::brep::p9`).
    fn make_vertex_loop(&mut self, brep: O, face: O, point: Point3) -> Result<(O, O)>;
    /// `SmBrep::MakeVertexSplitEdge` through `topology::brep::p9`. Ordinary
    /// refusals return their native status; these callers discard failure outputs.
    fn make_vertex_split_edge(
        &mut self,
        k: &mut Kernel,
        brep: O,
        edge: O,
        parameter: f64,
    ) -> Result<(O, O, O)>;

    /// `SmVertex::GetBrep` (`topology::vertex::brep`): the B-rep handle of a vertex.
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn vertex_brep(&self, vertex: O) -> Result<Option<O>>;
    /// The arena of the B-rep `brep` names (what a `SmBrep*` reaches: its tolerance
    /// and edges, for `SmProtoTopologyManager`'s tolerance fallback).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a handle that names no B-rep.
    fn brep_arena(&self, brep: O) -> Result<&Brep>;
    /// `SmEdge::GetBrep` (`topology::edge::brep`): the B-rep handle of an edge
    /// ([`ProtoTopology::edge_brep`](crate::topology::proto_topology::p1::proto::ProtoTopology::edge_brep) gives its key; the intersector edits the B-rep
    /// through its handle).
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn edge_brep_handle(&self, edge: O) -> Result<Option<O>>;
    /// `SmVertex::SetPoint` (`topology::vertex::set_point`).
    ///
    /// # Errors
    ///
    /// Those of the setter.
    fn set_vertex_point(&mut self, k: &Kernel, vertex: O, point: Point3) -> Result<()>;
    /// `SmVertex::SetTolerance` / `SmEdge::SetTolerance` (`topology::vertex::set_tolerance`,
    /// `topology::edge::set_tolerance`) with their `bUpdateOnlyIfLarger` and
    /// `bCascadeToBndries` arguments.
    ///
    /// # Errors
    ///
    /// Those of the setters.
    fn set_topology_tolerance(
        &mut self,
        k: &Kernel,
        topo: O,
        tolerance: f64,
        update_only_if_larger: bool,
        cascade_to_boundaries: bool,
    ) -> Result<()>;
    /// `SmTol::UpdateObjectTolerance(pTopo, dThisGap, dThisTol, bCheckGaps)`
    /// (`geom::tol::update_object_tolerance`).
    ///
    /// `neighbour_tol` is the other entity of the measured gap: a constructed gap grows
    /// the object only to their sum (validity §8), and a gap past it is refused. A gap
    /// with no other entity passes [`f64::INFINITY`].
    ///
    /// # Errors
    ///
    /// Those of `update_object_tolerance`.
    fn update_object_tolerance(
        &mut self,
        k: &Kernel,
        topo: O,
        this_gap: f64,
        this_tol: f64,
        check_gaps: bool,
        neighbour_tol: f64,
    ) -> Result<()>;
    /// `SmVertex::IsShellVertex` (`topology::vertex::is_shell_vertex`).
    ///
    /// # Errors
    ///
    /// Those of the query.
    fn vertex_is_shell_vertex(&self, vertex: O) -> Result<bool>;
    /// `SmEdge::IsWire` (`topology::edge::is_wire`).
    ///
    /// # Errors
    ///
    /// Those of the query.
    fn edge_is_wire(&self, edge: O) -> Result<bool>;
    /// `SmEdge::IsLamina` (`topology::edge::is_lamina`).
    ///
    /// # Errors
    ///
    /// Those of the query.
    fn edge_is_lamina(&self, edge: O) -> Result<bool>;
    /// `SmEdge::GetVertex` (`topology::edge::vertex`): the primary edge use's vertex.
    ///
    /// # Errors
    ///
    /// Those of the query.
    fn edge_vertex(&self, edge: O) -> Result<Option<O>>;
    /// `SmFace::GetBrep` (`topology::face::p4::brep`): the B-rep handle of a face, `None`
    /// for a face without face use or shell.
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn face_brep(&self, face: O) -> Result<Option<O>>;
    /// `SmFace::GetVertices(rVertices)` with its defaults (no attribute filter, every
    /// loop; `topology::face::p4::vertices`).
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn face_vertices(&self, face: O) -> Result<Vec<O>>;
    /// `SmFace::GetEdges(rEdges)` with its defaults (no attribute filter, every loop;
    /// `topology::face::p4::edges`).
    ///
    /// # Errors
    ///
    /// Those of the topology walk.
    fn face_edges(&self, face: O) -> Result<Vec<O>>;
    /// `SmEdge::GetPrimaryEdgeuse()->GetOrientation()`
    /// (`topology::edgeuse::p1::primary_edgeuse`, `orientation`): `None` without a
    /// primary edge use (upstream dereferences null).
    ///
    /// # Errors
    ///
    /// Those of the queries.
    fn edge_primary_edgeuse_orientation(&self, edge: O) -> Result<Option<OrientType>>;
    /// `SmEdge::CalculateBoundingBox(&box)` (`query::edge::calculate_bounding_box`
    /// asked for the normal box, not tight).
    ///
    /// # Errors
    ///
    /// Those of the computation.
    fn edge_bounding_box(&self, k: &Kernel, edge: O) -> Result<Extent3d>;
    /// `SmFace::CalculateUVDomainFromUVTrimCurves(rDomain)` with upstream's default
    /// arguments (`bLimitDomain = TRUE`, no loop gaps;
    /// `topology::face::p1::calculate_uv_domain_from_uv_trim_curves`): the new domain.
    ///
    /// # Errors
    ///
    /// Those of the computation (`CreateUVTrimCurves`, `topology.face_p3`, defers at
    /// `SmFace::GetUpwardLoopuses`, `topology.face_p4`).
    fn face_uv_domain_from_uv_trim_curves(&mut self, k: &Kernel, face: O) -> Result<Extent2d>;
    /// `SmFace::PointClassify(uv, tol, FALSE, TRUE, pc)` with upstream's other
    /// arguments at their defaults (`query::face::p2::point_classify`).
    ///
    /// # Errors
    ///
    /// Those of `point_classify`.
    fn face_point_classify(
        &mut self,
        k: &Kernel,
        face: O,
        uv: Point2,
        pc: &mut PointClassification<O>,
    ) -> Result<()>;
    /// `pFace1->FaceIntersect(ctx, pFace2, tol, angTolDeg, 3DCurves, pOptThisUVCurves,
    /// pOptOtherUVCurves, pOpt3DPoints, &CC1, &CC2, &CC3D, &CCUV1, &CCUV2,
    /// &bAreCoincident)` (`topology::face::p3::face_intersect_breps`) of two faces of
    /// one or two B-reps, with every curve and classification object given a handle;
    /// the first three optional outputs are given as `wants` says (all `NULL` by
    /// default). `opt_coincidence_flag` is `pbOptCoincidenceFlag`, an input ("known
    /// coincident or not") that makes `FaceIntersect` skip its own `CoincidenceCheck`.
    ///
    /// # Errors
    ///
    /// Those of `face_intersect_breps`; [`SolidError::InvalidInput`] for unknown
    /// handles.
    #[allow(clippy::too_many_arguments)] // upstream's FaceIntersect arguments
    fn face_intersect(
        &mut self,
        k: &Kernel,
        face1: O,
        face2: O,
        approx_tol_3d: f64,
        ang_tol_deg: f64,
        wants: FaceIntersectWants,
        opt_coincidence_flag: Option<bool>,
    ) -> Result<FaceIntersection<O>>;
    /// Sets a B-rep's `m_bEditingEnabled` and returns its previous value
    /// (`SmTemporaryChangeValue<SmBoolean>(pBrep->m_bEditingEnabled, ..)`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an unknown B-rep.
    fn set_editing_enabled(&mut self, brep: O, enabled: bool) -> Result<bool>;
    /// Reads the owning B-rep's actual editing flag (`SmBrep::GetEditingEnabled`).
    fn editing_enabled(&self, brep: O) -> Result<bool>;
    /// Reads `SmBrep::GetTolerance` for face sector classification.
    fn brep_tolerance(&self, brep: O) -> Result<f64>;

    /// The adapter the topology solver reads the B-reps' cache trees and geometry
    /// through (`SmTopologySolver::BrepPointSolve` / `BrepCurveSolve`).
    fn topology_objects(&self) -> &dyn TopologyObjects<O>;
    /// The B-rep of `face` lent mutably for the trimmed cache of the face's surface
    /// (`smsurf_GetSurfaceCache` of `pFace->GetSurface()`, which builds the cache
    /// through `GetFace()`), with the inverse handle mappings of that B-rep's entities.
    ///
    /// # Errors
    ///
    /// Those of the implementer for a handle that names no face of a B-rep or a face
    /// without a surface.
    fn face_cache_target(&mut self, face: O) -> Result<FaceCacheTarget<'_, O>>;
    /// The handle of each entity of the B-rep of `face` (the forward mapping of
    /// [`IntersectorBrep::face_cache_target`]), for the classifications of a face
    /// whose surface cache was prepared.
    ///
    /// # Errors
    ///
    /// As [`IntersectorBrep::face_cache_target`].
    fn face_entity_handles(&self, face: O) -> Result<EntityHandles<O>>;
    /// `SmBrep::DeleteFace(pFace)` with upstream's default arguments (`FALSE, TRUE,
    /// NULL, NULL`) on the B-rep `brep`: the owner of a real B-rep implements it with
    /// `topology::brep::p3::delete_face`.
    ///
    /// # Errors
    ///
    /// Those of the edit; an owner with no B-rep behind its handles returns
    /// [`SolidError::Unported`] under a `harness:` label.
    fn brep_delete_face(&mut self, k: &mut Kernel, brep: O, face: O) -> Result<()>;
    /// `SmBrep::DeleteEdge(pEdge)` with its default (`pOptSurfaceToKeep = NULL`) on
    /// the B-rep `brep`: the owner of a real B-rep implements it with
    /// `topology::brep::p4::delete_edge`.
    ///
    /// # Errors
    ///
    /// Those of the edit; [`SolidError::InvalidInput`] for an edge of another B-rep.
    fn brep_delete_edge(&mut self, k: &mut Kernel, brep: O, edge: O) -> Result<()>;
    /// `SmBrep::DeleteVertex(pVertex)` on the B-rep `brep`: the owner of a real B-rep
    /// implements it with `topology::brep::p4::delete_vertex`.
    ///
    /// # Errors
    ///
    /// Those of the edit; [`SolidError::InvalidInput`] for a vertex of another B-rep.
    fn brep_delete_vertex(&mut self, k: &mut Kernel, brep: O, vertex: O) -> Result<()>;
    /// Batch deletion of `faces`, together with any edges of those faces that become wire
    /// edges (except those in `keep_wires`) and any vertices that become shell vertices,
    /// reconciling affected shells once at the end. Returns `Ok(Some((edges, vertices)))`
    /// with the deleted wire edges and shell vertices when handled in batch, or `Ok(None)`
    /// to use the per-entity `brep_delete_*` path.
    ///
    /// # Errors
    ///
    /// Those of the batch edit.
    fn brep_delete_faces_batch(
        &mut self,
        _k: &mut Kernel,
        _faces: &[O],
        _keep_wires: Option<&[O]>,
    ) -> Result<Option<(Vec<O>, Vec<O>)>> {
        Ok(None)
    }
    /// `SmBrep::GlueEdgesGeneral(pSurvivingEdge, eRelativeOrientation, dEdgeGap,
    /// bDoRegionNesting, pEdgeToDelete, pInsideFaceuses)` on B-rep `brep`
    /// (`topology::brep::p7::glue_edges_general`; `pInsideFaceuses` defaults to `NULL`).
    ///
    /// # Errors
    ///
    /// Those of the glue; [`SolidError::InvalidInput`] for an unknown B-rep or edge.
    fn brep_glue_edges_general(
        &mut self,
        k: &mut Kernel,
        brep: O,
        surviving: Option<O>,
        relative_orientation: OrientType,
        edge_gap: f64,
        do_region_nesting: bool,
        to_delete: Option<O>,
        inside_faceuses: Option<&[O]>,
    ) -> Result<()>;
    /// The edges of `brep` in its list order (`SmBrep::GetEdges(rEdges)`, unit
    /// `topology.brep_p1`: `topology::brep::p1::edges` on the B-rep behind the handle).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an unknown B-rep.
    fn brep_edges(&self, brep: O) -> Result<Vec<O>>;
    /// The vertices of `brep` in its list order (`SmBrep::GetVertices(rVertices)`, unit
    /// `topology.brep_p1`: `topology::brep::p1::vertices`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an unknown B-rep.
    fn brep_vertices(&self, brep: O) -> Result<Vec<O>>;
    /// The bounding box of `face` (`SmFace::CalculateBoundingBox(rBox, bTight)`, unit
    /// `query.face_p1`: `query::face::p1::calculate_bounding_box` on the B-rep behind the
    /// handle). The intersector passes `tight = false`, upstream's default. (Named after
    /// the upstream call in full: `face_bounding_box` is #229's `MergeBrep` method.)
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an unknown face, and those of the port.
    fn face_calculate_bounding_box(&self, k: &Kernel, face: O, tight: bool) -> Result<Extent3d>;
    /// `SmBrep::UpdateVertexEdgeIntervals(pVertex)` on the vertex's B-rep
    /// (`topology::brep::p1::update_vertex_edge_intervals`), for the opt-in WR-306 fit in
    /// `ImprintIntersections`.
    ///
    /// # Errors
    ///
    /// Those of the update; [`SolidError::Unported`] (the default) for an adapter without it.
    fn vertex_update_edge_intervals(&mut self, k: &Kernel, vertex: O) -> Result<()> {
        let _ = (k, vertex);
        Err(SolidError::unported(
            "topology::brep::p1::update_vertex_edge_intervals",
            "topology.brep_p1",
        ))
    }
}

/// `MakeEdgeInFace`'s face, vertex and curve handles: its `SmFace::FindVertexSector`
/// and `SmBrep::MakeEdgeInFaceWithVU` run on the arena the face's handle names, through
/// the owner's [`MergeIntervalBrep::merge_context_with_curve_identity`](crate::intersect::curve_class::p6::MergeIntervalBrep::merge_context_with_curve_identity)
/// (`topology::brep::p5`'s calls of `topology::face::p4::find_vertex_sector` and
/// `topology::brep::p9::make_edge_in_face_with_vu`).
pub struct HandleFaceEdge<'a, O, B> {
    pub k: &'a Kernel,
    pub backend: &'a mut B,
    pub brep: O,
}

impl<O: Copy, B: IntersectorBrep<O>> HandleFaceEdge<'_, O, B> {
    /// The B-rep entity behind topology handle `o`.
    fn entity(&self, o: O) -> Result<EntityRef> {
        ClassGeometry::topology_entity(&*self.backend, o)
            .map(|(_, e)| e)
            .ok_or_else(|| {
                SolidError::invalid_input(OP, "topology handle the owner cannot resolve")
            })
    }
    /// A copy of the curve behind handle `o` (`MakeEdgeInFaceWithVU` consumes it).
    fn curve(&self, o: O) -> Result<Curve> {
        ClassGeometry::curve(&*self.backend, o)
            .cloned()
            .ok_or_else(|| SolidError::invalid_input(OP, "curve handle the owner cannot resolve"))
    }
    /// The vertex use behind handle `o`.
    fn vertexuse(&self, o: O) -> Result<crate::topology::VertexuseId> {
        match self.entity(o)? {
            EntityRef::Vertexuse(vu) => Ok(vu),
            _ => Err(SolidError::invalid_input(OP, "not a vertex use handle")),
        }
    }
}
impl<O: Copy, B: IntersectorBrep<O>> crate::topology::brep::p5::FaceEdgeBackend
    for HandleFaceEdge<'_, O, B>
{
    type Face = O;
    type Vertex = O;
    type Curve = O;
    type UvCurve = O;
    type Vertexuse = O;
    type Output = Option<(O, Option<O>, Option<O>)>;
    fn validate_face(&self, _face: O) -> Result<()> {
        // Upstream only checks the face pointer (`NER(pFace)`), never its surface;
        // a handle is never null, and the caller has already rejected a missing face.
        Ok(())
    }
    fn tolerance(&self) -> Result<f64> {
        self.backend.brep_tolerance(self.brep)
    }
    fn sector(
        &mut self,
        face: O,
        vertex: Option<O>,
        curve: &O,
        uv: Option<&O>,
        start: f64,
        end: f64,
        orientation: OrientType,
        tol: f64,
        all: bool,
    ) -> Result<Option<O>> {
        // NER(cpVertex) before anything is resolved
        let vertex = vertex.ok_or_else(|| {
            SolidError::boolean_null_defect(
                OP,
                BooleanStage::Split,
                "the edge is to be split at no vertex, though the intersector splits an edge \
                 only at the vertex it found or made at the interval's end",
            )
        })?;
        let EntityRef::Vertex(vertex) = self.entity(vertex)? else {
            return Err(SolidError::invalid_input(OP, "not a vertex handle"));
        };
        let curve = self.curve(*curve)?;
        let uv = uv.map(|o| self.curve(*o)).transpose()?;
        let k = self.k;
        let ctx = self
            .backend
            .merge_context_with_curve_identity(face)
            .ok_or_else(|| SolidError::invalid_input(OP, "face handle the owner cannot resolve"))?;
        let EntityRef::Face(f) = ctx.target else {
            return Err(SolidError::invalid_input(OP, "not a face handle"));
        };
        let vu = crate::topology::brep::p5::find_vertex_sector(
            k,
            ctx.brep,
            f,
            Some(vertex),
            &curve,
            uv.as_ref(),
            start,
            end,
            orientation,
            tol,
            all,
        )?;
        Ok(vu.map(|vu| (ctx.handle)(EntityRef::Vertexuse(vu))))
    }
    fn insert(
        &mut self,
        face: O,
        first: O,
        last: O,
        curve: O,
        uv: Option<O>,
        interval: Extent1d,
        orientation: OrientType,
        gap: f64,
        output: &mut Self::Output,
    ) -> Result<()> {
        let first = self.vertexuse(first)?;
        let last = self.vertexuse(last)?;
        let curve = self.curve(curve)?;
        let uv = uv.map(|o| self.curve(o)).transpose()?;
        let k = self.k;
        let mut ctx = self
            .backend
            .merge_context_with_curve_identity(face)
            .ok_or_else(|| SolidError::invalid_input(OP, "face handle the owner cannot resolve"))?;
        let EntityRef::Face(f) = ctx.target else {
            return Err(SolidError::invalid_input(OP, "not a face handle"));
        };
        let made = crate::topology::brep::p9::make_edge_in_face_with_vu_with_curve_identity(
            k,
            ctx.brep,
            crate::topology::brep::p9::EdgeInFaceInput {
                face: Some(f),
                vertices: [Some(first), Some(last)],
                curve: Some(curve),
                uv_trim: uv,
                drop_fail: None,
                interval,
                orientation,
                curve_zone_tol_3d: zone_tol3d(k, gap),
            },
            &mut ctx.notifications,
            ctx.curve_identity,
        )?;
        *output = Some((
            (ctx.handle)(EntityRef::Edge(made.edge)),
            made.loop_.map(|l| (ctx.handle)(EntityRef::Loop(l))),
            made.face.map(|f| (ctx.handle)(EntityRef::Face(f))),
        ));
        Ok(())
    }
}
