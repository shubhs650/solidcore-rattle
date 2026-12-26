// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::proto_topology::p1::proto` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::topology::proto_topology::p1::proto::*;
use crate::methods::*;

use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::p2::Curve;
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::certified::next_up;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{within_coincidence_tol, xsect_tol3d, zone_tol3d, GAP_REMEASURE_ULPS};
use crate::intersect::curve_class::{src_zone_tol_3d_of, CurveClassification, CurveInterval};
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::math::gamma;
use crate::query::api_queries::face_normal_at_uv;
use crate::query::face::p2 as face_p2;
use crate::surface::surface::Surface;
use crate::topology::brep::p2 as brep_p2;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2_topology;
use crate::topology::proto_topology::p2::EXACT_TOL_FACTOR;
use crate::topology::topology as topo;
use crate::topology::{edge, vertex, vertexuse, Brep, EdgeId, FaceId, VertexId};

use crate::curve::curve::p1::GlobalPointSolveOptions;

use crate::error::topology::TopologyFailure;

/// The B-rep topology walks the proto topology makes over the handles' vertices,
/// edges and faces (`sm_AreConnected`, `SmProtoVertex::GetFinalVertex`,
/// `sm_FindEDOnDegenFace`). [`Brep`] answers them for [`EntityRef`] handles of its
/// own entities.
pub trait ProtoTopology<O> {
    /// `SmVertex::GetVertexuses`, each use's face (`SmVertexuse::GetFaceuse`, then
    /// `SmFaceuse::GetFace`): `None` for a use without face use or face.
    ///
    /// # Errors
    ///
    /// Those of the implementation's topology walk.
    fn vertex_use_faces(&self, vertex: O) -> Result<Vec<Option<O>>>;
    /// `SmEdge::GetEdgeuses`, each use's face (`SmEdgeuse::GetFace`).
    ///
    /// # Errors
    ///
    /// Those of the implementation's topology walk.
    fn edge_use_faces(&self, edge: O) -> Result<Vec<Option<O>>>;
    /// `SmEdge::GetStartVertex`.
    ///
    /// # Errors
    ///
    /// Those of the implementation's topology walk (an edge without primary edge use
    /// is a `NULL` dereference upstream).
    fn edge_start_vertex(&self, edge: O) -> Result<Option<O>>;
    /// `SmEdge::GetOtherVertex`: `None` when `vertex` is not an end of the edge.
    ///
    /// # Errors
    ///
    /// Those of the implementation's topology walk.
    fn edge_other_vertex(&self, edge: O, vertex: Option<O>) -> Result<Option<O>>;
    /// `SmVertex::GetPoint`.
    ///
    /// # Errors
    ///
    /// Those of the implementation's lookup.
    fn vertex_point(&self, vertex: O) -> Result<Point3>;
    /// `SmEdge::GetBrep`: the identity of the edge's B-rep, `None` without one.
    ///
    /// # Errors
    ///
    /// Those of the implementation's topology walk.
    fn edge_brep(&self, edge: O) -> Result<Option<ObjectKey>>;
    /// `SmEdge::GetFaces`.
    ///
    /// # Errors
    ///
    /// Those of the implementation's topology walk.
    fn edge_faces(&self, edge: O) -> Result<Vec<O>>;
    /// Not upstream: a point of the planar face `face` and its normal out of its body;
    /// `None` for a face that is not planar, or whose B-rep the implementation does not
    /// have (the default).
    ///
    /// # Errors
    ///
    /// Those of the implementation's queries.
    fn face_outward_plane(&self, k: &Kernel, face: O) -> Result<Option<(Point3, Vec3)>> {
        let _ = (k, face);
        Ok(None)
    }
}

/// [`ProtoTopology::face_outward_plane`] of face `f` of `b`. A normal that cannot be
/// read gives `None`, except for a stop.
///
/// # Errors
///
/// Those of the face's lookups and of its planarity test.
pub fn outward_plane(k: &Kernel, b: &Brep, f: FaceId) -> Result<Option<(Point3, Vec3)>> {
    let Some(surface) = face_p2_topology::surface(b, f)? else {
        return Ok(None);
    };
    let planar = surface.is_planar(k, face_p2_topology::tolerance(b, f)?)?;
    let Some(faceuse) = face_p2_topology::outer_faceuse(b, f)? else {
        return Ok(None);
    };
    if !planar.is_planar {
        return Ok(None);
    }
    let uv = face_p2_topology::uv_domain(b, f)?.mid();
    match face_normal_at_uv(k, b, f, uv, faceuse) {
        Ok(normal) => Ok(Some((planar.point, normal.value))),
        Err(e) if e.is_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// The walks over one B-rep's own entities, through units `topology.vertex`,
/// `topology.vertexuse`, `topology.edge` and `topology.edgeuse_p1`.
impl ProtoTopology<EntityRef> for Brep {
    fn vertex_use_faces(&self, vertex: EntityRef) -> Result<Vec<Option<EntityRef>>> {
        let mut out = Vec::new();
        for vu in vertex::vertexuses(self, vertex_id(vertex)?)? {
            let face = match vertexuse::faceuse(self, vu)? {
                Some(fu) => eu1::faceuse_face(self, fu)?,
                None => None,
            };
            out.push(face.map(EntityRef::Face));
        }
        Ok(out)
    }

    fn edge_use_faces(&self, edge: EntityRef) -> Result<Vec<Option<EntityRef>>> {
        let mut out = Vec::new();
        for eu in edge::edgeuses(self, edge_id(edge)?, None, None)? {
            out.push(eu1::face(self, eu)?.map(EntityRef::Face));
        }
        Ok(out)
    }

    fn edge_start_vertex(&self, edge: EntityRef) -> Result<Option<EntityRef>> {
        Ok(edge::start_vertex(self, edge_id(edge)?)?.map(EntityRef::Vertex))
    }

    fn edge_other_vertex(
        &self,
        edge: EntityRef,
        vertex: Option<EntityRef>,
    ) -> Result<Option<EntityRef>> {
        let v = match vertex {
            Some(v) => Some(vertex_id(v)?),
            None => None,
        };
        Ok(edge::other_vertex(self, edge_id(edge)?, v)?.map(EntityRef::Vertex))
    }

    fn vertex_point(&self, vertex: EntityRef) -> Result<Point3> {
        vertex::point(self, vertex_id(vertex)?)
    }

    fn edge_brep(&self, edge: EntityRef) -> Result<Option<ObjectKey>> {
        Ok(eu1::edge_brep(self, edge_id(edge)?)?.map(Brep::key))
    }

    fn edge_faces(&self, edge: EntityRef) -> Result<Vec<EntityRef>> {
        Ok(edge::faces(self, edge_id(edge)?, None)?
            .into_iter()
            .map(EntityRef::Face)
            .collect())
    }

    fn face_outward_plane(&self, k: &Kernel, face: EntityRef) -> Result<Option<(Point3, Vec3)>> {
        match face {
            EntityRef::Face(f) => outward_plane(k, self, f),
            _ => Err(dangling("handle is not a face")),
        }
    }
}

/// `sm_AreConnected(const SmVertex*, const SmFace*)`.
fn are_connected_vertex_face<O: Copy + PartialEq>(
    topology: &impl ProtoTopology<O>,
    vtx: O,
    face: O,
) -> Result<bool> {
    for f in topology.vertex_use_faces(vtx)? {
        if f == Some(face) {
            return Ok(true);
        }
    }

    Ok(false)
}

/// `sm_AreConnected(const SmEdge*, const SmFace*)`.
fn are_connected_edge_face<O: Copy + PartialEq>(
    topology: &impl ProtoTopology<O>,
    edge: O,
    face: O,
) -> Result<bool> {
    for f in topology.edge_use_faces(edge)? {
        if f == Some(face) {
            return Ok(true);
        }
    }

    Ok(false)
}

/// `sm_AreConnected(const SmVertex*, const SmEdge*)`.
fn are_connected_vertex_edge<O: Copy + PartialEq>(
    topology: &impl ProtoTopology<O>,
    vertex: O,
    edge: O,
) -> Result<bool> {
    let vtx = topology.edge_start_vertex(edge)?;
    if vtx == Some(vertex) {
        return Ok(true);
    }

    let vtx = topology.edge_other_vertex(edge, vtx)?;
    if vtx == Some(vertex) {
        return Ok(true);
    }

    Ok(false)
}

/// Whether two topology objects are neighbours in their B-rep
/// (`sm_AreConnected(const SmTopology*, const SmTopology*)`): the same object, or a
/// face and a boundary edge or vertex, or an edge and a boundary vertex; any other
/// pair is not connected.
///
/// # Errors
///
/// Those of the `topology` walks.
pub fn are_connected<O: ClassObject + 'static>(
    topology: &impl ProtoTopology<O>,
    topo1: Option<O>,
    topo2: Option<O>,
) -> Result<bool> {
    use ClassObjectKind as K;
    if topo1 == topo2 {
        return Ok(true);
    }
    let of_kind = |o: Option<O>, k: K| o.filter(|o| o.class_kind() == k);

    if let Some(face1) = of_kind(topo1, K::Face) {
        if let Some(edge2) = of_kind(topo2, K::Edge) {
            return are_connected_edge_face(topology, edge2, face1);
        }
        if let Some(vertex2) = of_kind(topo2, K::Vertex) {
            return are_connected_vertex_face(topology, vertex2, face1);
        }
    }
    if let Some(edge1) = of_kind(topo1, K::Edge) {
        if let Some(face2) = of_kind(topo2, K::Face) {
            return are_connected_edge_face(topology, edge1, face2);
        }
        if let Some(vertex2) = of_kind(topo2, K::Vertex) {
            return are_connected_vertex_edge(topology, vertex2, edge1);
        }
    }
    if let Some(vertex1) = of_kind(topo1, K::Vertex) {
        if let Some(face2) = of_kind(topo2, K::Face) {
            return are_connected_vertex_face(topology, vertex1, face2);
        }
        if let Some(edge2) = of_kind(topo2, K::Edge) {
            return are_connected_vertex_edge(topology, vertex1, edge2);
        }
    }
    Ok(false)
}

/// Which of two coincident edges of one B-rep lies on a degenerate face and can be
/// deleted (`sm_FindEDOnDegenFace`; 0 neither, 1 the first, 2 the second): 0 when the
/// edges share no face.
///
/// # Errors
///
/// `SM_ERR_ASSERT_FAILURE` for edges of different B-reps; those of the `topology`
/// walks; [`SolidError::Unported`] for a shared face (`SmFace::GetEdges`, unit
/// `topology.face_p4`).
pub fn find_ed_on_degen_face<O: Copy + PartialEq>(
    topology: &impl ProtoTopology<O>,
    edge1: O,
    edge2: O,
) -> Result<u64> {
    // Check inputs
    let brep1 = topology.edge_brep(edge1)?;
    let brep2 = topology.edge_brep(edge2)?;
    if brep1 != brep2 {
        return Err(SolidError::topology(
            OP_DEGEN,
            TopologyFailure::EdgesOnDifferentBreps,
        ));
    }

    // Find shared faces (FindCommonElements: the second list's faces found in the first)
    let ed1_fs = topology.edge_faces(edge1)?;
    let ed2_fs = topology.edge_faces(edge2)?;
    let common: Vec<O> = ed2_fs.into_iter().filter(|f| ed1_fs.contains(f)).collect();

    // Degenerate face has 2 edges within tol of edge on other brep
    if let Some(face) = common.first() {
        let _ = face;
        // UNPORTED(topology.face_p4): SmFace::GetEdges, then SmBrep::DeleteFace(pFace,
        // FALSE, TRUE, &sTopos)
        // Proof (unreachable): the only caller, `CanCombineEdgeDefinitions`, gets here
        // with two different edges of one B-rep, which `sm_AreConnected` (no edge-edge
        // case, upstream and `are_connected`) reports unconnected, so it has already
        // returned 0. Upstream's `DeleteFace` without `bDeleteEdgesVertices` also leaves
        // `sTopos` empty, so even a reached call would answer 0 (its only effect being
        // the face deletion).
        return Err(SolidError::unported("SmFace::GetEdges", "topology.face_p4"));
    }

    // If no common faces, or deleted common face w/out deleting edge, then we have
    // coincident unstitched edges
    Ok(0)
}
