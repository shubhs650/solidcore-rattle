// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edge` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::topology::edge::*;


use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{ignore_status, EntityRef, Failure, Result, SolidError};
use crate::geom::a_object;
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{are_same_to_tol, scaled_zero2};
use crate::heal::gap::{EdgeEdgeGap, EdgeFaceGap, VertexEdgeGap};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::proto_topology::p1::owning_topology;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, Edge, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopuseId, RegionId, ShellId, VertexId,
    VertexuseId,
};

pub use crate::topology::edgeuse::p1::edge_brep as brep;
pub use crate::topology::edgeuse::p1::primary_edgeuse;
pub use crate::topology::vertexuse::edge_is_wire as is_wire;

pub const OP: &str = "topology::edge";

/// `SmEdge::GetType`: `SmEdge_TYPE`.
pub const TYPE: i64 = 16016;

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

impl Edge {
    /// `SmEdge()`: no curve, no edge uses, the "inside out" interval and tolerance `0`.
    /// `vertices` fills the skeleton's vertex pair (not an upstream member).
    #[must_use]
    pub const fn new(vertices: [VertexId; 2]) -> Self {
        Self {
            vertices,
            edgeuses: Vec::new(),
            interval: Extent1d::new(),
            tolerance: 0.0,
            curve: None,
        }
    }
}

/// `SmVertex::SetTolerance(tol)` (default arguments; unit `topology.vertex`).
fn vertex_set_tolerance(b: &mut Brep, v: VertexId, tolerance: f64) -> Result<()> {
    crate::topology::vertex::set_tolerance(b, v, tolerance, true, true)
}

/// `GetInterval`: the used interval of the curve.
pub fn interval(b: &Brep, e: EdgeId) -> Result<Extent1d> {
    Ok(b.edge(e)?.interval)
}

/// `SetInterval`. The cached gaps measured over the old interval go with it: each edge
/// use's largest edge/face gap and its gap to the counter-clockwise edge use, the
/// clockwise neighbour's gap to it (measured at this edge's start), and each vertex use's
/// vertex/edge gap. Upstream assigns the interval and keeps them (#20939).
pub fn set_interval(b: &mut Brep, e: EdgeId, new_interval: &Extent1d) -> Result<()> {
    b.edge_mut(e)?.interval = *new_interval;
    for eu in b.edge(e)?.edgeuses.clone() {
        let use_ = b.edgeuse_mut(eu)?;
        use_.max_edge_face_gap = EdgeFaceGap::new();
        use_.edge_ccw_edge_gap = EdgeEdgeGap::new();
        let (cw, vu) = (use_.cw, use_.vertexuse);
        if let Some(cw) = cw {
            b.edgeuse_mut(cw)?.edge_ccw_edge_gap = EdgeEdgeGap::new();
        }
        if let Some(vu) = vu {
            b.vertexuse_mut(vu)?.vertex_edge_gap = VertexEdgeGap::new();
        }
    }
    Ok(())
}

/// `GetCurve`: the edge's 3D curve.
pub fn curve(b: &Brep, e: EdgeId) -> Result<Option<&Curve>> {
    Ok(b.edge(e)?.curve.as_ref())
}

/// `GetTolerance` (`SM_USE_OLDTOL`): `m_sZoneTol3d`.
pub fn tolerance(b: &Brep, e: EdgeId) -> Result<f64> {
    Ok(b.edge(e)?.tolerance)
}

/// The edge's 3D curve as upstream's `GetCurve()` evaluates: an evaluation copy (the
/// curve exactly, owner included) carrying, when the curve has an owner, the edge's
/// tolerance ([`Curve::set_owner_zone_tol_3d`]): the value
/// `SmTol::GetZoneTol3d(const SmObject*)` reads through the curve's edge
/// (`GetEdge()->GetTolerance()`; a curve without owner has no edge there and gets the
/// system tolerance, as `SmApiEdgeComputeLength` does). Not upstream: a port
/// curve cannot reach its edge, so a curve borrowed from the edge record ([`curve`])
/// builds no cache over its owner's tolerance (its length, arc-length parameter and
/// solves return [`SolidError::Unported`] for `SmTol::GetZoneTol3d`); this copy builds
/// them as upstream does. `None` for an edge without curve.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dead edge; those of the curve copy (geometry nested
/// deeper than the shared bound).
pub fn evaluation_curve(b: &Brep, e: EdgeId) -> Result<Option<Curve>> {
    const OP_EVALUATION_CURVE: &str = "topology::edge::evaluation_curve";
    let edge = b.edge(e).map_err(|_| SolidError::NotFound {
        operation: OP_EVALUATION_CURVE,
        entity: EntityRef::Edge(e),
    })?;
    let Some(curve) = edge.curve.as_ref() else {
        return Ok(None);
    };
    let mut copy = curve.clone_for_evaluation()?;
    if copy.owner().is_some() {
        copy.set_owner_zone_tol_3d(Some(edge.tolerance));
    }
    Ok(Some(copy))
}

pub fn primary_deref(b: &Brep, e: EdgeId) -> Result<EdgeuseId> {
    primary_edgeuse(b, e)?.ok_or_else(|| null("edge without primary edge use"))
}

pub fn mate_deref(b: &Brep, eu: EdgeuseId) -> Result<EdgeuseId> {
    eu1::mate(b, eu)?.ok_or_else(|| null("edge use without mate"))
}

/// The vertex of an edge use's vertex use (`GetVertexuse()->GetVertex()`).
fn eu_vertex(b: &Brep, eu: EdgeuseId) -> Result<Option<VertexId>> {
    let vu = eu1::vertexuse(b, eu)?.ok_or_else(|| null("edge use without vertex use"))?;
    Ok(b.vertexuse(vu)?.vertex)
}

/// `IsClosed`: the primary edge use and its mate start at the same vertex.
pub fn is_closed(b: &Brep, e: EdgeId) -> Result<bool> {
    let prim = primary_deref(b, e)?;
    let v0 = eu_vertex(b, prim)?;
    let v1 = eu_vertex(b, mate_deref(b, prim)?)?;
    Ok(v0 == v1)
}

/// `GetEdgeuseOfFace`: the first [`OrientType::Same`] edge use on `face`, else the
/// last one found; `None` for no face or no edge use on it.
pub fn edgeuse_of_face(b: &Brep, e: EdgeId, face: Option<FaceId>) -> Result<Option<EdgeuseId>> {
    let mut ret = None;
    let Some(face) = face else {
        return Ok(ret);
    };
    for eu in edgeuses(b, e, None, None)? {
        if eu1::face(b, eu)? == Some(face) {
            // remember any found edgeuses
            ret = Some(eu);
            // use the 1st same oriented edgeuse found
            if eu1::orientation(b, eu)? == OrientType::Same {
                break;
            }
        }
    }
    Ok(ret)
}

/// Not upstream: whether `face` lies on both sides of the edge, two of the edge's uses on
/// the face's upward face use (a seam: the face closing on itself across the edge). Such an
/// edge bounds no material; it is where the surface's parametrisation ends
/// (docs/booleans.md, "Seams and poles").
///
/// # Errors
///
/// Those of the face use and edge use queries.
pub fn face_on_both_sides(b: &Brep, e: EdgeId, face: FaceId) -> Result<bool> {
    let upward = face2::upward_faceuse(b, face)?;
    let mut count = 0usize;
    for eu in edgeuses(b, e, None, None)? {
        if eu1::face(b, eu)? == Some(face) && eu1::faceuse(b, eu)? == upward {
            count += 1;
        }
    }
    Ok(count >= 2)
}

// ---- collections --------------------------------------------------------------------------

/// The optional attribute filter of the collection queries (`pOptAttributeId`): only
/// entities carrying an attribute with id `attribute_id` in `attributes`, where each
/// entity is attributed under `key_of(entity)`.
#[derive(Clone, Copy)]
pub struct AttributeFilter<'a> {
    /// The attribute store.
    pub attributes: &'a AttributeStore,
    /// `*pOptAttributeId`.
    pub attribute_id: u64,
    /// The identity each topology entity is attributed under.
    pub key_of: &'a dyn Fn(EntityRef) -> ObjectKey,
}

impl core::fmt::Debug for AttributeFilter<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("AttributeFilter")
            .field("attribute_id", &self.attribute_id)
            .finish_non_exhaustive()
    }
}

impl AttributeFilter<'_> {
    /// `FindAttribute(attribute_id) != NULL` of `entity`.
    #[must_use]
    pub fn matches(&self, entity: EntityRef) -> bool {
        self.attributes
            .find_attribute((self.key_of)(entity), self.attribute_id)
            .is_some()
    }
}

/// `GetEdgeuses`: the edge use list from its head; with `attribute`, those carrying the
/// attribute (and connected to `connected_to` when given); else with `connected_to`,
/// those connected to it.
pub fn edgeuses(
    b: &Brep,
    e: EdgeId,
    attribute: Option<&AttributeFilter<'_>>,
    connected_to: Option<EntityRef>,
) -> Result<Vec<EdgeuseId>> {
    let list = &b.edge(e)?.edgeuses;
    match (attribute, connected_to) {
        (None, None) => Ok(list.clone()),
        (Some(filter), _) => {
            let mut out = Vec::new();
            for &eu in list {
                if filter.matches(EntityRef::Edgeuse(eu))
                    && (connected_to.is_none() || eu1::is_connected_to(b, eu, connected_to)?)
                {
                    out.push(eu);
                }
            }
            Ok(out)
        }
        (None, Some(_)) => {
            let mut out = Vec::new();
            for &eu in list {
                if eu1::is_connected_to(b, eu, connected_to)? {
                    out.push(eu);
                }
            }
            Ok(out)
        }
    }
}

/// `GetFaces`: the distinct faces of the loop edge uses in list order (loop edge uses
/// without face are skipped), filtered by `attribute`.
pub fn faces(b: &Brep, e: EdgeId, attribute: Option<&AttributeFilter<'_>>) -> Result<Vec<FaceId>> {
    let mut out: Vec<FaceId> = Vec::new();
    for &eu in &b.edge(e)?.edgeuses {
        if eu1::is_loop_edgeuse(b, eu)? {
            // Skip dangling loop-typed edgeuses
            let Some(face) = eu1::face(b, eu)? else {
                continue;
            };
            if !out.contains(&face) && attribute.is_none_or(|f| f.matches(EntityRef::Face(face))) {
                out.push(face);
            }
        }
    }
    Ok(out)
}

/// `GetShells`: the distinct shells of the edge uses (a `None` for edge uses without
/// shell), filtered by `attribute`.
pub fn shells(
    b: &Brep,
    e: EdgeId,
    attribute: Option<&AttributeFilter<'_>>,
) -> Result<Vec<Option<ShellId>>> {
    let mut out = Vec::new();
    for &eu in &b.edge(e)?.edgeuses {
        let shell = eu1::shell(b, eu)?;
        let keep = match attribute {
            None => true,
            Some(f) => {
                let s = shell.ok_or_else(|| null("GetShells: edge use without shell"))?;
                f.matches(EntityRef::Shell(s))
            }
        };
        if keep && !out.contains(&shell) {
            out.push(shell);
        }
    }
    Ok(out)
}

/// `GetRegions`: the distinct regions of the edge uses' shells (a `None` for shells
/// without region), filtered by `attribute`.
pub fn regions(
    b: &Brep,
    e: EdgeId,
    attribute: Option<&AttributeFilter<'_>>,
) -> Result<Vec<Option<RegionId>>> {
    let mut out = Vec::new();
    for &eu in &b.edge(e)?.edgeuses {
        let shell = eu1::shell(b, eu)?.ok_or_else(|| null("GetRegions: edge use without shell"))?;
        let region = eu1::shell_region(b, shell)?;
        let keep = match attribute {
            None => true,
            Some(f) => {
                let r = region.ok_or_else(|| null("GetRegions: shell without region"))?;
                f.matches(EntityRef::Region(r))
            }
        };
        if keep && !out.contains(&region) {
            out.push(region);
        }
    }
    Ok(out)
}

/// The start and end vertex use of the edge (`GetVertexuses`' pair), `None` without
/// primary edge use.
pub fn vertexuse_pair(
    b: &Brep,
    e: EdgeId,
) -> Result<Option<(Option<VertexuseId>, Option<VertexuseId>)>> {
    let Some(prim) = primary_edgeuse(b, e)? else {
        return Ok(None);
    };
    let mate = mate_deref(b, prim)?;
    let (p, m) = (eu1::vertexuse(b, prim)?, eu1::vertexuse(b, mate)?);
    Ok(Some(if eu1::orientation(b, prim)? == OrientType::Same {
        (p, m)
    } else {
        (m, p)
    }))
}

/// `GetVertices(SmTArray&, ULONG*)`: the start vertex, then the end vertex when it is
/// set and differs; filtered by `attribute`; empty without primary edge use.
pub fn vertices(
    b: &Brep,
    e: EdgeId,
    attribute: Option<&AttributeFilter<'_>>,
) -> Result<Vec<Option<VertexId>>> {
    let mut out = Vec::new();
    let Some((vu1_, vu2_)) = vertexuse_pair(b, e)? else {
        return Ok(out);
    };
    let vertex_of = |vu: Option<VertexuseId>| -> Result<Option<VertexId>> {
        let vu = vu.ok_or_else(|| null("GetVertices: edge use without vertex use"))?;
        Ok(b.vertexuse(vu)?.vertex)
    };
    let v1 = vertex_of(vu1_)?;
    let v2 = vertex_of(vu2_)?;
    let has = |v: Option<VertexId>| -> Result<bool> {
        match attribute {
            None => Ok(true),
            Some(f) => {
                let v = v.ok_or_else(|| null("GetVertices: null vertex"))?;
                Ok(f.matches(EntityRef::Vertex(v)))
            }
        }
    };
    if has(v1)? {
        out.push(v1);
    }
    if v2.is_some() && v2 != v1 && has(v2)? {
        out.push(v2);
    }
    Ok(out)
}

/// `GetNumberFaceOccurances`: the number of edge uses on `face`'s upward face use.
pub fn number_face_occurances(b: &Brep, e: EdgeId, face: Option<FaceId>) -> Result<usize> {
    let face = face.ok_or_else(|| null("GetNumberFaceOccurances: null face"))?;
    let fu = face2::upward_faceuse(b, face)?;
    let mut count = 0;
    for &eu in &b.edge(e)?.edgeuses {
        if eu1::faceuse(b, eu)? == fu {
            count += 1;
        }
    }
    Ok(count)
}

// ---- vertices -----------------------------------------------------------------------------

/// `GetVertex`: the vertex of the primary edge use.
pub fn vertex(b: &Brep, e: EdgeId) -> Result<Option<VertexId>> {
    eu_vertex(b, primary_deref(b, e)?)
}

/// `GetVertices(SmVertex*&, SmVertex*&)`: the start and end vertex.
pub fn start_end_vertices(b: &Brep, e: EdgeId) -> Result<(Option<VertexId>, Option<VertexId>)> {
    let prim = primary_deref(b, e)?;
    if eu1::orientation(b, prim)? == OrientType::Same {
        Ok((eu_vertex(b, prim)?, eu_vertex(b, mate_deref(b, prim)?)?))
    } else {
        let end = eu_vertex(b, prim)?;
        Ok((eu_vertex(b, mate_deref(b, prim)?)?, end))
    }
}

/// `GetStartVertex`.
pub fn start_vertex(b: &Brep, e: EdgeId) -> Result<Option<VertexId>> {
    let prim = primary_deref(b, e)?;
    if eu1::orientation(b, prim)? == OrientType::Same {
        eu_vertex(b, prim)
    } else {
        eu_vertex(b, mate_deref(b, prim)?)
    }
}

/// `GetEndVertex`.
pub fn end_vertex(b: &Brep, e: EdgeId) -> Result<Option<VertexId>> {
    let prim = primary_deref(b, e)?;
    if eu1::orientation(b, prim)? == OrientType::Same {
        eu_vertex(b, mate_deref(b, prim)?)
    } else {
        eu_vertex(b, prim)
    }
}

/// `GetOtherVertex`: the edge's other vertex than `vertex`; `None` when an end is
/// missing or `vertex` is neither end (upstream signals `SM_ERR`).
pub fn other_vertex(b: &Brep, e: EdgeId, vertex: Option<VertexId>) -> Result<Option<VertexId>> {
    let mut v1 = None;
    let mut v2 = None;
    if let Some(prim) = primary_edgeuse(b, e)? {
        if let Some(vu) = eu1::vertexuse(b, prim)? {
            v1 = b.vertexuse(vu)?.vertex;
        }
        if let Some(m) = eu1::mate(b, prim)? {
            if let Some(vu) = eu1::vertexuse(b, m)? {
                v2 = b.vertexuse(vu)?.vertex;
            }
        }
    }
    let (Some(a), Some(c)) = (v1, v2) else {
        return Ok(None);
    };
    if Some(a) == vertex {
        Ok(Some(c))
    } else if Some(c) == vertex {
        Ok(Some(a))
    } else {
        Ok(None)
    }
}

/// `SmLoopuse::GetEdges(SmTArray&)` without filter (CO-PORTED from unit
/// `topology.loopuse`): the distinct edges of an edge loop use's edge uses in CCW order
/// (a `None` for an edge use without edge); empty for a vertex loop use.
fn loopuse_edges(b: &Brep, lu: LoopuseId) -> Result<Vec<Option<EdgeId>>> {
    let mut out = Vec::new();
    for eu in eu1::loopuse_edgeuses(b, lu)? {
        let e = eu1::edge(b, eu)?;
        if !out.contains(&e) {
            out.push(e);
        }
    }
    Ok(out)
}

/// `IsConnectedTo`: whether the edge connects to `target` (a vertex use of its edge
/// uses, one of its vertices, itself, one of its edge uses, a face or face use of one of
/// its faces, a loop or loop use through which it runs, one of its shells or regions);
/// `true` for `None` and any other kind.
pub fn is_connected_to(b: &Brep, e: EdgeId, target: Option<EntityRef>) -> Result<bool> {
    // no work - no Topo
    let Some(target) = target else {
        return Ok(true);
    };
    match target {
        EntityRef::Vertexuse(vu) => match eu1::vertexuse_edgeuse(b, vu)? {
            Some(eu) => Ok(eu1::edge(b, eu)? == Some(e)),
            None => Ok(false),
        },
        EntityRef::Vertex(v) => Ok(vertices(b, e, None)?.contains(&Some(v))),
        EntityRef::Edge(other) => Ok(other == e),
        EntityRef::Edgeuse(eu) => Ok(eu1::edge(b, eu)? == Some(e)),
        EntityRef::Face(f) => Ok(faces(b, e, None)?.contains(&f)),
        EntityRef::Faceuse(fu) => {
            // an Edge is always connected to both Face Faceuses
            match eu1::faceuse_face(b, fu)? {
                Some(f) => Ok(faces(b, e, None)?.contains(&f)),
                None => Ok(false),
            }
        }
        EntityRef::Loop(l) => {
            let lu = b
                .loop_(l)?
                .loopuse
                .ok_or_else(|| null("IsConnectedTo: loop without loop use"))?;
            Ok(loopuse_edges(b, lu)?.contains(&Some(e)))
        }
        EntityRef::Loopuse(lu) => Ok(loopuse_edges(b, lu)?.contains(&Some(e))),
        EntityRef::Shell(s) => Ok(shells(b, e, None)?.contains(&Some(s))),
        EntityRef::Region(r) => Ok(regions(b, e, None)?.contains(&Some(r))),
        // arrive here when cpConnectTgt is an unsupported type - return TRUE
        EntityRef::Brep(_) => Ok(true),
    }
}

// ---- edits --------------------------------------------------------------------------------

/// `SetTolerance` (`SM_USE_OLDTOL`): sets the edge tolerance (only growing it when
/// `update_only_if_larger`, upstream default `TRUE`) and, with
/// `cascade_to_boundaries` (default `TRUE`), grows the vertex tolerances to it.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] where upstream dereferences null (cascading without
/// primary edge use or vertex use); [`SolidError::NotFound`] for a dangling id.
pub fn set_tolerance(
    b: &mut Brep,
    e: EdgeId,
    new_tolerance: f64,
    update_only_if_larger: bool,
    cascade_to_boundaries: bool,
) -> Result<()> {
    // set tolerances - when asked skip shrinking tolerances
    if new_tolerance <= b.edge(e)?.tolerance && update_only_if_larger {
        return Ok(());
    }

    // set tolerance
    b.edge_mut(e)?.tolerance = new_tolerance;

    // when asked - make sure Edge->VertexTols at least as big as thie EdgeTol
    if cascade_to_boundaries {
        let v = vertex(b, e)?;
        let ov = other_vertex(b, e, v)?;
        for v in [v, ov].into_iter().flatten() {
            if b.vertex(v)?.tolerance < new_tolerance {
                vertex_set_tolerance(b, v, new_tolerance)?;
            }
        }
    }
    Ok(())
}

/// The caller's state [`notify`] and [`set_curve`] pass notifications through.
/// A missing context means no context callbacks, not the kernel's context.
pub struct NotifyEnv<'a> {
    /// The topology records (`SmTopology` members) of the notified objects, keyed by
    /// their notification identities. The caller's own keys ([`NotifyEnv::key_of`]) are
    /// the caller's to keep distinct; the kernel-issued ones (curves, objects of callers
    /// without identities of their own) are unique only within one identity domain
    /// (`geom::context`), so a store holding them belongs to one domain: not shared
    /// across two contexts, nor across a `Context::take_notify_lease` that is not given
    /// back.
    pub records: &'a mut topo::NotifyRecords,
    /// The attribute store (keyed like [`NotifyEnv::records`], and scoped the same way).
    pub attributes: &'a mut AttributeStore,
    /// The context of the objects (`GetContext`).
    pub context: Option<&'a mut Context>,
    /// The identity each topology entity is notified under (the caller's; keys from
    /// `geom::context::KERNEL_KEY_BASE` up are the kernel's).
    pub key_of: &'a dyn Fn(EntityRef) -> ObjectRef,
}

impl core::fmt::Debug for NotifyEnv<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("NotifyEnv")
            .field("records", &self.records.len())
            .finish_non_exhaustive()
    }
}
