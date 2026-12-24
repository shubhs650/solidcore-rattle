// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::vertex` has in this crate, besides all that the crates below have under this name.



use crate::curve::curve::{Curve, CurveEvaluate, CurveKind};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::heal::gap::{VertexEdgeGap, VertexFaceGap};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, PI};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::poly::PolyVertexId;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::proto_topology::p1::owning_topology;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertexuse;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, LoopuseStart, RegionId, ShellId,
    VertexId, VertexuseId, VertexuseOwner,
};

const OP: &str = "topology::vertex";

/// `SmVertex_TYPE` (`TOPO_BASE_TYPE + 21`).
pub const TYPE: i64 = 16021;

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Pushes `x` unless it is already in `v` (`SmTArray::AddUnique`).
fn add_unique<T: PartialEq>(v: &mut Vec<T>, x: T) {
    if !v.contains(&x) {
        v.push(x);
    }
}

// ---- simple access ---------------------------------------------------------------------

/// `GetPoint`: the vertex position.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn point(b: &Brep, v: VertexId) -> Result<Point3> {
    Ok(b.vertex(v)?.point)
}

/// `GetTolerance` (`SM_USE_OLDTOL`): the stored zone tolerance.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn tolerance(b: &Brep, v: VertexId) -> Result<f64> {
    Ok(b.vertex(v)?.tolerance)
}

/// `SetTolerance` (`SM_USE_OLDTOL`): sets the tolerance to `new_zone_tol_3d` (an
/// `SmZoneTol3d` value: a caller passing a double converts it with
/// [`tol::zone_tol3d`], as C++ does at the call), unless `update_only_if_larger`
/// (upstream's default `TRUE`) and it is not larger than the current one.
/// `cascade_to_boundaries` (default `TRUE`) is unused upstream.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn set_tolerance(
    b: &mut Brep,
    v: VertexId,
    new_zone_tol_3d: f64,
    update_only_if_larger: bool,
    cascade_to_boundaries: bool,
) -> Result<()> {
    // SM_REF1(bCascadeToBndries): not used here
    let _ = cascade_to_boundaries;
    let r = b.vertex_mut(v)?;

    // set tolerances - when asked skip shrinking tolerances
    if !update_only_if_larger || new_zone_tol_3d > r.tolerance {
        r.tolerance = new_zone_tol_3d;
    }
    Ok(())
}

/// `GetVertexuses`: the vertex uses in list order.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn vertexuses(b: &Brep, v: VertexId) -> Result<Vec<VertexuseId>> {
    Ok(b.vertex(v)?.vertexuses.clone())
}

/// The vertex of the vertex use at the start of edge use `eu`
/// (`pEU->GetVertexuse()->GetVertex()`, dereferencing the vertex use).
pub fn edgeuse_vertex(b: &Brep, eu: Option<EdgeuseId>) -> Result<Option<VertexId>> {
    let eu = eu.ok_or_else(|| null("edge without primary edge use or mate"))?;
    let vu = b
        .edgeuse(eu)?
        .vertexuse
        .ok_or_else(|| null("edge use without vertex use"))?;
    Ok(b.vertexuse(vu)?.vertex)
}

/// `SmEdge::GetVertices(rVertices)` without attribute filter (CO-PORTED from unit
/// `topology.edge`): the start vertex (possibly null), then the end vertex when it is
/// another non-null vertex; empty without primary edge use.
///
/// # Errors
///
/// As [`edge_vertex_pair`] (without the missing primary edge use).
pub fn edge_vertices(b: &Brep, e: EdgeId) -> Result<Vec<Option<VertexId>>> {
    let Some(prim) = eu1::primary_edgeuse(b, e)? else {
        return Ok(Vec::new());
    };
    let mate = eu1::mate(b, prim)?;
    let (v1, v2) = if b.edgeuse(prim)?.orientation == OrientType::Same {
        (edgeuse_vertex(b, Some(prim))?, edgeuse_vertex(b, mate)?)
    } else {
        let v2 = edgeuse_vertex(b, Some(prim))?;
        (edgeuse_vertex(b, mate)?, v2)
    };
    let mut out = vec![v1];
    if v2.is_some() && v2 != v1 {
        out.push(v2);
    }
    Ok(out)
}

/// `SmLoopuse::GetVertices` without attribute filter (CO-PORTED from unit
/// `topology.loopuse`): the vertex of a vertex loop use, else the vertices at the start
/// of the loop's edge uses in CCW order (each once; a null vertex is kept as `None`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
/// vertex loop use without vertex use, an edge use without vertex use, or a CCW chain
/// that does not return to its start within the B-rep's edge use count.
pub fn loopuse_vertices(b: &Brep, lu: LoopuseId) -> Result<Vec<Option<VertexId>>> {
    let start = match b.loopuse(lu)?.start {
        // When Loopuse_TYPE - get the only Vertex
        LoopuseStart::Vertexuse(vu) => {
            let vu = vu.ok_or_else(|| null("vertex loop use without vertex use"))?;
            return Ok(vec![b.vertexuse(vu)?.vertex]);
        }
        LoopuseStart::Edgeuse(eu) => eu,
        LoopuseStart::Unknown => None,
    };
    let mut out = Vec::new();
    let mut eu = start;
    let mut visited = 0usize;
    loop {
        // for NULL terminated lists
        let Some(cur) = eu else {
            return Ok(out);
        };
        if visited > b.edgeuses().len() {
            return Err(null("loop use CCW chain does not close"));
        }
        visited += 1;
        let vu = b
            .edgeuse(cur)?
            .vertexuse
            .ok_or_else(|| null("loop edge use without vertex use"))?;
        add_unique(&mut out, b.vertexuse(vu)?.vertex);
        eu = b.edgeuse(cur)?.ccw;
        if eu == start {
            return Ok(out);
        }
    }
}

/// `SmLoop::GetVertices` (CO-PORTED from unit `topology.loopuse`): those of the loop's
/// loop use ([`loopuse_vertices`]).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a loop without loop use; those of
/// [`loopuse_vertices`].
pub fn loop_vertices(b: &Brep, l: LoopId) -> Result<Vec<Option<VertexId>>> {
    let lu = b
        .loop_(l)?
        .loopuse
        .ok_or_else(|| null("loop without loop use"))?;
    loopuse_vertices(b, lu)
}

/// `GetVertexusesOfFace`: the vertex uses whose face use's face is `face` (empty for no
/// face), only those connected to `connect` when given
/// ([`vertexuse::is_connected_to`]).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`vertexuse::faceuse`] and
/// [`vertexuse::is_connected_to`].
pub fn vertexuses_of_face(
    b: &Brep,
    v: VertexId,
    face: Option<FaceId>,
    connect: Option<EntityRef>,
) -> Result<Vec<VertexuseId>> {
    // init return; no work - no face
    let mut out = Vec::new();
    let Some(f) = face else {
        return Ok(out);
    };

    // for every Vertexuse - check for a face == pFace match
    for vu in vertexuses(b, v)? {
        let Some(fu) = vertexuse::faceuse(b, vu)? else {
            continue;
        };
        if b.faceuse(fu)?.face == Some(f) {
            // remember any found Vertexuses that pass the ConnectTgt test
            if connect.is_none() || vertexuse::is_connected_to(b, vu, connect)? {
                out.push(vu);
            }
        }
    }
    Ok(out)
}

// ---- adjacent topology ---------------------------------------------------------------------

/// `GetEdges`: the edges of the vertex's edge vertex uses, each once, in vertex use
/// order; only those whose edge use is on `face` when given.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for an
/// edge vertex use without edge use, a loop use without face use (upstream
/// dereferences null) or an edge use without edge.
pub fn edges(b: &Brep, v: VertexId, face: Option<FaceId>) -> Result<Vec<EdgeId>> {
    let mut out = Vec::new();

    // for every vertexuse
    for vu in vertexuses(b, v)? {
        // when vertexuse is an edgeVertexuse type
        if vertexuse::is_edge_vertexuse(b, vu)? {
            let eu = vertexuse::edgeuse(b, vu)?
                .ok_or_else(|| null("GetEdges: edge vertex use without edge use"))?;
            let f = eu1::face(b, eu)?;
            let e = eu1::edge(b, eu)?;

            // add the edge to the list
            if face.is_none() || face == f {
                let e = e.ok_or_else(|| null("GetEdges: edge use without edge"))?;
                add_unique(&mut out, e);
            }
        }
    }
    Ok(out)
}

/// Not upstream: whether `face` surrounds the vertex on every side: the vertex has edges and
/// each is a seam of `face` ([`crate::topology::edge::face_on_both_sides`]), as a sphere's
/// pole. Such a vertex bounds no material; it is a point where the surface's
/// parametrisation degenerates (docs/booleans.md, "Seams and poles").
///
/// # Errors
///
/// Those of [`edges`] and of the edge use queries.
pub fn inside_face(b: &Brep, v: VertexId, face: FaceId) -> Result<bool> {
    let all = edges(b, v, None)?;
    if all.is_empty() {
        return Ok(false);
    }
    for e in all {
        if !crate::topology::edge::face_on_both_sides(b, e, face)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `GetFaces`: the faces of the vertex's face uses, each once.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// [`vertexuse::faceuse`] dereferences null and for a face use without face.
pub fn faces(b: &Brep, v: VertexId) -> Result<Vec<FaceId>> {
    let mut out = Vec::new();

    // for every vertexuse
    for vu in vertexuses(b, v)? {
        // when vertexuse is not a ShellVertex
        if !vertexuse::is_shell_vertexuse(b, vu)? {
            if let Some(fu) = vertexuse::faceuse(b, vu)? {
                let f = b
                    .faceuse(fu)?
                    .face
                    .ok_or_else(|| null("GetFaces: face use without face"))?;
                add_unique(&mut out, f);
            }
        }
    }
    Ok(out)
}

/// `GetFaceuses`: the face use of every vertex use that is not a shell vertex use, in
/// vertex use order (`None` for one without face use, e.g. on a wire edge).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`vertexuse::faceuse`].
pub fn faceuses(b: &Brep, v: VertexId) -> Result<Vec<Option<FaceuseId>>> {
    let mut out = Vec::new();
    for vu in vertexuses(b, v)? {
        // when vertexuse is not a ShellVertex
        if !vertexuse::is_shell_vertexuse(b, vu)? {
            out.push(vertexuse::faceuse(b, vu)?);
        }
    }
    Ok(out)
}

/// `GetShells`: the shells of the vertex's uses, each once.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`vertexuse::shell`].
pub fn shells(b: &Brep, v: VertexId) -> Result<Vec<ShellId>> {
    let mut out = Vec::new();
    for vu in vertexuses(b, v)? {
        if let Some(s) = vertexuse::shell(b, vu)? {
            add_unique(&mut out, s);
        }
    }
    Ok(out)
}

/// `GetRegions`: the regions of the shells of the vertex's uses, each once.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`vertexuse::shell`];
/// [`SolidError::InvalidInput`] for a shell without region.
pub fn regions(b: &Brep, v: VertexId) -> Result<Vec<RegionId>> {
    let mut out = Vec::new();
    for vu in vertexuses(b, v)? {
        if let Some(s) = vertexuse::shell(b, vu)? {
            let r =
                eu1::shell_region(b, s)?.ok_or_else(|| null("GetRegions: shell without region"))?;
            add_unique(&mut out, r);
        }
    }
    Ok(out)
}

/// `IsConnectedTo`: whether the vertex connects to `target` (itself, one of its uses, an
/// edge or edge use ending at it, a face, face use, loop, loop use, shell or region
/// around it); `true` for `None` and any other kind.
///
/// # Errors
///
/// Those of the queries reaching the target kind ([`edge_vertices`], [`faces`],
/// [`loopuse_vertices`], ...).
pub fn is_connected_to(b: &Brep, v: VertexId, target: Option<EntityRef>) -> Result<bool> {
    // no work - no Topo
    let Some(target) = target else {
        return Ok(true);
    };
    match target {
        EntityRef::Vertex(x) => Ok(x == v),
        EntityRef::Vertexuse(vu) => Ok(vertexuse::vertex(b, vu)? == Some(v)),
        EntityRef::Edge(e) => Ok(edge_vertices(b, e)?.contains(&Some(v))),
        EntityRef::Edgeuse(eu) => match b.edgeuse(eu)?.vertexuse {
            Some(vu) => Ok(b.vertexuse(vu)?.vertex == Some(v)),
            None => Ok(false),
        },
        EntityRef::Face(f) => Ok(faces(b, v)?.contains(&f)),
        EntityRef::Faceuse(fu) => Ok(faceuses(b, v)?.contains(&Some(fu))),
        EntityRef::Loop(l) => Ok(loop_vertices(b, l)?.contains(&Some(v))),
        EntityRef::Loopuse(lu) => Ok(loopuse_vertices(b, lu)?.contains(&Some(v))),
        EntityRef::Shell(s) => Ok(shells(b, v)?.contains(&s)),
        EntityRef::Region(r) => Ok(regions(b, v)?.contains(&r)),
        // arrive here when cpConnectTgt is an unsupported type - return TRUE
        EntityRef::Brep(_) => Ok(true),
    }
}

/// The unique smooth closed material trim whose chart endpoint this vertex marks.
pub(crate) fn regular_periodic_trim_edge(
    k: &Kernel,
    b: &Brep,
    v: VertexId,
) -> Result<Option<EdgeId>> {
    let mut has_seam = false;
    let mut material = None;
    for edge in edges(b, v, None)? {
        if is_seam_edge(b, edge)? {
            has_seam = true;
        } else if material.replace(edge).is_some() {
            return Ok(None);
        }
    }
    let Some(edge) = material else {
        return Ok(None);
    };
    if !has_seam || !crate::topology::edge::is_closed(b, edge)? {
        return Ok(None);
    }
    let Some(curve) = crate::topology::edge::curve(b, edge)? else {
        return Ok(None);
    };
    Ok(
        (curve.dim() == 3 && curve.is_periodic(k, &crate::topology::edge::interval(b, edge)?)?)
            .then_some(edge),
    )
}

/// Not upstream: whether one face use runs along the edge twice (the two sides of the seam
/// of the face's closed surface). Read from the topology alone, so it holds for the B-rep as
/// it stands, before any geometry is measured.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the edge use queries.
pub fn is_seam_edge(b: &Brep, e: EdgeId) -> Result<bool> {
    let mut uses: Vec<FaceuseId> = Vec::new();
    for eu in crate::topology::edge::edgeuses(b, e, None, None)? {
        if !eu1::is_loop_edgeuse(b, eu)? {
            continue;
        }
        let Some(fu) = eu1::faceuse(b, eu)? else {
            continue;
        };
        if uses.contains(&fu) {
            return Ok(true);
        }
        uses.push(fu);
    }
    Ok(false)
}
