// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::loopuse` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::loopuse::*;

use std::collections::BTreeSet;
use std::ops::Deref;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_NONE};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::Surface;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p3 as face3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, BrepEdit, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopId, LoopuseId,
    LoopuseStart, ShellId, VertexId, VertexuseId, VertexuseOwner,
};

pub fn prepared_trim(
    b: &Brep,
    eu: EdgeuseId,
    preparation: Option<&crate::query::brep::RayPreparation>,
) -> Result<bool> {
    if preparation.is_some_and(|preparation| preparation.trim_failed(eu)) {
        return Ok(false);
    }
    if eu1::uv_trim_curve(b, eu)?.0.is_none() {
        if let Some(preparation) = preparation {
            preparation.request_trim(b, eu);
            return Err(SolidError::PreparationRequired {
                operation: "topology::loopuse::prepared_trim",
            });
        }
        return Err(SolidError::unported(
            "SmEdgeuse::GetOrCreateUVTrimCurve (unprepared read-only topology)",
            "topology.edgeuse_p3",
        ));
    }
    // The use's own failure record applies even when its mate owns the curve.
    Ok(b.edgeuse(eu)?
        .drop_curve_fail
        .as_deref()
        .is_none_or(|f| f.outcome == crate::surface::surface::p2::DropOutcome::Dropped))
}

// ---- loop use accessors ---------------------------------------------------------------

/// `GetVertexuse`: the vertex use of a vertex loop use, `None` for the other kinds.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn vertexuse(b: &Brep, lu: LoopuseId) -> Result<Option<VertexuseId>> {
    Ok(match b.loopuse(lu)?.start {
        LoopuseStart::Vertexuse(vu) => vu,
        _ => None,
    })
}

/// `GetFaceuse`: the owning face use (`m_pListOwner`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn faceuse(b: &Brep, lu: LoopuseId) -> Result<Option<FaceuseId>> {
    Ok(b.loopuse(lu)?.faceuse)
}

/// `GetLoop`: the loop used.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn loop_(b: &Brep, lu: LoopuseId) -> Result<Option<LoopId>> {
    Ok(b.loopuse(lu)?.loop_)
}

/// `GetOtherLoopuse`: the loop use on the face's other side.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn other_loopuse(b: &Brep, lu: LoopuseId) -> Result<Option<LoopuseId>> {
    Ok(b.loopuse(lu)?.mate)
}

/// `IsVertexLoopuse`: the loop is a single vertex.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn is_vertex_loopuse(b: &Brep, lu: LoopuseId) -> Result<bool> {
    Ok(matches!(b.loopuse(lu)?.start, LoopuseStart::Vertexuse(_)))
}

/// `GetShell`: the shell of the owning face use; `None` without face use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn shell(b: &Brep, lu: LoopuseId) -> Result<Option<ShellId>> {
    match b.loopuse(lu)?.faceuse {
        Some(fu) => eu1::faceuse_shell(b, fu),
        None => Ok(None),
    }
}

/// The start of the CCW walks of `lu`.
pub fn walk_start(b: &Brep, lu: LoopuseId) -> Result<Walk> {
    Ok(match b.loopuse(lu)?.start {
        LoopuseStart::Vertexuse(_) => Walk::Vertex,
        LoopuseStart::Edgeuse(eu) => Walk::Edges(eu),
        // `m_pEUorVU` of an unbuilt loop use is NULL (`SM_CAST_PTR` of NULL is NULL)
        LoopuseStart::Unknown => Walk::Edges(None),
    })
}

/// The edge uses of the CCW walk from `start` until it returns to `start` (a null
/// link ends the walk).
fn ccw_walk(b: &Brep, start: Option<EdgeuseId>) -> Result<Vec<EdgeuseId>> {
    let mut out = Vec::new();
    let mut eu = start;
    loop {
        // for NULL terminated lists
        let Some(cur) = eu else {
            return Ok(out);
        };
        if out.len() > b.edgeuses().len() {
            return Err(null("loop use CCW chain does not close"));
        }
        out.push(cur);

        // next iter
        eu = b.edgeuse(cur)?.ccw;

        // quit when we get back to the Starting Edgeuse
        if eu == start {
            return Ok(out);
        }
    }
}

/// `GetEdges` (`SmTArray` overload): the edges of the loop's edge uses in CCW order,
/// each listed once (`AddUnique`; a null edge is listed once too); with `attribute`
/// only those holding the attribute. Empty for a vertex loop use.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null edge tested against `attribute` or a CCW
/// chain that does not close; [`SolidError::NotFound`] for a dangling id.
pub fn edges(
    b: &Brep,
    lu: LoopuseId,
    attribute: Option<AttributeFilter<'_>>,
) -> Result<Vec<Option<EdgeId>>> {
    let Walk::Edges(start) = walk_start(b, lu)? else {
        return Ok(Vec::new());
    };
    let mut out: Vec<Option<EdgeId>> = Vec::new();
    let mut seen = BTreeSet::new();
    for eu in ccw_walk(b, start)? {
        let e = b.edgeuse(eu)?.edge;
        let ok = match (attribute, e) {
            (None, _) => true,
            (Some(f), Some(e)) => f(EntityRef::Edge(e)),
            (Some(_), None) => return Err(null("GetEdges: FindAttribute on a null edge")),
        };
        if ok && seen.insert(e) {
            out.push(e);
        }
    }
    Ok(out)
}

/// `GetEdgeuses`: the loop's edge uses in CCW order (an edge used twice is listed
/// twice); with `attribute` only those holding the attribute, with `connected_to`
/// only those [`eu1::is_connected_to`] it. Empty for a vertex loop use.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a CCW chain that does not close; those of
/// [`eu1::is_connected_to`]; [`SolidError::NotFound`] for a dangling id.
pub fn edgeuses(
    b: &Brep,
    lu: LoopuseId,
    attribute: Option<AttributeFilter<'_>>,
    connected_to: Option<EntityRef>,
) -> Result<Vec<EdgeuseId>> {
    let Walk::Edges(start) = walk_start(b, lu)? else {
        return Ok(Vec::new());
    };
    let mut out = Vec::new();
    for eu in ccw_walk(b, start)? {
        if keep(attribute, EntityRef::Edgeuse(eu))
            && (connected_to.is_none() || eu1::is_connected_to(b, eu, connected_to)?)
        {
            out.push(eu);
        }
    }
    Ok(out)
}

/// `GetVertexuses`: the vertex use of a vertex loop use, or the start vertex uses of
/// the loop's edge uses in CCW order (null ones included); with `attribute` only those
/// holding the attribute.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null vertex use tested against `attribute` or a
/// CCW chain that does not close; [`SolidError::NotFound`] for a dangling id.
pub fn vertexuses(
    b: &Brep,
    lu: LoopuseId,
    attribute: Option<AttributeFilter<'_>>,
) -> Result<Vec<Option<VertexuseId>>> {
    let test = |vu: Option<VertexuseId>| -> Result<bool> {
        match (attribute, vu) {
            (None, _) => Ok(true),
            (Some(f), Some(vu)) => Ok(f(EntityRef::Vertexuse(vu))),
            (Some(_), None) => Err(null("GetVertexuses: FindAttribute on a null vertex use")),
        }
    };
    let Walk::Edges(start) = walk_start(b, lu)? else {
        // get the only Vertexuse
        let vu = vertexuse(b, lu)?;
        return Ok(if test(vu)? { vec![vu] } else { Vec::new() });
    };
    let mut out = Vec::new();
    for eu in ccw_walk(b, start)? {
        let vu = b.edgeuse(eu)?.vertexuse;
        if test(vu)? {
            out.push(vu);
        }
    }
    Ok(out)
}

/// `GetVertices`: the vertex of a vertex loop use, or the vertices of the loop's edge
/// uses' start vertex uses in CCW order, each listed once (`AddUnique`); with
/// `attribute` only those holding the attribute.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a null vertex use (upstream dereferences it), a
/// null vertex tested against `attribute` or a CCW chain that does not close;
/// [`SolidError::NotFound`] for a dangling id.
pub fn vertices(
    b: &Brep,
    lu: LoopuseId,
    attribute: Option<AttributeFilter<'_>>,
) -> Result<Vec<Option<VertexId>>> {
    let vertex_of = |vu: Option<VertexuseId>| -> Result<Option<VertexId>> {
        let vu = vu.ok_or_else(|| null("GetVertices: null vertex use"))?;
        Ok(b.vertexuse(vu)?.vertex)
    };
    let test = |v: Option<VertexId>| -> Result<bool> {
        match (attribute, v) {
            (None, _) => Ok(true),
            (Some(f), Some(v)) => Ok(f(EntityRef::Vertex(v))),
            (Some(_), None) => Err(null("GetVertices: FindAttribute on a null vertex")),
        }
    };
    let Walk::Edges(start) = walk_start(b, lu)? else {
        // get the only Vertex (listed with Add, not AddUnique)
        let v = vertex_of(vertexuse(b, lu)?)?;
        return Ok(if test(v)? { vec![v] } else { Vec::new() });
    };
    let mut out: Vec<Option<VertexId>> = Vec::new();
    let mut seen = BTreeSet::new();
    for eu in ccw_walk(b, start)? {
        let v = vertex_of(b.edgeuse(eu)?.vertexuse)?;
        if test(v)? && seen.insert(v) {
            out.push(v);
        }
    }
    Ok(out)
}

/// `SmVertex::IsConnectedTo` (unit `topology.vertex`).
fn vertex_is_connected_to(b: &Brep, v: VertexId, target: EntityRef) -> Result<bool> {
    crate::topology::vertex::is_connected_to(b, v, Some(target))
}

/// `SmEdge::IsConnectedTo` (unit `topology.edge`).
fn edge_is_connected_to(b: &Brep, e: EdgeId, target: EntityRef) -> Result<bool> {
    crate::topology::edge::is_connected_to(b, e, Some(target))
}

/// `IsConnectedTo`: whether the loop use connects to `target` (its vertex uses,
/// vertices, edge uses, edges, face, face use, loop, itself, shell or region); `true`
/// for `None` and any other kind.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a face target and a loop use without face use;
/// those of the target's own `IsConnectedTo`; [`SolidError::NotFound`] for a dangling id.
pub fn is_connected_to(b: &Brep, lu: LoopuseId, target: Option<EntityRef>) -> Result<bool> {
    // no work - no Topo
    let Some(target) = target else {
        return Ok(true);
    };
    let this = EntityRef::Loopuse(lu);
    match target {
        EntityRef::Vertexuse(vu) => vu1::is_connected_to(b, vu, Some(this)),
        EntityRef::Vertex(v) => vertex_is_connected_to(b, v, this),
        EntityRef::Edgeuse(eu) => eu1::is_connected_to(b, eu, Some(this)),
        EntityRef::Edge(e) => edge_is_connected_to(b, e, this),
        EntityRef::Face(f) => {
            let fu = faceuse(b, lu)?.ok_or_else(|| null("IsConnectedTo: no face use"))?;
            Ok(eu1::faceuse_face(b, fu)? == Some(f))
        }
        EntityRef::Faceuse(fu) => Ok(faceuse(b, lu)? == Some(fu)),
        EntityRef::Loop(l) => Ok(loop_(b, lu)? == Some(l)),
        EntityRef::Loopuse(other) => Ok(other == lu),
        EntityRef::Shell(s) => Ok(shell(b, lu)? == Some(s)),
        EntityRef::Region(r) => match shell(b, lu)? {
            Some(s) => Ok(eu1::shell_region(b, s)? == Some(r)),
            None => Ok(false),
        },
        // arrive here when the target is an unsupported type - return TRUE
        EntityRef::Brep(_) => Ok(true),
    }
}

// ---- loops ----------------------------------------------------------------------------

/// `GetLoopuse`: the primary loop use (`m_pLU`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn loop_loopuse(b: &Brep, l: LoopId) -> Result<Option<LoopuseId>> {
    Ok(b.loop_(l)?.loopuse)
}

/// The primary loop use, which upstream dereferences.
pub fn primary(b: &Brep, l: LoopId) -> Result<LoopuseId> {
    loop_loopuse(b, l)?.ok_or_else(|| null("loop without loop use"))
}

/// `GetFace`: the face of the primary loop use's face use.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a loop without loop use or a loop use without face
/// use; [`SolidError::NotFound`] for a dangling id.
pub fn loop_face(b: &Brep, l: LoopId) -> Result<Option<FaceId>> {
    let fu = faceuse(b, primary(b, l)?)?.ok_or_else(|| null("loop face: no face use"))?;
    eu1::faceuse_face(b, fu)
}

/// `GetLoopuses`: the primary loop use and its mate.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a loop without loop use; [`SolidError::NotFound`]
/// for a dangling id.
pub fn loop_loopuses(b: &Brep, l: LoopId) -> Result<(LoopuseId, Option<LoopuseId>)> {
    let lu = primary(b, l)?;
    Ok((lu, other_loopuse(b, lu)?))
}

/// `GetEdgeuses`: [`edgeuses`] of the primary loop use (no filter).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a loop without loop use; those of [`edgeuses`].
pub fn loop_edgeuses(b: &Brep, l: LoopId) -> Result<Vec<EdgeuseId>> {
    edgeuses(b, primary(b, l)?, None, None)
}

/// `IsOuterLoop`: whether the primary loop use is the first loop use of its face use.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for a loop without loop use, a loop use without face
/// use or a face use without loop uses (upstream reads index 0 of an empty array);
/// [`SolidError::NotFound`] for a dangling id.
pub fn is_outer_loop(b: &Brep, l: LoopId) -> Result<bool> {
    let lu = primary(b, l)?;
    let fu = faceuse(b, lu)?.ok_or_else(|| null("IsOuterLoop: no face use"))?;
    let lus = eu1::faceuse_loopuses(b, fu, false, None)?;
    let first = lus
        .first()
        .copied()
        .ok_or_else(|| null("IsOuterLoop: face use without loop uses"))?;
    Ok(first == lu)
}

/// `SmLoop::IsConnectedTo`: whether the loop connects to `target` (its vertex uses,
/// vertices, edge uses, edges, face, face uses, itself, its loop uses, the shells or
/// regions of its face's face uses); `true` for `None` and any other kind.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] where upstream dereferences null (no loop use, face
/// use, face, or a face use without shell for shell and region targets);
/// those of the target's own `IsConnectedTo`; [`SolidError::NotFound`] for a dangling id.
pub fn loop_is_connected_to(b: &Brep, l: LoopId, target: Option<EntityRef>) -> Result<bool> {
    // no work - no Topo
    let Some(target) = target else {
        return Ok(true);
    };
    let this = EntityRef::Loop(l);
    let face_uses = |b: &Brep| -> Result<[Option<FaceuseId>; 2]> {
        let f = loop_face(b, l)?.ok_or_else(|| null("loop connection: no face"))?;
        let (a, c) = crate::topology::face::p2::faceuses(b, f)?;
        Ok([a, c])
    };
    let shell_of = |b: &Brep, fu: Option<FaceuseId>| -> Result<Option<ShellId>> {
        let fu = fu.ok_or_else(|| null("loop connection: no face use"))?;
        eu1::faceuse_shell(b, fu)
    };
    match target {
        EntityRef::Vertexuse(vu) => vu1::is_connected_to(b, vu, Some(this)),
        EntityRef::Vertex(v) => vertex_is_connected_to(b, v, this),
        EntityRef::Edgeuse(eu) => eu1::is_connected_to(b, eu, Some(this)),
        EntityRef::Edge(e) => edge_is_connected_to(b, e, this),
        EntityRef::Face(f) => Ok(loop_face(b, l)? == Some(f)),
        EntityRef::Faceuse(fu) => Ok(loop_face(b, l)? == eu1::faceuse_face(b, fu)?),
        EntityRef::Loop(other) => Ok(other == l),
        EntityRef::Loopuse(lu) => Ok(loop_(b, lu)? == Some(l)),
        EntityRef::Shell(s) => {
            let [fu1, fu2] = face_uses(b)?;
            Ok(shell_of(b, fu1)? == Some(s) || shell_of(b, fu2)? == Some(s))
        }
        EntityRef::Region(r) => {
            let [fu1, fu2] = face_uses(b)?;
            let region_of = |fu| -> Result<Option<crate::topology::RegionId>> {
                let s = shell_of(b, fu)?.ok_or_else(|| null("loop connection: no shell"))?;
                eu1::shell_region(b, s)
            };
            Ok(region_of(fu1)? == Some(r) || region_of(fu2)? == Some(r))
        }
        // arrive here when the target is an unsupported type - return TRUE
        EntityRef::Brep(_) => Ok(true),
    }
}
