// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::vertexuse` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::vertexuse::*;

use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::AttributeStore;
#[cfg(feature = "test-support")]
use crate::geom::attribute::ObjectKey;
use crate::geom::context::Context;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::{Point2, Vec2};
use crate::heal::gap::{VertexEdgeGap, VertexFaceGap};
use crate::kernel::Kernel;
use crate::math::{rad_to_deg, Point3, Vec3, EFF_ZERO_DEG, EFF_ZERO_PARAM, PI};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertex;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopuseId, ShellId, VertexId,
    VertexuseId, VertexuseOwner,
};

/// `GetVertex`: the vertex used (the list owner).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn vertex(b: &Brep, vu: VertexuseId) -> Result<Option<VertexId>> {
    Ok(b.vertexuse(vu)?.vertex)
}

/// `IsShellVertexuse`: the vertex connects directly to a region.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn is_shell_vertexuse(b: &Brep, vu: VertexuseId) -> Result<bool> {
    Ok(matches!(b.vertexuse(vu)?.owner, VertexuseOwner::Shell(_)))
}

/// `IsEdgeVertexuse`: the vertex starts an edge use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn is_edge_vertexuse(b: &Brep, vu: VertexuseId) -> Result<bool> {
    Ok(matches!(b.vertexuse(vu)?.owner, VertexuseOwner::Edgeuse(_)))
}

/// `GetEdgeuse`: the edge use of an edge vertex use, `None` for the other kinds.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn edgeuse(b: &Brep, vu: VertexuseId) -> Result<Option<EdgeuseId>> {
    Ok(match b.vertexuse(vu)?.owner {
        VertexuseOwner::Edgeuse(eu) => eu,
        _ => None,
    })
}

/// The edge use of an edge vertex use that upstream dereferences.
pub fn edgeuse_deref(b: &Brep, vu: VertexuseId) -> Result<EdgeuseId> {
    edgeuse(b, vu)?.ok_or_else(|| null("edge vertex use without edge use"))
}

/// `SmLoopuse::GetFaceuse` of a loop use upstream dereferences.
pub fn loopuse_faceuse(b: &Brep, lu: Option<LoopuseId>) -> Result<Option<FaceuseId>> {
    let lu = lu.ok_or_else(|| null("loop vertex use without loop use"))?;
    Ok(b.loopuse(lu)?.faceuse)
}

/// `GetFaceuse`: the face use of the face sector the vertex use starts (edge vertex
/// use) or of its vertex loop (loop vertex use); `None` for a shell vertex use, an
/// edge vertex use without edge use and an unlinked one.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a loop
/// vertex use without loop use (upstream dereferences it).
pub fn faceuse(b: &Brep, vu: VertexuseId) -> Result<Option<FaceuseId>> {
    match b.vertexuse(vu)?.owner {
        // no face for shell vertices; NERN of a null edge use; unknown
        // m_tVertexuseType (SE only)
        VertexuseOwner::Shell(_) | VertexuseOwner::Edgeuse(None) | VertexuseOwner::Unknown => {
            Ok(None)
        }
        // for Edgeuse_type - return vertexuse->edgeuse->faceuse
        VertexuseOwner::Edgeuse(Some(eu)) => eu1::faceuse(b, eu),
        // for Loopuse_type - return vertexuse->loopuse->faceuse
        VertexuseOwner::Loopuse(lu) => loopuse_faceuse(b, lu),
    }
}

/// `GetLoopuse`: the loop use of the vertex use's edge use or vertex loop; `None` for
/// the other kinds.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for an edge
/// vertex use without edge use (upstream dereferences it).
pub fn loopuse(b: &Brep, vu: VertexuseId) -> Result<Option<LoopuseId>> {
    match b.vertexuse(vu)?.owner {
        VertexuseOwner::Edgeuse(_) => eu1::loopuse(b, edgeuse_deref(b, vu)?),
        VertexuseOwner::Loopuse(lu) => Ok(lu),
        VertexuseOwner::Shell(_) | VertexuseOwner::Unknown => Ok(None),
    }
}

/// `GetShell`: the shell the vertex use connects to (directly, through its edge use or
/// through its loop use's face use); `None` without owner.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a loop
/// use without face use (upstream dereferences it).
pub fn shell(b: &Brep, vu: VertexuseId) -> Result<Option<ShellId>> {
    match b.vertexuse(vu)?.owner {
        // no work - no m_pSorLUorEU
        VertexuseOwner::Unknown
        | VertexuseOwner::Shell(None)
        | VertexuseOwner::Edgeuse(None)
        | VertexuseOwner::Loopuse(None) => Ok(None),
        VertexuseOwner::Shell(Some(s)) => Ok(Some(s)),
        VertexuseOwner::Edgeuse(Some(eu)) => eu1::shell(b, eu),
        VertexuseOwner::Loopuse(Some(lu)) => {
            let fu = b
                .loopuse(lu)?
                .faceuse
                .ok_or_else(|| null("GetShell: loop use without face use"))?;
            eu1::faceuse_shell(b, fu)
        }
    }
}

/// `SmEdge::IsWire` (CO-PORTED from unit `topology.edge`): the edge's primary edge use
/// is a shell (wire) edge use.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn edge_is_wire(b: &Brep, e: EdgeId) -> Result<bool> {
    match eu1::primary_edgeuse(b, e)? {
        Some(eu) => Ok(matches!(b.edgeuse(eu)?.owner, EdgeuseOwner::Shell(_))),
        None => Ok(false),
    }
}

// ---- predicates ------------------------------------------------------------------------

/// `IsStrutVertexuse`: an edge vertex use whose edge use's clockwise neighbour uses the
/// same edge (the edge does not connect to another edge at this end).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for an edge
/// vertex use without edge use (upstream dereferences it).
pub fn is_strut_vertexuse(b: &Brep, vu: VertexuseId) -> Result<bool> {
    let mut ret = false;
    if is_edge_vertexuse(b, vu)? {
        let eu = edgeuse_deref(b, vu)?;
        if let Some(cw) = b.edgeuse(eu)?.cw {
            if eu != cw && b.edgeuse(eu)?.edge == b.edgeuse(cw)?.edge {
                ret = true;
            }
        }
    }
    Ok(ret)
}

/// `HasVertexFaceGap`: false for a shell vertex use and for an edge vertex use of a
/// wire edge.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`is_strut_vertexuse`].
pub fn has_vertex_face_gap(b: &Brep, vu: VertexuseId) -> Result<bool> {
    // when vertexuse does not connect to a face
    if is_shell_vertexuse(b, vu)? {
        // No face: there is no gap.
        return Ok(false);
    }

    // when vertexuse connects to a wire edge
    if is_edge_vertexuse(b, vu)? || is_strut_vertexuse(b, vu)? {
        // See if it connects to a wire edge.
        let edge = match edgeuse(b, vu)? {
            Some(eu) => b.edgeuse(eu)?.edge,
            None => None,
        };
        if let Some(e) = edge {
            if edge_is_wire(b, e)? {
                // No face for wire edge
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// `IsConnectedTo`: whether the vertex use connects to `target` (itself, its vertex,
/// edge, edge use, face, face use, loop, loop use, shell or region); `true` for `None`
/// and any other kind.
///
/// # Errors
///
/// Those of the queries reaching the target kind ([`loopuse`], [`faceuse`], ...).
pub fn is_connected_to(b: &Brep, vu: VertexuseId, target: Option<EntityRef>) -> Result<bool> {
    // no work - no Topo
    let Some(target) = target else {
        return Ok(true);
    };
    match target {
        EntityRef::Vertexuse(other) => Ok(other == vu),
        EntityRef::Vertex(v) => Ok(vertex(b, vu)? == Some(v)),
        EntityRef::Edge(e) => match edgeuse(b, vu)? {
            Some(eu) => Ok(b.edgeuse(eu)?.edge == Some(e)),
            None => Ok(false),
        },
        EntityRef::Edgeuse(eu) => Ok(b.edgeuse(eu)?.vertexuse == Some(vu)),
        EntityRef::Face(f) => match faceuse(b, vu)? {
            Some(fu) => Ok(b.faceuse(fu)?.face == Some(f)),
            None => Ok(false),
        },
        EntityRef::Faceuse(fu) => Ok(faceuse(b, vu)? == Some(fu)),
        EntityRef::Loop(l) => match loopuse(b, vu)? {
            Some(lu) => Ok(b.loopuse(lu)?.loop_ == Some(l)),
            None => Ok(false),
        },
        EntityRef::Loopuse(lu) => Ok(loopuse(b, vu)? == Some(lu)),
        EntityRef::Shell(s) => Ok(shell(b, vu)? == Some(s)),
        EntityRef::Region(r) => match shell(b, vu)? {
            Some(s) => Ok(eu1::shell_region(b, s)? == Some(r)),
            None => Ok(false),
        },
        // arrive here when the target is an unsupported type - return TRUE
        EntityRef::Brep(_) => Ok(true),
    }
}

/// `pVertex->GetVertexusesOfFace(pFace, list)` ([`vertex::vertexuses_of_face`], no
/// connect target) of the use's vertex: the uses of the vertex whose face use's face is
/// `face`; empty for no face.
pub fn vertexuses_of_face(
    b: &Brep,
    v: Option<VertexId>,
    face: Option<FaceId>,
) -> Result<Vec<VertexuseId>> {
    // no work - no face
    if face.is_none() {
        return Ok(Vec::new());
    }
    let v = v.ok_or_else(|| null("GetVertexusesOfFace: vertex use without vertex"))?;
    vertex::vertexuses_of_face(b, v, face, None)
}

/// `pFace->GetUVDomain()` (unit `topology.face_p2`).
pub fn face_uv_domain(b: &Brep, f: FaceId) -> Result<Extent2d> {
    crate::topology::face::p2::uv_domain(b, f)
}

/// `pFace->GetTolerance()` (unit `topology.face_p2`).
pub fn face_tolerance(b: &Brep, f: FaceId) -> Result<f64> {
    crate::topology::face::p2::tolerance(b, f)
}

/// A B-rep the UV point and sector computations may change: every step runs.
pub struct Changing<'a>(pub &'a mut Brep);

impl core::ops::Deref for Changing<'_> {
    type Target = Brep;
    fn deref(&self) -> &Brep {
        self.0
    }
}

// ---- UV point and sector --------------------------------------------------------------

/// The surface of face `f` (present: checked by the caller).
pub fn face_surface(b: &Brep, f: FaceId) -> Result<&Surface> {
    b.face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| null("face without surface"))
}

/// The length of the edge use's UV trim curve's natural interval, or of its edge's
/// interval without trim curve.
pub fn trim_or_edge_length(b: &Brep, eu: EdgeuseId) -> Result<f64> {
    if let Some(c) = eu1::uv_trim_curve(b, eu)?.0 {
        return Ok(c.natural_interval().length());
    }
    let e = b
        .edgeuse(eu)?
        .edge
        .ok_or_else(|| null("ComputeUVPoint: edge use without edge"))?;
    Ok(b.edge(e)?.interval.length())
}
