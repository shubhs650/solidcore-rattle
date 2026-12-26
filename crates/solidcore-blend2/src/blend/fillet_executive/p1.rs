// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::p1::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;

use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_executive::p3::ExecutionOptions;
pub(crate) use crate::blend::fillet_executive::supported::is_radius_supported;
pub(crate) use crate::blend::fillet_executive::supported::SUPPORTED_TOLERANCES;
use crate::blend::fillet_geom::p1::{FilStatus, FilletCornerType, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_law::null_defect;
pub(crate) use crate::blend::fillet_law::{
    BSPLINE_FILLET_LAW_TYPE, FILLET_LAW_TYPE, LINEAR_FILLET_LAW_TYPE,
};
pub(crate) use crate::blend::fillet_standard_solver::p1::{FilletLaw, FilletLawKind};
#[cfg(feature = "test-support")]
use crate::blend::round_room::RoundRefusal;
use crate::boolean::topology_intersector::p1::TopologyIntersector;
use crate::error::blend::BlendFailure;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionObject;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO, EFF_ZERO_SQ, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::surface::surface::Surface;
use crate::topology::brep::{p4 as brep_p4, p5 as brep_p5};
use crate::topology::edge as topo_edge;
use crate::topology::face::{p1 as face_p1, p2 as face_p2};
use crate::topology::{loopuse, vertex, Brep, EdgeId};

pub const OP_NOTE: &str = "blend::fillet_executive::p1::FilletExecutive::note_fillet_error";

/// Why a filleted vertex without a corner entry is the kernel's fault.
pub const NO_CORNER_ENTRY: &str = "a filleted vertex has no corner entry: loading a solver pushes \
     each new filleted vertex and inserts its corner entry together, and nothing removes either";

/// The curve of `edge`, an edge of the caller's body joined into a smooth sequence.
pub fn edge_curve<'b>(
    op: &'static str,
    target: &'b Brep,
    edge: EdgeId,
) -> Result<&'b crate::curve::curve::Curve> {
    target.edge(edge)?.curve.as_ref().ok_or_else(|| {
        SolidError::blend_at(op, BlendFailure::EdgeWithoutCurve, EntityRef::Edge(edge))
    })
}

/// [`edge_curve`], to edit.
pub fn edge_curve_mut<'b>(
    op: &'static str,
    target: &'b mut Brep,
    edge: EdgeId,
) -> Result<&'b mut crate::curve::curve::Curve> {
    target.edge_mut(edge)?.curve.as_mut().ok_or_else(|| {
        SolidError::blend_at(op, BlendFailure::EdgeWithoutCurve, EntityRef::Edge(edge))
    })
}

// ---- SmFilletErrorInfo ---------------------------------------------------------------------

/// `SM_TBLOCK_SIZE`: the size of the error-info text buffers.
const TBLOCK_SIZE: usize = 1024;

/// `smos_sprintf(buffer, "%s", text)`: `snprintf` into an `SM_TBLOCK_SIZE` buffer keeps
/// at most 1023 bytes (cut back to a character boundary here); a null `text` prints
/// glibc's `(null)`.
pub fn tblock_text(text: Option<&str>) -> String {
    let text = text.unwrap_or("(null)");
    let mut end = text.len().min(TBLOCK_SIZE - 1);
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    text.get(..end).unwrap_or_default().to_owned()
}

/// `SmTArray::AddUnique`.
fn add_unique<T: PartialEq>(list: &mut Vec<T>, item: T) {
    if !list.contains(&item) {
        list.push(item);
    }
}

impl<O: Copy + PartialEq> ErrorInfo<O> {
    /// `SmFilletErrorInfo(pFilletExec)`: the `set()` defaults with the executive.
    #[must_use]
    pub fn new(executive: Option<O>) -> Self {
        Self {
            executive,
            ..Self::default()
        }
    }

    /// `NoteError(eErrorCode, cComment)`: a generic error; a null comment keeps the old
    /// one.
    pub fn note_error(&mut self, code: FilletErrorType, comment: Option<&str>) {
        self.code = code as i32;
        // (not upstream: this overload names no site)
        self.no_room_without_site = true;
        self.corner_cause = None;
        if comment.is_some() {
            self.comment = tblock_text(comment);
        }
    }

    /// `NoteError(pBadEdge, eStatus, eErrorCode, cComment)`: an error at a filleted edge;
    /// nothing for a null edge.
    pub fn note_edge_error(
        &mut self,
        edge: Option<O>,
        status: FilStatus,
        code: FilletErrorType,
        comment: Option<&str>,
    ) {
        if edge.is_none() {
            return;
        }
        self.edge = edge;
        self.code = code as i32;
        self.no_room_without_site = false;
        self.corner_cause = None;
        self.status = status as i32;
        self.comment = tblock_text(comment);
    }

    /// `NoteError(pBadVert, eVertexStatus, eErrorCode, cComment)`: an error at a filleted
    /// vertex; nothing for a null vertex.
    ///
    /// The pinned overload reads the vertex number and records nothing (the issue #1469
    /// defect). This stores the vertex, its point, the status, the code and the comment;
    /// the executive calls it for a corner no corner type handles (WR-513, #1469).
    /// `location` is the vertex point the caller resolved (the fork's corrected overload
    /// reads it from `pBadVert->GetPoint()`); a null comment keeps the old one, as its
    /// `if (cComment != NULL)` guard does.
    pub fn note_vertex_error(
        &mut self,
        vertex: Option<O>,
        location: Option<Point3>,
        status: FilStatus,
        code: FilletErrorType,
        comment: Option<&str>,
    ) {
        if vertex.is_none() {
            return;
        }
        self.vertex = vertex;
        self.location = location;
        self.code = code as i32;
        self.no_room_without_site = false;
        // (not upstream: an earlier vertex's cause is not this one's)
        self.corner_cause = None;
        self.status = status as i32;
        if comment.is_some() {
            self.comment = tblock_text(comment);
        }
    }

    /// `NoteError(eErrorCode, eEdgeStatus, pFilletedEdge, pSideFace, pFilletEdge,
    /// pFilletSurface, cComment)`: merging a fillet edge into a target face failed.
    #[allow(clippy::too_many_arguments)] // upstream's overload
    pub fn note_merge_error(
        &mut self,
        code: FilletErrorType,
        status: FilStatus,
        filleted_edge: Option<O>,
        side_face: Option<O>,
        fillet_edge: Option<O>,
        surface: Option<O>,
        comment: Option<&str>,
    ) {
        self.code = code as i32;
        self.no_room_without_site = false;
        self.corner_cause = None;
        self.status = status as i32;
        self.edge = filleted_edge;
        self.side_face = side_face;
        add_unique(&mut self.edges, fillet_edge);
        add_unique(&mut self.surfaces, surface);
        self.comment = tblock_text(comment);
    }

    /// `NoteError(eErrorCode, eCornerType, eFilletStatus, cCornerName, pFilletedVertex,
    /// pFilletSurface1, pFilletSurface2, pStartFV, pEndFV, cComment)`: an error at a
    /// fillet corner (two fillet surfaces failed to intersect, for one).
    #[allow(clippy::too_many_arguments)] // upstream's overload
    pub fn note_corner_error(
        &mut self,
        code: FilletErrorType,
        corner_type: FilletCornerType,
        status: FilStatus,
        corner_name: Option<&str>,
        vertex: Option<O>,
        surfaces: [Option<O>; 2],
        fillet_vertices: [Option<O>; 2],
        comment: Option<&str>,
    ) {
        self.code = code as i32;
        self.no_room_without_site = false;
        self.corner_cause = None;
        self.status = status as i32;
        self.corner_type = corner_type;
        self.vertex = vertex;
        let [surface1, surface2] = surfaces;
        add_unique(&mut self.surfaces, surface1);
        add_unique(&mut self.surfaces, surface2);
        self.fillet_vertices = fillet_vertices;
        self.comment = tblock_text(comment);
        self.entity_name = tblock_text(corner_name);
    }

    /// `NoteError(eErrorCode, eFilletStat, eFEType, pFilletEdge, cEdgeName, cComment)`:
    /// an error at a fillet edge (of the fillet B-rep, not the target).
    pub fn note_fillet_edge_error(
        &mut self,
        code: FilletErrorType,
        status: FilStatus,
        edge_type: FilletEdgeType,
        fillet_edge: Option<O>,
        edge_name: Option<&str>,
        comment: Option<&str>,
    ) {
        self.code = code as i32;
        self.no_room_without_site = false;
        self.corner_cause = None;
        self.status = status as i32;
        self.edge_type = edge_type as i32;
        add_unique(&mut self.edges, fillet_edge);
        self.comment = tblock_text(comment);
        self.entity_name = tblock_text(edge_name);
    }

    /// `NoteError(eErrorCode, eFilletStatus, pFilletedEdge, rapFilSurfs, rapFilCurvs,
    /// rapFilEdges, rTsectPos, cComment)`: an error along a filleted edge (the base
    /// surfaces failed to intersect, for one).
    #[allow(clippy::too_many_arguments)] // upstream's overload
    pub fn note_intersection_error(
        &mut self,
        code: FilletErrorType,
        status: FilStatus,
        filleted_edge: Option<O>,
        surfaces: &[Option<O>],
        curves: &[Option<O>],
        fillet_edges: &[Option<O>],
        location: Point3,
        comment: Option<&str>,
    ) {
        self.code = code as i32;
        self.no_room_without_site = false;
        self.corner_cause = None;
        self.status = status as i32;
        self.edge_type = FilletEdgeType::Unknown as i32; // (it's not a fillet edge)
        self.edge = filleted_edge;
        for &surface in surfaces {
            add_unique(&mut self.surfaces, surface);
        }
        for &curve in curves {
            add_unique(&mut self.curves, curve);
        }
        for &edge in fillet_edges {
            add_unique(&mut self.edges, edge);
        }
        self.location = Some(location);
        self.comment = tblock_text(comment);
    }
}

/// The objects `SmFilletExecutive(crContext, pTargetBrep)` allocates, made by the owner of
/// the handles ([`ExecutiveAccess::new_executive_objects`]).
#[derive(Debug, Clone, Copy)]
pub struct ExecutiveObjects<O> {
    /// `this`, as `m_sErrorInfo.m_pFilExec` records it.
    pub executive: O,
    /// `m_pPseudoBrep`: a new `SmFilletBrep` with editing enabled.
    pub pseudo_brep: O,
    /// `m_pAttributeE`: a new `SmAttribute(SM_AI_ALL_FILLET_EDGES,
    /// SM_AB_STANDALONE_REFERENCE)`.
    pub edge_attribute: O,
}

/// What the owner's `SmFilletCorner::Create` factory did for one vertex.
///
/// `SmFilletCorner::Create` returns a corner pointer or null; the null case is split
/// here so an owner that can resolve the vertex's point can feed the opt-in vertex
/// error note without changing the existing factory signature.
#[derive(Debug, Clone)]
pub enum CornerCreation<O> {
    /// The factory created a corner of this identity.
    Created(O),
    /// No corner type handles the vertex. `location` is its point when the owner could
    /// resolve it; the fork's corrected overload reads it from the vertex.
    Unsupported {
        /// The vertex's point when the owner resolved it.
        location: Option<Point3>,
        /// The error of the blend corner's classification that failed at the vertex, where
        /// one did (not the fork's): the executive keeps it with its note of the vertex
        /// ([`ErrorInfo::unsupported_corner_cause`]).
        cause: Option<SolidError>,
    },
    /// The fork's (WR-697, tangency-labs/smlib e647dac): a corner the blend corner
    /// refuses with its reason (`SmBlendCorner::Classify`: a Swept turn the ball cannot
    /// pass, or one not built yet). The executive notes it at the vertex, keeps it over
    /// any later "Corner case not implemented", and fails once every corner is made.
    Refused {
        /// The vertex's point when the owner resolved it.
        location: Option<Point3>,
        /// The refusal's `SmFilletErrorType`.
        error: FilletErrorType,
        /// Its reason.
        comment: String,
        /// The blended edge no size builds (the fork's `NoteFitRadius(0.0, edge)`), noted
        /// before the refusal.
        fit_edge: Option<O>,
        /// The size of `fit_edge`'s blend that builds and what it sizes, where one does
        /// (the chamfer event's, WR-716); `None` notes 0, no size.
        fit: Option<(f64, crate::blend::fillet_executive::FitKind)>,
        /// Not the fork's: the refusal as data where the corner names one (a Swept turn's
        /// side edge the ball cannot pass,
        /// [`crate::blend::blend_refusal::BlendRefusal::SweptTurnPastSharpEdge`]), which the
        /// operation's failure carries.
        refusal: Option<crate::blend::blend_refusal::BlendRefusal>,
    },
}

/// The first derivative of `crv` at `param`; a failed evaluation is returned (upstream
/// ignores it and reads `SM_UNDEF_DOUBLE`; fork 873c7c9 passes it on, WR-661).
pub fn eval_first_deriv(
    k: &Kernel,
    crv: &crate::curve::curve::Curve,
    param: f64,
) -> Result<crate::math::Vec3> {
    let vals = crv.evaluate(k, param, 1, false, true)?;
    Ok(vals.get(1).copied().unwrap_or(crate::math::Vec3::UNDEF))
}

/// The B-spline form of `crv`, the curve of `edge` (upstream's `SmBSplineCurve` cast,
/// `NER` when the curve is not one).
pub fn curve_as_bspline(
    crv: &crate::curve::curve::Curve,
    op: &'static str,
    edge: EdgeId,
) -> Result<BSplineCurve> {
    use crate::curve::curve::CurveKind;
    let kind = match crv.kind() {
        CurveKind::BSpline(b) => return Ok(b.clone()),
        CurveKind::Line(l) => return Ok(l.base_with_nurb()?.into_owned()),
        CurveKind::Ellipse(e) => return Ok(e.base().clone()),
        CurveKind::Parabola(p) => return Ok(p.base().clone()),
        CurveKind::Hyperbola(h) => return Ok(h.base.clone()),
        other => other.name(),
    };
    Err(SolidError::blend_at(
        op,
        BlendFailure::SequenceCurveNotBSpline { kind },
        EntityRef::Edge(edge),
    ))
}

// ---- RemoveTopoEdges -----------------------------------------------------------------------

/// `SmFilletExecutive::RemoveTopoEdges`: deletes the target B-rep's `m_vTopoEdges`
/// (`edges`, in order), edges that can go without changing the modelled shape, such
/// as struts.
///
/// Where an edge joins two faces with different surfaces, the face whose surface's
/// natural domain lies inside the other's (to `SM_EFF_ZERO`; otherwise the second
/// face) takes a `CopyAndAddAnalytics` copy of the other surface and its own is
/// deleted. Then the edge is deleted, its vertices left without edges are deleted,
/// and a vertex left between two different manifold edges (four vertex uses) is
/// removed by `DeleteTopologicalVertex`, merging the edges; when that fails the
/// vertex stays, as upstream ignores the status. The faces of `b` own their surfaces
/// (as every face here does); the edits notify through local environments
/// (`remove_topo_edges_with_notifications` takes the caller's).
///
/// # Errors
///
/// The statuses of `DeleteEdge`, `DeleteVertex` and `CopyAndAddAnalytics`; the port's
/// own errors from `DeleteTopologicalVertex`;
/// [`SolidError::InvalidInput`] for a null edge or vertex, or for one face with a
/// surface and one without, where upstream dereferences null;
/// [`SolidError::NotFound`] for an edge or vertex an earlier deletion removed
/// (upstream reads freed memory).
pub fn remove_topo_edges(k: &mut Kernel, b: &mut Brep, edges: &[Option<EdgeId>]) -> Result<()> {
    remove_topo_edges_with_notifications(k, b, edges, None)
}

/// [`remove_topo_edges`] with the caller's notification state: the face merges of
/// `DeleteEdge` and the edge merges of `DeleteVertex` / `DeleteTopologicalVertex`
/// notify through `notifications` (its records, attributes and identities), so the
/// surviving faces and edges keep the attributes of those merged into them
/// (`SM_NO_MERGE_IN_BREP`). Without it each deletion notifies through a store of its
/// own.
///
/// # Errors
/// As [`remove_topo_edges`].
pub fn remove_topo_edges_with_notifications(
    k: &mut Kernel,
    b: &mut Brep,
    edges: &[Option<EdgeId>],
    mut notifications: Option<&mut topo_edge::NotifyEnv<'_>>,
) -> Result<()> {
    const OP: &str = "blend::fillet_executive::p1::remove_topo_edges";

    // for every Edge in the m_vTopoEdges list
    for &edge in edges {
        let edge = edge.ok_or_else(|| SolidError::invalid_input(OP, "null topo edge"))?;
        let verts = topo_edge::vertices(b, edge, None)?;
        let faces = topo_edge::faces(b, edge, None)?;

        // for manifold edges, when faces are defined by different surfaces:
        // copy one surface, delete the other, and map its face to the copy
        if let [f0, f1] = faces[..] {
            let domains = match (face_p2::surface(b, f0)?, face_p2::surface(b, f1)?) {
                (None, None) => None,
                (Some(s0), Some(s1)) => Some((
                    s0.natural_uv_domain_with_nurb(k)?,
                    s1.natural_uv_domain_with_nurb(k)?,
                )),
                _ => return Err(SolidError::invalid_input(OP, "face without surface")),
            };
            if let Some((domain0, domain1)) = domains {
                // pick a surface to delete
                let (kept_face, delete_face) = if domain0.is_contained_by(&domain1, EFF_ZERO) {
                    (f1, f0)
                } else {
                    (f0, f1)
                };

                // Copy the KeptSurface, when possible as an analytic surface
                let new_surface = face_p2::surface(b, kept_face)?
                    .ok_or_else(|| SolidError::invalid_input(OP, "face without surface"))?
                    .copy_and_add_analytics(k)?;
                let face_domain = new_surface.natural_uv_domain_with_nurb(k)?;
                face_p2::set_uv_domain(b, delete_face, &face_domain)?;
                // the face owns the copy (under the identity the DeleteSurface names it
                // by); the DeleteSurface is deleted
                let this = face_p2::surface(b, delete_face)?
                    .and_then(Surface::owner)
                    .unwrap_or_else(|| loopuse::notify_ref(EntityRef::Face(delete_face)));
                face_p1::set_surface(k, b, delete_face, this, new_surface, true)?;
            }
        }

        // Now delete the edge
        match notifications.as_deref_mut() {
            Some(env) => {
                brep_p4::delete_edge(k, b, &mut brep_p4::DeleteEnv::from_notify(env), edge, None)?;
            }
            None => brep_p4::with_local_env(|d| brep_p4::delete_edge(k, b, d, edge, None))?,
        }

        // Delete topological vertex and combine two adjacent edges
        for vertex in verts {
            let vertex = vertex.ok_or_else(|| SolidError::invalid_input(OP, "null vertex"))?;
            match vertex::edges(b, vertex, None)?[..] {
                [] => match notifications.as_deref_mut() {
                    Some(env) => {
                        brep_p4::delete_vertex(
                            k,
                            b,
                            &mut brep_p4::DeleteEnv::from_notify(env),
                            vertex,
                        )?;
                    }
                    None => {
                        brep_p4::with_local_env(|d| brep_p4::delete_vertex(k, b, d, vertex))?;
                    }
                },
                // when vertex is connected to just two different manifold edges
                [e1, e2]
                    if vertex::vertexuses(b, vertex)?.len() == 4
                        && topo_edge::is_manifold(b, e1)?
                        && topo_edge::is_manifold(b, e2)?
                        && e1 != e2 =>
                {
                    // Not passing in an edge to delete will remove the shorter edge;
                    // when unable to really combine edges, go on
                    let editing = b.editing_enabled();
                    if let Err(
                        e @ (SolidError::Unported { .. }
                        | SolidError::Cancelled { .. }
                        | SolidError::OutOfFuel { .. }
                        | SolidError::InvalidInput { .. }
                        | SolidError::PortInvariant { .. }
                        | SolidError::NotFound { .. }),
                    ) = brep_p5::delete_topological_vertex_with_notifications(
                        k,
                        b,
                        editing,
                        Some(vertex),
                        None,
                        notifications.as_deref_mut(),
                    ) {
                        // the port's own failures (a dangling id, a modelled null
                        // dereference) are not upstream statuses
                        return Err(e);
                    }
                }
                _ => {}
            }
        }
    }
    Ok(())
}
