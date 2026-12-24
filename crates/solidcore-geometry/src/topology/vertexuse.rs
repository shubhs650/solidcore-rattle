// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::vertexuse` has in this crate, besides all that the crates below have under this name.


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
use crate::surface::surface::p7::drop_vectors_at;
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

pub const OP: &str = "topology::vertexuse";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Ignores an ordinary upstream status; unported dependencies, cancellation and
/// unavailable face trims propagate.
pub fn ignored<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// Ignores the status of a topology call upstream ignores, letting
/// [`SolidError::Unported`] and [`SolidError::InvalidInput`] (a null pointer upstream
/// dereferences inside the call) through.
pub fn ignored_status<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() || matches!(e, SolidError::InvalidInput { .. }) => {
            Err(e)
        }
        Err(_) => Ok(None),
    }
}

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
fn loopuse_faceuse(b: &Brep, lu: Option<LoopuseId>) -> Result<Option<FaceuseId>> {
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
fn vertexuses_of_face(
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

/// `SmVertexFaceGap::Set(vu, &uv)`: records the vertex use and surface parameter and
/// evaluates the gap (`CacheGap`).
fn set_vertex_face_gap(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    uv: Point2,
) -> Result<VertexFaceGap> {
    VertexFaceGap::with(k, b, Some(vu), Some(uv))
}

/// `CalcVertexFaceGap`: computes the gap between the vertex and its face's surface
/// (through [`compute_uv_point`] without making UV trim curves) and, when `cache`,
/// stores it in the vertex use (after clearing the caches of every use of the vertex
/// on the same face). Returns the computed gap when `want_out` (the reset gap when
/// there is none), `None` otherwise.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// upstream dereferences null; the status of [`compute_uv_point`];
/// those of [`VertexFaceGap::set`].
pub fn calc_vertex_face_gap(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    want_out: bool,
    cache: bool,
) -> Result<Option<VertexFaceGap>> {
    // init output
    let mut out = want_out.then(VertexFaceGap::new);

    // no work - has no Face/Vertex gap
    if !has_vertex_face_gap(b, vu)? {
        return Ok(out);
    }

    // get all vertices connected to the same Face
    let face = match faceuse(b, vu)? {
        Some(fu) => b.faceuse(fu)?.face,
        None => None,
    };
    let v = vertex(b, vu)?;
    let siblings = vertexuses_of_face(b, v, face)?;

    // when asked - clear cache
    if cache {
        b.vertexuse_mut(vu)?.vertex_face_gap.reset();
        // keep equivalent vertexuses synchronized
        for &x in &siblings {
            b.vertexuse_mut(x)?.vertex_face_gap.reset();
        }
    }

    // project vertex to vertexuse->Face->Surface (FALSE = Use GlobalSolve without
    // touching UVTrimCurve)
    let uv = compute_uv_point(k, b, vu, false)?;

    // set output - SmVertexFaceGap::Set assigns m_pVertexuse and m_sFaceUV and computes
    // m_dGap3d. Across a seam the UV jumps, so the other uses are not synchronized.
    if let Some(o) = out.as_mut() {
        *o = set_vertex_face_gap(k, b, vu, uv)?;
    }
    if cache {
        let g = set_vertex_face_gap(k, b, vu, uv)?;
        b.vertexuse_mut(vu)?.vertex_face_gap = g;
    }

    // all done
    Ok(out)
}

/// `GetVertexFaceGap`: the cached vertex/face gap, refreshed through
/// [`calc_vertex_face_gap`] when `force_calc` or not yet initialised; `None` without a
/// vertex/face gap.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] and
/// [`SolidError::Unported`] from [`calc_vertex_face_gap`] (its status is ignored).
pub fn vertex_face_gap(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    force_calc: bool,
) -> Result<Option<VertexFaceGap>> {
    // no work - no Gap
    if !has_vertex_face_gap(b, vu)? {
        return Ok(None);
    }

    // when asked - refresh the cache (status ignored)
    if force_calc || !b.vertexuse(vu)?.vertex_face_gap.is_init() {
        ignored_status(calc_vertex_face_gap(k, b, vu, false, true))?;
    }

    // all done
    Ok(Some(b.vertexuse(vu)?.vertex_face_gap))
}

/// `pFace->GetUVDomain()` (unit `topology.face_p2`).
pub fn face_uv_domain(b: &Brep, f: FaceId) -> Result<Extent2d> {
    crate::topology::face::p2::uv_domain(b, f)
}

/// `pFace->GetTolerance()` (unit `topology.face_p2`).
pub fn face_tolerance(b: &Brep, f: FaceId) -> Result<f64> {
    crate::topology::face::p2::tolerance(b, f)
}

/// The B-rep [`compute_uv_point`] and [`compute_uv_sector`] run on: one they may change
/// ([`Changing`], upstream's calls), or one they only read ([`Reading`]), where they give
/// up (`None`) instead of a step that could change it. Only the steps here take the B-rep
/// mutably; everything else reads it through `Deref`.
pub trait SectorBrep: core::ops::Deref<Target = Brep> {
    /// The surface of face `f` the computation reads; `None` where it may not read it.
    fn surface(&self, f: FaceId) -> Option<Result<&Surface>>;

    /// `pEdgeuse->NormalizedEvaluate(t, TRUE, ..)` in UV space; `None` where it could make
    /// a UV trim curve on a B-rep only read.
    fn normalized_evaluate(
        &mut self,
        k: &Kernel,
        eu: EdgeuseId,
        t: f64,
        want_first_deriv: bool,
        ok_to_make: bool,
    ) -> Option<Result<crate::topology::edgeuse::p3::NormalizedEval>>;

    /// [`global_point_solve`]; `None` on a B-rep only read (the solve builds the face's
    /// surface cache, which can change the B-rep).
    #[allow(clippy::too_many_arguments)]
    fn global_point_solve(
        &mut self,
        k: &Kernel,
        f: FaceId,
        domain: &Extent2d,
        op: SolverOperation,
        point: Point3,
        tol: f64,
        request: SolutionRequested,
        point_test: bool,
    ) -> Option<Result<Vec<PointDrop>>>;
}

/// A B-rep the UV point and sector computations may change: every step runs.
pub struct Changing<'a>(pub &'a mut Brep);

impl core::ops::Deref for Changing<'_> {
    type Target = Brep;
    fn deref(&self) -> &Brep {
        self.0
    }
}

impl SectorBrep for Changing<'_> {
    fn surface(&self, f: FaceId) -> Option<Result<&Surface>> {
        Some(face_surface(self.0, f))
    }

    fn normalized_evaluate(
        &mut self,
        k: &Kernel,
        eu: EdgeuseId,
        t: f64,
        want_first_deriv: bool,
        ok_to_make: bool,
    ) -> Option<Result<crate::topology::edgeuse::p3::NormalizedEval>> {
        Some(crate::topology::edgeuse::p3::normalized_evaluate(
            k,
            self.0,
            eu,
            t,
            true,
            want_first_deriv,
            ok_to_make,
        ))
    }

    fn global_point_solve(
        &mut self,
        k: &Kernel,
        f: FaceId,
        domain: &Extent2d,
        op: SolverOperation,
        point: Point3,
        tol: f64,
        request: SolutionRequested,
        point_test: bool,
    ) -> Option<Result<Vec<PointDrop>>> {
        Some(global_point_solve(
            k, self.0, f, domain, op, point, tol, request, point_test,
        ))
    }
}

/// The result of a [`SectorBrep`] step, or `Ok(None)` from the enclosing computation
/// when the step gave it up.
macro_rules! or_give_up {
    ($step:expr) => {
        match $step {
            Some(r) => r,
            None => return Ok(None),
        }
    };
}

/// `pEdgeuse->NormalizedEvaluate(t, TRUE, rUVPnt, &rUVTan, bOKToMakeUVTrimCurve)`: the
/// UV point and UV tangent of the edge use at normalised parameter `t` (making a UV
/// trim curve when allowed and missing).
fn normalized_evaluate<B: SectorBrep>(
    k: &Kernel,
    b: &mut B,
    eu: EdgeuseId,
    t: f64,
    ok_to_make: bool,
) -> Option<Result<(Point3, Vec3)>> {
    let r = b.normalized_evaluate(k, eu, t, true, ok_to_make)?;
    Some(r.map(|r| (r.point, r.first_deriv.unwrap_or(Vec3::UNDEF))))
}

/// `pEdgeuse->NormalizedEvaluate(t, TRUE, rUVPnt, NULL, bOKToMakeUVTrimCurve)`: the UV
/// point only.
fn normalized_evaluate_point<B: SectorBrep>(
    k: &Kernel,
    b: &mut B,
    eu: EdgeuseId,
    t: f64,
    ok_to_make: bool,
) -> Option<Result<Point3>> {
    let r = b.normalized_evaluate(k, eu, t, false, ok_to_make)?;
    Some(r.map(|r| r.point))
}

/// A point solve's start end (`m_vStart`): the surface parameters and the solution
/// value (the distance for `SM_SO_MINIMIZE`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointDrop {
    uv: Point2,
    value: f64,
}

/// `pSurface->LocalPointSolve(domain, op, point, guess, bFoundAnswer, sSol)`: whether
/// an answer was found and the solution.
fn local_point_solve(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    op: SolverOperation,
    point: Point3,
    guess: Point2,
) -> Result<(bool, PointDrop)> {
    let r = surface
        .local_point_solve::<crate::surface::surface::p4::NoObject>(k, domain, op, point, guess)?;
    Ok((
        r.found,
        PointDrop {
            uv: Point2::new(r.solution.start.param(0)?, r.solution.start.param(1)?),
            value: r.solution.start.solution_value,
        },
    ))
}

/// `pSurface->GlobalPointSolve(domain, op, point, tol, NULL, request, solutions)` of
/// face `f`'s surface, on the surface's cache (`smsurf_GetSurfaceCache`, `NER`) checked
/// out and made to look standalone (`m_bHaveTSurfaceCache = FALSE`) with boundary
/// curve processing on and, when `point_test` is false, point testing off (all restored
/// afterwards). The cache stays out of the surface's slot during the solve, so the
/// face classifications in it walk the loops as upstream's do with
/// `m_bHaveTSurfaceCache` off. The fast drop's trim test classifies on the B-rep when
/// the cache is a trimmed one with point testing on and its face not modified. A cache
/// already in use by an enclosing caller (upstream the same object, e.g. while its
/// tree is built with point testing off) is not fetched again, and the solve tests no
/// point.
#[allow(clippy::too_many_arguments)]
fn global_point_solve(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    domain: &Extent2d,
    op: SolverOperation,
    point: Point3,
    tol: f64,
    request: SolutionRequested,
    point_test: bool,
) -> Result<Vec<PointDrop>> {
    use crate::intersect::point_class::{PointClassType, PointClassification};
    use crate::query::face::p2::{face_surface_cache, point_classify, PointClassifyOptions};

    // a face without loop uses has no trim boundaries: no test (asked of the face,
    // not of when its cache was built)
    let has_loopuses = crate::topology::face::p4::has_loopuses(b, f)?;
    let surface = face_surface(b, f)?.clone_for_evaluation()?;
    let lease = if surface.trim_cache_in_use() {
        None
    } else {
        Some(face_surface_cache(k, b, f)?)
    };
    let test_on = point_test
        && has_loopuses
        && lease.as_ref().is_some_and(|l| {
            l.trimmed && l.cache.base().point_test_enabled && !l.cache.base().face_was_modified
        });
    let mut classify = |k: &Kernel, uv: Point2, src_tol: f64| -> Result<bool> {
        // pFace->PointClassify(uv, tol, TRUE, FALSE, sPtClass): good on SM_SUCCESS and
        // a face, edge or vertex class
        let mut pc = PointClassification::new(src_tol);
        let status = point_classify(
            k,
            b,
            f,
            uv,
            &mut pc,
            PointClassifyOptions {
                src_zone_tol_3d: src_tol,
                do_boundary_intersections: true,
                use_uv_classification: false,
                ..PointClassifyOptions::default()
            },
        );
        Ok(ignored(status)?.is_some()
            && matches!(
                pc.point_class(),
                PointClassType::Face | PointClassType::Edge | PointClassType::Vertex
            ))
    };
    let solutions = surface
        .global_point_solve_face_tested::<crate::surface::surface::p4::NoObject>(
            k,
            Some(crate::surface::surface::p4::NoObject),
            domain,
            op,
            point,
            tol,
            None,
            request,
            if test_on { Some(&mut classify) } else { None },
        );
    if let Some(lease) = lease {
        lease.release();
    }
    solutions?
        .as_slice()
        .iter()
        .map(|s| {
            Ok(PointDrop {
                uv: Point2::new(s.start.param(0)?, s.start.param(1)?),
                value: s.start.solution_value,
            })
        })
        .collect()
}

// ---- UV point and sector --------------------------------------------------------------

/// The surface of face `f` (present: checked by the caller).
pub fn face_surface(b: &Brep, f: FaceId) -> Result<&Surface> {
    b.face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| null("face without surface"))
}

/// The 2D part of a 3D point (`SmPoint2d = SmPoint3d`).
fn xy(p: Vec3) -> Point2 {
    Point2::new(p.x, p.y)
}

/// `ComputeUVPoint`: the projection of the vertex onto its face's surface. For an edge
/// vertex use the guess comes from the UV trim curve ends of its edge use and the
/// previous (clockwise) one, picking the side of a seam both curves step into; a
/// local solve that fails, lands far from the guess or out of tolerance falls back to
/// a global solve, whose solution nearest the edge use's UV start wins. A loop vertex
/// use takes the first solution of a global intersect (then minimise) solve.
/// `ok_to_make` allows making missing UV trim curves (and point testing in the global
/// solve).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a vertex
/// use without vertex (upstream dereferences it); `SM_ERR_NULL_POINTER` without face
/// use, face, surface (a shell vertex use, a wire edge's vertex use), edge use or
/// previous edge use; `SM_ERR` for a shell vertex use and when no solution is found;
/// the statuses of the evaluations and solves.
pub fn compute_uv_point(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    ok_to_make: bool,
) -> Result<Point2> {
    uv_point_in(k, &mut Changing(b), vu, ok_to_make)?.ok_or_else(|| {
        SolidError::port_invariant(OP, "ComputeUVPoint gave up on a B-rep it may change")
    })
}

/// [`compute_uv_point`] on `b`; `None` when a step that could change a B-rep only read
/// gave it up.
pub fn uv_point_in<B: SectorBrep>(
    k: &Kernel,
    b: &mut B,
    vu: VertexuseId,
    ok_to_make: bool,
) -> Result<Option<Point2>> {
    // Vertex and Face locals
    let v = vertex(b, vu)?.ok_or_else(|| null("ComputeUVPoint: vertex use without vertex"))?;
    let (vertex_pnt, vertex_tol) = {
        let r = b.vertex(v)?;
        (r.point, r.tolerance)
    };
    // `GetFaceuse` (as [`faceuse`]), keeping the edge use it reads: only an edge vertex
    // use with its edge use carries one
    let (fu, eu) = match b.vertexuse(vu)?.owner {
        // no face for shell vertices; NERN of a null edge use; unknown
        // m_tVertexuseType (SE only)
        VertexuseOwner::Shell(_) | VertexuseOwner::Edgeuse(None) | VertexuseOwner::Unknown => {
            (None, None)
        }
        // for Edgeuse_type - return vertexuse->edgeuse->faceuse
        VertexuseOwner::Edgeuse(Some(eu)) => (eu1::faceuse(b, eu)?, Some(eu)),
        // for Loopuse_type - return vertexuse->loopuse->faceuse
        VertexuseOwner::Loopuse(lu) => (loopuse_faceuse(b, lu)?, None),
    };
    // a shell or wire vertex use has no face use: the caller's vertex use is not on a face
    let fu = fu.ok_or_else(|| {
        Failure::new(OP, TopologyFailure::VertexUseNotOnFace)
            .at(EntityRef::Vertexuse(vu))
            .into_error()
    })?;
    let f = b.faceuse(fu)?.face.ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the face use the vertex use lies on names no face; the kernel \
                    makes a face's two face uses with the face and never unlinks \
                    one from it",
            },
        )
        .at(EntityRef::Vertexuse(vu))
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    if b.face(f)?.surface.is_none() {
        return Err(Failure::new(OP, TopologyFailure::FaceWithoutSurface)
            .at(EntityRef::Vertexuse(vu))
            .into_error());
    }
    let uv_domain = face_uv_domain(b, f)?;
    let nat_domain = or_give_up!(b.surface(f))?.natural_uv_domain_with_nurb(k)?;

    let sol = if let Some(eu) = eu {
        // Edgeuse locals - thisEdgeuse->StartPt == CWEdgeuse->EndPt (with tolerances)
        let prev = b.edgeuse(eu)?.cw.ok_or_else(|| {
            Failure::new(
                OP,
                TopologyFailure::Defect {
                    why: "the edge use of a face's loop has no clockwise neighbour; the \
                        kernel links every edge use of a loop into a closed ring, in \
                        which a lone edge use is its own neighbour",
                },
            )
            .at(EntityRef::Vertexuse(vu))
            .with_status(SM_ERR_NULL_POINTER)
            .into_error()
        })?;

        // try quick solution based on this (and prev) Vertexuse->Edgeuse->UVTrimCurve data
        // get this SurfaceUV for ThisEdgeuse start point from UVTrimCurve
        let (this_uv_pnt, mut this_uv_tan) =
            or_give_up!(normalized_evaluate(k, b, eu, 0.0, ok_to_make))?;
        let mut uv_guess = xy(this_uv_pnt);

        // get SurfaceUV for PrevEdgeuse end point from UVTrimCurve
        let (prev_uv_pnt, mut prev_uv_tan) =
            or_give_up!(normalized_evaluate(k, b, prev, 1.0, ok_to_make))?;

        // when PrevUV and ThisUV UVTrimCurve EndPts are far apart - check for
        // singularities and seams
        let surface = or_give_up!(b.surface(f))?;
        let surf_uv_domain = surface.natural_uv_domain_with_nurb(k)?;
        let dist_u = (this_uv_pnt.x - prev_uv_pnt.x).abs();
        let dist_v = (this_uv_pnt.y - prev_uv_pnt.y).abs();
        let domain_length_u = surf_uv_domain.x_length();
        let domain_length_v = surf_uv_domain.y_length();
        if dist_u > domain_length_u / 4.0 || dist_v > domain_length_v / 4.0 {
            let closed_u = surface
                .is_closed(k, &surf_uv_domain, SurfParamType::U, None, false)?
                .0;
            let closed_v = surface
                .is_closed(k, &surf_uv_domain, SurfParamType::V, None, false)?
                .0;
            let tol_1000 = EFF_ZERO_PARAM * 1000.0;

            // check for seam with UVTrimCurves on conflicting sides problem
            if (closed_u && tol::are_same_to_tol(dist_u, domain_length_u, tol_1000))
                || (closed_v && tol::are_same_to_tol(dist_v, domain_length_v, tol_1000))
            {
                // Express derivatives per unit normalized curve parameter
                let this_len = trim_or_edge_length(b, eu)?;
                let prev_len = trim_or_edge_length(b, prev)?;
                this_uv_tan *= this_len;
                prev_uv_tan *= prev_len;

                // At a doubly periodic corner, probe into each adjacent curve
                let umin = surf_uv_domain.min().x;
                let umax = surf_uv_domain.max().x;
                let vmin = surf_uv_domain.min().y;
                let vmax = surf_uv_domain.max().y;
                let doubly_periodic_corner = closed_u
                    && closed_v
                    && (tol::are_same_to_tol(this_uv_pnt.x, umin, tol_1000)
                        || tol::are_same_to_tol(this_uv_pnt.x, umax, tol_1000))
                    && (tol::are_same_to_tol(this_uv_pnt.y, vmin, tol_1000)
                        || tol::are_same_to_tol(this_uv_pnt.y, vmax, tol_1000));
                if doubly_periodic_corner {
                    prev_uv_tan = -prev_uv_tan;
                }

                // Away from a doubly periodic corner, only motion across the crossed seam
                // can choose its side. A torus seam partitioned at a vertex can have both
                // adjacent tangents along the seam.
                if !doubly_periodic_corner {
                    if closed_u && tol::are_same_to_tol(dist_u, domain_length_u, tol_1000) {
                        this_uv_tan.y = 0.0;
                        prev_uv_tan.y = 0.0;
                    } else {
                        this_uv_tan.x = 0.0;
                        prev_uv_tan.x = 0.0;
                    }
                }

                // skip cases where the EndTans are parallel to Seam
                if !tol::is_degenerate_vec3(k, this_uv_tan, Some(tol_1000))
                    && !tol::is_degenerate_vec3(k, prev_uv_tan, Some(tol_1000))
                {
                    let step = |p: Vec3, t: Vec3| xy(p + 0.001 * t);
                    let this_step_from_this = step(this_uv_pnt, this_uv_tan);
                    let prev_step_from_this = step(this_uv_pnt, prev_uv_tan);
                    let this_step_from_prev = step(prev_uv_pnt, this_uv_tan);
                    let prev_step_from_prev = step(prev_uv_pnt, prev_uv_tan);
                    let inside = |p: Point2| surf_uv_domain.contains_point(p, EFF_ZERO_PARAM);

                    if inside(this_step_from_this) && inside(prev_step_from_this) {
                        // The Vertexuse is probably on the sThisUVPnt side of the seam
                        uv_guess = xy(this_uv_pnt);
                    } else if inside(this_step_from_prev) && inside(prev_step_from_prev) {
                        uv_guess = xy(prev_uv_pnt);
                    } else if doubly_periodic_corner {
                        // select the corner entered by both inward probes
                        let mut found_corner = false;
                        for corner in 0..4u32 {
                            let c = Point2::new(
                                if corner & 1 != 0 { umax } else { umin },
                                if corner & 2 != 0 { vmax } else { vmin },
                            );
                            let this_step = Point2::new(
                                c.x + 0.001 * this_uv_tan.x,
                                c.y + 0.001 * this_uv_tan.y,
                            );
                            let prev_step = Point2::new(
                                c.x + 0.001 * prev_uv_tan.x,
                                c.y + 0.001 * prev_uv_tan.y,
                            );
                            if inside(this_step) && inside(prev_step) {
                                uv_guess = c;
                                found_corner = true;
                                break;
                            }
                        }
                        // Before a missing seam is inserted, the two sector arms can enter
                        // opposite periodic sides without a common corner. Preserve this
                        // edgeuse's UV; ComputeUVSector keeps both ends.
                        if !found_corner {
                            let across_u = tol::are_same_to_tol(dist_u, domain_length_u, tol_1000);
                            let across_v = tol::are_same_to_tol(dist_v, domain_length_v, tol_1000);
                            let missing_seam = (across_u || tol::is_zero_to_tol(dist_u, tol_1000))
                                && (across_v || tol::is_zero_to_tol(dist_v, tol_1000))
                                && ((across_u && this_uv_tan.x * prev_uv_tan.x < 0.0)
                                    || (across_v && this_uv_tan.y * prev_uv_tan.y < 0.0))
                                && inside(this_step_from_this)
                                && inside(prev_step_from_prev);
                            if missing_seam {
                                uv_guess = xy(this_uv_pnt);
                            }
                        }
                    }
                }
            }
        }

        // limit UV points surface domain
        uv_guess = uv_domain.clamp_point(uv_guess);

        // try to project vertex point down onto surface
        let (mut found, mut s) = local_point_solve(
            k,
            or_give_up!(b.surface(f))?,
            &uv_domain,
            SolverOperation::Minimize,
            vertex_pnt,
            uv_guess,
        )?;

        // If the found solution is more than half the surface domain from the guess
        // assume we jumped a seam and try GlobalPointSolve [B678]
        if found
            && ((s.uv.x - uv_guess.x).abs() > nat_domain.x_length() / 2.0
                || (s.uv.y - uv_guess.y).abs() > nat_domain.y_length() / 2.0)
        {
            found = false;
        }

        // If local solve fails then go back and do a global closest point
        if !found || s.value > vertex_tol + face_tolerance(b, f)? {
            let face_tol = face_tolerance(b, f)?;
            let sols = or_give_up!(b.global_point_solve(
                k,
                f,
                &uv_domain,
                SolverOperation::Minimize,
                vertex_pnt,
                vertex_tol + face_tol,
                SolutionRequested::Single,
                ok_to_make,
            ))?;
            let Some(&first) = sols.first() else {
                return Err(Failure::new(OP, TopologyFailure::NoFootOnSurface)
                    .at(EntityRef::Vertexuse(vu))
                    .into_error());
            };

            // Use UVTrimCurves to choose the right drop point [B678]
            if sols.len() > 1 {
                let this_uv = or_give_up!(normalized_evaluate_point(k, b, eu, 0.0, ok_to_make))?;
                let guess = xy(this_uv);
                let mut min_dist = crate::math::BIG_DOUBLE;
                for x in &sols {
                    let d = x.uv.distance_squared(guess);
                    if d < min_dist {
                        s = *x;
                        min_dist = d;
                    }
                }
            } else {
                s = first;
            }
        }
        // Not upstream: the solution on the side of a seam the guess is on. A vertex off a
        // closed surface whose drop stops on the domain's bound with a gap crosses the seam
        // there and lands a whole period from the guess, the trims' own end: the same
        // surface point, outside a face that ends on its seam (WR-491's seam wrap).
        let gap = Vec3::new(s.uv.x - uv_guess.x, s.uv.y - uv_guess.y, 0.0);
        let mut periods = [None, None];
        for (slot, (along, length, direction)) in periods.iter_mut().zip([
            (gap.x, nat_domain.x_length(), SurfParamType::U),
            (gap.y, nat_domain.y_length(), SurfParamType::V),
        ]) {
            if length.is_finite()
                && along.abs() > length / 2.0
                && or_give_up!(b.surface(f))?
                    .is_closed(k, &nat_domain, direction, None, false)?
                    .0
            {
                *slot = Some(length);
            }
        }
        let wrap = crate::topology::face::p1::seam_wrap_of_gap(gap, periods);
        // a projection distance larger than the tolerance is only reported (SE)
        Point2::new(s.uv.x + wrap.x, s.uv.y + wrap.y)
    } else {
        // a loop vertex use: the owner match above gave a face use only to it and to an
        // edge vertex use with its edge use, so the shell vertex use upstream's default
        // case expects never gets here
        // project point down to face's surface
        let face_tol = face_tolerance(b, f)?;

        let mut sols = or_give_up!(b.global_point_solve(
            k,
            f,
            &uv_domain,
            SolverOperation::Intersect,
            vertex_pnt,
            vertex_tol + face_tol,
            SolutionRequested::All,
            true,
        ))?;
        // If that failed, try again with Minimize. [090827]
        if sols.is_empty() {
            sols = or_give_up!(b.global_point_solve(
                k,
                f,
                &uv_domain,
                SolverOperation::Minimize,
                vertex_pnt,
                vertex_tol + face_tol,
                SolutionRequested::All,
                true,
            ))?;
        }
        // return only solution when just 1, or any solution when many (on a pole or seam)
        sols.first()
            .ok_or_else(|| {
                Failure::new(OP, TopologyFailure::NoFootOnSurface)
                    .at(EntityRef::Vertexuse(vu))
                    .into_error()
            })?
            .uv
    };

    Ok(Some(sol))
}

/// The length of the edge use's UV trim curve's natural interval, or of its edge's
/// interval without trim curve.
fn trim_or_edge_length(b: &Brep, eu: EdgeuseId) -> Result<f64> {
    if let Some(c) = eu1::uv_trim_curve(b, eu)?.0 {
        return Ok(c.natural_interval().length());
    }
    let e = b
        .edgeuse(eu)?
        .edge
        .ok_or_else(|| null("ComputeUVPoint: edge use without edge"))?;
    Ok(b.edge(e)?.interval.length())
}
