// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Vertex uses (`SmVertexuse`): the use of a vertex at an edge use's start, in a vertex
//! loop or alone in a shell; its owner queries, cached vertex/edge and vertex/face gaps,
//! and the UV point and UV sector of the face corner it marks.
//!
//! Upstream: `source/SMLib/src/SmVertexuse.cpp`, `source/SMLib/inc/SmVertexuse.h`.
//!
//! | Rust                                        | Upstream                                         |
//! |---------------------------------------------|--------------------------------------------------|
//! | [`TYPE`], [`TYPE_STRING`], [`CLASS_STRING`], [`is_kind_of`] | `SmVertexuse::GetType`, `GetTypeString`, `GetClassString`, `IsKindOf` |
//! | [`crate::topology::Vertexuse`]              | `SmVertexuse` (members; `Default` is `SmVertexuse()`, `Drop` `~SmVertexuse`) |
//! | [`vertexuse_type`]                          | `SmVertexuse::GetVertexuseType`                  |
//! | [`vertex()`]                                | `SmVertexuse::GetVertex`                         |
//! | [`is_loop_vertexuse`], [`is_shell_vertexuse`], [`is_edge_vertexuse`] | `SmVertexuse::IsLoopVertexuse`, `IsShellVertexuse`, `IsEdgeVertexuse` |
//! | [`edgeuse`], [`faceuse`], [`loopuse`], [`shell`] | `SmVertexuse::GetEdgeuse`, `GetFaceuse`, `GetLoopuse`, `GetShell` |
//! | [`has_vertex_edge_gap`], [`has_vertex_face_gap`] | `SmVertexuse::HasVertexEdgeGap`, `HasVertexFaceGap` |
//! | [`vertex_edge_gap`], [`vertex_face_gap`]    | `SmVertexuse::GetVertexEdgeGap`, `GetVertexFaceGap` |
//! | [`calc_vertex_edge_gap`], [`calc_vertex_face_gap`] | `SmVertexuse::CalcVertexEdgeGap`, `CalcVertexFaceGap` |
//! | [`init_vertex_face_gap`]                    | `SmVertexuse::InitVertexFaceGap`                 |
//! | [`is_connected_to`]                         | `SmVertexuse::IsConnectedTo`                     |
//! | [`is_strut_vertexuse`], [`is_on_pole`]      | `SmVertexuse::IsStrutVertexuse`, `IsOnPole`      |
//! | [`is_on_seam_of_face`]                      | none (not upstream, below)                       |
//! | [`is_sector_missing_seam`], [`MissingSeam`] | `SmVertexuse::IsSectorMissingSeam`               |
//! | [`compute_uv_point`]                        | `SmVertexuse::ComputeUVPoint`                    |
//! | [`compute_uv_sector`], [`UvSectorIo`], [`UvSector`] | `SmVertexuse::ComputeUVSector`, `SmUVSectorIO` |
//! | [`compute_t_point`]                          | `SmVertexuse::ComputeTPoint`                     |
//! | [`notify`]                                  | `SmVertexuse::Notify`                            |
//! | [`edge_is_wire`]                            | `SmEdge::IsWire` (CO-PORTED, `topology.edge`)    |
//!
//! Deviations:
//! - **Object model.** A vertex use is a record in the [`Brep`]'s arenas; the methods
//!   are free functions taking the B-rep and the use's id. Pointer results are
//!   `Option`s of ids, `GetVertexEdgeGap` / `GetVertexFaceGap` return a copy of the
//!   cached gap. `GetVertexuseType` returns the `SmTopoTypes.h` code of the owner kind.
//!   The constructor's and destructor's `SmObject::Notify` calls are not modelled.
//! - **Null pointers.** Where upstream dereferences a null pointer (a loop vertex use
//!   without loop use, an edge vertex use without edge use, a sector without end edge
//!   use, a vertex use without vertex, ...) the port returns
//!   [`SolidError::InvalidInput`]. `NER` / `SER` returns are
//!   a [`TopologyFailure`](crate::error::topology::TopologyFailure) with the upstream code. `SM_ASSERT`s, `SM_DBG_WARN`s and
//!   the `SM_DEBUG_CODE` blocks are compiled out of the reference build and are not
//!   ported (so `SmTol::IsZeroSpeed` of the sector speeds and `SmEdge::IsSeam` are
//!   never called).
//! - **Vertex use lists.** `SmVertex::GetVertexusesOfEdge` / `GetVertexusesOfFace`
//!   are [`vertex::vertexuses_of_edge`] / [`vertex::vertexuses_of_face`] over the
//!   vertex's use list ([`crate::topology::Vertex::vertexuses`]).
//! - **Statuses ignored upstream.** Where upstream ignores a status (`ComputeUVPoint`
//!   inside `ComputeUVSector`, `FindDegenParamForDirection`, `DropVectors`,
//!   `Unitize`, the angle computations, ...) the port ignores the error as well and
//!   keeps the output upstream keeps (an angle of `0`, an unchanged point);
//!   [`SolidError::Unported`] still propagates. The edge curve and surface
//!   evaluations of `ComputeUVSector`, whose failure leaves uninitialised locals
//!   upstream, propagate their error instead.
//! - **Not upstream: kept UV points.** [`compute_uv_sector`] and [`is_sector_missing_seam`]
//!   have crate variants (`compute_uv_sector_with`, `is_sector_missing_seam_with`) that
//!   reuse a UV point solved earlier for the same vertex use while the B-rep is unwritten
//!   (`UvPoints`); the vertex check passes one through its uses' sector tests.
//! - **Not upstream: an edge vertex use's UV point on its trims' side of a seam.**
//!   `ComputeUVPoint`'s guess is its trims' end; on a closed surface the drop of a vertex
//!   off the surface can cross the seam where it stops on the domain's bound, and land a
//!   whole period from the guess (the same surface point). The answer is moved by those
//!   periods back to the guess's side (the seam wrap of `face::p1`, WR-491), so a face
//!   that ends on its seam keeps its vertices, and the trims moved onto them
//!   (`sm_FixUVTrimCurves`), in its domain.
//! - **`IsKindOf(SmFilletVertex_TYPE)`** in `HasVertexFaceGap` is always false for a
//!   vertex use (`SmFilletVertex` derives from `SmVertex`) and is dropped.
//! - **Notify.** The vertex use part (clearing the cached gaps) is applied to the
//!   record; the `SmTopology::Notify` step runs on the caller's topology records as
//!   [`topo::notify`] does.
//! - **Unported callees.** `SmEdgeuse::NormalizedEvaluate` is wired
//!   (`topology.edgeuse_p3`; its own deferred callees still return
//!   [`SolidError::Unported`]); `SmLoopuse::GetOrientation` (`topology.loopuse`),
//!   `SmSurface::LocalPointSolve` / `IsSingularity` (`surface.surface_p5`),
//!   `GlobalPointSolve` / `IsOnSeam` (`surface.surface_p4`; a plane's overrides are
//!   ported) and `GetSingularities` (`surface.surface_p3`) are wired. The gap evaluation of
//!   `SmVertexEdgeGap::Set` / `SmVertexFaceGap::Set` is [`crate::heal::gap`].
//!   `GlobalPointSolve` runs the surface-cache sequence around it: the face surface's
//!   kept cache (`smsurf_GetSurfaceCache`, `query::face::p2::face_surface_cache`) is
//!   checked out for the solve, which stands for the temporary `m_bHaveTSurfaceCache`
//!   off (the face classifications inside find no cache); its fast drop tests the
//!   solutions against the face when the cache is trimmed with point testing on (not
//!   switched off by `bOKToMakeUVTrimCurve`). The Rust solver itself builds no surface
//!   cache, so `m_bProcessBoundaryCurves` has nothing to act on. A cache already in use
//!   by an enclosing caller is not fetched again and no point is tested (upstream
//!   reaches it mostly while its tree is built, with point testing off).
//! - **Not upstream: [`is_on_seam_of_face`].** Whether the vertex's two edges on a face
//!   touch a seam of the face's surface there from one side: the vertex is dropped onto the
//!   surface, not read from the cached vertex/face gap, so the query leaves the B-rep as it
//!   was. `SmVertex::IsTopologicalVertex` keeps such a vertex with it (`vertex.rs`).
//! - `GetTurningAngDeg`, `ComputeTPoint`, `GetBrep`, the fresh-gap checks,
//!   `GetVertexFaceTrimCurveGap`, `RefreshGaps`, `IsOnSeam`,
//!   `IsSectorGapFreeAndOriented`, `AssertValid`, `Draw*` and the `Dump`s are not
//!   part of this unit.
pub(crate) use ::solidcore_geometry4::topology::vertexuse::*;
pub(crate) use ::solidcore_geometry6::topology::vertexuse::*;
pub(crate) use ::solidcore_geometry8::topology::vertexuse::*;
use crate::methods::*;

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

/// `SmVertexuse_TYPE` (`TOPO_BASE_TYPE + 6`).
pub const TYPE: i64 = 16006;
/// `SmVertexuse::GetTypeString`.
pub const TYPE_STRING: &str = "SmVertexuse_TYPE";
/// `SmVertexuse::GetClassString`.
pub const CLASS_STRING: &str = "SmVertexuse";

/// `SmShell_TYPE`, a [`vertexuse_type`].
pub const SHELL_TYPE: i64 = 16013;
/// `SmLoopuse_TYPE`, a [`vertexuse_type`].
pub const LOOPUSE_TYPE: i64 = 16004;
/// `SmEdgeuse_TYPE`, a [`vertexuse_type`].
pub const EDGEUSE_TYPE: i64 = 16005;
/// `SmUnknown_TYPE`, the [`vertexuse_type`] of an unlinked vertex use.
pub const UNKNOWN_TYPE: i64 = 16999;

/// `SM_APPROX_TOL_3D` (`SM_ZONE_TOL_3D / 2`).
const APPROX_TOL_3D: f64 = ZONE_TOL_3D / 2.0;

/// `SmVertexuse::IsKindOf`: [`TYPE`], then the `SmTopology` chain.
#[must_use]
pub const fn is_kind_of(t: i64) -> bool {
    if t == TYPE {
        true
    } else {
        topo::is_kind_of(t)
    }
}

// ---- simple access ---------------------------------------------------------------------

/// `GetVertexuseType`: [`SHELL_TYPE`], [`LOOPUSE_TYPE`], [`EDGEUSE_TYPE`] or
/// [`UNKNOWN_TYPE`].
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn vertexuse_type(b: &Brep, vu: VertexuseId) -> Result<i64> {
    Ok(match b.vertexuse(vu)?.owner {
        VertexuseOwner::Unknown => UNKNOWN_TYPE,
        VertexuseOwner::Edgeuse(_) => EDGEUSE_TYPE,
        VertexuseOwner::Loopuse(_) => LOOPUSE_TYPE,
        VertexuseOwner::Shell(_) => SHELL_TYPE,
    })
}

/// `IsLoopVertexuse`: the vertex connects directly to a face (a vertex loop).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn is_loop_vertexuse(b: &Brep, vu: VertexuseId) -> Result<bool> {
    Ok(matches!(b.vertexuse(vu)?.owner, VertexuseOwner::Loopuse(_)))
}

/// `ComputeTPoint`: the parameter of the vertex use's edge end that is expected to
/// connect to its vertex: the edge interval's minimum for a same-oriented edge use, else
/// its maximum.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; `SM_ERR` for a vertex use that is not an
/// edge vertex use; `SM_ERR_NULL_POINTER` for one without edge use;
/// [`SolidError::InvalidInput`] for an edge use without edge (upstream dereferences it).
pub fn compute_t_point(b: &Brep, vu: VertexuseId) -> Result<f64> {
    // for edgeuse type vertexuses
    if !is_edge_vertexuse(b, vu)? {
        // no TPoint to compute
        return Err(Failure::new(OP, TopologyFailure::NotAnEdgeVertexUse)
            .at(EntityRef::Vertexuse(vu))
            .into_error());
    }
    let eu = edgeuse(b, vu)?.ok_or_else(|| {
        Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the vertex use is of the edge kind but names no edge use; the \
                    kernel sets the kind and the edge use together when it puts a \
                    vertex use at an edge use's start",
            },
        )
        .at(EntityRef::Vertexuse(vu))
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
    })?;
    let e = eu1::edge(b, eu)?.ok_or_else(|| null("ComputeTPoint: edge use without edge"))?;
    let ivl = b.edge(e)?.interval;

    // set output
    Ok(if eu1::orientation(b, eu)? == OrientType::Same {
        ivl.min()
    } else {
        ivl.max()
    })
}

/// `HasVertexEdgeGap`: the vertex use starts an edge use whose edge has a curve.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn has_vertex_edge_gap(b: &Brep, vu: VertexuseId) -> Result<bool> {
    // No VertexEdgeGap when vertexuse does not connect to an edge with a curve
    let Some(eu) = edgeuse(b, vu)? else {
        return Ok(false);
    };
    let Some(e) = b.edgeuse(eu)?.edge else {
        return Ok(false);
    };
    Ok(b.edge(e)?.curve.is_some())
}

// ---- gaps -----------------------------------------------------------------------------

/// `pVertex->GetVertexusesOfEdge(pEdge, list)` ([`vertex::vertexuses_of_edge`], no
/// connect target) of the use's vertex: the uses of the vertex whose edge use's edge is
/// `edge`; empty for no edge.
fn vertexuses_of_edge(
    b: &Brep,
    v: Option<VertexId>,
    edge: Option<EdgeId>,
) -> Result<Vec<VertexuseId>> {
    // no work - no edge
    if edge.is_none() {
        return Ok(Vec::new());
    }
    let v = v.ok_or_else(|| null("GetVertexusesOfEdge: vertex use without vertex"))?;
    vertex::vertexuses_of_edge(b, v, edge, None)
}

/// `SmVertexEdgeGap::Set(vu, dEdgeT)`: records the vertex use and parameter and
/// evaluates the gap (`CacheGap`) unless the parameter is `SM_UNDEF_DOUBLE`.
fn set_vertex_edge_gap(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    edge_t: f64,
) -> Result<VertexEdgeGap> {
    VertexEdgeGap::with(k, b, Some(vu), edge_t)
}

/// `CalcVertexEdgeGap`: computes the gap between the vertex and its edge use's curve
/// end and, when `cache`, stores it in the vertex use and every use of the vertex on
/// the same edge (after clearing their caches). Returns the computed gap when
/// `want_out` (upstream's optional output; the reset gap when there is none), `None`
/// otherwise. Upstream always returns `SM_SUCCESS`.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for an edge
/// vertex use without vertex; those of [`VertexEdgeGap::set`].
pub fn calc_vertex_edge_gap(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    want_out: bool,
    cache: bool,
) -> Result<Option<VertexEdgeGap>> {
    // init output
    let mut out = want_out.then(VertexEdgeGap::new);

    if !is_edge_vertexuse(b, vu)? {
        return Ok(out);
    }

    // get all vertices connected to the same Edge
    let eu = edgeuse(b, vu)?;
    let edge = match eu {
        Some(eu) => b.edgeuse(eu)?.edge,
        None => None,
    };
    let v = vertex(b, vu)?;
    let siblings = vertexuses_of_edge(b, v, edge)?;

    // when asked - clear cache
    if cache {
        b.vertexuse_mut(vu)?.vertex_edge_gap.reset();
        // keep equivalent vertexuses synchronized
        for &x in &siblings {
            b.vertexuse_mut(x)?.vertex_edge_gap.reset();
        }
    }

    // no work - no VertexEdge Gap
    if !has_vertex_edge_gap(b, vu)? {
        return Ok(out);
    }

    // get edge EndPoint and param value (HasVertexEdgeGap: edge use and edge exist)
    let eu = edgeuse_deref(b, vu)?;
    let r = b.edgeuse(eu)?;
    let e = r
        .edge
        .ok_or_else(|| null("CalcVertexEdgeGap: edge use without edge"))?;
    let ivl = b.edge(e)?.interval;
    let edge_t = if r.orientation == OrientType::Same {
        ivl.min()
    } else {
        ivl.max()
    };

    // set output - SmVertexEdgeGap::Set assigns m_pVertexuse and m_dEdgeT and computes
    // m_dGap3d
    if let Some(o) = out.as_mut() {
        *o = set_vertex_edge_gap(k, b, vu, edge_t)?;
    }
    if cache {
        let g = set_vertex_edge_gap(k, b, vu, edge_t)?;
        b.vertexuse_mut(vu)?.vertex_edge_gap = g;
        // keep equivalent vertexuses synchronized
        for &x in &siblings {
            b.vertexuse_mut(x)?.vertex_edge_gap = g;
        }
    }

    // all done
    Ok(out)
}

/// `GetVertexEdgeGap`: the cached vertex/edge gap, refreshed through
/// [`calc_vertex_edge_gap`] when `force_calc` or not yet initialised; `None` without a
/// vertex/edge gap.
///
/// # Errors
///
/// Those of [`calc_vertex_edge_gap`].
pub fn vertex_edge_gap(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    force_calc: bool,
) -> Result<Option<VertexEdgeGap>> {
    // no work - no gap
    if !has_vertex_edge_gap(b, vu)? {
        return Ok(None);
    }

    // when asked - refresh the cache (status ignored)
    if force_calc || !b.vertexuse(vu)?.vertex_edge_gap.is_init() {
        ignored_status(calc_vertex_edge_gap(k, b, vu, false, true))?;
    }

    // all done
    Ok(Some(b.vertexuse(vu)?.vertex_edge_gap))
}

/// `InitVertexFaceGap`: resets the cached vertex/face gap.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn init_vertex_face_gap(b: &mut Brep, vu: VertexuseId) -> Result<()> {
    b.vertexuse_mut(vu)?.vertex_face_gap.reset();
    Ok(())
}

// ---- unported callees -------------------------------------------------------------------

/// Not upstream: where the trims of edge vertex use `vu`'s edge use and of the previous edge use
/// meet on a singular side of their face's surface (a sphere's pole, a cone's apex, a side
/// collapsed to a point), the start of the edge use's trim: a point of the face. That is where the
/// two trim ends are apart in the surface's parameters
/// only along a direction in which both are singular (`Surface::is_singularity` within the
/// vertex's tolerance), as the loop check reads the same jump as closed (`check_loop`, tests 1
/// and 2). Every point of such a side is the same point, so the vertex's foot there
/// ([`compute_uv_point`]) has nothing to choose the parameter along the side by, and lies
/// outside the face's range when the vertex is a hair off the side away from the face. `None`
/// for a loop vertex use, a use without both trims, where the two ends meet in the parameters
/// (within `1000 * EFF_ZERO_PARAM`, as `compute_uv_point`'s seam test), and where the vertex is
/// farther from the surface's point at the trim end than the vertex's and the face's tolerances,
/// the reach [`compute_uv_point`] accepts a foot at: the foot then decides.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the trims' ends and of
/// `Surface::is_singularity`.
pub fn uv_on_singular_side(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
) -> Result<Option<Point2>> {
    let Some(eu) = edgeuse(b, vu)? else {
        return Ok(None);
    };
    let Some(prev) = b.edgeuse(eu)?.cw else {
        return Ok(None);
    };
    if eu1::uv_trim_curve(b, eu)?.0.is_none() || eu1::uv_trim_curve(b, prev)?.0.is_none() {
        return Ok(None);
    }
    let Some(f) = eu1::face(b, eu)? else {
        return Ok(None);
    };
    let Some(v) = vertex(b, vu)? else {
        return Ok(None);
    };
    let tol = b.vertex(v)?.tolerance;
    let this_uv = crate::topology::trimming_tools::edge_uv_extremes(k, b, eu)?.start;
    let prev_uv = crate::topology::trimming_tools::edge_uv_extremes(k, b, prev)?.end;
    let meet = EFF_ZERO_PARAM * 1000.0;
    let (du, dv) = ((this_uv.x - prev_uv.x).abs(), (this_uv.y - prev_uv.y).abs());
    if du <= meet && dv <= meet {
        return Ok(None);
    }
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    let this_dir = surface.is_singularity(k, this_uv, tol, false)?.direction;
    let prev_dir = surface.is_singularity(k, prev_uv, tol, false)?.direction;
    let has = |d: SurfParamType, along: SurfParamType| d == along || d == SurfParamType::Both;
    let along_u = dv <= meet && has(this_dir, SurfParamType::U) && has(prev_dir, SurfParamType::U);
    let along_v = du <= meet && has(this_dir, SurfParamType::V) && has(prev_dir, SurfParamType::V);
    if !(along_u || along_v) {
        return Ok(None);
    }
    // the trim end stands for the vertex only where the vertex is there: within the tolerance
    // `compute_uv_point` accepts its foot at (the vertex's and the face's)
    let reach = tol + face_tolerance(b, f)?;
    let point = b.vertex(v)?.point;
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    Ok((surface.evaluate_point(k, this_uv)?.distance(point) <= reach).then_some(this_uv))
}

/// `pLoopuse->GetOrientation()` (unit `topology.loopuse`).
fn loopuse_orientation(b: &Brep, lu: LoopuseId) -> Result<OrientType> {
    crate::topology::loopuse::orientation(b, lu)
}

/// A B-rep the UV point and sector computations only read: a step that could change it
/// gives the computation up. It reads the surface of one face, the vertex use's, from a
/// copy that stands for it as the face surfaces of
/// [`Brep::clone_sharing_surface_caches`] do ([`Brep::stand_surface_for`]), so what the
/// computation makes on the surface from `&self` (a NURB a cone makes on first use) stays
/// on the copy, as it stayed on the B-rep's copy, and never reaches the B-rep. Another
/// face's surface gives the computation up.
pub struct Reading<'a> {
    b: &'a Brep,
    surface: Option<(FaceId, Surface)>,
}

impl<'a> Reading<'a> {
    /// The reading of `b` for vertex use `vu`: with a copy of the surface of its face, when
    /// it has one.
    pub fn for_vertexuse(b: &'a Brep, vu: VertexuseId) -> Self {
        let face = faceuse(b, vu)
            .ok()
            .flatten()
            .and_then(|fu| b.faceuse(fu).ok().and_then(|r| r.face));
        let surface = face.and_then(|f| {
            let original = b.face(f).ok()?.surface.as_ref()?;
            let mut copy = original.clone();
            Brep::stand_surface_for(&mut copy, original);
            Some((f, copy))
        });
        Self { b, surface }
    }
}

impl core::ops::Deref for Reading<'_> {
    type Target = Brep;
    fn deref(&self) -> &Brep {
        self.b
    }
}

impl Reading<'_> {
    /// The copy of face `f`'s surface; `None` for another face.
    fn surface_copy(&self, f: FaceId) -> Option<&Surface> {
        match &self.surface {
            Some((face, copy)) if *face == f => Some(copy),
            _ => None,
        }
    }
}

impl SectorBrep for Reading<'_> {
    fn surface(&self, f: FaceId) -> Option<Result<&Surface>> {
        self.surface_copy(f).map(Ok)
    }

    fn normalized_evaluate(
        &mut self,
        k: &Kernel,
        eu: EdgeuseId,
        t: f64,
        want_first_deriv: bool,
        ok_to_make: bool,
    ) -> Option<Result<crate::topology::edgeuse::p3::NormalizedEval>> {
        if ok_to_make {
            return None;
        }
        let this = &*self;
        crate::topology::edgeuse::p3::normalized_evaluate_reading(
            k,
            this.b,
            eu,
            t,
            true,
            want_first_deriv,
            &|f| this.surface_copy(f).map(Some),
        )
        .transpose()
    }

    fn global_point_solve(
        &mut self,
        _k: &Kernel,
        _f: FaceId,
        _domain: &Extent2d,
        _op: SolverOperation,
        _point: Point3,
        _tol: f64,
        _request: SolutionRequested,
        _point_test: bool,
    ) -> Option<Result<Vec<PointDrop>>> {
        None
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

/// `pSurface->IsSingularity(uv, eDir, dTol3d)` (virtual: the plane override, the base
/// body otherwise).
fn is_singularity(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
    tol: f64,
) -> Result<(bool, SurfParamType)> {
    match surface.kind() {
        SurfaceKind::Plane(p) => Ok(p.is_singularity()),

        SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::BSpline(_)
        | SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::SrfInVolume(_)
        | SurfaceKind::OffsetSurface(_) => {
            let r = surface.is_singularity(k, uv, tol, false)?;
            Ok((r.singular, r.direction))
        }
    }
}

/// `pSurface->IsOnSeam(uv, NULL, &eSeamDir, ...)` (virtual: the plane override, the
/// base body otherwise).
fn is_on_seam(k: &Kernel, surface: &Surface, uv: Point2) -> Result<(bool, SurfParamType)> {
    match surface.kind() {
        SurfaceKind::Plane(p) => Ok(p.is_on_seam()),

        SurfaceKind::Cone(_)
        | SurfaceKind::Sphere(_)
        | SurfaceKind::Torus(_)
        | SurfaceKind::BSpline(_)
        | SurfaceKind::ProceduralBlend(_)
        | SurfaceKind::BallPatch(_)
        | SurfaceKind::CurveBounded(_)
        | SurfaceKind::SurfOfRevolution(_)
        | SurfaceKind::SurfOfExtrusion(_)
        | SurfaceKind::Step(_)
        | SurfaceKind::SrfInVolume(_)
        | SurfaceKind::OffsetSurface(_) => {
            let info = surface.is_on_seam(k, uv, None)?;
            Ok((info.on_seam, info.seam_dir))
        }
    }
}

/// `pSurface->GetSingularities() != 0`.
fn has_singularities(k: &Kernel, surface: &Surface) -> Result<bool> {
    Ok(surface.get_singularities(k, false, false)?.singular != 0)
}

/// The optional outputs of [`compute_uv_sector`] (`SmUVSectorIO`).
#[allow(clippy::struct_excessive_bools)] // the flags of SmUVSectorIO
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UvSectorIo {
    /// `m_pVertexuse`: the vertex use defining the sector.
    pub vertexuse: Option<VertexuseId>,
    /// `m_pBegEdgeuse`: the sector's begin edge use (edge vertex uses only).
    pub beg_edgeuse: Option<EdgeuseId>,
    /// `m_pEndEdgeuse`: the sector's end edge use (edge vertex uses only).
    pub end_edgeuse: Option<EdgeuseId>,
    /// `m_dBegEdgeParam`: the begin edge's corner parameter.
    pub beg_edge_param: f64,
    /// `m_dEndEdgeParam`: the end edge's corner parameter.
    pub end_edge_param: f64,
    /// `m_sBegEdgeUVPoint`: the vertex's UV point at the sector's begin.
    pub beg_edge_uv_point: Point2,
    /// `m_sEndEdgeUVPoint`: the vertex's UV point at the sector's end (differs on seams
    /// and poles).
    pub end_edge_uv_point: Point2,
    /// `m_sBegEdgeUVTan`: the unit UV tangent along the begin arm.
    pub beg_edge_uv_tan: Vec2,
    /// `m_sEndEdgeUVTan`: the unit UV tangent along the end arm.
    pub end_edge_uv_tan: Vec2,
    /// `m_dSectorAngDeg`: the UV rotation from the begin to the end tangent, `[0, 360]`.
    pub sector_ang_deg: f64,
    /// `m_bVertexOnClosedU`.
    pub vertex_on_closed_u: bool,
    /// `m_bVertexOnClosedV`.
    pub vertex_on_closed_v: bool,
    /// `m_bVertexOnPole`.
    pub vertex_on_pole: bool,
    /// `m_bVertexOnFlatCorner` (never set upstream).
    pub vertex_on_flat_corner: bool,
    /// `m_bSectorMissingSeamU`.
    pub sector_missing_seam_u: bool,
    /// `m_bSectorMissingSeamV`.
    pub sector_missing_seam_v: bool,
}

impl UvSectorIo {
    /// The state `ComputeUVSector` initialises its output to for `vu`.
    #[must_use]
    pub fn new(vu: Option<VertexuseId>) -> Self {
        Self {
            vertexuse: vu,
            beg_edgeuse: None,
            end_edgeuse: None,
            beg_edge_param: crate::math::UNDEF_DOUBLE,
            end_edge_param: crate::math::UNDEF_DOUBLE,
            beg_edge_uv_point: Point2::UNDEF,
            end_edge_uv_point: Point2::UNDEF,
            beg_edge_uv_tan: Vec2::UNDEF,
            end_edge_uv_tan: Vec2::UNDEF,
            sector_ang_deg: crate::math::UNDEF_DOUBLE,
            vertex_on_closed_u: false,
            vertex_on_closed_v: false,
            vertex_on_pole: false,
            vertex_on_flat_corner: false,
            sector_missing_seam_u: false,
            sector_missing_seam_v: false,
        }
    }
}

/// The result of [`compute_uv_sector`]: upstream's status (`SM_SUCCESS` or `SM_ERR`)
/// and the outputs as far as they were set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UvSector {
    /// `SM_SUCCESS`: the vertex use is an edge vertex use of a face corner with
    /// geometry.
    pub success: bool,
    /// The outputs.
    pub io: UvSectorIo,
}

/// `ComputeUVSector`: the UV point and the begin and end UV tangents of the face
/// corner the vertex use marks, with its UV angle and whether the vertex sits on a
/// seam or pole and whether the sector contains a seam not marked by an edge. A loop
/// vertex use gets a full 360 degree sector; a shell vertex use, a vertex use without
/// vertex or surface, an edge vertex use without sector edge uses or curves fail
/// (`success` false).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] where
/// upstream dereferences null (an edge vertex use of a face without end edge use, ...);
/// the evaluation statuses; [`SolidError::Unported`].
pub fn compute_uv_sector(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    ok_to_make: bool,
) -> Result<UvSector> {
    compute_uv_sector_with(k, b, vu, ok_to_make, &mut UvPoints::default())
}

/// Not upstream: the UV points ([`compute_uv_point`]) a run of sector computations has
/// solved, keyed by vertex use and `ok_to_make`. One vertex's check solves each of its
/// uses' points twice, as a sector's own use and as the end use of a neighbouring use's
/// sector. A kept point is given back only while the B-rep's [`Brep::write_stamps`] equal
/// those it was solved under, and only a solve that wrote nothing (made no UV trim curve,
/// built no surface cache) is kept. The solve reads only the kernel and the B-rep, so a
/// kept point is the one it would return. Errors are not kept: the solve runs again and
/// returns its error again.
#[derive(Debug, Default)]
pub struct UvPoints {
    /// The stamps the kept points were solved under.
    pub stamps: Option<crate::topology::WriteStamps>,
    /// The kept points: vertex use, `ok_to_make`, the point.
    pub kept: Vec<(VertexuseId, bool, Point2)>,
}

impl UvPoints {
    /// [`uv_point_in`] on `b`, reusing the point kept for `vu` and `ok_to_make` while the
    /// B-rep is unwritten.
    pub fn solve<B: SectorBrep>(
        &mut self,
        k: &Kernel,
        b: &mut B,
        vu: VertexuseId,
        ok_to_make: bool,
    ) -> Result<Option<Point2>> {
        let stamps = b.write_stamps();
        if self.stamps.as_ref() != Some(&stamps) {
            self.kept.clear();
            self.stamps = None;
        }
        if let Some(&(_, _, p)) = self.kept.iter().find(|x| x.0 == vu && x.1 == ok_to_make) {
            return Ok(Some(p));
        }
        let p = uv_point_in(k, b, vu, ok_to_make)?;
        if let Some(p) = p {
            if b.write_stamps() == stamps {
                self.stamps = Some(stamps);
                self.kept.push((vu, ok_to_make, p));
            }
        }
        Ok(p)
    }
}

/// [`compute_uv_sector`] reusing the UV points `points` kept (see [`UvPoints`]).
///
/// # Errors
///
/// As [`compute_uv_sector`].
pub(crate) fn compute_uv_sector_with(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    ok_to_make: bool,
    points: &mut UvPoints,
) -> Result<UvSector> {
    uv_sector_in(k, &mut Changing(b), vu, ok_to_make, points)?.ok_or_else(|| {
        SolidError::port_invariant(OP, "ComputeUVSector gave up on a B-rep it may change")
    })
}

/// [`compute_uv_sector`] without making anything (`ok_to_make` false), on a B-rep it only
/// reads; `None` when the computation reaches a step that could change the B-rep (a
/// global point solve, which builds the face's surface cache). Where it gives an answer,
/// that answer is [`compute_uv_sector`]'s on the same B-rep, which leaves the B-rep
/// unchanged then; a caller holding the B-rep only to read it runs
/// [`compute_uv_sector`] on a copy when this gives up.
///
/// # Errors
///
/// As [`compute_uv_sector`].
pub fn compute_uv_sector_read_only(
    k: &Kernel,
    b: &Brep,
    vu: VertexuseId,
) -> Result<Option<UvSector>> {
    uv_sector_in(
        k,
        &mut Reading::for_vertexuse(b, vu),
        vu,
        false,
        &mut UvPoints::default(),
    )
}

/// [`compute_uv_sector`] on `b`; `None` when a step that could change a B-rep only read
/// gave it up.
fn uv_sector_in<B: SectorBrep>(
    k: &Kernel,
    b: &mut B,
    vu: VertexuseId,
    ok_to_make: bool,
    points: &mut UvPoints,
) -> Result<Option<UvSector>> {
    // init output
    let mut io = UvSectorIo::new(Some(vu));
    let fail = |io: UvSectorIo| Ok(Some(UvSector { success: false, io }));

    // no work - no sector
    if is_shell_vertexuse(b, vu)? {
        return fail(io);
    }

    // locals
    let v = vertex(b, vu)?;
    let lu = loopuse(b, vu)?;
    let fu = faceuse(b, vu)?;
    let f = match fu {
        Some(fu) => b.faceuse(fu)?.face,
        None => None,
    };
    let f = match f {
        Some(f) if b.face(f)?.surface.is_some() => Some(f),
        _ => None,
    };

    // no work - no geometry
    let (Some(v), Some(f), Some(fu)) = (v, f, fu) else {
        return fail(io);
    };

    // locals
    let uv_domain = face_uv_domain(b, f)?;

    // compute the UV point - pass the call along (status ignored)
    if let Some(p) = ignored_status(or_give_up!(points.solve(k, b, vu, ok_to_make).transpose()))? {
        io.beg_edge_uv_point = p;
    }

    match b.vertexuse(vu)?.owner {
        VertexuseOwner::Loopuse(_) => {
            // return a full 360 deg face sector
            io.beg_edge_uv_tan = Vec2::new(1.0, 0.0);
            io.end_edge_uv_tan = Vec2::new(1.0, 0.0);
            io.sector_ang_deg = 360.0;
            fail(io)
        }
        VertexuseOwner::Edgeuse(_) => {
            // Sector BegEU = pVU->EU and EndEU = its corner mate at the vertex
            io.beg_edgeuse = edgeuse(b, vu)?;
            io.end_edgeuse = match io.beg_edgeuse {
                Some(beg) => eu1::corner_mate_edgeuse(b, beg, Some(v))?,
                None => None,
            };
            // no work - no face sector - attached to wires
            let (Some(beg), Some(end)) = (io.beg_edgeuse, io.end_edgeuse) else {
                return fail(io);
            };

            // The preceding edgeuse ends at this corner. Comparing vertex objects cannot
            // distinguish its starting and ending uses when the edge is closed.
            let m = eu1::mate(b, end)?
                .ok_or_else(|| null("ComputeUVSector: end edge use without mate"))?;
            let end_vu = b
                .edgeuse(m)?
                .vertexuse
                .ok_or_else(|| null("ComputeUVSector: edge use without vertex use"))?;

            // locals
            let beg_edge = b.edgeuse(beg)?.edge;
            let end_edge = b.edgeuse(end)?.edge;

            // compute EndSector UVPoint (status ignored)
            if let Some(p) = ignored_status(or_give_up!(points
                .solve(k, b, end_vu, ok_to_make)
                .transpose()))?
            {
                io.end_edge_uv_point = p;
            }

            // no work - no geometry
            let (Some(beg_edge), Some(end_edge)) = (beg_edge, end_edge) else {
                return fail(io);
            };
            if b.edge(beg_edge)?.curve.is_none() || b.edge(end_edge)?.curve.is_none() {
                return fail(io);
            }
            let beg_orient = b.edgeuse(beg)?.orientation;
            let end_orient = b.edgeuse(end)?.orientation;
            let beg_ivl = b.edge(beg_edge)?.interval;
            let end_ivl = b.edge(end_edge)?.interval;

            // Begin and End EdgeParams
            io.beg_edge_param = if beg_orient == OrientType::Same {
                beg_ivl.min()
            } else {
                beg_ivl.max()
            };
            io.end_edge_param = if end_orient == OrientType::Opposite {
                end_ivl.min()
            } else {
                end_ivl.max()
            };

            // Begin and End Tangent Vecs, Oriented From Vertex into Face
            let eval = |b: &Brep, e: EdgeId, t: f64| -> Result<Vec3> {
                let c = b
                    .edge(e)?
                    .curve
                    .as_ref()
                    .ok_or_else(|| null("ComputeUVSector: edge without curve"))?;
                let pv = c.evaluate(k, t, 1, true, true)?;
                pv.get(1)
                    .copied()
                    .ok_or_else(|| null("ComputeUVSector: short evaluation"))
            };
            let mut beg_tan = eval(b, beg_edge, io.beg_edge_param)?;
            let mut end_tan = eval(b, end_edge, io.end_edge_param)?;
            if beg_orient == OrientType::Opposite {
                beg_tan = -beg_tan;
            }
            if end_orient == OrientType::Same {
                end_tan = -end_tan;
            }

            let surface = or_give_up!(b.surface(f))?;

            // IsBegVertexUV on a Surface Singularity
            let (on_pole, singular_dir) =
                is_singularity(k, surface, io.beg_edge_uv_point, APPROX_TOL_3D)?;
            io.vertex_on_pole = on_pole;
            if on_pole {
                // Find DegenParam for BegEdge and EndEdge (statuses ignored)
                if let Some(d) = ignored(surface.find_degen_param_for_direction(
                    k,
                    io.beg_edge_uv_point,
                    beg_tan,
                    true,
                    singular_dir,
                    APPROX_TOL_3D,
                ))? {
                    io.beg_edge_uv_point = d.uv;
                }
                if let Some(d) = ignored(surface.find_degen_param_for_direction(
                    k,
                    io.end_edge_uv_point,
                    end_tan,
                    true,
                    singular_dir,
                    APPROX_TOL_3D,
                ))? {
                    io.end_edge_uv_point = d.uv;
                }
            }

            // Is BegVertexUV on a Surface FlatCorner
            let on_flat_corner = surface.is_flat_corner(k, io.beg_edge_uv_point, EFF_ZERO_DEG)?;

            if on_flat_corner {
                // on a FlatCorner - look for special case of Edges running along
                // SurfaceBoundaries
                let (_, mut du, mut dv) =
                    surface.evaluate_1st_derivatives(k, io.beg_edge_uv_point, true, true)?;

                // as needed negate sDU and sDV to point into the surface
                let mid_uv = uv_domain.mid();
                let mut u_dir = Vec2::new(1.0, 0.0);
                let mut v_dir = Vec2::new(0.0, 1.0);
                if mid_uv.x < io.beg_edge_uv_point.x {
                    du = -du;
                    u_dir = Vec2::new(-1.0, 0.0);
                }
                if mid_uv.y < io.beg_edge_uv_point.y {
                    dv = -dv;
                    v_dir = Vec2::new(0.0, -1.0);
                }

                // Expect Beg and End Edge tangents to align one each with sDU and sDV
                let par = |a: Vec3, d: Vec3| {
                    let (p, anti) = a.parallel_sense(d, EFF_ZERO_DEG);
                    p && anti == Some(false)
                };
                let beg_du = par(beg_tan, du);
                let beg_dv = par(beg_tan, dv);
                let end_du = par(end_tan, du);
                let end_dv = par(end_tan, dv);
                if beg_du {
                    io.beg_edge_uv_tan = u_dir;
                }
                if beg_dv {
                    io.beg_edge_uv_tan = v_dir;
                }
                if end_du {
                    io.end_edge_uv_tan = u_dir;
                }
                if end_dv {
                    io.end_edge_uv_tan = v_dir;
                }
            } else {
                // project Beg and End Edge Tangent Vecs down to UVPlane Corner and unitize
                for (uv, tan, out) in [
                    (io.beg_edge_uv_point, beg_tan, &mut io.beg_edge_uv_tan),
                    (io.end_edge_uv_point, end_tan, &mut io.end_edge_uv_tan),
                ] {
                    if let Some(d) = ignored(drop_vectors_at(
                        k,
                        surface,
                        uv,
                        Side::Left,
                        Side::Left,
                        &[tan],
                    ))? {
                        if let Some(&t) = d.first() {
                            *out = t;
                        }
                    }
                    if let Ok(u) = out.unitize() {
                        *out = u;
                    }
                }
            }

            // count Opposite orientations
            let lu = lu.ok_or_else(|| null("ComputeUVSector: edge use without loop use"))?;
            let opposite_count = u32::from(b.faceuse(fu)?.orientation == OrientType::Opposite)
                + u32::from(loopuse_orientation(b, lu)? == OrientType::Opposite);

            // UVSector AngDeg in SurfNormal coordinates (a failed angle is 0)
            let ang = if opposite_count == 0 || opposite_count == 2 {
                io.beg_edge_uv_tan.ccw_angle_between(io.end_edge_uv_tan)
            } else {
                io.end_edge_uv_tan.ccw_angle_between(io.beg_edge_uv_tan)
            };
            io.sector_ang_deg = rad_to_deg(ignored(ang)?.unwrap_or(0.0));

            // seam-ending-at-a-pole and crack special cases, not a single-edge loop
            if beg != end && b.edgeuse(beg)?.edge == b.edgeuse(end)?.edge {
                io.sector_ang_deg = 360.0;
            }

            // Is BegVertexUV on a Surface->Seam
            let surface = or_give_up!(b.surface(f))?;
            let (on_seam, seam_dir) = is_on_seam(k, surface, io.beg_edge_uv_point)?;
            let seam_u = seam_dir == SurfParamType::U || seam_dir == SurfParamType::Both;
            let seam_v = seam_dir == SurfParamType::V || seam_dir == SurfParamType::Both;
            io.vertex_on_closed_u = on_seam && seam_u;
            io.vertex_on_closed_v = on_seam && seam_v;

            // When Vertex is on a SurfaceSeam - check for Missing SeamEdge
            if on_seam {
                let (_, beg_du, beg_dv) =
                    surface.evaluate_1st_derivatives(k, io.beg_edge_uv_point, true, true)?;
                let (_, end_du, end_dv) =
                    surface.evaluate_1st_derivatives(k, io.end_edge_uv_point, true, true)?;
                let rad_limit = 0.5 / 180.0 * PI;
                let in_range = |a: f64| a > rad_limit && a < PI - rad_limit;
                let angle = |a: Vec3, d: Vec3| -> Result<f64> {
                    Ok(ignored(a.angle_between(d))?.unwrap_or(0.0))
                };
                let mut has_iso_u = false;
                let mut has_iso_v = false;
                if seam_u {
                    let a1 = angle(beg_tan, beg_dv)?;
                    let a2 = angle(end_tan, end_dv)?;
                    has_iso_u = (io.beg_edge_uv_tan.x * io.end_edge_uv_tan.x) < 0.0
                        && in_range(a1)
                        && in_range(a2);
                }
                if seam_v {
                    let a1 = angle(beg_tan, beg_du)?;
                    let a2 = angle(end_tan, end_du)?;
                    has_iso_v = (io.beg_edge_uv_tan.y * io.end_edge_uv_tan.y) < 0.0
                        && in_range(a1)
                        && in_range(a2);
                }
                io.sector_missing_seam_u = on_seam && seam_u && has_iso_u;
                io.sector_missing_seam_v = on_seam && seam_v && has_iso_v;
            }

            // all done
            Ok(Some(UvSector { success: true, io }))
        }
        // vertexuse is in an uninitialized state
        VertexuseOwner::Shell(_) | VertexuseOwner::Unknown => fail(io),
    }
}

/// The result of [`is_sector_missing_seam`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissingSeam {
    /// The sector contains a seam not marked by a seam edge (either direction).
    pub missing: bool,
    /// `*pOptSectorMissingSeamU`.
    pub u: bool,
    /// `*pOptSectorMissingSeamV`.
    pub v: bool,
}

/// `IsSectorMissingSeam`: whether the vertex use's sector ([`compute_uv_sector`],
/// status ignored) contains a surface seam not marked by a seam edge; `uv_space_okay`
/// is passed on as `ComputeUVSector`'s `bOKToMakeUVTrimCurve`.
///
/// # Errors
///
/// As [`compute_uv_sector`].
pub fn is_sector_missing_seam(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    uv_space_okay: bool,
) -> Result<MissingSeam> {
    is_sector_missing_seam_with(k, b, vu, uv_space_okay, &mut UvPoints::default())
}

/// [`is_sector_missing_seam`] reusing the UV points `points` kept (see [`UvPoints`]).
///
/// # Errors
///
/// As [`compute_uv_sector`].
pub fn is_sector_missing_seam_with(
    k: &Kernel,
    b: &mut Brep,
    vu: VertexuseId,
    uv_space_okay: bool,
    points: &mut UvPoints,
) -> Result<MissingSeam> {
    let s = compute_uv_sector_with(k, b, vu, uv_space_okay, points)?;
    Ok(MissingSeam {
        missing: s.io.sector_missing_seam_u || s.io.sector_missing_seam_v,
        u: s.io.sector_missing_seam_u,
        v: s.io.sector_missing_seam_v,
    })
}

/// `IsOnPole`: whether the vertex maps to a pole of its face's surface (through the
/// cached vertex/face gap's UV, [`vertex_face_gap`]).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`vertex_face_gap`];
/// [`SolidError::Unported`].
pub fn is_on_pole(k: &Kernel, b: &mut Brep, vu: VertexuseId) -> Result<bool> {
    let mut on_pole = false;

    // walk topology from vertexuse to surface
    let f = match faceuse(b, vu)? {
        Some(fu) => b.faceuse(fu)?.face,
        None => None,
    };
    let f = match f {
        Some(f) if b.face(f)?.surface.is_some() => Some(f),
        _ => None,
    };

    // when vertexuse connects to a face->Surface with poles - see if vertex is on pole
    if let Some(f) = f {
        if has_singularities(k, face_surface(b, f)?)? && has_vertex_face_gap(b, vu)? {
            // find the gap to the surface
            let gap = vertex_face_gap(k, b, vu, false)?
                .ok_or_else(|| null("IsOnPole: no vertex/face gap"))?;
            let face_uv = gap.face_uv;
            if face_uv.is_initialized()
                && is_singularity(k, face_surface(b, f)?, face_uv, crate::math::EFF_ZERO)?.0
            {
                on_pole = true;
            }
        }
    }

    // all done
    Ok(on_pole)
}

/// Not upstream: whether the vertex is where its two edges on this face touch a seam of the
/// face's surface: the vertex, dropped onto the surface, lies on the seam, and both edges
/// leave the seam there to the same side of it. The cached vertex/face gap is not read
/// (computing it would change the B-rep). Joined into one edge, they would meet the seam at a point inside
/// the edge, which the seam test of the face's check (`SmFace` test 29,
/// `CurveClassification::is_crossed_by_edge`) counts as a crossing. Edges that run along the
/// seam, or cross it (their sides differ, and a crossing needs a seam edge rather than a
/// vertex), are not a touch. A surface closed in neither direction has no seam, and nothing
/// is dropped onto it.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the surface's
/// `IsClosed`, `IsOnSeam` and `DropPoint`, and the edges' curve evaluation;
/// [`SolidError::Unported`].
pub fn is_on_seam_of_face(k: &Kernel, b: &mut Brep, vu: VertexuseId) -> Result<bool> {
    let f = match faceuse(b, vu)? {
        Some(fu) => b.faceuse(fu)?.face,
        None => None,
    };
    let Some(f) = f else { return Ok(false) };
    let Some(eu) = edgeuse(b, vu)? else {
        return Ok(false);
    };
    {
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            return Ok(false);
        };
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let closed_u = surface
            .is_closed(k, &domain, SurfParamType::U, None, false)?
            .0;
        let closed_v = surface
            .is_closed(k, &domain, SurfParamType::V, None, false)?
            .0;
        if !closed_u && !closed_v {
            return Ok(false);
        }
    }
    // The vertex dropped onto the surface. The vertex use's cached gap is not read: computing
    // it would leave the gap on the B-rep, which a query must not change.
    let Some(v) = vertex(b, vu)? else {
        return Ok(false);
    };
    let surface = face_surface(b, f)?;
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let at = surface
        .drop_point::<crate::surface::surface::p4::NoObject>(
            k,
            vertex::point(b, v)?,
            &domain,
            &crate::surface::surface::p5::DropPointOptions::default(),
        )?
        .result_uv;
    let seam = surface.is_on_seam(k, at, None)?;
    if !seam.on_seam {
        return Ok(false);
    }
    // The vertex's two edges on this face: this use's, and the one before it in the loop,
    // which ends at the vertex. A point of each edge's 3D curve a tenth of its interval in
    // from its end at the vertex, dropped onto the surface, is on the side of the seam the
    // edge leaves on. The edge uses' UV trim curves are not read: a boolean asks before it
    // makes them.
    let Some(prev) = eu1::cw_edgeuse(b, eu)? else {
        return Ok(false);
    };
    let mut leaves = Vec::new();
    for use_ in [eu, prev] {
        let Some(e) = b.edgeuse(use_)?.edge else {
            return Ok(false);
        };
        let edge = b.edge(e)?;
        let Some(curve) = edge.curve.as_ref() else {
            return Ok(false);
        };
        let ivl = edge.interval;
        let step = ivl.length() / 10.0;
        let t = if crate::topology::edge::start_vertex(b, e)? == Some(v) {
            ivl.min() + step
        } else {
            ivl.max() - step
        };
        let p = curve.evaluate_point(k, t)?;
        let dropped = surface.drop_point::<crate::surface::surface::p4::NoObject>(
            k,
            p,
            &domain,
            &crate::surface::surface::p5::DropPointOptions::default(),
        )?;
        // an edge that runs along the seam does not leave it
        if is_on_seam(k, surface, dropped.result_uv)?.0 {
            return Ok(false);
        }
        leaves.push(dropped.result_uv);
    }
    let (Some(a), Some(c)) = (leaves.first(), leaves.get(1)) else {
        return Ok(false);
    };
    // Each point's side of a seam: nearer the domain's start or its end in the seam's
    // direction. Both edges on one side touch the seam there and need the vertex; on two
    // sides they cross it, which needs a seam edge (`SplitAtSeam`), not a vertex.
    let lower = |p: &Point2, u: bool| {
        let (x, lo, hi) = if u {
            (p.x, domain.min().x, domain.max().x)
        } else {
            (p.y, domain.min().y, domain.max().y)
        };
        x - lo < hi - x
    };
    let same = |u: bool| lower(a, u) == lower(c, u);
    Ok(match seam.seam_dir {
        SurfParamType::U => same(true),
        SurfParamType::V => same(false),
        SurfParamType::Both => same(true) && same(false),
        _ => false,
    })
}

// ---- maintenance ----------------------------------------------------------------------

/// `Notify`: clears the cached gaps on `PostEdit`, `SplitInBrep`, `ChangeGeometry` and
/// `Split`, then passes the notification to [`topo::notify`] (`SmTopology::Notify`) on
/// the caller's topology `records` (`this` is the vertex use's identity).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`topo::notify`].
pub fn notify(
    b: &mut Brep,
    vu: VertexuseId,
    records: &mut crate::topology::topology::NotifyRecords,
    attributes: &mut AttributeStore,
    context: Option<&mut Context>,
    operation: NotifyOperation,
    this: ObjectRef,
    data: [Option<ObjectRef>; 3],
) -> Result<()> {
    use NotifyOperation as N;
    match operation {
        N::PostEdit | N::SplitInBrep | N::ChangeGeometry | N::Split => {
            // Clear Cached Gap data
            let r = b.vertexuse_mut(vu)?;
            r.vertex_edge_gap.reset();
            r.vertex_face_gap.reset();
        }
        // SM_NO_UNKNOWN: SE_MSG only (compiled out of the release build)
        _ => {}
    }

    // Propagate notification up hierarchy
    let [d1, d2, d3] = data;
    topo::notify(records, attributes, context, operation, this, d1, d2, d3)
}
