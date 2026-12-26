// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_geom::p4::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::zone_tol3d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::{BlendNeighbour, OrientType};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::surface::plane::Plane;
use crate::surface::surface::p1::map_to_2d_dir;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p7::{
    make_face_with_curves, make_face_with_curves_transfer, FaceCurvesInput, NewFace,
};
use crate::topology::edge;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::trimming_tools::{trim_surface_with_model_space_curves, TrimInput};
use crate::topology::vertex;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, VertexId};

use super::p1::cleanup_noise;
use super::p1::join_verts_by_capping;
use super::p1::CurveObjectHandle;
use super::p1::FilStatus;
use super::p1::FilletBrep;
use super::p1::FilletCornerType;
use super::p1::FilletEdgeType;
use super::p1::FilletGeomId;
use super::p1::FilletGeomType;
use super::p1::FilletSolverId;

/// The indexed value API retains its historical copied-surface behavior. The live
/// retained-solver API transfers the original surface into its actual managed face.
#[derive(Clone, Copy)]
pub enum FaceSurfaceBackend {
    IndexedValue,
    RetainedTransfer,
}

pub const OP_UV: &str = "blend::fillet_geom::p4::create_uv_curve";
pub const OP_NX2: &str = "blend::fillet_geom::p4::FilletBrep::calc_nx2_vert_fillet_x_fillet";
pub const OP_INT2: &str = "blend::fillet_geom::p4::FilletBrep::calc_fillet_int_2_fillets";
pub const OP_EXT: &str = "blend::fillet_geom::p4::FilletBrep::calc_rail_int_extended_edgeuse";
pub const OP_RAIL_END: &str = "blend::fillet_geom::p4::FilletBrep::calc_rail_int_end_surface";
pub const OP_FACE: &str = "blend::fillet_geom::p4::FilletBrep::make_face_brep";
pub const OP_RAIL_IDX: &str = "blend::fillet_geom::p4::FilletBrep::rail_index_of_vertex";
pub const OP_INSERT: &str = "blend::fillet_geom::p4::FilletBrep::insert_intersection_topology";
pub const OP_BLEND: &str = "blend::fillet_geom::p4::FilletBrep::calc_blending_geom";

/// `smos_Min`.
pub fn smin(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `SmVertex::SetPoint` on a fillet vertex: the `SM_NO_CHANGE_GEOMETRY` notification
/// resets the cached gaps of every vertex use of the vertex, then the point is stored
/// (as `blend.fillet_geom_p1` does).
pub fn set_vertex_point(brep: &mut Brep, v: VertexId, point: Point3) -> Result<()> {
    for vu in brep.vertex(v)?.vertexuses.clone() {
        let vu = brep.vertexuse_mut(vu)?;
        vu.vertex_edge_gap.reset();
        vu.vertex_face_gap.reset();
    }
    brep.vertex_mut(v)?.point = point;
    Ok(())
}

/// `SmEdge::SetCurve(pCurve, TRUE)` on a fillet edge: the `SM_NO_CHANGE_GEOMETRY`
/// notification clears each edge use's UV trim curve and drop-curve record and resets
/// its cached edge/face gap (its mate's too) and the cached gaps of the edge's vertex
/// uses; then the curve (possibly `NULL`) replaces the old one (as
/// `blend.fillet_geom_p1` does for a rail).
pub fn set_edge_curve(brep: &mut Brep, e: EdgeId, curve: Option<Curve>) -> Result<()> {
    for eu in edge::edgeuses(brep, e, None, None)? {
        let mate_eu = eu1::mate(brep, eu)?;
        let rec = brep.edgeuse_mut(eu)?;
        rec.uv_trim_curve = None;
        rec.drop_curve_fail = None;
        rec.max_edge_face_gap.reset();
        let vu = rec.vertexuse;
        if let Some(m) = mate_eu {
            brep.edgeuse_mut(m)?.max_edge_face_gap.reset();
        }
        if let Some(vu) = vu {
            let vu = brep.vertexuse_mut(vu)?;
            vu.vertex_edge_gap.reset();
            vu.vertex_face_gap.reset();
        }
    }
    brep.edge_mut(e)?.curve = curve;
    Ok(())
}

/// The crossing of the rail curve `rail` with `surface` nearest `near`, its parameter and
/// point, as an End's second pass places the rail's end
/// ([`FilletBrep::calc_rail_int_end_surface`]); `None` where they do not cross.
///
/// # Errors
///
/// Those of the intersection and evaluations.
pub fn rail_crossing_nearest(
    k: &Kernel,
    rail: &Curve,
    surface: &Surface,
    near: Point3,
    tol: f64,
) -> Result<Option<(f64, Point3)>> {
    let mut best = None;
    let mut best_dist = BIG_DOUBLE;
    for (t, pnt) in rail_crossings(k, rail, surface, tol)? {
        let dist = pnt.distance(near);
        if dist < best_dist {
            best_dist = dist;
            best = Some((t, pnt));
        }
    }
    Ok(best)
}

/// Every crossing of the rail curve `rail` with `surface`, its parameter and point, in the
/// order the intersection finds them.
///
/// # Errors
///
/// Those of the intersection and evaluations.
pub(crate) fn rail_crossings(
    k: &Kernel,
    rail: &Curve,
    surface: &Surface,
    tol: f64,
) -> Result<Vec<(f64, Point3)>> {
    rail_crossings_in(k, rail, surface, &rail.natural_interval(), tol)
}

/// Rail crossings on a specified part of the rail.
pub(crate) fn rail_crossings_in(
    k: &Kernel,
    rail: &Curve,
    surface: &Surface,
    interval: &Extent1d,
    tol: f64,
) -> Result<Vec<(f64, Point3)>> {
    let solutions = surface.global_curve_intersect(
        k,
        [
            super::p1::CliffHandle::Curve(rail),
            super::p1::CliffHandle::Surface(surface),
        ],
        &surface.natural_uv_domain_with_nurb(k)?,
        rail,
        interval,
        tol,
    )?;
    solutions
        .as_slice()
        .iter()
        .map(|sol| {
            k.check_cancelled("blend::fillet_geom::p4::rail_crossings")?;
            let t = sol.start.param(0)?;
            Ok((t, rail.evaluate_point(k, t)?))
        })
        .collect()
}

/// `SmPoint3d(SmPoint2d)`: `z = 0`.
const fn p3(uv: Point2) -> Point3 {
    Point3::new(uv.x, uv.y, 0.0)
}

/// The surface `sm_CreateUVCurve`'s point solves name (upstream `pSurface`, `this` of
/// `SmSurface::GlobalPointSolve`), with the natural UV domain
/// `SmSolution::GetParameterInterval` reads back from it:
/// `SmGlobalSolver::IdenticalSolutions` (SmGlobalSolver.cpp:1910-1931) merges two
/// solutions whose parameters differ by less than `1e-4` of that domain's sides.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UvSurfaceHandle(Extent2d);

impl SolutionObject for UvSurfaceHandle {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Surface
    }

    fn natural_uv_domain(&self) -> Option<Extent2d> {
        Some(self.0)
    }
}

/// The UV parameters (`m_vStart[0]`, `m_vStart[1]`) of solution `i`.
fn solution_uv<O: SolutionObject>(
    sols: &SolutionArray<O>,
    i: usize,
    op: &'static str,
) -> Result<Point2> {
    let s = sols
        .get(i)
        .ok_or_else(|| SolidError::invalid_input(op, "solution index out of range"))?;
    Ok(Point2::new(s.start.parameters[0], s.start.parameters[1]))
}

/// `SER(p)` at a step of the routine `op` that is the kernel's fault, for the reason `why`
/// (one of the `const`s at the end of this file): a [`BlendFailure::Defect`], status
/// `SM_ERR`; the failure's origin is the call's file and line.
#[track_caller]
fn defect(op: &'static str, why: &'static str) -> SolidError {
    SolidError::blend(op, BlendFailure::Defect { why })
}

/// `NER(p)` on a state the kernel itself just built in this routine (a traced surface,
/// a stored rail or UV curve) that is not there, for the reason `why`: a
/// [`BlendFailure::Defect`] keeping upstream's `SM_ERR_NULL_POINTER` for the goldens
/// (#15034 rule 2).
#[track_caller]
pub fn broken_link(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// `NER(p)` on a link of the caller's fillet B-rep (or of a solver or corner it names)
/// that is not there: the executive makes every such link before it runs these routines,
/// so only a fillet B-rep set up by hand through the public API lacks one
/// ([`BlendFailure::FilletSetUpInvalid`] with `part`, status `SM_ERR_NULL_POINTER`; the
/// failure is at `at`, where the site has a topology entity).
#[track_caller]
pub fn set_up(op: &'static str, part: FilletSetUp, at: Option<EntityRef>) -> SolidError {
    set_up_failure(op, part, at).into_error()
}

/// [`set_up`] as a [`Failure`], for a site that keeps another status.
#[track_caller]
pub fn set_up_failure(op: &'static str, part: FilletSetUp, at: Option<EntityRef>) -> Failure {
    let failure = Failure::new(op, BlendFailure::FilletSetUpInvalid(part));
    match at {
        Some(entity) => failure.at(entity),
        None => failure,
    }
}

/// The fillet vertex `v` has no fillet corner, which upstream dereferences
/// ([`BlendFailure::FilletVertexWithoutCorner`] at the vertex, status
/// `SM_ERR_NULL_POINTER`).
#[track_caller]
pub fn without_corner(op: &'static str, v: VertexId) -> SolidError {
    Failure::new(op, BlendFailure::FilletVertexWithoutCorner)
        .at(EntityRef::Vertex(v))
        .into_error()
}

/// The caller's fillet geometry `fillet_geom` has no rail on side `side`, which upstream
/// dereferences
/// ([`SolverFailure::FilletGeomWithoutRail`], status `SM_ERR_NULL_POINTER`).
#[track_caller]
pub fn no_rail(op: &'static str, fillet_geom: FilletGeomId, side: usize) -> SolidError {
    SolidError::blend_solver(
        op,
        SolverFailure::FilletGeomWithoutRail { fillet_geom, side },
    )
}

/// The caller's fillet geometry `g` names no fillet solver, which upstream dereferences
/// ([`SolverFailure::FilletGeomWithoutSolver`], status `SM_ERR_NULL_POINTER`).
#[track_caller]
pub fn no_solver(op: &'static str, g: FilletGeomId) -> SolidError {
    SolidError::blend_solver(
        op,
        SolverFailure::FilletGeomWithoutSolver { fillet_geom: g },
    )
}

/// The caller's fillet geometry `g` has no fillet surface, which upstream dereferences
/// ([`SolverFailure::FilletGeomWithoutSurface`], status `SM_ERR_NULL_POINTER` unless the
/// site says otherwise).
pub const fn no_surface(g: FilletGeomId) -> SolverFailure {
    SolverFailure::FilletGeomWithoutSurface { fillet_geom: g }
}

/// The caller's fillet B-rep's edge `e` has no curve, which upstream dereferences
/// ([`BlendFailure::EdgeWithoutCurve`] at the edge, status `SM_ERR_NULL_POINTER`).
#[track_caller]
pub fn edge_without_curve(op: &'static str, e: EdgeId) -> SolidError {
    Failure::new(op, BlendFailure::EdgeWithoutCurve)
        .at(EntityRef::Edge(e))
        .into_error()
}

/// The fillet vertex `vertex` across a fillet edge is not processed yet, where the
/// executive's order processes it first ([`BlendFailure::NeighbourVertexNotProcessed`],
/// status `SM_ERR`, upstream's `SER`).
#[track_caller]
pub fn not_processed(op: &'static str, vertex: VertexId) -> SolidError {
    Failure::new(op, BlendFailure::NeighbourVertexNotProcessed { vertex })
        .at(EntityRef::Vertex(vertex))
        .into_error()
}

/// The caller's body's edge use `eu` has no face, which upstream dereferences
/// ([`SolverFailure::EdgeUseWithoutFace`], status `SM_ERR_NULL_POINTER`).
#[track_caller]
pub fn eu_without_face(op: &'static str, eu: EdgeuseId) -> SolidError {
    Failure::new(op, BlendFailure::Solver(SolverFailure::EdgeUseWithoutFace))
        .at(EntityRef::Edgeuse(eu))
        .into_error()
}

/// The caller's body's face `face` without a surface, which upstream dereferences
/// ([`BlendFailure::FaceHasNoSurface`] at the face, status `SM_ERR_NULL_POINTER`; rule 9).
#[track_caller]
pub fn face_without_surface(op: &'static str, face: FaceId) -> SolidError {
    Failure::new(op, BlendFailure::FaceHasNoSurface)
        .with_status(SM_ERR_NULL_POINTER)
        .at(EntityRef::Face(face))
        .into_error()
}

/// `curve` (of fillet edge `edge`, where the step names one) is of a kind not derived
/// from a B-spline curve, where upstream casts it to `SmBSplineCurve` and dereferences
/// the result ([`BlendFailure::CurveWithoutNet`], keeping `SM_ERR_NULL_POINTER`; rule 8).
#[track_caller]
pub fn curve_without_net(op: &'static str, edge: Option<EdgeId>, curve: &Curve) -> SolidError {
    Failure::new(
        op,
        BlendFailure::CurveWithoutNet {
            edge,
            kind: curve.type_string(),
        },
    )
    .with_status(SM_ERR_NULL_POINTER)
    .into_error()
}

/// The ends of a UV trim curve drop onto its surface `start` and `end` times, in a way
/// no curve is built for ([`BlendFailure::UvCurveEndsUnresolved`], status `SM_ERR`).
#[track_caller]
fn ends_unresolved(start: usize, end: usize) -> SolidError {
    SolidError::blend(
        OP_UV,
        BlendFailure::UvCurveEndsUnresolved {
            start_solutions: start,
            end_solutions: end,
        },
    )
}

/// A surface/surface intersection at a fillet corner that gave no curve: its error
/// (`Some`) chained as the cause of [`BlendFailure::CornerSurfacesNotIntersected`], so
/// that error decides defect or refusal (rule 6), or, for an intersection that returned
/// no curve (`None`), a reviewed [`BlendFailure::Defect`] ([`CORNER_SSI_NO_CURVE`]: the
/// corners' calls never get `Ok` without a curve). Status `SM_ERR` either way, as
/// upstream's `SER`.
#[track_caller]
pub fn corner_intersection_failed(op: &'static str, error: Option<SolidError>) -> SolidError {
    match error {
        Some(e) => Failure::new(op, BlendFailure::CornerSurfacesNotIntersected)
            .caused_by(e)
            .into_error(),
        None => defect(op, CORNER_SSI_NO_CURVE),
    }
}

/// A B-spline 3D or UV curve held as a [`Curve`] (`SM_CAST_PTR(SmBSplineCurve, ..)`):
/// the B-spline (base) of the kinds derived from `SmBSplineCurve` (`SmLine`,
/// `SmEllipse`/`SmCircle`, `SmHyperbola`, `SmParabola`), `None` for the others.
pub const fn as_b_spline(c: &Curve) -> Option<&BSplineCurve> {
    match c.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Line(l) => Some(l.base()),
        CurveKind::Ellipse(e) => Some(e.base()),
        CurveKind::Hyperbola(h) => Some(h.base()),
        CurveKind::Parabola(p) => Some(p.base()),
        CurveKind::Hermite(_)
        | CurveKind::Conic(_)
        | CurveKind::Projected(_)
        | CurveKind::Iso(_)
        | CurveKind::Offset(_)
        | CurveKind::CrvInVolume(_)
        | CurveKind::CrvOnSurf(_)
        | CurveKind::TangentField(_)
        | CurveKind::Composite(_) => None,
    }
}

/// The B-spline net of a surface that is an `SmBSplineSurface` (a B-spline surface, a
/// plane, a surface of revolution, a cone, a sphere or a torus):
/// `SM_CAST_PTR(SmBSplineSurface, ..)`.
pub fn b_spline_net(s: &Surface) -> Option<&BSplineSurface> {
    match s.kind() {
        SurfaceKind::BSpline(b) => Some(b),
        SurfaceKind::Plane(p) => Some(p.base()),
        SurfaceKind::SurfOfRevolution(r) => Some(r.base()),
        SurfaceKind::SurfOfExtrusion(r) => Some(r.base()),
        SurfaceKind::Cone(c) => Some(c.rev().base()),
        SurfaceKind::Sphere(s) => Some(s.base().base()),
        SurfaceKind::Torus(t) => Some(t.base().base()),
        // (the fork's SmProceduralBlend is an SmBSplineSurface: its net)
        SurfaceKind::ProceduralBlend(pb) => Some(pb.net()),
        // (the fork's SmBallPatch is an SmBSplineSurface too: its net)
        SurfaceKind::BallPatch(pb) => Some(pb.net()),
        _ => None,
    }
}

/// `sm_SrfSrfIntersection` ([`super::p2::srf_srf_intersection`]) with fillet vertices
/// (their points) for its `SmVertex` arguments. The native B-spline casts retain
/// the actual analytic curve objects. Also used by `blend.fillet_geom_p5`.
#[allow(clippy::too_many_arguments)]
pub fn srf_srf_intersection(
    k: &Kernel,
    fb: &FilletBrep,
    start_fv: Option<VertexId>,
    end_fv: Option<VertexId>,
    dir: Option<&mut Vec3>,
    end_dir: Option<Vec3>,
    surface1: &Surface,
    surface2: &Surface,
    approx_tol: f64,
    ang_tol: f64,
    skip_two_pnts_intersection: bool,
    ref_point: Option<Point3>,
) -> Result<SrfSrfCurves> {
    srf_srf_intersection_with_context(
        k,
        fb,
        start_fv,
        end_fv,
        dir,
        end_dir,
        surface1,
        surface2,
        approx_tol,
        ang_tol,
        skip_two_pnts_intersection,
        ref_point,
        None,
    )
}

/// [`srf_srf_intersection`] with the general intersector's face-aware cache context
/// ([`super::p2::srf_srf_intersection_with_context`]). Also used by
/// `blend.fillet_geom_p5`.
#[allow(clippy::too_many_arguments)]
pub fn srf_srf_intersection_with_context(
    k: &Kernel,
    fb: &FilletBrep,
    start_fv: Option<VertexId>,
    end_fv: Option<VertexId>,
    dir: Option<&mut Vec3>,
    end_dir: Option<Vec3>,
    surface1: &Surface,
    surface2: &Surface,
    approx_tol: f64,
    ang_tol: f64,
    skip_two_pnts_intersection: bool,
    ref_point: Option<Point3>,
    context: Option<super::p2::SrfSrfContext<'_>>,
) -> Result<SrfSrfCurves> {
    let start = start_fv.map(|v| fb.vertex_point(v)).transpose()?;
    let end = end_fv.map(|v| fb.vertex_point(v)).transpose()?;
    let r = super::p2::srf_srf_intersection_with_context(
        k,
        start,
        end,
        dir,
        end_dir,
        surface1,
        surface2,
        approx_tol,
        ang_tol,
        super::p2::SrfSrfOptions {
            skip_two_pnts_intersection,
            ref_point,
            closed_by_start_direction: false,
            heading_side_only: false,
        },
        context,
    )?;
    let part = |c: Option<Curve>| c.filter(|curve| as_b_spline(curve).is_some());
    Ok(SrfSrfCurves {
        curve_3d: part(r.curve_3d),
        uv_curve1: part(r.uv_curve1),
        uv_curve2: part(r.uv_curve2),
    })
}

/// The curve lists `MakeFaceBrep` grows: 3D curves (`NULL` entries where a side edge
/// has no curve, as `JoinTwoFilletVertsByCurves` appends them), UV curves (`NULL`
/// entries for a cliff side patch) and orientations.
#[derive(Debug, Default)]
pub struct CurveLists {
    pub curves_3d: Vec<Option<Curve>>,
    pub uv_curves: Vec<Option<Curve>>,
    pub orients: Vec<OrientType>,
}

/// Native lifetime of a face marker during geometry insertion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntersectionFaceRole {
    /// Rail merge: temporarily enable editing and retain marker 777.
    Rail,
    /// Side merge: retain marker 778 without changing editing.
    Side,
}

// ---- sm_CreateUVCurve -----------------------------------------------------------------

/// The curves [`create_uv_curve`] builds: `rp3DCurve` (only when the UV curve is not
/// an iso-parametric line), `rpUVCurve1` and `rpUVCurve2` (the second seam curve).
#[derive(Debug, Clone, Default)]
pub struct UvCurves {
    /// `rp3DCurve`: the actual `SmBSplineCurve`-derived object (an `SmEllipse` from a
    /// plane cut of a cylinder, for one).
    pub curve_3d: Option<Curve>,
    /// `rpUVCurve1`: the actual `SmBSplineCurve`-derived object.
    pub uv_curve1: Option<Curve>,
    /// `rpUVCurve2`.
    pub uv_curve2: Option<BSplineCurve>,
}

/// `sm_CreateUVCurve`: the UV trim curve on `surface` running from the point of
/// `start_fv` to that of `end_fv`.
///
/// With `create_two_boundary_curves` the points are on the seam of a surface closed in
/// u: the two u-boundary iso-lines (trimmed at the cut corner when one v corner of the
/// surface is cut off) are returned. Otherwise both points are dropped onto the surface
/// (intersecting with growing tolerances, then minimising); multiple solutions on a
/// seam or a degenerate edge are sorted out, and the result is an iso line, a second
/// seam line when both points are on the seam, or, for a curve that is not an iso
/// line, the intersection of the surface with a plane through the end point.
///
/// # Errors
///
/// `SM_ERR` when the seam surface is not closed, a cut corner is not found, a point
/// does not drop or multiple solutions cannot be sorted out; `SM_ERR_NULL_POINTER` for
/// a surface that is not an `SmBSplineSurface` in the plane branch; those of the
/// evaluations, solves and line creations; [`SolidError::Unported`] from the plane
/// branch's `sm_SrfSrfIntersection` ([`super::p2::srf_srf_intersection`]).
pub fn create_uv_curve(
    k: &Kernel,
    fb: &FilletBrep,
    start_fv: VertexId,
    end_fv: VertexId,
    create_two_boundary_curves: bool,
    surface: &Surface,
    approx_tol: f64,
) -> Result<UvCurves> {
    create_uv_curve_on_face(
        k,
        fb,
        start_fv,
        end_fv,
        create_two_boundary_curves,
        surface,
        approx_tol,
        None,
    )
}

/// [`create_uv_curve`] of `surface` standing for the surface of face `f` of `b`
/// (`on_face`): the point drops' fast-drop trim test classifies on the face
/// (`pFace->PointClassify` in `GlobalPointSolve`), making the face's trimmed surface
/// cache when it has none, as upstream's face-owned surface does
/// (`crate::intersect::point_class::live_face_fast_drop_test`). With `None` the
/// drops run as [`create_uv_curve`]'s.
///
/// # Errors
///
/// As [`create_uv_curve`], and those of the face classification.
#[allow(clippy::too_many_lines, clippy::too_many_arguments)] // one upstream routine
pub fn create_uv_curve_on_face(
    k: &Kernel,
    fb: &FilletBrep,
    start_fv: VertexId,
    end_fv: VertexId,
    create_two_boundary_curves: bool,
    surface: &Surface,
    approx_tol: f64,
    mut on_face: Option<(&mut Brep, FaceId)>,
) -> Result<UvCurves> {
    // init output
    let mut out = UvCurves::default();

    // locals
    let start_pnt = fb.vertex_point(start_fv)?;
    let end_pnt = fb.vertex_point(end_fv)?;
    let uv_domain = surface.natural_uv_domain_with_nurb(k)?;

    // when asked - create 2 UVTrimCurves running along surface seam
    if create_two_boundary_curves {
        // First double-check that the surface is indeed closed.
        let mut uv00 = uv_domain.min();
        let mut uv11 = uv_domain.max();
        let mut uv01 = Point2::new(uv00.x, uv11.y);
        let mut uv10 = Point2::new(uv11.x, uv00.y);

        // evaluate Vmin corners
        let srf_pt00 = surface.evaluate_point(k, uv00)?;
        let srf_pt10 = surface.evaluate_point(k, uv10)?;
        if srf_pt00.distance(srf_pt10) > approx_tol {
            return Err(SolidError::blend(OP_UV, BlendFailure::SeamSurfaceNotClosed));
        }

        // evaluate Vmax corners
        let srf_pt01 = surface.evaluate_point(k, uv01)?;
        let srf_pt11 = surface.evaluate_point(k, uv11)?;
        if srf_pt01.distance(srf_pt11) > approx_tol {
            return Err(SolidError::blend(OP_UV, BlendFailure::SeamSurfaceNotClosed));
        }

        // Now check which v-direction is indicated by Start & End verts
        let mut which_corner_cut: i32 = 0; // -1 for vMin, +1 for vMax
        let mut direction: i32 = if start_pnt.distance(srf_pt00) < approx_tol {
            1
        } else if end_pnt.distance(srf_pt00) < approx_tol {
            -1
        } else {
            0
        };

        if direction == 0 {
            // Perhaps the SMin corner has been cut off.  Check SMax corner.
            direction = if end_pnt.distance(srf_pt01) < approx_tol {
                1
            } else if start_pnt.distance(srf_pt01) < approx_tol {
                -1
            } else {
                0
            };

            // Not currently handling it if both corners are cut off.
            if direction == 0 {
                return Err(SolidError::blend(OP_UV, BlendFailure::SeamCornersBothCut));
            }

            which_corner_cut = -1;
        } else {
            // the low-v corner is not cut off: is the high-v corner ok?
            which_corner_cut = if (direction > 0 && end_pnt.distance(srf_pt01) > approx_tol)
                || (direction < 0 && start_pnt.distance(srf_pt01) > approx_tol)
            {
                1
            } else {
                which_corner_cut
            };
        }

        // the rib is circular and less than 180 degrees: the midpoint converges
        let guess_param = 0.5;

        // when a corner has been cut - find the param value that trims the isoCurve to
        // the cut corner
        if which_corner_cut != 0 {
            let pt_to_drop = if which_corner_cut * direction > 0 {
                end_pnt
            } else {
                start_pnt
            };

            // Extract the full-length constant start-u isoParameter rib curve.
            let rib_iso_curve = surface
                .create_iso_parametric_curve(k, SurfParamType::U, uv00.x, approx_tol, None, false)?
                .curve;

            // Drop sPtToDrop to full curve to find trim param value for cut corner
            let dropped = rib_iso_curve.drop_point(
                k,
                &rib_iso_curve.natural_interval(),
                pt_to_drop,
                None,
                approx_tol,
                Some(guess_param),
                SolverOperation::Minimize,
            )?;
            if !dropped.success {
                return Err(SolidError::blend(
                    OP_UV,
                    BlendFailure::SeamCutOffRib {
                        tolerance: approx_tol,
                    },
                ));
            }
            let drop_param = dropped.parameter;

            // trim the UVTrimCurve on the seam side of the surface which has been cut
            if which_corner_cut < 0 {
                uv00 = Point2::new(uv00.x, drop_param);
                uv10 = Point2::new(uv10.x, drop_param);
            } else {
                uv01 = Point2::new(uv01.x, drop_param);
                uv11 = Point2::new(uv11.x, drop_param);
            }
        }

        // set up the desired IsoParameter intervals
        let (start_uv0, end_uv0, start_uv1, end_uv1) = if direction > 0 {
            // run constant u IsoCurve from Surface v Min to Max
            (uv00, uv01, uv10, uv11)
        } else {
            // run constant u IsoCurve from Surface v Max to Min
            (uv01, uv00, uv11, uv10)
        };

        // make Surface constant uMin isoParam curve
        out.uv_curve1 = Some(Curve::from(BSplineCurve::create_line_segment(
            2,
            p3(start_uv0),
            p3(end_uv0),
        )?));

        // make Surface constant uMax isoParam curve
        out.uv_curve2 = Some(BSplineCurve::create_line_segment(
            2,
            p3(start_uv1),
            p3(end_uv1),
        )?);

        // all done
        return Ok(out);
    }

    // arrive here when desired UVTrimCurve is not known to sit on a Seam

    // Compute dropping tolerance - start with a tight tolerance and relax that as needed
    let bbox = surface
        .calculate_bounding_box(k, &uv_domain, [true, false, false], true)?
        .normal_box
        .ok_or_else(|| broken_link(OP_UV, UV_NO_BOX))?;
    let mut dropping_tol = 1.0e-9 * bbox.size().max_dimension();

    // Param tolerance
    let param_tol = (uv_domain.size().max_dimension() + 1.0) * EFF_ZERO;

    // the solutions name pSurface (SmFilletGeom.cpp:4461-4504), see UvSurfaceHandle
    let handle = UvSurfaceHandle(surface.natural_uv_domain_with_nurb(k)?);
    let mut solve = |pnt: Point3, op: SolverOperation, tol: f64, req: SolutionRequested| {
        if let Some((b, f)) = on_face.as_mut() {
            let f = *f;
            let mut test_on: Option<bool> = None;
            let mut classify = |k: &Kernel, uv: Point2, src_tol: f64| -> Result<bool> {
                crate::intersect::point_class::live_face_fast_drop_test(
                    k,
                    b,
                    f,
                    &mut test_on,
                    uv,
                    src_tol,
                )
            };
            surface.global_point_solve_face_tested(
                k,
                Some(handle),
                &uv_domain,
                op,
                pnt,
                zone_tol3d(k, tol),
                None,
                req,
                Some(&mut classify),
            )
        } else {
            surface.global_point_solve(
                k,
                Some(handle),
                &uv_domain,
                op,
                pnt,
                zone_tol3d(k, tol),
                None,
                req,
            )
        }
    };

    // try increasing tolerance sized drops of Start/End Pts to surface
    let mut solutions1: SolutionArray<UvSurfaceHandle> = SolutionArray::new();
    let mut solutions2: SolutionArray<UvSurfaceHandle> = SolutionArray::new();
    let mut num_solutions1 = 0usize;
    let mut num_solutions2 = 0usize;
    for _ in 0..7 {
        // Drop the start point
        if num_solutions1 == 0 {
            solutions1 = solve(
                start_pnt,
                SolverOperation::Intersect,
                dropping_tol,
                SolutionRequested::All,
            )?;
        }

        // Drop the end point
        if num_solutions2 == 0 {
            solutions2 = solve(
                end_pnt,
                SolverOperation::Intersect,
                dropping_tol,
                SolutionRequested::All,
            )?;
        }

        // increase the drop tolerance
        dropping_tol *= 10.0;

        // quit iterating once both points drop to surface
        num_solutions1 = solutions1.len();
        num_solutions2 = solutions2.len();
        if num_solutions1 > 0 && num_solutions2 > 0 {
            break;
        }
    }

    // when DropPoint Intersection failed - try DropPoint Minimize
    if num_solutions1 == 0 {
        solutions1 = solve(
            start_pnt,
            SolverOperation::Minimize,
            approx_tol,
            SolutionRequested::Single,
        )?;
        num_solutions1 = solutions1.len();
    }
    if num_solutions2 == 0 {
        solutions2 = solve(
            end_pnt,
            SolverOperation::Minimize,
            approx_tol,
            SolutionRequested::Single,
        )?;
        num_solutions2 = solutions2.len();
    }

    // failure case: start or end pt failed to drop to surface
    if num_solutions1 == 0 || num_solutions2 == 0 {
        return Err(SolidError::blend(
            OP_UV,
            BlendFailure::UvCurveEndOffSurface {
                start: num_solutions1 == 0,
                end: num_solutions2 == 0,
                tolerance: approx_tol,
            },
        ));
    }

    // Discard solutions within dParamTol of the first one
    let dedupe = |sols: &mut SolutionArray<UvSurfaceHandle>, n: usize| -> Result<usize> {
        if n > 1 {
            let uv1 = solution_uv(sols, 0, OP_UV)?;
            for ii in (1..n).rev() {
                let uv2 = solution_uv(sols, ii, OP_UV)?;
                let param_dist = uv1.distance(uv2);
                if param_dist < param_tol {
                    sols.remove_at(ii, 1);
                }
            }
            return Ok(sols.len());
        }
        Ok(n)
    };
    num_solutions1 = dedupe(&mut solutions1, num_solutions1)?;
    num_solutions2 = dedupe(&mut solutions2, num_solutions2)?;

    // Sort out dual(or multi-) solution cases
    let mut start_uv = solution_uv(&solutions1, 0, OP_UV)?;
    let mut end_uv = solution_uv(&solutions2, 0, OP_UV)?;
    let mut start_uv1 = Point2::UNDEF;
    let mut end_uv1 = Point2::UNDEF;

    // when start point still dropped to surface multiple times
    if num_solutions1 > 1 {
        start_uv1 = solution_uv(&solutions1, 1, OP_UV)?;
        if num_solutions1 == 2 && num_solutions2 == 1 {
            // Start point is on seam but end point is not: take the solution closest
            // to sEndUV
            let dist_to_end = start_uv.distance(end_uv);
            let dist_to_end1 = start_uv1.distance(end_uv);
            if dist_to_end1 < dist_to_end {
                start_uv = start_uv1;
            }
            num_solutions1 = 1;
        }
    }

    // when end point still dropped to surface multiple times
    if num_solutions2 > 1 {
        end_uv1 = solution_uv(&solutions2, 1, OP_UV)?;
        if num_solutions2 == 2 && num_solutions1 == 1 {
            // Could be seam or degenerate cases: take the solution closest to sStartUV
            let dist_to_start = end_uv.distance(start_uv);
            let dist_to_start1 = end_uv1.distance(start_uv);
            if dist_to_start1 < dist_to_start {
                end_uv = end_uv1;
            }
            num_solutions2 = 1;
        }
    }

    // At a pole (#2403), every value of the collapsed side's free parameter
    // names one point. A drop can return one or two of those names. Resolve
    // the two-solution case first so either count gives the iso-curve through
    // the other end. Joining two arbitrary names can wind away from the
    // shared section even though both endpoints are correct.
    if num_solutions1 == 1 && num_solutions2 == 1 {
        let on_side1 = degenerate_side_at(k, surface, &uv_domain, start_uv, start_pnt, approx_tol)?;
        let on_side2 = degenerate_side_at(k, surface, &uv_domain, end_uv, end_pnt, approx_tol)?;
        match (on_side1, on_side2) {
            (Some(side), None) => start_uv = side.through(end_uv),
            (None, Some(side)) => end_uv = side.through(start_uv),
            _ => {}
        }
    }

    // remember when Start and End Pts both dropped to a seam
    let make_two_curves = num_solutions1 >= 2 && num_solutions2 >= 2;

    // when start point still dropped to surface multiple times
    if num_solutions1 > 2 {
        if num_solutions2 > 2 {
            // Should not happen!!
            return Err(ends_unresolved(num_solutions1, num_solutions2));
        }

        // Start point lies on degenerate edge
        if (start_uv.x - start_uv1.x).abs() < param_tol {
            start_uv.y = end_uv.y;
            if num_solutions2 == 2 {
                start_uv1.y = end_uv1.y;
            }
        } else if (start_uv.y - start_uv1.y).abs() < param_tol {
            start_uv.x = end_uv.x;
            if num_solutions2 == 2 {
                start_uv1.x = end_uv1.x;
            }
        } else {
            return Err(ends_unresolved(num_solutions1, num_solutions2));
        }
    }

    // when end point still dropped to surface multiple times
    if num_solutions2 > 2 {
        // End point lies on degenerate edge
        if (end_uv.x - end_uv1.x).abs() < param_tol {
            end_uv.y = start_uv.y;
            if num_solutions1 == 2 {
                end_uv1.y = start_uv1.y;
            }
        } else if (end_uv.y - end_uv1.y).abs() < param_tol {
            end_uv.x = start_uv.x;
            if num_solutions1 == 2 {
                end_uv1.x = start_uv1.x;
            }
        } else {
            return Err(ends_unresolved(num_solutions1, num_solutions2));
        }
    }

    // when needed - Make the second UVcurve
    if make_two_curves {
        let start_uv1 = cleanup_noise(start_uv1);
        let end_uv1 = cleanup_noise(end_uv1);
        out.uv_curve2 = Some(BSplineCurve::create_line_segment(
            2,
            p3(start_uv1),
            p3(end_uv1),
        )?);
    }

    // Now, make the first curve
    let start_uv = cleanup_noise(start_uv);
    let end_uv = cleanup_noise(end_uv);

    // when curve is not an iso-curve, intersect the surface with a plane
    let domain_size = uv_domain.size();
    if (start_uv.x - end_uv.x).abs() > 0.01 * domain_size.x
        && (start_uv.y - end_uv.y).abs() > 0.01 * domain_size.y
    {
        // SM_CAST_PTR(SmBSplineSurface, pSurface): upstream dereferences the result
        if b_spline_net(surface).is_none() {
            let face = on_face.as_ref().map(|(_, f)| *f);
            let failure = Failure::new(
                OP_UV,
                BlendFailure::UvCurveSurfaceNotBSpline {
                    face,
                    kind: surface.type_string(),
                },
            );
            return Err(match face {
                Some(face) => failure.at(EntityRef::Face(face)),
                None => failure,
            }
            .into_error());
        }

        // StartPt to EndPt 3d unit-vector
        let mut dir = (end_pnt - start_pnt).unitize()?;

        // pick a likely ZAxis: the cone's axis, else a fillet vertex use's curve
        // derivative
        let mut z_axis = Vec3::new(0.0, 0.0, 0.0);
        if let SurfaceKind::Cone(cone) = surface.kind() {
            // SmCone_TYPE (an SmCylinder too): the cone's axis
            z_axis = cone.rev().position().z_axis();
        } else {
            // pick a likely ZAxis from the Start/EndFV->GetTsectPnt().CrvDeriv() values
            // find a fillet vertexuse to target
            let mut vu = None;
            let geoms = fb.vertex_fillet_geoms(start_fv)?;
            if geoms.len() == 1 {
                vu = fb.vu_at_rail_end(start_fv, geoms.first().copied(), None, None)?;
            } else {
                let geoms = fb.vertex_fillet_geoms(end_fv)?;
                if geoms.len() == 1 {
                    vu = fb.vu_at_rail_end(end_fv, geoms.first().copied(), None, None)?;
                }
            }
            // when a vertexuse was found
            if let Some(vu) = vu {
                z_axis = fb.fillet_vertexuse(vu)?.tsect_pnt().crv_deriv();
            }
        }

        // when ZAxis was set
        if z_axis.length() > EFF_ZERO_SQRT {
            // build plane with planeNormal perp to sDir in [sZAxis sDir] plane
            let view_vec = z_axis.cross(dir);
            let plane_normal = view_vec.cross(dir).unitize()?;
            let mut plane = Plane::from_normal(end_pnt, plane_normal);
            plane.make_nurb()?;
            let plane = Surface::from(plane);

            // surface intersection initial tol
            let mut ssi_tol = crate::geom::tol::approx_tol3d(k, approx_tol / 100.0);

            // iter a sequence of SrfSrfIntersections with increasing tolerance
            for _ in 0..4 {
                match srf_srf_intersection(
                    k,
                    fb,
                    Some(start_fv),
                    Some(end_fv),
                    Some(&mut dir),
                    None,
                    surface,
                    &plane,
                    ssi_tol,
                    30.0 * PI / 180.0,
                    false,
                    None,
                ) {
                    Ok(r) => {
                        // when Srf/Srf worked - don't need 2nd UVcurve
                        // (the out-params are `SmBSplineCurve *&`: the derived objects
                        // themselves, not copies of their B-spline bases)
                        out.curve_3d = r.curve_3d.filter(|c| as_b_spline(c).is_some());
                        out.uv_curve1 = r.uv_curve1.filter(|c| as_b_spline(c).is_some());
                        return Ok(out);
                    }
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Err(_) => {}
                }

                // try Srf/Srf xsect again with larger tolerance
                ssi_tol = crate::geom::tol::tol_mul(ssi_tol, 10.0);
            }
        }
    }

    // Otherwise, make an iso-curve
    out.uv_curve1 = Some(Curve::from(BSplineCurve::create_line_segment(
        2,
        p3(start_uv),
        p3(end_uv),
    )?));

    // all done
    Ok(out)
}

/// A degenerate side of a surface's domain: its constant parameter and value.
#[derive(Clone, Copy)]
struct DegenerateSide {
    iso: SurfParamType,
    value: f64,
}

impl DegenerateSide {
    /// The point of the side on the iso-curve through `other` (the side's free
    /// parameter is `other`'s).
    const fn through(self, other: Point2) -> Point2 {
        match self.iso {
            SurfParamType::U => Point2::new(self.value, other.y),
            _ => Point2::new(other.x, self.value),
        }
    }
}

/// Not in the fork (#2403): the side of `uv_domain` a drop of `point` at `uv` lies
/// on when that side is degenerate, one point (`IsDegenerate` of its iso-curve at
/// `SM_EFF_ZERO`, as `CreateNaturalUVTrimCurves` culls such sides): the side's point
/// under `uv` is `point` to `tol`. `None` off every degenerate side.
fn degenerate_side_at(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    uv: Point2,
    point: Point3,
    tol: f64,
) -> Result<Option<DegenerateSide>> {
    let (lo, hi) = (uv_domain.min(), uv_domain.max());
    for (iso, value) in [
        (SurfParamType::U, lo.x),
        (SurfParamType::U, hi.x),
        (SurfParamType::V, lo.y),
        (SurfParamType::V, hi.y),
    ] {
        let side = DegenerateSide { iso, value };
        if surface.evaluate_point(k, side.through(uv))?.distance(point) > tol {
            continue;
        }
        let curve = surface
            .create_iso_parametric_curve(k, iso, value, 0.0, Some(uv_domain), false)?
            .curve;
        if curve.is_degenerate(k, EFF_ZERO, None)? {
            return Ok(Some(side));
        }
    }
    Ok(None)
}

// ---- vertex calculators -----------------------------------------------------------------

/// Which end of the 3D intersection curve `curve` the reference point is nearer to, and
/// the end points (`EvaluatePoint` at the natural interval's ends).
pub fn curve_ends(k: &Kernel, curve: &Curve) -> Result<(Extent1d, Point3, Point3)> {
    let ivl = curve.natural_interval();
    let pnt1 = curve.evaluate_point(k, ivl.min())?;
    let pnt2 = curve.evaluate_point(k, ivl.max())?;
    Ok((ivl, pnt1, pnt2))
}

impl FilletBrep {
    /// The fillet geometry of edge use `eu` and its solver's id (`missing` names the link when `eu` spans no fillet geometry: a
    /// cross-section's or another fillet edge's).
    #[track_caller]
    pub fn eu_geom_solver(
        &self,
        eu: EdgeuseId,
        op: &'static str,
        missing: FilletSetUp,
    ) -> Result<(FilletGeomId, FilletSolverId)> {
        let Some(g) = self.fillet_edgeuse(eu)?.fillet_geom() else {
            return Err(set_up(op, missing, Some(EntityRef::Edgeuse(eu))));
        };
        let Some(sid) = self.geom(g)?.fillet_solver() else {
            return Err(no_solver(op, g));
        };
        Ok((g, sid))
    }

    /// The primary edge use of `e` and its mate.
    #[track_caller]
    pub fn prim_and_mate(&self, e: EdgeId, op: &'static str) -> Result<(EdgeuseId, EdgeuseId)> {
        match self.prim_and_opt_mate(e, op)? {
            (prim, Some(mate)) => Ok((prim, mate)),
            (_, None) => Err(set_up(
                op,
                FilletSetUp::PrimaryEdgeUseMate,
                Some(EntityRef::Edge(e)),
            )),
        }
    }

    /// The primary edge use of `e` and its mate, if any (`pPrimEU->GetMate()`, which
    /// upstream fetches early but dereferences only where it is used).
    #[track_caller]
    pub fn prim_and_opt_mate(
        &self,
        e: EdgeId,
        op: &'static str,
    ) -> Result<(EdgeuseId, Option<EdgeuseId>)> {
        let Some(prim) = primary_edgeuse(self.brep(), e)? else {
            return Err(set_up(
                op,
                FilletSetUp::PrimaryEdgeUse,
                Some(EntityRef::Edge(e)),
            ));
        };
        Ok((prim, eu1::mate(self.brep(), prim)?))
    }

    /// The primary edge use of fillet edge `e` (`GetPrimaryEdgeuse()`, dereferenced).
    #[track_caller]
    pub fn primary_of(&self, e: EdgeId, op: &'static str) -> Result<EdgeuseId> {
        primary_edgeuse(self.brep(), e)?
            .ok_or_else(|| set_up(op, FilletSetUp::PrimaryEdgeUse, Some(EntityRef::Edge(e))))
    }

    /// Stores a new intersection curve on fillet edge `e` (`SetCurve(curve, TRUE)`,
    /// `SetOwner`, `SetInterval(ivl)`) and its UV curves on the primary edge use and
    /// its mate (`SetUVCurve`).
    #[allow(clippy::too_many_arguments)]
    pub fn set_edge_curves(
        &mut self,
        e: EdgeId,
        prim: EdgeuseId,
        mate: EdgeuseId,
        curve: Curve,
        ivl: &Extent1d,
        uv_curve1: Option<Curve>,
        uv_curve2: Option<Curve>,
    ) -> Result<()> {
        set_edge_curve(self.brep_mut(), e, Some(curve))?;
        edge::set_interval(self.brep_mut(), e, ivl)?;
        self.set_edgeuse_uv_curve(prim, uv_curve1, true, true)?;
        self.set_edgeuse_uv_curve(mate, uv_curve2, true, true)?;
        Ok(())
    }

    /// The end rib at the rail end `v` of an End, the rib's fillet geometry and the traced rail
    /// that ends at `v`; `None` before the blend is traced (no fillet surface or rail curve
    /// yet).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without end rib, rail, primary edge use or fillet geometry.
    pub fn rail_to_end_rib(
        &self,
        v: VertexId,
    ) -> Result<Option<(EdgeId, FilletGeomId, Curve)>> {
        const OP: &str = OP_RAIL_END;
        let mut rib = None;
        let mut rail = None;
        for e in vertex::edges(self.brep(), v, None)? {
            let edge_type = self.fillet_edge(e)?.fillet_edge_type();
            if edge_type == FilletEdgeType::FilletXSideFace && rib.is_none() {
                rib = Some(e);
            } else if edge_type == FilletEdgeType::Rail && rail.is_none() {
                rail = Some(e);
            }
        }
        let rib =
            rib.ok_or_else(|| set_up(OP, FilletSetUp::VertexEndRib, Some(EntityRef::Vertex(v))))?;
        let rail =
            rail.ok_or_else(|| set_up(OP, FilletSetUp::VertexRail, Some(EntityRef::Vertex(v))))?;
        let rib_eu = primary_edgeuse(self.brep(), rib)?
            .ok_or_else(|| set_up(OP, FilletSetUp::PrimaryEdgeUse, Some(EntityRef::Edge(rib))))?;
        let fillet_geom = self.fillet_edgeuse(rib_eu)?.fillet_geom().ok_or_else(|| {
            set_up(
                OP,
                FilletSetUp::EdgeUseGeom,
                Some(EntityRef::Edgeuse(rib_eu)),
            )
        })?;
        if !self.geom(fillet_geom)?.has_fillet_surface() {
            return Ok(None);
        }
        Ok(edge::curve(self.brep(), rail)?
            .cloned()
            .map(|curve| (rib, fillet_geom, curve)))
    }

    // ---- SmFilletGeom ----------------------------------------------------------------

    /// `SmFilletGeom::GetRailIndexOfVertex`: the index of the rail of geometry `g`
    /// with a rail vertex use on `fvtx` (via `GetRailIndexOfVertexuse`).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for a `None` vertex or a missing rail vertex use (upstream
    /// dereferences it); `SM_ERR` from `GetRailIndexOfVertexuse` when no rail end
    /// matches.
    pub fn rail_index_of_vertex(&self, g: FilletGeomId, fvtx: Option<VertexId>) -> Result<usize> {
        let fvtx =
            fvtx.ok_or_else(|| SolidError::blend(OP_RAIL_IDX, BlendFailure::NoVertexGiven))?;

        // Find the FilletVertexuse of this FilletVertex
        let mut fvu_to_use = None;
        'outer: for i in 0..2 {
            for j in 0..2 {
                let fvu_tmp = self
                    .rail_vertexuse(g, i, j)?
                    .ok_or_else(|| set_up(OP_RAIL_IDX, FilletSetUp::RailEndVertexUse, None))?;
                if self.brep().vertexuse(fvu_tmp)?.vertex == Some(fvtx) {
                    fvu_to_use = Some(fvu_tmp);
                    break 'outer;
                }
            }
        }

        self.rail_index_of_vertexuse(g, fvu_to_use)
    }

    /// The rails and their UV curves already end at the processed vertices.
    /// A rail can snap to a knot independently of its mate. Bound the surface
    /// by both finished intervals without trimming one rail to the other's end.
    pub fn trim_crossed_surface(&mut self, k: &Kernel, g: FilletGeomId) -> Result<()> {
        let span = |side| -> Result<Extent1d> {
            let rail = self
                .geom(g)?
                .rail(side)
                .ok_or_else(|| no_rail(OP_FACE, g, side))?;
            let curve = self
                .brep()
                .edge(rail)?
                .curve
                .as_ref()
                .ok_or_else(|| edge_without_curve(OP_FACE, rail))?;
            Ok(curve.natural_interval())
        };
        let (left, right) = (span(0)?, span(1)?);
        let surface = self
            .geom_mut(g)?
            .fillet_surface_mut(None)?
            .ok_or_else(|| SolidError::blend_solver(OP_FACE, no_surface(g)))?;
        let mut domain = surface.natural_uv_domain_with_nurb(k)?;
        // Both rails must still share a span on this surface.
        let u = domain.u_interval();
        let left = u.intersect(&left)?;
        let right = u.intersect(&right)?;
        left.intersect(&right)?;
        let u = left.union(&right);
        domain.set_u_interval(&u);
        surface.trim_with_domain(k, &mut domain)
    }

    /// `JoinVertsByCapping` between two UV curves of the loop being built (upstream
    /// dereferences a `NULL` curve), appending the caps to `caps`.
    pub fn cap_gap(
        k: &Kernel,
        approx_tol_3d: f64,
        fillet_surface: &Surface,
        ends: [(Option<&Option<Curve>>, OrientType); 2],
        caps: &mut CurveLists,
    ) -> Result<()> {
        let [(c1, o1), (c2, o2)] = ends;
        let c1 = c1
            .and_then(Option::as_ref)
            .ok_or_else(|| set_up(OP_FACE, FilletSetUp::BoundaryUvCurve, None))?;
        let c2 = c2
            .and_then(Option::as_ref)
            .ok_or_else(|| set_up(OP_FACE, FilletSetUp::BoundaryUvCurve, None))?;
        let mut curves_3d = Vec::new();
        let mut uv_curves = Vec::new();
        let mut orients = Vec::new();
        join_verts_by_capping(
            k,
            approx_tol_3d,
            fillet_surface,
            c1,
            o1,
            c2,
            o2,
            &mut curves_3d,
            &mut uv_curves,
            &mut orients,
        )?;
        caps.curves_3d.extend(curves_3d.into_iter().map(Some));
        caps.uv_curves.extend(uv_curves.into_iter().map(Some));
        caps.orients.append(&mut orients);
        Ok(())
    }

    /// One pass of `CalcBlendingGeom`'s rail loop: rail `i` of geometry `g` is
    /// recomputed (`CalcBlendingRail`), resampled at ten arc-length steps in its mate's UV
    /// curve and lifted again onto its face; returns the rail (`pRail1`/`pRail2`).
    pub fn resample_blending_rail(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        i: usize,
        approx_tol_3d: f64,
        target: &mut Brep,
    ) -> Result<EdgeId> {
        let rail = self
            .geom(g)?
            .rail(i)
            .ok_or_else(|| no_rail(OP_BLEND, g, i))?;
        if self.fillet_edge(rail)?.fillet_edge_type() != FilletEdgeType::BlendingRail {
            return Err(
                Failure::new(OP_BLEND, BlendFailure::RailNotBlending { rail })
                    .at(EntityRef::Edge(rail))
                    .into_error(),
            );
        }
        self.calc_blending_rail(k, rail, target)?;
        let rail_curve = self
            .brep()
            .edge(rail)?
            .curve
            .clone()
            .ok_or_else(|| broken_link(OP_BLEND, BLEND_RAIL_NO_CURVE))?;
        as_b_spline(&rail_curve)
            .ok_or_else(|| curve_without_net(OP_BLEND, Some(rail), &rail_curve))?;
        let (_, mate) = self.prim_and_mate(rail, OP_BLEND)?;
        let uv_curve = eu1::uv_trim_curve(self.brep(), mate)?
            .0
            .cloned()
            .ok_or_else(|| broken_link(OP_BLEND, BLEND_RAIL_NO_UV))?;
        let face = self.fillet_edge(rail)?.original_face().ok_or_else(|| {
            set_up(
                OP_BLEND,
                FilletSetUp::OriginalFace,
                Some(EntityRef::Edge(rail)),
            )
        })?;
        // the face's own surface (evaluated as a copy: the lift's trimmed surface
        // cache is made on `target` through the face, as upstream's GetFace())
        let base_surf = &target
            .face(face)?
            .surface
            .as_ref()
            .ok_or_else(|| face_without_surface(OP_BLEND, face))?
            .clone_for_evaluation()?;
        let ivl = rail_curve.natural_interval();
        let accuracy = approx_tol_3d / 10.0;
        let crv_len = rail_curve.length(k, &ivl, accuracy)?;

        // Step along this rail curve, at points evenly spaced in arc length.
        let total_samples = 10u32;
        let step = crv_len / f64::from(total_samples);
        let mut start_param = ivl.min();
        let mut uv_points = vec![uv_curve.evaluate_point(k, start_param)?];
        for _ in 1..total_samples {
            // Find param on curve at arc length dStep from previous point.
            let end_param = rail_curve
                .find_parameter_at_arc_length(k, start_param, step)?
                .end_param;
            start_param = end_param;

            // Find uv from the corresponding uv curve.
            uv_points.push(uv_curve.evaluate_point(k, start_param)?);
        }

        // Get the final point.
        uv_points.push(uv_curve.evaluate_point(k, ivl.max())?);

        // pRail->SetCurve(NULL, TRUE): deletes the curve and the UV trim curves
        set_edge_curve(self.brep_mut(), rail, None)?;
        let new_uv_curve = BSplineCurve::create_interpolating_curve(
            ParamMethod::ChordLength,
            2,
            2,
            &uv_points,
            &[],
            None,
            true,
        )?;

        // Lift it to 3D
        let uv_domain = base_surf.natural_uv_domain_with_nurb(k)?;
        let face_tol = crate::topology::face::p2::tolerance(target, face)?;
        let lifted = base_surf.lift_curve(
            k,
            &uv_domain,
            &Curve::from(new_uv_curve.clone()),
            &ivl,
            crate::geom::tol::approx_tol3d(k, face_tol),
            false,
        )?;
        let crv_ivl = lifted.curve.natural_interval();
        set_edge_curve(self.brep_mut(), rail, Some(lifted.curve))?;
        edge::set_interval(self.brep_mut(), rail, &crv_ivl)?;
        self.set_edgeuse_uv_curve(mate, Some(Curve::from(new_uv_curve)), true, true)?;
        Ok(rail)
    }
}

// ---- the reasons of the defects (#15034) -------------------------------------------------
//
// Each names the step that failed and why that is the kernel's fault: the state named is
// what the routine itself (or a kernel routine it just called) built or checked, so no
// set-up of the caller's reaches it. A link of the caller's fillet B-rep that is missing is
// not a defect but [`BlendFailure::FilletSetUpInvalid`] (or another caller cause).

/// `sm_CreateUVCurve`'s dropping tolerance.
const UV_NO_BOX: &str = "the surface's bounding box came back without its box, though the \
    box was asked for and the bounding box routine makes every box asked for";
/// `CalcFilletInt2Fillets`'s reversal of the intersection's UV curves.
pub const SSI_NO_UV_CURVE: &str = "the intersection of the corner's fillet surfaces returned its \
    curve without a UV curve, which the reversal reverses with it, though the intersection \
    returns a curve only with both UV curves: the corners ask for no closure, so a UV curve \
    the intersector leaves out is made by dropping the curve, and a drop that makes none \
    fails the intersection; the curves it keeps and drops are B-spline kinds, which the \
    corner keeps";
/// The corners' intersections of two surfaces (`CalcFilletIntNx2Fillets`,
/// `CalcFilletInt2Fillets`, `CalcRailIntExtendedEdgeuse`) that returned no curve.
const CORNER_SSI_NO_CURVE: &str = "the intersection of the corner's surfaces returned no \
    curve, though it returns its curve on every success: the corners' calls pass no end \
    point (so the plane-curve path is not taken) and either no start point or the two-point \
    search skipped (so the two-point path is not taken), and the general path fails rather \
    than return a curve of a kind that is not a B-spline, the kinds the corner keeps";
/// `CalcFilletInt2Fillets`'s curve, stored above.
pub const INT2_CURVE_UNSET: &str = "the fillet/fillet edge's intersection curve, stored on it \
    above, is not there";
/// A geometry's fillet surface, found above.
pub const GEOM_SURFACE_GONE: &str = "the fillet geometry's surface, found above, is not there";
/// `CalcBlendingGeom`'s rail curve, after `CalcBlendingRail`.
pub const BLEND_RAIL_NO_CURVE: &str = "the blending rail has no curve, though CalcBlendingRail \
    makes it (and the resampling above stores it again)";
/// `CalcBlendingGeom`'s UV curve on the rail's face.
const BLEND_RAIL_NO_UV: &str = "the blending rail's mate has no UV trim curve on its face, \
    though CalcBlendingRail makes the rail with it";
/// `CreateCornerBlend`'s result.
pub const CORNER_BLEND_EMPTY: &str = "the corner blend returned no surface and no error, though \
    it makes a surface or fails";
