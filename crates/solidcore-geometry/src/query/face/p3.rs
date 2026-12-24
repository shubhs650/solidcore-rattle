// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p3` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use std::collections::{BTreeMap, BTreeSet};

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{euclidian_step_off, CurveKind, StepOff};
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::point_set::PointContainment;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::OperandObject;
use crate::geom::tol::{is_degenerate_vec3, scaled_zero2, xsect_tol_3d_from_zones, zone_tol3d};
use crate::geom::vector2d::Vec2;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max2, min3, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::BSplineSurfaceForm;
use crate::nurbs::b_spline_surface::BoundingBoxRequest;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::gamma;
use crate::query::brep::LazyBrep;
use crate::query::curve_surface_gap::NetSurface;
use crate::query::edge as qe;
use crate::query::face::p2::face_vertices;
use crate::query::face::p2::point_classify;
use crate::query::face::p2::point_classify_prepared;
use crate::query::face::p2::PointClassifyOptions;
use crate::query::r#loop::contains_uv_point;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::SurfaceEval;
use crate::surface::surface::p4::global_point_solve_starts;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::{approx_derivative_lengths, drop_vectors_at};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_point_solve::p1::SurfPtGlobalSolver;
use crate::surface::volume::Volume;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::topology_traverser::face_edges;
use crate::topology::{edge as topo_edge, loopuse, vertexuse};
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId};
pub const OP_SECTOR: &str = "query::face::p3::sector_classify_curve_on";

// `SM_ERR_INVALID_INPUT`.

/// The most step-off rounds of the sector classification (`lCount < 20`).
const MAX_STEP_OFF_ROUNDS: u32 = 20;

/// The most rounds of the UV fallback of [`sector_classify_curve_on`] when the curve's
/// derivative vanishes at its end (upstream doubles the step-off until
/// `EuclidianStepOff` clamps, which a curve that never gets that far from its start
/// point would not do). Far above what a doubling step-off of a finite curve needs.
pub const MAX_UV_STEP_OFF_ROUNDS: u32 = 2048;

pub fn null(operation: &'static str, reason: &'static str) -> SolidError {
    SolidError::invalid_input(operation, reason)
}

/// `return(SM_ERR_INVALID_INPUT)` over the vector operation's error `cause`, which stays
/// the cause.
fn invalid_status(operation: &'static str, cause: SolidError) -> SolidError {
    crate::error::Failure::new(operation, QueryFailure::ZeroLengthVector)
        .caused_by(cause)
        .into_error()
}

/// `SER(v.Unitize())`: the unit vector, or the `SM_ERR_INVALID_INPUT` status of a zero
/// vector.
pub fn unitize_ser(v: Vec3, operation: &'static str) -> Result<Vec3> {
    v.unitize().map_err(|e| invalid_status(operation, e))
}

/// `SER(a.AngleBetween(b, ang))`: the angle, or the `SM_ERR_INVALID_INPUT` status of a
/// zero vector.
pub fn angle_ser(a: Vec3, b: Vec3, operation: &'static str) -> Result<f64> {
    a.angle_between(b).map_err(|e| invalid_status(operation, e))
}

/// The point and first derivative of an evaluation (`sPV[0]`, `sPV[1]`).
pub fn pv(v: &[Vec3], operation: &'static str) -> Result<[Vec3; 2]> {
    match v {
        [p, d, ..] => Ok([*p, *d]),
        _ => Err(null(operation, "short curve evaluation")),
    }
}

/// `SM_IS_BETWEEN(c, a, b)`: `c` strictly inside the open interval between `a` and
/// `b` shrunk by their scaled zero.
pub fn is_between(c: f64, a: f64, b: f64) -> bool {
    let z = scaled_zero2(&a, &b);
    ((a + z) < c && c < (b - z)) || ((b + z) < c && c < (a - z))
}

/// `SM_DEG2RAD`.
pub fn deg2rad(d: f64) -> f64 {
    d * (PI / 180.0)
}

/// The face's surface, which upstream dereferences.
pub fn face_surface<'b>(b: &'b Brep, f: FaceId, operation: &'static str) -> Result<&'b Surface> {
    b.face(f)?
        .surface
        .as_ref()
        .ok_or_else(|| null(operation, "face without surface"))
}

/// The edge of an edge use, which upstream dereferences.
fn eu_edge(b: &Brep, eu: EdgeuseId, operation: &'static str) -> Result<EdgeId> {
    eu1::edge(b, eu)?.ok_or_else(|| null(operation, "edge use without edge"))
}

/// The curve of an edge, which upstream dereferences.
fn edge_curve<'b>(b: &'b Brep, e: EdgeId, operation: &'static str) -> Result<&'b Curve> {
    b.edge(e)?
        .curve
        .as_ref()
        .ok_or_else(|| null(operation, "edge without curve"))
}

/// `EuclidianStepOff` with its status ignored: the parameter found and whether the
/// search was clamped (on a failure, the outputs as upstream initialises them: the
/// start parameter, not clamped).
fn step_off(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    start_param: f64,
    orient: OrientType,
    distance: f64,
    tol_3d: f64,
) -> Result<StepOff> {
    Ok(ignored(euclidian_step_off(
        k,
        curve,
        interval,
        start_param,
        orient == OrientType::Same,
        distance,
        tol_3d,
    ))?
    .unwrap_or(StepOff {
        converged: false,
        clamped: false,
        end_param: start_param,
    }))
}

// ---- surface boxes of the face's surface ----------------------------------------------------

/// Whether `s` is a surface whose box `SmBSplineSurface::CalculateBoundingBox` makes
/// (expanding it by its face's tolerance).
fn has_b_spline_box(s: &Surface) -> bool {
    matches!(
        s.kind(),
        SurfaceKind::BSpline(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
    )
}

/// The zone tolerance the B-spline box override expands by when `s` is owned by a
/// face: that face's tolerance (`GetFace()->GetTolerance()`); `None` without face
/// owner.
pub fn owning_face_tolerance(b: &Brep, f: FaceId, s: &Surface) -> Result<Option<f64>> {
    Ok(if has_b_spline_box(s) && s.face()?.is_some() {
        Some(b.face(f)?.tolerance)
    } else {
        None
    })
}

/// `pSurface->CalculateBoundingBox(crUVDomain, &sBox)` (axis-aligned box only, expanded
/// by the zone tolerance) of face `f`'s surface.
pub fn surface_bounding_box(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    s: &Surface,
    uv_domain: &Extent2d,
) -> Result<Extent3d> {
    let face_tol = owning_face_tolerance(b, f, s)?;
    let boxes = s.calculate_bounding_box(k, uv_domain, [true, false, false], face_tol.is_none())?;
    let mut normal = boxes.normal_box.unwrap_or_default();
    if let Some(t) = face_tol {
        normal.expand_absolute(t);
    }
    Ok(normal)
}

// ---- coordinate bound (HANG-29) ---------------------------------------------------------------

/// The loose axis-aligned edge box [`check_face_coordinates`] reads.
const EDGE_NORMAL_BOX: crate::nurbs::b_spline_curve::BoundingBoxRequest =
    crate::nurbs::b_spline_curve::BoundingBoxRequest {
        normal: true,
        pseudo: false,
        polar: false,
    };

/// Refuses a face whose geometry reaches a coordinate beyond
/// [`crate::limits::MAX_COORDINATE_MAGNITUDE`] (`1e150`): its vertex points, the loose
/// boxes of its edges and the loose box of its surface over the face's UV domain. The
/// face queries that classify points on the face run it first
/// ([`calculate_tight_bounding_box`], [`crate::query::face::p1::point_3d_classify`],
/// [`crate::query::face::p1::edge_curve_on_classify`]): upstream creates the face's UV
/// trim curves there, and with such a coordinate `GlobalCoincidenceChecker` under
/// `CreateUVTrimCurve` does not return (HANG-29; nightly fuzz `query.face_p1`
/// `fuzz00201`, a B-spline face with a control point of `1e300`). A lookup that fails
/// here is left to the query itself, which reports it in upstream's order.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] (`operation`) for such a face.
pub fn check_face_coordinates(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    operation: &'static str,
) -> Result<()> {
    use crate::limits::exceeds_coordinate_bound as beyond;
    let point_beyond = |p: Point3| beyond(p.x) || beyond(p.y) || beyond(p.z);
    let box_beyond = |e: &Extent3d| {
        (0..3).any(|i| {
            let (lo, hi) = (e.min_at(i), e.max_at(i));
            lo <= hi && (beyond(lo) || beyond(hi))
        })
    };
    let refuse = || {
        Err(SolidError::invalid_input(
            operation,
            "face geometry coordinate above 1e150 (HANG-29)",
        ))
    };
    let Ok(face) = b.face(f) else {
        return Ok(());
    };
    for v in face_vertices(b, f, false, None).unwrap_or_default() {
        if b.vertex(v).is_ok_and(|v| point_beyond(v.point)) {
            return refuse();
        }
    }
    for e in face_edges(b, f).unwrap_or_default() {
        if let Ok(boxes) = qe::calculate_bounding_box(k, b, e, EDGE_NORMAL_BOX, false) {
            if boxes.normal.as_ref().is_some_and(box_beyond) {
                return refuse();
            }
        }
    }
    if let Some(s) = face.surface.as_ref() {
        let uv_domain = face.uv_domain;
        if surface_bounding_box(k, b, f, s, &uv_domain).is_ok_and(|e| box_beyond(&e)) {
            return refuse();
        }
    }
    Ok(())
}

// ---- SmFace::SectorClassifyCurveOn ----------------------------------------------------------

pub use crate::query::face::p1::ClassifyProblem;

/// One edge use bounding the sector of [`sector_classify_curve_on`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectorEdgeuse {
    /// `cpEU1` / `cpEU2`: the face edge use crossed by the curve.
    pub edgeuse: EdgeuseId,
    /// `dEU1Param`: the edge parameter of the curve/edge intersection.
    pub param: f64,
    /// `sEdge1ZoneTol3d`: the zone tolerance of the edge.
    pub zone_tol_3d: f64,
    /// `eEU1Orientation`: [`OrientType::Same`] for a sector bounded by the edge moving
    /// forward, [`OrientType::Opposite`] backward.
    pub orientation: OrientType,
}

/// The arguments of [`sector_classify_curve_on`].
#[derive(Debug, Clone, Copy)]
pub struct SectorClassifyInput<'c> {
    /// The first edge use (`cpEU1`, `dEU1Param`, `sEdge1ZoneTol3d`, `eEU1Orientation`).
    pub eu1: SectorEdgeuse,
    /// The second edge use (the same as the first, with the opposite orientation, for
    /// a crossing in an edge's interior).
    pub eu2: SectorEdgeuse,
    /// `crCurve`: a 2D or 3D curve on the face.
    pub curve: &'c Curve,
    /// `crCurveInterval`: the interval with an end at the crossing.
    pub curve_interval: Extent1d,
    /// `eCurveOrientation`: [`OrientType::Same`] classifies the curve at the interval's
    /// minimum moving forward, [`OrientType::Opposite`] at its maximum moving backward.
    pub curve_orientation: OrientType,
    /// `sCurveZoneTol3d`: the zone tolerance of the curve's source.
    pub curve_zone_tol_3d: f64,
    /// `bIsOnSingularityPoint`: the crossing is a surface singularity.
    pub on_singularity: bool,
    /// `sUVofSingularity`.
    pub singularity_uv: Point2,
    /// `bUVSpaceOkay` (upstream default `TRUE`): the UV loop containment may resolve a
    /// doubtful classification.
    pub uv_space_okay: bool,
}

/// The result of [`sector_classify_curve_on`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SectorClass {
    /// `rbIsInsideThisFaceSector`.
    pub inside: bool,
    /// `rbPossibleProblem`.
    pub possible_problem: bool,
    /// `reClassifyProblem`.
    pub problem: ClassifyProblem,
}

/// `SmEdgeuse::EvaluateBinormal(t, bUse3DOnly, rPnt, rBin, &rTan)`: no parameter
/// direction asked (`pOptUVVector` defaults to null).
fn evaluate_binormal(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    parameter: f64,
    use_3d_only: bool,
) -> Result<BinormalEval> {
    crate::topology::edgeuse::p3::evaluate_binormal(
        k,
        b,
        eu,
        parameter,
        use_3d_only,
        &crate::topology::edgeuse::p3::BinormalOptions::default(),
    )
}

/// `(p * v) * p`: `v` projected onto the plane with normal `p` (and rotated a quarter
/// turn), the upstream cross products.
pub fn project(p: Vec3, v: Vec3) -> Vec3 {
    p.cross(v).cross(p)
}

/// Not upstream (tangency-labs/solidcraft#22578): the UV points of the face use's other
/// sectors at the vertex of vertex use `vu`, one per other vertex use of the vertex in that
/// face use ([`sector_classify_curve_on`]'s retry, whose loop tells no two apart); `None`
/// when one has no UV point.
///
/// # Errors
///
/// Those of the vertex use's links and of [`vertexuse::compute_uv_point`].
pub fn other_sector_uvs(
    k: &Kernel,
    b: &mut Brep,
    vu: crate::topology::VertexuseId,
) -> Result<Option<Vec<Point2>>> {
    let vertex =
        vertexuse::vertex(b, vu)?.ok_or_else(|| null(OP_SECTOR, "vertex use without vertex"))?;
    let faceuse = vertexuse::faceuse(b, vu)?;
    let mut uvs = Vec::new();
    for other in crate::topology::vertex::vertexuses(b, vertex)? {
        if other != vu && vertexuse::faceuse(b, other)? == faceuse {
            match vertexuse::compute_uv_point(k, b, other, true) {
                Ok(uv) => uvs.push(uv),
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => return Ok(None),
            }
        }
    }
    Ok(Some(uvs))
}

/// Not upstream (#15247): whether face `f` holds `uv`, a point that its inner loop `hole`,
/// measured clockwise, does not wind around ([`sector_classify_curve_on`]'s retry). The
/// face holds it when its outer loop winds it counter-clockwise and none of its inner
/// loops, `hole` included, winds it. Each loop reads `uv` moved by whole periods of a
/// closed surface towards the middle of that loop's UV box
/// ([`into_loop_period`]), so a hole whose trims run past the seam is read in its own
/// period. Any other reading (a boundary point, an unknown winding, an outer loop that
/// winds nothing) is not held.
///
/// # Errors
///
/// Those of the loop list, the surface's closure test, the trim boxes and
/// [`contains_uv_point`].
pub fn holds_point_beside_hole(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    hole: LoopId,
    uv: Point2,
    tol: f64,
) -> Result<bool> {
    let surface = face_surface(b, f, OP_SECTOR)?.clone_for_evaluation()?;
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let closed_u = surface
        .is_closed(k, &domain, SurfParamType::U, None, false)?
        .0;
    let closed_v = surface
        .is_closed(k, &domain, SurfParamType::V, None, false)?
        .0;
    let periods = (
        closed_u.then(|| domain.x_length()),
        closed_v.then(|| domain.y_length()),
    );
    let loops = crate::topology::face::p2::loops(b, f, false, None)?;
    if !loops.contains(&hole) {
        return Ok(false);
    }
    for l in loops {
        let at = into_loop_period(k, b, l, uv, periods)?;
        let c = contains_uv_point(k, b, l, None, at, tol)?;
        let held = if loopuse::is_outer_loop(b, l)? {
            c.containment == PointContainment::Inside && c.orientation == OrientType::Same
        } else {
            c.containment == PointContainment::Outside
        };
        if !held {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Not upstream (#15247): `uv` moved by the whole `periods` (`(u, v)`, `None` where the
/// surface is open) that bring it nearest the middle of loop `l`'s UV box (the union of
/// its UV trim curves' boxes); `uv` itself on an open surface or for a loop without trim
/// curves.
///
/// # Errors
///
/// Those of the loop's edge uses and the trim boxes.
pub fn into_loop_period(
    k: &Kernel,
    b: &Brep,
    l: LoopId,
    uv: Point2,
    periods: (Option<f64>, Option<f64>),
) -> Result<Point2> {
    if periods.0.is_none() && periods.1.is_none() {
        return Ok(uv);
    }
    let mut lo = Point2::new(f64::INFINITY, f64::INFINITY);
    let mut hi = Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
    for eu in loopuse::loop_edgeuses(b, l)? {
        let Some(trim) = eu1::uv_trim_curve(b, eu)?.0 else {
            continue;
        };
        let req = crate::nurbs::b_spline_curve::BoundingBoxRequest {
            normal: true,
            ..Default::default()
        };
        let boxes = trim.calculate_bounding_box(k, &trim.natural_interval(), req, false)?;
        if let Some(bx) = boxes.normal {
            lo = Point2::new(lo.x.min(bx.min().x), lo.y.min(bx.min().y));
            hi = Point2::new(hi.x.max(bx.max().x), hi.y.max(bx.max().y));
        }
    }
    let shift = |value: f64, low: f64, high: f64, period: Option<f64>| match period {
        Some(p) if p > 0.0 && low <= high => value + ((0.5 * (low + high) - value) / p).round() * p,
        _ => value,
    };
    Ok(Point2::new(
        shift(uv.x, lo.x, hi.x, periods.0),
        shift(uv.y, lo.y, hi.y, periods.1),
    ))
}

/// Whether `point` lies within `tol` of `curve` over `interval`. A failing drop is no drop.
fn lies_on(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    point: Point3,
    tol: f64,
) -> Result<bool> {
    let drop = curve.drop_point(
        k,
        interval,
        point,
        None,
        tol,
        None,
        SolverOperation::Intersect,
    );
    Ok(ignored(drop)?.is_some_and(|d| d.success))
}

/// `SmFace::SectorClassifyCurveOn`: classifies the interval of a curve on face `f`
/// that crosses the face boundary at an edge (both edge uses the same) or a vertex
/// (two neighbouring edge uses of a loop) as inside or outside the face sector the
/// edge uses bound, from the edge use binormals and the curve and edge tangents at the
/// crossing and at growing step-off distances (projected onto the averaged normal at a
/// surface singularity). A doubtful classification is marked a possible problem; with
/// `uv_space_okay` it is then retried by loop containment of UV points stepped along
/// the curve.
///
/// `b` is mutable because the edge use binormals may build missing UV trim curves.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] where upstream dereferences null (an edge use without
/// edge or loop use, an edge without curve, a face without surface, a missing vertex use
/// or mate); `SM_ERR_INVALID_INPUT`
/// ([`QueryFailure::ZeroLengthVector`]) for a zero vector the
/// projection or step-off tangents unitize or measure angles with (`SER`); those of the
/// curve and edge evaluations and of `EvaluateNormalAtSingularity`;
/// [`SolidError::Unported`]: those of `SmEdgeuse::EvaluateBinormal` and a 2D curve on a
/// face whose surface is no B-spline (`curve.crv_on_surf`).
#[allow(clippy::too_many_lines)]
pub fn sector_classify_curve_on(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    input: &SectorClassifyInput<'_>,
) -> Result<SectorClass> {
    let eu1_in = input.eu1;
    let eu2_in = input.eu2;
    let cp_eu1 = eu1_in.edgeuse;
    let cp_eu2 = eu2_in.edgeuse;
    let curve_interval = input.curve_interval;
    let curve_orientation = input.curve_orientation;
    let curve_zone_tol_3d = input.curve_zone_tol_3d;

    // init return values
    let mut res = SectorClass::default();

    // local curve params
    let curve_param = if curve_orientation == OrientType::Same {
        curve_interval.min()
    } else {
        curve_interval.max()
    };

    // work in 3d: when crCurve's domain_dim == 2, use it as an SmCrvOnSurf object to
    // make a 3D curve
    let surf_curve;
    let cp_curve: &Curve = if input.curve.dim() == 2 {
        let surface = face_surface(b, f, OP_SECTOR)?;
        surf_curve = Curve::from(CrvOnSurf::new(
            k,
            input.curve.clone_for_evaluation()?,
            surface.clone_for_evaluation()?,
            None,
            0,
        )?);
        &surf_curve
    } else {
        input.curve
    };

    // set 1st and 2nd Edgeuse orientation
    let eu1_curve_orient = if eu1_in.orientation == eu1::orientation(b, cp_eu1)? {
        OrientType::Same
    } else {
        OrientType::Opposite
    };
    let eu2_curve_orient = if eu2_in.orientation == eu1::orientation(b, cp_eu2)? {
        OrientType::Same
    } else {
        OrientType::Opposite
    };

    // tolerance = sum of edgeuse and curve tolerances
    let xsect_tol = xsect_tol_3d_from_zones(
        k,
        max2(eu1_in.zone_tol_3d, eu2_in.zone_tol_3d),
        curve_zone_tol_3d,
    );

    // init edgeuse params at curve/edge intersection
    let mut new_eu1_param = eu1_in.param;
    let mut new_eu2_param = eu2_in.param;
    let mut new_curve_param = curve_param;
    let edge1 = eu_edge(b, cp_eu1, OP_SECTOR)?;
    let edge2 = eu_edge(b, cp_eu2, OP_SECTOR)?;
    let eu1_curve = edge_curve(b, edge1, OP_SECTOR)?.clone();
    let eu2_curve = edge_curve(b, edge2, OP_SECTOR)?.clone();
    let ivl_eu1 = b.edge(edge1)?.interval;
    let ivl_eu2 = b.edge(edge2)?.interval;

    // detect special case: all curves are lines
    let is_line = |c: &Curve| matches!(c.kind(), CurveKind::Line(_));
    let mut all_lines = is_line(input.curve) && is_line(&eu1_curve) && is_line(&eu2_curve);

    // note if 2 different edges are using the same curve (an edge owns its curve here)
    let single_curve_on_edges = false;

    // singularity points: project onto an averaged normal plane
    let mut projection_plane = Vec3::new(0.0, 0.0, 0.0);
    let mut do_projection = false;

    // when the crossing point is known to mark a surface Singularity
    if input.on_singularity {
        // Trivial case where only one edge comes into singularity
        // all results must be inside
        if eu1::radial(b, cp_eu1)? == Some(cp_eu2) {
            res.inside = true;
            return Ok(res);
        }

        // compute an average surface normal about this point and use that as the
        // reference point to project the binormals and tangents.
        do_projection = true;
        projection_plane = face_surface(b, f, OP_SECTOR)?.evaluate_normal_at_singularity(
            k,
            input.singularity_uv,
            curve_zone_tol_3d,
        )?;

        // Step off each curve by the tolerance/2.0
        new_eu1_param = step_off(
            k,
            &eu1_curve,
            &ivl_eu1,
            eu1_in.param,
            eu1_curve_orient,
            xsect_tol / 2.0,
            xsect_tol / 1000.0,
        )?
        .end_param;
        new_eu2_param = step_off(
            k,
            &eu2_curve,
            &ivl_eu2,
            eu2_in.param,
            eu2_curve_orient,
            xsect_tol / 2.0,
            xsect_tol / 1000.0,
        )?
        .end_param;
        new_curve_param = step_off(
            k,
            cp_curve,
            &curve_interval,
            curve_param,
            curve_orientation,
            xsect_tol / 2.0,
            xsect_tol / 1000.0,
        )?
        .end_param;
    } // end crossing point is a surface singularity point check

    // Locals for stepping
    let mut done = false;
    let mut inside = false;
    let mut count: u32 = 0;
    let mut step_off_distance = 0.0;
    let mut min_dist = crate::math::BIG_DOUBLE;
    let mut first_max_dist = crate::math::BIG_DOUBLE;
    let mut inside_last = false;
    let mut first_pnt1 = Vec3::UNDEF;

    // until the classification is complete
    while !done {
        // assume upcoming classification is good
        done = true;

        // get pEU1 pos, tang, and binorm
        let use_3d_only = !input.uv_space_okay; // was FALSE [B462]
        let bin1_eval = match evaluate_binormal(k, b, cp_eu1, new_eu1_param, use_3d_only) {
            Ok(v) => v,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {
                res.possible_problem = true;
                res.problem = ClassifyProblem::UnresolvedClassification;
                return Ok(res); // Note, SER would cause failure of an entire MergeCurveOnSurface().
            }
        };
        let pnt1 = bin1_eval.point;
        let mut bin1 = bin1_eval.binormal;
        let mut tan1 = bin1_eval.tangent;

        if count == 0 {
            first_pnt1 = pnt1;
        }
        // Note: use the passed-in EU orientation here, because EvaluateBinormal() has
        // already flipped tangent according to the EU's own orientation.
        if eu1_in.orientation == OrientType::Opposite {
            tan1 = -tan1;
        }
        let save_tan1 = tan1;

        // get pEU2 position and tangent
        let mut eu2_pv = pv(
            &eu2_curve.evaluate(k, new_eu2_param, 1, true, true)?,
            OP_SECTOR,
        )?;
        // Note: use the composite orientation here.
        if eu2_curve_orient == OrientType::Opposite {
            eu2_pv[1] = -eu2_pv[1];
        }
        let save_tan2 = eu2_pv[1];

        // get curve position and tangent
        let mut curve_pv = pv(
            &cp_curve.evaluate(k, new_curve_param, 1, true, true)?,
            OP_SECTOR,
        )?;
        if curve_orientation == OrientType::Opposite {
            curve_pv[1] = -curve_pv[1];
        }

        // Low work: if both binormals generally line up with each other, and they're
        // generally the same or opposite to the curve tangent, we can call it good.
        // [230227_crease]
        match evaluate_binormal(k, b, cp_eu2, new_eu2_param, use_3d_only) {
            Ok(bin2_eval) => {
                if curve_pv[1].unitize().is_ok() {
                    let dot1 = bin1.dot(curve_pv[1]);
                    let dot2 = bin2_eval.binormal.dot(curve_pv[1]);
                    if dot1 > 0.1 && dot2 > 0.1 {
                        res.inside = true;
                        return Ok(res);
                    }
                    if dot1 < -0.1 && dot2 < -0.1 {
                        res.inside = false;
                        return Ok(res);
                    }
                }
            }
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => {}
        }

        // Only use bAllLines optimization when all EndPoints are close together.
        if count == 0 {
            // let dFirstMaxDist = max distance between edgeuse and curve endPoints
            first_max_dist = max2(pnt1.distance(eu2_pv[0]), pnt1.distance(curve_pv[0]));

            // turn off optimization when endPoint tolerances are large
            if all_lines && first_max_dist > curve_zone_tol_3d / 1000.0 {
                all_lines = false;
            }
        } // end large endPoint tolerance check

        // when asked - project binormal and all tangents vectors onto single projection
        // plane
        if do_projection {
            tan1 = project(projection_plane, tan1);
            bin1 = project(projection_plane, bin1);
            eu2_pv[1] = project(projection_plane, eu2_pv[1]);
            curve_pv[1] = project(projection_plane, curve_pv[1]);

            tan1 = unitize_ser(tan1, OP_SECTOR)?;
            bin1 = unitize_ser(bin1, OP_SECTOR)?;
            eu2_pv[1] = unitize_ser(eu2_pv[1], OP_SECTOR)?;
            curve_pv[1] = unitize_ser(curve_pv[1], OP_SECTOR)?;
        } // end DoProjection check

        // after the first iteration - compute tangents with position differences.
        if count > 0 {
            // get EU1 tangent   = sPnt1      - sFirstPnt1
            // get EU2 tangent   = sPnt2      - sFirstPnt1
            // get Curve tangent = CurvePoint - sFirstPnt1
            tan1 = pnt1 - first_pnt1;
            eu2_pv[1] = eu2_pv[0] - first_pnt1;

            // let CurveTangent = ( sCurvePV[0] - sFirstPnt1 ) unless that vector opposes
            // the computed CurveTangent direction.
            let tmp_v = curve_pv[0] - first_pnt1;
            if tmp_v.dot(curve_pv[1]) > 0.0 {
                curve_pv[1] = tmp_v;
            }

            // Skip this case if any of the tangent vectors are zero length after
            // increasing the stepOffDistance
            if tan1.length_squared() < EFF_ZERO_SQ
                || eu2_pv[1].length_squared() < EFF_ZERO_SQ
                || curve_pv[1].length_squared() < EFF_ZERO_SQ
            {
                done = count >= MAX_STEP_OFF_ROUNDS;
                count += 1;
                step_off_distance = if count == 1 {
                    xsect_tol
                } else if count == 2 {
                    xsect_tol * 2.0
                } else {
                    4.0 * step_off_distance
                };
                continue;
            }

            // unitize the tangents
            tan1 = unitize_ser(tan1, OP_SECTOR)?;
            eu2_pv[1] = unitize_ser(eu2_pv[1], OP_SECTOR)?;
            curve_pv[1] = unitize_ser(curve_pv[1], OP_SECTOR)?;

            // when requested, project tangents to ProjectionPlane
            if do_projection {
                tan1 = project(projection_plane, tan1);
                eu2_pv[1] = project(projection_plane, eu2_pv[1]);
                curve_pv[1] = project(projection_plane, curve_pv[1]);

                tan1 = unitize_ser(tan1, OP_SECTOR)?;
                eu2_pv[1] = unitize_ser(eu2_pv[1], OP_SECTOR)?;
                curve_pv[1] = unitize_ser(curve_pv[1], OP_SECTOR)?;
            }

            // save min distance between EU1, EU2, and Curve sample points
            let diff1 = pnt1.distance(eu2_pv[0]);
            let diff2 = pnt1.distance(curve_pv[0]);
            let diff3 = eu2_pv[0].distance(curve_pv[0]);
            min_dist = min3(diff1, diff2, diff3);
        } // end after first iteration check

        // classify curve's tangent as in (or on) sector defined by EU1 and EU2 tangents
        inside = curve_pv[1].is_inside_sector(tan1, bin1, eu2_pv[1]);

        // when forced to high iteration classifications and they toggle - note a
        // possible problem
        if count > 0 && inside != inside_last {
            res.possible_problem = true;
            res.problem = if res.problem == ClassifyProblem::None {
                ClassifyProblem::ToggledClassification
            } else {
                ClassifyProblem::SeesawClassification
            };
        }
        inside_last = inside;

        // compute angles between tangent vectors
        //  when any tangent vectors are zero length - set all angles to zero
        let (ang_eu1_eu2, ang_eu1_curve, ang_eu2_curve) = if curve_pv[1].length_squared()
            > EFF_ZERO_SQ
            && eu2_pv[1].length_squared() > EFF_ZERO_SQ
            && tan1.length_squared() > EFF_ZERO_SQ
        {
            (
                angle_ser(tan1, eu2_pv[1], OP_SECTOR)?,
                angle_ser(tan1, curve_pv[1], OP_SECTOR)?,
                angle_ser(eu2_pv[1], curve_pv[1], OP_SECTOR)?,
            )
        } else {
            (0.0, 0.0, 0.0)
        };

        // If the sector is too small then we can't classify it as inside. Not upstream
        // (#10564): the sector runs from EU1's tangent towards its binormal up to EU2's, so two
        // tangents a hair apart bound either a sliver (EU2 leaning to the binormal's side) or
        // all the turn but one (leaning away: the material round the tip of a sketch's sliver
        // notch), which upstream's unsigned angle took for a sliver and read as outside from
        // every direction. Only a decisive lean away is the turn: against the binormal's part
        // square to EU1's tangent (after the first round the tangent is a secant, no longer
        // square to the binormal), the lean must pass the rounding floor and half the angle's
        // sine (for tangents in one plane it is the whole sine); collinear tangents, rounding
        // and tangents out of that plane keep upstream's reading.
        let reflex = match (tan1.unitize(), eu2_pv[1].unitize()) {
            (Ok(t1), Ok(t2)) => (bin1 - t1 * bin1.dot(t1)).unitize().is_ok_and(|square| {
                let lean = square.dot(t2);
                lean < -EFF_ZERO && lean < -0.5 * det::sin(ang_eu1_eu2)
            }),
            _ => false,
        };
        if ang_eu1_eu2 < EFF_ZERO_SQRT * 1000.0 && !reflex {
            inside = false;
        }

        // were mostly done - unless on the first pass, or if any of the angles between
        // tangents are less than 10 degrees, or if the dMinDist is less than tolerance
        let tol_factor = 20.0; // 2.0 is too small [B606 x-hatch] (But 50 is too big: prog_test)
        let ten_deg = 10.0 * PI / 180.0;
        let two_deg = 2.0 * PI / 180.0;
        if count == 0
            || ang_eu1_eu2 < ten_deg
            || ang_eu1_curve < ten_deg
            || ang_eu2_curve < ten_deg
            || min_dist < xsect_tol * tol_factor
        {
            // end criteria: after 2nd iteration, Sample Distances are large compared to
            // tolerance
            if min_dist > xsect_tol * tol_factor && count > 2 {
                break;
            }

            // end criteria: Sectoring a single edge with no small angles between edge
            // and curve or a large sector. Not upstream (#16877): after the first round the
            // tangents are secants from the crossing to the stepped-off points, and they
            // say which side the curve takes only once those points are more than the
            // intersection tolerance apart. Closer than that, a curve that runs a hair
            // inside a tangent edge (a line δ inside a circle it touches, δ below the
            // tolerance) turns its secant δ/s off the edge's, past 2° at a step of a
            // tolerance, and reads inside a face it only touches. The steps go on until the
            // samples part, as the sector test near tangency does (docs/booleans.md §4.2).
            if (cp_eu1 == cp_eu2
                || (count == 0
                    && first_max_dist < curve_zone_tol_3d / 1000.0
                    && is_between(ang_eu1_eu2, 178.0 * PI / 180.0, 182.0 * PI / 180.0)))
                && (count == 0 || min_dist > xsect_tol)
                && ang_eu1_eu2 > two_deg
                && ang_eu1_curve > two_deg
                && ang_eu2_curve > two_deg
            {
                // Edge Sectoring - use the latest values
                inside = curve_pv[1].is_inside_sector(tan1, bin1, eu2_pv[1]);
                break;
            }

            // end criteria: All Lines - always done
            if all_lines {
                break;
            }

            // prepare for another iteration
            count += 1;
            if count < MAX_STEP_OFF_ROUNDS {
                done = false;
            } else if !res.possible_problem {
                res.possible_problem = true;
                res.problem = ClassifyProblem::UnresolvedClassification;
            }

            // increase StepOffDistance
            step_off_distance = if count == 1 {
                xsect_tol
            } else if count == 2 {
                xsect_tol * 2.0
            } else {
                4.0 * step_off_distance
            };

            // compute dNewEU1Param for point StepOffDistance from EU1 end
            let s1 = step_off(
                k,
                &eu1_curve,
                &ivl_eu1,
                eu1_in.param,
                eu1_curve_orient,
                step_off_distance,
                xsect_tol / 1000.0,
            )?;
            new_eu1_param = s1.end_param;

            // if we run out of Edgeuse1 and angles are small
            if s1.clamped && (ang_eu1_eu2 < ten_deg || ang_eu1_curve < ten_deg) {
                // flag a possible problem - and quit using current classification
                res.possible_problem = true;
                res.problem = ClassifyProblem::ShortSectorEdgeuse1;
                done = true;
            }

            // compute dNewEU2Param for point StepOffDistance from EU2 end
            let s2 = step_off(
                k,
                &eu2_curve,
                &ivl_eu2,
                eu2_in.param,
                eu2_curve_orient,
                step_off_distance,
                xsect_tol / 1000.0,
            )?;
            new_eu2_param = s2.end_param;

            // if we run out of Edgeuse2 and angles are small
            if s2.clamped && (ang_eu1_eu2 < ten_deg || ang_eu2_curve < ten_deg) {
                res.possible_problem = true;
                res.problem = ClassifyProblem::ShortSectorEdgeuse2;
                done = true;
            }

            // compute dNewCurveParam for point StepOffDistance from Curve end
            let sc = step_off(
                k,
                cp_curve,
                &curve_interval,
                curve_param,
                curve_orientation,
                step_off_distance,
                xsect_tol / 1000.0,
            )?;
            new_curve_param = sc.end_param;

            // if we run out of Curve
            if sc.clamped {
                res.possible_problem = true;
                res.problem = ClassifyProblem::ShortInterval;
                done = true;
            }
        } // end first case, small tangent angle, or small sample point distance check

        // This should catch the case where we have a discontinuous curve with a large
        // angle between the segments.
        if single_curve_on_edges
            && save_tan1.length_squared() > EFF_ZERO_SQ
            && save_tan2.length_squared() > EFF_ZERO_SQ
        {
            let tan_ang = angle_ser(save_tan1, save_tan2, OP_SECTOR)?;
            if tan_ang < deg2rad(120.0) {
                inside = curve_pv[1].dot(bin1) > 0.0;
                break;
            }
        }
    } // end while !bDone

    // set output
    res.inside = inside;

    // under normal operation - all done
    if !res.possible_problem || !input.uv_space_okay {
        // SmLoop::ContainsUVPoint() requires uv trim curves.
        return Ok(res);
    }

    //====================================
    // PART 2: When there might be a problem: get a uv point slightly into the curve
    // (start at 2*tol and move along), then use SmLoop::ContainsUVPoint().

    // Do not use this next classification approach when either edge is connected
    // multiply to the face
    if topo_edge::number_face_occurances(b, edge1, Some(f))? != 1
        || topo_edge::number_face_occurances(b, edge2, Some(f))? != 1
    {
        // live with the current classification - don't classify against the loop
        return Ok(res);
    }

    // Get a point on the curve close to the vertex, and classify its uv surface
    // parameter against the Loop. Start very near the vertex and move away, until a
    // good classification is found.
    let curve_pv = pv(
        &cp_curve.evaluate(k, curve_param, 1, true, true)?,
        OP_SECTOR,
    )?;
    let deriv_len = curve_pv[1].length();

    let mut step_off_dist = 2.0 * xsect_tol;
    let mut curve_step_off_param;

    // Get the uv of the vertexuse, to use as a guess for dropping to the curve-offset
    // point.
    let vtxuse = if eu1_in.orientation == OrientType::Same {
        eu1::vertexuse(b, cp_eu1)?
    } else if eu2_in.orientation == OrientType::Same {
        eu1::vertexuse(b, cp_eu2)?
    } else {
        let mate = eu1::mate(b, cp_eu1)?.ok_or_else(|| null(OP_SECTOR, "edge use without mate"))?;
        eu1::vertexuse(b, mate)?
    }
    .ok_or_else(|| null(OP_SECTOR, "edge use without vertex use"))?;

    let mut guess_uv = match vertexuse::compute_uv_point(k, b, vtxuse, true) {
        Ok(uv) => uv,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(res), // just revert to old behavior.
    };

    // Not upstream (tangency-labs/solidcraft#22578): the loop says whether a point lies in
    // the face, not in which of its sectors at the vertex. Where the face meets the vertex in
    // more than one sector at different UV points (the vertex where its seam ends on its
    // boundary, a period apart), a point the loop holds is in this sector only when it lies
    // nearer this vertex use's UV point than every other's; nearer another's, it is in that
    // sector. Read by the loop alone, the first sector tried took any curve into the face: a
    // curve leaving a cone's seam vertex along its rim was put into the cusp between the rim
    // and the curve leaving the other way, and the face piece the two curves cut off took the
    // rim with it. With two sectors at one UV point the loop cannot tell them apart, and the
    // sector's own reading stands.
    let sector_uv = guess_uv;
    let others = if cp_eu1 == cp_eu2 {
        Vec::new()
    } else {
        match other_sector_uvs(k, b, vtxuse)? {
            Some(uvs) => uvs,
            None => return Ok(res),
        }
    };
    let own_reading = res;

    // Some surface info:
    let srf_domain = face_surface(b, f, OP_SECTOR)?.natural_uv_domain_with_nurb(k)?;
    let lu1 = eu1::loopuse(b, cp_eu1)?.ok_or_else(|| null(OP_SECTOR, "edge use not in a loop"))?;
    let loop1 = b
        .loopuse(lu1)?
        .loop_
        .ok_or_else(|| null(OP_SECTOR, "loop use without loop"))?;

    // Loop, moving out from the curve start point.
    done = false;
    let mut rounds: u32 = 0;
    let mut crv_pt = Vec3::UNDEF;
    while !done {
        rounds += 1;
        if rounds > MAX_UV_STEP_OFF_ROUNDS {
            return Err(null(
                OP_SECTOR,
                "UV step-off did not leave the curve interval",
            ));
        }

        // Step along the curve.
        if deriv_len > EFF_ZERO {
            let mut delta_t = step_off_dist / deriv_len;
            if curve_orientation == OrientType::Opposite {
                delta_t *= -1.0;
            }
            curve_step_off_param = curve_param + delta_t;

            if !curve_interval.contains_value(curve_step_off_param, 0.0) {
                done = true;
                curve_step_off_param = curve_interval.clamp_value(curve_step_off_param);
            }
        } else {
            // in case curve is singular at end.
            let s = step_off(
                k,
                cp_curve,
                &curve_interval,
                curve_param,
                curve_orientation,
                step_off_dist,
                xsect_tol / 1000.0,
            )?;
            curve_step_off_param = s.end_param;
            if s.clamped {
                done = true;
            }
        }

        // (status ignored upstream: the point keeps its last value)
        if let Some(p) = ignored(cp_curve.evaluate_point(k, curve_step_off_param))? {
            crv_pt = p;
        }

        // Get surface uv for the stepped-off curve point.
        let drop = match face_surface(b, f, OP_SECTOR)?
            .drop_point::<crate::surface::surface::p4::NoObject>(
                k,
                crv_pt,
                &srf_domain,
                &DropPointOptions {
                    guess_uv: Some(guess_uv),
                    ..DropPointOptions::default()
                },
            ) {
            Ok(d) => d,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(res), // just revert to old behavior.
        };
        let step_uv = drop.result_uv;

        // (Move the guess for the next step.)
        guess_uv = step_uv;

        // See if we can get a good reading from this uv position.
        let c = contains_uv_point(k, b, loop1, None, step_uv, xsect_tol)?;
        let mut cont = c.containment;

        // If it's inside, but the loop is backwards, that's really the outside.
        if cont == PointContainment::Inside && c.orientation == OrientType::Opposite {
            cont = PointContainment::Outside;
        }

        let mut reading = None;
        if cont == PointContainment::Inside && c.orientation == OrientType::Same {
            let own = step_uv.distance(sector_uv);
            let nearest_other = others
                .iter()
                .map(|uv| step_uv.distance(*uv))
                .fold(f64::INFINITY, f64::min);
            if nearest_other == own {
                return Ok(own_reading);
            }
            reading = Some(own < nearest_other);
        } else if cont == PointContainment::Outside {
            // The face lies on the left of its loops, so a point that a hole (an inner
            // loop measured clockwise) does not wind around is in the face, provided
            // the outer loop winds it and no other hole does
            // ([`holds_point_beside_hole`]). `ContainsUVPoint` gives such a point no
            // orientation, and upstream takes it for outside the face, so a curve
            // leaving a vertex of a hole into the face was classified out of it. Every
            // other reading keeps upstream's: outside. (`compute_loop_orientation` runs
            // once per such reading.)
            // (A loop whose place in the face cannot be read is taken for the outer.)
            let mut held = false;
            let inner = matches!(loopuse::is_outer_loop(b, loop1), Ok(false));
            if c.orientation != OrientType::Opposite && inner {
                let loop_orientation = match crate::topology::face::p3::compute_loop_orientation(
                    k, b, f, loop1, None, false,
                ) {
                    Ok(o) => o,
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Err(_) => OrientType::Unknown,
                };
                held = loop_orientation == OrientType::Opposite
                    && match holds_point_beside_hole(k, b, f, loop1, step_uv, xsect_tol) {
                        Ok(h) => h,
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Err(_) => false,
                    };
            }
            reading = Some(held);
        }

        // Not upstream (#21178): `ContainsUVPoint` resolves an edge only to its own tolerance,
        // so a side read within the curve's intersection tolerance of an edge proves nothing.
        if let Some(inside) = reading {
            res.inside = inside;
            if !lies_on(k, &eu1_curve, &ivl_eu1, crv_pt, xsect_tol)?
                && !lies_on(k, &eu2_curve, &ivl_eu2, crv_pt, xsect_tol)?
            {
                res.possible_problem = false;
                res.problem = ClassifyProblem::None;
                return Ok(res);
            }
        }

        // Otherwise, try again with a bigger stepoff.
        step_off_dist *= 2.0;
    } // end while stepping along curve.

    Ok(res)
}
