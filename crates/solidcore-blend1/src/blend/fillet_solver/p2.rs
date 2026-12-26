// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p2` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_exact::class::curves_cross;
pub(crate) use crate::blend::fillet_exact::rational::FilletGeomParts;
use crate::blend::fillet_exact::BlendQuadric;
use crate::blend::fillet_exact::ExactBlend;
use crate::blend::fillet_exact::QuadricKind;
use crate::blend::fillet_geom::p1::FilletCornerId;
use crate::blend::fillet_geom::p1::FilletEdgeType;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_geom::p1::FilletGeom;
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_geom::p1::FilletGeomType;
use crate::blend::fillet_geom::p1::FilletSolverId;
use crate::blend::fillet_geom::p1::FilletVertex;
use crate::blend::fillet_geom::p1::FilletVertexType;
use crate::blend::fillet_geom::p1::FilletVertexuse;
use crate::blend::fillet_solver::p1::check_edge_curve_domains;
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover;
use crate::blend::fillet_solver::p1::test_side_edge_convexity;
use crate::blend::fillet_solver::p1::wrap_closed_directions;
use crate::blend::fillet_solver::p1::FilStatus;
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::blend::fillet_solver::p1::SeamDomain;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::blend::{AnalyticShape, BlendFailure, SolverFailure};
use crate::error::{ignore_status, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{BoundaryHandler, EvalNFunctions, LocalSolveNd};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::ANG_TOL_RAD;
use crate::geom::vector2d::Point2;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::PointClassType;
use crate::intersect::surface_intersector::p1::{
    IntersectionPointType, SrfIndex, TsectPnt, MAX_USER_DOUBLES,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::NurbCircleParam;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p3::get_or_create_uv_trim_curve;
use crate::topology::face::p2 as face_p2;
use crate::topology::{edge, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, VertexId};
use crate::topology::{vertex, Vertexuse};
use crate::EntityRef;

pub const OP: &str = "blend::fillet_solver::p2";

/// `dAnalyticTol` of the `Calc*FilletGeom` methods.
pub const ANALYTIC_TOL: f64 = 1.0e-8;

/// An object referenced by [`FilletSolver::record_fillet_error_in`] in an executive
/// [`ErrorInfo`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SolverErrorObject {
    /// The filleted target edge (`pFilletedEdge`).
    FilletedEdge(EdgeId),
    /// The fillet surface of a solver [`FilletGeom`] (`pThisGeom->GetFilletSurface()`).
    FilletSurface(FilletGeomId),
    /// The centre-line curve of a solver [`FilletGeom`]
    /// (`pThisGeom->GetCenterLineCurve()`).
    CenterLineCurve(FilletGeomId),
    /// A pseudo-B-rep rail edge (`pThisGeom->GetRail(0)`).
    FilletEdge(EdgeId),
}

pub fn fillet_error_type(code: i64) -> Result<FilletErrorType> {
    Ok(match code {
        0 => FilletErrorType::Ok,
        1 => FilletErrorType::ExecUninitialized,
        2 => FilletErrorType::InvalidInput,
        3 => FilletErrorType::VertexProblem,
        4 => FilletErrorType::EdgeProblem,
        5 => FilletErrorType::BadInt,
        6 => FilletErrorType::BadTrim,
        7 => FilletErrorType::BadMerge,
        _ => return Err(invalid("unknown fillet error type")),
    })
}

/// The curve and surface handles of `CreateCliffRollOverSideFG`'s
/// `GlobalCurveIntersect` (the cross-section curve and the side surface).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CliffHandle {
    /// `*pCurve`.
    Curve,
    /// `pSideSurface`.
    Surface,
}

impl SolutionObject for CliffHandle {
    fn kind(&self) -> ObjectKind {
        match self {
            Self::Curve => ObjectKind::Curve,
            Self::Surface => ObjectKind::Surface,
        }
    }
}

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// [`SolidError::blend_solver`] at [`OP`] for `cause`.
#[track_caller]
pub fn fail(cause: SolverFailure) -> SolidError {
    SolidError::blend_solver(OP, cause)
}

/// The reference arguments of [`find_rollover_side_edge`] (`rlCurrIndx` and
/// `rpRolloverCornerEU` are read too; each path writes only some of them).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RolloverSideEdge {
    /// `rlCurrIndx`.
    pub curr_index: usize,
    /// `rpSideEdge`.
    pub side_edge: Option<EdgeId>,
    /// `rbIsTangentialSideEdge`.
    pub is_tangential_side_edge: bool,
    /// `rbTrimSideFaces`.
    pub trim_side_faces: bool,
    /// `rbOppositeNormals`.
    pub opposite_normals: bool,
    /// `rpRolloverCornerEU`.
    pub rollover_corner_eu: Option<EdgeuseId>,
    /// `rpRolloverCornerV`.
    pub rollover_corner_v: Option<VertexId>,
}

// ---- small helpers --------------------------------------------------------------------

/// `sIntervals[i] = e`; a write past the Jacobian size is dropped (module notes).
pub fn set_interval(intervals: &mut ExtentNd, i: usize, e: Extent1d) {
    if let Some(slot) = intervals.get_mut(i) {
        *slot = e;
    }
}

pub fn srf_of_rail(rail: usize) -> Result<SrfIndex> {
    match rail {
        0 => Ok(SrfIndex::First),
        1 => Ok(SrfIndex::Second),
        _ => Err(invalid("rail index out of range")),
    }
}

pub fn sol_at(x: &[f64], i: usize) -> Result<f64> {
    x.get(i)
        .copied()
        .ok_or_else(|| invalid("solution index out of range"))
}

/// `pCurve->Evaluate(t, 1, TRUE, sPV)`: point and first derivative.
pub fn curve_pv(k: &Kernel, c: &Curve, t: f64) -> Result<(Point3, Vec3)> {
    let pv = c.evaluate(k, t, 1, true, false)?;
    let p = pv
        .first()
        .copied()
        .ok_or_else(|| invalid("short curve evaluation"))?;
    let d = pv
        .get(1)
        .copied()
        .ok_or_else(|| invalid("short curve evaluation"))?;
    Ok((p, d))
}

/// An edge of the caller's body without a curve (`NER(pCurve)`):
/// [`BlendFailure::EdgeWithoutCurve`] at the edge, status `SM_ERR_NULL_POINTER`.
pub fn edge_without_curve(op: &'static str, edge: EdgeId) -> SolidError {
    SolidError::blend_at(op, BlendFailure::EdgeWithoutCurve, EntityRef::Edge(edge))
}

/// `sm_TurnIntoHalfPlane` (fork addition): turns `point` about the axis (through `origin`,
/// unit direction `axis`) into the half-plane, bounded by the axis, through `target`. A
/// point on the axis, or a target on it (within `tol`), stays.
pub fn turn_into_half_plane(origin: Point3, axis: Vec3, target: Point3, tol: f64, point: &mut Point3) {
    let p = *point - origin;
    let t = target - origin;
    let along = p.dot(axis);
    let p_rad = p - axis * along;
    let t_rad = t - axis * t.dot(axis);
    let (p_len, t_len) = (p_rad.length(), t_rad.length());
    if p_len < tol || t_len < tol {
        return;
    }
    *point = origin + axis * along + t_rad * (p_len / t_len);
}

/// Not upstream (#31946): the point `radius` from both `first` and `second` in the plane of
/// `centre` and the two, on `centre`'s side of the line through them: the centre of the arc
/// of that radius through the two ends. `centre` as it is where no such point is defined (ends
/// farther apart than the diameter, or in line with it), which the arc's own checks judge.
///
/// # Errors
///
/// Those of `Vec3::unitize`.
pub fn centre_a_radius_from(
    centre: Point3,
    radius: f64,
    first: Point3,
    second: Point3,
) -> Result<Point3> {
    let chord = second - first;
    let middle = first + chord * 0.5;
    let length_sq = chord.dot(chord);
    let rise_sq = radius * radius - 0.25 * length_sq;
    if length_sq <= 0.0 || rise_sq <= 0.0 {
        return Ok(centre);
    }
    let to_centre = centre - middle;
    let across = to_centre - chord * (to_centre.dot(chord) / length_sq);
    if across.length() <= EFF_ZERO {
        return Ok(centre);
    }
    Ok(middle + across.unitize()? * rise_sq.sqrt())
}

/// `rTsectPnts[0]` and `rTsectPnts[GetSize() - 1]`.
pub fn first_last(tsects: &[TsectPnt]) -> Result<(&TsectPnt, &TsectPnt)> {
    let first = tsects.first().ok_or_else(|| invalid("no tsect points"))?;
    let last = tsects.last().ok_or_else(|| invalid("no tsect points"))?;
    Ok((first, last))
}

/// The `SmBSplineCurve` part of a curve (`SM_CAST_PTR(SmBSplineCurve, ..)`: the analytic
/// curves derive from it upstream).
pub fn bspline_part(curve: &Curve) -> Option<&BSplineCurve> {
    use crate::curve::curve::CurveKind;
    match curve.kind() {
        CurveKind::BSpline(c) => Some(c),
        CurveKind::Line(c) => Some(c.base()),
        CurveKind::Ellipse(c) => Some(c.base()),
        CurveKind::Hyperbola(c) => Some(c.base()),
        CurveKind::Parabola(c) => Some(c.base()),
        _ => None,
    }
}

/// Not upstream (#32021): the side edge's trim curve `uv_trim` on `base`, moved in the
/// surface's parameters so that it passes through the edge's own point nearest the one it has
/// at `at` (near the edge's parameter `t`). `None` where the point lies on the edge to a
/// thousandth of the edge's tolerance, and where the edge has no such point: past its ends, or
/// farther than its tolerance.
///
/// # Errors
/// Those of the evaluations, the point solve and the move.
pub fn trim_moved_onto_edge(
    k: &Kernel,
    b: &Brep,
    edge: EdgeId,
    uv_trim: &Curve,
    base: &Surface,
    t: f64,
    at: Point2,
) -> Result<Option<Curve>> {
    let ivl = edge::interval(b, edge)?;
    let Some(curve) = edge::curve(b, edge)? else {
        return Ok(None);
    };
    if t <= ivl.min()
        || t >= ivl.max()
        || !base.natural_uv_domain_with_nurb(k)?.contains_point(at, 0.0)
    {
        return Ok(None);
    }
    let (p, du, dv) = base.evaluate_1st_derivatives(k, at, true, true)?;
    let (found, nearest) = curve.local_point_solve::<()>(
        k,
        &ivl,
        SolverOperation::Minimize,
        p,
        &PointSolveOptions::default(),
        t,
    )?;
    if !found {
        return Ok(None);
    }
    let off = curve.evaluate_point(k, nearest.start.param(0)?)? - p;
    let gap = off.length();
    let tol = edge::tolerance(b, edge)?;
    if gap <= tol / 1000.0 || gap > tol {
        return Ok(None);
    }
    // the step in the surface's parameters that `off` is, in its tangent plane
    let (uu, uv, vv) = (du.dot(du), du.dot(dv), dv.dot(dv));
    let det = uu * vv - uv * uv;
    if det <= EFF_ZERO * uu * vv {
        return Ok(None);
    }
    let (a, c) = (off.dot(du), off.dot(dv));
    let mut step = Axis2Placement::default();
    step.translate(Vec3::new(
        (a * vv - c * uv) / det,
        (c * uu - a * uv) / det,
        0.0,
    ));
    let mut moved = uv_trim.clone();
    moved.transform(k, &step, None)?;
    Ok(Some(moved))
}

/// How far in its own parameter the straight UV trim `uv_trim` runs on from `from` (one end
/// of its interval) in the direction `sign` (+1 past the end, -1 before the start) before it
/// reaches the boundary of `domain`, its points evaluated past its interval as the rail solve
/// evaluates them ([`continue_bspline_trim_past_its_ends`]): 0 where it is outside `domain`
/// already, does not move there, or turns back before the boundary.
///
/// The point where the trim's line leaves the box is fixed by the line alone; the parameter
/// that reaches it is the root of the trim's position along the line, found by Newton's
/// method from the first-order estimate, so a straight trim whose parameter runs at an uneven
/// rate stops at the boundary as an even one does (tangency-labs/solidcraft#17715). The chord
/// between the interval's ends would not: on a quadratic with control points 0, 0.25 and 1
/// over [0, 1] it carries the trim to t = 1.5 for a boundary at u = 1.5, where u = 1.875.
///
/// # Errors
/// Those of the trim's evaluation.
pub fn trim_runs_on_in(
    k: &Kernel,
    uv_trim: &Curve,
    from: f64,
    sign: f64,
    domain: &Extent2d,
) -> Result<f64> {
    let mut trim = uv_trim.clone();
    continue_bspline_trim_past_its_ends(&mut trim);
    let at = |t: f64| -> Result<(Point3, Vec3)> {
        let pv = trim.evaluate(k, t, 1, sign > 0.0, true)?;
        match (pv.first(), pv.get(1)) {
            (Some(&p), Some(&d)) => Ok((p, d)),
            _ => Err(invalid("the trim's evaluation has no derivative")),
        }
    };
    let (a, d) = at(from)?;
    let out = [d.x * sign, d.y * sign];
    let speed = det::hypot(out[0], out[1]);
    if speed.is_nan() || speed <= 0.0 {
        return Ok(0.0);
    }
    let dir = [out[0] / speed, out[1] / speed];
    let (lo, hi) = ([domain.min.x, domain.min.y], [domain.max.x, domain.max.y]);
    // the largest length along the line from `a` that stays in the box
    let mut reach = f64::INFINITY;
    for ((&p, &v), (&l, &h)) in [a.x, a.y].iter().zip(&dir).zip(lo.iter().zip(&hi)) {
        if p.is_nan() || p < l || p > h {
            return Ok(0.0);
        }
        if v > 0.0 {
            reach = reach.min((h - p) / v);
        } else if v < 0.0 {
            reach = reach.min((l - p) / v);
        }
    }
    if !reach.is_finite() || reach <= 0.0 {
        return Ok(0.0);
    }
    // Newton on g(t) = (trim(t) - a) . dir - reach, g'(t) = trim'(t) . dir; the trim must run
    // outward (sign g' > 0) at every step, or it turns back
    let mut t = from + sign * reach / speed;
    let mut last_step = f64::INFINITY;
    for _ in 0..64 {
        let (p, d) = at(t)?;
        let rate = d.x * dir[0] + d.y * dir[1];
        let outward = sign * rate;
        if outward.is_nan() || outward <= 0.0 {
            return Ok(0.0);
        }
        let g = (p.x - a.x) * dir[0] + (p.y - a.y) * dir[1] - reach;
        let step = g / rate;
        if !step.is_finite() || step.abs() >= last_step {
            break;
        }
        last_step = step.abs();
        t -= step;
    }
    let past = sign * (t - from);
    Ok(if past > 0.0 { past } else { 0.0 })
}

/// How far (in its parameters) the linear UV trim `uv_trim` runs on past the start and
/// past the end of `ivl` before it leaves `domain`: 0 at an end already outside, or where
/// the trim does not move.
pub fn line_in_domain(
    k: &Kernel,
    uv_trim: &Curve,
    ivl: &Extent1d,
    domain: &Extent2d,
) -> Result<(f64, f64)> {
    let a = uv_trim.evaluate_point(k, ivl.min())?;
    let c = uv_trim.evaluate_point(k, ivl.max())?;
    let span = ivl.length();
    if span.is_nan() || span <= 0.0 {
        return Ok((0.0, 0.0));
    }
    // the trim's velocity per parameter
    let vel = [(c.x - a.x) / span, (c.y - a.y) / span];
    let (lo, hi) = ([domain.min.x, domain.min.y], [domain.max.x, domain.max.y]);
    // the largest s >= 0 with `from + s dir` in the box, dir = sign * vel
    let reach = |from: [f64; 2], sign: f64| {
        let mut s = f64::INFINITY;
        for ((&p, &v), (&l, &h)) in from.iter().zip(&vel).zip(lo.iter().zip(&hi)) {
            let d = sign * v;
            if p.is_nan() || p < l || p > h {
                return 0.0;
            }
            if d > 0.0 {
                s = s.min((h - p) / d);
            } else if d < 0.0 {
                s = s.min((l - p) / d);
            }
        }
        if s.is_finite() {
            s
        } else {
            0.0
        }
    };
    Ok((reach([a.x, a.y], -1.0), reach([c.x, c.y], 1.0)))
}

/// Not upstream (WR-654, #1981): turns
/// on out-of-bounds evaluation of a side edge's B-spline UV trim that
/// [`run_side_edge_on_along_its_line`] widened, so the solve finds a point of its line
/// past its ends, as on a line trim (whose evaluation is never clamped). An
/// `SmBSplineCurve` clamps the parameter to its natural interval otherwise
/// (`SmBSplineCurve::Evaluate`), and the exact degree-1 B-spline trims `SwapUV` mirrors
/// onto a face kept the widened interval from reaching past the edge's ends. Other
/// kinds are left as they are (a line trim runs on already). The caller passes its own
/// copy of the trim; the edge use's stored trim is not touched.
pub fn continue_bspline_trim_past_its_ends(uv_trim: &mut Curve) {
    use crate::curve::curve::CurveKind;
    if let CurveKind::BSpline(c) = uv_trim.kind_mut() {
        c.set_out_of_bounds_enabled(true);
    }
}

pub fn check_uv_bspline_kind(c: &Curve) -> Result<()> {
    use crate::curve::curve::CurveKind;
    match c.kind() {
        CurveKind::BSpline(_)
        | CurveKind::Line(_)
        | CurveKind::Ellipse(_)
        | CurveKind::Hyperbola(_)
        | CurveKind::Parabola(_) => Ok(()),
        _ => Err(invalid("UV trim curve is not an SmBSplineCurve")),
    }
}

/// `SmLine::CreateLineSegment(ctx, 3, a, b, pLine)` then `EditParameterization(ivl)`.
pub fn line_segment(a: Point3, b: Point3, ivl: &Extent1d) -> Result<Line> {
    let mut l = Line::create_line_segment(3, a, b, None)?;
    l.edit_parameterization(ivl)?;
    Ok(l)
}

/// The line class's cylinder (not the fork, #2405): the analytic cone `CopyAndAddAnalytics`
/// recognises (`SmCone::IsNurbSurfaceCone`) in `patch`, the
/// `CreateConePatch(placement, radius, radius, 0, angle_deg, height)` patch swapped to u
/// along the axis, on `placement` itself instead of the frame its end circles' `IsArc`
/// fits give back: the patch's bottom circle's origin and X axis, Z along its linear
/// direction, the angles `[0, angle_deg]`, not inside out, its NURB reparameterised to the
/// patch's domain (status ignored, as by `IsNurbSurfaceCone`).
pub fn class_cylinder(
    k: &Kernel,
    placement: &Axis2Placement,
    radius: f64,
    angle_deg: f64,
    height: f64,
    patch: &BSplineSurface,
) -> Result<Cone> {
    let mut cone = Cone::new_bounded(
        placement.origin(),
        placement.x_axis(),
        placement.y_axis(),
        radius,
        radius,
        0.0,
        angle_deg,
        height,
        true,
        false,
        false,
    );
    ignore_status(cone.reparameterize(k, &patch.natural_uv_domain()))?;
    Ok(cone)
}

/// A kernel for trimming curves that belong to the pseudo-B-rep edge of tolerance `tol`:
/// `SmBSplineCurve::Trim` reads `SmTol::GetZoneTol3d(this)`, the edge's tolerance for a
/// curve an edge owns (as `sm_TrimRail`, `blend.fillet_solver_p1`), where the owner-less
/// `Curve::trim` reads the kernel's. The caller's random state carries over; its
/// `context` (boxed trait objects, not clonable) is not read on the trim path.
pub fn edge_zone_kernel(k: &Kernel, tol: f64) -> Kernel {
    let mut tk = Kernel::new(&crate::kernel::KernelOptions {
        tolerances: crate::kernel::Tolerances {
            zone_tol_3d: tol,
            ..k.tolerances
        },
        ..crate::kernel::KernelOptions::default()
    });
    tk.seed = k.seed;
    tk.cancel.clone_from(&k.cancel);
    tk
}

/// `(*pCC)[i]` (an index past the classification is out of bounds upstream).
pub fn interval_at<O: ClassObject + 'static>(
    cc: &CurveClassification<O>,
    i: usize,
) -> Result<&crate::intersect::curve_class::p1::CurveInterval<O>> {
    cc.intervals()
        .get(i)
        .ok_or_else(|| invalid("classification index out of range"))
}

/// `(SmEdge*)rPC.GetObject()` through the caller's handle map.
pub fn edge_object<O: ClassObject + 'static>(
    pc: &crate::intersect::point_class::PointClassification<O>,
    edge_of: &dyn Fn(O) -> Option<EdgeId>,
) -> Result<EdgeId> {
    pc.object()
        .and_then(edge_of)
        .ok_or_else(|| invalid("classification object is not an edge"))
}

/// `pEU->GetVertexuse()->GetVertex()`.
pub fn eu_vertex(b: &Brep, e: EdgeuseId) -> Result<Option<VertexId>> {
    let vu = eu::vertexuse(b, e)?.ok_or_else(|| invalid("edge use without vertex use"))?;
    vertexuse::vertex(b, vu)
}

/// Not upstream (#2406): whether the side edge `io` found
/// is a tangent edge the ball rolls over. The two faces continue each other there (their
/// normals agree, not opposite: no knife edge), so their offsets continue each other
/// across the edge's offset and the spine runs on onto the face beyond: the blend neither
/// crashes into that face nor hangs over a cliff, whatever the edge's convexity (the
/// convexity of a tangent edge does not say which way the side face run on past it leaves
/// the face beyond). Upstream decides a tangent edge by its convexity as a sharp one.
pub const fn rolls_over_tangent_edge(io: &RolloverSideEdge) -> bool {
    io.is_tangential_side_edge && !io.opposite_normals
}

/// Not upstream (WR-541, tangency-labs/smlib@bc6ddf9): where the axes through `o0` along
/// `a0` and through `o1` along `a1` (unit vectors) meet: the middle of their nearest
/// points; `None` for (nearly) parallel axes (`1 - (a0 . a1)^2 < SM_EFF_ZERO_SQRT`: the
/// centres fill a line) or nearest points farther apart than `tol` (the axes miss each
/// other).
pub fn axes_meet(o0: Point3, a0: Vec3, o1: Point3, a1: Vec3, tol: f64) -> Option<Point3> {
    let w = o0 - o1;
    let bdot = a0.dot(a1);
    let den = 1.0 - bdot * bdot;
    if den < EFF_ZERO_SQRT {
        return None;
    }
    let d = a0.dot(w);
    let e = a1.dot(w);
    let p0 = o0 + a0 * ((bdot * e - d) / den);
    let p1 = o1 + a1 * ((e - bdot * d) / den);
    if p0.distance(p1) > tol {
        return None;
    }
    Some(p0 + (p1 - p0) * 0.5)
}
