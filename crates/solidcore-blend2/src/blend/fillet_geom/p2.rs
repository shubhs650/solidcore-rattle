// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p2` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::borrow::Cow;

use super::p1::SplitHints;
use crate::blend::fillet_solver::p1::FilletSolverType;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::tol::{approx_tol3d, zone_tol3d, ANG_TOL_RAD};
use crate::geom::vector2d::Point2;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::intersect::surface_intersector::p1::{IntersectionPointType, SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::nurbs::math::gamma;
use crate::query::brep::BrepFaceServices;
use crate::surface::normal_cone::{crossing_line_in_ball, CrossingLine};
use crate::surface::plane::p2::stop_on_warning;
use crate::surface::plane::Plane;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::surface::surface::p2::SurfaceIntersection;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled_in_place;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::edgeuse::p3::{
    evaluate_binormal, get_or_create_uv_trim_curve, BinormalOptions,
};
use crate::topology::face::p2 as face2;
use crate::topology::vertex;
use crate::topology::vertexuse as vertexuse_unit;
use crate::topology::{edge, Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle, VertexId, VertexuseId};

use super::p1::adjust_uv_on_seam;
use super::p1::evaluate_mate;
use super::p1::interpolate_endpts_and_tangents;
use super::p1::two_pnts_intersection;
use super::p1::FilStatus;
use super::p1::FilletBrep;
use super::p1::FilletCornerId;
use super::p1::FilletCornerType;
use super::p1::FilletEdgeType;
use super::p1::FilletGeomId;
use super::p1::FilletSolverId;
use super::p1::FilletVertexType;
use super::p1::SurfaceHandle;
use super::p4::{set_edge_curve, set_vertex_point};
use super::surface_plane_curve::{ends_on_both, surface_plane_curve};

const OP_SRF_SRF: &str = "blend::fillet_geom::p2::srf_srf_intersection";
pub const OP_RAIL_RAIL: &str = "blend::fillet_geom::p2::FilletBrep::calc_rail_int_rail";
pub const OP_RAIL_EU: &str = "blend::fillet_geom::p2::FilletBrep::calc_rail_int_edgeuse";
pub const OP_CROSS: &str = "blend::fillet_geom::p2::FilletBrep::calc_vert_on_cross_section";
pub const OP_SETBACK: &str = "blend::fillet_geom::p2::FilletBrep::calc_set_back_vert";
pub const OP_JOIN: &str = "blend::fillet_geom::p2::FilletBrep::calc_join_section";
pub const OP_INTERP: &str = "blend::fillet_geom::p2::FilletBrep::calc_rail_rail_interpolation";
pub const OP_SPLIT: &str = "blend::fillet_geom::p2::FilletBrep::update_edge_split_face";
const OP_DESTROY: &str = "blend::fillet_geom::p2::FilletBrep::destroy_geom";

/// The "nothing found" index of `sm_SrfSrfIntersection`'s curve selection.
const NO_CURVE: usize = 9999;

/// `SER(..)` of a call whose failure upstream ignores: [`SolidError::Unported`]
/// propagates, any other error becomes `None`.
pub fn ignore_status<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// `SrfIndex` of a rail index (`0` or `1`; anything else is out of bounds upstream).
pub fn srf(i: usize, op: &'static str) -> Result<SrfIndex> {
    match i {
        0 => Ok(SrfIndex::First),
        1 => Ok(SrfIndex::Second),
        _ => Err(SolidError::invalid_input(op, "rail index past 1")),
    }
}

/// `SrfIndex` of `1 - i` for a rail index `i` (`0` or `1`).
pub fn other_srf(i: usize, op: &'static str) -> Result<SrfIndex> {
    match i {
        0 => Ok(SrfIndex::Second),
        1 => Ok(SrfIndex::First),
        _ => Err(SolidError::invalid_input(op, "rail index past 1")),
    }
}

/// `SM_RAD2DEG`.
pub fn rad2deg(rad: f64) -> f64 {
    rad * (180.0 / PI)
}

/// A step of the routine `op` that cannot fail unless the kernel broke its own contract: a
/// reviewed [`BlendFailure::Defect`] whose `why` says why (the reasons are the `const`s at
/// the end of this file), keeping upstream's `SM_ERR`; its origin is the call's file and line
/// (guide section 6, rules 2 and 4).
#[track_caller]
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    SolidError::blend(op, BlendFailure::Defect { why })
}

/// An edge of the caller's body without its curve: [`BlendFailure::EdgeWithoutCurve`] at the
/// edge, keeping upstream's `SM_ERR_NULL_POINTER` (the body is the caller's, and the
/// executive's check covers only the edges of a smooth sequence).
#[track_caller]
pub fn edge_without_curve(op: &'static str, e: EdgeId) -> SolidError {
    edge_without_curve_status(op, e, SM_ERR_NULL_POINTER)
}

/// [`edge_without_curve`] where the site's upstream status is `status`.
#[track_caller]
pub fn edge_without_curve_status(op: &'static str, e: EdgeId, status: i32) -> SolidError {
    Failure::new(op, BlendFailure::EdgeWithoutCurve)
        .with_status(status)
        .at(EntityRef::Edge(e))
        .into_error()
}

/// A face of the caller's body without its surface: [`BlendFailure::FaceHasNoSurface`] at the
/// face, keeping upstream's `SM_ERR_NULL_POINTER` of the `NER` it replaces.
#[track_caller]
pub fn face_without_surface(op: &'static str, f: FaceId) -> SolidError {
    Failure::new(op, BlendFailure::FaceHasNoSurface)
        .with_status(SM_ERR_NULL_POINTER)
        .at(EntityRef::Face(f))
        .into_error()
}

/// `NER(p)`: an object the kernel built or linked that is not there. A reviewed
/// [`BlendFailure::Defect`] whose `why` names the link, keeping upstream's
/// `SM_ERR_NULL_POINTER`; its origin is the call's file and line (guide section 6, rule 2).
#[track_caller]
pub fn broken_link(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// `NER(p)` of a link of the fillet structures the routine is given (the fillet body, its
/// corners and solvers, which a caller can build with the public API and leave without it):
/// [`BlendFailure::FilletSetUpInvalid`] naming the link, keeping upstream's
/// `SM_ERR_NULL_POINTER` (guide section 6, rule 12).
#[track_caller]
pub fn missing_set_up(op: &'static str, part: FilletSetUp) -> SolidError {
    Failure::new(op, BlendFailure::FilletSetUpInvalid(part))
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// The edge use `eu` of the target body has no edge (`NER` of `GetEdge()`):
/// [`BlendFailure::EdgeUseWithoutEdge`] at the edge use, status `SM_ERR_NULL_POINTER`.
#[track_caller]
pub fn edge_use_without_edge(op: &'static str, eu: EdgeuseId) -> SolidError {
    SolidError::blend_at(op, BlendFailure::EdgeUseWithoutEdge, EntityRef::Edgeuse(eu))
}

/// [`missing_set_up`] where upstream returns `SM_ERR`: a set-up the routine is given that
/// is not as its kind needs (a vertex without the geometries its kind joins, an edge
/// outside its corner, ...).
#[track_caller]
pub fn invalid_set_up(op: &'static str, part: FilletSetUp) -> SolidError {
    Failure::new(op, BlendFailure::FilletSetUpInvalid(part))
        .with_status(SM_ERR)
        .into_error()
}

/// The fillet vertex a vertex calculator runs on has no fillet corner (`NER` of
/// `GetFilletCorner()`): [`BlendFailure::FilletVertexWithoutCorner`], keeping upstream's
/// `SM_ERR_NULL_POINTER`. The calculators are public, and a caller's fillet vertex need not
/// have a corner.
#[track_caller]
pub fn no_corner(op: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::FilletVertexWithoutCorner)
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Not upstream: the parameter of `p`'s foot on `curve` over `ivl`, where the foot lies within
/// `tol` of `p` ([`joined_ball_on_side_edge`]'s test that the shared ball touches the side
/// edge). `None` where the foot is farther, or the solve finds no single foot.
///
/// # Errors
/// Those of the point solve and the evaluation.
pub fn foot_within(
    k: &Kernel,
    curve: &Curve,
    ivl: &Extent1d,
    p: Point3,
    tol: f64,
) -> Result<Option<f64>> {
    let sols = curve.global_point_solve(
        k,
        ivl,
        SolverOperation::Minimize,
        p,
        tol,
        SolutionRequested::Single,
        &GlobalPointSolveOptions::<ObjectHandle>::default(),
    )?;
    let [sol] = sols.as_slice() else {
        return Ok(None);
    };
    let t = sol.start.param(0)?;
    Ok((curve.evaluate_point(k, t)?.distance(p) <= tol).then_some(t))
}

/// Not upstream: the tolerance [`joined_rollover_end`] accepts a Join's shared ball at, the one
/// the ordinary search accepts its rail end at (`FilletSolver::rail_edgeuse_intersect`): the
/// solver's approximation tolerance and the side edge's.
pub fn joined_end_tolerance(approx_tol_3d: f64, side_edge_tol: f64) -> f64 {
    approx_tol_3d + side_edge_tol
}

/// `FindParameterAtArcLength` under `SER`: `SM_ERR_NOT_CONVERGING` is an error.
pub fn arc_length_param(
    k: &Kernel,
    curve: &Curve,
    start: f64,
    length: f64,
    owner_zone_tol_3d: Option<f64>,
    op: &'static str,
) -> Result<f64> {
    let r =
        curve.find_parameter_at_arc_length_with_zone_tol(k, start, length, owner_zone_tol_3d)?;
    if r.converged {
        Ok(r.end_param)
    } else {
        // the cause's status is `r.status()` of an unconverged search, `SM_ERR_NOT_CONVERGING`
        Err(SolidError::blend(
            op,
            BlendFailure::ArcLengthNotConverged {
                start,
                length,
                stopped_at: r.end_param,
            },
        ))
    }
}

/// The G2/G3 branch of `SmFilletEdge::CalcRailRailInterpolation` as the fork runs it at an
/// eased corner (tangency-labs/smlib `e74bbd3`, #1376): each end's odd derivatives turned
/// to run the way the curve does (the start tangent towards where the two tangent lines
/// meet, the end tangent from there), whatever the rails' orientation flags say; the
/// points are the vertices themselves (`start_pnt`, `end_pnt`, not the rail points
/// dropped there); the tangents and higher derivatives faired
/// (`FairBlendCurveDerivatives`, preventing inflection), then the uniform interpolant of
/// degree 3, 5 or 7 for 1, 2 or 3 derivatives.
///
/// # Errors
///
/// `SM_ERR` for fewer than two entries in a derivative list; those of
/// `FairBlendCurveDerivatives` and `CreateInterpolatingCurve`.
pub fn g2_rail_rail_curve(
    start_pnt: Point3,
    end_pnt: Point3,
    pnt_vec1: &mut [Vec3],
    pnt_vec2: &mut [Vec3],
    num_derivatives: usize,
) -> Result<BSplineCurve> {
    const OP: &str = OP_INTERP;
    let tangent1 = pnt_vec1
        .get(1)
        .copied()
        .ok_or_else(|| defect(OP, SHORT_DERIVATIVES))?;
    let tangent2 = pnt_vec2
        .get(1)
        .copied()
        .ok_or_else(|| defect(OP, SHORT_DERIVATIVES))?;
    // smgu_LineLineClosestPoint == SM_SUCCESS (any failure skips the turn)
    if let Ok((t1, t2)) = line_line_closest_point(start_pnt, tangent1, end_pnt, tangent2) {
        if t1.abs() > EFF_ZERO && t2.abs() > EFF_ZERO {
            for ii in (1..=num_derivatives).step_by(2) {
                if t1 < 0.0 {
                    if let Some(d) = pnt_vec1.get_mut(ii) {
                        *d = -*d;
                    }
                }
                if t2 > 0.0 {
                    if let Some(d) = pnt_vec2.get_mut(ii) {
                        *d = -*d;
                    }
                }
            }
        }
    }
    // Fair the 3d points & tangents (from the vertices themselves)
    let points = [start_pnt, end_pnt];
    let mut tangents = [
        pnt_vec1
            .get(1)
            .copied()
            .ok_or_else(|| defect(OP, SHORT_DERIVATIVES))?,
        pnt_vec2
            .get(1)
            .copied()
            .ok_or_else(|| defect(OP, SHORT_DERIVATIVES))?,
    ];
    let mut high_derivs = Vec::new();
    for kk in 2..=num_derivatives {
        high_derivs.push(
            pnt_vec1
                .get(kk)
                .copied()
                .ok_or_else(|| defect(OP, SHORT_DERIVATIVES))?,
        );
        high_derivs.push(
            pnt_vec2
                .get(kk)
                .copied()
                .ok_or_else(|| defect(OP, SHORT_DERIVATIVES))?,
        );
    }
    let prevent_inflection = true;
    BSplineCurve::fair_blend_curve_derivatives(
        &points,
        &mut tangents,
        Some(&mut high_derivs),
        prevent_inflection,
    )?;
    // Create 3d curve
    let mut degree = 3;
    if num_derivatives == 2 {
        degree = 5;
    } else if num_derivatives == 3 {
        degree = 7;
    }
    BSplineCurve::create_interpolating_curve(
        ParamMethod::Uniform,
        3,
        degree,
        &points,
        &tangents,
        Some(&high_derivs),
        true,
    )
}

/// The point and the tangent `set_back_dist` along edge `e` from the filleted vertex
/// `cp_vertex` (`CalcSetBackVert`'s walk along the edge's curve).
///
/// It walks the edge's own interval from the end `cp_vertex` marks (`GetStartVertex()` marks
/// the start), a negative length from the other end, as the fork does. Upstream chooses the
/// direction with `GetVertex()` (the primary edge use's vertex) and walks the curve's natural
/// interval, so on an edge whose primary edge use runs against its curve the point is
/// measured from the far vertex (WR-445).
pub fn set_back_frame(
    k: &Kernel,
    target: &Brep,
    e: EdgeId,
    cp_vertex: Option<VertexId>,
    set_back_dist: f64,
    op: &'static str,
) -> Result<(Point3, Point3)> {
    let (curve, _, end_param) = set_back_params(k, target, e, cp_vertex, set_back_dist, op)?;
    let pv = curve.evaluate(k, end_param, 1, true, true)?;
    let orig = pv
        .first()
        .copied()
        .ok_or_else(|| defect(op, SHORT_EVALUATION))?;
    let normal = pv
        .get(1)
        .copied()
        .ok_or_else(|| defect(op, SHORT_EVALUATION))?;
    Ok((orig, normal))
}

/// Edge `e`'s curve and the parameters on it of [`set_back_frame`]'s walk: where it starts
/// (the end `cp_vertex` marks, as there) and the point `set_back_dist` along it.
pub fn set_back_params<'b>(
    k: &Kernel,
    target: &'b Brep,
    e: EdgeId,
    cp_vertex: Option<VertexId>,
    set_back_dist: f64,
    op: &'static str,
) -> Result<(&'b Curve, f64, f64)> {
    let curve = edge::curve(target, e)?.ok_or_else(|| edge_without_curve(op, e))?;
    let owner_zone_tol_3d = Some(edge::tolerance(target, e)?);
    let ivl = edge::interval(target, e)?;
    let from_start = edge::start_vertex(target, e)? == cp_vertex;
    let (start, length) = if from_start {
        (ivl.min(), set_back_dist)
    } else {
        (ivl.max(), -set_back_dist)
    };
    let end_param = arc_length_param(k, curve, start, length, owner_zone_tol_3d, op)?;
    Ok((curve, start, end_param))
}

/// `SM_CAST_PTR(SmBSplineCurve, ..)` succeeds: the kinds derived from
/// `SmBSplineCurve` (`SmLine`, `SmEllipse`/`SmCircle`, `SmHyperbola`, `SmParabola`).
pub const fn is_b_spline_kind(c: &Curve) -> bool {
    matches!(
        c.kind(),
        CurveKind::BSpline(_)
            | CurveKind::Line(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Hyperbola(_)
            | CurveKind::Parabola(_)
    )
}

/// `pSurface->DropCurve(crContext, crDomain, cr3dCurve, crInterval, dApproxTol,
/// rdMaxDist, rdDeviation, rUVCurves)` with the defaults (`bKeepAllDropCurves =
/// TRUE`, no fail record, `bCreatingUVTrimCurve = TRUE`): the UV curves
/// ([`Surface::drop_curve`]; the `SmPlane` override or the general drop).
pub(super) fn surface_drop_curve(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    approx_tol: f64,
) -> Result<Vec<Curve>> {
    let approx_tol = approx_tol3d(k, approx_tol);
    // no failure record (`pOptDropCurveFail = NULL`)
    Ok(surface
        .drop_curve::<NoObject>(k, domain, curve, interval, approx_tol, true, None, true)?
        .uv_curves)
}

/// [`surface_drop_curve`] onto a face's surface under the caller's face context
/// (`context.handle` names the surface in its cache), so the drop's surface cache is
/// the face's trimmed one, as upstream's `smsurf_GetSurfaceCache` finds it through
/// `GetFace()`.
///
/// # Errors
///
/// As [`surface_drop_curve`], and those of the context.
pub fn surface_drop_curve_with_context(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    approx_tol: f64,
    context: DropSolveContext<'_, CacheObject>,
) -> Result<Vec<Curve>> {
    let approx_tol = approx_tol3d(k, approx_tol);
    // no failure record (`pOptDropCurveFail = NULL`)
    Ok(surface
        .drop_curve_with_context::<CacheObject>(
            k, domain, curve, interval, approx_tol, true, None, true, context,
        )?
        .uv_curves)
}

/// The surface as upstream's `GetNaturalUVDomain` leaves it: a plane without a NURB gets
/// it (`GetOrCreateGwNurbPointer`; a NURB that cannot be made stays missing, as
/// upstream's `NULL`).
fn with_lazy_nurb(s: &Surface) -> Cow<'_, Surface> {
    if let SurfaceKind::Plane(p) = s.kind() {
        if p.base().gw_nurb().is_none() {
            let mut copy = s.clone();
            if let SurfaceKind::Plane(pm) = copy.kind_mut() {
                if pm.make_nurb().is_ok() {
                    return Cow::Owned(copy);
                }
            }
        }
    }
    Cow::Borrowed(s)
}

/// The `SmBSplineCurve` (base) of a curve kind derived from it (`SmLine`,
/// `SmEllipse`/`SmCircle`, `SmHyperbola`, `SmParabola`), `None` for the others.
pub const fn b_spline_base(c: &Curve) -> Option<&BSplineCurve> {
    match c.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Line(l) => Some(l.base()),
        CurveKind::Ellipse(e) => Some(e.base()),
        CurveKind::Hyperbola(h) => Some(h.base()),
        CurveKind::Parabola(p) => Some(p.base()),
        _ => None,
    }
}

/// [`b_spline_base`], mutably: the receiver of a non-virtual `SmBSplineCurve` method.
pub fn b_spline_base_mut(c: &mut Curve) -> Option<&mut BSplineCurve> {
    match c.kind_mut() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Line(l) => Some(l.base_mut()),
        CurveKind::Ellipse(e) => Some(e.base_mut()),
        CurveKind::Hyperbola(h) => Some(h.base_mut()),
        CurveKind::Parabola(p) => Some(p.base_mut()),
        _ => None,
    }
}

pub fn check_cliff_section(reference: [Point3; 2], current: [Point3; 2], tol: f64) -> Result<()> {
    if !tol.is_finite()
        || reference.into_iter().zip(current).any(|(a, b)| {
            let gap = a.distance(b);
            !gap.is_finite() || gap > tol
        })
    {
        return Err(SolidError::blend(
            OP_JOIN,
            BlendFailure::NoRoom(crate::blend::fillet_executive::NoRoomReason::JoinOffsetsDiffer),
        ));
    }
    Ok(())
}

/// The side edge parameters the search for a rail's end tries, in order. `defaults` are the
/// radius-based guess and then the fixed fractions of the side edge; `corner_guess` is where the
/// corner's section touches the side edge ([`corner_section_on_side_edge`]), tried first. At the
/// corner's own side edge (`at_corner`) it takes the radius-based guess's place. On a side edge
/// further along a chain every default stays after it, so the radius-based guess, which looked
/// for the end there before the corner's section did, is still tried.
pub fn rail_end_guesses(
    corner_guess: Option<f64>,
    at_corner: bool,
    defaults: &[f64],
) -> impl Iterator<Item = f64> + '_ {
    let skip = usize::from(at_corner && corner_guess.is_some());
    corner_guess
        .into_iter()
        .chain(defaults.iter().skip(skip).copied())
}

// ---- sm_SrfSrfIntersection --------------------------------------------------------------

/// The curves of [`srf_srf_intersection`]: the 3D intersection curve (`None` only on a
/// two-point success without a curve) and its UV curves on both surfaces.
#[derive(Debug, Clone, Default)]
pub struct SrfSrfCurves {
    /// `rp3DCurve`.
    pub curve_3d: Option<Curve>,
    /// `rpUVCurve1`: its UV curve on the first surface (`None` also where a curve run through
    /// a closed candidate's closure crosses that surface's seam, not upstream).
    pub uv_curve1: Option<Curve>,
    /// `rpUVCurve2`: its UV curve on the second surface (as `uv_curve1`).
    pub uv_curve2: Option<Curve>,
}

/// The optional arguments of [`srf_srf_intersection`] (upstream defaults: try the
/// two-point intersection, no reference point).
#[derive(Debug, Clone, Copy, Default)]
pub struct SrfSrfOptions {
    /// `bOptSkipTwoPntsIntersection`: skip the cheap `sm_TwoPntsIntersection`.
    pub skip_two_pnts_intersection: bool,
    /// `pOptRefPoint`: with neither end point, the curve nearest to this point wins.
    pub ref_point: Option<Point3>,
    /// Not upstream (solidcore-native, off by default): the start direction is the wanted
    /// curve's own heading at the start (its tangent there, not the chord), and only a curve
    /// that leaves the start along it, within the angle tolerance, is taken. A closed
    /// candidate curve between the two points is taken the way round that does
    /// (`closure_ends`), not as the span between the parameters the points drop to; a
    /// candidate with no way between the points that does is passed over, as is a curve the
    /// surface/plane and two-point tracers give that does not, and with no candidate left the
    /// intersection fails ([`BlendFailure::SrfSrfHeadingNotFollowed`]) rather than build
    /// another curve.
    /// Only for a caller that has that heading: most pass
    /// the chord `end - start`, which heads along a circle's arc only where it is shorter than
    /// a half turn, and upstream's span is then the right curve, also a longer arc.
    pub closed_by_start_direction: bool,
    /// Not upstream (solidcore-native, with `closed_by_start_direction`): the heading tells
    /// only the side the curve leaves its start on (a positive dot product with it), not its
    /// tangent within the angle tolerance. The two ways round a closed curve leave the start in
    /// opposite directions, so the side tells them apart, and a curve approximated to the
    /// intersection's tolerance keeps it where its tangent may stray past that angle. A curve
    /// cut at a closed surface's seam is joined across it as without a heading (#21416), and
    /// kept only where the joined curve leaves on that side. For a caller whose heading is
    /// exact but whose curve may be approximated (an End's cap edge, `calc_end_cap_edges`).
    pub heading_side_only: bool,
}

/// One candidate curve of the selection loop.
pub struct Candidate {
    pub curve_3d: Curve,
    pub uv_curve1: Option<Curve>,
    pub uv_curve2: Option<Curve>,
    /// Not upstream: where the curve runs through a closed candidate's closure
    /// (`through_closure`), the closure's point; `None` otherwise.
    pub through: Option<Point3>,
}

/// `sm_SrfSrfIntersection`: the intersection curve of two surfaces through `start`
/// (and `end`, when given). Planes go to the analytic plane intersector; otherwise,
/// with a start point and direction, `sm_TwoPntsIntersection` is tried (its failure is
/// no answer) and accepted when it has no end point to meet or both its ends lie within
/// `100 * approx_tol` of the points; otherwise the general surface/surface intersector
/// runs. Of the candidate curves through the given points (trimmed to them and
/// oriented from `start` to `end` when both are given) the one closest to
/// `ref_point` (only with neither point), else the longest, wins; missing UV curves
/// are made with `DropCurve`.
///
/// # Errors
///
/// `SM_ERR` when no candidate passes; `SM_ERR_NULL_POINTER` for a best curve of a kind
/// not derived from `SmBSplineCurve`; those of the general intersector, the drops,
/// trims, reversals and evaluations; [`SolidError::Unported`] from
/// `sm_TwoPntsIntersection`.
#[allow(clippy::too_many_arguments)] // one upstream routine
pub fn srf_srf_intersection(
    k: &Kernel,
    start: Option<Point3>,
    end: Option<Point3>,
    opt_dir: Option<&mut Vec3>,
    opt_end_dir: Option<Vec3>,
    surf1: &Surface,
    surf2: &Surface,
    approx_tol: f64,
    angle_tol: f64,
    opts: SrfSrfOptions,
) -> Result<SrfSrfCurves> {
    srf_srf_intersection_with_context(
        k,
        start,
        end,
        opt_dir,
        opt_end_dir,
        surf1,
        surf2,
        approx_tol,
        angle_tol,
        opts,
        None,
    )
}

/// Not upstream (solidcore-native): how a candidate curve of `sm_SrfSrfIntersection` that is
/// closed runs between the given start and end points ([`closure_ends`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ClosureEnds {
    /// Over the span between these parameters of the start and the end, as upstream trims.
    Span(f64, f64),
    /// From the start's parameter to the end's the other way round, through the curve's
    /// closure ([`through_closure`]).
    Through(f64, f64),
}

/// Not upstream (solidcore-native, `SrfSrfOptions::closed_by_start_direction`): the wanted
/// curve's own heading at its start, `dir`, and the cosine of the intersection's angle
/// tolerance, `cos_tol`.
#[derive(Debug, Clone, Copy)]
pub struct Heading {
    dir: Vec3,
    cos_tol: f64,
}

impl Heading {
    /// Whether a curve whose tangent at the start is `tangent` leaves the start along the
    /// heading: within the angle tolerance of it, and at a positive dot product whatever the
    /// tolerance. A zero vector, and NaN, do not: every comparison with NaN fails.
    fn along(self, tangent: Vec3) -> bool {
        let d = tangent.dot(self.dir);
        d > 0.0 && d >= self.cos_tol * tangent.length() * self.dir.length()
    }
}

/// Not upstream (solidcore-native, with `SrfSrfOptions::closed_by_start_direction`): how the
/// candidate `curve`, closed over `ivl`, runs between the given start and end `points`
/// (dropped to `params`) when it leaves the start along `heading`, the curve's own tangent
/// there ([`Heading::along`]), not the chord. `sm_SrfSrfIntersection` trims between the two
/// parameters as they came, which can take the curve the other way round, through its far
/// side (a cap edge along a boss's foot circle from inside the boss face to the vertex at the
/// boss's seam: the circle's parameter starts at the seam). Two cases:
/// - a point at the curve's closure has two parameters, the ends of `ivl`, and the drop gives
///   either: of the parameters each point has, the pair whose span leaves the start along
///   the heading is taken ([`ClosureEnds::Span`]);
/// - with neither point at the closure, the curve that leaves the start along the heading may
///   run through the closure: the span's tangent at the start points against it
///   ([`ClosureEnds::Through`]).
///
/// The span as dropped is kept when it leaves along the heading and when the two points
/// coincide (a whole closed curve or a point, which the closure cannot tell apart). `None`
/// when no way between the points leaves along it: the span of a curve that is not closed
/// does not, or no alternative of a closed one does; the candidate is then not the curve the
/// heading belongs to. The two ways round a closed curve leave the start in opposite
/// directions, so where the heading is the curve's own tangent exactly one of them leaves
/// along it, whatever the angle between the points.
///
/// # Errors
/// Those of the closure test and the evaluations; a [`BlendFailure::Defect`] for an
/// evaluation without the tangent.
fn closure_ends(
    k: &Kernel,
    curve: &Curve,
    ivl: &Extent1d,
    points: [Point3; 2],
    params: [f64; 2],
    heading: Heading,
    tol: f64,
) -> Result<Option<ClosureEnds>> {
    let [start, end] = points;
    let dropped = ClosureEnds::Span(params[0], params[1]);
    if start.distance(end) <= tol {
        return Ok(Some(dropped));
    }
    let closed = curve.is_closed(k, ivl, tol)?;
    let closure = curve.evaluate_point(k, ivl.min())?;
    let at_closure = [start, end].map(|p| p.distance(closure) <= tol);
    let choices = |at: bool, param: f64| {
        if at {
            [
                param,
                if param - ivl.min() <= ivl.max() - param {
                    ivl.max()
                } else {
                    ivl.min()
                },
            ]
        } else {
            [param, param]
        }
    };
    // the tangent at `from` towards `to` (`None` for an empty span)
    let towards = |from: f64, to: f64| -> Result<Option<Vec3>> {
        if from == to {
            return Ok(None);
        }
        let pv = curve.evaluate(k, from, 1, to < from, true)?;
        // (an evaluation with one derivative gives it: a defect otherwise)
        let tangent = pv
            .get(1)
            .copied()
            .ok_or_else(|| defect(OP_SRF_SRF, SHORT_EVALUATION))?;
        Ok(Some(if to > from { tangent } else { -tangent }))
    };
    let as_dropped = towards(params[0], params[1])?;
    if as_dropped.is_some_and(|t| heading.along(t)) {
        return Ok(Some(dropped));
    }
    if !closed {
        return Ok(None);
    }
    let [start_at, end_at] = at_closure;
    if start_at || end_at {
        for from in choices(start_at, params[0]) {
            for to in choices(end_at, params[1]) {
                if towards(from, to)?.is_some_and(|t| heading.along(t)) {
                    return Ok(Some(ClosureEnds::Span(from, to)));
                }
            }
        }
        return Ok(None);
    }
    // the way through the closure leaves the start against the span's tangent
    if as_dropped.is_some_and(|t| heading.along(-t)) {
        return Ok(Some(ClosureEnds::Through(params[0], params[1])));
    }
    Ok(None)
}

/// Not upstream (solidcore-native, with `SrfSrfOptions::closed_by_start_direction`): whether
/// `curve` leaves its natural start along `heading` ([`Heading::along`]).
///
/// # Errors
/// Those of the evaluation; a [`BlendFailure::Defect`] for one without the tangent.
fn leaves_along(k: &Kernel, curve: &Curve, heading: Heading) -> Result<bool> {
    let ivl = curve.natural_interval();
    let pv = curve.evaluate(k, ivl.min(), 1, false, true)?;
    // (an evaluation with one derivative gives it: a defect otherwise)
    let tangent = pv
        .get(1)
        .copied()
        .ok_or_else(|| defect(OP_SRF_SRF, SHORT_EVALUATION))?;
    Ok(heading.along(tangent))
}

/// Not upstream (solidcore-native): the curve from parameter `from` to `to` of `curve`, closed
/// over `ivl` (neither at its closure), the way round through the closure: the pieces from the
/// greater of the two to the interval's end and from its start to the lesser, joined as one
/// B-spline curve, and reversed when it runs from the lesser. Its UV curves are made by
/// `DropCurve` as missing ones are; on a surface whose seam it crosses there is none.
///
/// # Errors
/// [`BlendFailure::IntersectionCurveNotBSpline`] for a curve of a kind not derived from
/// `SmBSplineCurve`;
/// those of the trims, the join and the reversal.
fn through_closure(k: &Kernel, curve: &Curve, ivl: &Extent1d, from: f64, to: f64) -> Result<Curve> {
    let (high, low) = if from > to { (from, to) } else { (to, from) };
    let piece = |min: f64, max: f64| -> Result<BSplineCurve> {
        let mut part = curve.clone();
        let mut span = Extent1d::from_min_max(min, max);
        part.trim(k, &mut span, TrimMode::Notify)?;
        // (a trimmed piece keeps the candidate's kind, a B-spline curve's: a defect otherwise)
        b_spline_base(&part).cloned().ok_or_else(|| {
            SolidError::blend(
                OP_SRF_SRF,
                BlendFailure::IntersectionCurveNotBSpline {
                    kind: part.type_string(),
                },
            )
        })
    };
    let mut pieces = [piece(high, ivl.max())?, piece(ivl.min(), low)?];
    let mut joined = Curve::from(BSplineCurve::create_by_joining(&mut pieces, None)?);
    if from < to {
        let span = joined.natural_interval();
        let _ = joined.reverse_parameterization(k, &span)?;
    }
    Ok(joined)
}

/// Not upstream (solidcore-native, with [`through_closure`]): whether `surface` is closed over
/// `domain` in a direction whose seam holds the closure's point `closure` (a curve run through
/// its closure crosses that seam there, so on that surface it has no one UV curve): for each
/// closed direction, the point dropped onto the surface and moved along that direction to the
/// domain's start lies within `tol` of it. `false` for no closure, for a surface closed in
/// neither direction, for a point the surface does not take and where the distance is not a
/// number.
///
/// # Errors
/// Those of the closure tests, the drop (but its not finding the point) and the evaluations.
pub fn on_closed_seam(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    closure: Option<Point3>,
    tol: f64,
) -> Result<bool> {
    let Some(closure) = closure else {
        return Ok(false);
    };
    let closed_u = surface
        .is_closed(k, domain, SurfParamType::U, None, false)?
        .0;
    let closed_v = surface
        .is_closed(k, domain, SurfParamType::V, None, false)?
        .0;
    if !closed_u && !closed_v {
        return Ok(false);
    }
    let dropped =
        surface.drop_point::<NoObject>(k, closure, domain, &DropPointOptions::default())?;
    if !dropped.success {
        return Ok(false);
    }
    let uv = dropped.result_uv;
    for (closed, seam) in [
        (closed_u, Point2::new(domain.u_interval().min(), uv.y)),
        (closed_v, Point2::new(uv.x, domain.v_interval().min())),
    ] {
        if closed && surface.evaluate_point(k, seam)?.distance(closure) <= tol {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Not upstream (solidcore-native, #21416): the intersection curve `traced` from the start,
/// which stopped at `stop` on the seam of a surface closed there (a trace runs within its
/// surfaces' domains, and a closed surface's domain ends at its seam), run on across that seam
/// to `end`: the rest is traced from `stop` again, taken on the side of the seam that `end`
/// lies nearer (the seam's other side, a short end curve), and the two pieces are joined. On the surface whose seam the curve crosses its UV image is no one curve on the
/// surface's domain: it has none there, as a curve run through a closed candidate's closure
/// has none (`on_closed_seam`); on the other surface its UV curve is the joined curve dropped
/// onto it. `None` where `stop` is not on such a seam, where the rest is not traced, or where it
/// does not run from `stop` to `end`: the curve is then a candidate as it was.
///
/// A `stop` within `100 * approx_tol` of `end` is where the trace reached `end`, and the answer
/// is `None`, unless the caller found the trace stopped short of `end` at the seam
/// (`short_of_end`, [`stops_short_at_seam`], solidcraft#27122). Then the rest is traced and
/// joined as above, however short it is.
///
/// Not the #21416 case (#26203): a trace that never left the start, because the start lies on
/// the seam and was taken on the side away from `end` (a split face's edge on a cone's seam,
/// the trace leaving the domain at once). It has no direction of its own: the rest is traced
/// from the start along the caller's `start_dir`, on the seam's side `end` lies nearer, and is
/// the whole curve, with its UV curves on both surfaces (it does not cross the seam). A trace
/// short of `end` (`short_of_end`) never left its start only where it starts at `stop`, within
/// `approx_tol`: a trace from a start just before the seam to it (both ends within
/// `100 * approx_tol` of the seam) has a piece of its own, which is joined to the rest.
///
/// # Errors
/// Those of the seam tests, the evaluations, the join and the drop.
#[allow(clippy::too_many_arguments)]
fn on_across_closed_seam(
    k: &Kernel,
    traced: &Curve,
    stop: Point3,
    end: Point3,
    short_of_end: bool,
    start_dir: Vec3,
    end_dir: Option<Vec3>,
    surfaces: [(&Surface, &Extent2d); 2],
    ssi_tol: f64,
    approx_tol: f64,
) -> Result<Option<SrfSrfCurves>> {
    let near = 100.0 * approx_tol;
    if !short_of_end && stop.distance(end) < near {
        return Ok(None);
    }
    let [(surf1, domain1), (surf2, domain2)] = surfaces;
    let Some(crossed) = crossed_seam(k, stop, surfaces, approx_tol)? else {
        return Ok(None);
    };
    let ivl = traced.natural_interval();
    // a trace that stopped where it started has no piece to run on from (solidcraft#27122:
    // short of a near end, only one that starts at the stop itself)
    let started_at = traced.evaluate_point(k, ivl.min())?.distance(stop);
    let from_start = if short_of_end {
        started_at <= approx_tol
    } else {
        started_at < near
    };
    let dir = if from_start {
        start_dir
    } else {
        traced
            .evaluate(k, ivl.max(), 1, true, true)?
            .get(1)
            .copied()
            .ok_or_else(|| defect(OP_SRF_SRF, SHORT_EVALUATION))?
    };
    let Ok(dir) = dir.unitize() else {
        return Ok(None);
    };
    // the two points on each surface; on the surface whose seam the curve crosses, `stop` on
    // the seam's side the rest runs to `end` from (the side nearer `end`)
    let mut uvs = [[Point2::new(0.0, 0.0); 2]; 2];
    for (slot, ((surface, domain), crosses)) in
        uvs.iter_mut().zip(surfaces.into_iter().zip(crossed))
    {
        let mut dropped = [Point2::new(0.0, 0.0); 2];
        for (uv, p) in dropped.iter_mut().zip([stop, end]) {
            let d = surface.drop_point::<NoObject>(k, p, domain, &DropPointOptions::default())?;
            if !d.success || surface.evaluate_point(k, d.result_uv)?.distance(p) > near {
                return Ok(None);
            }
            *uv = d.result_uv;
        }
        if crosses {
            let [at, to] = &mut dropped;
            for (param, along_u) in [(SurfParamType::U, true), (SurfParamType::V, false)] {
                if !surface.is_closed(k, domain, param, None, false)?.0 {
                    continue;
                }
                let (lo, hi) = if along_u {
                    (domain.u_interval().min(), domain.u_interval().max())
                } else {
                    (domain.v_interval().min(), domain.v_interval().max())
                };
                let seam = if along_u {
                    Point2::new(lo, at.y)
                } else {
                    Point2::new(at.x, lo)
                };
                if surface.evaluate_point(k, seam)?.distance(stop) > approx_tol {
                    continue;
                }
                let toward = if along_u { to.x } else { to.y };
                let side = if toward - lo <= hi - toward { lo } else { hi };
                if along_u {
                    at.x = side;
                } else {
                    at.y = side;
                }
            }
        }
        *slot = dropped;
    }
    let [uvs1, uvs2] = &uvs;
    let Some(pi) = ignore_status(surf1.point_based_surface_intersect(
        k,
        domain1,
        surf2,
        domain2,
        uvs1,
        uvs2,
        [false, false],
        [Some(dir), end_dir],
        Some(ssi_tol),
        Some(PI / 6.0),
    ))?
    else {
        return Ok(None);
    };
    let Some(rest) = pi.curve_3d else {
        return Ok(None);
    };
    let rest_ivl = rest.natural_interval();
    if rest.evaluate_point(k, rest_ivl.min())?.distance(stop) >= near
        || rest.evaluate_point(k, rest_ivl.max())?.distance(end) >= near
    {
        return Ok(None);
    }
    if from_start {
        return Ok(Some(SrfSrfCurves {
            curve_3d: Some(rest),
            uv_curve1: pi.surface1_uv_curve,
            uv_curve2: pi.surface2_uv_curve,
        }));
    }
    joined_across_seam(k, [traced, &rest], crossed, surfaces, approx_tol)
}

/// Not upstream (solidcore-native, #21416): which of the two `surfaces` is closed with its
/// seam through `at` (`on_closed_seam`), where exactly one is: a curve crossing that seam at
/// `at` has no UV curve on it, and its UV curve on the other surface is whole. `None` where
/// neither or both are.
///
/// # Errors
/// Those of the seam tests.
fn crossed_seam(
    k: &Kernel,
    at: Point3,
    surfaces: [(&Surface, &Extent2d); 2],
    tol: f64,
) -> Result<Option<[bool; 2]>> {
    let crossed = seams_through(k, at, surfaces, tol)?;
    let [on1, on2] = crossed;
    Ok((on1 != on2).then_some(crossed))
}

/// Not upstream (solidcore-native): for each of the two `surfaces`, whether it is closed with its
/// seam through `at` ([`on_closed_seam`]).
///
/// # Errors
/// Those of the seam tests.
pub fn seams_through(
    k: &Kernel,
    at: Point3,
    surfaces: [(&Surface, &Extent2d); 2],
    tol: f64,
) -> Result<[bool; 2]> {
    let [(surf1, domain1), (surf2, domain2)] = surfaces;
    Ok([
        on_closed_seam(k, surf1, domain1, Some(at), tol)?,
        on_closed_seam(k, surf2, domain2, Some(at), tol)?,
    ])
}

/// Not upstream (solidcore-native, solidcraft#27122): whether a trace of the intersection of
/// `surfaces` that stopped at `stop` stopped there only because it reached the seam of one of
/// them ([`crossed_seam`]), its domain's side, while `end` lies off that seam
/// ([`on_closed_seam`], both within `tol`): the curve then has a piece still to run across the
/// seam to `end`, however near `end` the seam passes. A trace stops at a closed surface's seam
/// wherever the curve crosses it; that `end` lies within the trace's end allowance
/// (`100 * tol`) of that point does not make it the curve's end (a round's end on a cone that
/// crosses the cone's seam 0.0033 from the rail's end, solidcraft#27122, was taken whole and
/// its edge stopped short of its vertex).
///
/// `false` where `stop` is on no such seam or on both surfaces' seams, and where `end` is on
/// the seam too. Also `false` where that surface does not take `end` (its drop fails or lands
/// more than `100 * tol` from it), and where `stop` is a point the seam's closed direction
/// shrinks to (a cone's apex, a sphere's pole: every point of that direction is on the seam
/// there, so the trace did not stop at the domain's side). The trace is then the curve, as
/// before.
///
/// # Errors
/// Those of the seam tests, the drops and the evaluations.
pub fn stops_short_at_seam(
    k: &Kernel,
    stop: Point3,
    end: Point3,
    surfaces: [(&Surface, &Extent2d); 2],
    tol: f64,
) -> Result<bool> {
    let Some(crossed) = crossed_seam(k, stop, surfaces, tol)? else {
        return Ok(false);
    };
    for ((surface, domain), crosses) in surfaces.into_iter().zip(crossed) {
        if !crosses {
            continue;
        }
        let dropped =
            surface.drop_point::<NoObject>(k, end, domain, &DropPointOptions::default())?;
        if !dropped.success
            || surface.evaluate_point(k, dropped.result_uv)?.distance(end) > 100.0 * tol
            || at_closed_pole(k, surface, domain, stop, tol)?
            || on_closed_seam(k, surface, domain, Some(end), tol)?
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Not upstream (solidcore-native, solidcraft#27122): whether `p` lies where a closed direction
/// of `surface` over `domain` shrinks to one point (a cone's apex, a sphere's pole): the points
/// of that direction's iso-line through `p` a quarter, half and three quarters round from `p`'s
/// own all lie within `tol` of `p`. One of them farther than `tol` proves the iso-line is not
/// one point there; a closed iso-line that only crosses itself at `p` (a figure eight, which
/// meets `p` again halfway round) is not taken for a pole. `false` for a surface closed in
/// neither direction and for a point the surface does not take.
///
/// The kernel's whole-iso-line classifier (`eval::collapse`) reads the evaluator's surfaces
/// (`eval::SurfaceEval`), not the kernel surfaces a trace runs on (procedural blends, offsets,
/// revolutions): none of those converts to it here. A point wrongly answered a pole only keeps
/// the trace the whole curve, as before solidcraft#27122 ([`stops_short_at_seam`]).
///
/// # Errors
/// Those of the closure tests, the drop (but its not finding the point) and the evaluations.
pub fn at_closed_pole(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    p: Point3,
    tol: f64,
) -> Result<bool> {
    let closed_u = surface
        .is_closed(k, domain, SurfParamType::U, None, false)?
        .0;
    let closed_v = surface
        .is_closed(k, domain, SurfParamType::V, None, false)?
        .0;
    if !closed_u && !closed_v {
        return Ok(false);
    }
    let dropped = surface.drop_point::<NoObject>(k, p, domain, &DropPointOptions::default())?;
    if !dropped.success {
        return Ok(false);
    }
    let uv = dropped.result_uv;
    let (u, v) = (domain.u_interval(), domain.v_interval());
    // `x` moved `turn` of the period `hi - lo` on, wrapped back into the domain
    let round = |x: f64, lo: f64, hi: f64, turn: f64| {
        let y = x + turn * (hi - lo);
        if y > hi {
            y - (hi - lo)
        } else {
            y
        }
    };
    for (closed, along_u) in [(closed_u, true), (closed_v, false)] {
        if !closed {
            continue;
        }
        let mut collapsed = true;
        for turn in [0.25, 0.5, 0.75] {
            let at = if along_u {
                Point2::new(round(uv.x, u.min(), u.max(), turn), uv.y)
            } else {
                Point2::new(uv.x, round(uv.y, v.min(), v.max(), turn))
            };
            if surface.evaluate_point(k, at)?.distance(p) > tol {
                collapsed = false;
                break;
            }
        }
        if collapsed {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Not upstream (solidcore-native, #21416): whether `pieces`, the first ending where the second
/// starts (within `100 * approx_tol`), are one branch of the intersection of `surfaces` run on
/// through their meeting point, proved from the surfaces' definitions:
/// - the meeting point is a regular point of the intersection: the surfaces' normal cones over
///   a ball holding both pieces' ends there and the intersection's points they stand for (each
///   within `approx_tol` of its piece, so the ball is no wider: its radius gives the turn below
///   no more room than the pieces' own fit) prove the surfaces cross, never tangent, at every
///   point of both in it ([`crossing_line_in_ball`]), so no branch point, touch point or
///   tangent curve lies there (docs/ssi.md §4.4, §8 item 7) and the intersection is one smooth
///   curve through it, along `n1 x n2`;
/// - the pieces' tangents there agree in direction along it: the intersection's tangent line
///   lies within the angle of sine `spread` of the crossing line `L` everywhere in the ball, so
///   oriented along `L` it is one direction `T` there; a tangent `t` with `|t . L| > spread |t|`
///   (rounding included) lies within a quarter turn less that angle of `L` or `-L`, so within
///   a quarter turn of `T` or `-T`. Both pieces' tangents on the side of `T`, or both on the
///   side of `-T`, run the branch one way through the point: neither turns back over the other
///   nor runs off across it;
/// - and neither kinks there: the branch's tangent line turns by less than twice the angle of
///   sine `spread` over the ball, so the two tangents, rounding included, are no further apart
///   than that and the kernel's angle tolerance ([`ANG_TOL_RAD`]) for the pieces' own fit.
///
/// `false` where either is not proved: a surface of a kind without a closed-form normal cone,
/// normals parallel or nearly so at the point (a branch point, where both branches end, or a
/// touch point), a piece turning back, a tangent too far across the branch, a kink, or a tangent
/// not finite. The pieces are then not joined, and the search
/// is left as it was.
///
/// # Errors
/// Those of the evaluations.
pub fn continues_across(
    k: &Kernel,
    pieces: [&Curve; 2],
    surfaces: [(&Surface, &Extent2d); 2],
    approx_tol: f64,
) -> Result<bool> {
    let [first, second] = pieces;
    let [(surf1, _), (surf2, _)] = surfaces;
    // each piece's point and tangent at the meeting point: the first's end, the second's start
    let mut ends = [(Point3::ZERO, Vec3::ZERO); 2];
    for (slot, (piece, at_end)) in ends.iter_mut().zip([(first, true), (second, false)]) {
        let ivl = piece.natural_interval();
        let t = if at_end { ivl.max() } else { ivl.min() };
        let d = piece.evaluate(k, t, 1, at_end, true)?;
        let (Some(&p), Some(&tangent)) = (d.first(), d.get(1)) else {
            return Ok(false);
        };
        *slot = (p, tangent);
    }
    let [(p, t1), (q, t2)] = ends;
    // the ball holds both ends and the intersection's points within `approx_tol` of them, and no
    // more: its spread is the turn allowed below, so a wider ball would pass a kink (#21959 review)
    let radius = (p.distance(q) + approx_tol) * (1.0 + gamma(2));
    if !radius.is_finite() {
        return Ok(false);
    }
    let Some(CrossingLine { line, spread }) = crossing_line_in_ball(surf1, surf2, p, radius) else {
        return Ok(false);
    };
    // the side of the branch's direction a tangent lies on, where its component along the line
    // is beyond the spread and the rounding of the dot product with a unit vector
    let heading = |t: Vec3| {
        let along = t.dot(line);
        let len = t.length();
        (along.is_finite() && len.is_finite() && along.abs() > (spread + gamma(8)) * len)
            .then_some(along > 0.0)
    };
    if !matches!((heading(t1), heading(t2)), (Some(a), Some(b)) if a == b) {
        return Ok(false);
    }
    // the angle between the tangents, read high by its rounding
    let between = det::atan2(t1.cross(t2).length(), t1.dot(t2)) * (1.0 + gamma(8)) + gamma(8);
    let turn = 2.0 * det::asin(spread) + ANG_TOL_RAD;
    Ok(between.is_finite() && between <= turn)
}

/// Not upstream (solidcore-native, #21416): the two pieces of an intersection curve on either
/// side of the seam of one of its surfaces (`crossed`, [`crossed_seam`]), the first ending where
/// the second starts, joined as one B-spline curve. On the surface whose seam it crosses its UV
/// image is no one curve on the surface's domain, so it has none there, as a curve run through
/// a closed candidate's closure has none (`on_closed_seam`): the merge cuts the curve at the
/// seam where it meets the face. On the other surface its UV curve is the joined curve dropped
/// onto it. `None` where the pieces are not proved one curve through their meeting point
/// ([`continues_across`]), where a piece is not a B-spline curve (no curve of the
/// intersectors') or the joined curve does not drop onto that other surface: the pieces then
/// stay what they were.
///
/// # Errors
/// Those of the evaluations, the join and the drop.
fn joined_across_seam(
    k: &Kernel,
    pieces: [&Curve; 2],
    crossed: [bool; 2],
    surfaces: [(&Surface, &Extent2d); 2],
    approx_tol: f64,
) -> Result<Option<SrfSrfCurves>> {
    if !continues_across(k, pieces, surfaces, approx_tol)? {
        return Ok(None);
    }
    let [first, second] = pieces;
    let (Some(first), Some(second)) = (b_spline_base(first), b_spline_base(second)) else {
        return Ok(None);
    };
    let mut pieces = [first.clone(), second.clone()];
    // each piece's parameters as long as the piece, so the joined curve runs on through the
    // seam at about the speed it had (pieces of the intersectors' own parameters can differ
    // in speed many times, and the joined curve's UV images would nearly stop there)
    let mut from = 0.0;
    for piece in &mut pieces {
        let curve = Curve::from(piece.clone());
        let length = curve
            .approximate_length(k, &curve.natural_interval(), 5, false)?
            .0;
        if length.is_nan() || length <= 0.0 {
            return Ok(None);
        }
        piece.edit_parameterization(&Extent1d::from_min_max(from, from + length))?;
        from += length;
    }
    let curve_3d = Curve::from(BSplineCurve::create_by_joining(&mut pieces, None)?);
    let joined_ivl = curve_3d.natural_interval();
    let mut uv = [None, None];
    for (slot, ((surface, domain), crosses)) in uv.iter_mut().zip(surfaces.into_iter().zip(crossed))
    {
        if crosses {
            continue;
        }
        let dropped = surface_drop_curve(k, surface, domain, &curve_3d, &joined_ivl, approx_tol)?;
        let Some(c) = dropped.into_iter().next() else {
            return Ok(None);
        };
        *slot = Some(c);
    }
    let [uv_curve1, uv_curve2] = uv;
    Ok(Some(SrfSrfCurves {
        curve_3d: Some(curve_3d),
        uv_curve1,
        uv_curve2,
    }))
}

/// Not upstream (solidcore-native, #21416): of the general intersection's `candidates`, none
/// through both `start` and `end`, two that are one curve cut at the seam of a closed surface
/// (the intersectors trace within their surfaces' domains, which end at a closed surface's
/// seam): one through `start` with an end on that seam where the other, through `end`, has an
/// end too. The piece of each between its point and the seam, joined ([`joined_across_seam`]).
/// `None` where no two candidates are.
///
/// Also two that are one curve cut on no seam (#36541): the closed form of a plane's section of
/// a sphere or an oblique cylinder is a whole circle or ellipse, and trimmed to the plane's
/// domain it is cut where its own angle starts too, a point of the curve like any other. Its
/// halves are joined the same way, with a UV curve on both surfaces. A point on both surfaces'
/// seams is left as it was.
///
/// # Errors
/// Those of the drops, trims, reversals, the seam tests and the join.
pub fn candidates_across_seam(
    k: &Kernel,
    candidates: &[Candidate],
    start: Point3,
    end: Point3,
    surfaces: [(&Surface, &Extent2d); 2],
    approx_tol: f64,
) -> Result<Option<SrfSrfCurves>> {
    let near = 100.0 * approx_tol;
    // the piece of `c` from the point `from` to `to`, oriented that way; `None` where either
    // point is not on it or they drop to one parameter
    let piece = |c: &Curve, from: Point3, to: Point3| -> Result<Option<Curve>> {
        let ivl = c.natural_interval();
        let mut params = [0.0; 2];
        for (t, p) in params.iter_mut().zip([from, to]) {
            let d = c.drop_point(
                k,
                &ivl,
                p,
                None,
                approx_tol,
                None,
                SolverOperation::Intersect,
            )?;
            if !d.success {
                return Ok(None);
            }
            *t = d.parameter;
        }
        let [a, b] = params;
        if a == b {
            return Ok(None);
        }
        let mut part = c.clone();
        let mut span = Extent1d::from_min_max(a.min(b), a.max(b));
        part.trim(k, &mut span, TrimMode::Notify)?;
        if a > b {
            let _ = part.reverse_parameterization(k, &span)?;
        }
        Ok(Some(part))
    };
    for (i, a) in candidates.iter().enumerate() {
        let a_ivl = a.curve_3d.natural_interval();
        for t in [a_ivl.min(), a_ivl.max()] {
            let seam = a.curve_3d.evaluate_point(k, t)?;
            if seam.distance(start) < near || seam.distance(end) < near {
                continue;
            }
            let crossed = seams_through(k, seam, surfaces, approx_tol)?;
            if crossed == [true, true] {
                continue;
            }
            for (j, b) in candidates.iter().enumerate() {
                if i == j {
                    continue;
                }
                let b_ivl = b.curve_3d.natural_interval();
                let mut meets = false;
                for u in [b_ivl.min(), b_ivl.max()] {
                    meets |= b.curve_3d.evaluate_point(k, u)?.distance(seam) < near;
                }
                if !meets {
                    continue;
                }
                let (Some(first), Some(second)) = (
                    piece(&a.curve_3d, start, seam)?,
                    piece(&b.curve_3d, seam, end)?,
                ) else {
                    continue;
                };
                if let Some(joined) =
                    joined_across_seam(k, [&first, &second], crossed, surfaces, approx_tol)?
                {
                    return Ok(Some(joined));
                }
            }
        }
    }
    Ok(None)
}

/// The face-aware surface cache context of a [`srf_srf_intersection_with_context`]: the
/// caller's context and the two surfaces' handles in it (a face's surface is named
/// by its face, so its trimmed surface cache is made with the face's boundary, as
/// upstream's `smsurf_GetSurfaceCache` of a face-owned surface does).
pub type SrfSrfContext<'a> = (
    &'a mut dyn SurfaceSolveContext<CacheObject>,
    [Option<CacheObject>; 2],
);

/// [`srf_srf_intersection`] whose general surface/surface intersection runs through the
/// caller's face-aware cache `context` (`None`: as [`srf_srf_intersection`]).
///
/// # Errors
///
/// As [`srf_srf_intersection`], and those of the context's cache preparation.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)] // one upstream routine
pub fn srf_srf_intersection_with_context(
    k: &Kernel,
    start: Option<Point3>,
    end: Option<Point3>,
    opt_dir: Option<&mut Vec3>,
    opt_end_dir: Option<Vec3>,
    surf1: &Surface,
    surf2: &Surface,
    approx_tol: f64,
    angle_tol: f64,
    opts: SrfSrfOptions,
    context: Option<SrfSrfContext<'_>>,
) -> Result<SrfSrfCurves> {
    // SmApproxTol3d dApproxTol: the double converts at the call
    let approx_tol = approx_tol3d(k, approx_tol);
    // the intersection is to `approx_tol`: a blend by its definition whose net's bound is
    // within it evaluates as its net (#2510)
    let _scope = NetScope::within(k, approx_tol);
    // the direction the curve leaves its start in, as given (the two-point intersector
    // below unitises it in place)
    let start_dir = opt_dir.as_deref().copied();
    // Not upstream: the wanted curve's own heading at the start, with
    // `closed_by_start_direction`
    let wanted_heading = start_dir
        .filter(|_| opts.closed_by_start_direction)
        .map(|dir| Heading {
            dir,
            cos_tol: if opts.heading_side_only {
                0.0
            } else {
                det::cos(angle_tol)
            },
        });

    // surface and surf/surf intersection locals
    let mut curves_3d: Vec<Curve> = Vec::new();
    let mut surface1_uv_curves: Vec<Option<Curve>> = Vec::new();
    let mut surface2_uv_curves: Vec<Option<Curve>> = Vec::new();

    let domain1 = surf1.natural_uv_domain_with_nurb(k)?;
    let domain2 = surf2.natural_uv_domain_with_nurb(k)?;
    // GetNaturalUVDomain makes a plane's NURB in place (through a const cast) and keeps
    // it; the port's query does not, so the routine continues on such copies
    let surf1 = &*with_lazy_nurb(surf1);
    let surf2 = &*with_lazy_nurb(surf2);

    let ssi_tol = approx_tol;

    // find intersection endPoints from naturalBoundary/Surface intersections
    let use_surface_edges = [true, true];

    // See if we have analytic cases (their status is ignored)
    let push = |r: Option<(bool, SurfaceIntersection)>,
                swap: bool,
                c3: &mut Vec<Curve>,
                u1: &mut Vec<Option<Curve>>,
                u2: &mut Vec<Option<Curve>>| {
        // A surface of extrusion lying in the plane answers its coincident patch's
        // boundary; that is no section curve, so this search goes on to the paths
        // below as it did when the special case asked for more.
        let r = r.filter(|(_, xs)| {
            !xs.curve_types
                .contains(&crate::surface::surface::p2::TsectCurveType::RegionBoundary)
        });
        if let Some((_, xs)) = r {
            c3.extend(xs.curves_3d);
            if swap {
                u2.extend(xs.surface1_uv_curves);
                u1.extend(xs.surface2_uv_curves);
            } else {
                u1.extend(xs.surface1_uv_curves);
                u2.extend(xs.surface2_uv_curves);
            }
        }
    };
    if let SurfaceKind::Plane(plane) = surf1.kind() {
        // get planar intersection
        // (the plane override's warning was its status, so it drops the result too)
        let r = ignore_status(
            surf2
                .intersect_with_plane(
                    k,
                    &domain2,
                    plane,
                    &domain1,
                    use_surface_edges,
                    Some(ssi_tol),
                    Some(angle_tol),
                )
                .and_then(stop_on_warning),
        )?;
        push(
            r,
            true,
            &mut curves_3d,
            &mut surface1_uv_curves,
            &mut surface2_uv_curves,
        );
    } else if let SurfaceKind::Plane(plane) = surf2.kind() {
        // get planar intersection
        // (the plane override's warning was its status, so it drops the result too)
        let r = ignore_status(
            surf1
                .intersect_with_plane(
                    k,
                    &domain1,
                    plane,
                    &domain2,
                    use_surface_edges,
                    Some(ssi_tol),
                    Some(angle_tol),
                )
                .and_then(stop_on_warning),
        )?;
        push(
            r,
            false,
            &mut curves_3d,
            &mut surface1_uv_curves,
            &mut surface2_uv_curves,
        );
    }

    // The fork's sm_SurfacePlaneCurve: a surface and a plane between two given points that lie
    // on both, where they cross: the plane goes on as itself past the face it was made for, so
    // its domain does not end the curve. A flat surface meets the plane in a line, which the
    // analytic intersector gives exactly. Points off a surface, and an end where the surface
    // touches the plane, are met by the intersectors below. A round of touch circles needs it
    // (#2704): its end section leaves the end face's plane, so its side curve is this one.
    let mut plane_curve_fallback = false;
    if curves_3d.is_empty() {
        let plane_first = matches!(surf1.kind(), SurfaceKind::Plane(_));
        if let (Some(start_pnt), Some(end_pnt), true) = (
            start,
            end,
            plane_first != matches!(surf2.kind(), SurfaceKind::Plane(_)),
        ) {
            let (surface, plane) = if plane_first {
                (surf2, surf1)
            } else {
                (surf1, surf2)
            };
            // a curve between two points: ends that coincide are no such curve
            if start_pnt.distance(end_pnt) > approx_tol
                && !surface.is_planar(k, approx_tol)?.is_planar
                && ends_on_both(k, [surf1, surf2], [start_pnt, end_pnt], approx_tol)?
            {
                match surface_plane_curve(
                    k,
                    surface,
                    plane,
                    start_pnt,
                    end_pnt,
                    opt_dir.as_deref().copied(),
                    approx_tol,
                    angle_tol,
                ) {
                    Ok(c) => {
                        // Not upstream: with `closed_by_start_direction`, a curve that does not
                        // leave the start along its heading is passed over (the intersectors below
                        // go on)
                        let headed = match wanted_heading {
                            Some(h) => leaves_along(k, &c.curve_3d, h)?,
                            None => true,
                        };
                        if headed {
                            let (uv1, uv2) = if plane_first {
                                (c.uv_plane, c.uv_surface)
                            } else {
                                (c.uv_surface, c.uv_plane)
                            };
                            return Ok(SrfSrfCurves {
                                curve_3d: Some(c.curve_3d),
                                uv_curve1: Some(uv1),
                                uv_curve2: Some(uv2),
                            });
                        }
                    }
                    // Recoverable plane-curve failures fall back to the intersectors below;
                    // `PlaneCurveLeavesDomain` and non-recoverable errors propagate immediately
                    // so `opt_dir` is never perturbed by a failing fallback.
                    Err(err)
                        if matches!(
                            err.blend_failure(),
                            Some(
                                BlendFailure::PlaneCurveTouches { .. }
                                    | BlendFailure::PlaneCurveEndOff { .. }
                                    | BlendFailure::PlaneCurveStepVanished { .. }
                                    | BlendFailure::PlaneCurveFitCap { .. }
                            )
                        ) =>
                    {
                        plane_curve_fallback = true;
                    }
                    Err(err) => return Err(err),
                }
            }
        }
    }

    // Use two-pts intersector (pOptDir is a required argument of it).
    if curves_3d.is_empty() && !opts.skip_two_pnts_intersection {
        if let (Some(start_pnt), Some(dir)) = (start, opt_dir) {
            // A point that drops onto neither surface is no curve here: the call answers
            // `None`, not an error. Upstream also ignores the call's other statuses (an
            // error here just means that it couldn't find a solution), so the intersector's
            // own failures still mean "no curve" and the search goes on below.
            let mut fallback_dir = *dir;
            let start_dir = *dir;
            let r = ignore_status(two_pnts_intersection(
                k,
                start_pnt,
                end,
                if plane_curve_fallback {
                    &mut fallback_dir
                } else {
                    dir
                },
                opt_end_dir,
                surf1,
                surf2,
                ssi_tol,
            ))?
            .flatten();
            if let Some(pi) = r {
                if plane_curve_fallback {
                    *dir = fallback_dir;
                }
                // Not upstream: with `closed_by_start_direction`, a curve that does not leave
                // the start along its heading is passed over
                let mut traced = pi.curve_3d;
                if let (Some(c), Some(h)) = (traced.as_ref(), wanted_heading) {
                    if !leaves_along(k, c, h)? {
                        traced = None;
                    }
                }
                if let Some(curve_3d) = traced {
                    let uv1 = pi.surface1_uv_curve;
                    let uv2 = pi.surface2_uv_curve;

                    // skip cases where pEndV was not given
                    let Some(end_pnt) = end else {
                        return Ok(SrfSrfCurves {
                            curve_3d: Some(curve_3d),
                            uv_curve1: uv1,
                            uv_curve2: uv2,
                        });
                    };

                    // Check start and end points vs. given points.
                    let trim_ivl = curve_3d.natural_interval();
                    let p1 = curve_3d.evaluate_point(k, trim_ivl.min())?;
                    let p2 = curve_3d.evaluate_point(k, trim_ivl.max())?;
                    let at_start = p1.distance(start_pnt) < 100.0 * approx_tol;
                    let near_end = p2.distance(end_pnt) < 100.0 * approx_tol;
                    // Not upstream (solidcraft#27122): a trace that stopped on the seam of a
                    // closed surface the end does not lie on stopped at its domain's side, short
                    // of the end however near the end it stopped; it runs on across the seam
                    // below. Asked only of a trace that stopped more than `approx_tol` from the
                    // end (one that reached it is the curve). A seam test that fails, or that
                    // the kernel cannot run (unported), leaves the trace the whole curve, as
                    // before; a cancellation or spent work budget is passed on.
                    let short_at_seam = at_start
                        && near_end
                        && p2.distance(end_pnt) > approx_tol
                        && match stops_short_at_seam(
                            k,
                            p2,
                            end_pnt,
                            [(surf1, &domain1), (surf2, &domain2)],
                            approx_tol,
                        ) {
                            Ok(short) => short,
                            Err(e)
                                if e.is_unported_or_cancelled()
                                    && !matches!(e, SolidError::Unported { .. }) =>
                            {
                                return Err(e)
                            }
                            Err(_) => false,
                        };
                    if at_start && near_end && !short_at_seam {
                        return Ok(SrfSrfCurves {
                            curve_3d: Some(curve_3d),
                            uv_curve1: uv1,
                            uv_curve2: uv2,
                        });
                    }

                    // Not upstream (#21416): a trace from the start stops where it reaches the
                    // seam of a closed surface, its domain's side; the curve runs on across the
                    // seam, traced from the seam's other side to the end
                    if at_start {
                        // (a failure of the continuation leaves the trace a candidate)
                        if let Some(across) = ignore_status(on_across_closed_seam(
                            k,
                            &curve_3d,
                            p2,
                            end_pnt,
                            short_at_seam,
                            start_dir,
                            opt_end_dir,
                            [(surf1, &domain1), (surf2, &domain2)],
                            ssi_tol,
                            approx_tol,
                        ))?
                        .flatten()
                        {
                            return Ok(across);
                        }
                    }

                    // (#27122) a trace stopped at a seam near the end whose run on across it is
                    // not proved one curve (`joined_across_seam`) is the curve, as before
                    if short_at_seam {
                        return Ok(SrfSrfCurves {
                            curve_3d: Some(curve_3d),
                            uv_curve1: uv1,
                            uv_curve2: uv2,
                        });
                    }

                    // Got a result, but apparently not the whole curve
                    curves_3d.push(curve_3d);
                    surface1_uv_curves.push(uv1);
                    surface2_uv_curves.push(uv2);
                }
            }
        }
    }

    // general surf/surf intersector
    if curves_3d.is_empty() {
        let mut context = context;
        let xs = if let Some((context, handles)) = context.as_mut() {
            surf1.global_surface_intersect_with_context(
                k,
                *handles,
                &mut **context,
                &domain1,
                surf2,
                &domain2,
                [true, true],
                Some(ssi_tol),
                Some(angle_tol),
            )?
        } else {
            surf1.global_surface_intersect(
                k,
                &domain1,
                surf2,
                &domain2,
                [true, true],
                Some(ssi_tol),
                Some(angle_tol),
            )?
        };
        // The plane / extrusion dispatch answers an extrusion lying in the plane with
        // its coincident region's boundary, no section curve (as for the special cases
        // above): the general intersection, as that dispatch ran when the special case
        // asked for more (with its tolerance: the plane's dispatch passes it on, the
        // extrusion's converts it).
        let plane_extrusion = match (surf1.kind(), surf2.kind()) {
            (SurfaceKind::Plane(_), SurfaceKind::SurfOfExtrusion(_)) => Some(Some(ssi_tol)),
            (SurfaceKind::SurfOfExtrusion(_), SurfaceKind::Plane(_)) => {
                Some(Some(approx_tol3d(k, ssi_tol)))
            }
            _ => None,
        };
        let region = xs
            .curve_types
            .contains(&crate::surface::surface::p2::TsectCurveType::RegionBoundary);
        let xs = match plane_extrusion {
            Some(tol) if region => crate::surface::surface::p2::base_global_surface_intersect_in(
                k,
                surf1,
                &domain1,
                surf2,
                &domain2,
                [true, true],
                tol,
                Some(angle_tol),
                context.map(|(solver, handles)| {
                    crate::surface::surface::p1::SurfaceIntersectContext { solver, handles }
                }),
            )?,
            _ => xs,
        };
        curves_3d.extend(xs.curves_3d);
        surface1_uv_curves.extend(xs.surface1_uv_curves);
        surface2_uv_curves.extend(xs.surface2_uv_curves);
    }

    // Check every surf/surf intersection solution
    let mut best_dist = NO_CURVE;
    let mut best_len = NO_CURVE;
    let mut min_dist = BIG_DOUBLE;
    let mut max_len = 0.0;
    let mut candidates: Vec<Candidate> = Vec::new();
    // Not upstream: a candidate through the points was passed over for its heading
    let mut headed_away = false;
    let mut uv1_iter = surface1_uv_curves.into_iter();
    let mut uv2_iter = surface2_uv_curves.into_iter();
    for (crv_index, mut new_3d_curve) in curves_3d.into_iter().enumerate() {
        let mut new_uv_curve1 = uv1_iter.next().flatten();
        let mut new_uv_curve2 = uv2_iter.next().flatten();
        let mut trim_ivl = new_3d_curve.natural_interval();
        let mut param1 = 0.0;
        let mut param2 = 0.0;
        let mut reverse_curves = false;
        let mut success = true;

        // drop StartPoint to curve within dApproxTol
        if let Some(start_pnt) = start {
            let d = new_3d_curve.drop_point(
                k,
                &trim_ivl,
                start_pnt,
                None,
                approx_tol,
                None,
                SolverOperation::Intersect,
            )?;
            success = d.success;
            param1 = d.parameter;
        }

        // drop EndPoint to curve within dApproxTol
        if success {
            if let Some(end_pnt) = end {
                let d = new_3d_curve.drop_point(
                    k,
                    &trim_ivl,
                    end_pnt,
                    None,
                    approx_tol,
                    None,
                    SolverOperation::Intersect,
                )?;
                success = d.success;
                param2 = d.parameter;
            }
        }

        // skip curves that are not close to endPoints (deleted with the others)
        if !success {
            candidates.push(Candidate {
                curve_3d: new_3d_curve,
                uv_curve1: new_uv_curve1,
                uv_curve2: new_uv_curve2,
                through: None,
            });
            continue;
        }

        // Not upstream: on a closed curve, the curve between the points that leaves the start
        // in the start direction, when the caller asks for it (`closure_ends`); a candidate
        // with no way between them that does is passed over as one off the points is
        let mut through = None;
        if let (Some(start_pnt), Some(end_pnt), Some(heading)) = (start, end, wanted_heading) {
            match closure_ends(
                k,
                &new_3d_curve,
                &trim_ivl,
                [start_pnt, end_pnt],
                [param1, param2],
                heading,
                approx_tol,
            )? {
                None => {
                    headed_away = true;
                    candidates.push(Candidate {
                        curve_3d: new_3d_curve,
                        uv_curve1: new_uv_curve1,
                        uv_curve2: new_uv_curve2,
                        through: None,
                    });
                    continue;
                }
                Some(ClosureEnds::Span(from, to)) => (param1, param2) = (from, to),
                Some(ClosureEnds::Through(from, to)) => {
                    // its UV curves are made by `DropCurve` below, as missing ones are
                    let closure = new_3d_curve.evaluate_point(k, trim_ivl.min())?;
                    new_3d_curve = through_closure(k, &new_3d_curve, &trim_ivl, from, to)?;
                    new_uv_curve1 = None;
                    new_uv_curve2 = None;
                    trim_ivl = new_3d_curve.natural_interval();
                    through = Some(closure);
                }
            }
        }

        // when given an endPoint - trim intersection curves to endPoints
        if end.is_some() && through.is_none() {
            // see if intersection curve needs to be reversed
            if param1 > param2 {
                reverse_curves = true;
                std::mem::swap(&mut param1, &mut param2);
            }
            // SetMinMax's status is ignored upstream
            if trim_ivl.set_min_max(param1, param2).is_err() {
                // the interval stays as it was
            }
            new_3d_curve.trim(k, &mut trim_ivl, TrimMode::Notify)?;
            if let Some(c) = new_uv_curve1.as_mut() {
                c.trim(k, &mut trim_ivl, TrimMode::Notify)?;
            }
            if let Some(c) = new_uv_curve2.as_mut() {
                c.trim(k, &mut trim_ivl, TrimMode::Notify)?;
            }
        }

        // when reversing curves - reverse curve parameterizations
        if reverse_curves {
            trim_ivl = new_3d_curve.reverse_parameterization(k, &trim_ivl)?;
            if let Some(c) = new_uv_curve1.as_mut() {
                trim_ivl = c.reverse_parameterization(k, &trim_ivl)?;
            }
            if let Some(c) = new_uv_curve2.as_mut() {
                trim_ivl = c.reverse_parameterization(k, &trim_ivl)?;
            }
        }

        // If no pStartV or pEndV, see if we were given a reference point.
        if start.is_none() && end.is_none() {
            if let Some(ref_point) = opts.ref_point {
                let d = new_3d_curve.drop_point(
                    k,
                    &trim_ivl,
                    ref_point,
                    None,
                    approx_tol,
                    None,
                    SolverOperation::Minimize,
                )?;
                // save the best curve seen - best = closest to reference point
                if d.success && d.distance < min_dist {
                    min_dist = d.distance;
                    best_dist = crv_index;
                }
            }
        }

        // save the best curve seen - best = longest that is close to points
        let crv_len = new_3d_curve
            .approximate_length(k, &new_3d_curve.natural_interval(), 5, false)?
            .0;
        if crv_len > max_len {
            max_len = crv_len;
            best_len = crv_index;
        }
        candidates.push(Candidate {
            curve_3d: new_3d_curve,
            uv_curve1: new_uv_curve1,
            uv_curve2: new_uv_curve2,
            through,
        });
    }

    // error: didn't find a curve within tol of endPoints
    if best_dist == NO_CURVE && best_len == NO_CURVE {
        // Not upstream (#21416, #36541): one curve the intersectors cut at a closed surface's
        // seam, or where a closed section's own angle starts
        // (with a heading only by its side, and kept where the joined curve leaves on it)
        let pairs = wanted_heading.is_none() || opts.heading_side_only;
        if let (Some(start_pnt), Some(end_pnt), true) = (start, end, pairs) {
            // (a failure of the pairing leaves the search empty, as it was)
            if let Some(across) = ignore_status(candidates_across_seam(
                k,
                &candidates,
                start_pnt,
                end_pnt,
                [(surf1, &domain1), (surf2, &domain2)],
                approx_tol,
            ))?
            .flatten()
            {
                let headed = match (wanted_heading, across.curve_3d.as_ref()) {
                    (Some(h), Some(c)) => leaves_along(k, c, h)?,
                    (Some(_), None) => false,
                    (None, _) => true,
                };
                if headed {
                    return Ok(across);
                }
                headed_away = true;
            }
        }
        // Not upstream: a curve through the points that heads away from the wanted heading is
        // not the curve the caller asked for, and no other is built in its place
        if headed_away {
            return Err(SolidError::blend(
                OP_SRF_SRF,
                BlendFailure::SrfSrfHeadingNotFollowed,
            ));
        }
        return Err(SolidError::blend(
            OP_SRF_SRF,
            BlendFailure::SrfSrfNoCurveThroughEnds {
                candidates: candidates.len(),
            },
        ));
    }

    // arrive here after finding a longest curve within tol of given endPoints; the
    // other solution curves are dropped
    let best_index = if best_dist < NO_CURVE {
        best_dist
    } else {
        best_len
    };
    let best = candidates
        .into_iter()
        .nth(best_index)
        .ok_or_else(|| defect(OP_SRF_SRF, CANDIDATE_INDEX))?;

    // set output (SM_CAST_PTR to SmBSplineCurve)
    if !is_b_spline_kind(&best.curve_3d) {
        return Err(Failure::new(
            OP_SRF_SRF,
            BlendFailure::IntersectionCurveNotBSpline {
                kind: best.curve_3d.type_string(),
            },
        )
        .with_status(SM_ERR_NULL_POINTER)
        .into_error());
    }
    let curve_3d = best.curve_3d;
    let mut uv_curve1 = best.uv_curve1.filter(is_b_spline_kind);
    let mut uv_curve2 = best.uv_curve2.filter(is_b_spline_kind);
    let trim_ivl = curve_3d.natural_interval();
    // Not upstream: a curve through a closed candidate's closure crosses the seam of a closed
    // surface it lies on (the closure of a plane/cylinder circle is the cylinder's seam), where
    // its UV image is no one curve on the surface's domain: on that surface it has none. Only
    // there: on a surface not closed across the closure's point, a missing UV curve is the
    // drop's failure, as for any other curve (`on_closed_seam`)
    let through = best.through;

    // generate surf1 UVTrimCurve if it's missing (some intersectors don't make them)
    if uv_curve1.is_none() {
        let uv_curves = surface_drop_curve(k, surf1, &domain1, &curve_3d, &trim_ivl, approx_tol)?;
        let first = uv_curves.into_iter().next();
        if first.is_none() && !on_closed_seam(k, surf1, &domain1, through, approx_tol)? {
            return Err(SolidError::blend(
                OP_SRF_SRF,
                BlendFailure::IntersectionCurveHasNoUvCurve { on_second: false },
            ));
        }
        uv_curve1 = first;
    }

    // generate surf2 UVTrimCurve if it's missing
    if uv_curve2.is_none() {
        let uv_curves = surface_drop_curve(k, surf2, &domain2, &curve_3d, &trim_ivl, approx_tol)?;
        let first = uv_curves.into_iter().next();
        if first.is_none() && !on_closed_seam(k, surf2, &domain2, through, approx_tol)? {
            return Err(SolidError::blend(
                OP_SRF_SRF,
                BlendFailure::IntersectionCurveHasNoUvCurve { on_second: true },
            ));
        }
        uv_curve2 = first;
    }

    // all done
    Ok(SrfSrfCurves {
        curve_3d: Some(curve_3d),
        uv_curve1,
        uv_curve2,
    })
}

// ---- fillet vertex calculators -------------------------------------------------------------

/// `(SmFace*)GetPointClassObject()`: the classification object as a face (`None` for
/// `NULL`; another kind of object is [`SolidError::InvalidInput`], upstream casts
/// blindly).
pub fn as_face(obj: Option<EntityRef>, op: &'static str) -> Result<Option<FaceId>> {
    match obj {
        None => Ok(None),
        Some(EntityRef::Face(f)) => Ok(Some(f)),
        Some(_) => Err(SolidError::invalid_input(
            op,
            "classification object is not a face",
        )),
    }
}

/// `(SmEdgeuse*)GetPointClassObject()`, as [`as_face`].
pub fn as_edgeuse(obj: Option<EntityRef>, op: &'static str) -> Result<Option<EdgeuseId>> {
    match obj {
        None => Ok(None),
        Some(EntityRef::Edgeuse(eu)) => Ok(Some(eu)),
        Some(_) => Err(SolidError::invalid_input(
            op,
            "classification object is not an edge use",
        )),
    }
}

/// One rail of a corner, to second order at the common vertex: where the filleted edge leaves the
/// vertex (`point`), its unit direction leaving it (`leaving`), the unit direction in the common
/// face from the edge to the rail (`binormal`), the edge's curvature in the face along it
/// (`curvature`, positive where the edge turns towards the rail), the rail's distance from the
/// edge (`offset`) and the edge's tolerance (`tolerance`).
#[derive(Debug, Clone, Copy)]
pub struct RailAtVertex {
    pub point: Point3,
    pub leaving: Vec3,
    pub binormal: Vec3,
    pub curvature: f64,
    pub offset: f64,
    pub tolerance: f64,
}

impl RailAtVertex {
    /// The rail's point beside the vertex: the edge's point there moved to the rail.
    fn at_vertex(self) -> Point3 {
        self.point + self.binormal * self.offset
    }
}

/// A rail's osculating circle at the vertex in a plane frame, as the generalised circle
/// `k |X - q|^2 - 2 (X - q) . b = 0`: its point at the vertex `q`, the unit normal `b` towards
/// its centre side, its curvature `k` (`0` for a line) and the unit direction it leaves the
/// vertex along (`leaving`).
#[derive(Debug, Clone, Copy)]
struct PlaneRail {
    q: Point2,
    b: Point2,
    k: f64,
    leaving: Point2,
}

impl PlaneRail {
    fn value(self, x: Point2) -> f64 {
        let d = x - self.q;
        self.k * d.dot(d) - 2.0 * d.dot(self.b)
    }
}

/// Where the rails of two rounds meeting at a vertex cross, to second order: each rail is its
/// edge's osculating circle (a line where the edge is straight) offset into the face, the
/// round's contact line with the face for a straight or circular edge on a plane exactly. Of
/// their crossings (two for a circle) the one ahead of the vertex along both rails and nearest
/// their points at the vertex is taken. The other is a ball past an edge's end (#17511) or,
/// where the edges run on tangent at the vertex, behind both. Where no crossing lies ahead
/// along both (a concave corner, whose rails cross behind the vertex, or rails that run on
/// into each other, as round a rim split into arcs) the guess is the midpoint of the rails'
/// points at the vertex, which those rails meet at or next to.
///
/// `closing` is the rail whose round's other face closes to a point at the vertex: its edge
/// and the side edge leave the vertex along one tangent. That round has no face past the
/// vertex to run on along, so the rails cross ahead of the vertex along its rail, where the
/// other round runs on past its edge's end over the side edge (a chamfer's top edge running
/// tangent into a cone's rim). Of two such crossings the nearer is taken; where its rail
/// meets no rail ahead, the midpoint as above.
pub fn rails_crossing(rails: [RailAtVertex; 2], closing: Option<usize>) -> Point3 {
    let [r0, r1] = rails;
    let mid = (r0.at_vertex() + r1.at_vertex()) * 0.5;
    let origin = r0.point;
    let (eu, ev) = (r0.leaving, r0.binormal);
    let to2 = |w: Vec3| Point2::new(w.dot(eu), w.dot(ev));
    let Some(crossings) = rail_crossings(rails) else {
        return mid;
    };
    let m = to2(mid - origin);
    let wanted = |ahead: [bool; 2]| match closing {
        Some(i) => ahead.get(i).copied().unwrap_or(false),
        None => ahead == [true, true],
    };
    let best = crossings
        .into_iter()
        .flatten()
        .filter(|&(_, ahead)| wanted(ahead))
        .map(|(x, _)| x)
        .min_by(|a, b| a.distance(m).total_cmp(&b.distance(m)));
    match best {
        Some(x) => origin + eu * x.x + ev * x.y,
        None => mid,
    }
}

/// Where the rails of two rounds that meet round the outside of a corner cross, to second
/// order: of [`rail_crossings`]' the one behind the vertex along both rails and nearest their
/// points at the vertex; `None` where they cross behind it nowhere (the inside of a corner).
pub fn rails_crossing_behind(rails: [RailAtVertex; 2]) -> Option<Point3> {
    let [r0, r1] = rails;
    let (eu, ev) = (r0.leaving, r0.binormal);
    let mid = (r0.at_vertex() + r1.at_vertex()) * 0.5 - r0.point;
    let m = Point2::new(mid.dot(eu), mid.dot(ev));
    rail_crossings(rails)?
        .into_iter()
        .flatten()
        .filter(|&(_, ahead)| ahead == [false, false])
        .map(|(x, _)| x)
        .min_by(|a, b| a.distance(m).total_cmp(&b.distance(m)))
        .map(|x| r0.point + eu * x.x + ev * x.y)
}

/// The crossings of two rails' osculating circles ([`rails_crossing`]) that lie ahead of the
/// vertex along both rails ([`rail_crossings`]).
pub fn crossings_ahead(rails: [RailAtVertex; 2]) -> Option<[Option<Point2>; 2]> {
    rail_crossings(rails).map(|crossings| {
        crossings.map(|x| x.and_then(|(x, ahead)| (ahead == [true, true]).then_some(x)))
    })
}

/// A crossing of two rails, and whether it lies ahead of the vertex along each.
type RailCrossing = (Point2, [bool; 2]);

/// The crossings of two rails' osculating circles ([`rails_crossing`]), each with whether it
/// lies ahead of the vertex along each rail, in the plane frame of the first rail (its edge's
/// direction leaving the vertex and its direction towards the rail, from its edge's point at
/// the vertex); `None` where a rail's offset shrinks it to a point.
///
/// Not upstream (#25628): a rail that bends off its tangent line by no more than its edge's
/// tolerance over the corner's reach (twice the larger offset, as far as upstream's guess
/// steps along each edge) is that line. A straight edge on a B-spline curve evaluates to a
/// curvature of rounding noise (1e-13 or -2e-25 per mm), and as a circle of that curvature
/// its rail met the other rail a second time about `2/k` on, some 1e24 mm away. Where that
/// crossing lay ahead along both rails, [`rails_crossing`] took it instead of the midpoint of
/// a concave corner, and the guess was a point that drops onto no face.
fn rail_crossings(rails: [RailAtVertex; 2]) -> Option<[Option<RailCrossing>; 2]> {
    let [r0, r1] = rails;
    let reach = 2.0 * r0.offset.max(r1.offset);
    let origin = r0.point;
    let (eu, ev) = (r0.leaving, r0.binormal);
    let to2 = |w: Vec3| Point2::new(w.dot(eu), w.dot(ev));
    let plane = |r: RailAtVertex| -> Option<PlaneRail> {
        // the rail's curvature: the edge's over the offset's shrink, its direction reversed
        // where the offset passes the edge's centre (none where it shrinks to a point)
        let shrink = 1.0 - r.curvature * r.offset;
        if shrink == 0.0 {
            return None;
        }
        let leaving = to2(r.leaving) * shrink.signum();
        let k = r.curvature / shrink;
        // within its edge's tolerance of its tangent line over the corner's reach: the line
        let k = if 0.5 * k.abs() * reach * reach <= r.tolerance {
            0.0
        } else {
            k
        };
        Some(PlaneRail {
            q: to2(r.at_vertex() - origin),
            b: to2(r.binormal),
            k,
            leaving,
        })
    };
    let (p0, p1) = (plane(r0)?, plane(r1)?);
    Some(plane_rail_crossings(p0, p1).map(|x| {
        x.filter(|x| x.x.is_finite() && x.y.is_finite()).map(|x| {
            (
                x,
                [
                    (x - p0.q).dot(p0.leaving) > 0.0,
                    (x - p1.q).dot(p1.leaving) > 0.0,
                ],
            )
        })
    }))
}

/// The crossings of two generalised circles in the plane ([`PlaneRail`]): at most two, none
/// for coincident, parallel or apart ones.
fn plane_rail_crossings(a: PlaneRail, b: PlaneRail) -> [Option<Point2>; 2] {
    let cross = |u: Point2, v: Point2| u.x * v.y - u.y * v.x;
    // b.k a - a.k b is linear: X . w = h
    let w = (a.q - b.q) * (a.k * b.k) + a.b * b.k - b.b * a.k;
    let h =
        0.5 * (a.k * b.k * (a.q.dot(a.q) - b.q.dot(b.q))) + b.k * a.q.dot(a.b) - a.k * b.q.dot(b.b);
    if a.k == 0.0 && b.k == 0.0 {
        // two lines: X . a.b = a.q . a.b and X . b.b = b.q . b.b
        let det = cross(a.b, b.b);
        if det == 0.0 {
            return [None, None];
        }
        let (ha, hb) = (a.q.dot(a.b), b.q.dot(b.b));
        let x = Point2::new(
            (ha * b.b.y - hb * a.b.y) / det,
            (a.b.x * hb - b.b.x * ha) / det,
        );
        return [Some(x), None];
    }
    let ww = w.dot(w);
    if ww == 0.0 {
        return [None, None];
    }
    // the line X = x0 + t m, met with the rail of the larger curvature (where one rail is a
    // line, the line is that rail and the other is the circle it meets)
    let x0 = w * (h / ww);
    let m = Point2::new(-w.y, w.x) * (1.0 / ww.sqrt());
    let c = if a.k.abs() >= b.k.abs() { a } else { b };
    let d = x0 - c.q;
    let qa = c.k;
    let qb = 2.0 * (c.k * d.dot(m) - m.dot(c.b));
    let qc = c.value(x0);
    if qa == 0.0 {
        if qb == 0.0 {
            return [None, None];
        }
        return [Some(x0 + m * (-qc / qb)), None];
    }
    let disc = qb * qb - 4.0 * qa * qc;
    if disc < 0.0 {
        return [None, None];
    }
    // the root of the larger magnitude first, the other from the product (no cancellation)
    let big = -0.5 * (qb + qb.signum() * disc.sqrt());
    let t0 = big / qa;
    let t1 = if big == 0.0 { 0.0 } else { qc / big };
    [Some(x0 + m * t0), Some(x0 + m * t1)]
}

/// Which of a corner's two rounded edges (`leavings`: the unit directions they leave the
/// vertex along) leaves the vertex `cp_vertex` along the tangent of its side edge there (`side`,
/// an edge use of it), within `tol_rad`: the face between them closes to a point at the
/// vertex. `None` where neither does, or the side edge has no curve or no first derivative
/// there (a degenerate edge).
///
/// # Errors
/// Those of the side edge's lookup and evaluation.
pub fn closing_rail(
    k: &Kernel,
    target: &Brep,
    side: EdgeuseId,
    cp_vertex: Option<VertexId>,
    leavings: [Option<Vec3>; 2],
    tol_rad: f64,
) -> Result<Option<usize>> {
    const OP: &str = OP_RAIL_RAIL;
    let e = eu1::edge(target, side)?.ok_or_else(|| edge_use_without_edge(OP, side))?;
    let ivl = edge::interval(target, e)?;
    let Some(curve) = edge::curve(target, e)? else {
        return Ok(None);
    };
    let (_, param, from_min) = rail_end_at_vertex(target, side, e, &ivl, cp_vertex, OP)?;
    let Some(away) = leaving_direction(k, curve, param, from_min)? else {
        return Ok(None);
    };
    let cos_tol = det::cos(tol_rad);
    Ok(leavings
        .iter()
        .position(|l| l.is_some_and(|l| l.dot(away) >= cos_tol)))
}

/// The unit direction an edge's `curve` leaves its end at `param` along (`from_min`: that end
/// is the low end of its interval); `None` where it has no first derivative there.
///
/// # Errors
/// Those of the curve's evaluation other than a status it reports.
pub fn leaving_direction(
    k: &Kernel,
    curve: &Curve,
    param: f64,
    from_min: bool,
) -> Result<Option<Vec3>> {
    Ok(ignore_status(curve.evaluate(k, param, 1, from_min, true))?
        .and_then(|pv| pv.get(1).copied())
        .and_then(|d| d.unitize().ok())
        .map(|d1| if from_min { d1 } else { -d1 }))
}

/// The foot of `p` on `srf`, in its parameters.
pub fn foot_uv(k: &Kernel, srf: &Surface, p: Point3, op: &'static str) -> Result<Point2> {
    let domain = srf.natural_uv_domain_with_nurb(k)?;
    let dropped = srf.drop_point::<NoObject>(k, p, &domain, &DropPointOptions::default())?;
    if !dropped.success {
        return Err(defect(op, FOOT_NO_DROP));
    }
    Ok(dropped.result_uv)
}

/// Where the blended edge `e` of the solver edge use `eu` meets the corner's vertex
/// (`cp_vertex`): the edge, its parameter there (an end of `ivl`, its interval) and whether
/// it leaves the vertex forwards.
pub fn rail_end_at_vertex(
    target: &Brep,
    eu: EdgeuseId,
    e: EdgeId,
    ivl: &Extent1d,
    cp_vertex: Option<VertexId>,
    op: &'static str,
) -> Result<(EdgeId, f64, bool)> {
    let vu = eu1::vertexuse(target, eu)?
        .ok_or_else(|| missing_set_up(op, FilletSetUp::EdgeUseVertexUse))?;
    let pv = vertexuse_unit::vertex(target, vu)?;
    let orient = eu1::orientation(target, eu)?;
    let from_min = (pv == cp_vertex && orient == OrientType::Same)
        || (pv != cp_vertex && orient == OrientType::Opposite);
    Ok((e, if from_min { ivl.min() } else { ivl.max() }, from_min))
}

/// The surface of a target face (`pFace->GetSurface()`, dereferenced).
pub fn face_surface<'b>(
    target: &'b Brep,
    face: Option<FaceId>,
    op: &'static str,
) -> Result<&'b Surface> {
    let f = face.ok_or_else(|| missing_set_up(op, FilletSetUp::PointClassFace))?;
    face2::surface(target, f)?.ok_or_else(|| face_without_surface(op, f))
}

impl FilletBrep {
    /// The solver index of fillet geometry `g` (`GetFilletSolver()`, dereferenced).
    pub fn geom_solver_id(&self, g: FilletGeomId, op: &'static str) -> Result<FilletSolverId> {
        self.geom(g)?.fillet_solver().ok_or_else(|| {
            SolidError::blend_solver(
                op,
                SolverFailure::FilletGeomWithoutSolver { fillet_geom: g },
            )
        })
    }

    /// `GetVUAtRailEnd(pFG)->GetTsectPnt()`, dereferenced: the vertex use and a copy of
    /// its intersection point.
    pub fn rail_end_tsect(
        &self,
        v: VertexId,
        g: Option<FilletGeomId>,
        exclude: Option<VertexuseId>,
        op: &'static str,
    ) -> Result<(VertexuseId, TsectPnt)> {
        // pVU->GetTsectPnt() of a NULL vertex use is dereferenced
        let vu = self
            .vu_at_rail_end(v, g, exclude, None)?
            .ok_or_else(|| missing_set_up(op, FilletSetUp::RailEndVertexUse))?;
        Ok((vu, self.fillet_vertexuse(vu)?.tsect_pnt().clone()))
    }

    /// `SetOriginalUV(uv)`, `SetPoint(pnt)`, `SetStatus(SM_FIL_PROCESSED)` of a fillet
    /// vertex.
    pub fn set_processed(&mut self, v: VertexId, uv: Point2, pnt: Point3) -> Result<()> {
        self.fillet_vertex_mut(v)?.set_original_uv(uv);
        set_vertex_point(self.brep_mut(), v, pnt)?;
        self.fillet_vertex_mut(v)?.set_status(FilStatus::Processed);
        Ok(())
    }

    // ---- fillet edges ----------------------------------------------------------------

    /// The first `SM_FE_RAIL` edge at fillet vertex `v` (`GetEdges` order).
    pub fn first_rail_at(&self, v: VertexId) -> Result<Option<EdgeId>> {
        for e in vertex::edges(self.brep(), v, None)? {
            if self.fillet_edge(e)?.fillet_edge_type() == FilletEdgeType::Rail {
                return Ok(Some(e));
            }
        }
        Ok(None)
    }

    /// `SmFilletGeom::~SmFilletGeom`: drops the centre line, deletes the vertices the
    /// geometry owns (`~SmFilletVertex`, [`FilletBrep::delete_fillet_vertex`]) and drops
    /// its offset surfaces. The geometry record itself stays in the table (ids are
    /// stable), emptied of those members.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an unknown geometry; those of
    /// [`FilletBrep::delete_fillet_vertex`] (an owned vertex that is not a fillet vertex).
    pub fn destroy_geom(&mut self, g: FilletGeomId) -> Result<()> {
        let vertices = {
            let geom = self.geom_mut(g)?;
            // delete centerLine
            geom.center_line_curve = None;
            std::mem::take(&mut geom.vertices)
        };
        // delete Vertices
        for v in vertices {
            self.delete_fillet_vertex(v).map_err(|e| match e {
                SolidError::NotFound { .. } => {
                    SolidError::invalid_input(OP_DESTROY, "owned vertex is not a fillet vertex")
                }
                other => other,
            })?;
        }
        // delete offset surfaces
        self.geom_mut(g)?.off_surfs = [None, None];
        Ok(())
    }
}

// The reviewed defects' reasons (TE-B-02, #19810), one per reason, shared by its sites.

/// A derivative list shorter than its evaluation's order.
const SHORT_DERIVATIVES: &str =
    "the rails' derivative lists hold the point and each derivative their evaluations were asked for";
/// An evaluation without what it was asked for.
pub const SHORT_EVALUATION: &str =
    "an evaluation asked for n derivatives returns the point and n derivatives";
/// The second of the geometries counted above.
pub const SECOND_GEOM: &str = "a vertex with more than one fillet geometry has a second";
/// A drop over a bounded domain that found no point.
pub const FOOT_NO_DROP: &str =
    "a drop onto a surface over its natural domain minimises the distance over a bounded domain, which has a minimum";
/// A closest point over a bounded domain that was not found.
pub const NO_CLOSEST_POINT: &str =
    "the closest points on an offset surface over its natural domain include its minimum, which exists";
/// A rail's edge end not recorded before the guess.
pub const NO_RAIL_END: &str = "both rails' edge ends are recorded before their crossing is guessed";
/// An index modulo the list's length.
pub const INDEX_IN_LIST: &str = "an index modulo a list's length is in the list";
/// A lift that is not a B-spline curve.
pub const LIFT_NOT_BSPLINE: &str = "a lifted curve, and the curve built from it, is a B-spline curve";
/// The interpolant's UV curve not set.
pub const NO_UV_CURVE: &str = "the interpolant's UV curve is set on both of its paths";
/// The interpolant's 3D curve not set.
pub const NO_CURVE_3D: &str = "the interpolant's 3D curve is set on both of its paths";
/// A candidate index past the candidates.
const CANDIDATE_INDEX: &str = "the best index is that of a candidate pushed";
