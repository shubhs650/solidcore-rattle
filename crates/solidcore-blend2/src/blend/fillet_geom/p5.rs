// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p5` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::SplitHints;
use crate::blend::fillet_corner::p3::ExecutiveErrorObject;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::curve::curve::p1::{ApproximateCurveOptions, GlobalPointSolveOptions};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::vector2d::{Point2, Vec2};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1::{self as eu1, primary_edgeuse};
use crate::topology::{
    edge, vertex, Brep, EdgeId, EdgeuseId, FaceId, Vertex, VertexId, Vertexuse, VertexuseId,
};

use super::p1::clean_up_noise;
use super::p1::BoundaryTrimmingType;
use super::p1::CurveObjectHandle;
use super::p1::EndRibKnee;
use super::p1::FilStatus;
use super::p1::FilletBrep;
use super::p1::FilletCornerId;
use super::p1::FilletCornerType;
use super::p1::FilletEdgeType;
use super::p1::FilletErrorType;
use super::p1::FilletGeom;
use super::p1::FilletGeomId;
use super::p1::FilletGeomType;
use super::p1::FilletSolverId;
use super::p1::FilletVertex;
use super::p1::FilletVertexType;
use super::p1::FilletVertexuse;
use super::p4::{srf_srf_intersection, srf_srf_intersection_with_context, SrfSrfCurves};
use crate::query::brep::BrepFaceServices;
use crate::surface::surface::p1::SurfaceSolveContext;
use crate::topology::brep_cache::CacheObject;

pub const OP_INT_FILLET: &str = "blend::fillet_geom::p5::FilletBrep::calc_fillet_int_fillet";
pub const OP_CROSS: &str = "blend::fillet_geom::p5::FilletBrep::calc_cross_section";
pub const OP_SIDE: &str = "blend::fillet_geom::p5::FilletBrep::calc_fillet_int_side_face";

/// The parameters inside a cross section's interval at which its UV line on the other round of
/// a pair is evaluated against the section ([`FilletBrep::section_trim_on_other_round`]): its
/// interval in this many equal steps.
const SLIP_SAMPLES: u32 = 16;

/// `SER(SM_ERR)` at a step that fails through the kernel's fault: a
/// [`BlendFailure::Defect`] whose reason `why` (one of the named `const`s at the end of the
/// file) says why, keeping upstream's `SM_ERR`; its origin is the call's file and line.
#[track_caller]
pub fn defect(op: &'static str, why: &'static str) -> SolidError {
    SolidError::blend(op, BlendFailure::Defect { why })
}

/// At a smooth seam the rail can stay within the modelling tolerance
/// of the other round for longer than the entire side cut. Refine the
/// crossings reported on the retained side and seed the small crossing
/// from the separation of the two rails at the seam.
fn tangent_rail_crossings(
    k: &Kernel,
    rail: &Curve,
    surface: &Surface,
    at: Point3,
    span: f64,
    forward: bool,
    tol: f64,
) -> Result<Vec<(f64, Point3)>> {
    use crate::surface::procedural_blend::NetScope;

    k.check_cancelled(OP_INT_FILLET)?;
    if !(span.is_finite() && span > 0.0) {
        return Err(SolidError::invalid_input(
            OP_INT_FILLET,
            "non-finite or empty separation of the two rails at the seam",
        ));
    }
    let _scope = NetScope::exact(k);
    let full = rail.natural_interval();
    let seam = rail.drop_point(k, &full, at, None, tol, None, SolverOperation::Minimize)?;
    if !(seam.success && seam.distance <= tol) {
        return Ok(Vec::new());
    }
    let t = seam.parameter;
    let derivs = rail.evaluate(k, t, 1, true, true)?;
    let interval = if forward {
        Extent1d::from_min_max(t, full.max())
    } else {
        Extent1d::from_min_max(full.min(), t)
    };
    if interval.length() <= 0.0 {
        return Ok(Vec::new());
    }
    let step = derivs
        .get(1)
        .map(|d| d.length())
        .filter(|s| s.is_finite() && *s > 0.0)
        .map_or(f64::INFINITY, |speed| span / speed)
        .min(interval.length() * 0.5);
    let near_seam = if forward { t + step } else { t - step };
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let zero = EFF_ZERO * (1.0 + span);
    let seeds = super::p4::rail_crossings_in(k, rail, surface, &interval, tol)?;
    let mut crossings = Vec::new();
    for guess in std::iter::once(near_seam).chain(seeds.into_iter().map(|(t, _)| t)) {
        k.check_cancelled(OP_INT_FILLET)?;
        let foot = surface.drop_point::<crate::surface::surface::p4::NoObject>(
            k,
            rail.evaluate_point(k, guess)?,
            &domain,
            &crate::surface::surface::p5::DropPointOptions::default(),
        )?;
        if !foot.success {
            continue;
        }
        if let Some(hit) = surface.local_curve_intersect(
            k,
            &domain,
            rail,
            &interval,
            tol.min(zero),
            foot.result_uv,
            guess,
        )? {
            crossings.push((hit.t, rail.evaluate_point(k, hit.t)?));
        }
    }
    Ok(crossings)
}

/// `first`, the #14073 construction (a rail-limited pair with its ends' crossings on their
/// faces, or the split Turn's side cut by its rib from the tangent seam); where that is
/// refused for any reason but a cancel ([`SolidError::is_cancelled`], which takes a spent
/// fuel budget too) or an unported call, `mains_route`: the pair or side cut as main
/// builds it, so nothing main builds is refused (#14073 review). A refused certificate
/// ([`BlendFailure::NotCertified`]) falls back too: the rib's trim proof returns one for
/// a measured gap past tolerance, a geometric miss and no spent budget.
pub fn or_mains_route<T>(first: Result<T>, mains_route: impl FnOnce() -> Result<T>) -> Result<T> {
    match first {
        Err(err) if !err.is_cancelled() && !err.is_unported() => mains_route(),
        first => first,
    }
}

/// A rail-limited pair's ends, their fillets' geometries and surfaces, the ends' points
/// before the pair is solved, and the fillets' tolerances.
pub struct RailLimitedPair<'s> {
    pub ends: [VertexId; 2],
    pub geoms: [FilletGeomId; 2],
    pub surfaces: [&'s Surface; 2],
    pub from: [Point3; 2],
    pub tol: f64,
    pub angle_tol: f64,
}

impl RailLimitedPair<'_> {
    /// The tangent ends of the side cuts that start at either end on a tangent seam: the
    /// split Turn's (#14073).
    pub fn seam_ends(&self, fb: &FilletBrep, k: &Kernel) -> Result<Vec<VertexId>> {
        let mut out = Vec::new();
        for v in self.ends {
            if let Some((_, far)) = fb.tangent_seam_span(k, v)? {
                out.push(far);
            }
        }
        Ok(out)
    }
}

/// The crossing nearest `near` that `on_face` accepts (the first of equals). Where it
/// accepts none and `or_nearest` is set, the nearest of all, the crossing
/// [`super::p4::rail_crossing_nearest`] takes: a rail-limited pair off a tangent seam
/// then builds as it did before the face's own crossing was asked for (#14073). Where the
/// nearest of all is accepted, both answers are that crossing. With `or_nearest` a face
/// test that fails reads as "not on the face", since that pair never asked it before.
///
/// # Errors
///
/// Those of `on_face` without `or_nearest`; cancellation.
pub fn nearest_crossing_on_face(
    k: &Kernel,
    crossings: Vec<(f64, Point3)>,
    near: Point3,
    or_nearest: bool,
    mut on_face: impl FnMut(Point3) -> Result<bool>,
) -> Result<Option<Point3>> {
    let mut accepted: Option<(f64, Point3)> = None;
    let mut nearest: Option<(f64, Point3)> = None;
    for (_, crossing) in crossings {
        k.check_cancelled(OP_INT_FILLET)?;
        let gap = crossing.distance(near);
        if nearest.is_none_or(|(best, _)| gap < best) {
            nearest = Some((gap, crossing));
        }
        if accepted.is_some_and(|(best, _)| best <= gap) {
            continue;
        }
        let on = match on_face(crossing) {
            Err(e) if or_nearest && !e.is_cancelled() => false,
            on => on?,
        };
        if !on {
            continue;
        }
        accepted = Some((gap, crossing));
    }
    Ok(match (accepted, or_nearest) {
        (Some((_, crossing)), _) => Some(crossing),
        (None, true) => nearest.map(|(_, crossing)| crossing),
        (None, false) => None,
    })
}

/// The drop of a processed end vertex onto its rail that found no point: the last
/// attempt's error, where it returned one, kept as the cause of
/// [`BlendFailure::RailEndNotDropped`] (rule 6, its class deciding); a drop that found no
/// foot, a [`BlendFailure::Defect`]. Both keep upstream's `SM_ERR`.
#[track_caller]
pub fn rail_end_not_dropped(op: &'static str, last_err: Option<SolidError>) -> SolidError {
    match last_err {
        Some(e) => Failure::new(op, BlendFailure::RailEndNotDropped)
            .caused_by(e)
            .into_error(),
        None => defect(op, RAIL_END_NO_DROP),
    }
}

/// `NER(p)` on an object the kernel built or looked up that is not there: a
/// [`BlendFailure::Defect`] whose reason `why` says why, keeping upstream's
/// `SM_ERR_NULL_POINTER`; its origin is the call's file and line.
#[track_caller]
pub fn broken_link(op: &'static str, why: &'static str) -> SolidError {
    Failure::new(op, BlendFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Not the fork's (#2406): where the plane `end` holds a section of the round
/// `fillet` by its definition (a [`SurfaceKind::ProceduralBlend`]) that runs from one of
/// `ends` (the rib's start, then its end) to the other, the end rib is that section: the
/// definition's rational quadratic arc of the ball's circle (`EvaluateDefinition`, order 1)
/// between its feet, its uv on the round the line along the section's t at its s, and on
/// the plane the arc's image. The section's s is the one whose middle lies on the plane
/// (Newton on the definition from the start's foot); it is taken when its feet are
/// within `tol` of the rib's ends and its points lie within `tol` of the plane. `None`
/// otherwise (the rib is then the surfaces' intersection, as the fork's).
///
/// # Errors
///
/// Those of the drop, the definition's evaluations and the curve constructions.
pub fn definition_section_in_plane(
    k: &Kernel,
    fillet: &Surface,
    end: &Surface,
    ends: [Point3; 2],
    tol: f64,
) -> Result<Option<SrfSrfCurves>> {
    use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
    let (SurfaceKind::ProceduralBlend(pb), SurfaceKind::Plane(plane)) = (fillet.kind(), end.kind())
    else {
        return Ok(None);
    };
    if pb.order() != 1 {
        return Ok(None);
    }
    let [start, finish] = ends;
    let (origin, normal, _) = plane.is_planar();
    let domain = fillet.natural_uv_domain_with_nurb(k)?;
    let foot = fillet.drop_point::<crate::surface::surface::p4::NoObject>(
        k,
        start,
        &domain,
        &crate::surface::surface::p5::DropPointOptions::default(),
    )?;
    if !foot.success {
        return Ok(None);
    }
    // the s whose section's middle is on the plane (at most 16 Newton steps)
    let mut s = pb.definition_parameters(foot.result_uv).x;
    for _ in 0..16 {
        let d = pb.evaluate_definition(k, s, 0.5, 1, 0)?;
        let (Some(p), Some(ds)) = (
            d.first().and_then(|r| r.first()).copied(),
            d.get(1).and_then(|r| r.first()).copied(),
        ) else {
            return Ok(None);
        };
        let slope = ds.dot(normal);
        if slope.abs() <= EFF_ZERO {
            return Ok(None);
        }
        let step = (p - origin).dot(normal) / slope;
        s -= step;
        if step.abs() <= EFF_ZERO * (1.0 + s.abs()) {
            break;
        }
    }
    let at = |t: f64| -> Result<Point3> {
        pb.evaluate_definition(k, s, t, 0, 0)?
            .first()
            .and_then(|r| r.first())
            .copied()
            .ok_or_else(|| broken_link(OP_SIDE, NO_DEFINITION_POINT))
    };
    let (a, mid, b) = (at(0.0)?, at(0.5)?, at(1.0)?);
    let forward = a.distance(start) <= tol && b.distance(finish) <= tol;
    if !(forward || (b.distance(start) <= tol && a.distance(finish) <= tol)) {
        return Ok(None);
    }
    for t in [0.25, 0.75] {
        if (at(t)? - origin).dot(normal).abs() > tol {
            return Ok(None);
        }
    }
    for p in [a, mid, b] {
        if (p - origin).dot(normal).abs() > tol {
            return Ok(None);
        }
    }
    // the ball's circle through the feet and the middle: its centre, the angle between the
    // feet, the arc's middle control point and weight cos(theta / 2)
    let (u, v) = (a - mid, b - mid);
    let w_axis = u.cross(v);
    let area = w_axis.dot(w_axis);
    if area <= EFF_ZERO {
        return Ok(None);
    }
    let centre = mid + (w_axis.cross(u) * v.dot(v) + v.cross(w_axis) * u.dot(u)) / (2.0 * area);
    let (ra, rb) = (a - centre, b - centre);
    let cos_theta = ra.dot(rb) / (ra.length() * rb.length());
    let half = 0.5 * (1.0 + cos_theta);
    if half <= EFF_ZERO {
        return Ok(None);
    }
    let weight = half.sqrt();
    let middle = centre + ((a + b) * 0.5 - centre) / half;
    let arc_mid = (a * 0.25 + middle * (0.5 * weight) + b * 0.25) / (0.5 + 0.5 * weight);
    if arc_mid.distance(mid) > tol {
        return Ok(None);
    }
    // from the rib's start: t runs with it, or against it
    let (p0, p2, t0, t1) = if forward {
        (a, b, 0.0, 1.0)
    } else {
        (b, a, 1.0, 0.0)
    };
    let arc = |dim: u64, cps: &[Point3]| -> Result<BSplineCurve> {
        BSplineCurve::create_canonical(&CanonicalData {
            dim,
            degree: 2,
            control_points: cps,
            form: BSplineCurveForm::Unspecified,
            knot_multiplicities: &[3, 3],
            knots: &[0.0, 1.0],
            knot_type: KnotType::Unspecified,
            weights: Some(&[1.0, weight, 1.0]),
            trim: None,
        })
    };
    let curve_3d = arc(3, &[p0, middle, p2])?;
    let on_plane = |p: Point3| {
        let uv = plane.project_point_to_uv_domain(p);
        Point3::new(uv.x, uv.y, 0.0)
    };
    let end_uv = arc(2, &[on_plane(p0), on_plane(middle), on_plane(p2)])?;
    // the round's (u, v) at the section's (s, t): the inverse of its definition map
    let (map_a, map_b, swapped) = pb.definition_map();
    let uv_at = |t: f64| -> Point3 {
        let p = (s - map_a[0]) / map_b[0];
        let q = (t - map_a[1]) / map_b[1];
        if swapped {
            Point3::new(q, p, 0.0)
        } else {
            Point3::new(p, q, 0.0)
        }
    };
    let fillet_uv = BSplineCurve::create_canonical(&CanonicalData {
        dim: 2,
        degree: 1,
        control_points: &[uv_at(t0), uv_at(t1)],
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[2, 2],
        knots: &[0.0, 1.0],
        knot_type: KnotType::Unspecified,
        weights: None,
        trim: None,
    })?;
    Ok(Some(SrfSrfCurves {
        curve_3d: Some(Curve::from(curve_3d)),
        uv_curve1: Some(Curve::from(fillet_uv)),
        uv_curve2: Some(Curve::from(end_uv)),
    }))
}
/// The `SmBSplineCurve` of a curve that is one (`SM_CAST_PTR(SmBSplineCurve, ..)`).
pub fn b_spline_part(c: &Curve) -> Option<&BSplineCurve> {
    match c.kind() {
        CurveKind::BSpline(c) => Some(c),
        CurveKind::Line(c) => Some(&c.base),
        CurveKind::Ellipse(c) => Some(c.base()),
        CurveKind::Hyperbola(c) => Some(c.base()),
        CurveKind::Parabola(c) => Some(c.base()),
        _ => None,
    }
}

pub const OP_EXT_EDGE: &str = "blend::fillet_geom::p5::FilletBrep::calc_edge_on_extended_edge";

/// Whether two faces of `faces` can meet tangentially at `vertex`: the angle between their
/// surfaces' normal lines at the vertex (dropped onto each surface, read only) is at most
/// `bound_deg`. A necessary condition of `check_tangential_edgeuse_at_vertex` with a margin
/// in `bound_deg`, cheap enough to run before copying the B-rep for it; `true` wherever it
/// cannot tell (fewer than two faces, a missing surface, a drop that fails).
pub fn may_meet_tangentially(
    k: &Kernel,
    target: &Brep,
    faces: &[FaceId],
    vertex: VertexId,
    bound_deg: f64,
) -> Result<bool> {
    let (Some(&f1), Some(&f2)) = (faces.first(), faces.get(1)) else {
        return Ok(true);
    };
    let point = target.vertex(vertex)?.point;
    let mut normals = [Vec3::ZERO; 2];
    for (f, n) in [f1, f2].into_iter().zip(normals.iter_mut()) {
        let face = target.face(f)?;
        let Some(surface) = face.surface.as_ref() else {
            return Ok(true);
        };
        let dropped = surface.drop_point::<crate::surface::surface::p4::NoObject>(
            k,
            point,
            &face.uv_domain,
            &crate::surface::surface::p5::DropPointOptions::default(),
        );
        let Ok(dropped) = dropped else {
            return Ok(true);
        };
        if !dropped.success {
            return Ok(true);
        }
        match surface.evaluate_normal(k, dropped.result_uv, Side::Left, Side::Left) {
            Ok(normal) => *n = normal,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(true),
        }
    }
    let [n1, n2] = normals;
    let (l1, l2) = (n1.length(), n2.length());
    if l1 <= EFF_ZERO || l2 <= EFF_ZERO {
        return Ok(true);
    }
    let cos = (n1.dot(n2) / (l1 * l2)).abs().min(1.0);
    Ok(crate::math::rad_to_deg(det::acos(cos)) <= bound_deg)
}
const OP_MAKE_EDGE: &str = "blend::fillet_geom::p5::FilletBrep::make_fillet_edge";
pub const OP_COPY: &str = "blend::fillet_geom::p5::FilletBrep::copy_fillet_geom";
const OP_RAIL_EDGE: &str = "blend::fillet_geom::p5::FilletBrep::make_rail_edge";
pub const OP_RAIL_EU: &str = "blend::fillet_geom::p5::FilletBrep::make_rail_edgeuse";
pub const OP_END: &str = "blend::fillet_geom::p5::FilletBrep::create_end_curve";
pub const OP_TRIM: &str = "blend::fillet_geom::p5::FilletBrep::trim_rail_curves";
pub const OP_CLIFF: &str = "blend::fillet_geom::p5::FilletBrep::trim_cliff_rails";
pub const OP_SPLIT: &str = "blend::fillet_geom::p5::FilletBrep::update_geom_split_face";

// ---- helpers --------------------------------------------------------------------------

/// The global point solve options naming `curve` ([`CurveObjectHandle`]): the curve
/// itself (upstream `this`, id `0`) and the analytic replacement its curve cache may make
/// (id `1`). The replacement's handle carries the rail's own interval, which holds only
/// if the cache's analytic replacement keeps the B-spline's parameterisation (upstream
/// reads the replacement's own `GetNaturalInterval()`); the 300 generated cases agree
/// bit for bit under it.
pub fn rail_solve_options(curve: &Curve) -> GlobalPointSolveOptions<'static, CurveObjectHandle> {
    let ivl = curve.natural_interval();
    GlobalPointSolveOptions {
        handle: Some(CurveObjectHandle { id: 0, ivl }),
        analytic_handle: Some(CurveObjectHandle { id: 1, ivl }),
        ..GlobalPointSolveOptions::default()
    }
}

/// Ignores a status upstream does not check, but never an [`SolidError::Unported`].
pub fn ignore_non_unported<T>(r: Result<T>) -> Result<()> {
    match r {
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        _ => Ok(()),
    }
}

/// `smos_Min`.
pub fn smin(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// `smos_Max`.
pub fn smax(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `SmPoint3d(SmPoint2d)`: `z = 0`.
pub const fn p3(uv: Point2) -> Point3 {
    Point3::new(uv.x, uv.y, 0.0)
}

/// A rail's UV curve on the fillet surface, the iso-v line `v = iso_v` over `ivl`
/// (`CreateLineSegment` from `(ivl.min(), iso_v)` to `(ivl.max(), iso_v)`, then
/// `EditParameterization(ivl)`), with its ends and knots exactly `ivl`'s ends. Not
/// upstream (solidcraft#10850): `CreateLineSegment` puts the far end at
/// `start + (end - start)`, which can round off `end` (`1.1 + (7.3 - 1.1)` is
/// 7.299999999999999), and `EditParameterization` leaves the knots as they are when the
/// interval is within its scaled zero of them. Here the far end is moved onto `end`
/// (`EditEndPoint`) and the knots set to `ivl` itself (`ScaleKnotVector`).
///
/// # Errors
///
/// Those of `CreateLineSegment` (ends closer than `SM_EFF_ZERO`).
pub fn iso_v_line(ivl: &Extent1d, iso_v: f64) -> Result<Curve> {
    let end = Point3::new(ivl.max(), iso_v, 0.0);
    let mut line = BSplineCurve::create_line_segment(2, Point3::new(ivl.min(), iso_v, 0.0), end)?;
    line.edit_end_point(end, false, None)?;
    line.scale_knot_vector(ivl.min(), ivl.max())?;
    Ok(Curve::from(line))
}

/// Trims `uv_curve`, an [`iso_v_line`] at `iso_v`, to `trim_ivl` as any curve is trimmed
/// (`Trim`: its ends may snap, and `trim_ivl` takes the snapped values), then puts the
/// line's ends exactly at `(min, iso_v)` and `(max, iso_v)` of the interval the trim kept
/// (its knots). Not upstream (solidcraft#10850): knot insertion puts each new end at an
/// affine combination of the old ends, whose `u` can round an ulp off the kept interval
/// (a line on [0, 30] cut to [2, 20] ended at 20.000000000000004); its `v` stays, as both
/// old ends have it. Upstream keeps those ends.
///
/// # Errors
///
/// Those of the trim and of `EditEndPoint`.
pub fn trim_iso_v_line(
    k: &Kernel,
    uv_curve: &mut Curve,
    trim_ivl: &mut Extent1d,
    zone_tol: f64,
    iso_v: f64,
) -> Result<()> {
    uv_curve.trim_with_zone_tol(k, trim_ivl, TrimMode::Notify, zone_tol)?;
    let kept = uv_curve.natural_interval();
    if let CurveKind::BSpline(line) = uv_curve.kind_mut() {
        line.edit_end_point(Point3::new(kept.min(), iso_v, 0.0), true, None)?;
        line.edit_end_point(Point3::new(kept.max(), iso_v, 0.0), false, None)?;
    }
    Ok(())
}

/// `SM_CAST_PTR(SmBSplineCurve, pCurve) != NULL`: the kinds derived from
/// `SmBSplineCurve` (`SmLine`, `SmEllipse`/`SmCircle`, `SmHyperbola`, `SmParabola`).
pub const fn is_b_spline(c: &Curve) -> bool {
    matches!(
        c.kind(),
        CurveKind::BSpline(_)
            | CurveKind::Line(_)
            | CurveKind::Ellipse(_)
            | CurveKind::Hyperbola(_)
            | CurveKind::Parabola(_)
    )
}

/// `SM_CAST_PTR(SmBSplineSurface, pSurf) != NULL`: a B-spline surface, a plane, a
/// surface of revolution, a cone, a sphere or a torus (as `blend.fillet_geom_p4`'s cast).
pub fn is_b_spline_surface(s: &Surface) -> bool {
    matches!(
        s.kind(),
        SurfaceKind::BSpline(_)
            | SurfaceKind::Plane(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Cone(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::BallPatch(_)
    )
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

/// `SmEdge::SetCurve(pCurve, ..)` on a fillet edge: the `SM_NO_CHANGE_GEOMETRY`
/// notification clears each edge use's UV trim curve and drop-curve record and resets
/// its cached edge/face gap (its mate's too) and the cached gaps of the edge's vertex
/// uses; then the curve (possibly `NULL`) replaces the old one (as
/// `blend.fillet_geom_p1` / `_p4` do). The delete and leak-warning flags only decide
/// whether upstream frees the old curve.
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

/// Not upstream (solidcore-native): the curve from `ends[0]` to `ends[1]` of a turned-back
/// rail's cap edge (`FilletCorner::turned_back_arcs`, `nx1_end::TurnedBack`), where
/// `surfaces` meet: the foot edge N between them continued back past its vertex `far`, the
/// edge's start (`far_at_start`, rail 0's edge) or its end (rail 1's). `along_n` is N's
/// tangent leaving `far` (`nx1_end::tangent_leaving`).
///
/// The edge continues N through `far`, so it leaves `far` against `along_n`. That is the
/// heading `sm_SrfSrfIntersection` takes the curve by
/// (`SrfSrfOptions::closed_by_start_direction`), run from `far` and reversed where `far` is
/// the end. Where the surfaces meet in a closed curve (a boss's foot circle), the two ways
/// round from `far` to the rail's end leave `far` in opposite directions; N leaves along one,
/// so the edge is the other, whatever the angle it sweeps. (The chord from the rail's end
/// heads along a circle's arc only where the arc is shorter than a half turn.)
///
/// # Errors
/// Those of the intersection (with no curve that leaves `far` against `along_n`,
/// [`crate::error::blend::BlendFailure::SrfSrfHeadingNotFollowed`], an empty search) and of
/// the reversal.
pub fn turned_back_arc(
    k: &Kernel,
    ends: [Point3; 2],
    far_at_start: bool,
    along_n: Vec3,
    surfaces: [&Surface; 2],
    tol: f64,
    angle_tol: f64,
) -> Result<Option<Curve>> {
    let [start, end] = ends;
    let (from, to) = if far_at_start {
        (start, end)
    } else {
        (end, start)
    };
    let [surface1, surface2] = surfaces;
    let mut heading = -along_n;
    let mut curve = super::p2::srf_srf_intersection(
        k,
        Some(from),
        Some(to),
        Some(&mut heading),
        None,
        surface1,
        surface2,
        tol,
        angle_tol,
        super::p2::SrfSrfOptions {
            skip_two_pnts_intersection: false,
            ref_point: None,
            closed_by_start_direction: true,
            heading_side_only: false,
        },
    )?
    .curve_3d;
    if !far_at_start {
        if let Some(c) = curve.as_mut() {
            let span = c.natural_interval();
            let _ = c.reverse_parameterization(k, &span)?;
        }
    }
    Ok(curve)
}

/// `SmVertex::PostInsert(pVertexuse)`: appends the use to the vertex's list and points
/// it at the vertex.
pub fn vertex_post_insert(brep: &mut Brep, v: VertexId, vu: VertexuseId) -> Result<()> {
    brep.vertex(v)?;
    brep.vertexuse_mut(vu)?.vertex = Some(v);
    brep.vertex_mut(v)?.vertexuses.push(vu);
    Ok(())
}

/// `SmEdge::PreInsert(pEdgeuse)` (`front`) / `PostInsert(pEdgeuse)`: puts the use at
/// the front / end of the edge's list and points it at the edge.
pub fn edge_insert(brep: &mut Brep, e: EdgeId, eu: EdgeuseId, front: bool) -> Result<()> {
    brep.edge(e)?;
    brep.edgeuse_mut(eu)?.edge = Some(e);
    let uses = &mut brep.edge_mut(e)?.edgeuses;
    if front {
        uses.insert(0, eu);
    } else {
        uses.push(eu);
    }
    Ok(())
}

/// `new (pPseudoBrep) SmFilletVertexuse()`: a vertex use record with its fillet
/// members.
pub fn new_fillet_vertexuse(fb: &mut FilletBrep) -> Result<VertexuseId> {
    let vu = fb.brep_mut().add_vertexuse_record(Vertexuse::default())?;
    fb.insert_fillet_vertexuse(vu, FilletVertexuse::new());
    Ok(vu)
}

/// `new (pPseudoBrep) SmFilletVertex()`: `SmVertex()` (point `(0, 0, 0)`, zone
/// tolerance `0`) with no corner.
fn new_fillet_vertex(k: &Kernel, fb: &mut FilletBrep) -> Result<VertexId> {
    let v = fb.brep_mut().add_vertex_record(Vertex {
        point: Point3::ZERO,
        tolerance: 0.0,
        ..Vertex::default()
    })?;
    fb.insert_fillet_vertex(v, FilletVertex::new(k, None));
    Ok(v)
}

/// The edge use's orientation (`SmEdgeuse::SetOrientation`).
pub fn set_eu_orientation(brep: &mut Brep, eu: EdgeuseId, o: OrientType) -> Result<()> {
    brep.edgeuse_mut(eu)?.orientation = o;
    Ok(())
}

/// The vertex of the vertex use of edge use `eu`.
pub fn eu_vertex(brep: &Brep, eu: EdgeuseId, op: &'static str) -> Result<VertexId> {
    let vu = brep
        .edgeuse(eu)?
        .vertexuse
        .ok_or_else(|| broken_link(op, EU_NO_VERTEXUSE))?;
    brep.vertexuse(vu)?
        .vertex
        .ok_or_else(|| broken_link(op, VU_NO_VERTEX))
}

// ---- the routines -----------------------------------------------------------------

impl FilletBrep {
    /// The fillet geometry of edge use `eu` (`GetFilletGeom`).
    pub fn eu_geom(&self, eu: EdgeuseId) -> Result<Option<FilletGeomId>> {
        Ok(self.fillet_edgeuse(eu)?.fillet_geom())
    }

    /// The primary edge use of `e` and its mate.
    pub fn p5_prim_mate(&self, e: EdgeId, op: &'static str) -> Result<(EdgeuseId, EdgeuseId)> {
        let prim =
            primary_edgeuse(self.brep(), e)?.ok_or_else(|| broken_link(op, FE_NO_PRIMARY_EU))?;
        let mate = eu1::mate(self.brep(), prim)?.ok_or_else(|| broken_link(op, EU_NO_MATE))?;
        Ok((prim, mate))
    }

    /// `GetVertex()` and `GetOtherVertex(GetVertex())` of fillet edge `e`.
    pub fn edge_ends(&self, e: EdgeId, op: &'static str) -> Result<(VertexId, VertexId)> {
        let start = edge::vertex(self.brep(), e)?.ok_or_else(|| broken_link(op, FE_NO_VERTEX))?;
        let end = edge::other_vertex(self.brep(), e, Some(start))?
            .ok_or_else(|| broken_link(op, FE_NO_VERTEX))?;
        Ok((start, end))
    }

    /// Whether fillet edge `e` runs along an extended edge (`SM_FE_ON_EXTEND_EDGE`) from a
    /// vertex not yet placed: a rail's end on the end face's surface
    /// (`SM_FV_RAIL_X_EXTENDED_EDGEUSE`), which [`Self::calc_rail_int_end_surface`] places
    /// only once the blend is traced. Its curve cannot be computed before then.
    ///
    /// # Errors
    /// `SM_ERR_NULL_POINTER` for an edge without both vertices; those of the lookups.
    pub fn extended_edge_awaits_rail(&self, e: EdgeId) -> Result<bool> {
        if self.fillet_edge(e)?.fillet_edge_type() != FilletEdgeType::OnExtendEdge {
            return Ok(false);
        }
        let (start, end) = self.edge_ends(e, OP_EXT_EDGE)?;
        for v in [start, end] {
            let fv = self.fillet_vertex(v)?;
            if !fv.is_processed()
                && fv.fillet_vertex_type() == FilletVertexType::RailXExtendedEdgeuse
            {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// `pEdgeuse->SetUVCurve(pCurve)` with its defaults.
    pub fn set_uv(&mut self, eu: EdgeuseId, curve: Option<Curve>) -> Result<()> {
        self.set_edgeuse_uv_curve(eu, curve, false, true)
    }

    /// The remaining rail of a split bevel end, and its geometry. The end sits on a
    /// support face; the side cut stays on that face whether it is planar (the plane
    /// through the corner) or curved (the face's own surface, see
    /// [`FilletBrep::curved_split_end_support`]).
    pub fn split_end_rail(&self, v: VertexId, target: &Brep) -> Result<(EdgeId, FilletGeomId)> {
        let Some(EntityRef::Face(face)) = self.fillet_vertex(v)?.point_class_object() else {
            return Err(broken_link(OP_INT_FILLET, SPLIT_END_OFF_FACE));
        };
        target
            .face(face)?
            .surface
            .as_ref()
            .ok_or_else(|| broken_link(OP_INT_FILLET, SUPPORT_NO_SURFACE))?;
        let mut rail = None;
        for incident in vertex::edges(self.brep(), v, None)? {
            if self.fillet_edge(incident)?.fillet_edge_type() == FilletEdgeType::Rail
                && rail.replace(incident).is_some()
            {
                return Err(defect(OP_INT_FILLET, SPLIT_END_RAILS));
            }
        }
        let rail = rail.ok_or_else(|| broken_link(OP_INT_FILLET, SPLIT_END_NO_RAIL))?;
        let (prim, mate) = self.p5_prim_mate(rail, OP_INT_FILLET)?;
        let own = self
            .eu_geom(prim)?
            .or(self.eu_geom(mate)?)
            .ok_or_else(|| broken_link(OP_INT_FILLET, EU_NO_GEOM))?;
        Ok((rail, own))
    }

    /// If this side cut starts at a smooth seam, its other end gives the
    /// distance between the two rails at the seam; with that end, the tangent end.
    fn tangent_seam_span(&self, k: &Kernel, v: VertexId) -> Result<Option<(f64, VertexId)>> {
        k.check_cancelled(OP_INT_FILLET)?;
        for side in vertex::edges(self.brep(), v, None)? {
            k.check_cancelled(OP_INT_FILLET)?;
            if self.fillet_edge(side)?.fillet_edge_type() == FilletEdgeType::FilletXSideFace {
                let (a, b) = self.edge_ends(side, OP_INT_FILLET)?;
                let far = if a == v { b } else { a };
                if self.fillet_vertex(far)?.is_tangent_end() {
                    return Ok(Some((
                        self.vertex_point(far)?.distance(self.vertex_point(v)?),
                        far,
                    )));
                }
            }
        }
        Ok(None)
    }

    /// The curved face a split end of a side edge sits on: the face the side curve
    /// must stay on (#23831). None where no end is classified on a curved face (the
    /// plane through the corner then holds the curve).
    ///
    /// # Errors
    ///
    /// A refusal at the face ([`BlendFailure::SplitEndSupportNotPlanar`]) when an end
    /// of the edge is off that curved face; those of the face queries.
    pub fn curved_split_end_support(
        &self,
        k: &Kernel,
        target: &mut Brep,
        ends: [VertexId; 2],
        tol: f64,
    ) -> Result<Option<FaceId>> {
        for v in ends {
            let Some(EntityRef::Face(face)) = self.fillet_vertex(v)?.point_class_object() else {
                continue;
            };
            let Some(surface) = target.face(face)?.surface.as_ref() else {
                continue;
            };
            if crate::blend::fillet_cliff_overflow::plane_of(k, surface)?.is_some() {
                continue;
            }
            for end in ends {
                let point = self.vertex_point(end)?;
                if crate::query::face::p1::point_on_face(k, target, face, point, tol)?.is_none() {
                    // neither the plane through the corner nor the face's own surface
                    // holds the side curve: a fact of the body's support face
                    return Err(Failure::new(
                        OP_SIDE,
                        BlendFailure::SplitEndSupportNotPlanar { face },
                    )
                    .at(EntityRef::Face(face))
                    .into_error());
                }
            }
            return Ok(Some(face));
        }
        Ok(None)
    }

    /// The ends and the curve of a rail-limited pair: each end its rail's crossing with
    /// the opposite fillet, the fillets intersected between them. With `split_turn`, an
    /// end at a tangent seam takes its crossing on its own face and the pair the split
    /// mitre (#14073), and an end off the seam the crossing on its face where there is one;
    /// without, each end the nearest crossing and the fillets' intersection, as before.
    pub fn rail_limited_section(
        &mut self,
        k: &Kernel,
        pair: &RailLimitedPair<'_>,
        target: &mut Brep,
        split_turn: bool,
    ) -> Result<SrfSrfCurves> {
        let [start, end] = pair.ends;
        let [g1, g2] = pair.geoms;
        let [s1, s2] = pair.surfaces;
        let tol = pair.tol;
        let mut points = pair.from;
        let mut section_on_second = None;
        for (v, point) in [start, end].into_iter().zip(points.iter_mut()) {
            let (rail, own) = self.split_end_rail(v, target)?;
            let opposite = if own == g1 {
                s2
            } else if own == g2 {
                s1
            } else {
                return Err(broken_link(OP_INT_FILLET, SPLIT_END_OTHER_GEOM));
            };
            let curve = edge::curve(self.brep(), rail)?
                .ok_or_else(|| broken_link(OP_INT_FILLET, RAIL_NO_CURVE))?;
            let Some(EntityRef::Face(face)) = self.fillet_vertex(v)?.point_class_object() else {
                return Err(broken_link(OP_INT_FILLET, SPLIT_END_OFF_FACE));
            };
            // an empty search: the rail may not reach the opposite fillet surface
            let found = if split_turn {
                let (crossings, or_nearest) =
                    if let Some((span, _)) = self.tangent_seam_span(k, v)? {
                        // Use the sections of the round cut by the face across the seam.
                        section_on_second = Some(own == g1);
                        let forward = edge::start_vertex(self.brep(), rail)? == Some(v);
                        let crossings =
                            tangent_rail_crossings(k, curve, opposite, *point, span, forward, tol)?;
                        (crossings, false)
                    } else {
                        (super::p4::rail_crossings(k, curve, opposite, tol)?, true)
                    };
                nearest_crossing_on_face(k, crossings, *point, or_nearest, |q| {
                    Ok(crate::query::face::p1::point_on_face(k, target, face, q, tol)?.is_some())
                })?
            } else {
                super::p4::rail_crossing_nearest(k, curve, opposite, *point, tol)?
                    .map(|(_, crossing)| crossing)
            };
            *point = found.ok_or_else(|| {
                SolidError::blend(
                    OP_INT_FILLET,
                    BlendFailure::SplitEndRailMissesFillet { tolerance: tol },
                )
            })?;
        }
        let [p, q] = points;
        set_vertex_point(self.brep_mut(), start, p)?;
        set_vertex_point(self.brep_mut(), end, q)?;
        if let Some(second) = section_on_second {
            return super::tangent_end_rib::split_mitre(k, [s1, s2], points, second, tol);
        }
        let mut direction = q - p;
        srf_srf_intersection(
            k,
            self,
            Some(start),
            Some(end),
            Some(&mut direction),
            None,
            s1,
            s2,
            tol,
            pair.angle_tol,
            true,
            None,
        )
    }

    /// Not upstream (T-4812): the trim of the cross section `e` on the other round of the pair,
    /// `surface2`, from `line`, the UV line joining the section's ends on that round. The
    /// section's curve is the first round's section, lifted at that round's own parameters, and
    /// the line is a trim of it only where the round puts the line's point at each parameter on
    /// the edge's point at the same one. Two rounds parametrise the section they share alike
    /// only where their sections are built alike: beside a round kept as its definition (its
    /// section an arc in one rational span), a round built exactly (an arc in two) puts the
    /// line's points up to 0.15 mm from the edge's at the same parameter, though both lie on the
    /// same arc, and the face is cut where the trim runs (its mesh left the face out). So the
    /// line is evaluated on the round at [`SLIP_SAMPLES`] parameters inside the edge's interval:
    /// one farther than the drop's own tolerance (`50 tol`, as [`super::p4::create_uv_curve`]
    /// drops the ends) from the edge's point shows the line slipping along the section, and the
    /// trim is then the edge lifted onto the round at its own parameters ([`lifted_trim`], as for
    /// a section running across a round, #23151), proved within `tol`, else within `50 tol`. A
    /// line that does not slip at any of them is kept, as before, and so is one no lifted trim
    /// is proved for (a point of the section with no foot on the round: never refused here).
    /// Bounded: the samples and [`lifted_trim`]'s own bound.
    ///
    /// # Errors
    ///
    /// Those of the evaluations, the drops, the fit and the enclosure.
    ///
    /// [`lifted_trim`]: crate::blend::blend_corner::proved_trim::lifted_trim
    pub fn section_trim_on_other_round(
        &self,
        k: &Kernel,
        e: EdgeId,
        surface2: &Surface,
        line: Curve,
        tol: f64,
    ) -> Result<Curve> {
        use crate::blend::blend_corner::proved_trim::lifted_trim;
        let section = self
            .brep()
            .edge(e)?
            .curve
            .clone()
            .ok_or_else(|| broken_link(OP_CROSS, SECTION_NO_CURVE))?;
        let reach = 50.0 * tol;
        let ivl = section.natural_interval();
        let mut slips = false;
        for i in 1..SLIP_SAMPLES {
            let t = ivl.min() + (ivl.max() - ivl.min()) * (f64::from(i) / f64::from(SLIP_SAMPLES));
            let uv = line.evaluate_point(k, t)?;
            let on_round = surface2.evaluate_point(k, Point2::new(uv.x, uv.y))?;
            // (NaN compares false: a point that does not evaluate is not a slip shown)
            if on_round.distance(section.evaluate_point(k, t)?) > reach {
                slips = true;
                break;
            }
        }
        if !slips {
            return Ok(line);
        }
        for within in [tol, reach] {
            if let Some(lifted) = lifted_trim(k, surface2, &section, within)? {
                return Ok(lifted);
            }
        }
        // a section whose points have no foot on the round (along a side of its domain) keeps
        // the line, as before
        Ok(line)
    }

    /// The side cut of fillet edge `ends` as the fillet surface's intersection with the
    /// side face's surface `surface` (`sm_SrfSrfIntersection`), leaving the start along
    /// `dir`; an original face's own surface with its trimmed surface cache.
    #[allow(clippy::too_many_arguments)]
    pub fn side_face_intersection(
        &mut self,
        k: &Kernel,
        [start_fv, end_fv]: [VertexId; 2],
        dir: &mut Vec3,
        fillet_surface: &Surface,
        surface: Option<&Surface>,
        surface2_id: Option<ExecutiveErrorObject>,
        target: &mut Brep,
        [approx_tol, ang_tol]: [f64; 2],
    ) -> Result<SrfSrfCurves> {
        match surface {
            Some(surface) => {
                // the original face's own surface (`pFace->GetSurface()`): its
                // trimmed surface cache is the face's, made with its boundary
                let mut services;
                let face_context = match surface2_id {
                    Some(ExecutiveErrorObject::TargetFaceSurface {
                        face,
                        extended: false,
                    }) => {
                        services = BrepFaceServices::new(target);
                        Some((
                            &mut services as &mut dyn SurfaceSolveContext<CacheObject>,
                            [None, Some(CacheObject::Surface(face))],
                        ))
                    }
                    _ => None,
                };
                srf_srf_intersection_with_context(
                    k,
                    self,
                    Some(start_fv),
                    Some(end_fv),
                    Some(dir),
                    None,
                    fillet_surface,
                    surface,
                    approx_tol,
                    ang_tol,
                    false,
                    None,
                    face_context,
                )
            }
            // NER(pSurf2)
            None => Err(broken_link(OP_SIDE, END_FACE_NO_SURFACE)),
        }
    }

    /// Cut the seam between the vertex on the old edge and the new contact.
    pub fn trim_tangent_cap(
        &mut self,
        k: &Kernel,
        e: EdgeId,
        curve: Curve,
        points: [Point3; 2],
        tol: f64,
    ) -> Result<()> {
        // T's points at the two vertices: both lie on it, to the fillet's tolerance.
        let curve_ivl = curve.natural_interval();
        let mut params = [0.0_f64; 2];
        for (param, p) in params.iter_mut().zip(points) {
            let drop =
                curve.drop_point(k, &curve_ivl, p, None, tol, None, SolverOperation::Minimize)?;
            if !drop.success || drop.distance > tol {
                self.fillet_edge_mut(e)?
                    .set_status(FilStatus::EndPntDropFailure);
                return Err(defect(OP_SEAM, SEAM_END_OFF));
            }
            *param = drop.parameter;
        }

        let mut new_curve = curve;
        let [p0, p1] = params;
        let mut trim = Extent1d::from_min_max(smin(p0, p1), smax(p0, p1));
        new_curve.trim(k, &mut trim, TrimMode::Notify)?;
        if p0 > p1 {
            // ReverseParameterization(sTrimIvl, sTrimIvl): the interval stays the same
            let _ = new_curve.reverse_parameterization(k, &trim)?;
        }

        // side effect: delete current this->UVTrimCurves
        set_edge_curve(self.brep_mut(), e, Some(new_curve))?;
        Ok(())
    }

    /// `SmFilletEdge::MakeFilletEdge(pPseudoBrep, pStartVertex, pEndVertex,
    /// rpNewFilletEdge, cpCorner)`: a new fillet edge (no curve) from `start` to `end`
    /// with two edge uses (primary `SM_OT_SAME` at the start, mate `SM_OT_OPPOSITE` at
    /// the end) and their fillet vertex uses.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for a missing vertex; those of the edge use constructor
    /// ([`FilletBrep::new_fillet_edgeuse`]); [`SolidError::NotFound`] for dangling ids.
    pub fn make_fillet_edge(
        &mut self,
        start: Option<VertexId>,
        end: Option<VertexId>,
        corner: Option<FilletCornerId>,
    ) -> Result<EdgeId> {
        // Check input
        let start = start.ok_or_else(|| broken_link(OP_MAKE_EDGE, NO_EDGE_VERTEX))?;
        let end = end.ok_or_else(|| broken_link(OP_MAKE_EDGE, NO_EDGE_VERTEX))?;
        self.fillet_vertex(start)?;
        self.fillet_vertex(end)?;

        // allocate the FilletEdge
        let new_e = self.new_fillet_edge(start, end, corner)?;
        // allocate 1st and 2nd FilletEdgeuse
        let eu1_id = self.new_fillet_edgeuse()?;
        let eu2_id = self.new_fillet_edgeuse()?;
        // allocate the FilletVertexuses - connect them to the FilletEdgeuses
        let vu1 = new_fillet_vertexuse(self)?;
        self.set_vertexuse_property(vu1, eu1_id)?;
        let vu2 = new_fillet_vertexuse(self)?;
        self.set_vertexuse_property(vu2, eu2_id)?;

        // Put VU1 into start vertex list and VU2 into end vertex
        vertex_post_insert(self.brep_mut(), start, vu1)?;
        vertex_post_insert(self.brep_mut(), end, vu2)?;

        // Put EU1 and EU2 into edge - Make EU1 the Primary Edgeuse
        set_eu_orientation(self.brep_mut(), eu1_id, OrientType::Same)?;
        set_eu_orientation(self.brep_mut(), eu2_id, OrientType::Opposite)?;
        edge_insert(self.brep_mut(), new_e, eu1_id, true)?;
        edge_insert(self.brep_mut(), new_e, eu2_id, false)?;

        // Attach edgeuses to vertexuses (2nd half of backpointer set)
        self.set_edgeuse_fillet_vertexuse(eu1_id, Some(vu1))?;
        self.set_edgeuse_fillet_vertexuse(eu2_id, Some(vu2))?;
        Ok(new_e)
    }

    /// `SmFilletGeom::MakeRailEdge(pPseudoBrep, lRailIndex, rpNewRail)`: a new rail
    /// edge (`SM_FE_RAIL`, no curve) of geometry `g` between two new fillet vertices,
    /// with two edge uses and their vertex uses; it becomes the geometry's rail
    /// `rail_index` and its vertices join the geometry's vertices.
    ///
    /// # Errors
    ///
    /// Those of the edge use constructor ([`FilletBrep::new_fillet_edgeuse`]);
    /// [`SolidError::InvalidInput`] for a rail index above 1.
    pub fn make_rail_edge(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        rail_index: usize,
    ) -> Result<EdgeId> {
        self.geom(g)?;
        if rail_index > 1 {
            return Err(SolidError::invalid_input(
                OP_RAIL_EDGE,
                "rail index above 1",
            ));
        }
        // the edge's vertices are its uses' (SmFilletEdge(pPseudoBrep) has none); the
        // two fillet vertices are made first so that the edge record can name them
        let start_vert = new_fillet_vertex(k, self)?;
        let end_vert = new_fillet_vertex(k, self)?;
        let rail = self.new_fillet_edge(start_vert, end_vert, None)?;
        self.fillet_edge_mut(rail)?
            .set_fillet_edge_type(FilletEdgeType::Rail);

        let new_eu1 = self.new_fillet_edgeuse()?;
        let new_eu2 = self.new_fillet_edgeuse()?;
        let vu1 = new_fillet_vertexuse(self)?;
        self.set_vertexuse_property(vu1, new_eu1)?;
        let vu2 = new_fillet_vertexuse(self)?;

        // Put VU1 into start vertex list and VU2 into end vertex
        vertex_post_insert(self.brep_mut(), start_vert, vu1)?;
        vertex_post_insert(self.brep_mut(), end_vert, vu2)?;
        self.set_vertexuse_property(vu2, new_eu2)?;
        edge_insert(self.brep_mut(), rail, new_eu1, true)?;
        edge_insert(self.brep_mut(), rail, new_eu2, false)?;
        self.set_edgeuse_fillet_vertexuse(new_eu1, Some(vu1))?;
        self.set_edgeuse_fillet_vertexuse(new_eu2, Some(vu2))?;

        let geom = self.geom_mut(g)?;
        geom.set_rail(rail_index, Some(rail));
        geom.vertices.push(start_vert);
        geom.vertices.push(end_vert);
        Ok(rail)
    }

    /// Not upstream (WR-664): the UV trim curves of geometry `g` on its fillet surface that
    /// end at the rail's end vertex `v` (its end curves and cross sections; none of its
    /// rails, `rail` among them) end at `uv`, the rail's end the near-knot snap moved. They
    /// were built before `TrimRailCurves` and end at the vertex; the drop of the vertex onto
    /// the rail finds that end to the solve's accuracy, and the snap then moves the rail's
    /// end along it by a rail length of about the zone tolerance (the snap's length test is
    /// accurate to 1 % of it). A curve left at the vertex opens the fillet
    /// face's loop at that corner by as much: the face builder closes a loop corner on
    /// whichever side it meets first (`sm_FixUVTrimCurves`), and a rail's UV curve is
    /// later dropped again from its trimmed 3D curve, so only a curve that ends where the
    /// rail does keeps the loop closed.
    ///
    /// # Errors
    /// [`SolidError::NotFound`] for a dangling id; `SM_ERR_NULL_POINTER` for an edge use
    /// without vertex use or vertex; those of the curve edit (a UV curve that is not a
    /// B-spline or line); cancellation.
    pub fn end_curves_follow_rail_end(
        &mut self,
        k: &Kernel,
        g: FilletGeomId,
        rail: EdgeId,
        v: VertexId,
        uv: Point2,
    ) -> Result<()> {
        let geom = self.geom(g)?;
        let mut rails: Vec<EdgeId> = vec![rail];
        rails.extend([geom.rail(0), geom.rail(1)].into_iter().flatten());
        rails.extend(geom.other_rails1.iter().chain(&geom.other_rails2));
        let side = geom.side_eus.clone();
        let mut uses = side.clone();
        // (a side curve's pseudo edge use has no loop use, so no face: its UV curve is on the
        // fillet surface, where its end move is judged, #21226)
        let fillet_surface = geom.fillet_surface(None)?.map(exact_surface).transpose()?;
        for &eu in &geom.ref_eus {
            if !uses.contains(&eu) {
                uses.push(eu);
            }
        }
        for eu in uses {
            k.check_cancelled(OP_TRIM)?;
            let rec = self.brep().edgeuse(eu)?;
            let Some(e) = rec.edge.filter(|e| !rails.contains(e)) else {
                continue;
            };
            if rec.uv_trim_curve.is_none() {
                continue;
            }
            let same = rec.orientation == OrientType::Same;
            let start = eu_vertex(self.brep(), eu, OP_TRIM)?;
            let end = edge::other_vertex(self.brep(), e, Some(start))?;
            // the curve runs along the edge: the use's start is its first end when the use
            // is `SM_OT_SAME`
            let edit_start = match (start == v, end == Some(v)) {
                (true, false) => same,
                (false, true) => !same,
                // a closed edge at v, or one not at v
                _ => continue,
            };
            // (the move judged on the use's face's surface too, #21226)
            let surface = match crate::topology::face::p2::edgeuse_surface_copy(self.brep(), eu)? {
                Some(s) => Some(s),
                None if side.contains(&eu) => {
                    fillet_surface.as_ref().map(exact_surface).transpose()?
                }
                None => None,
            };
            let Some(curve) = self.brep_mut().edgeuse_mut(eu)?.uv_trim_curve.as_mut() else {
                continue;
            };
            crate::topology::face::p2::edit_uv_end_point(
                k,
                curve,
                uv,
                edit_start,
                surface.as_ref(),
            )?;
        }
        Ok(())
    }

    /// The trims at the end of `TrimRailCurves`: the rail's curve, then its mate's UV
    /// curve (the original face's, when it has one), then its primary use's UV curve,
    /// each with the (possibly snapped) interval. Each trim reads
    /// `SmTol::GetZoneTol3d(curve)` of the curve's holder ([`held_curve_zone_tol_3d`]).
    /// The primary use's UV curve is the iso-v line `v = iso_v` `TrimRailCurves` made; it
    /// is built again on the interval its trim kept ([`trim_iso_v_line`]).
    pub fn trim_rail_and_uv_curves(
        &mut self,
        k: &Kernel,
        rail: EdgeId,
        prim: EdgeuseId,
        mate: EdgeuseId,
        trim_ivl: &mut Extent1d,
        iso_v: f64,
    ) -> Result<()> {
        let rail_tol = held_curve_zone_tol_3d(k, self.brep(), Some(rail))?;
        let mate_edge = self.brep().edgeuse(mate)?.edge;
        let mate_tol = held_curve_zone_tol_3d(k, self.brep(), mate_edge)?;
        let prim_edge = self.brep().edgeuse(prim)?.edge;
        let prim_tol = held_curve_zone_tol_3d(k, self.brep(), prim_edge)?;
        self.brep_mut()
            .edge_mut(rail)?
            .curve
            .as_mut()
            .ok_or_else(|| broken_link(OP_TRIM, RAIL_NO_CURVE))?
            .trim_with_zone_tol(k, trim_ivl, TrimMode::Notify, rail_tol)?;
        if let Some(c) = self
            .brep_mut()
            .edgeuse_mut(mate)?
            .uv_trim_curve
            .as_mut()
            .filter(|c| is_b_spline(c))
        {
            c.trim_with_zone_tol(k, trim_ivl, TrimMode::Notify, mate_tol)?;
        }
        let prim_uv = self
            .brep_mut()
            .edgeuse_mut(prim)?
            .uv_trim_curve
            .as_mut()
            .ok_or_else(|| broken_link(OP_TRIM, PRIM_NO_UV))?;
        trim_iso_v_line(k, prim_uv, trim_ivl, prim_tol, iso_v)
    }
}

/// The target of [`FilletBrep::calc_cross_section_with_lookup`]: read-only, or at hand
/// mutably so that a face's trimmed surface cache can be made.
pub enum CrossSectionTarget<'a> {
    Shared(&'a Brep),
    Live(&'a mut Brep),
}

impl CrossSectionTarget<'_> {
    pub fn brep(&self) -> &Brep {
        match self {
            Self::Shared(b) => b,
            Self::Live(b) => b,
        }
    }
}

/// Whether `surface`, within its natural domain, holds each of `points` within `tol`.
///
/// # Errors
/// Those of the drops but a drop that finds no foot (which does not hold).
pub fn holds(k: &Kernel, surface: &Surface, points: &[Point3], tol: f64) -> Result<bool> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    for &p in points {
        let dropped = match surface.drop_point::<crate::surface::surface::p4::NoObject>(
            k,
            p,
            &domain,
            &crate::surface::surface::p5::DropPointOptions::default(),
        ) {
            Ok(d) => d,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(false),
        };
        if !dropped.success || dropped.gap > tol {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The surface upstream's pointer (`GetFilletSurface()`, `pFace->GetSurface()`, an
/// extended surface) stands for, as a copy: the knots exactly as they are (the copy
/// constructor's `sm_FixupKnotVector` can move near-coincident knots) and the owner
/// kept, as the pointer has it (a face-owned copy's solves classify on its face where
/// upstream's do).
pub fn exact_surface(s: &Surface) -> Result<Surface> {
    s.clone_for_evaluation()
}

/// `DropVectors(uv, TRUE, TRUE, 1, &direction, &uv_dir)`.
pub fn drop_vector(k: &Kernel, surface: &Surface, uv: Point2, direction: Vec3) -> Result<Vec2> {
    let dropped = drop_vectors_at(k, surface, uv, Side::Left, Side::Left, &[direction])?;
    dropped
        .first()
        .copied()
        .ok_or_else(|| broken_link(OP_END, NO_DROPPED_VECTOR))
}

/// `(void*)pFace->GetSurface()` as an intersection point's user pointer (`None` for a
/// face without surface).
pub fn user_surface(
    target: &Brep,
    face: FaceId,
) -> Result<Option<crate::intersect::surface_intersector::p1::UserSurface>> {
    Ok(target
        .face(face)?
        .surface
        .clone()
        .map(|s| crate::intersect::surface_intersector::p1::UserSurface(std::sync::Arc::new(s))))
}

/// `SmTol::GetZoneTol3d(pCurve)` for a curve held by an edge, or by an edge use (a UV
/// trim curve, whose `SmCurve::GetEdge` is the edge use's owning edge): that edge's
/// tolerance (`SmEdge::GetTolerance`, zero on a fillet B-rep's rails); the system zone
/// tolerance when there is no edge. `SmBSplineCurve::Trim` maps it to parameter space
/// to find degenerate end spans to remove.
/// The fork's `sm_SnapRailEndToKnot` (tangency-labs/smlib@7d79866, WR-664), not
/// upstream: where a rail is trimmed
/// at an end vertex, the parameter `param` found for the vertex, or the farthest of the
/// rail's knots inside `trim_ivl` past it (above it for the trim's start, below it for its
/// end) that the rail reaches from `param` within `zone_tol`. A trim at `param` would leave
/// an end span shorter than the zone tolerance with coincident control points: an internal
/// point singularity of the rail and of the face curves trimmed with it. The fork takes the
/// nearest such knot only; where a second one lies within the zone tolerance (two knots
/// 2^-20 apart on `sphere_diff_3cylinders`' rails), that left the span between them as the
/// end span (#19075). A knot past the zone tolerance from `param` can still lie closer
/// than it to the one taken: the end moves at most `zone_tol` along the rail, as in the
/// fork. `rail_tol` is the rail edge's zone tolerance, read by the length
/// (`SmTol::GetZoneTol3d` of the curve).
///
/// # Errors
///
/// Those of the rail's knots (`GetKnots`), its points, the interval and the length, and
/// a cancellation.
#[allow(clippy::too_many_arguments)]
pub fn snap_rail_end_to_knot(
    k: &Kernel,
    rail: &Curve,
    rail_tol: f64,
    trim_ivl: &Extent1d,
    zone_tol: f64,
    start: bool,
    param: f64,
) -> Result<f64> {
    let (knots, _) = rail.knots(k, None)?;
    // the rail's knots inside the trim past param, nearest first
    let mut inward: Vec<f64> = knots
        .iter()
        .copied()
        .filter(|&kn| {
            if start {
                kn > param && kn < trim_ivl.max()
            } else {
                kn < param && kn > trim_ivl.min()
            }
        })
        .collect();
    inward.sort_by(|a, b| (a - param).abs().total_cmp(&(b - param).abs()));
    inward.dedup();
    if inward.is_empty() {
        return Ok(param);
    }
    // (not the fork's, #19075) the farthest of them the rail reaches from param within the
    // zone tolerance: a knot within it of the one the fork takes would leave the span
    // between the two, shorter than the zone tolerance, as the rail's end span. Every
    // length is measured from param, so the end moves no farther than the fork's bound;
    // the length grows with the distance from param, so the first knot past the tolerance
    // ends the walk. The chord is never longer than the rail between its ends, so a chord
    // past the tolerance ends it without the length.
    let start_pnt = rail.evaluate_point(k, param)?;
    let mut snapped = param;
    for kn in inward {
        k.check_cancelled(OP_TRIM)?;
        // (written to accept: a NaN chord goes on to the length)
        let chord_past = start_pnt.distance(rail.evaluate_point(k, kn)?) > zone_tol;
        if chord_past {
            break;
        }
        let mut between = Extent1d::default();
        // smos_Min / smos_Max
        let (lo, hi) = if param < kn { (param, kn) } else { (kn, param) };
        between.set_min_max(lo, hi)?;
        let length = rail.length_with_zone_tol(k, &between, 0.01 * zone_tol, Some(rail_tol))?;
        // (written to accept: a NaN length takes no knot)
        let within = length <= zone_tol;
        if !within {
            break;
        }
        snapped = kn;
    }
    Ok(snapped)
}

pub fn held_curve_zone_tol_3d(k: &Kernel, b: &Brep, holder: Option<EdgeId>) -> Result<f64> {
    Ok(match holder {
        Some(e) => edge::tolerance(b, e)?,
        None => crate::geom::tol::zone_tol_3d(k, crate::geom::tol::SmallTopoType::NormalSize),
    })
}

// Why each step that fails here is the kernel's fault (`BlendFailure::Defect`).

/// Why the round's definition has no point at a section ([`definition_section_in_plane`]).
const NO_DEFINITION_POINT: &str = "the round's definition evaluated at a section returned no \
     point, though it returns one row per order asked, the point first";
/// Why an edge use has no vertex use.
pub const EU_NO_VERTEXUSE: &str = "an edge use has no vertex use, though the kernel makes every \
     edge use with its vertex use";
/// Why a vertex use has no vertex.
pub const VU_NO_VERTEX: &str = "a vertex use has no vertex, though the kernel inserts every vertex \
     use into its vertex";
/// Why a fillet geometry has no solver.
pub const GEOM_NO_SOLVER: &str = "the fillet geometry has no solver, though every geometry is made \
     by its solver and keeps it";
/// Why a fillet edge has no primary edge use.
pub const FE_NO_PRIMARY_EU: &str = "a fillet edge has no primary edge use, though the kernel makes \
     every fillet edge with its edge uses";
/// Why an edge use has no mate.
pub const EU_NO_MATE: &str = "an edge use of a fillet edge has no mate, though the kernel makes the \
     edge uses of a fillet edge in mated pairs";
/// Why a fillet edge has no vertex.
pub const FE_NO_VERTEX: &str = "a fillet edge has no vertex at an end, though the kernel builds \
     every fillet edge between two fillet vertices";
/// Why a bevel's split end is not on its support face.
const SPLIT_END_OFF_FACE: &str = "the bevel's split end is not classified to a support face, \
     though the corner places each split end on the support its remaining rail rolls on";
/// Why an original face has no surface.
pub const SUPPORT_NO_SURFACE: &str = "the original face has no surface, though the solver traced \
     the fillet's rail on that face's surface";
/// Why more than one rail ends at a split end.
const SPLIT_END_RAILS: &str = "more than one rail ends at the bevel's split end, though a split \
     end lies on its one remaining rail";
/// Why no rail ends at a split end.
pub const SPLIT_END_NO_RAIL: &str = "no rail ends at the bevel's split end, though a split end lies \
     on its remaining rail";
/// Why an edge use has no fillet geometry.
pub const EU_NO_GEOM: &str = "an edge use has no fillet geometry, though the solver or corner that \
     made it assigns the geometry it lies on";
/// Why a split end's rail is of neither fillet.
const SPLIT_END_OTHER_GEOM: &str = "the split end's rail belongs to neither fillet geometry of \
     the fillet/fillet edge, though it bounds one of the two fillets that edge joins";
/// Why a rail has no curve.
pub const RAIL_NO_CURVE: &str = "a rail has no curve, though the solver gives every rail its curve \
     before the edges between rails are calculated";
/// Why an intersection gave no curve.
pub const SSI_NO_CURVE: &str = "the surfaces' intersection succeeded but gave no curve of a \
     B-spline class, though its intersectors build their curves as B-splines, lines or conics \
     and it fails rather than return a curve of another kind";
/// Why a fillet vertex has no corner.
pub const VERTEX_NO_CORNER: &str = "the fillet vertex has no corner, though the executive makes \
     these vertices at a corner and records it on them";
/// Why no fillet/fillet edge ends at the vertex.
pub const NO_FXF_EDGE: &str = "no fillet/fillet edge ends at the corner's fillet/fillet vertex, \
     though the corner makes the vertex as that edge's end";
/// Why the other end of a fillet/fillet edge is not processed.
pub const OTHER_END_NOT_PROCESSED: &str = "the other end of the fillet/fillet edge is not \
     processed yet, though the corner calculates this end only once the other end is placed";
/// Why a corner has no vertex.
pub const CORNER_NO_VERTEX: &str = "the corner has no vertex of the body, though every corner is \
     built at a vertex of the body";
/// Why a fillet/fillet edge has no curve.
pub const FXF_NO_CURVE: &str = "the fillet/fillet edge has no curve, though it either had one or \
     was just given the intersection's";
/// Why a fillet/fillet edge use has no UV curve to reverse.
pub const FXF_NO_UV: &str = "an edge use of the fillet/fillet edge has no UV curve to reverse, \
     though the edge's UV curves on the two fillet surfaces were set with its curve";
/// Why a fillet geometry has no fillet surface.
pub const GEOM_NO_SURFACE: &str = "the fillet geometry has no fillet surface, though the solver \
     gives every geometry its surface before its edges are calculated";
/// Why a fillet edge has no original face.
pub const FE_NO_ORIGINAL_FACE: &str =
    "the fillet edge has no original face, though the kernel \
     sets one on every fillet edge it makes on a face of the body";
/// Why the UV curve creation gave no curve.
pub const SECTION_NO_CURVE: &str = "the cross section's UV curve creation succeeded with neither a \
     3D nor a UV curve, though it joins the two vertices by a UV curve";
/// Why a closed cross section has no second UV curve.
pub const CLOSED_NO_SECOND_UV: &str = "the cross section on a closed fillet surface has no second \
     UV curve, though the UV curve creation makes one at each of the surface's closing edges";
/// Why a closed cross section has no geometry.
pub const CLOSED_NO_GEOM: &str = "the cross section of a closed join has no fillet geometry, though \
     a closed join's cross section lies on its own fillet surface";
/// Why an edge's end vertices are not processed.
pub const ENDS_NOT_PROCESSED: &str = "an end vertex of the fillet edge is not processed yet, though \
     the corner calculates its edges only after placing both their vertices";
/// Why a corner's edge has no corner.
pub const NO_CORNER: &str = "the fillet edge's curve was asked for without its corner, though the \
     corners calculate these edges, each passing itself";
/// Why both ends of a side edge are tangent ends.
pub const TWO_TANGENT_ENDS: &str = "both ends of the side edge are tangent ends, though a corner \
     marks as tangent only the end where its rail crosses the tangent seam";
/// Why a G^n geometry has no centre line.
pub const NO_CENTRE_LINE: &str = "the G^n fillet geometry has no centre line, though the solver \
     builds it with the fillet surface";
/// Why a solver has no surface for a rail.
pub const SOLVER_NO_SURFACE: &str = "the solver has no surface for a rail, though it traced each \
     rail on its own support's surface";
/// Why a geometry has no rail.
pub const GEOM_NO_RAIL: &str = "the fillet geometry has no rail at an index below two, though the \
     solver gives every geometry its two rails";
/// Why a rail has no UV curve on its face.
pub const RAIL_NO_UV: &str = "the rail has no UV curve on its original face, though the solver \
     traced it on that face";
/// Why the end face has no surface.
pub const END_FACE_NO_SURFACE: &str = "the face the end rib is cut on has no surface, though the \
     rail ends on that face of the body, whose surface the solver traced it on";
/// Why an extended edge has no original edge.
pub const FE_NO_ORIGINAL_EDGE: &str = "the fillet edge has no original edge, though the kernel sets \
     one on every fillet edge it makes along an edge of the body";
/// Why the corner names no end face.
pub const NO_EXTENDED_END_FACE: &str = "the corner names no end face, though past a tangent side \
     edge its topology picks the end face this edge bounds and extends it";
/// Why a face of the extended edge has no surface.
pub const EXTENDED_FACE_NO_SURFACE: &str = "a face of the extended edge has no surface, though the \
     edge's curve was made where its faces' surfaces meet";
/// Why a turned-back cap edge does not end at the foot edge's vertex.
pub const TURNED_BACK_OFF_N: &str = "neither end of the turned-back cap edge is on the foot edge's \
     vertex, though the corner makes the cap edge with an end there";
/// Source of errors constructing and trimming a tangent seam.
pub const OP_SEAM: &str = "blend::fillet_geom::p5::FilletBrep::calc_edge_on_tangent_seam";
/// Why the tangent seam has no curve.
pub const SEAM_NO_CURVE: &str = "the tangent seam has no curve, though the corner found it tangent \
     by evaluating its curve at the vertex";
/// Why the extended seam curve has no B-spline.
pub const EXTENDED_NOT_B_SPLINE: &str = "the extended seam curve has no B-spline, though the seam's \
     kind is of a B-spline class and its extension is a B-spline";
/// Why the seam curve's extension is not there.
pub const NO_EXTENSION: &str = "the extension of the seam curve by a positive distance returned no \
     curve, though a B-spline curve extends by any distance";
/// Why an end of the cap edge is off the seam.
const SEAM_END_OFF: &str = "an end of the cap edge does not drop onto the tangent seam within \
     the larger of the seam's and the corner's tolerances, though the corner placed both ends \
     on the seam (the tangent end where its rail crosses it, the other at its vertex)";
/// Why a fillet edge is asked for without a vertex.
pub const NO_EDGE_VERTEX: &str = "a fillet edge was asked for without a vertex at an end, though \
     every caller makes it between two fillet vertices it holds";
/// Why the copied geometry's solver has no executive.
pub const SOLVER_NO_EXECUTIVE: &str = "the copied geometry's solver has no executive, though the \
     executive copies only the geometries of its own solvers";
/// Why a rail edge use is asked for without its vertex.
pub const NO_RAIL_VERTEX: &str = "a rail edge use was asked for without its fillet vertex, though \
     every caller makes it at a fillet vertex it holds";
/// Why a solver has no edge use.
pub const SOLVER_NO_EU: &str =
    "the solver has no edge use on the rail's side, though a solver is \
     built on the two edge uses its rails roll along";
/// Why a rail's edge use has no face.
pub const RAIL_EU_NO_FACE: &str = "the solver's edge use has no face and its rail rolled on none, \
     though the solver's edge uses are uses of the body's faces its rails roll on";
/// Why the solver's edge use has no mate.
pub const SOLVER_EU_NO_MATE: &str = "the solver's edge use has no mate, though the edge its rails \
     roll along is a manifold edge of the body, whose uses are mated";
/// Why a rail has no B-spline curve.
pub const RAIL_NOT_B_SPLINE: &str = "the rail has no curve of a B-spline class, though the solver \
     builds every rail's curve as a B-spline";
/// Why a rail runs along neither iso line.
pub const RAIL_NOT_ISO: &str = "the rail runs along neither v iso line of its fillet surface, \
     though the solver builds the fillet surface with its two rails at the ends of its v \
     domain";
/// Why an end vertex does not drop onto its rail.
const RAIL_END_NO_DROP: &str = "the drop of a processed end vertex onto its rail found no point \
     within the widened tolerances tried, though the kernel placed that vertex on that rail";
/// Why a rail's primary use runs against its curve.
pub const START_USE_AGAINST_RAIL: &str = "the rail's primary edge use runs against its curve, \
     though the kernel puts a rail's use that runs with its curve first, as its primary use";
/// Why an end vertex has no solution on its rail.
pub const RAIL_END_NO_SOLUTION: &str = "the point solve of a processed end vertex on its rail found \
     no solution, though the kernel placed that vertex on that rail";
/// Why the rail's one self-intersection is not there.
pub const SELF_INTERSECTION_GONE: &str = "the rail's self-intersection is not there, though exactly \
     one was found";
/// Why the rail's primary use has no UV curve.
const PRIM_NO_UV: &str = "the rail's primary use has no UV curve, though it was just given its \
     iso line on the fillet surface";
/// Why a cliff trim was asked for on another geometry.
pub const NOT_A_CLIFF_ROLLOVER: &str = "the cliff rails were asked to be trimmed on a geometry that \
     is not a cliff rollover, though the rail trim sends only those here";
/// Why a cliff rail's side has no surface.
pub const CLIFF_SIDE_NO_SURFACE: &str = "the cliff rail's side (the other fillet geometry's surface \
     or the original face's) has no surface, though the cliff rail was found where the fillet \
     surface meets it";
/// Why a vector dropped into a surface's UV space is not there ([`drop_vector`]).
const NO_DROPPED_VECTOR: &str = "the drop of one vector into the surface's UV space succeeded \
     but returned no vector, though it returns one per vector given";
