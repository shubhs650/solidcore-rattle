// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p2` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::topology::face::p2::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER, SM_FALSE, SM_TRUE,
};
use crate::geom::a_object;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol::{are_same, zone_tol3d};
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::{Kernel, Rng};
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::query::face::p3 as qf3;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::p7::approx_derivative_lengths;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::Volume;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, LoopuseStart, RegionId,
    VertexId, VertexuseId,
};

pub const OP: &str = "topology::face::p2";

/// `SmFace_TYPE` (`TOPO_BASE_TYPE + 2`).
pub const TYPE: i64 = 16002;

/// `UNSURE`: the "not yet known" value of an `SmBoolean` such as
/// [`crate::topology::Face::rectangular_trim`].
pub use crate::error::SM_UNSURE as UNSURE;

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Ignores a status upstream ignores, keeping [`SolidError::Unported`].
fn ignored<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

// ---- simple data access ---------------------------------------------------------------------

/// `GetSurface`: the face's surface (`None` for a face without one).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn surface(b: &Brep, f: FaceId) -> Result<Option<&Surface>> {
    Ok(b.face(f)?.surface.as_ref())
}

/// The surface of `f`, which upstream dereferences.
pub fn surface_deref(b: &Brep, f: FaceId) -> Result<&Surface> {
    surface(b, f)?.ok_or_else(|| null("face without surface"))
}

/// `GetUVDomain`: the domain of the surface the face uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn uv_domain(b: &Brep, f: FaceId) -> Result<Extent2d> {
    Ok(b.face(f)?.uv_domain)
}

/// `GetTolerance` (`SM_USE_OLDTOL`): the face's stored zone tolerance.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn tolerance(b: &Brep, f: FaceId) -> Result<f64> {
    Ok(b.face(f)?.tolerance)
}

/// `GetUpwardFaceuse`: the face use on the side of the surface normal (the primary
/// one; `None` during construction or destruction).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn upward_faceuse(b: &Brep, f: FaceId) -> Result<Option<FaceuseId>> {
    Ok(b.face(f)?.faceuse)
}

/// `GetFaceuses`: the primary face use and its mate (both `None` without face use).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn faceuses(b: &Brep, f: FaceId) -> Result<(Option<FaceuseId>, Option<FaceuseId>)> {
    let Some(fu) = b.face(f)?.faceuse else {
        return Ok((None, None));
    };
    Ok((Some(fu), b.faceuse(fu)?.mate))
}

/// `GetLoops`: the loops of the primary face use's loop uses selected as
/// [`eu1::faceuse_loopuses`] selects them (all, the outer one, or the uses of
/// `target_loops` on this face use, in their order); none without face use.
///
/// # Errors
///
/// Those of [`eu1::faceuse_loopuses`]; [`SolidError::InvalidInput`] for a selected loop
/// use without loop (upstream stores the null pointer; it is reported instead).
pub fn loops(
    b: &Brep,
    f: FaceId,
    target_loops_only: bool,
    target_loops: Option<&[LoopId]>,
) -> Result<Vec<LoopId>> {
    // Loopuses for this one Faceuse
    let Some(fu) = b.face(f)?.faceuse else {
        return Ok(Vec::new());
    };
    let lus = eu1::faceuse_loopuses(b, fu, target_loops_only, target_loops)?;

    // for every Loopuse - get assoc Loop
    lus.into_iter()
        .map(|lu| {
            b.loopuse(lu)?
                .loop_
                .ok_or_else(|| null("GetLoops: loop use without loop"))
        })
        .collect()
}

/// `GetOuterLoops`: [`loops`] of the outer loop only.
///
/// # Errors
///
/// Those of [`loops`].
pub fn outer_loops(b: &Brep, f: FaceId) -> Result<Vec<LoopId>> {
    loops(b, f, true, None)
}

/// The edge of `eu`, which upstream dereferences.
pub fn edge_deref(b: &Brep, eu: EdgeuseId) -> Result<EdgeId> {
    eu1::edge(b, eu)?.ok_or_else(|| null("edge use without edge"))
}

/// The curve of edge `e`, which upstream dereferences.
pub fn edge_curve(b: &Brep, e: EdgeId) -> Result<&Curve> {
    b.edge(e)?
        .curve
        .as_ref()
        .ok_or_else(|| null("edge without curve"))
}

/// `pSurf->IsSingularity(uv, eDir, dTol3d, TRUE)` (virtual: the plane override, the
/// base body otherwise).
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
            // bPtTestOnly = TRUE, as upstream passes it
            let r = surface.is_singularity(k, uv, tol, true)?;
            Ok((r.singular, r.direction))
        }
    }
}

// ---- static helpers of loop orientation ---------------------------------------------------

/// `sm_CheckSeamCrossing`: when the step from `uv1` to `uv2` jumps more than 90% of a
/// closed direction's period of `domain`, moves `uv1` into `uv2`'s period and adds the
/// period (with the sign of the jump's opposite) to `param_shift`. Returns whether a
/// seam was crossed: `false` for a surface closed in neither direction (upstream
/// returns `SM_SUCCESS` there, `true` as an `SmBoolean`; WR-87).
pub fn check_seam_crossing(
    uv1: &mut Point2,
    uv2: Point2,
    domain: &Extent2d,
    closed_u: bool,
    closed_v: bool,
    param_shift: &mut Vec2,
) -> bool {
    let mut ret = false;

    if !closed_u && !closed_v {
        // nothing can be crossed (upstream returns SM_SUCCESS as an SmBoolean, WR-87)
        return false;
    }

    if closed_u {
        let ivl = domain.u_interval();
        let period = ivl.length();
        let jump = uv2.x - uv1.x;

        // The caller is stepping along the curve in 0.05 increments.
        if jump.abs() > 0.90 * period {
            if uv2.x < uv1.x {
                // Jumped from high end to low.
                param_shift.x += period;
                uv1.x -= period; // Bring prev pt into same period as curr pt.
            } else {
                // Jumped from low end to high.
                param_shift.x -= period;
                uv1.x += period;
            }
            ret = true;
        }
    }

    if closed_v {
        let ivl = domain.v_interval();
        let period = ivl.length();
        let jump = uv2.y - uv1.y;

        // The caller is stepping along the curve in 0.05 increments.
        if jump.abs() > 0.90 * period {
            if uv2.y < uv1.y {
                // Jumped from high end to low.
                param_shift.y += period;
                uv1.y -= period;
            } else {
                // Jumped from low end to high.
                param_shift.y -= period;
                uv1.y += period;
            }
            ret = true;
        }
    }

    ret
}

/// The result of [`are_connected`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Connection {
    /// The end of the first edge use meets the start of the second.
    pub connected: bool,
    /// `pOptOnSingularity`: both ends lie on a singularity (with a gap above the UV
    /// tolerance).
    pub on_singularity: bool,
    /// `pOptCrossesMissingSeam`: the gap spans a missing seam.
    pub crosses_missing_seam: bool,
}

/// `sm_AreConnected`: whether the end of `eu1` (the start of its mate) meets the start
/// of `eu2` in UV space within the end vertex's tolerance mapped to UV; with
/// `singularity_ok` a gap along a singular boundary both ends lie on also connects,
/// with `crosses_missing_seam_ok` a gap of one period of a closed direction (upstream
/// defaults `TRUE` and `FALSE`).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a
/// missing mate, vertex use, vertex, face or surface (upstream dereferences them); those
/// of the surface queries.
pub fn are_connected(
    k: &Kernel,
    b: &mut Brep,
    eu1: EdgeuseId,
    eu2: EdgeuseId,
    singularity_ok: bool,
    crosses_missing_seam_ok: bool,
) -> Result<Connection> {
    // init output
    let mut out = Connection::default();

    // Get end of pEU1 and start of pEU2.
    let mate = eu1::mate(b, eu1)?.ok_or_else(|| null("AreConnected: edge use without mate"))?;
    let vu1 =
        eu1::vertexuse(b, mate)?.ok_or_else(|| null("AreConnected: mate without vertex use"))?;
    let vu2 =
        eu1::vertexuse(b, eu2)?.ok_or_else(|| null("AreConnected: edge use without vertex use"))?;

    // FALSE = don't make UVTrimCurve, if missing use GlobalSolve (statuses ignored
    // upstream; ends whose UV points cannot be computed are not shown connected, as the
    // fork, tangency-labs/smlib 6997962)
    let Some(uv1) = ignored(vu1::compute_uv_point(k, b, vu1, false))? else {
        return Ok(out);
    };
    let Some(uv2) = ignored(vu1::compute_uv_point(k, b, vu2, false))? else {
        return Ok(out);
    };
    let gap_u = (uv2.x - uv1.x).abs();
    let gap_v = (uv2.y - uv1.y).abs();

    let f = eu1::face(b, eu1)?.ok_or_else(|| null("AreConnected: edge use without face"))?;
    let v1 = vu1::vertex(b, vu1)?.ok_or_else(|| null("AreConnected: vertex use without vertex"))?;
    let tol_3d = b.vertex(v1)?.tolerance;
    let surf = surface_deref(b, f)?;
    let uv_tol = map_to_2d(k, tol_3d, uv1, surf)?;

    if uv1.distance(uv2) < uv_tol {
        out.connected = true;
        return Ok(out);
    }

    // when gaps across singularities are allowed
    if singularity_ok {
        let (on_1, dir_1) = is_singularity(k, surf, uv1, tol_3d)?;
        let (on_2, dir_2) = is_singularity(k, surf, uv2, tol_3d)?;

        // both ends are on a singularity
        if on_1 && on_2 {
            out.on_singularity = true;
            let u_like = |d: SurfParamType| d == SurfParamType::U || d == SurfParamType::Both;
            let v_like = |d: SurfParamType| d == SurfParamType::V || d == SurfParamType::Both;

            // check for a properly oriented singularity at the gap
            if dir_1 == SurfParamType::Both && dir_2 == SurfParamType::Both {
                out.connected = true;
                return Ok(out);
            } else if u_like(dir_1) && u_like(dir_2) {
                if gap_v < uv_tol {
                    out.connected = true;
                    return Ok(out);
                }
            } else if v_like(dir_1) && v_like(dir_2) && gap_u < uv_tol {
                out.connected = true;
                return Ok(out);
            }
        }
    }

    // when gaps across MissingSeams are allowed
    if crosses_missing_seam_ok {
        // check for a properly oriented seam gap
        let domain = surf.natural_uv_domain_with_nurb(k)?;
        let (closed_u, _) = surf.is_closed(k, &domain, SurfParamType::U, Some(uv_tol), false)?;
        let (closed_v, _) = surf.is_closed(k, &domain, SurfParamType::V, Some(uv_tol), false)?;

        // when surface is closed
        let crossed = if closed_u && closed_v {
            (gap_u < uv_tol || (gap_u - domain.x_length()).abs() < uv_tol)
                && (gap_v < uv_tol || (gap_v - domain.y_length()).abs() < uv_tol)
        } else if closed_u {
            (gap_u - domain.x_length()).abs() < uv_tol && gap_v < uv_tol
        } else if closed_v {
            (gap_v - domain.y_length()).abs() < uv_tol && gap_u < uv_tol
        } else {
            false
        };
        if crossed {
            out.crosses_missing_seam = true;
            out.connected = true;
            return Ok(out);
        }
    }

    // all done
    Ok(out)
}

// ---- UV trim curve helpers ------------------------------------------------------------------

/// The holder of `eu`'s UV trim curve (the curve `GetUVTrimCurve` returns), which
/// upstream dereferences.
fn uv_trim_curve_holder(b: &Brep, eu: EdgeuseId) -> Result<EdgeuseId> {
    match eu1::uv_trim_curve(b, eu)? {
        (Some(_), Some(owner)) => Ok(owner),
        _ => Err(null("edge use without UV trim curve")),
    }
}

/// The UV trim curve held by `holder`.
pub fn held_curve(b: &Brep, holder: EdgeuseId) -> Result<&Curve> {
    b.edgeuse(holder)?
        .uv_trim_curve
        .as_ref()
        .ok_or_else(|| null("edge use without UV trim curve"))
}

/// Mutable access to the UV trim curve held by `holder`.
pub fn held_curve_mut(b: &mut Brep, holder: EdgeuseId) -> Result<&mut Curve> {
    b.edgeuse_mut(holder)?
        .uv_trim_curve
        .as_mut()
        .ok_or_else(|| null("edge use without UV trim curve"))
}

/// [`edit_end_point`] of the UV trim curve `holder` holds, between the
/// `Notify(SM_NO_PRE_EDIT / SM_NO_POST_EDIT, this, SM_NO_GET_OWNER(this), NULL)` calls
/// `SmBSplineCurve::EditEndPoint` makes (`SM_NO_GET_OWNER` is null): the curve is
/// notified under its kernel-issued identity in `env`'s context. A callback walking
/// the curve's owner reads the edge use `holder` and its edge
/// ([`object::report_owner_link`], identities from `env`'s `key_of`). An edit that
/// fails sends no `SM_NO_POST_EDIT`, as upstream's `SER` returns. The curve's object
/// cache, which `SmCurve::Notify` drops before an edit, has no counterpart on a UV trim
/// curve here. Without a context the edit notifies nobody.
///
/// # Errors
///
/// Those of [`edit_end_point`], of the attribute handlers ([`a_object::notify`]);
/// `InvalidInput` for an exhausted identity domain.
#[allow(clippy::too_many_arguments)]
fn notified_end_point_edit(
    b: &mut Brep,
    env: Option<&mut NotifyEnv<'_>>,
    holder: EdgeuseId,
    point: Point3,
    edit_start: bool,
    weight: Option<f64>,
    on: Option<(&Kernel, &Surface)>,
) -> Result<()> {
    let edit = |c: &mut Curve| edit_end_point(c, point, edit_start, weight, on);
    match env.filter(|e| e.context.is_some()) {
        Some(env) => notify_around_edit(b, env, holder, edit),
        None => edit(held_curve_mut(b, holder)?),
    }
}

/// `edit` of the UV trim curve `holder` holds, between `SM_NO_PRE_EDIT` and
/// `SM_NO_POST_EDIT` with the curve as caller and first data object, after reporting
/// the curve's and the edge use's owner links.
fn notify_around_edit(
    b: &mut Brep,
    env: &mut NotifyEnv<'_>,
    holder: EdgeuseId,
    edit: impl Fn(&mut Curve) -> Result<()>,
) -> Result<()> {
    let holder_ref = (env.key_of)(EntityRef::Edgeuse(holder));
    let edge_ref = eu1::edge(b, holder)?.map(|e| (env.key_of)(EntityRef::Edge(e)));
    let this = {
        let curve = held_curve_mut(b, holder)?;
        let Some(ctx) = env.context.as_deref_mut() else {
            return Err(null("FixUVTrimCurves: no context"));
        };
        ObjectRef {
            type_code: curve.type_code(),
            key: ctx.geometry_key(curve.notify_identity_slot())?,
        }
    };
    // (the links a callback reads through GetOwner() / GetEdge())
    object::report_owner_link(env.context.as_deref_mut(), this.key, Some(holder_ref));
    object::report_owner_link(env.context.as_deref_mut(), holder_ref.key, edge_ref);
    let notify = |env: &mut NotifyEnv<'_>, operation| {
        a_object::notify(
            env.attributes,
            env.context.as_deref_mut(),
            operation,
            this,
            Some(this),
            None,
            None,
        )
    };
    notify(env, NotifyOperation::PreEdit)?;
    edit(held_curve_mut(b, holder)?)?;
    notify(env, NotifyOperation::PostEdit)
}

/// Not upstream (#14257): how far along a UV trim's control polygon an end move reaches,
/// in gaps ([`spread_end_move`]). It is the ratio `sm_FixUVTrimCurves` already calls
/// small: a gap above a twentieth of the face's UV domain is left alone.
const END_MOVE_REACH: f64 = 20.0;

/// Not upstream (#14257): moves the control points next to the start (`edit_start`) or
/// end of a UV trim part of the way to the UV point `target`, before `EditEndPoint`
/// puts the end control point on it.
///
/// Upstream moves the end control point alone ("no protection from introducing kinks").
/// Where the gap is not small against the end control leg, that turns the leg by any
/// angle: a gap of 1.04e-4 at an end leg of 3.9e-5 hooked an imported trim back on
/// itself (radius of curvature 7.2e-5 on a trim 0.73 long).
///
/// With `g` the gap from the end control point to `target` and `d_i` the length of the
/// control polygon from the end to control point `i`, the move stops at control point
/// `j`: the second one when the end leg is at least `END_MOVE_REACH * g` long, else the
/// first with `d_j >= END_MOVE_REACH * g` at which the knots keep the curve
/// tangent-continuous, else the far end. Control point `i < j` moves by `1 - d_i / d_j`
/// of the gap; `j` and the control points past it stay. Then, on the Euclidean control
/// polygon:
/// - No point of the trim moves by more than `g`: a point of the curve is a convex
///   combination of control points (positive weights), each moved along the gap by a
///   share in `[0, 1]`. The far end does not move.
/// - A control leg `l` before `j` changes by `|l| g / d_j` along the gap, so it turns by
///   at most `asin(g / d_j)`, which is at most `asin(1 / END_MOVE_REACH)` (2.9 degrees)
///   unless the whole control polygon is shorter than the reach.
/// - Legs before `j` that were parallel stay parallel, so no tangent break is added at a
///   knot of full multiplicity before `j`. None is added at `j` either, where the knots
///   allow none, but for a trim of degree 1 stopped at its second control point: its end
///   leg turns at that corner, by the bound above.
/// - With an end leg of at least `END_MOVE_REACH * g` the end control point moves alone,
///   as upstream.
///
/// A control polygon of length zero has nothing to spread the move over: its end control
/// point moves alone.
///
/// Not upstream (#21226): with the trim's surface `on`, the same test is also made on the
/// surface, and the move reaches as far as the farther of the two asks. There `g` is the
/// distance between the surface's points at the end control point and at `target`, and
/// `d_i` the length of the polygon of the surface's points at the control points. A trim
/// is read on its surface, whose parameters may stretch the gap more than the legs: on a
/// cone, a gap of 4.4e-8 against an end leg of 8.5e-6 in (u, v) was 3.5e-6 against about
/// 1.7e-5 on the surface, and the end control point moved alone bent the trim's image to a
/// radius of 1.3e-4. Only where the move stops changes; the shares stay `1 - d_i / d_j` of
/// the gap in (u, v), so every bound above holds as stated, the legs before the stop
/// turning by less. The farther stop is taken only where no control point it moves ends
/// farther past the surface's domain than it was (one on the domain stays on it): past it the
/// trim could leave its face, so the stop in (u, v) stands. Where the surface does not ask
/// for a farther stop and spreading to the `(u, v)` stop moves no interior control point
/// farther on the surface than the 3D endpoint gap, the edit is the one without the surface,
/// bit for bit. Near a singular pole, where the surface speed grows away from the moved end,
/// a small 3D gap can be a large `(u, v)` step whose spread would move interior control
/// points farther in 3D than the endpoint gap itself; when `surface_stop` asks for a closer
/// stop `q < stop` and spreading to `stop` would amplify any interior control point past the
/// 3D endpoint gap, `q` is taken instead.
///
/// # Errors
///
/// `SM_ERR` without a NURB.
fn spread_end_move(
    c: &mut BSplineCurve,
    target: Point3,
    edit_start: bool,
    on: Option<(&Kernel, &Surface)>,
) -> Result<()> {
    use crate::nurbs::math::{NOW, NOZ};
    let cur = c.get_or_create_gw_nurb()?;
    let degree = cur.degree();
    let knots = cur.knots();
    // each control point from the moved end: its Euclidean point, its weight and whether
    // the knots keep the curve tangent-continuous there (fewer than `degree` equal knots)
    let mut poles: Vec<(Point3, f64, bool)> = cur
        .cpts()
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let w = if p.w == NOW { 1.0 } else { p.w };
            let z = if p.z == NOZ { 0.0 } else { p.z };
            let smooth =
                matches!((knots.get(i + 1), knots.get(i + degree)), (Some(a), Some(b)) if a < b);
            (Point3::new(p.x / w, p.y / w, z / w), w, smooth)
        })
        .collect();
    if !edit_start {
        poles.reverse();
    }
    let Some(&(end, ..)) = poles.first() else {
        return Ok(());
    };
    let delta = target - end;
    let gap = delta.length();

    // d_i, and the control point j the move stops at with d_j
    let mut reach = Vec::new();
    let (mut at, mut d) = (end, 0.0);
    for (p, ..) in &poles {
        d += at.distance(*p);
        reach.push(d);
        at = *p;
    }
    let last = poles.len().saturating_sub(1);
    let stop = poles
        .iter()
        .zip(&reach)
        .enumerate()
        .find(|&(q, (&(_, _, smooth), &d))| {
            q == last || ((q == 1 || (q > 1 && smooth)) && d >= END_MOVE_REACH * gap)
        })
        .map(|(q, (_, &d))| (q, d));
    let Some((stop, length)) = stop else {
        return Ok(());
    };
    // the farther stop the same test asks for on the surface, its length still in (u, v),
    // taken where no control point it moves ends farther past the surface's domain than it
    // was: one on the domain stays on it, and one already off it (a trim's control points
    // need not lie on its surface's domain, only its curve) is not moved farther off. Each
    // direction is compared alone, so a coordinate the move leaves as it is compares equal.
    let (stop, length) = match on {
        Some((k, s)) => match surface_stop(k, s, &poles, target, last)? {
            Some(q) if q > stop => {
                let length_q = reach.get(q).copied().unwrap_or(length);
                let domain = s.natural_uv_domain_with_nurb(k)?;
                let (lo, hi) = (domain.min(), domain.max());
                let past = |x: f64, a: f64, b: f64| (a - x).max(x - b).max(0.0);
                let stays = poles
                    .iter()
                    .zip(&reach)
                    .take(q)
                    .skip(1)
                    .all(|(&(p, ..), &d)| {
                        let moved = p + delta * (1.0 - d / length_q);
                        past(moved.x, lo.x, hi.x) <= past(p.x, lo.x, hi.x)
                            && past(moved.y, lo.y, hi.y) <= past(p.y, lo.y, hi.y)
                    });
                if stays {
                    (q, length_q)
                } else {
                    (stop, length)
                }
            }
            Some(q) if q < stop && length > 0.0 => {
                // Near a singular pole, a small 3D gap can be a large UV step that
                // spreading along the control polygon amplifies on faster interior
                // speed. Keep the 3D stop when spreading to `stop` moves an interior
                // control point farther on the surface than the 3D endpoint gap.
                let domain = s.natural_uv_domain_with_nurb(k)?;
                let at = |p: Point3| s.evaluate_point(k, domain.clamp_point(Point2::new(p.x, p.y)));
                let end_gap_3d = at(target)?.distance(at(end)?);
                let mut amplifies = false;
                if end_gap_3d.is_finite() {
                    for (&(p, ..), &d) in poles.iter().zip(&reach).take(stop).skip(1) {
                        let moved = p + delta * (1.0 - d / length);
                        let move_3d = at(moved)?.distance(at(p)?);
                        if move_3d.is_finite() && move_3d > end_gap_3d {
                            amplifies = true;
                            break;
                        }
                    }
                }
                if amplifies {
                    (q, reach.get(q).copied().unwrap_or(length))
                } else {
                    (stop, length)
                }
            }
            _ => (stop, length),
        },
        None => (stop, length),
    };
    if gap <= 0.0 || length <= 0.0 {
        return Ok(());
    }

    let cpts = cur.cpts_mut();
    let from_end: Box<dyn Iterator<Item = &mut crate::nurbs::math::CPoint>> = if edit_start {
        Box::new(cpts.iter_mut())
    } else {
        Box::new(cpts.iter_mut().rev())
    };
    for (p, (&(_, w, _), &d)) in from_end.zip(poles.iter().zip(&reach)).take(stop).skip(1) {
        // (homogeneous coordinates: the Euclidean move times the weight)
        let share = (1.0 - d / length) * w;
        p.x += share * delta.x;
        p.y += share * delta.y;
        if p.z != NOZ {
            p.z += share * delta.z;
        }
    }
    Ok(())
}

/// Not upstream (#21226): where [`spread_end_move`]'s test stops the move when it is made on
/// the surface `s`: the gap between the surface's points at the end control point and at
/// `target`, the reach along the polygon of the surface's points at the control points
/// `poles` (from the moved end, each with whether the knots keep the curve
/// tangent-continuous there; `last` the far end's index). A control point off the surface's
/// domain (a curve's control points need not lie on it) is measured at the nearest point of
/// the domain. `None` without control points or where a distance is not finite: the test in
/// (u, v) then decides alone.
///
/// # Errors
///
/// Those of the surface's domain and evaluation.
fn surface_stop(
    k: &Kernel,
    s: &Surface,
    poles: &[(Point3, f64, bool)],
    target: Point3,
    last: usize,
) -> Result<Option<usize>> {
    let domain = s.natural_uv_domain_with_nurb(k)?;
    let at = |p: Point3| s.evaluate_point(k, domain.clamp_point(Point2::new(p.x, p.y)));
    let Some(&(first, ..)) = poles.first() else {
        return Ok(None);
    };
    let mut previous = at(first)?;
    let gap = at(target)?.distance(previous);
    if !gap.is_finite() {
        return Ok(None);
    }
    let mut d = 0.0;
    for (q, &(p, _, smooth)) in poles.iter().enumerate() {
        let here = at(p)?;
        d += here.distance(previous);
        previous = here;
        if !d.is_finite() {
            return Ok(None);
        }
        if q == last || ((q == 1 || (q > 1 && smooth)) && d >= END_MOVE_REACH * gap) {
            return Ok(Some(q));
        }
    }
    Ok(None)
}

/// `SmBSplineCurve::EditEndPoint(point, bEditStart, pdWeight)` of a UV trim curve onto
/// the UV point `uv`: `weight` is the end's weight for a rational curve, whose end
/// control point upstream passes multiplied by it. Not upstream: a B-spline's control
/// points next to the end move first ([`spread_end_move`]).
pub fn edit_end_point(
    curve: &mut Curve,
    uv: Point3,
    edit_start: bool,
    weight: Option<f64>,
    on: Option<(&Kernel, &Surface)>,
) -> Result<()> {
    let point = weight.map_or(uv, |w| uv * w);
    match curve.kind_mut() {
        CurveKind::BSpline(c) => {
            spread_end_move(c, uv, edit_start, on)?;
            c.edit_end_point(point, edit_start, weight)
        }
        CurveKind::Line(l) => {
            // MakeNurb (the SmLine override) when missing, then RefreshAnalytics
            if l.base.gw_nurb().is_none() {
                let _ = l.make_nurb();
            }
            l.base.edit_end_point(point, edit_start, weight)?;
            l.refresh_analytics()
        }
        _ => Err(null(
            "EditEndPoint: UV trim curve is not a B-spline or line",
        )),
    }
}

/// [`fix_uv_trim_curves`] whose curve edits notify through `env`: each
/// `EditEndPoint` sends `SM_NO_PRE_EDIT` and `SM_NO_POST_EDIT` with the edited UV trim
/// curve as caller and first data object (`notified_end_point_edit`). Without `env`
/// (or without its context) the edits notify nobody.
///
/// # Errors
///
/// Those of [`fix_uv_trim_curves`]; those of the notifications.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn fix_uv_trim_curves_notified(
    k: &Kernel,
    b: &mut Brep,
    eu_current: EdgeuseId,
    eu_previous: EdgeuseId,
    vertex: VertexId,
    tol_3d: f64,
    uv_dist_between: f64,
    uv_domain: &Extent2d,
    mut env: Option<&mut NotifyEnv<'_>>,
) -> Result<bool> {
    // no work - current gap is zero
    if uv_dist_between < EFF_ZERO / 10.0 {
        return Ok(false);
    }

    // skip relatively large edgeuse/CCWedgeuse gaps
    let uv_size = uv_domain.max() - uv_domain.min();
    let min_domain_size = uv_size.x.min(uv_size.y);
    if uv_dist_between > min_domain_size / 20.0 {
        return Ok(false);
    }

    // locals
    let vertex_point = b.vertex(vertex)?.point;
    let curr_face =
        eu1::face(b, eu_current)?.ok_or_else(|| null("FixUVTrimCurves: edge use without face"))?;
    let nat_domain = surface_deref(b, curr_face)?.natural_uv_domain_with_nurb(k)?;

    let curr_edge = edge_deref(b, eu_current)?;
    let prev_edge = edge_deref(b, eu_previous)?;

    let curr_holder = uv_trim_curve_holder(b, eu_current)?;
    let prev_holder = uv_trim_curve_holder(b, eu_previous)?;
    let curr_ivl = held_curve(b, curr_holder)?.natural_interval();
    let prev_ivl = held_curve(b, prev_holder)?.natural_interval();

    // Get UVTrimCurve End parameters
    let (t_curr, edit_curr_start) = if eu1::orientation(b, eu_current)? == OrientType::Same {
        (curr_ivl.min(), true)
    } else {
        (curr_ivl.max(), false)
    };
    let (t_prev, edit_prev_start) = if eu1::orientation(b, eu_previous)? == OrientType::Same {
        (prev_ivl.max(), false)
    } else {
        (prev_ivl.min(), true)
    };

    // Get Vertexuse UV point. ComputeUVPoint smarter than LocalPointSolve alone.
    let vu = eu1::vertexuse(b, eu_current)?
        .ok_or_else(|| null("FixUVTrimCurves: edge use without vertex use"))?;
    let uv_vertex = match vu1::vertex_face_gap(k, b, vu, false)? {
        Some(gap) => gap.face_uv,
        // (status ignored upstream, passed on as the fork, tangency-labs/smlib 6997962)
        None => vu1::compute_uv_point(k, b, vu, true)?,
    };
    // Keep moved trim endpoints inside the face's UV domain: a seam-wrapped vertex drop
    // (`vertexuse::compute_uv_point`) can land slightly past a periodic bound, which would
    // otherwise pull trim endpoints outside `uv_domain` and fail pointer check #70/#71.
    let mut uv_vertex = uv_domain.clamp_point(uv_vertex);

    // If either incident trim is an iso-curve lying strictly on a periodic seam boundary,
    // keep the target UV point on that seam boundary when the periodic direction collapses
    // at the vertex (so pinning shifts the vertex by <= 1e-2 * tol_3d) while pulling the
    // seam trim off its boundary would amplify that parameter noise across the face's fast
    // interior (e.g. a sphere's equator) by more than 10x and > 1e-2 * tol_3d. Non-singular
    // seams (cylinders, cones away from the apex) have uniform speed along the seam and are
    // left untouched.
    {
        let surf = surface_deref(b, curr_face)?;
        let closed_u = surf
            .is_closed(k, &nat_domain, SurfParamType::U, None, false)?
            .0;
        let closed_v = surf
            .is_closed(k, &nat_domain, SurfParamType::V, None, false)?
            .0;
        if closed_u || closed_v {
            let curr_c = held_curve(b, curr_holder)?;
            let prev_c = held_curve(b, prev_holder)?;
            let mut candidate = uv_vertex;
            let mut seam_trim: Option<&Curve> = None;
            if closed_u {
                for bound in [nat_domain.min().x, nat_domain.max().x] {
                    if (uv_vertex.x - bound).abs() <= min_domain_size / 20.0 {
                        if trim_lies_on_iso(k, curr_c, true, bound)? {
                            candidate.x = bound;
                            seam_trim = Some(curr_c);
                            break;
                        }
                        if trim_lies_on_iso(k, prev_c, true, bound)? {
                            candidate.x = bound;
                            seam_trim = Some(prev_c);
                            break;
                        }
                    }
                }
            }
            if closed_v {
                for bound in [nat_domain.min().y, nat_domain.max().y] {
                    if (uv_vertex.y - bound).abs() <= min_domain_size / 20.0 {
                        if trim_lies_on_iso(k, curr_c, false, bound)? {
                            candidate.y = bound;
                            seam_trim = Some(curr_c);
                            break;
                        }
                        if trim_lies_on_iso(k, prev_c, false, bound)? {
                            candidate.y = bound;
                            seam_trim = Some(prev_c);
                            break;
                        }
                    }
                }
            }
            if candidate != uv_vertex {
                if let Some(trim) = seam_trim {
                    let before_3d = surf.evaluate_point(k, uv_vertex)?;
                    let snapped_3d = surf.evaluate_point(k, candidate)?;
                    let shift_at_vtx = snapped_3d.distance(before_3d);
                    if shift_at_vtx <= 1e-2 * tol_3d {
                        let ivl = trim.natural_interval();
                        let mid = trim.evaluate_point(k, 0.5 * (ivl.min() + ivl.max()))?;
                        let mid_uv = Point2::new(mid.x, mid.y);
                        let tilted_uv = uv_domain.clamp_point(Point2::new(
                            mid_uv.x + 0.5 * (uv_vertex.x - candidate.x),
                            mid_uv.y + 0.5 * (uv_vertex.y - candidate.y),
                        ));
                        let mid_3d = surf.evaluate_point(k, mid_uv)?;
                        let tilted_3d = surf.evaluate_point(k, tilted_uv)?;
                        let tilt_at_mid = tilted_3d.distance(mid_3d);
                        if tilt_at_mid > 10.0 * shift_at_vtx && tilt_at_mid > 1e-2 * tol_3d {
                            uv_vertex = candidate;
                        }
                    }
                }
            }
        }
    }
    let uv_vertex_3d = Point3::new(uv_vertex.x, uv_vertex.y, 0.0);

    // project Vertex drop point to 3d through surface (statuses ignored upstream, passed
    // on as the fork)
    let surf = surface_deref(b, curr_face)?;
    let surf_vertex = surf.evaluate_point(k, uv_vertex)?;
    surf.evaluate_normal(k, uv_vertex, Side::Left, Side::Left)?;

    // edge end points (statuses ignored upstream, passed on as the fork)
    let curr_edge_point = edge_curve(b, curr_edge)?.evaluate_point(k, t_curr)?;
    let prev_edge_point = edge_curve(b, prev_edge)?.evaluate_point(k, t_prev)?;

    // Vertex/SurfVertex and EdgeEnd/SurfVertex gaps (the out-of-tolerance branch only
    // warns upstream)
    let _vertex_gap = surf_vertex.distance(vertex_point);
    let _curr_edge_gap = surf_vertex.distance(curr_edge_point);
    let _prev_edge_gap = surf_vertex.distance(prev_edge_point);
    let _ = tol_3d;

    // Not upstream (#18162): the two trims and their edges' tolerances before they are
    // edited, to ask after the edits whether the tolerance provably covered the trim
    // ([`keep_trim_covered`]).
    let curr_before = trim_before(k, b, eu_current, curr_holder)?;
    let prev_before = trim_before(k, b, eu_previous, prev_holder)?;

    // get current edgeuse->EndWeights (statuses ignored)
    let end_weight = |c: &Curve, start: bool| -> f64 {
        match c.ends(k) {
            Ok(e) => {
                if start {
                    e.start_weight
                } else {
                    e.end_weight
                }
            }
            Err(_) => crate::math::UNDEF_DOUBLE,
        }
    };
    let w_curr = end_weight(held_curve(b, curr_holder)?, edit_curr_start);
    let w_prev = end_weight(held_curve(b, prev_holder)?, edit_prev_start);

    // move Currcurve endPoint to target point (upstream: "no protection from introducing
    // kinks"; here the move is spread, `spread_end_move`)
    let w_curr = held_curve(b, curr_holder)?.is_rational()?.then_some(w_curr);
    // Not upstream (#21226): the moves are also judged on the face's surface, where the
    // trims are read (`spread_end_move`); both edge uses are in a loop of this face.
    let on_surface = surface_deref(b, curr_face)?.clone_for_evaluation()?;
    let on = Some((k, &on_surface));
    notified_end_point_edit(
        b,
        env.as_deref_mut(),
        curr_holder,
        uv_vertex_3d,
        edit_curr_start,
        w_curr,
        on,
    )?;

    // move PrevCurve endPoint to target point
    let w_prev = held_curve(b, prev_holder)?.is_rational()?.then_some(w_prev);
    notified_end_point_edit(
        b,
        env,
        prev_holder,
        uv_vertex_3d,
        edit_prev_start,
        w_prev,
        on,
    )?;

    // Not upstream (#18162): the edits moved the trims' ends in UV, where a step is
    // scaled by the surface's speed in 3D, and upstream leaves the edge tolerances as
    // they were.
    keep_trim_covered(k, b, eu_current, curr_holder, curr_before)?;
    keep_trim_covered(k, b, eu_previous, prev_holder, prev_before)?;

    // all done
    Ok(true)
}

/// Whether every control point (or both ends of a line) of UV trim `curve` lies on the
/// iso-parameter line `u == bound` (`iso_u`) or `v == bound` (`!iso_u`) within scaled
/// `EFF_ZERO`.
fn trim_lies_on_iso(k: &Kernel, curve: &Curve, iso_u: bool, bound: f64) -> Result<bool> {
    use crate::nurbs::math::NOW;
    let zero = EFF_ZERO * (1.0 + bound.abs());
    let coord = |x: f64, y: f64| if iso_u { x } else { y };
    match curve.kind() {
        CurveKind::BSpline(c) => {
            let Some(nurb) = c.gw_nurb() else {
                return Ok(false);
            };
            let cpts = nurb.cpts();
            Ok(!cpts.is_empty()
                && cpts.iter().all(|p| {
                    let w = if p.w == NOW { 1.0 } else { p.w };
                    w != 0.0 && (coord(p.x / w, p.y / w) - bound).abs() <= zero
                }))
        }
        CurveKind::Line(_) => {
            let ivl = curve.natural_interval();
            let a = curve.evaluate_point(k, ivl.min())?;
            let b = curve.evaluate_point(k, ivl.max())?;
            Ok((coord(a.x, a.y) - bound).abs() <= zero && (coord(b.x, b.y) - bound).abs() <= zero)
        }
        _ => Ok(false),
    }
}

/// Not upstream (#18162): the UV trim held at `holder` for `eu`, copied for evaluation, the
/// tolerance of `eu`'s edge and the tolerance its trims are fitted at
/// (`edgeuse::p3::fit_tolerance`), before [`fix_uv_trim_curves_notified`] edits it; `None`
/// without an edge.
pub fn trim_before(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    holder: EdgeuseId,
) -> Result<Option<TrimBefore>> {
    let Some(e) = eu1::edge(b, eu)? else {
        return Ok(None);
    };
    let tolerance = b.edge(e)?.tolerance;
    let fit = crate::topology::edgeuse::p3::fit_tolerance(k, b, e)?;
    Ok(Some(TrimBefore {
        trim: held_curve(b, holder)?.clone_for_evaluation()?,
        tolerance,
        fit,
    }))
}

/// Not upstream (#18162): a UV trim and its edge's tolerances before an edit ([`trim_before`]).
pub struct TrimBefore {
    /// The trim, copied for evaluation.
    pub trim: Curve,
    /// The edge's tolerance.
    pub tolerance: f64,
    /// The tolerance the edge's trims are fitted at.
    pub fit: f64,
}

/// The most pieces [`keep_trim_covered`]'s bounds bisect a trim into: the bisection's 32 first
/// pieces cut once more (about 70 µs a piece on a dense loft net).
pub const KEEP_COVERED_PIECES: usize = 64;

/// Not upstream (#18162): after [`fix_uv_trim_curves_notified`] edited the UV trim held at
/// `holder` for `eu`, raises the edge's tolerance to the trim's enclosed distance from the
/// edge curve (`trim_deviation_bound`) where it no longer covers the trim but covered it
/// before the edit (`before`, [`trim_before`]: the bound of the trim before the edit at most
/// the tolerance then; a bound that does not certify the tolerance before an edit is not
/// one to raise the tolerance to after it). Never lowers it.
///
/// The raise is to the whole bound, however far past the tolerance: a tolerance below the
/// trim's real distance is invalid, one above it only loose. Past the tolerance the bound is
/// the whole bisection's (to its piece and depth limits), so a loose enclosure is tightened
/// as far as it goes before the edge is raised to it. The tolerance is set to the bound
/// itself, the tightest the proof gives, as `trim_raise_distance` raises a refit trim past
/// upstream's (where upstream's own `SetUVTrimCurve` allowance, twice a reported distance,
/// stays only while it covers the proved one).
///
/// A bound past the B-rep check's edge tolerance limit
/// ([`within_edge_tolerance_limit`](crate::topology::edgeuse::p3::within_edge_tolerance_limit))
/// raises nothing: the edit would be refused with the body.
///
/// A trim the edit left as it was (its geometry the same, bit for bit) at a tolerance not
/// lowered is not bounded at all: it is covered after the edit exactly where it was before.
///
/// The trim before the edit is bounded only where the edited one would raise: on a dense
/// net a trim just within its tolerance costs a deep bisection each time (the
/// `crashes/2992` rig case bounds over a thousand such trims, all still covered). But where
/// the trim before the edit is seen past its tolerance
/// ([`trim_seen_past`](crate::topology::edgeuse::p3::trim_seen_past)), it is asked about first:
/// it was most likely not covered, and then nothing is raised, whatever the edited trim's bound.
/// That bound is past the tolerance as well, so it is cut as far as the bisection goes (an
/// imported part whose trims lie 2.5e-4 from their edges, which cover them by less, bisected
/// each of a few hundred trims into some two thousand pieces for nothing).
///
/// The edited trim's bound has a budget of [`KEEP_COVERED_PIECES`] pieces, which holds only
/// while the bound may still show the trim within its tolerance: a trim lying within 2% of
/// its tolerance along its whole length is closed below it only by fine pieces (in the same
/// rig case 260 such trims took about 1150 pieces and 80 ms each, 20 s of the union's 26 s,
/// and none of them raised), and one the budget stops there raises nothing. Once an end value
/// of a piece is past the tolerance, the trim is not within it whatever the cuts, and the
/// pieces still open are cut as far as the bisection goes, only those not yet within the
/// largest end value (`bisect` in `query::curve_surface_gap`): the raise then covers the trim
/// (#18166, `crashes/stitched_corner`: three edges left uncovered by a budget for all
/// pieces). The trim before the edit is bounded without a budget: it is bounded only where
/// the edited trim raises.
pub fn keep_trim_covered(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    holder: EdgeuseId,
    before: Option<TrimBefore>,
) -> Result<()> {
    let Some(before) = before else {
        return Ok(());
    };
    let Some(e) = eu1::edge(b, eu)? else {
        return Ok(());
    };
    let tolerance = b.edge(e)?.tolerance;
    // (an edit that left the trim as it was, its tolerance not lowered, uncovers nothing: the
    // trim covered before is the trim now; the corners of a body whose trims already meet
    // there are most of them, each a deep bisection of a trim just within its tolerance)
    if tolerance >= before.tolerance
        && format!("{:?}", held_curve(b, holder)?.kind()) == format!("{:?}", before.trim.kind())
    {
        return Ok(());
    }
    // "Certify geometry" off (`Kernel::uncertified`): an edited trim whose sampled distance from
    // the edge curve is within half the tolerance raises nothing, and is not proved. Twice what
    // is seen is the distance taken, as the setting takes a blend's sampled error (#25181). A
    // trim not sampled is proved as with the setting on; a raise never lowers a tolerance.
    if k.uncertified() {
        let seen =
            crate::topology::edgeuse::p3::sampled_trim_gap(k, b, eu, held_curve(b, holder)?)?;
        if seen.is_some_and(|seen| 2.0 * seen <= tolerance) {
            return Ok(());
        }
        // Seen past half the tolerance: the tolerance is raised to twice what is seen, where the
        // trim before the edit is seen covered by its own tolerance the same way (as the proof
        // raises only a tolerance that covered the trim before), and the raise is one the B-rep
        // check takes. A trim not sampled, before or after, is proved as with the setting on.
        if let Some(seen) = seen {
            let need = 2.0 * seen;
            let before_seen =
                crate::topology::edgeuse::p3::sampled_trim_gap(k, b, eu, &before.trim)?;
            if before_seen.is_some_and(|s| 2.0 * s <= before.tolerance)
                && crate::topology::edgeuse::p3::within_edge_tolerance_limit(b, need)
            {
                crate::topology::edge::set_tolerance(b, e, need, true, true)?;
                return Ok(());
            }
        }
    }
    let fit = crate::topology::edgeuse::p3::fit_tolerance(k, b, e)?;
    // (whether the tolerance before the edit provably covered the trim before it)
    let was_covered = |b: &Brep| {
        crate::topology::edgeuse::p3::trim_deviation_within(
            k,
            b,
            eu,
            &before.trim,
            before.fit,
            before.tolerance,
        )
    };
    let seen_past =
        crate::topology::edgeuse::p3::trim_seen_past(k, b, eu, &before.trim, before.tolerance)?;
    if seen_past && !was_covered(b)? {
        return Ok(());
    }
    let bound = {
        let trim = held_curve(b, holder)?;
        // (a bound within the tolerance raises nothing)
        crate::topology::edgeuse::p3::trim_deviation_bound(
            k,
            b,
            eu,
            trim,
            fit,
            [tolerance, f64::INFINITY],
            Some(KEEP_COVERED_PIECES),
        )?
    };
    let Some(bound) = bound else {
        return Ok(());
    };
    if !(bound.is_finite() && bound > tolerance) {
        return Ok(());
    }
    // (a trim seen past its tolerance was found covered above)
    let covered = seen_past || was_covered(b)?;
    // UNPROVED fallback (#18166): a bound the B-rep check refuses as an edge tolerance is the
    // enclosure's limit; the tolerance stays, as `trim_raise_distance` keeps upstream's raise
    // there, and the edge is not proved to cover the edited trim.
    if covered && crate::topology::edgeuse::p3::within_edge_tolerance_limit(b, bound) {
        crate::topology::edge::set_tolerance(b, e, bound, true, true)?;
    }
    Ok(())
}

/// `sm_FindBestUVCurve`: of the candidate UV curves (`None` entries skipped) with their
/// orientations relative to the primary edge use, the one whose 3D midpoint on
/// `surface` is closest to `eu`'s edge midpoint with a tangent pointing the same way;
/// `None` when none is within 100 times the edge tolerance. The chosen curve is
/// reversed to `eu`'s orientation, reparameterised to the edge interval and moved out
/// of its slot.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for missing
/// topology or curves upstream dereferences, or an orientation missing for a
/// candidate; those of the evaluations and edits.
pub fn find_best_uv_curve(
    k: &Kernel,
    b: &Brep,
    surface: &Surface,
    eu: EdgeuseId,
    uv_curves: &mut [Option<Curve>],
    orientations: &[OrientType],
) -> Result<Option<Curve>> {
    // locals
    let e = edge_deref(b, eu)?;
    let prim_eu = eu1::primary_edgeuse(b, e)?
        .ok_or_else(|| null("FindBestUVCurve: edge without edge use"))?;
    let prim_orient = eu1::orientation(b, prim_eu)?;
    let eu_orient = eu1::orientation(b, eu)?;

    // get edgeuse->3DMidpoint and orientation adjusted tangent
    let ivl = b.edge(e)?.interval;
    let edge_pv = edge_curve(b, e)?.evaluate(k, ivl.evaluate(0.5), 1, true, true)?;
    let edge_p0 = edge_pv
        .first()
        .copied()
        .ok_or_else(|| null("FindBestUVCurve: no edge point"))?;
    let mut edge_p1 = edge_pv
        .get(1)
        .copied()
        .ok_or_else(|| null("FindBestUVCurve: no edge tangent"))?;
    if prim_orient != eu_orient {
        edge_p1 = -edge_p1;
    }

    // Find the closest UV curve which has the same orientation of tangent when lifted into 3d.
    let mut closest = 0usize;
    let mut closest_dist = BIG_DOUBLE;
    for (i, slot) in uv_curves.iter().enumerate() {
        let Some(uv_curve) = slot else { continue };

        // project UVTrimCurve into 3D space
        let crv_on_surf = CrvOnSurf::new(
            k,
            uv_curve.clone_for_evaluation()?,
            surface.clone_for_evaluation()?,
            None,
            0,
        )?;

        // get UVTrimCurve->3DMidPoint and orientation adjusted Tangent
        let interval = crv_on_surf.natural_interval();
        let pv = crv_on_surf.evaluate(k, interval.evaluate(0.5), 1, true, true)?;
        let p0 = pv
            .first()
            .copied()
            .ok_or_else(|| null("FindBestUVCurve: no curve point"))?;
        let mut p1 = pv
            .get(1)
            .copied()
            .ok_or_else(|| null("FindBestUVCurve: no curve tangent"))?;
        let orient = *orientations
            .get(i)
            .ok_or_else(|| null("FindBestUVCurve: orientation missing"))?;
        if orient != prim_orient {
            p1 = -p1;
        }

        // skip UVCurve with opposite pointing tangents
        if p1.dot(edge_p1) < 0.0 {
            continue;
        }

        // use UVCurves that are more than SM_EFF_ZERO from edge
        let dist = p0.distance(edge_p0);
        if dist < closest_dist {
            // save best hit
            closest_dist = dist;
            closest = i;

            // use exact hits
            if closest_dist < EFF_ZERO {
                break; // Should be close enough
            }
        }
    }

    // when best hit exceeds tolerance
    if closest_dist == BIG_DOUBLE || closest_dist > b.edge(e)?.tolerance * 100.0 {
        return Ok(None);
    }

    // use the found UVTrimCurve for this Edgeuse
    let slot = uv_curves
        .get_mut(closest)
        .ok_or_else(|| null("FindBestUVCurve: candidate index"))?;
    let curve = slot
        .as_mut()
        .ok_or_else(|| null("FindBestUVCurve: candidate missing"))?;
    let orient = *orientations
        .get(closest)
        .ok_or_else(|| null("FindBestUVCurve: orientation missing"))?;

    // reverse UVTrimCurve orientation as needed
    if orient != prim_orient {
        let interval = curve.natural_interval();
        curve.reverse_parameterization(k, &interval)?;
    }

    // revertex Edgeuse orientation as needed
    if eu_orient != prim_orient {
        let interval = curve.natural_interval();
        curve.reverse_parameterization(k, &interval)?;
    }

    // set UVTrimCurve parameterRange equal to Edge parameter range
    curve.edit_parameterization(k, &ivl)?;

    // all done - Set to null to prevent reuse
    Ok(slot.take())
}

/// Saves a surface's owner and puts it back (`SmRescueSurfaceOwner`: the constructor
/// saves, the destructor restores).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RescueSurfaceOwner {
    owner: Option<ObjectRef>,
    /// The face tolerance cached on the surface ([`Surface::owner_zone_tol_3d`]), put
    /// back with the owner (a caller that may change the face's tolerance meanwhile
    /// re-syncs it from the B-rep).
    zone_tol_3d: Option<f64>,
}

impl RescueSurfaceOwner {
    /// Saves `surface`'s owner.
    #[must_use]
    pub fn new(surface: &Surface) -> Self {
        Self {
            owner: surface.owner(),
            zone_tol_3d: surface.owner_zone_tol_3d(),
        }
    }

    /// The saved owner.
    #[must_use]
    pub const fn owner(&self) -> Option<ObjectRef> {
        self.owner
    }

    /// Restores the saved owner on `surface` (the destructor).
    pub fn restore(self, surface: &mut Surface) {
        surface.set_owner(self.owner);
        if self.zone_tol_3d.is_some() {
            surface.set_owner_zone_tol_3d(self.zone_tol_3d);
        }
    }
}
