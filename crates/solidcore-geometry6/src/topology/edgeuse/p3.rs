// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::edgeuse::p3::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::content::{Content, ContentId, Digest};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::vec_lin_comb_two_vectors;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::ObjectKind;
use crate::geom::tol::{
    approx_tol_3d, are_same, brep_calc_edge_zone_tol_3d, context_xsect_tol_3d, gap_gain,
    xsect_tol_3d_from_zones, zone_tol3d, SmallTopoType,
};
use crate::geom::vector2d::Vec2;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::query::brep::LazyBrep;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFail, DropCurveFailArgs, DropOutcome,
};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1::are_seam_curves;
use crate::topology::edgeuse::p1::brep_handle;
use crate::topology::edgeuse::p1::delete_uv_trim_curve;
use crate::topology::edgeuse::p1::drop_curve_fail;
use crate::topology::edgeuse::p1::edge;
use crate::topology::edgeuse::p1::faceuse;
use crate::topology::edgeuse::p1::faceuse_face;
use crate::topology::edgeuse::p1::mate;
use crate::topology::edgeuse::p1::orientation;
use crate::topology::edgeuse::p1::primary_edgeuse;
use crate::topology::edgeuse::p1::set_uv_trim_curve;
use crate::topology::edgeuse::p1::tolerance;
use crate::topology::edgeuse::p1::uv_trim_curve;
use crate::topology::edgeuse::p1::uv_trim_curve_pointer;
use crate::topology::edgeuse::p1::UvTrimCurveArg;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle};

// `UNSURE` of `SmBoolean`.
use crate::error::SM_UNSURE as UNSURE;

/// What `SmSurface::DropCurve` produced.
#[derive(Debug)]
pub struct DropCurveOut {
    /// `rdMaxDropToSurf`.
    pub max_dist_to_surf: f64,
    /// `rdMaxApproxDev`.
    pub max_approx_dev: f64,
    /// `rUVCurves`: upstream's `SmBSplineCurve*` array, whose elements may be derived
    /// curves (a plane drops a line to an `SmLine`), so they keep their kind.
    pub uv_curves: Vec<Curve>,
}

/// The `SmBSplineCurve` an element of a drop's curve array is (a B-spline, or the
/// B-spline part of a line).
pub fn b_spline_of(curve: Curve) -> Result<BSplineCurve> {
    match curve.into_kind() {
        CurveKind::BSpline(b) => Ok(b),
        CurveKind::Line(l) => Ok(l.base_with_nurb()?.into_owned()),
        _ => Err(SolidError::invalid_input(
            OP,
            "drop curve is not a B-spline curve",
        )),
    }
}

/// The distance a straightened trim ([`straighten_pole_ends`]) may stand from its edge: the
/// edge's tolerance less the surface net's own bound from the definition it is kept for (as
/// [`crate::topology::brep::p2::cover_kept_uv_trim_curves`] reads a kept trim), less rounding.
///
/// # Errors
///
/// Those of reading the edge.
pub fn pole_trim_accept(b: &Brep, e: EdgeId, surface: &Surface) -> Result<f64> {
    let net_bound = surface.procedural_definition().map_or(0.0, |d| d.bound());
    Ok(b.edge(e)?.tolerance / (1.0 + 8.0 * f64::EPSILON) - net_bound)
}

/// `pEdge->SetTolerance(tolerance)` (default arguments).
pub fn edge_set_tolerance(b: &mut Brep, e: EdgeId, tolerance: f64) -> Result<()> {
    crate::topology::edge::set_tolerance(b, e, tolerance, true, true)
}

// ---- CreateUVTrimCurve ------------------------------------------------------------------

/// The outputs of [`create_uv_trim_curve`].
#[derive(Debug, Clone)]
pub struct CreatedUvTrimCurve {
    /// `rpNewUVCurve`: the edge use's new UV trim curve (not yet attached).
    pub curve: Curve,
    /// `rdMaxDistToSurf`: `MaxDist(DropPt, 3dCurvePt)`, found by sampling; the whole
    /// error (`sqrt(dist^2 + dev^2)`) without `want_deviation`.
    pub max_dist_to_surf: f64,
    /// `*pdMaxDeviation`: `MaxDist(DropPt->SrfNormalLine, 3dCurvePt)` (`Some` with
    /// `want_deviation`).
    pub max_deviation: Option<f64>,
}

/// The key of the largest-gap sample of edge `e`'s curve over its interval on face `f`'s
/// surface in [`FitGapMemo`]: what [`fit_gap_edge_digest`] and [`fit_gap_surface_key`] read,
/// apart from the fit's own gaps. `None` when the memo is off or a part has no digest.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn gap_sample_key(
    k: &Kernel,
    b: &Brep,
    e: EdgeId,
    f: FaceId,
) -> Result<Option<ContentId>> {
    let Some(mut d) = fit_gap_edge_digest(k, b, e)? else {
        return Ok(None);
    };
    d.tag(0x5A_3D1E);
    fit_gap_surface_key(d, b, f)
}

/// Not upstream: content-keyed memo of [`create_uv_trim_curve`]'s plain drops, the UV trim
/// curve a first `DropCurve` makes in one piece over the edge's whole interval. A body read
/// back from its record has no trims on its analytic faces (the import rebuilds them), so
/// every export, tight box, check and blend of a part fitted every plane trim of the part
/// again, feature after feature: work that grew with the part, not with the edit. Keyed by a
/// 128-bit [`ContentId`] over everything that drop reads ([`uv_drop_key`]): the kernel's
/// tolerances, context and fixes, the fit tolerance, the face's surface (its evaluation
/// geometry and zone tolerance) and range, and the edge's curve and interval. Only that one
/// path is kept: its only edit of the B-rep is clearing and restoring the face surface's
/// owner, which a hit still does. Bounded by [`UV_DROP_MEMO_CAPACITY`] with deterministic
/// FIFO eviction. A hit is what the drop makes again; clearing it changes no result, only
/// speed.
#[derive(Debug, Default)]
pub struct UvDropMemo {
    drops: std::collections::BTreeMap<ContentId, CreatedUvTrimCurve>,
    order: std::collections::VecDeque<ContentId>,
}

impl UvDropMemo {
    /// The drop made before for `key`, if kept.
    pub fn get(&self, key: ContentId) -> Option<CreatedUvTrimCurve> {
        self.drops.get(&key).cloned()
    }

    /// Keeps `drop` for `key`, evicting the oldest entry past [`UV_DROP_MEMO_CAPACITY`].
    pub fn insert(&mut self, key: ContentId, drop: CreatedUvTrimCurve) {
        if let Some(existing) = self.drops.get_mut(&key) {
            *existing = drop;
            return;
        }
        while self.order.len() >= UV_DROP_MEMO_CAPACITY {
            match self.order.pop_front() {
                Some(old) => {
                    self.drops.remove(&old);
                }
                None => break,
            }
        }
        self.order.push_back(key);
        self.drops.insert(key, drop);
    }
}

/// The [`UvDropMemo`] key of dropping `curve` over `edge_domain` onto `surface` (its owner
/// cleared, as the drop reads it) within `face_domain` at `fit_tol`, its trim proved within
/// `accept` of the edge where its ends are straightened into a pole ([`straighten_pole_ends`]).
/// `None` when the memo is off or the surface or curve has no digest (a curve on a surface, a
/// blend's definition).
pub fn uv_drop_key(
    k: &Kernel,
    surface: &Surface,
    face_domain: &crate::geom::extent2d::Extent2d,
    curve: &Curve,
    edge_domain: &Extent1d,
    fit_tol: f64,
    accept: f64,
    want_deviation: bool,
) -> Option<ContentId> {
    let kernel = crate::curve::curve::p5::CurveMemoKey::of_kernel(k)?;
    let face_zone_tol = surface.face_zone_tol_3d().ok()?;
    let mut d = Digest::new();
    d.tag(0x0D_0C_0A_7E);
    // the kernel inputs are plain numbers and flags; their derived form writes every one
    kernel.write_debug(k, &mut d);
    d.f64(k.blend_net_tolerance.get());
    d.f64(context_xsect_tol_3d(k, None, SmallTopoType::NormalSize));
    d.f64(approx_tol_3d(k, SmallTopoType::NormalSize));
    d.f64(fit_tol);
    d.f64(accept);
    d.bool(want_deviation);
    surface.eval_content(&mut d)?;
    match face_zone_tol {
        Some(tol) => {
            d.bool(true);
            d.f64(tol);
        }
        None => d.bool(false),
    }
    face_domain.content(&mut d)?;
    curve.content(&mut d)?;
    edge_domain.content(&mut d)?;
    Some(d.finish())
}

/// The edge-side prefix of a [`FitGapMemo`] digest: kernel state, `xsect_tol`, edge
/// interval, and edge curve. `None` when the memo is off or the curve has no digest.
pub fn fit_gap_edge_digest(k: &Kernel, b: &Brep, e: EdgeId) -> Result<Option<Digest>> {
    let edge = b.edge(e)?;
    let Some(curve) = edge.curve.as_ref() else {
        return Ok(None);
    };
    Ok(fit_gap_edge_digest_of(k, curve, &edge.interval))
}

/// [`fit_gap_edge_digest`] of an edge whose curve is `curve` and interval `interval`.
pub fn fit_gap_edge_digest_of(k: &Kernel, curve: &Curve, interval: &Extent1d) -> Option<Digest> {
    // (not the Boolean flag: no evaluation or drop the gap sample makes reads it)
    let kernel = crate::curve::curve::p5::CurveMemoKey::of_kernel_outside_boolean(k)?;
    let xsect_tol = context_xsect_tol_3d(k, None, SmallTopoType::NormalSize);
    let mut d = Digest::new();
    d.tag(0xF17_6A9);
    // the kernel inputs are plain numbers and flags; their derived form writes every one
    kernel.write_debug(k, &mut d);
    d.f64(k.blend_net_tolerance.get());
    d.f64(xsect_tol);
    interval.content(&mut d)?;
    curve.content(&mut d)?;
    Some(d)
}

/// Finishes a [`FitGapMemo`] key with `face`'s surface evaluation geometry and face zone
/// tolerance. `None` when the face has no surface, the surface has no evaluation digest, or
/// `face_zone_tol_3d` fails (letting `calc_max_edge_face_gap` report any unported error).
pub fn fit_gap_surface_key(d: Digest, b: &Brep, f: FaceId) -> Result<Option<ContentId>> {
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    Ok(fit_gap_surface_key_of(d, surface))
}

/// [`fit_gap_surface_key`] of a face whose surface is `surface`.
pub fn fit_gap_surface_key_of(mut d: Digest, surface: &Surface) -> Option<ContentId> {
    let Ok(face_zone_tol) = surface.face_zone_tol_3d() else {
        return None;
    };
    surface.eval_content(&mut d)?;
    match face_zone_tol {
        Some(tol) => {
            d.bool(true);
            d.f64(tol);
        }
        None => d.bool(false),
    }
    Some(d.finish())
}

/// The end of a successful `CreateUVTrimCurve`: sets the outputs and, when a larger
/// tolerance was needed (`ii > 1`), the edge tolerance from the actual gaps.
#[allow(clippy::too_many_arguments)]
pub fn finish(
    k: &Kernel,
    b: &mut Brep,
    e: EdgeId,
    ii: u32,
    want_deviation: bool,
    max_dist_to_surf: &mut f64,
    max_deviation: &mut Option<f64>,
    max_drop_approx_dev: f64,
) -> Result<()> {
    if want_deviation {
        *max_deviation = Some(max_drop_approx_dev);
    } else {
        // Put the entire error into the one output.
        *max_dist_to_surf = crate::geom::vector3d::sqrt(
            *max_dist_to_surf * *max_dist_to_surf + max_drop_approx_dev * max_drop_approx_dev,
        );
    }

    // If we had to use a bigger tolerance, update the Edge's tolerance according to the
    // actual gaps.
    // Not upstream (#21131): hold the tolerance raise during a check's trim build
    // (`Kernel::with_held_trim_raise`) or on a validate-only body, matching `get_or_create_uv_trim_curve`.
    if ii > 1 && !k.caches.hold_trim_raise.get() && !b.validate_only() {
        let error = if want_deviation {
            crate::geom::vector3d::sqrt(
                *max_dist_to_surf * *max_dist_to_surf + max_drop_approx_dev * max_drop_approx_dev,
            )
        } else {
            *max_dist_to_surf
        };
        edge_set_tolerance(b, e, error * 1.01)?;
    }
    Ok(())
}

/// Removes the 2nd (`keep_first`) or the 1st UV curve of a seam pair.
pub fn remove_seam_curve(
    b: &Brep,
    eu: EdgeuseId,
    uv_curves: &mut Vec<Curve>,
    fail: &mut DropCurveFail<ObjectHandle>,
    keep_first: bool,
) -> Result<()> {
    if keep_first {
        // remove 2nd UVTrimCurve
        uv_curves.remove(1);
    } else {
        // remove 1st UVTrimCurve
        uv_curves.remove(0);
    }
    fail.create_path_type = CreateUvTrimCurvePathType::PickOneSeamRecovery;
    fail.brep = brep_handle(b, eu)?;
    Ok(())
}

/// The two uses of a rational rail on the same live offset screw, as it
/// stands while its offset trims are replaced. Require both uses, the
/// evaluable space curve and the owner tolerance the gap function reads.
/// Other surface evaluators and incomplete topology retain the ordinary
/// fit, including its preparation and error reporting.
pub fn single_screw_wall_for_fit(k: &Kernel, b: &Brep, e: EdgeId, eu: EdgeuseId) -> Option<()> {
    if k.cancel_token()
        .is_some_and(crate::kernel::CancelToken::requires_work_polls)
    {
        return None;
    }
    let rec = b.edge(e).ok()?;
    let CurveKind::BSpline(rail) = rec.curve.as_ref()?.kind() else {
        return None;
    };
    let span = rec.interval;
    let domain = rail.natural_interval();
    if !(domain.min() <= span.min() && span.min() < span.max() && span.max() <= domain.max()) {
        return None;
    }
    let [a, z] = *rec.edgeuses.as_slice() else {
        return None;
    };
    if (eu != a && eu != z) || a == z {
        return None;
    }
    let face = crate::topology::edgeuse::p1::face(b, eu).ok()??;
    for use_id in [a, z] {
        if edge(b, use_id).ok()?? != e
            || crate::topology::edgeuse::p1::face(b, use_id).ok()?? != face
        {
            return None;
        }
    }
    let face_record = b.face(face).ok()?;
    let surface = face_record.surface.as_ref()?;
    let sweep = surface.procedural_sweep()?.sweep;
    sweep.normal_offset_source()?;
    // A replacement face can hold a surface still owned by the source face.
    // The drop reads the zone recorded for the owner the surface reaches.
    // The fit also reads the current face's zone directly from this B-rep.
    let zone = surface.face_zone_tol_3d().ok()??;
    if surface.owner()? != surface.face().ok()??
        || zone.to_bits() != face_record.tolerance.to_bits()
    {
        return None;
    }
    (!surface.has_trim_cache()).then_some(())
}

/// Not upstream (#18166): whether the tolerance `lowered` covers the proved distance `bound`
/// plus the evaluation rounding of `e`'s curve (`sqrt 3` times the larger
/// [`Curve::point_error_bound`] at its interval's ends, rounded up), as
/// [`trim_raise_distance`] requires of a lowering; `false` without a curve or a bound.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn lowered_covers_rounding(b: &Brep, e: EdgeId, bound: f64, lowered: f64) -> Result<bool> {
    let rec = b.edge(e)?;
    let Some(curve) = rec.curve.as_ref() else {
        return Ok(false);
    };
    let (Some(e0), Some(e1)) = (
        curve.point_error_bound(rec.interval.min()),
        curve.point_error_bound(rec.interval.max()),
    ) else {
        return Ok(false);
    };
    // (each of the sum's two roundings and the product's is at most one `EPSILON` relative:
    // `4 EPSILON` covers them, rounding the total up)
    let need = (bound + e0.max(e1) * 3.0_f64.sqrt()) * (1.0 + 4.0 * f64::EPSILON);
    Ok(need.is_finite() && need <= lowered)
}

/// Not upstream (#18166): whether `tolerance` is one the B-rep check accepts for an edge of
/// `b`: below [`LARGE_SMALL_SIZE_RATIO`](crate::geom::tol::LARGE_SMALL_SIZE_RATIO) times the
/// B-rep's tolerance (`ValidatePointers` test 59, the limit the validation's own tolerance
/// growth keeps under). A raise past it leaves a body the check refuses. The stitch's cover
/// raises past it on purpose where the gap is seen that wide ([`cover_joined_faces`]): the
/// edge then covers its face, and the body is one the check refuses for that edge, where
/// upstream's is accepted with the face uncovered.
pub fn within_edge_tolerance_limit(b: &Brep, tolerance: f64) -> bool {
    tolerance < crate::geom::tol::LARGE_SMALL_SIZE_RATIO * b.tolerance()
}

/// The NURB and the surface-space slack of a UV line. No fit tolerance is
/// used until both are available.
pub fn line_trim_data(
    b: &Brep,
    eu: EdgeuseId,
    line: &crate::curve::line::Line,
) -> Result<Option<(BSplineCurve, f64)>> {
    use crate::query::curve_surface_gap::{line_evaluation_slack, plane_uv_lipschitz};
    let Some(fu) = faceuse(b, eu)? else {
        return Ok(None);
    };
    let Some(f) = faceuse_face(b, fu)? else {
        return Ok(None);
    };
    let Some(surface) = b.face(f)?.surface.as_ref() else {
        return Ok(None);
    };
    let nurb = line.base_with_nurb()?.into_owned();
    let cpts = nurb.control_points()?.to_vec();
    let Some(d) = line_evaluation_slack(line, true) else {
        return Ok(None);
    };
    let Some(lip) = plane_uv_lipschitz(surface, &cpts, d) else {
        return Ok(None);
    };
    let slack = lip * d * (1.0 + 4.0 * f64::EPSILON);
    Ok(Some((nurb, slack)))
}

/// Zero-clone borrow counterpart of [`trim_pair_surface`] for read-only analytic plane checks
/// that never evaluate trimmed face ownership.
pub fn trim_pair_surface_ref(b: &Brep, eu: EdgeuseId) -> Result<Option<(EdgeId, &Surface)>> {
    let (Some(e), Some(fu)) = (edge(b, eu)?, faceuse(b, eu)?) else {
        return Ok(None);
    };
    let Some(f) = faceuse_face(b, fu)? else {
        return Ok(None);
    };
    let (Some(_), Some(surface)) = (b.edge(e)?.curve.as_ref(), b.face(f)?.surface.as_ref()) else {
        return Ok(None);
    };
    Ok(Some((e, surface)))
}

/// Zero-clone certified plane-affine bound for a [`CurveKind::BSpline`] UV trim on `eu`
/// (planes only, avoiding `cone_net_residual_within` vs end-snap ruling asymmetry in
/// before/after tolerance-raise checks such as `keep_trim_covered`).
pub fn plane_affine_trim_bound_ref(
    b: &Brep,
    eu: EdgeuseId,
    trim: &Curve,
    target: f64,
) -> Result<Option<f64>> {
    if !matches!(trim.kind(), CurveKind::BSpline(_)) {
        return Ok(None);
    }
    let Some((e, surface)) = trim_pair_surface_ref(b, eu)? else {
        return Ok(None);
    };
    let edge_rec = b.edge(e)?;
    let Some(curve) = edge_rec.curve.as_ref() else {
        return Ok(None);
    };
    let ivl = edge_rec.interval;
    Ok(
        crate::query::curve_surface_gap::plane_affine_trim_gap_bound(
            surface,
            curve,
            trim,
            [ivl.min(), ivl.max()],
            target,
        ),
    )
}

/// Zero-clone certified plane-affine bound for a UV [`Line`] trim on `eu`.
pub fn plane_affine_line_bound_ref(
    b: &Brep,
    eu: EdgeuseId,
    line: &crate::curve::line::Line,
    target: f64,
) -> Result<Option<f64>> {
    let Some((e, surface)) = trim_pair_surface_ref(b, eu)? else {
        return Ok(None);
    };
    let edge_rec = b.edge(e)?;
    let Some(curve) = edge_rec.curve.as_ref() else {
        return Ok(None);
    };
    let ivl = edge_rec.interval;
    Ok(
        crate::query::curve_surface_gap::plane_affine_line_trim_gap_bound(
            surface,
            curve,
            line,
            [ivl.min(), ivl.max()],
            target,
        ),
    )
}

/// The edge of `eu` and a copy of its face's surface without owner, as the drops use (its
/// evaluations do not trim to the face), for [`trim_deviation_bound`] and
/// [`structured_trim_deviation_bound`]; `None` where `eu` has no edge, face, surface or edge
/// curve.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of the surface's copy.
pub fn trim_pair_surface(b: &Brep, eu: EdgeuseId) -> Result<Option<(EdgeId, Surface)>> {
    let (Some(e), Some(fu)) = (edge(b, eu)?, faceuse(b, eu)?) else {
        return Ok(None);
    };
    let Some(f) = faceuse_face(b, fu)? else {
        return Ok(None);
    };
    // (an edge without a curve is `None` before the surface is copied, as before the copy
    // moved here: a copy that fails is then no error)
    let (Some(_), Some(surface)) = (b.edge(e)?.curve.as_ref(), b.face(f)?.surface.as_ref()) else {
        return Ok(None);
    };
    let mut surface = surface.clone_for_evaluation()?;
    let _ = surface.set_owner(None::<ObjectRef>);
    Ok(Some((e, surface)))
}

/// [`get_or_create_uv_trim_curve`] of an edge use that has a UV trim curve (its own or
/// its mate's), which reads the B-rep only; `None` without one.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
pub fn existing_uv_trim_curve(
    b: &Brep,
    eu: EdgeuseId,
    want_dist: bool,
) -> Result<Option<UvTrimCurveFetch>> {
    // get cached UVTrimCurve (if any)
    if uv_trim_curve(b, eu)?.0.is_none() {
        return Ok(None);
    }
    let mut out = UvTrimCurveFetch {
        status: Ok(()),
        dist_to_surf: -1.0,
        deviation: -1.0,
    };
    // prevent infinite loop - only ask for FaceEdge Gap if it already exists (so it is
    // read, not calculated)
    if want_dist && crate::topology::edgeuse::p1::is_max_edge_face_gap_init(b, eu)? {
        let gap = crate::topology::edgeuse::p1::cached_max_edge_face_gap(b, eu)?;
        out.dist_to_surf = gap.map_or(0.0, |g| g.gap_3d);
    }
    // `m_pDropCurveFail` itself, not `GetDropCurveFail()`: the record of this edge
    // use only (`SetUVTrimCurve` nulls the non-owner's)
    if let Some(f) = b.edgeuse(eu)?.drop_curve_fail.as_deref() {
        if let Some(stop) = f.outcome.stop() {
            out.status = Err(SolidError::topology(
                OP,
                TopologyFailure::DropFailed { stop },
            ));
        }
    }
    Ok(Some(out))
}

/// The face surfaces of `b` itself, for [`evaluate_fetched`].
pub fn own_surface<'s>(b: &'s Brep) -> impl Fn(FaceId) -> Option<Option<&'s Surface>> + 's {
    move |f| Some(b.face(f).ok().and_then(|face| face.surface.as_ref()))
}

/// The B-spline data of a UV trim piece (an `SmBSplineCurve` kind: a B-spline, line or
/// conic; a line's NURB is made when it has none), as `CreateByJoining` reads it.
pub fn b_spline_part(c: &Curve) -> Result<BSplineCurve> {
    Ok(match c.kind() {
        CurveKind::BSpline(b) => b.clone(),
        CurveKind::Line(l) => l.base_with_nurb()?.into_owned(),
        CurveKind::Ellipse(e) => e.base().clone(),
        CurveKind::Hyperbola(h) => h.base().clone(),
        CurveKind::Parabola(p) => p.base().clone(),
        _ => return Err(null("CreateUVTrimCurve: a dropped piece is not a B-spline")),
    })
}
