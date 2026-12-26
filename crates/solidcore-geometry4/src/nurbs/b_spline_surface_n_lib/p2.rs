// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmBSplineSurface` with NLib, part 2: corner blends, skinned surfaces, trimming to a
//! domain and evaluation with zero-derivative corrections.
//!
//! Upstream: `source/SMLib/src/SmBSplineSurfaceNLib.cpp`, `source/SMLib/inc/SmBSplineSurface.h`.
//!
//! | Rust                                          | Upstream                                  |
//! |-----------------------------------------------|-------------------------------------------|
//! | [`BSplineSurface::create_corner_blend`], [`OrientType`], [`BlendNeighbour`] | `CreateCornerBlend`, `SmOrientType`, its `SmSurface*` |
//! | [`BSplineSurface::create_corner_blend_on_faces`] | `CreateCornerBlend` with the fork's `lFaceSides` (WR-613) |
//! | [`BSplineSurface::create_skinned_surface`], [`SkinnedSurfaceOptions`] | `CreateSkinnedSurface` |
//! | [`BSplineSurface::trim_with_domain`], [`BSplineSurface::trim_with_domain_with`], [`TrimOptions`] | `TrimWithDomain` |
//! | [`BSplineSurface::evaluate`], [`EvaluateFlags`] | `Evaluate`                              |
//!
//! The other functions of the file belong to `nurbs.b_spline_surface_n_lib_p1` and
//! later units.
//!
//! Deviations:
//! - **Memory and contexts.** `SmNLibStackHandler`, `NL_STACKS` and `SmContext`
//!   arguments are dropped; new surfaces are return values (upstream out-params).
//!   `Notify(SM_NO_PRE_EDIT / SM_NO_POST_EDIT)` in `TrimWithDomain` is omitted (a
//!   surface here has no owner to notify).
//! - **Curve and surface types.** `CreateCornerBlend` takes [`BSplineCurve`] 3D curves
//!   and [`BlendNeighbour`] neighbour surfaces (upstream `SmCurve*` / `SmSurface*`;
//!   `sm_CreateNonRationalCurve` fails with `NER` for any other curve type). A
//!   neighbour is the caller's surface of any kind, evaluated through the virtual
//!   `SmSurface` methods (`DropCurve`, `EvaluateNormal`, `EvaluateNormalSection`,
//!   `Evaluate`, `GetNaturalUVDomain`). `NULL` UV curves and surfaces are `None`. Where upstream indexes past the end of the orientation, UV curve or
//!   surface arrays, or dereferences a `NULL` UV curve or surface (n-sided blends,
//!   bilinear blends with more than four curves), the port returns `InvalidInput`.
//! - **`CreateSkinnedSurface`**'s many arguments are the fields of
//!   [`SkinnedSurfaceOptions`]. Upstream casts away the constness of the rails and
//!   reparametrises them when both are given (`SyncronizeKnotsOfCurves`); the rails
//!   are `&mut` here and are changed the same way. No cross sections is `InvalidInput`
//!   (upstream calls NLib with a highest index of `-1`). The NLib skinning routines
//!   change the cross sections, derivative surfaces and rails of the retries in place,
//!   as upstream.
//! - **`Evaluate`** returns the derivative matrix `D[i][j]` (`i <= u`, `j <= v`
//!   derivatives) instead of writing the caller's array; entries upstream leaves
//!   untouched (the lower half with `bOnlyUpperHalf`) are zero. The unwritten lower
//!   half is 0 here and `SM_UNDEF` upstream (a fresh caller's `SmVector3d` array);
//!   unreachable today (no caller reads it). Its flags are an
//!   [`EvaluateFlags`] value; the internal `bDoZeroSampling` argument is private.
//!   `SmSurfaceEval` retains the matrix written before a zero-tangent correction
//!   failure, because upstream accessors ignore that failure and read the output.
//! - **Tangent fields** are [`TangentField`]s of `SmCurve` views of the B-spline
//!   curves (the same data, not a copy-constructed curve).
//! - **Tangent-field approximation.** `SmTangentField::ApproximateCurve` is the
//!   inherited `SmCrvOnSurf::ApproximateCurve`, which on the new field's empty cache
//!   runs `SmCurve::ApproximateCurve` with the field as the virtual curve.
//!   [`crate::curve::crv_on_surf::CrvOnSurf`] and `Curve::approximate_curve_base` take
//!   a [`crate::curve::curve::p2::Curve`], which has no tangent-field kind, so that
//!   body (and `sm_TestSpanAccuracy`) is repeated here over the field, same order and
//!   bounds (`approximate_tangent_field`). (`SmSurface::EvaluateNormalSection`
//!   is `surface::surface::p3`'s, `SmSurface::EvaluateNormal`
//!   is `surface::surface::p7`'s, `Evaluate1stDerivatives` `surface::surface::p1`'s.) Upstream ignores the status of
//!   most of these calls; an unported one still stops the port.
//! - **Not upstream: `TrimWithDomain` knot snapping** (tangency-labs/solidcore#472), only
//!   with [`TrimOptions::snap_roundoff_to_knots`] ([`BSplineSurface::trim_with_domain`]
//!   keeps upstream's behaviour). Upstream moves a trim boundary that lies within
//!   `SM_EFF_ZERO_SQRT * (1 + |t|)` *inside* a knot away from it by ten times that, so a
//!   boundary one rounding error inside a knot leaves a sliver span (2.1e-4 on a fillet
//!   round at u = 20) where a boundary on the knot leaves none. With the option a
//!   boundary within `SM_EFF_ZERO_PARAM` of a knot is snapped onto it, and the
//!   requested domain passed to `sm_CheckTrimBoundaries` takes the knot too, so the
//!   `[B306]` widening does not run for that rounding error.
//! - Status values upstream ignores stay ignored (`EditParameterization` before
//!   `MakeCurvesCompatible`, the curve evaluations of the n-sided blend, `Scale`,
//!   `GetKnots`, `N_CrvElevateDegree`, `SetMinMax`).
//! - **Not upstream: a Coons corner patch tangent to its sides** (WR-547, the fork's
//!   tangency-labs/smlib@cae8618): the four-sided
//!   `CreateCornerBlend` (not bilinear) replaces its Coons patch by
//!   `make_coons_patch_tangent_to_sides` (`sm_MakeCoonsPatchTangentToSides` and its
//!   helpers `sm_CoonsSideNormal`, `sm_CoonsSideAngle`, `sm_RefineToSpans` and
//!   `sm_ProjectCoonsSideRows`, all private). Its refinement is bounded (8 to 64 spans).
//!   `sm_CoonsSideAngle` makes the patch normal unit by its own length, not `Unitize`
//!   (tangency-labs/smlib@701da4b, same option). Not the fork's (WR-613):
//!   `sm_ProjectCoonsSideRows` moves a point next to a face side and a blend side into
//!   the face side's plane, not onto the two planes' mean, as the Coons corner twist
//!   there is the blend side's (`create_coons_srf`'s face sides).
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface_n_lib::p2::*;

use crate::curve::curve::p1::{SpanAccuracy, MAX_APPROX_SPANS};
use crate::curve::curve::p2::add_to_curve;
use crate::curve::curve::p2::flush_crv;
use crate::curve::curve::p2::pop_stack;
use crate::curve::curve::p2::push_point;
use crate::curve::curve::p2::stack_look;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::hermite_curve::HermiteCurve;
use crate::curve::tangent_field::TangentDirType;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignored, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::certified::{next_down, next_up};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::acos;
use crate::geom::vector3d::Point3;
use crate::geom::vector3d::Vec3;
use crate::math::det;
use crate::math::{
    max2, min2, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, BSplineCurveForm, BoundingBoxRequest, CanonicalData, ControlPointForm, KnotType,
};
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, SurfParamType};
use crate::nurbs::crv_basic::Boundary;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_tool::p2::KnotMap;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::index::at;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, srf_power_basis_eval_derivs, MAX_DERIVATIVE, UNIT};
use crate::nurbs::srf_adv::p1::{create_skin_spine, SkinDerivs, SkinSpineOptions, SpineAlignment};
use crate::nurbs::srf_adv::p5::{
    create_skin_srf_boundary_continuity_mapped, BoundaryContinuity, SkinBoundaryOptions,
};
use crate::nurbs::srf_basic::{Direction, Surface};
use crate::nurbs::srf_tool::p1::extract_patch;

use super::p1::create_nlib_curve;
use super::p1::create_nlib_surface;
use super::p1::make_knots;
use super::p1::COONS_FACE_BOTTOM;
use super::p1::COONS_FACE_LEFT;
use super::p1::COONS_FACE_RIGHT;
use super::p1::COONS_FACE_TOP;

pub const OP_CORNER: &str = "nurbs::b_spline_surface_n_lib::p2::BSplineSurface::create_corner_blend";
pub const OP_SKIN: &str = "nurbs::b_spline_surface_n_lib::p2::BSplineSurface::create_skinned_surface";

/// The optional inputs of [`BSplineSurface::create_skinned_surface`].
#[derive(Debug)]
pub struct SkinnedSurfaceOptions<'a> {
    /// The cross sections have the same degree and are synchronized (`bSyncronized`).
    pub synchronized: bool,
    /// [`SurfParamType::U`]: the cross sections become u isoparameter curves (NLib
    /// `NL_UDIR`); anything else `NL_VDIR` (`eCrossSectionSurfParam`).
    pub cross_section_surf_param: SurfParamType,
    /// `0` interpolates the cross sections, else approximates within this tolerance
    /// (`dThisApproxTol3d`).
    pub approx_tol: f64,
    /// Rail along the minimum parameter side (`pRail1`).
    pub rail1: Option<&'a mut BSplineCurve>,
    /// Rail along the maximum parameter side (`pRail2`).
    pub rail2: Option<&'a mut BSplineCurve>,
    /// Use `rail1` as spine curve, ignoring `rail2` (`bRail1UsedAsSpineCurve`).
    pub rail1_used_as_spine_curve: bool,
    /// Rail parameters of the cross section / rail intersections
    /// (`pIntersectionsWithRails`): `[0..k]` on `rail1`, `[k..2k]` on `rail2`.
    pub intersections_with_rails: Option<&'a [f64]>,
    /// Cross-boundary derivative surfaces at the start and end of the skin
    /// (`pDerivSurf`; `None` is a `NULL` array).
    pub deriv_surfs: Option<[Option<&'a BSplineSurface>; 2]>,
    /// Degree in the sweep direction (`lDegree`, upstream default 3).
    pub degree: usize,
    /// Not upstream: the skinning parameter of each cross section, increasing from 0 to 1,
    /// used where there are no rails (with rails, `intersections_with_rails` governs);
    /// `None` takes the chord-length parameters, as upstream.
    pub section_params: Option<&'a [f64]>,
    /// Not upstream: chord-length parameters as before #33625
    /// ([`SkinBoundaryOptions::homogeneous_spacing`]).
    pub homogeneous_spacing: bool,
}

impl Default for SkinnedSurfaceOptions<'_> {
    fn default() -> Self {
        Self {
            synchronized: false,
            cross_section_surf_param: SurfParamType::U,
            approx_tol: 0.0,
            rail1: None,
            rail2: None,
            rail1_used_as_spine_curve: false,
            intersections_with_rails: None,
            deriv_surfs: None,
            degree: 3,
            section_params: None,
            homogeneous_spacing: false,
        }
    }
}

/// The operation path of [`approximate_tangent_field`].
pub const OP_APPROX_FIELD: &str = "nurbs::b_spline_surface_n_lib::p2::approximate_tangent_field";

/// Maximum adaptive Hermite subdivisions in one approximation, as
/// `curve::curve::p1`'s `SmCurve::ApproximateCurve` (see its deviations).
pub const MAX_APPROXIMATION_SUBDIVISIONS: usize = 8192;

// ---- helpers --------------------------------------------------------------------------

/// Runs `f` on the two curves `curves[a]` and `curves[b]` as one slice (upstream's
/// array of pointers to them).
pub fn with_pair<R>(
    curves: &mut [BSplineCurve],
    a: usize,
    b: usize,
    f: impl FnOnce(&mut [BSplineCurve]) -> R,
) -> Result<R> {
    let oob = || SolidError::invalid_input(OP_CORNER, "curve index out of range");
    let first = core::mem::take(curves.get_mut(a).ok_or_else(oob)?);
    let second = core::mem::take(curves.get_mut(b).ok_or_else(oob)?);
    let mut pair = [first, second];
    let r = f(&mut pair);
    let [first, second] = pair;
    *curves.get_mut(a).ok_or_else(oob)? = first;
    *curves.get_mut(b).ok_or_else(oob)? = second;
    Ok(r)
}

/// `rail.GetKnots(knots)`: the distinct knots (empty on failure; upstream ignores the
/// status).
pub fn unique_knots(curve: &BSplineCurve) -> Vec<f64> {
    curve.knots(None).map(|k| k.0).unwrap_or_default()
}

// ---- CreateCornerBlend: four curves -----------------------------------------------------

pub const LEFT: usize = 0;
pub const BOT: usize = 1;
pub const RIGHT: usize = 2;
pub const TOP: usize = 3;

/// Not the fork's (WR-613): the face-sided attempt's outcome ([`face_sided_or_bar`]), with
/// every error other than those [`SolidError::is_unported_or_cancelled`] passes on (an
/// unported call, a cancellation, face trims unavailable, a spent certification budget)
/// read as no candidate taken, so the caller keeps the patch that ships otherwise. Those
/// are passed on: work given up never becomes a result.
pub fn keep_bar_on_error(attempt: Result<Option<BSplineSurface>>) -> Result<Option<BSplineSurface>> {
    match attempt {
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
        Ok(taken) => Ok(taken),
    }
}

/// The angle [`coons_side_angle`] computed at one station and its rounding bound
/// (`coons_station_error`), `None` where the angle is not certified: the patch has no
/// normal there, the derivatives no rounding bound, the neighbour no nearest point, or
/// the bound is `PI / 2` or more (the angle lies in `[0, PI / 2]`, so such a bound
/// encloses nothing).
pub type StationAngle = Option<(f64, f64)>;

/// An interval `[lo, hi]` known to hold an exact angle.
pub type Enclosure = (f64, f64);

/// An enclosure `[lo, hi]` of a station's exact angle: its computed angle less and plus
/// its bound, each rounded outwards by a step (a correctly rounded sum is within half a
/// step of the exact one).
pub fn station_enclosure((angle, err): (f64, f64)) -> Enclosure {
    (next_down(angle - err), next_up(angle + err))
}

/// How a candidate's side compares with a copy's side, over the stations the copy
/// certifies ([`compare_side`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SideVerdict {
    /// Shown no worse: the candidate's largest angle is at most the copy's plus the
    /// resolution, by the enclosures, and not certainly above the copy's.
    NoWorse,
    /// Certainly above the copy's largest angle, but by at most the resolution: a veto
    /// unless the candidate's largest angle, at the stations the held copy certifies, is
    /// certainly lower by more than the resolution ([`SideAngle::no_worse_than`]).
    Rises,
    /// The candidate leaves out a station the copy certifies: no worse is not shown there.
    Uncertified,
    /// The candidate's largest angle is certainly larger than the copy's, and not shown
    /// within the resolution of it.
    Worse,
    /// Neither: the enclosures are too wide to show the candidate no worse.
    Undecided,
}

/// Compares one side of a candidate `cand` with the same side of a copy `held`, both
/// measured at the same stations, over the stations `held` certifies: the largest angle
/// of each over them lies in `[max lo, max hi]` of its enclosures
/// ([`station_enclosure`]). Where the candidate's lower end is above the copy's upper end
/// it is certainly worse: [`SideVerdict::Rises`] if its upper end is still at most the
/// copy's lower end plus `resolution`, else [`SideVerdict::Worse`]. Otherwise it is shown
/// no worse where its upper end is at most the copy's lower end plus `resolution`; an
/// undecided comparison does not count as no worse. A side `held` certifies nowhere
/// constrains nothing. Comparisons are written so that a NaN decides against the
/// candidate.
pub fn compare_side(cand: &[StationAngle], held: &[StationAngle], resolution: f64) -> SideVerdict {
    let (c, h) = match side_maxima(cand, held) {
        Err(v) => return v,
        Ok(None) => return SideVerdict::NoWorse,
        Ok(Some(m)) => m,
    };
    let within = c.1 <= next_down(h.0 + resolution);
    if c.0.is_nan() || h.1.is_nan() {
        SideVerdict::Worse
    } else if c.0 > h.1 {
        if within {
            SideVerdict::Rises
        } else {
            SideVerdict::Worse
        }
    } else if within {
        SideVerdict::NoWorse
    } else {
        SideVerdict::Undecided
    }
}

/// The largest angle of one side of `cand` and of `held` over the stations `held`
/// certifies, each as `[max lo, max hi]` of the stations' enclosures
/// ([`station_enclosure`]): `Ok(None)` where `held` certifies none, and
/// [`SideVerdict::Uncertified`] where `cand` lacks one of them.
fn side_maxima(
    cand: &[StationAngle],
    held: &[StationAngle],
) -> Result<Option<(Enclosure, Enclosure)>, SideVerdict> {
    if cand.len() != held.len() {
        return Err(SideVerdict::Uncertified);
    }
    let mut c = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut h = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut any = false;
    for (sc, sh) in cand.iter().zip(held) {
        let Some(sh) = *sh else { continue };
        let Some(sc) = *sc else {
            return Err(SideVerdict::Uncertified);
        };
        let (cl, ch) = station_enclosure(sc);
        let (hl, hh) = station_enclosure(sh);
        c = (c.0.max(cl), c.1.max(ch));
        h = (h.0.max(hl), h.1.max(hh));
        any = true;
    }
    Ok(any.then_some((c, h)))
}

/// What [`coons_side_angle`] measured, per side (left, bottom, right, top): `None` for a
/// side with no surface, else the station angles at the side's common stations
/// ([`coons_common_stations`]), the same stations for every candidate.
#[derive(Debug, Clone, PartialEq)]
pub struct SideAngle {
    /// Each side's station angles.
    pub sides: [Option<Vec<StationAngle>>; 4],
}

impl SideAngle {
    /// The largest computed angle over every certified station; `None` when there is
    /// none (the loop's stop test, as the fork's, on the computed values).
    pub fn sup(&self) -> Option<f64> {
        let mut sup: Option<f64> = None;
        for (angle, _) in self.sides.iter().flatten().flatten().flatten() {
            sup = Some(match sup {
                Some(s) if s >= *angle => s,
                _ => *angle,
            });
        }
        sup
    }

    /// The verdict of each side of `self` against `held` (`NoWorse` where `held` has no
    /// such side; `Uncertified` where `self` lacks a side `held` has).
    pub fn verdicts(&self, held: &SideAngle, resolution: f64) -> [SideVerdict; 4] {
        let mut out = [SideVerdict::NoWorse; 4];
        for (v, (c, h)) in out.iter_mut().zip(self.sides.iter().zip(&held.sides)) {
            *v = match (c, h) {
                (_, None) => SideVerdict::NoWorse,
                (None, Some(h)) if h.iter().all(Option::is_none) => SideVerdict::NoWorse,
                (None, Some(_)) => SideVerdict::Uncertified,
                (Some(c), Some(h)) => compare_side(c, h, resolution),
            };
        }
        out
    }

    /// Whether `self` is shown no worse than `held`: every side is
    /// [`SideVerdict::NoWorse`] or [`SideVerdict::Rises`] (certainly above, but within the
    /// resolution), and where any rises, the largest angle at the stations `held`
    /// certifies is certainly lower than `held`'s there by more than the resolution
    /// ([`Self::lowers_sup`]). A side may
    /// give up at most the resolution only in exchange for a certainly smaller seam:
    /// `blend_crossing`'s crease corner (bare patch 12 and 29 degrees off along two sides,
    /// 0 along the third; its refined copies 0.3 degrees along the two and 0.4 along the
    /// third). Without that exchange a certain rise vetoes, however small: analytic064's
    /// refined copies rise by 6e-5 radians on two sides and lower nothing.
    pub fn no_worse_than(&self, held: &SideAngle, resolution: f64) -> bool {
        let verdicts = self.verdicts(held, resolution);
        if verdicts
            .iter()
            .any(|v| !matches!(v, SideVerdict::NoWorse | SideVerdict::Rises))
        {
            return false;
        }
        !verdicts.contains(&SideVerdict::Rises) || self.lowers_sup(held, resolution)
    }

    /// Whether the largest angle of `self` over the stations `held` certifies, on every
    /// side both measure, is certainly below `held`'s there by more than `resolution`:
    /// the largest upper end of `self` at most the largest lower end of `held` less
    /// `resolution`, by the enclosures ([`side_maxima`]).
    pub fn lowers_sup(&self, held: &SideAngle, resolution: f64) -> bool {
        let mut c_hi = f64::NEG_INFINITY;
        let mut h_lo = f64::NEG_INFINITY;
        for (c, h) in self.sides.iter().zip(&held.sides) {
            let (Some(c), Some(h)) = (c, h) else { continue };
            match side_maxima(c, h) {
                Ok(Some((c, h))) => {
                    c_hi = c_hi.max(c.1);
                    h_lo = h_lo.max(h.0);
                }
                Ok(None) => {}
                Err(_) => return false,
            }
        }
        h_lo.is_finite() && c_hi <= next_down(h_lo - resolution)
    }
}

/// Whether [`make_coons_patch_tangent_to_sides`] takes a candidate measured as `cand`:
/// it is shown no worse ([`SideAngle::no_worse_than`], at [`COONS_RESOLUTION`]) than
/// every copy held so far, the bare patch first. Against every one, not only the last
/// taken: each tie may let a copy rise by up to the resolution, and a chain of them
/// would drift without bound from the bare patch.
pub fn coons_takes(held: &[SideAngle], cand: &SideAngle) -> bool {
    held.iter().all(|h| cand.no_worse_than(h, COONS_RESOLUTION))
}

/// A station's angle and rounding bound as [`coons_side_angle`] certifies it: `None`
/// unless the bound is below `PI / 2`. The exact angle lies in `[0, PI / 2]`, so a bound
/// of `PI / 2` or more encloses every angle there is and bounds nothing.
pub fn certified_station(angle: f64, err: f64) -> StationAngle {
    (err < std::f64::consts::FRAC_PI_2).then_some((angle, err))
}

/// One station of a side angle measurement ([`CoonsCandidateLog`]): what
/// `coons_side_angle` computed there.
#[derive(Debug, Clone, PartialEq)]
pub struct CoonsStationLog {
    /// The side: 0 left (u min), 1 bottom (v min), 2 right (u max), 3 top (v max).
    pub side: usize,
    /// The patch parameter of the station along the side.
    pub s: f64,
    /// The station's patch parameters.
    pub uv: Point2,
    /// The candidate's computed first derivatives at `uv` (without the zero-tangent
    /// repair).
    pub du: Vec3,
    /// See `du`.
    pub dv: Vec3,
    /// Their rounding bounds `(eu, ev)` (`coons_derivative_errors`), `None` where there
    /// is none.
    pub derivative_errors: Option<(f64, f64)>,
    /// The point of the unrefined patch at `uv` (the side point every candidate shares)
    /// and the neighbour's computed unit normal nearest it; `None` where the station is
    /// skipped before they are evaluated, or the neighbour has no nearest point (`angle`
    /// is then `None`).
    pub neighbour: Option<(Point3, Vec3)>,
    /// The computed angle (radians), `None` where the patch has no normal (the
    /// derivatives (near) parallel or vanishing) or the neighbour no nearest point, and
    /// the station is skipped.
    pub angle: Option<f64>,
    /// The rounding bound of `angle` (`coons_station_error`), `PI` where there is none.
    /// The station is certified, and counts, only where this is below `PI / 2`.
    pub err: f64,
}

/// One candidate of [`CoonsTangencyLog`]: the patch and its side angle measurement.
#[derive(Debug, Clone)]
pub struct CoonsCandidateLog {
    /// The refinement's spans each way; `0` for the unrefined patch.
    pub spans: usize,
    /// The candidate patch.
    pub patch: BSplineSurface,
    /// Every station measured, in order: each side's common stations, the same for
    /// every candidate.
    pub stations: Vec<CoonsStationLog>,
}

/// The record of one `make_coons_patch_tangent_to_sides` run, kept while
/// [`crate::kernel::Kernel::coons_tangency_log`] is on: its target, every candidate it
/// measured (the unrefined patch first) and the one it returned. A diagnostic for tests
/// that replay the choice; keeping it changes no result.
#[derive(Debug, Clone)]
pub struct CoonsTangencyLog {
    /// The angle (radians) below which refinement stops.
    pub target: f64,
    /// The resolution of the comparisons: a candidate is shown no worse along a side
    /// where its largest angle's upper end is at most a held copy's lower end plus this.
    pub resolution: f64,
    /// The candidates measured, in order (`candidates[0]` the unrefined patch).
    pub candidates: Vec<CoonsCandidateLog>,
    /// The index of the candidate returned; `None` when the unrefined patch is kept (or
    /// the patch is rational and nothing was measured).
    pub chosen: Option<usize>,
}

/// The rounding data the angle bound needs at one station: `(eu, ev)`, bounds on the
/// absolute error of the first derivatives in u and v computed at `uv` (without the
/// zero-tangent repair), against the exact derivatives of the patch at the same `uv`.
///
/// The derivative is `sum_ij N'_i(u) N_j(v) P_ij` (the patch is non-rational, not in
/// power-basis form), from the Cox-de Boor triangle and its first-derivative row
/// (`basis_derivs`, algorithm A2.3). Inside the span `[t_a, t_a+1]` that holds `u`, every
/// knot difference the triangle forms, `u - t` and `t - u`, is non-negative and is one
/// rounded subtraction of two floats, so within `unit` of its value relatively; each
/// level adds and divides non-negative terms, so the basis values `N_i` are within
/// `gamma(6 p)` relatively. The derivative row is `p (N_(i-1, p-1) / d - N_(i, p-1) / d')`
/// with knot differences `d`, `d'` that span the support of a basis function non-zero
/// at `u`, so at least the span's length `h`: its error is within `gamma(6 p + 4)` of
/// `p (N_(i-1, p-1) / d + N_(i, p-1) / d')`, which sums over `i` to at most `2 p / h`. The
/// tensor sum adds `(p + 1)(q + 1)` products of control points of the span, each at most
/// `M` (the largest `|x| + |y| + |z|` among them). So
/// `|fl(du) - du| <= gamma(K) (2 p / h_u) M` with `K = 8 (p + q + 2) + 2 (p + 1)(q + 1)`
/// (an overcount), and likewise `dv` with `2 q / h_v`. At a knot `u` lies in two spans and
/// the evaluation takes one: `h` is the shorter and `M` is over both.
///
/// Not a global bound: the shortest knot gap and largest control point of the whole patch
/// overstated the error of every station away from them, and the knot differences are
/// relatively accurate, not absolutely within `u T` (`T` the largest knot), as an earlier
/// form of this bound took them (with a factor `2 + 2 T / h_u + 2 T / h_v`). On a graded
/// knot vector the two together overstated it some 1e5-fold, and the bound swallowed whole
/// sides' angles (WR-713: `vase_rev_corner_blend_3`'s stations read `1.5` radians of
/// rounding where the derivatives are good to `1e-10` of their size).
fn coons_derivative_errors(nurb: &Surface, uv: Point2) -> Option<(f64, f64)> {
    let (p, q) = (nurb.p(), nurb.q());
    // the shortest span whose closed interval holds `t`, and the first and last control
    // point index of the spans that do
    let local = |knots: &[f64], deg: usize, t: f64| -> Option<(f64, usize, usize)> {
        let mut h = f64::INFINITY;
        let (mut lo, mut hi) = (usize::MAX, 0_usize);
        for (a, w) in knots.windows(2).enumerate() {
            if let [t0, t1] = w {
                if t1 > t0 && *t0 <= t && t <= *t1 {
                    h = h.min(t1 - t0);
                    lo = lo.min(a.checked_sub(deg)?);
                    hi = hi.max(a);
                }
            }
        }
        (h.is_finite() && h > 0.0).then_some((h, lo, hi))
    };
    let (hu, ilo, ihi) = local(nurb.u_knots(), p, uv.x)?;
    let (hv, jlo, jhi) = local(nurb.v_knots(), q, uv.y)?;
    let mut m = 0.0_f64;
    for i in ilo..=ihi {
        for j in jlo..=jhi {
            let c = nurb.cpt(i, j).ok()?;
            m = m.max(c.x.abs() + c.y.abs() + c.z.abs());
        }
    }
    let g = gamma(8 * (p + q + 2) + 2 * (p + 1) * (q + 1));
    let (pf, qf) = (p as f64, q as f64);
    let eu = g * (2.0 * pf / hu) * m;
    let ev = g * (2.0 * qf / hv) * m;
    (eu.is_finite() && ev.is_finite()).then_some((eu, ev))
}

/// The rounding bound of one station's angle: `du`, `dv` the computed derivatives (each
/// within `eu`, `ev` of exact), `normal` the computed unit patch normal, `side_normal` the
/// computed side normal (taken as exact: the same vector in every candidate) and `angle`
/// the computed angle.
///
/// * the cross product: `|fl(du x dv) - du_x x dv_x| <= eu |dv| + (|du| + eu) ev + 2 gamma(2)
///   (|du| + eu)(|dv| + ev)`; over `|du_x x dv_x|`, at least the computed length less that,
///   this is the sine of the direction error, which is at most `PI / 2` times it;
/// * unitizing adds `gamma(2)` to the direction;
/// * the cosine `|n . m|` of unit `n`, `m` is within `gamma(3) |n||m| + ||n||m| - 1|` of
///   the computed one, with `|n| = 1 +- gamma(6)` and `|m|` within `gamma(3)` of its
///   computed length;
/// * `acos` moves a cosine error `e` by at most `2 e / sin` where `sin^2 >= 8 e`, else by
///   at most `PI sqrt(e)` (`acos` is 1/2-Holder with constant `PI / sqrt 2`); the library
///   `acos` is taken within 2 ulp.
fn coons_station_error(
    du: Vec3,
    dv: Vec3,
    (eu, ev): (f64, f64),
    side_normal: Vec3,
    cos: f64,
    angle: f64,
) -> f64 {
    let (a, b) = (du.length() + eu, dv.length() + ev);
    let cross_err = eu * dv.length() + a * ev + 2.0 * gamma(2) * a * b;
    let cross_len = du.cross(dv).length() * (1.0 - gamma(3)) - cross_err;
    if cross_len.is_nan() || cross_len <= 0.0 || cross_err >= cross_len {
        return PI;
    }
    let dir = 0.5 * PI * (cross_err / cross_len) + gamma(2);
    let m_len = side_normal.length();
    let m_dev = (m_len - 1.0).abs() + gamma(3) * m_len;
    let n_dev = gamma(6);
    let e_cos = gamma(3) * (1.0 + n_dev) * (1.0 + m_dev) + n_dev + m_dev + n_dev * m_dev;
    let sin_sq = 1.0 - cos * cos;
    let from_cos = if sin_sq >= 8.0 * e_cos {
        2.0 * e_cos / sin_sq.sqrt()
    } else {
        PI * e_cos.sqrt()
    };
    let total = dir + from_cos + 4.0 * UNIT * angle;
    if total.is_finite() {
        total
    } else {
        PI
    }
}

/// The stations [`coons_side_angle`] measures a side at, along `along` (the side's
/// interval in direction `dir`): four a knot span, so a miss between control points is
/// seen, and 33 evenly spaced where that would be fewer.
///
/// Not the fork, which spaces `4 * spans + 1` stations evenly: on a graded knot vector
/// (an n-sided patch's spans halve towards its corners, down to `1/2048` of the side)
/// even spacing steps over the short spans, and a refined copy whose projected rows bend
/// the patch inside them read as tangent as the bare patch (WR-713: analytic034's sides
/// leave the cylinder by 26 degrees inside the last span, against 20 at the corner).
///
/// Nor does the fork add [`coons_corner_stations`] in the first and last gaps, here at
/// each end whose corner `corners` (start, end) marks as one the loop curves fix.
pub fn coons_stations(
    knots: Option<&[f64]>,
    fallback_spans: usize,
    along: &Extent1d,
    corners: [bool; 2],
) -> Vec<f64> {
    let mut stations = coons_span_stations(knots, fallback_spans, along);
    let near_corners = coons_corner_stations(&stations, corners);
    stations.extend(near_corners);
    stations
}

/// The stations every candidate of [`make_coons_patch_tangent_to_sides`] is measured at
/// along a side of `patch` in direction `dir`: the union, ascending and without repeats,
/// of the [`coons_stations`] of the patch's knot vector and of each refinement's
/// ([`refinement_knots`], 8, 16, 32 and 64 spans), with corner stations at the ends
/// `corners` (start, end) marks ([`coons_fixed_corners`]).
///
/// Not the fork, which measures each copy at its own stations. Copies compared at
/// different stations compare different maxima: a coarse copy's peak between its
/// stations is unseen where a finer copy's is seen, and the coarse copy reads better
/// for being looked at less (review of WR-713). At common stations a candidate's
/// largest angle and a held copy's are maxima over the same points of the side.
pub fn coons_common_stations(
    patch: &BSplineSurface,
    dir: SurfParamType,
    along: &Extent1d,
    corners: [bool; 2],
) -> Vec<f64> {
    let fallback = patch
        .number_control_points(dir)
        .saturating_sub(patch.degree(dir));
    let knots = patch.gw_nurb().map(|nurb| {
        if dir == SurfParamType::U {
            nurb.u_knots().to_vec()
        } else {
            nurb.v_knots().to_vec()
        }
    });
    let mut all = coons_stations(knots.as_deref(), fallback, along, corners);
    if let Some(knots) = &knots {
        for spans in COONS_REFINEMENTS {
            let refined = refinement_knots(knots, spans);
            all.extend(coons_stations(Some(&refined), fallback, along, corners));
        }
    }
    all.retain(|s| s.is_finite());
    all.sort_by(f64::total_cmp);
    all.dedup();
    all
}

/// The refinements [`make_coons_patch_tangent_to_sides`] tries, in spans each way.
pub const COONS_REFINEMENTS: [usize; 4] = [8, 16, 32, 64];

/// The resolution (radians) of [`make_coons_patch_tangent_to_sides`]'s comparisons:
/// `SM_CONTINUITY_ANGLE`, the angle within which SMLib calls a seam tangent. A candidate
/// is no worse than a held copy along a side where its largest angle is certainly at
/// most the copy's plus this. Fixed, not the caller's tangency tolerance (which may be
/// zero), so that ties are decided the same for every caller.
pub const COONS_RESOLUTION: f64 = ANG_TOL_DEG * (PI / 180.0);

/// `2^(-j/4)` for `j` in `0..4`, rounded to nearest: the fractions of an octave
/// [`coons_corner_stations`] steps by.
const QUARTER_OCTAVES: [f64; 4] = [
    1.0,
    0.840_896_415_253_714_5,
    std::f64::consts::FRAC_1_SQRT_2,
    0.594_603_557_501_360_5,
];

/// Stations towards both corners of a side: in the first gap `[s0, s1]` of `stations`
/// (ascending), `s0 + (s1 - s0) 2^(-e/4)` for `e` in `9..=64` (four an octave, from just
/// under a quarter of the gap down to `2^-16` of it), and likewise from the last
/// station back into the last gap.
///
/// Not the fork. A side's corner normal is set by the loop curves, so every candidate
/// reads the same angle there, and next to the corner the patch normal turns from it
/// faster than anywhere else on the side. A copy whose projected rows twist the corner's
/// first span can rise above the corner's angle well inside the span's first station
/// (WR-713: analytic064's refined copies leave the torus by 0.51721 radians `4.2e-6`
/// along a side whose first span is `4.9e-4` long, above the corner's 0.51715), and that
/// rise decides between candidates whose maxima are otherwise the corner's.
///
/// Only at the ends `fixed` (start, end) marks ([`coons_fixed_corners`]). At a collapsed
/// corner the premise fails: the loop fixes no normal there (the patch's own is
/// undefined at the apex), and next to it the patch normal is the cross product of a
/// derivative shrinking to zero, so the stations there read rounding, not tangency. In
/// the L-shaped box's three-sided corner (`fork_cae8618_l_box_corner_patch`) they lie
/// within `1e-5` of the apex with bounds of `0.2` to `1.5` radians on every candidate,
/// and with them no refined copy could be shown no worse than the bare patch, which
/// leaves its neighbours by 38.5 degrees where the 64-span copy is within 0.4.
///
/// The trade-off: at a collapsed end every corner station goes, from `2^-2.25` of the
/// gap down to `2^-16`, not only those within `1e-5` of the apex that read rounding. The
/// stations nearest the apex are then the common span stations, the closest a quarter
/// of the 64-span refinement's end span (`1/256` of a uniformly knotted side), and a
/// rise inside that last gap is unseen. That is accepted because the stations' premise,
/// a corner normal the loop fixes, is absent at an apex. A side whose corner meets a
/// side with a surface keeps its corner stations there, as before.
fn coons_corner_stations(stations: &[f64], fixed: [bool; 2]) -> Vec<f64> {
    let mut corners = Vec::new();
    let (Some(&s0), Some(&s1)) = (stations.first(), stations.get(1)) else {
        return corners;
    };
    let n = stations.len();
    let (Some(&t0), Some(&t1)) = (stations.get(n - 1), stations.get(n.wrapping_sub(2))) else {
        return corners;
    };
    let [at_start, at_end] = fixed;
    for e in 9..=64_usize {
        let Some(&q) = QUARTER_OCTAVES.get(e % 4) else {
            continue;
        };
        // 2^-(e / 4) is exact, and so the product's only rounding is the one of `q`
        let f = q * det::powi(0.5_f64, i32::try_from(e / 4).unwrap_or(0));
        if at_start {
            corners.push(s0 + (s1 - s0) * f);
        }
        if at_end {
            corners.push(t0 - (t0 - t1) * f);
        }
    }
    corners
}

/// The stations [`coons_stations`] spaces by the knot spans (without the corner ones);
/// with no knot vector, `4 * fallback_spans + 1` (33 at least) evenly spaced.
fn coons_span_stations(knots: Option<&[f64]>, fallback_spans: usize, along: &Extent1d) -> Vec<f64> {
    let even = |count: usize| -> Vec<f64> {
        (0..count)
            .map(|kk| along.evaluate(kk as f64 / (count - 1) as f64))
            .collect()
    };
    let Some(knots) = knots else {
        return even((4 * fallback_spans + 1).max(33));
    };
    let mut breaks: Vec<f64> = vec![along.min()];
    for &t in knots {
        if t > along.min() && t < along.max() && breaks.last().is_some_and(|b| t > *b) {
            breaks.push(t);
        }
    }
    breaks.push(along.max());
    let spans = breaks.len() - 1;
    if 4 * spans + 1 < 33 {
        return even(33);
    }
    let mut stations = Vec::new();
    for w in breaks.windows(2) {
        if let [a, b] = w {
            for j in 0..4 {
                stations.push(a + (b - a) * (f64::from(j) / 4.0));
            }
        }
    }
    stations.push(along.max());
    stations
}

/// One station of a side ([`CoonsSideFrames`]): its parameter along the side and, where
/// there is one, the unrefined patch's side point and the neighbour's unit normal
/// nearest it.
pub type CoonsSideFrame = (f64, Option<(Point3, Vec3)>);

/// What every candidate of [`make_coons_patch_tangent_to_sides`] is measured against,
/// read once from the unrefined patch: per side (left, bottom, right, top), `None` for a
/// side with no UV curve or surface, else a frame at each common station
/// ([`coons_common_stations`]). The side point and normal do not depend on the
/// candidate (refinement and the projection of the side rows leave the sides in
/// place), so each station's side normal is the same vector for every candidate.
pub struct CoonsSideFrames {
    /// Each side's frames, in station order.
    pub sides: [Option<Vec<CoonsSideFrame>>; 4],
}

/// The station `s` of side `ii` as a point of the parameter domain `su` x `sv`.
pub fn coons_station_uv(ii: usize, s: f64, su: &Extent1d, sv: &Extent1d) -> Point2 {
    match ii {
        LEFT => Point2::new(su.min(), s),
        BOT => Point2::new(s, sv.min()),
        RIGHT => Point2::new(su.max(), s),
        _ => Point2::new(s, sv.max()),
    }
}

/// The evaluation flags [`coons_side_angle`] and [`coons_side_frames`] read a station
/// with: the side of each knot that lies inside the domain, and the derivatives as
/// computed, without `Evaluate1stDerivatives`'s repair of a short one (a stand-in from
/// the second derivatives, which no rounding bound covers).
pub fn coons_station_flags(uv: Point2, su: &Extent1d, sv: &Extent1d) -> EvaluateFlags {
    let side = |below_max: bool| if below_max { Side::Left } else { Side::Right };
    EvaluateFlags {
        u_side: side(uv.x < su.max()),
        v_side: side(uv.y < sv.max()),
        only_upper_half: true,
        non_zero_tangents: false,
    }
}

/// The fork's `sm_CoonsSideAngle`: the angles (radians) between a Coons patch's normal
/// and the normals of the surfaces along its sides. Sides are ordered left (u min),
/// bottom (v min), right (u max), top (v max); a side with no surface is skipped, and
/// so is a station where the patch has no normal (a degenerate side's point).
///
/// Not the fork, which returns the largest angle at its own `4 * spans + 1` stations:
/// the result is every station's angle with its rounding bound
/// ([`coons_station_error`]), at the common stations of `frames`, the same for every
/// candidate, against the side normals read once from the unrefined patch
/// ([`coons_side_frames`]). [`make_coons_patch_tangent_to_sides`] compares candidates
/// station by station. G1 is undefined where the normal is: a station is certified only
/// where its bound is below `PI / 2` (the angle lies in `[0, PI / 2]`, so a wider bound
/// encloses nothing); elsewhere, and where there is no frame, it is `None`.
pub fn coons_side_angle(
    patch: &BSplineSurface,
    frames: &CoonsSideFrames,
    mut log: Option<&mut Vec<CoonsStationLog>>,
) -> Result<SideAngle> {
    let mut per_side: [Option<Vec<StationAngle>>; 4] = [None, None, None, None];
    // the derivative bound holds for the B-spline basis of a non-rational patch
    let nurb = patch
        .gw_nurb()
        .filter(|_| !patch.is_rational() && patch.form() != BSplineSurfaceForm::Polynomial);
    let domain = patch.natural_uv_domain();
    let su = Extent1d::from_min_max(domain.min.x, domain.max.x);
    let sv = Extent1d::from_min_max(domain.min.y, domain.max.y);
    for (ii, (slot, side_frames)) in per_side.iter_mut().zip(&frames.sides).enumerate() {
        let Some(side_frames) = side_frames else {
            continue;
        };
        let mut angles = Vec::new();
        for &(s, frame) in side_frames {
            let uv = coons_station_uv(ii, s, &su, &sv);
            // next to a collapsed corner the station is then skipped or left out
            let d = patch.evaluate(uv, 1, 1, coons_station_flags(uv, &su, &sv))?;
            let deriv = |i: usize, j: usize| -> Result<Vec3> {
                d.get(i).and_then(|row| row.get(j)).copied().ok_or_else(|| {
                    SolidError::b_spline(
                        OP_CORNER,
                        BSplineFailure::Defect {
                            why: SHORT_SURFACE_EVALUATION,
                        },
                    )
                })
            };
            let (du, dv) = (deriv(1, 0)?, deriv(0, 1)?);
            let deriv_err = nurb.and_then(|n| coons_derivative_errors(n, uv));
            let mut normal = du.cross(dv);
            let scale = du.length() * dv.length();
            // No normal where the derivatives are (near) parallel, measured against their
            // own size; where there is one it is made unit by its own length (the fork's
            // tangency-labs/smlib@701da4b): `unitize`'s absolute floor, 1e-12, refused the
            // normal of a station near a collapsing side of a patch 0.01 across.
            let normal_length = normal.length();
            let frame =
                frame.filter(|_| scale >= EFF_ZERO_SQ && normal_length > EFF_ZERO_SQRT * scale);
            let Some((side_point, side_normal)) = frame else {
                if let Some(log) = log.as_deref_mut() {
                    log.push(CoonsStationLog {
                        side: ii,
                        s,
                        uv,
                        du,
                        dv,
                        derivative_errors: deriv_err,
                        neighbour: None,
                        angle: None,
                        err: PI,
                    });
                }
                angles.push(None);
                continue;
            };
            normal /= normal_length;
            let cos = normal.dot(side_normal).abs();
            let angle = acos(if cos < 1.0 { cos } else { 1.0 });
            let err = match deriv_err {
                Some(e) => coons_station_error(du, dv, e, side_normal, cos, angle),
                None => PI,
            };
            let err = if err >= PI { PI } else { err };
            if let Some(log) = log.as_deref_mut() {
                log.push(CoonsStationLog {
                    side: ii,
                    s,
                    uv,
                    du,
                    dv,
                    derivative_errors: deriv_err,
                    neighbour: Some((side_point, side_normal)),
                    angle: Some(angle),
                    err,
                });
            }
            // G1 is undefined where the patch normal is: a station whose angle is not
            // certified (no derivative bound, or a bound of `PI / 2` or more, as where the
            // cross product is within its rounding of zero next to a collapsed corner) is
            // left out, neither a tie nor a win
            angles.push(certified_station(angle, err));
        }
        *slot = Some(angles);
    }
    Ok(SideAngle { sides: per_side })
}

/// The fork's `sm_RefineToSpans`: knots inserted in `param`'s direction until no span
/// is longer than `1 / spans` of the domain (the surface's shape is unchanged).
pub fn refine_to_spans(surface: &mut BSplineSurface, param: SurfParamType, spans: usize) -> Result<()> {
    const OP: &str = OP_CORNER;
    let (knots, _) = surface.knots(param, None)?;
    if knots.len() < 2 {
        return Err(SolidError::b_spline(OP, BSplineFailure::PatchWithoutSpan));
    }
    let new_knots = refinement_new_knots(&knots, spans);
    if !new_knots.is_empty() {
        surface.insert_knots(param, &new_knots)?;
    }
    Ok(())
}

/// The knots [`refine_to_spans`] inserts into `knots` (ascending): each span longer
/// than `1 / spans` of the whole cut into equal pieces no longer than that.
fn refinement_new_knots(knots: &[f64], spans: usize) -> Vec<f64> {
    let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else {
        return Vec::new();
    };
    let max_span = (last - first) / spans as f64;
    let mut new_knots = Vec::new();
    for pair in knots.windows(2) {
        let [lo, hi] = pair else {
            continue;
        };
        let length = hi - lo;
        let pieces = (length / max_span - 1.0e-9).ceil() as usize;
        for kk in 1..pieces {
            new_knots.push(lo + length * kk as f64 / pieces as f64);
        }
    }
    new_knots
}

/// The knot vector [`refine_to_spans`] leaves: `knots` with the
/// [`refinement_new_knots`] merged in (the stations only need its distinct values).
pub fn refinement_knots(knots: &[f64], spans: usize) -> Vec<f64> {
    let mut all = knots.to_vec();
    all.extend(refinement_new_knots(knots, spans));
    all.retain(|t| t.is_finite());
    all.sort_by(f64::total_cmp);
    all
}

/// The most times [`face_sided_patch`] halves a candidate's first knot span toward a
/// corner between a face side and a blend side ([`grade_corner_spans`]). With the blend
/// side's twist at that corner the blend side's extra angle sits in that span, so each
/// halving confines it to half the side length; three take a 64-span patch's corner span
/// to 1/512 of the side.
pub const MAX_CORNER_GRADE: u32 = 3;

/// Not the fork's (WR-613): the most piece bounds one side's certification
/// ([`coons_side_within`]) computes: 128 per starting piece ([`WITHIN_PIECES`]). A side
/// whose normals turn with its neighbour's is bounded in long pieces by the along-seam
/// bound (fact 4 of [`crate::query::seam_bound`]); the budget is for sides that only close
/// in short pieces, such as near a collapsed corner. Past it the side is not certified, so
/// the candidate is refused and the shipped patch kept: the budget bounds the work, never
/// what is accepted.
///
/// [`WITHIN_PIECES`]: crate::query::seam_bound::WITHIN_PIECES
pub const CERTIFY_PIECES: usize = 2048;

/// Not the fork's (WR-613): the bound a candidate corner patch is held to on every side
/// ([`face_sided_patch`]): `target` (the angle the seam check calls tangent), or less where
/// the patch that ships otherwise is proved better than that on all its sides: the largest
/// of its proved lower bounds (`bar_lower`) over the sides with a surface. That patch's
/// largest angle along its sides is at least that bound, so a candidate proved within it
/// on every side has no larger largest angle (the error is not moved from one side to
/// another past what ships). `None` where the bound is not positive (nothing proved of
/// that patch, or a NaN).
/// `surfaced[i]`: side `i` has a surface.
pub fn seam_limit(target: f64, bar_lower: &[Option<f64>; 4], surfaced: [bool; 4]) -> Option<f64> {
    let mut most = 0.0_f64;
    for (lower, on) in bar_lower.iter().zip(surfaced) {
        if let (Some(lower), true) = (*lower, on) {
            most = most.max(lower);
        }
    }
    let limit = target.min(most);
    (limit > 0.0).then_some(limit)
}

/// A side's seam reading in [`coons_side_seams`]: no surface on that side, or the reading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SideSeam {
    /// The side has no surface: nothing to meet.
    Free,
    /// [`seam_normal_angle`](crate::query::continuity::seam_normal_angle) along the side;
    /// `None` where it reads nothing (too few stations, or an angle not finite).
    Read(Option<f64>),
}

/// Not the fork's (WR-613): whether `cand` reads every side with a surface at or below
/// `limit` ([`coons_side_seams`]). A reading is the angle at a station, so a reading above
/// `limit` (or none, or a NaN) refuses `cand` without trying a proof: no upper bound of
/// the largest angle could then be at most `limit`.
pub fn read_within(cand: &[SideSeam; 4], limit: f64) -> bool {
    cand.iter().all(|c| match c {
        SideSeam::Free => true,
        SideSeam::Read(Some(c)) => *c <= limit,
        SideSeam::Read(None) => false,
    })
}

/// Not the fork's (WR-613): knots inserted in `surface` that halve its first knot span
/// toward each corner between a face side and a blend side, `grade` times, in the
/// direction the blend side runs (the first span at that end becomes `1 / 2^grade` of
/// what it was). Sides are left, bottom, right, top; `face_sides` has bit `i` for side
/// `i`. The surface's shape is unchanged.
pub fn grade_corner_spans(surface: &mut BSplineSurface, face_sides: u32, grade: u32) -> Result<()> {
    if grade == 0 {
        return Ok(());
    }
    let on_face = |side: usize| face_sides & (1 << side) != 0;
    // the knots halving the first span at one end of a direction, `grade` times
    let halvings = |param: SurfParamType, at_min: bool| -> Result<Vec<f64>> {
        let (knots, _) = surface.knots(param, None)?;
        let ends = if at_min {
            knots.first().zip(knots.get(1))
        } else {
            knots
                .last()
                .zip(knots.len().checked_sub(2).and_then(|i| knots.get(i)))
        };
        let Some((&end, &next)) = ends else {
            return Err(SolidError::b_spline(
                OP_CORNER,
                BSplineFailure::PatchWithoutSpan,
            ));
        };
        let mut out = Vec::new();
        let mut piece = next - end;
        for _ in 0..grade {
            piece *= 0.5;
            out.push(end + piece);
        }
        Ok(out)
    };
    let (mut in_u, mut in_v) = (Vec::new(), Vec::new());
    // each corner: (its side at constant u, its side at constant v)
    for (side_u, side_v) in [(LEFT, BOT), (RIGHT, BOT), (RIGHT, TOP), (LEFT, TOP)] {
        match (on_face(side_u), on_face(side_v)) {
            // the blend side runs along u: halve the u span at the face side's end
            (true, false) => in_u.extend(halvings(SurfParamType::U, side_u == LEFT)?),
            // the blend side runs along v: halve the v span at the face side's end
            (false, true) => in_v.extend(halvings(SurfParamType::V, side_v == BOT)?),
            _ => {}
        }
    }
    for (param, mut knots) in [(SurfParamType::U, in_u), (SurfParamType::V, in_v)] {
        knots.sort_by(f64::total_cmp);
        knots.dedup();
        if !knots.is_empty() {
            surface.insert_knots(param, &knots)?;
        }
    }
    Ok(())
}
