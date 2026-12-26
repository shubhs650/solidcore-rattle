// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p5::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p5::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p5::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p5::*;
pub(crate) use ::solidcore_geometry9::surface::surface::p5::*;
use crate::methods::*;

use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p2::evaluate_geometric as curve_evaluate_geometric;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::error::nurbs::BSplineFailure;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    GlobalSolver, PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd, TerminationReason};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    OwnDomains, ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, ZONE_TOL_3D};
use crate::geom::vector2d::Vec2;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;

use super::p1::{
    evaluate_1st_derivatives, make_surface_cache, FindPsNormalEnfo, SurfaceSolveContext,
};
use super::p2::{LsiGlobalSolver, SurfaceEval, B_SPLINE_SURFACE_TYPE};
use super::p4::is_point_on_normal;
use super::p4::NoObject;
use super::p7::{drop_result_verdict, load_guesses, DropVerdict, SpGlobalSolver};
use super::{Surface, SurfaceKind};

/// `cover->CoverCoincidentSurface(covered, tol, bSuccess, rdMaxDist, &covered_domain
/// [, &step_domain])`: whether `cover` covers `covered_domain` of `covered` and the
/// largest gap. `cover` is expanded on success. The owner face whose
/// `RemoveUVTrimCurves` the call runs upstream is appended to `trims`. With
/// `context` (the face solve context and `cover`'s handle in it) the cover's
/// `STEPInversion` solves see `cover`'s face
/// ([`Surface::cover_coincident_surface_deferring_trims_with_context`]).
#[allow(clippy::too_many_arguments)] // upstream's arguments plus the deferred trims
fn cover_coincident_surface<O: SolutionObject>(
    k: &Kernel,
    cover: &mut Surface,
    covered: &Surface,
    tol: f64,
    covered_domain: &Extent2d,
    want_step_domain: bool,
    trims: &mut Vec<ObjectRef>,
    context: Option<(&mut dyn SurfaceSolveContext<O>, Option<O>)>,
    across_wrapped_seams: bool,
) -> Result<CoverCoincident> {
    let r = match context {
        Some(context) => cover.cover_coincident_surface_deferring_trims_with_context(
            k,
            covered,
            tol,
            Some(covered_domain),
            context,
            across_wrapped_seams,
        )?,
        // (every caller passing `bAcrossWrappedSeams` FALSE has a context)
        None => {
            cover.cover_coincident_surface_deferring_trims(k, covered, tol, Some(covered_domain))?
        }
    };
    trims.extend(r.remove_uv_trim_curves_of);
    Ok(CoverCoincident {
        success: r.success,
        max_dist: r.max_dist,
        step_domain: if want_step_domain {
            r.covered_step_domain
        } else {
            None
        },
    })
}

/// The `Cover` lambda: `cover` covers the other surface; returns `bSuccess && eStat ==
/// SM_SUCCESS`. A failing `CoverCoincidentSurface` or conversion is no cover (a failing
/// `CoverCoincidentSurface` has already set `rdMaxDist` to `SM_BIG_DOUBLE`); only
/// [`SolidError::Unported`] propagates.
#[allow(clippy::too_many_arguments)] // the lambda's captures
fn try_cover<O: SolutionObject>(
    k: &Kernel,
    st: &mut CoverState,
    this: &mut Surface,
    other: &mut Surface,
    cover_is_other: bool,
    tol: f64,
    want_merged: bool,
    context: &mut Option<CoverSolveContext<'_, O>>,
) -> Result<bool> {
    // the covering surface's handle in the face solve context
    let cover_handle = usize::from(cover_is_other);
    let (cover, covered): (&mut Surface, &Surface) = if cover_is_other {
        (other, this)
    } else {
        (this, other)
    };
    let cover_domain = if cover_is_other {
        st.domain1
    } else {
        st.domain0
    };
    let covered_domain = if cover_is_other {
        st.domain0
    } else {
        st.domain1
    };

    if !want_merged {
        return match cover_coincident_surface(
            k,
            cover,
            covered,
            tol,
            &covered_domain,
            false,
            &mut st.trims,
            cover_context(context, cover_handle),
            st.across_wrapped_seams,
        ) {
            Ok(r) => {
                st.max_dist = r.max_dist;
                Ok(r.success)
            }
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => {
                st.max_dist = BIG_DOUBLE;
                Ok(false)
            }
        };
    }

    // STEP coordinates survive rebuilding an analytic surface's NURBS form. Save the
    // retained subset before coverage changes the surface, union it with the projected
    // subset, then map back using the final parameters.
    let this_step = match cover.convert_domain_from_nurbs_to_step(k, &cover_domain) {
        Ok(d) => d,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => return Ok(false),
    };
    let r = match cover_coincident_surface(
        k,
        cover,
        covered,
        tol,
        &covered_domain,
        true,
        &mut st.trims,
        cover_context(context, cover_handle),
        st.across_wrapped_seams,
    ) {
        Ok(r) => r,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        Err(_) => {
            st.max_dist = BIG_DOUBLE;
            return Ok(false);
        }
    };
    st.max_dist = r.max_dist;
    if !r.success {
        return Ok(false);
    }
    // (upstream's sOtherSTEPDomain is default constructed when none is written)
    let other_step = r.step_domain.unwrap_or_else(Extent2d::new);
    let merged_step = this_step.union(&other_step);
    match cover.convert_domain_from_step_to_nurbs(k, &merged_step) {
        Ok(d) => {
            st.merged = Some(d);
            Ok(true)
        }
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(false),
    }
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry10Part8: Sized {
    fn cover_other_coincident_surface_deferring_trims(
        &mut self,
        k: &Kernel,
        other: &mut Self,
        tol: f64,
        this_domain: Option<&Extent2d>,
        other_domain: Option<&Extent2d>,
        want_merged: bool,
    ) -> Result<CoverOtherCoincident>;
    #[allow(clippy::too_many_arguments)]
    fn cover_other_coincident_surface_deferring_trims_with_context<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        other: &mut Self,
        tol: f64,
        this_domain: Option<&Extent2d>,
        other_domain: Option<&Extent2d>,
        want_merged: bool,
        context: CoverSolveContext<'_, O>,
        across_wrapped_seams: bool,
    ) -> Result<CoverOtherCoincident>;
    #[allow(clippy::too_many_arguments)]
    fn cover_other_coincident_surface_in<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        other: &mut Self,
        tol: f64,
        this_domain: Option<&Extent2d>,
        other_domain: Option<&Extent2d>,
        want_merged: bool,
        context: Option<CoverSolveContext<'_, O>>,
        across_wrapped_seams: bool,
    ) -> Result<CoverOtherCoincident>;
}

impl SurfaceInGeometry10Part8 for Surface {
    /// Whether this surface or `other` covers the other within `tol` (`CoverOtherCoincidentSurface`):
    /// planes first, then bilinear surfaces, then B-splines, then anything, each trying to
    /// cover the other with `CoverCoincidentSurface` (a failing try goes on to the next
    /// candidate). `this_domain` and `other_domain` are subsets in NURBS parameters
    /// (`None`: the natural domains). With `want_merged` the union of both retained
    /// domains in the covering surface's final NURBS parameters is returned. The
    /// covering surface may have been expanded (`CoverCoincidentSurface` changes the
    /// surface it is called on when it succeeds).
    ///
    /// The faces whose UV trim curves the successful `CoverCoincidentSurface` calls
    /// delete upstream (`SmFace::RemoveUVTrimCurves` of a face-owned covering surface)
    /// are returned in [`CoverOtherCoincident::remove_uv_trim_curves_of`], in call
    /// order, and the caller, which holds the B-rep, runs
    /// `topology::face::p1::remove_uv_trim_curves` on each right after this call.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from `CoverCoincidentSurface` (the tolerance of an owned
    /// surface) and, when a merged domain is wanted, the STEP domain conversions.
    fn cover_other_coincident_surface_deferring_trims(
        &mut self,
        k: &Kernel,
        other: &mut Self,
        tol: f64,
        this_domain: Option<&Extent2d>,
        other_domain: Option<&Extent2d>,
        want_merged: bool,
    ) -> Result<CoverOtherCoincident> {
        self.cover_other_coincident_surface_in::<NoObject>(
            k,
            other,
            tol,
            this_domain,
            other_domain,
            want_merged,
            None,
            true,
        )
    }

    /// [`Surface::cover_other_coincident_surface_deferring_trims`] whose
    /// `CoverCoincidentSurface` calls run their `STEPInversion` solves under `context`,
    /// so a face-owned covering surface's drops are classified against its face's trims
    /// as upstream's `GlobalPointSolve` does through `GetFace()`.
    ///
    /// # Errors
    ///
    /// As [`Surface::cover_other_coincident_surface_deferring_trims`], with those of
    /// the context.
    ///
    /// `across_wrapped_seams` is the fork's `bAcrossWrappedSeams` (upstream default
    /// `TRUE`; tangency-labs/smlib@b518bbe), passed to each `CoverCoincidentSurface`.
    #[allow(clippy::too_many_arguments)] // upstream's arguments plus the context
    fn cover_other_coincident_surface_deferring_trims_with_context<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        other: &mut Self,
        tol: f64,
        this_domain: Option<&Extent2d>,
        other_domain: Option<&Extent2d>,
        want_merged: bool,
        context: CoverSolveContext<'_, O>,
        across_wrapped_seams: bool,
    ) -> Result<CoverOtherCoincident> {
        self.cover_other_coincident_surface_in(
            k,
            other,
            tol,
            this_domain,
            other_domain,
            want_merged,
            Some(context),
            across_wrapped_seams,
        )
    }

    #[allow(clippy::too_many_arguments)] // upstream's arguments plus the trim deferral
    fn cover_other_coincident_surface_in<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        other: &mut Self,
        tol: f64,
        this_domain: Option<&Extent2d>,
        other_domain: Option<&Extent2d>,
        want_merged: bool,
        mut context: Option<CoverSolveContext<'_, O>>,
        across_wrapped_seams: bool,
    ) -> Result<CoverOtherCoincident> {
        let mut st = CoverState {
            domain0: match this_domain {
                Some(d) => *d,
                None => self.natural_uv_domain_with_nurb(k)?,
            },
            domain1: match other_domain {
                Some(d) => *d,
                None => other.natural_uv_domain_with_nurb(k)?,
            },
            max_dist: BIG_DOUBLE,
            merged: None,
            trims: Vec::new(),
            across_wrapped_seams,
        };
        let done = |st: &mut CoverState, covering_is_other: bool| CoverOtherCoincident {
            covering_is_other: Some(covering_is_other),
            max_dist: st.max_dist,
            merged_domain: st.merged,
            remove_uv_trim_curves_of: core::mem::take(&mut st.trims),
        };

        // Not upstream (tangency-labs/solidcraft#23831): under `cover_spline_by_analytic`,
        // where only one of the two is analytic, only it covers (an extension of the other
        // is no surface of the part)
        let only = if k.caches.cover_spline_by_analytic.get() {
            match (self.is_analytic()?, other.is_analytic()?) {
                (true, false) => Some(false),
                (false, true) => Some(true),
                _ => None,
            }
        } else {
            None
        };
        let may = |covering_is_other: bool| only.is_none_or(|o| o == covering_is_other);
        let is_plane = |s: &Self| matches!(s.kind(), SurfaceKind::Plane(_));
        // SM_CAST_PTR(SmBSplineSurface, ..): every kind derived from it (a plane, tried
        // before, a cone, sphere, torus or surface of revolution or extrusion)
        let is_bspline = |s: &Self| s.is_kind_of(B_SPLINE_SURFACE_TYPE);
        let mut tried0 = false;
        let mut tried1 = false;

        // Favor SmPlanes:
        if is_plane(self) {
            tried0 = true;
            if may(false)
                && try_cover(
                    k,
                    &mut st,
                    self,
                    other,
                    false,
                    tol,
                    want_merged,
                    &mut context,
                )?
            {
                return Ok(done(&mut st, false));
            }
        }
        if is_plane(other) {
            tried1 = true;
            if may(true)
                && try_cover(
                    k,
                    &mut st,
                    self,
                    other,
                    true,
                    tol,
                    want_merged,
                    &mut context,
                )?
            {
                return Ok(done(&mut st, true));
            }
        }

        // Next look for bilinear.
        if !tried0 && self.is_bilinear(k) {
            tried0 = true;
            if may(false)
                && try_cover(
                    k,
                    &mut st,
                    self,
                    other,
                    false,
                    tol,
                    want_merged,
                    &mut context,
                )?
            {
                return Ok(done(&mut st, false));
            }
        }
        if !tried1 && other.is_bilinear(k) {
            tried1 = true;
            if may(true)
                && try_cover(
                    k,
                    &mut st,
                    self,
                    other,
                    true,
                    tol,
                    want_merged,
                    &mut context,
                )?
            {
                return Ok(done(&mut st, true));
            }
        }

        // Next, favor SmBSplineSurfaces.
        if !tried0 && is_bspline(self)? {
            tried0 = true;
            if may(false)
                && try_cover(
                    k,
                    &mut st,
                    self,
                    other,
                    false,
                    tol,
                    want_merged,
                    &mut context,
                )?
            {
                return Ok(done(&mut st, false));
            }
        }
        if !tried1 && is_bspline(other)? {
            tried1 = true;
            if may(true)
                && try_cover(
                    k,
                    &mut st,
                    self,
                    other,
                    true,
                    tol,
                    want_merged,
                    &mut context,
                )?
            {
                return Ok(done(&mut st, true));
            }
        }

        // No special cases.
        if !tried0 {
            tried0 = true;
            if may(false)
                && try_cover(
                    k,
                    &mut st,
                    self,
                    other,
                    false,
                    tol,
                    want_merged,
                    &mut context,
                )?
            {
                return Ok(done(&mut st, false));
            }
        }
        let _ = tried0;
        if !tried1 {
            tried1 = true;
            if may(true)
                && try_cover(
                    k,
                    &mut st,
                    self,
                    other,
                    true,
                    tol,
                    want_merged,
                    &mut context,
                )?
            {
                return Ok(done(&mut st, true));
            }
        }
        let _ = tried1;

        Ok(CoverOtherCoincident {
            covering_is_other: None,
            max_dist: st.max_dist,
            merged_domain: st.merged,
            remove_uv_trim_curves_of: core::mem::take(&mut st.trims),
        })
    }
}
