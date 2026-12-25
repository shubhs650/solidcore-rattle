// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface_n_lib::p2` has in this crate, besides all that the crates below have under this name.


use crate::curve::hermite_curve::HermiteCurve;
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

/// `SM_ZONE_TOL_3D`.
pub const ZONE_TOL_3D: f64 = 1.0e-5;
const OP_TRIM: &str = "nurbs::b_spline_surface_n_lib::p2::BSplineSurface::trim_with_domain";
const OP_EVAL: &str = "nurbs::b_spline_surface_n_lib::p2::BSplineSurface::evaluate";

// ---- types ----------------------------------------------------------------------------

/// Orientation of a boundary curve relative to the curve order (`SmOrientType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum OrientType {
    /// `SM_OT_UNKNOWN` (0).
    #[default]
    Unknown,
    /// `SM_OT_SAME` (1): parametrised in the direction of the curve order.
    Same,
    /// `SM_OT_OPPOSITE` (2): parametrised against it.
    Opposite,
}

/// Options of [`BSplineSurface::trim_with_domain_with`]. `Default` is upstream's
/// `TrimWithDomain`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TrimOptions {
    /// Not upstream (tangency-labs/solidcore#472): a trim boundary at most
    /// `SM_EFF_ZERO_PARAM` inside a knot is snapped onto the knot instead of being
    /// moved `10 * SM_EFF_ZERO_SQRT * (1 + |t|)` away from it, which leaves a sliver
    /// span. Off by default (upstream).
    pub snap_roundoff_to_knots: bool,
}

/// The flags of [`BSplineSurface::evaluate`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct EvaluateFlags {
    /// Span picked at a u knot (`bUFromLeft`: `TRUE` is [`Side::Left`], the span
    /// starting at the knot).
    pub u_side: Side,
    /// Span picked at a v knot (`bVFromLeft`).
    pub v_side: Side,
    /// Compute only `D[i][j]` with `i + j <= highest_u_deriv` (`bOnlyUpperHalf`; the
    /// two orders must then be equal).
    pub only_upper_half: bool,
    /// Replace zero first derivatives by short, properly directed vectors
    /// (`bNonZeroTangents`, upstream default `TRUE`).
    pub non_zero_tangents: bool,
}

impl Default for EvaluateFlags {
    /// From the left in both directions, full matrix, non-zero tangents.
    fn default() -> Self {
        Self {
            u_side: Side::Left,
            v_side: Side::Left,
            only_upper_half: false,
            non_zero_tangents: true,
        }
    }
}

/// Why a surface evaluation that comes back short is the kernel's fault: `evaluate` returns
/// one row per u order and one entry per v order asked for.
pub const SHORT_SURFACE_EVALUATION: &str = "the surface evaluation returned fewer derivatives than \
     the orders it was asked for, and it returns one per order asked";

fn surface_derivative_limit(point: Vec3) -> f64 {
    crate::surface::surface::p2::derivative_limit(point)
}

impl BSplineSurface {

    // ---- TrimWithDomain -------------------------------------------------------------

    /// Trims the surface to `trim_domain` (`TrimWithDomain`): the domain is snapped
    /// to knots (or moved away from them) so that no span shorter than about
    /// `10 * SM_EFF_ZERO_SQRT` is created, never shrunk into the requested domain,
    /// and the patch over it is extracted (`N_SrfExtractPatch`) and becomes the NURB.
    /// `trim_domain` receives the snapped domain.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `trim_domain` is not inside the natural domain or the extraction
    /// fails; `InvalidInput` when the snapped u boundaries are too close;
    /// `SM_ERR_NULL_POINTER` without NURB (once a trim is needed).
    pub fn trim_with_domain(&mut self, trim_domain: &mut Extent2d) -> Result<()> {
        self.trim_with_domain_with(trim_domain, TrimOptions::default())
    }

    /// [`BSplineSurface::trim_with_domain`] with [`TrimOptions`]; the default options
    /// are upstream's `TrimWithDomain`.
    ///
    /// # Errors
    ///
    /// Those of [`BSplineSurface::trim_with_domain`].
    pub fn trim_with_domain_with(
        &mut self,
        trim_domain: &mut Extent2d,
        options: TrimOptions,
    ) -> Result<()> {
        const OP: &str = OP_TRIM;
        let snap = options.snap_roundoff_to_knots;
        // get current natural boundary
        let natural_domain = self.natural_uv_domain();

        // check input - trim domain not contained within natural domain
        if !trim_domain.is_contained_by(&natural_domain, EFF_ZERO_PARAM) {
            return Err(SolidError::b_spline(OP, BSplineFailure::TrimDomainOutside));
        }

        // no work - natural domain is same size as trim domain
        if natural_domain.is_contained_by(trim_domain, EFF_ZERO_PARAM) {
            return Ok(());
        }

        // get trim domain corner points
        let mut ul = trim_domain.min().x;
        let mut ur = trim_domain.max().x;
        let mut vl = trim_domain.min().y;
        let mut vr = trim_domain.max().y;

        // Not upstream (#472): the requested domain as sm_CheckTrimBoundaries sees it,
        // with any boundary snapped onto a knot by `snap_roundoff_to_knots`.
        let (mut req_ul, mut req_ur, mut req_vl, mut req_vr) = (ul, ur, vl, vr);

        // don't build too small spans in u direction.
        {
            // scale tolerances to domain size
            let tol_min = EFF_ZERO_SQRT * (1.0 + ul.abs());
            let tol_max = EFF_ZERO_SQRT * (1.0 + ur.abs());

            let mut idx_min: Option<usize> = None;
            let mut idx_max: Option<usize> = None;

            // get current U knots
            let knots: Vec<f64> = self
                .knots(SurfParamType::U, None)
                .map(|k| k.0)
                .unwrap_or_default();
            let last = knots.len().saturating_sub(1);

            // for every U knot - looking to snap trim boundaries
            for (i, &knot) in knots.iter().enumerate() {
                // when lower trim boundary is close to knot
                if (knot - ul).abs() < tol_min {
                    // when trim boundary is slightly larger than knot - set trim
                    // boundary to knot (or, not upstream, a rounding error smaller)
                    if ul >= knot || i == 0 || (snap && knot - ul <= EFF_ZERO_PARAM) {
                        if snap && ul < knot {
                            req_ul = knot;
                        }
                        ul = knot;
                        idx_min = Some(i);
                    } else {
                        // Set UL to either the previous knot or slightly less than
                        // current knot
                        ul = knot - 10.0 * tol_min;
                        idx_min = Some(i);
                        let prev = at(&knots, i - 1, OP)?;
                        if ul < prev {
                            ul = prev;
                            idx_min = Some(i - 1);
                        }
                    }
                }

                // when upper trim boundary is close to knot
                if (knot - ur).abs() < tol_max {
                    if ur <= knot || i == last || (snap && ur - knot <= EFF_ZERO_PARAM) {
                        if snap && ur > knot {
                            req_ur = knot;
                        }
                        ur = knot;
                        idx_max = Some(i);
                    } else {
                        ur = knot + 10.0 * tol_max;
                        let next = at(&knots, i + 1, OP)?;
                        if ur > next {
                            ur = next;
                            idx_max = Some(i + 1);
                        }
                    }
                }
            }

            // Make sure we're not shrinking the input domain. [B306]
            (ul, ur) = super::p1::check_trim_boundaries(
                &knots,
                ul,
                idx_min,
                ur,
                idx_max,
                &Extent2d::from_bounds(req_ul, req_vl, req_ur, req_vr),
                SurfParamType::U,
            )?;

            // Reject degenerate U trim intervals using at least the knot-vector
            // minimum spacing (`EFF_ZERO_PARAM`, enforced by `from_gw_nurb`) and the
            // parameter-equality floor, rather than the wider knot-snapping tolerance,
            // so valid narrow spans at large parameter values are not refused while
            // spans narrower than `EFF_ZERO_PARAM` are not silently widened.
            let min_span = max2(EFF_ZERO_PARAM, EFF_ZERO * (2.0 + ul.abs() + ur.abs()));
            if !(ur - ul).is_finite() || ur - ul < min_span {
                // Error here because trim points are too close together
                return Err(SolidError::invalid_input(
                    OP,
                    "trim boundaries too close together",
                ));
            }
        }

        // don't build too small spans in V direction.
        {
            let tol_min = EFF_ZERO_SQRT * (1.0 + vl.abs());
            let tol_max = EFF_ZERO_SQRT * (1.0 + vr.abs());

            let mut idx_min: Option<usize> = None;
            let mut idx_max: Option<usize> = None;

            let knots: Vec<f64> = self
                .knots(SurfParamType::V, None)
                .map(|k| k.0)
                .unwrap_or_default();
            let last = knots.len().saturating_sub(1);
            for (i, &knot) in knots.iter().enumerate() {
                // snap lower V Trim boundaries as appropriate
                if (knot - vl).abs() < tol_min {
                    if vl >= knot || i == 0 || (snap && knot - vl <= EFF_ZERO_PARAM) {
                        if snap && vl < knot {
                            req_vl = knot;
                        }
                        vl = knot;
                        idx_min = Some(i);
                    } else {
                        vl = knot - 10.0 * tol_min;
                        idx_min = Some(i);
                        let prev = at(&knots, i - 1, OP)?;
                        if vl < prev {
                            vl = prev;
                            idx_min = Some(i - 1);
                        }
                    }
                }

                // snap upper V Trim Boundaries as appropriate
                if (knot - vr).abs() < tol_max {
                    if vr <= knot || i == last || (snap && vr - knot <= EFF_ZERO_PARAM) {
                        if snap && vr > knot {
                            req_vr = knot;
                        }
                        vr = knot;
                        idx_max = Some(i);
                    } else {
                        vr = knot + 10.0 * tol_max;
                        idx_max = Some(i);
                        let next = at(&knots, i + 1, OP)?;
                        if vr > next {
                            vr = next;
                            idx_max = Some(i + 1);
                        }
                    }
                }
            }

            // Make sure we're not shrinking the input domain. [B306]
            (vl, vr) = super::p1::check_trim_boundaries(
                &knots,
                vl,
                idx_min,
                vr,
                idx_max,
                &Extent2d::from_bounds(req_ul, req_vl, req_ur, req_vr),
                SurfParamType::V,
            )?;
        }

        // place snapped Trim Boundary values into input TrimDomain (status ignored)
        let _ = trim_domain.set_min_max(Point2::new(ul, vl), Point2::new(ur, vr));

        // local surface pointer
        let sur_p = self.nurb.as_ref().ok_or_else(|| {
            SolidError::b_spline_with_status(OP, BSplineFailure::NoNurbsForm, SM_ERR_NULL_POINTER)
        })?;

        // extract patch defined by trim boundaries from surP into sur1
        let sur1 = extract_patch(sur_p, Rectangle::new(ul, ur, vl, vr))
            .map_err(SolidError::nurbs_routine(OP))?;

        // build SMLib surface from NLib sur1 and swap the NURBs
        self.nurb = Self::from_gw_nurb(&sur1).nurb;
        Ok(())
    }

    // ---- Evaluate -------------------------------------------------------------------

    /// Not upstream (#29960): the domain [`BSplineSurface::evaluate`] clamps `uv` into, its
    /// natural domain; `None` where it evaluates `uv` as given (out-of-bounds evaluation
    /// enabled, or a surface in power-basis form). Past the domain the point and partials
    /// are those on its boundary, so a search that steps on them holds its iterate there.
    #[must_use]
    pub fn evaluation_domain(&self) -> Option<Extent2d> {
        (self.form != BSplineSurfaceForm::Polynomial && !self.is_out_of_bounds_enabled())
            .then(|| self.natural_uv_domain())
    }

    /// The point and partial derivatives at `uv` (`Evaluate`).
    ///
    /// Returns `D[i][j] = d^(i+j) S / du^i dv^j` for `i <= highest_u_deriv`,
    /// `j <= highest_v_deriv` ([`BSplineSurface::evaluate_simple`] semantics: `uv` is
    /// clamped to the natural domain unless out-of-bounds evaluation is enabled or the
    /// surface is in power-basis form). With `flags.non_zero_tangents` a first
    /// derivative shorter than `10 * SM_EFF_ZERO * (1 + max|P|)` is replaced: from the
    /// second derivatives (`Suv`, else `Suu` / `Svv`), or else by the direction of a
    /// good first derivative at a nearby point (stepping `1e-5 .. 0.1` towards the
    /// middle of the domain and diagonally), scaled to `1.1` times that limit.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for `only_upper_half` with different orders or an order above
    /// `NL_MAXDER` (4); `SM_ERR` without NURB, when NLib fails, or when no
    /// replacement for a zero first derivative is found.
    pub fn evaluate(
        &self,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        self.evaluate_impl(uv, highest_u_deriv, highest_v_deriv, flags, true, None)
    }

    /// Zero-allocation upper-triangular evaluation (`D[i][j]` for `i + j <= order`,
    /// `order <= 3`, `flags.only_upper_half == true`), bit-for-bit identical to
    /// [`BSplineSurface::evaluate`]. Falls back to [`BSplineSurface::evaluate_impl`] only
    /// for power-basis (`Polynomial`) form or rare zero-tangent pole repairs.
    pub fn evaluate_upper_into(
        &self,
        cr_uv: Point2,
        order: usize,
        flags: EvaluateFlags,
        out: &mut [[Vec3; 4]; 4],
    ) -> Result<()> {
        const OP: &str = OP_EVAL;
        if !flags.only_upper_half || order > 3 || self.form == BSplineSurfaceForm::Polynomial {
            let rows = self.evaluate_impl(cr_uv, order, order, flags, true, None)?;
            *out = [[Vec3::ZERO; 4]; 4];
            for (dst_row, src_row) in out.iter_mut().zip(&rows) {
                for (dst, &src) in dst_row.iter_mut().zip(src_row) {
                    *dst = src;
                }
            }
            return Ok(());
        }
        let s_uv = self
            .evaluation_domain()
            .map_or(cr_uv, |domain| domain.clamp_point(cr_uv));
        let sur = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::b_spline(OP, BSplineFailure::NoNurbsForm))?;
        sur.derivs_upper_into(s_uv.x, s_uv.y, flags.u_side, flags.v_side, order, out)
            .map_err(SolidError::nurbs_routine(OP))?;
        if !flags.non_zero_tangents || order == 0 {
            return Ok(());
        }
        let orig_pnt = out[0][0];
        let orig_du = out[1][0];
        let orig_dv = out[0][1];
        let deriv_lim = surface_derivative_limit(orig_pnt);
        if orig_du.length() >= deriv_lim && orig_dv.length() >= deriv_lim {
            return Ok(());
        }
        // Rare zero-tangent repair (pole / degenerate boundary): delegate to `evaluate_impl`.
        let rows = self.evaluate_impl(cr_uv, order, order, flags, true, None)?;
        *out = [[Vec3::ZERO; 4]; 4];
        for (dst_row, src_row) in out.iter_mut().zip(&rows) {
            for (dst, &src) in dst_row.iter_mut().zip(src_row) {
                *dst = src;
            }
        }
        Ok(())
    }

    /// Preserve the output written before zero-tangent correction reports failure.
    /// `SmSurfaceEval` accessors deliberately read that output after a failed eval.
    pub fn evaluate_with_partial_output(
        &self,
        uv: Point2,
        flags: EvaluateFlags,
    ) -> (Result<()>, Vec<Vec<Vec3>>) {
        let mut partial = Vec::new();
        match self.evaluate_impl(uv, 2, 2, flags, true, Some(&mut partial)) {
            Ok(values) => (Ok(()), values),
            Err(error) => (Err(error), partial),
        }
    }

    /// Stack-allocated fast path for [`BSplineSurface::evaluate`] at order `(1, 1)`
    /// (`only_upper_half = true`): returns `[P, Su, Sv]` without heap allocation on the
    /// common non-polynomial, non-degenerate-tangent path.
    pub fn evaluate_1st_into(
        &self,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        non_zero_tangents: bool,
        out: &mut [Vec3; 3],
    ) -> Result<()> {
        const OP: &str = OP_EVAL;
        let flags = EvaluateFlags {
            u_side,
            v_side,
            only_upper_half: true,
            non_zero_tangents,
        };
        if self.form == BSplineSurfaceForm::Polynomial {
            let m = self.evaluate(uv, 1, 1, flags)?;
            let at = |i: usize, j: usize| {
                m.get(i).and_then(|r| r.get(j)).copied().ok_or_else(|| {
                    SolidError::b_spline(
                        OP,
                        BSplineFailure::Defect {
                            why: SHORT_SURFACE_EVALUATION,
                        },
                    )
                })
            };
            *out = [at(0, 0)?, at(1, 0)?, at(0, 1)?];
            return Ok(());
        }
        let s_uv = self
            .evaluation_domain()
            .map_or(uv, |domain| domain.clamp_point(uv));
        let sur = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::b_spline(OP, BSplineFailure::NoNurbsForm))?;
        let mut sd = [[Vec3::ZERO; 2]; 2];
        sur.first_derivs_into(s_uv.x, s_uv.y, u_side, v_side, true, &mut sd)
            .map_err(SolidError::nurbs_routine(OP))?;
        let [[p, sv], [su, _]] = sd;
        if non_zero_tangents {
            let deriv_lim = surface_derivative_limit(p);
            if su.length() < deriv_lim || sv.length() < deriv_lim {
                let m = self.evaluate(uv, 1, 1, flags)?;
                let at = |i: usize, j: usize| {
                    m.get(i).and_then(|r| r.get(j)).copied().ok_or_else(|| {
                        SolidError::b_spline(
                            OP,
                            BSplineFailure::Defect {
                                why: SHORT_SURFACE_EVALUATION,
                            },
                        )
                    })
                };
                *out = [at(0, 0)?, at(1, 0)?, at(0, 1)?];
                return Ok(());
            }
        }
        *out = [p, su, sv];
        Ok(())
    }

    /// Stack-allocated fast path for [`BSplineSurface::evaluate`] at order `(2, 2)`
    /// (`only_upper_half = true`): writes the upper half into `out` without heap
    /// allocation on the common non-polynomial, non-degenerate-tangent path.
    pub fn evaluate_2nd_into(
        &self,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        non_zero_tangents: bool,
        out: &mut [[Vec3; 3]; 3],
    ) -> Result<()> {
        const OP: &str = OP_EVAL;
        let flags = EvaluateFlags {
            u_side,
            v_side,
            only_upper_half: true,
            non_zero_tangents,
        };
        let copy_from = |m: &[Vec<Vec3>], out: &mut [[Vec3; 3]; 3]| -> Result<()> {
            for (i, row) in out.iter_mut().enumerate() {
                for (j, slot) in row.iter_mut().enumerate() {
                    if i + j <= 2 {
                        *slot = m.get(i).and_then(|r| r.get(j)).copied().ok_or_else(|| {
                            SolidError::b_spline(
                                OP,
                                BSplineFailure::Defect {
                                    why: SHORT_SURFACE_EVALUATION,
                                },
                            )
                        })?;
                    } else {
                        *slot = Vec3::ZERO;
                    }
                }
            }
            Ok(())
        };
        if self.form == BSplineSurfaceForm::Polynomial {
            let m = self.evaluate(uv, 2, 2, flags)?;
            return copy_from(&m, out);
        }
        let s_uv = self
            .evaluation_domain()
            .map_or(uv, |domain| domain.clamp_point(uv));
        let sur = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::b_spline(OP, BSplineFailure::NoNurbsForm))?;
        sur.second_derivs_into(s_uv.x, s_uv.y, u_side, v_side, true, out)
            .map_err(SolidError::nurbs_routine(OP))?;
        if non_zero_tangents {
            let [[p, sv, _], [su, _, _], [_, _, _]] = *out;
            let deriv_lim = surface_derivative_limit(p);
            if su.length() < deriv_lim || sv.length() < deriv_lim {
                let m = self.evaluate(uv, 2, 2, flags)?;
                return copy_from(&m, out);
            }
        }
        Ok(())
    }

    /// `Evaluate` for a caller that ignores its status (as `SmSurface::IsPeriodic`
    /// does): the derivative array as upstream leaves it in `aDerivatives`, also when
    /// the zero-tangent repair fails after the NLib evaluation wrote it (the raw or
    /// partly repaired derivatives); `None` when the call fails before writing it (bad
    /// orders, no NURB), leaving the caller's array as it was.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when NLib fails: upstream's array then holds whatever NLib wrote
    /// before failing, which the port does not reproduce.
    pub fn evaluate_ignoring_status(
        &self,
        uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
    ) -> Result<Option<Vec<Vec<Vec3>>>> {
        // the checks `Evaluate` fails on before anything is written
        if (flags.only_upper_half && highest_u_deriv != highest_v_deriv)
            || highest_u_deriv > MAX_DERIVATIVE
            || highest_v_deriv > MAX_DERIVATIVE
            || self.nurb.is_none()
        {
            return Ok(None);
        }
        let mut written = Vec::new();
        match self.evaluate_impl(
            uv,
            highest_u_deriv,
            highest_v_deriv,
            flags,
            true,
            Some(&mut written),
        ) {
            Ok(d) => Ok(Some(d)),
            Err(_) if !written.is_empty() => Ok(Some(written)),
            Err(e) => Err(e),
        }
    }

    /// `Evaluate` with its internal `bDoZeroSampling` argument.
    fn evaluate_impl(
        &self,
        cr_uv: Point2,
        highest_u_deriv: usize,
        highest_v_deriv: usize,
        flags: EvaluateFlags,
        do_zero_sampling: bool,
        failed_output: Option<&mut Vec<Vec<Vec3>>>,
    ) -> Result<Vec<Vec<Vec3>>> {
        const OP: &str = OP_EVAL;
        let EvaluateFlags {
            u_side,
            v_side,
            only_upper_half,
            non_zero_tangents,
        } = flags;

        // check input - bOnlyUpperHalf can be TRUE only if deriv requests are equal.
        if only_upper_half && highest_u_deriv != highest_v_deriv {
            return Err(SolidError::invalid_input(
                OP,
                "only upper half with different orders",
            ));
        }
        if highest_u_deriv > MAX_DERIVATIVE || highest_v_deriv > MAX_DERIVATIVE {
            return Err(SolidError::invalid_input(
                OP,
                "derivative order above NL_MAXDER",
            ));
        }

        // When appropriate, clamp input parameters to surface domain
        let natural_uv_domain = self.natural_uv_domain();
        let s_uv = self
            .evaluation_domain()
            .map_or(cr_uv, |domain| domain.clamp_point(cr_uv));

        // Setup for NLib call
        let (uflg, vflg) = (u_side, v_side);

        let sur = self
            .nurb
            .as_ref()
            .ok_or_else(|| SolidError::b_spline(OP, BSplineFailure::NoNurbsForm))?;
        let mut d = if self.form == BSplineSurfaceForm::Polynomial {
            srf_power_basis_eval_derivs(
                &sur.cpts(),
                sur.p(),
                sur.q(),
                s_uv.x,
                s_uv.y,
                only_upper_half,
                highest_u_deriv,
                highest_v_deriv,
            )
        } else {
            sur.derivs(
                s_uv.x,
                s_uv.y,
                uflg,
                vflg,
                only_upper_half,
                highest_u_deriv,
                highest_v_deriv,
            )
        }
        .map_err(SolidError::nurbs_routine(OP))?;

        // The zero-tangent repair below works on the matrix NLib wrote; upstream's
        // caller array keeps it (raw or partly repaired) whatever the repair's status,
        // including a failed recursive re-evaluation.
        let status = (|| -> Result<()> {
            let d = &mut d;
            // If we don't have to check for zero first derivatives, we're done.
            if !non_zero_tangents {
                return Ok(());
            }
            if highest_u_deriv < 1 && highest_v_deriv < 1 {
                return Ok(());
            }

            // flat index `k` of the upstream array: D[k / (nv + 1)][k % (nv + 1)]
            let nv1 = highest_v_deriv + 1;
            let at = |d: &[Vec<Vec3>], k: usize| -> Result<Vec3> {
                d.get(k / nv1)
                    .and_then(|row| row.get(k % nv1))
                    .copied()
                    .ok_or_else(|| {
                        SolidError::b_spline(
                            OP,
                            BSplineFailure::Defect {
                                why: SHORT_SURFACE_EVALUATION,
                            },
                        )
                    })
            };
            let set = |d: &mut [Vec<Vec3>], k: usize, v: Vec3| -> Result<()> {
                let slot = d
                    .get_mut(k / nv1)
                    .and_then(|row| row.get_mut(k % nv1))
                    .ok_or_else(|| {
                        SolidError::b_spline(
                            OP,
                            BSplineFailure::Defect {
                                why: SHORT_SURFACE_EVALUATION,
                            },
                        )
                    })?;
                *slot = v;
                Ok(())
            };

            // position and tangents
            let orig_pnt = at(d, 0)?;
            let orig_du = if highest_u_deriv >= 1 {
                at(d, nv1)?
            } else {
                at(d, 1)?
            };
            let orig_dv = if highest_v_deriv >= 1 {
                at(d, 1)?
            } else {
                at(d, nv1)?
            };

            // tangent sizes
            let orig_du_len = orig_du.length();
            let orig_dv_len = orig_dv.length();

            let deriv_lim = surface_derivative_limit(orig_pnt);

            // test
            let zero_du = orig_du_len < deriv_lim;
            let zero_dv = orig_dv_len < deriv_lim;

            // no work - no zero tangents to fix
            if !zero_du && !zero_dv {
                return Ok(());
            }

            // when not enough derivatives were asked for - recurse to this function
            if highest_u_deriv < 2 || highest_v_deriv < 2 {
                let re = self.evaluate_impl(
                    cr_uv,
                    2,
                    2,
                    EvaluateFlags {
                        u_side,
                        v_side,
                        only_upper_half: true,
                        non_zero_tangents: true,
                    },
                    true,
                    None,
                )?;
                let re_at = |i: usize, j: usize| -> Result<Vec3> {
                    re.get(i)
                        .and_then(|row| row.get(j))
                        .copied()
                        .ok_or_else(|| {
                            SolidError::b_spline(
                                OP,
                                BSplineFailure::Defect {
                                    why: SHORT_SURFACE_EVALUATION,
                                },
                            )
                        })
                };

                // save the kluged tangent values (aReDer[3] = Su, aReDer[1] = Sv)
                if highest_u_deriv >= 1 {
                    set(d, nv1, re_at(1, 0)?)?;
                }
                if highest_v_deriv >= 1 {
                    set(d, 1, re_at(0, 1)?)?;
                }
                return Ok(());
            }

            // Ok, now we have at least two derivatives.
            let lnv = highest_v_deriv;
            let mut su = at(d, lnv + 1)?;
            let mut sv = at(d, 1)?;
            let ok = super::p1::check_zero_surface_derivs(
                s_uv,
                &natural_uv_domain,
                &mut su,
                &mut sv,
                at(d, 2 * lnv + 2)?,
                at(d, lnv + 2)?,
                at(d, 2)?,
                deriv_lim,
            );
            set(d, lnv + 1, su)?;
            set(d, 1, sv)?;

            // all done?
            if ok {
                return Ok(());
            }

            // Try finding a nonZeroTangent value with a more brute-force method: step
            // towards the center of the domain.
            let step_dir_u = if s_uv.x > natural_uv_domain.u_interval().mid() {
                -1.0
            } else {
                1.0
            };
            let step_dir_v = if s_uv.y > natural_uv_domain.v_interval().mid() {
                -1.0
            } else {
                1.0
            };

            let mut step = ZONE_TOL_3D / 10.0; // works well in practice.

            // for larger and larger step off distances
            while do_zero_sampling && step < 0.1 {
                // increase the step off distance
                step *= 10.0;

                // for this step size: try 5 directions; last 4 are diagonals.
                // Make the first step go in the most likely direction: direction of good
                // deriv, towards center of surface.
                let first = if orig_du_len < orig_dv_len {
                    // step in v
                    Point2::new(s_uv.x, s_uv.y + step_dir_v * step)
                } else {
                    // step in u
                    Point2::new(s_uv.x + step_dir_u * step, s_uv.y)
                };
                let test_uv = [
                    first,
                    Point2::new(s_uv.x + step, s_uv.y + step),
                    Point2::new(s_uv.x - step, s_uv.y - step),
                    Point2::new(s_uv.x - step, s_uv.y + step),
                    Point2::new(s_uv.x + step, s_uv.y - step),
                ];

                // for all 5 sample directions at this step size
                for t_uv in test_uv {
                    let t_uv = natural_uv_domain.clamp_point(t_uv);
                    // just take what's naturally there; one derivative is enough.
                    let Ok(re) = self.evaluate_impl(
                        t_uv,
                        1,
                        1,
                        EvaluateFlags {
                            u_side,
                            v_side,
                            only_upper_half: true,
                            non_zero_tangents: false,
                        },
                        false,
                        None,
                    ) else {
                        continue;
                    };
                    // aReDer[2] = Su, aReDer[1] = Sv
                    let mut re_su =
                        re.get(1).and_then(|r| r.first()).copied().ok_or_else(|| {
                            SolidError::b_spline(
                                OP,
                                BSplineFailure::Defect {
                                    why: SHORT_SURFACE_EVALUATION,
                                },
                            )
                        })?;
                    let mut re_sv =
                        re.first().and_then(|r| r.get(1)).copied().ok_or_else(|| {
                            SolidError::b_spline(
                                OP,
                                BSplineFailure::Defect {
                                    why: SHORT_SURFACE_EVALUATION,
                                },
                            )
                        })?;

                    // Save the nearby tangent values, if they're good enough.
                    if re_su.length() >= deriv_lim && re_sv.length() >= deriv_lim {
                        // Set magnitudes of degenerate derivatives to 1.1 * dDerivLim.
                        if zero_du {
                            re_su = re_su.unitize_or_z();
                            re_su *= 1.1 * deriv_lim;
                            set(d, highest_v_deriv + 1, re_su)?;
                        }
                        if zero_dv {
                            re_sv = re_sv.unitize_or_z();
                            re_sv *= 1.1 * deriv_lim;
                            set(d, 1, re_sv)?;
                        }

                        // all done
                        return Ok(());
                    }
                }
            }

            // If we make it to here we are unable to get both of the first derivatives to
            // a non-zero size.
            Err(SolidError::b_spline(OP, BSplineFailure::TangentsVanish))
        })();
        match status {
            Ok(()) => Ok(d),
            Err(e) => {
                // C++ has already written the matrix to the caller's array.
                if let Some(output) = failed_output {
                    *output = d;
                }
                Err(e)
            }
        }
    }
}
