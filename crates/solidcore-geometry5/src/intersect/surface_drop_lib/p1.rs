// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p1::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p1::*;

use crate::curve::hermite_curve::HermiteCurve;
use crate::error::intersect::IntersectFailure;
use crate::error::{native_failure, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_point_distance;
use crate::geom::point_set::PointContainment;
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::{are_same, are_same_to_tol};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::{
    max2, rad_to_deg, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, ControlPointForm};
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::knots::Side;
use crate::nurbs::math::NOZ;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFail, DropCurveFailArgs, DropOutcome, UNSURE,
};

/// `SM_SUCCESS` (`SmMessages.h`).
pub(crate) use crate::error::SM_SUCCESS;

/// `SM_ERR_OUTSIDE_OF_DOMAIN` (`SmMessages.h`): `CheckSeamJump` cannot snap a seam
/// jump within tolerance.
pub(crate) use crate::error::SM_ERR_OUTSIDE_OF_DOMAIN;

/// A curve point dropped to a surface point, with everything `DropCurve` learns
/// about it (`SmDropPt`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DropPt {
    /// `m_dT`: the curve parameter of the dropped point.
    pub t: f64,
    /// `m_bGoodDrop`: the curve point lies within tolerance of the surface normal line
    /// at the drop point.
    pub good_drop: Option<bool>,
    /// `m_CrvPD`: the curve point and its first and second derivatives at `t`.
    pub crv_pd: [Vec3; 3],
    /// `m_UVPD`: the surface drop point and its first derivative.
    pub uv_pd: [Point2; 2],
    /// `m_3dPD`: the surface point and first derivative at `uv_pd[0]`.
    pub pd_3d: [Point3; 2],
    /// `m_SrfNormal`: the unit surface normal at the drop point.
    pub srf_normal: Vec3,
    /// `m_bFromLeftU`: evaluate from the left on a u boundary.
    pub from_left_u: Option<bool>,
    /// `m_bFromLeftV`: evaluate from the left on a v boundary.
    pub from_left_v: Option<bool>,
    /// `m_dDropToSurf`: distance from the curve point to the surface drop point.
    pub drop_to_surf: f64,
    /// `m_dApproxDev`: distance from the curve point to the surface normal line.
    pub approx_dev: f64,
    /// `m_dNormalToCrvAngDeg`: angle between the curve tangent and the surface
    /// normal (should be 90).
    pub normal_to_crv_ang_deg: f64,
    /// `m_dSrfToCrvAngDeg`: angle between the dropped tangent and the surface image
    /// of the UV tangent (should be 0).
    pub srf_to_crv_ang_deg: f64,
    /// `m_dSrfToCrvSpeedRatio`: their speed ratio (should be 1).
    pub srf_to_crv_speed_ratio: f64,
    /// `m_bOnBoundary`: the drop point is on the domain boundary.
    pub on_boundary: Option<bool>,
    /// `m_bOnSeam`: that boundary is a seam.
    pub on_seam: Option<bool>,
    /// `m_bOnPole`: that boundary is a pole.
    pub on_pole: Option<bool>,
    /// `m_bDegenCurve`: the dropped curve is degenerate (a point).
    pub degen_curve: Option<bool>,
    /// `m_bLeavingDomain`: the drop curve leaves the domain here.
    pub leaving_domain: Option<bool>,
    /// `m_bEnteringDomain`: the drop curve enters the domain here.
    pub entering_domain: Option<bool>,
    /// `m_eDropDerivRtn`: the status of the derivative drop ([`BIG_ULONG`] unset).
    pub drop_deriv_rtn: i32,
    /// Not upstream: whether the drop point is on a `u = knot` line and on a `v = knot`
    /// line across which the surface is smooth and only `C0` in its parameters
    /// (`surface_drop_lib::knot_lines`), set by [`DropPt::set_properties`].
    pub on_knot_line: [bool; 2],
}

impl DropPt {
    /// A drop point at `t`, everything else unset (`SmDropPt(dT, bDegenCurve)`).
    #[must_use]
    pub fn new(t: f64, degen_curve: Option<bool>) -> Self {
        let mut s = Self {
            t: UNDEF_DOUBLE,
            good_drop: None,
            crv_pd: [Vec3::UNDEF; 3],
            uv_pd: [Point2::UNDEF; 2],
            pd_3d: [Point3::UNDEF; 2],
            srf_normal: Vec3::UNDEF,
            from_left_u: None,
            from_left_v: None,
            drop_to_surf: UNDEF_DOUBLE,
            approx_dev: UNDEF_DOUBLE,
            normal_to_crv_ang_deg: UNDEF_DOUBLE,
            srf_to_crv_ang_deg: UNDEF_DOUBLE,
            srf_to_crv_speed_ratio: UNDEF_DOUBLE,
            on_boundary: None,
            on_seam: None,
            on_pole: None,
            degen_curve: None,
            leaving_domain: None,
            entering_domain: None,
            drop_deriv_rtn: BIG_ULONG,
            on_knot_line: [false; 2],
        };
        s.set_uninitialized();
        s.t = t;
        s.degen_curve = degen_curve;
        s
    }

    /// Copies every member of `other` (`operator=`; the same as `*self = *other`).
    pub fn assign(&mut self, other: &Self) {
        *self = *other;
    }

    /// Resets every member to unset (`SetUninitialized`).
    pub fn set_uninitialized(&mut self) {
        self.t = UNDEF_DOUBLE;
        self.good_drop = None;
        self.crv_pd[0].set_uninitialized();
        self.crv_pd[1].set_uninitialized();
        self.crv_pd[2].set_uninitialized();
        self.uv_pd[0].set_uninitialized();
        self.uv_pd[1].set_uninitialized();
        self.pd_3d[0].set_uninitialized();
        self.pd_3d[1].set_uninitialized();
        self.srf_normal.set_uninitialized();
        self.from_left_u = None;
        self.from_left_v = None;
        self.drop_to_surf = UNDEF_DOUBLE;
        self.approx_dev = UNDEF_DOUBLE;
        self.normal_to_crv_ang_deg = UNDEF_DOUBLE;
        self.srf_to_crv_ang_deg = UNDEF_DOUBLE;
        self.srf_to_crv_speed_ratio = UNDEF_DOUBLE;
        self.on_boundary = None;
        self.on_seam = None;
        self.on_pole = None;
        self.degen_curve = None;
        self.leaving_domain = None;
        self.entering_domain = None;
        self.drop_deriv_rtn = BIG_ULONG;
        self.on_knot_line = [false; 2];
    }

    /// True when the curve tangent drops to the surface within 3 degrees and without
    /// a large speed change (15 degrees and a factor 4 at a pole; any `on_pole` but
    /// `Some(false)` counts as a pole, as upstream's `bOnPole == FALSE` test)
    /// (`IsGoodTangentDrop`).
    #[must_use]
    pub fn is_good_tangent_drop(&self, on_pole: Option<bool>) -> bool {
        if on_pole == Some(false) {
            self.srf_to_crv_ang_deg < 3.0
                && self.srf_to_crv_speed_ratio < 2.0
                && self.srf_to_crv_speed_ratio > 0.5
        } else {
            self.srf_to_crv_ang_deg < 15.0
                && self.srf_to_crv_speed_ratio < 4.0
                && self.srf_to_crv_speed_ratio > 0.25
        }
    }

    /// When this drop point and `end` both lie on the same domain boundary (within
    /// `uv_tol_x` / `uv_tol_y`) and the step runs mostly along it, zeroes the UV
    /// tangent component across that boundary in both (`FixBoundaryTangents`).
    /// Within the tolerance band but off the boundary, a point whose tangent runs
    /// mostly across it keeps that tangent: zeroing it would fold the span into a
    /// cusp. Returns whether anything changed (`rbFixBTChange`). `approx_tol_3d`
    /// is not used.
    pub fn fix_boundary_tangents(
        &mut self,
        uv_domain: &Extent2d,
        end: &mut Self,
        uv_tol_x: f64,
        uv_tol_y: f64,
        _approx_tol_3d: f64,
    ) -> bool {
        let mut changed = false;
        let start = self;
        let u_step = (end.uv_pd[0].x - start.uv_pd[0].x).abs();
        let v_step = (end.uv_pd[0].y - start.uv_pd[0].y).abs();
        let min = uv_domain.min();
        let max = uv_domain.max();

        // The tangent across a boundary may be dropped when both points touch it, or
        // are within tolerance and their tangents run mostly along it.
        let across_u = |s: &Self, e: &Self, edge: f64, tol: f64| {
            let on = |d: &Self| d.uv_pd[0].x == edge;
            let near = |d: &Self| {
                are_same_to_tol(d.uv_pd[0].x, edge, tol)
                    && d.uv_pd[1].x.abs() <= RUNS_ALONG * d.uv_pd[1].y.abs()
            };
            (on(s) || near(s)) && (on(e) || near(e))
        };
        let across_v = |s: &Self, e: &Self, edge: f64, tol: f64| {
            let on = |d: &Self| d.uv_pd[0].y == edge;
            let near = |d: &Self| {
                are_same_to_tol(d.uv_pd[0].y, edge, tol)
                    && d.uv_pd[1].y.abs() <= RUNS_ALONG * d.uv_pd[1].x.abs()
            };
            (on(s) || near(s)) && (on(e) || near(e))
        };

        // A span whose four Hermite control coordinates stay inside the domain and cross the
        // boundary band strictly monotonically (an oblique arrival or departure) is not an
        // isoline: zeroing its cross-boundary tangents turns it into an S-curve with endpoint
        // radius of curvature `along^2 / (6 * across)`. Keep the traced tangents whenever
        // `across` exceeds 1% of the boundary UV tolerance and flattening would induce a
        // curvature radius below `1e-4` of the along-axis domain extent (Test #13's cusp scale).
        // Apply that radius estimate only when `along` exceeds the parameter zero for its axis.
        // Test #13 measures the radius on the surface: there it is `L_along^2 / L_across` times
        // the (u, v) one and the cusp scale `L_along` times (`L` a parameter's speed), so where
        // the surface is faster across the boundary than along it the (u, v) estimate
        // overstates the radius by `L_across / L_along`. The UV tolerances give that ratio
        // (`approx_tol_3d / (L + 1)` each): on a strongly uneven surface (that ratio at least
        // `UNEVEN_SURFACE_RATIO`) the cusp scale is widened by `tol_along / tol_across`;
        // elsewhere the (u, v) estimate stands.
        let h = end.t - start.t;
        let would_cusp_monotone_crossing =
            |c0: f64,
             d0: f64,
             c3: f64,
             d3: f64,
             lo: f64,
             hi: f64,
             tol: f64,
             tol_along: f64,
             along: f64,
             along_dom: f64| {
                if !(h.is_finite() && h > 0.0 && along_dom.is_finite() && along_dom > 0.0) {
                    return false;
                }
                let c1 = c0 + d0 * h / 3.0;
                let c2 = c3 - d3 * h / 3.0;
                let inside = |c: f64| c.is_finite() && lo <= c && c <= hi;
                let monotone = (c0 < c1 && c1 < c2 && c2 < c3) || (c0 > c1 && c1 > c2 && c2 > c3);
                if !(monotone && inside(c0) && inside(c1) && inside(c2) && inside(c3)) {
                    return false;
                }
                let across = (c3 - c0).abs();
                let along_zero = EFF_ZERO_PARAM * (1.0 + along_dom);
                let widen = super::boundary_moves::uneven_widening(tol_along, tol).unwrap_or(1.0);
                along > along_zero
                    && across > 1e-2 * tol
                    && along * along < 6.0 * across * (along_dom * 1e-4 * widen)
            };
        let mono_u = would_cusp_monotone_crossing(
            start.uv_pd[0].x,
            start.uv_pd[1].x,
            end.uv_pd[0].x,
            end.uv_pd[1].x,
            min.x,
            max.x,
            uv_tol_x,
            uv_tol_y,
            v_step,
            max.y - min.y,
        );
        let mono_v = would_cusp_monotone_crossing(
            start.uv_pd[0].y,
            start.uv_pd[1].y,
            end.uv_pd[0].y,
            end.uv_pd[1].y,
            min.y,
            max.y,
            uv_tol_y,
            uv_tol_x,
            u_step,
            max.x - min.x,
        );

        // SpanStart and SpanEnd DropUVPts on UMin bdry - moving in V dir
        if !mono_u && across_u(start, end, min.x, uv_tol_x) && v_step > u_step {
            start.uv_pd[1].x = 0.0;
            end.uv_pd[1].x = 0.0;
            changed = true;
        }

        // SpanStart and SpanEnd DropUVPts on UMax bdry - moving in V dir
        if !mono_u && across_u(start, end, max.x, uv_tol_x) && v_step > u_step {
            start.uv_pd[1].x = 0.0;
            end.uv_pd[1].x = 0.0;
            changed = true;
        }

        // SpanStart and SpanEnd DropUVPts on VMin bdry - moving in U dir
        if !mono_v && across_v(start, end, min.y, uv_tol_y) && u_step > v_step {
            start.uv_pd[1].y = 0.0;
            end.uv_pd[1].y = 0.0;
            changed = true;
        }

        // SpanStart and SpanEnd DropUVPts on VMax bdry - moving in U dir
        if !mono_v && across_v(start, end, max.y, uv_tol_y) && u_step > v_step {
            start.uv_pd[1].y = 0.0;
            end.uv_pd[1].y = 0.0;
            changed = true;
        }

        changed
    }

    /// Not upstream (#22816): the tangent fix-up of a span on a surface whose traced UV
    /// jets are kept (`p2::BoundaryPolicy::Preserve`, #17016), made before the span is
    /// tested so that the span stored is the span tested.
    ///
    /// A span end on a boundary line of `uv_domain` (a drop clamped onto the boundary, the
    /// foot of a curve running along the face's edge) whose UV tangent runs along that line
    /// but puts the span's inner control point on its side (`p1 + d1 h / 3` or
    /// `p4 - d2 h / 3`, `h = end.t - start.t`) outside the domain has that tangent's
    /// component across the line zeroed. On a cubic that starts on the line the inner
    /// control point is outside exactly when the span leaves the domain there, so a kept
    /// tangent cannot be proved inside; zeroed, the span starts along the line. A tangent
    /// whose control point stays inside and an oblique crossing (more across the line than
    /// along it, see `RUNS_ALONG`) are left as traced.
    ///
    /// An end off the line but within the drop's UV tolerance of it (`uv_tol_x` across a
    /// line of constant u, `uv_tol_y` across one of constant v: the trace of a curve along
    /// the face's edge comes out up to about 1e-11 off it, by an amount that depends on the
    /// platform's arithmetic) whose tangent runs along it and puts the inner control point
    /// outside by no more than that tolerance has the tangent's component across the line
    /// shortened until the control point is on it. That moves the control point onto the
    /// line, by at most the tolerance, and the span by at most 4/9 of that; the span is
    /// then tested as stored. An end farther from the line, or a control point farther
    /// outside, is left as traced.
    ///
    /// An end is on the line when it lies within the rounding of the domain's coordinates,
    /// [`BOUNDARY_ROUNDING_ULPS`] units in the last place of the axis' largest bound: the
    /// point solves that find the ends clamp them onto the bound, or converge there within
    /// that rounding, by an amount that depends on the platform's arithmetic (one ulp inside
    /// on one, a few outside on another). An end outside the line by that much is put on it,
    /// the clamp the drop applies to a span's ends where it does not keep them
    /// ([`super::p2::add_to_curve`]); the domain proof itself stays exact. Returns whether
    /// an end or a tangent changed.
    pub fn keep_boundary_tangents_inside(
        &mut self,
        uv_domain: &Extent2d,
        end: &mut Self,
        uv_tol_x: f64,
        uv_tol_y: f64,
    ) -> bool {
        let h = end.t - self.t;
        if h.is_nan() || h <= 0.0 {
            return false;
        }
        let min = uv_domain.min();
        let max = uv_domain.max();
        // `sign` 1 for the start (`p1 + d h / 3`), -1 for the end (`p4 - d h / 3`)
        let fix = |p: &mut Self, sign: f64| {
            let [uv, d] = p.uv_pd;
            let along_v = d.x.abs() <= RUNS_ALONG * d.y.abs();
            let along_u = d.y.abs() <= RUNS_ALONG * d.x.abs();
            let step = sign * h;
            let (u, du, cu) = settle_on_bound(uv.x, d.x, [min.x, max.x], step, along_v, uv_tol_x);
            let (v, dv, cv) = settle_on_bound(uv.y, d.y, [min.y, max.y], step, along_u, uv_tol_y);
            p.uv_pd = [Point2::new(u, v), Vec2::new(du, dv)];
            cu || cv
        };
        let changed = fix(self, 1.0);
        fix(end, -1.0) || changed
    }
}
