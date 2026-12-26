// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::assert_valid` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::surface::assert_valid::*;
pub(crate) use ::solidcore_geometry5::surface::surface::assert_valid::*;

use crate::math::det;
use std::borrow::Cow;
use std::collections::BTreeSet;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::TANGENT_FIELD_TYPE;
use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind, CurvePropertyType};
use crate::error::nurbs::NurbsFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::a_object;
use crate::geom::assert_array::labels::{
    AXIS2_PLACEMENT_TYPE, B_SPLINE_SURFACE_TYPE, CONE_TYPE, CRV_ON_SURF_TYPE, CYLINDER_TYPE,
    FACE_TYPE, OFFSET_SURFACE_TYPE, PLANE_TYPE, SPHERE_TYPE, SRF_IN_VOLUME_TYPE, SURFACE_TYPE,
    SURF_OF_EXTRUSION_TYPE, SURF_OF_REVOLUTION_TYPE, TORUS_TYPE, TORUS_WITH_SPINDLE_APEX,
};
use crate::geom::assert_array::{
    assert_label_list, AssertArray, AssertReport, AssertReportLabel, ObjectKey, ReportSpec,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::{line_point_distance, plane_point_distance};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{OperandObject, SolutionType};
use crate::geom::tol::approx_tol3d;
use crate::geom::tol::approx_tol_3d;
use crate::geom::tol::are_same;
use crate::geom::tol::are_same_to_tol;
use crate::geom::tol::is_zero;
use crate::geom::tol::is_zero_to_tol;
use crate::geom::tol::tol3d;
use crate::geom::tol::xsect_tol_3d_from_zones;
use crate::geom::tol::zone_tol_3d;
use crate::geom::tol::zone_tol_3d_of_curve;
use crate::geom::tol::SmallTopoType;
use crate::geom::tol::ANG_TOL_DEG;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector3d::asin as sm_asin;
use crate::kernel::Kernel;
use crate::math::{
    max2, min2, rad_to_deg, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_RAD,
    EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::ControlPointNet;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::{KnotVector, Side};
use crate::nurbs::math::{gamma, UNIT};
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surf_of_extrusion::{CurveOrientType, SurfOfExtrusion};
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::torus::Torus;

use crate::topology::brep_cache::CacheObject;

use super::p1::SurfaceSolveContext;
use super::p2::{CURVE_BOUNDED_SURFACE_TYPE, MAX_GEOMETRY_NESTING};
use super::{Surface, SurfaceKind};

/// The report state of one `AssertValid` run: the list (`pAList`), the surface's
/// identity, the level and the surface's class name (`GetClassString()`).
pub struct Reporter<'a> {
    pub list: Option<&'a mut AssertArray>,
    pub key: ObjectKey,
    pub level: u8,
    pub class_string: &'static str,
    /// The face-aware cache context of a face's surface and the handle naming the
    /// surface in it (see the module docs, **Face context**); `None` for a surface
    /// without face.
    pub face: Option<FaceSolve<'a>>,
}

/// The caller's face-aware cache context and the handle of the checked surface in it.
pub type FaceSolve<'a> = (
    &'a mut (dyn SurfaceSolveContext<CacheObject> + 'a),
    CacheObject,
);

impl Reporter<'_> {
    /// Whether the base-class call runs (`eTestLevel != SM_LEVEL_GIVEN`).
    pub fn bases(&self) -> bool {
        self.level != LEVEL_GIVEN
    }

    /// `SM_ASSERT_OBJ_VALUE_REPORT` / `SM_ASSERT_OBJ_BOOLEAN_REPORT` (release build):
    /// a test at `test_level` is skipped (passes) when `level < test_level`; a failed
    /// one adds a report of check `test` of class `class` (owner type `owner_type`,
    /// owner string `owner_string`) with `tol` and `val`.
    #[allow(clippy::too_many_arguments)]
    fn report_as(
        &mut self,
        class: i64,
        owner_type: i64,
        owner_string: &'static str,
        test: u64,
        test_level: u8,
        passed: bool,
        tol: f64,
        val: f64,
    ) -> Result<bool> {
        let labels = assert_label_list(class, 0);
        self.report_from(
            labels,
            class,
            owner_type,
            owner_string,
            test,
            test_level,
            passed,
            tol,
            val,
        )
    }

    /// [`Reporter::report_as`] with check `test` labelled from `labels` (not upstream:
    /// an opt-in check reporting from its class's extended table,
    /// [`AssertReport::with_labels`]).
    #[allow(clippy::too_many_arguments)]
    pub fn report_from(
        &mut self,
        labels: &'static [AssertReportLabel],
        class: i64,
        owner_type: i64,
        owner_string: &'static str,
        test: u64,
        test_level: u8,
        passed: bool,
        tol: f64,
        val: f64,
    ) -> Result<bool> {
        if self.level < test_level || passed {
            if let Some(l) = self.list.as_deref_mut() {
                l.set_last_add(false);
            }
            return Ok(true);
        }
        if let Some(l) = self.list.as_deref_mut() {
            let spec = ReportSpec {
                reporter: Some(self.key),
                test_index: test,
                test_class: class,
                owner: Some(self.key),
                owner_type,
                owner_type_string: Some(owner_string),
                other: None,
                other_type: 0,
                other_type_string: Some("NULL"),
                tol3d: tol3d(tol),
                value: val,
                list_index: 0,
                message: None,
            };
            l.add_unique_delete_duplicate(AssertReport::with_labels(spec, labels)?);
        }
        Ok(false)
    }

    /// [`Reporter::report_as`] about the surface (`SM_ASSERT_VALUE_REPORT` /
    /// `SM_ASSERT_BOOLEAN_REPORT` in the method of class `class`).
    pub fn report(
        &mut self,
        class: i64,
        test: u64,
        test_level: u8,
        passed: bool,
        tol: f64,
        val: f64,
    ) -> Result<bool> {
        let s = self.class_string;
        self.report_as(class, class, s, test, test_level, passed, tol, val)
    }
}

/// `SM_ASSERT_BOOLEAN_REPORT(test, SM_LEVEL_0, passed)` of `SmCurveBoundedSurface`.
/// Upstream's label lookup gives the class [`DEFAULT`](crate::geom::assert_array::labels::DEFAULT),
/// one entry long: test 0 is labelled from it, as upstream; a later test, which upstream
/// reads past its end, takes its label from the class's own
/// `sAssertCurveBoundedSurface_list` (not upstream).
pub fn curve_bounded_report(r: &mut Reporter<'_>, test: u64, passed: bool) -> Result<bool> {
    let upstream = assert_label_list(CURVE_BOUNDED_SURFACE_TYPE, 0);
    if usize::try_from(test).is_ok_and(|t| t < upstream.len()) {
        return r.report(CURVE_BOUNDED_SURFACE_TYPE, test, 0, passed, UNDEF, UNDEF);
    }
    let class_string = r.class_string;
    r.report_from(
        crate::geom::assert_array::labels::CURVE_BOUNDED_SURFACE,
        CURVE_BOUNDED_SURFACE_TYPE,
        CURVE_BOUNDED_SURFACE_TYPE,
        class_string,
        test,
        0,
        passed,
        UNDEF,
        UNDEF,
    )
}

/// `SmTol::GetApproxTol3d(pSurface)`: half the zone tolerance of the surface's face,
/// else of the system.
pub fn surface_approx_tol(k: &Kernel, s: &Surface) -> Result<f64> {
    if let Some(zone) = s.face_zone_tol_3d()? {
        return Ok(approx_tol3d(k, 0.5 * zone));
    }
    Ok(approx_tol_3d(k, SmallTopoType::NormalSize))
}

// ---- SmBSplineSurface ---------------------------------------------------------------

/// The `SmBSplineSurface` part of a surface derived from it, as it is now (no NURB is
/// made); `None` for the other kinds.
pub fn b_spline_part(s: &Surface) -> Option<&BSplineSurface> {
    match s.kind() {
        SurfaceKind::BSpline(b) => Some(b),
        SurfaceKind::Plane(p) => Some(p.base()),
        SurfaceKind::Cone(c) => Some(c.rev().base()),
        SurfaceKind::Sphere(sp) => Some(sp.base().base()),
        SurfaceKind::Torus(t) => Some(t.base().base()),
        SurfaceKind::SurfOfRevolution(sr) => Some(sr.base()),
        SurfaceKind::SurfOfExtrusion(e) => Some(e.base()),
        // (the fork's SmProceduralBlend inherits SmBSplineSurface::AssertValid: its net)
        SurfaceKind::ProceduralBlend(pb) => Some(pb.net()),
        // (the fork's SmBallPatch inherits SmBSplineSurface::AssertValid: its net)
        SurfaceKind::BallPatch(bp) => Some(bp.net()),
        _ => None,
    }
}

/// `m_pNurb != NULL` of the `SmBSplineSurface` part, as it is now.
pub fn has_nurb(s: &Surface) -> bool {
    b_spline_part(s).is_some_and(|b| b.gw_nurb().is_some())
}

/// `SmBSplineSurface::HasInternalPole`: some interior knot line has a patch boundary
/// span whose control points all lie within `tol` (`<= 0`: `SM_ZONE_TOL_3D`) of one
/// reference point. Coincident active control points prove that the iso span
/// collapses; no singularity query away from the knot is needed. `false` without NURB.
///
/// At each interior knot it tests the rows whose basis functions are nonzero at the
/// knot, starting at the row through the knot, where upstream moves one row further for
/// each repeated copy of the knot (WR-505; tangency-labs/smlib#41). A knot repeated more
/// than degree + 1 times is skipped. At a full break (multiplicity degree + 1) it tests
/// both rows there, the left piece's end row and the right piece's start row: a span of
/// either whose points coincide is a pole, with no singularity check (#17028, WR-788).
///
/// # Errors
///
/// Those of the knot and control-net queries; [`SolidError::InvalidInput`]
/// where upstream's index arithmetic leaves the control net.
pub fn has_internal_pole(_k: &Kernel, _s: &Surface, b: &BSplineSurface, tol: f64) -> Result<bool> {
    // init return
    let mut rtn = false;

    // no work - no BSplineSurface representation
    if b.gw_nurb().is_none() {
        return Ok(false);
    }

    // locals
    let degree_u = count(b.degree(SurfParamType::U))?;
    let degree_v = count(b.degree(SurfParamType::V))?;
    let (unique_u, mults_u) = b.knots(SurfParamType::U, None)?;
    let (unique_v, mults_v) = b.knots(SurfParamType::V, None)?;
    let net = b.control_point_net()?;
    let pt = |i: i64, j: i64| net_point(&net.points, net.v_count, i, j);
    let mult = |m: &[usize], i: usize| -> Result<i64> {
        count(
            *m.get(i)
                .ok_or_else(|| invalid("missing knot multiplicity"))?,
        )
    };

    // pick tolerance
    let tolerance = if tol > 0.0 { tol } else { ZONE_TOL_3D };

    // first walk U Knot vector looking for poles in the V direction along the u = UMin patch boundary
    let mut knt_cnt_u = mult(&mults_u, 0)?;
    let mut ii = 1;
    while ii + 1 < unique_u.len() && !rtn {
        knt_cnt_u += mult(&mults_u, ii)?;

        // one additional basis function becomes zero for each multiplicity at sMults[ii]
        let row_cnt_u = degree_u - (mult(&mults_u, ii)? - 1);
        // Not upstream (WR-505): a knot repeated more than degree + 1 times leaves no row to
        // compare (the coincidence loop below would not run and the knot would be taken
        // for a pole untested), so it is skipped; test 1 reports its multiplicity. Upstream's
        // row index leaves the net there.
        if row_cnt_u < 0 {
            ii += 1;
            continue;
        }
        // Not upstream (WR-505; tangency-labs/smlib#41): the row through the knot, where
        // upstream's `kntCntU - rowCntU - 1` moves one row further for each repeated copy
        let cp_index_u = knt_cnt_u - 1 - degree_u;

        // Not upstream (#17028): at a full break (multiplicity degree + 1) the patch loop
        // below would compare nothing. The knot has two rows, the left piece's end row
        // `cp_index_u - 1` and the right piece's start row `cp_index_u`; a pole is a span
        // of either row whose degree_v + 1 points coincide (that piece's iso line at the
        // knot is then one point over the span)
        if row_cnt_u == 0 {
            for row in [cp_index_u - 1, cp_index_u] {
                let mut knt_cnt_v = 0;
                let mut jj = 0;
                while jj + 1 < unique_v.len() && !rtn {
                    knt_cnt_v += mult(&mults_v, jj)?;
                    let cp_index_v = (knt_cnt_v - 1) - degree_v;
                    let p = pt(row, cp_index_v)?;
                    let mut collapsed = true;
                    let mut ll = degree_v;
                    while ll > 0 && collapsed {
                        collapsed &= p.closer_than(tolerance, pt(row, cp_index_v + ll)?);
                        ll -= 1;
                    }
                    rtn |= collapsed;
                    jj += 1;
                }
            }
            ii += 1;
            continue;
        }

        // for every V direction knot span - seek patch arrays of coincident control points
        let mut knt_cnt_v = 0;
        let mut jj = 0;
        while jj + 1 < unique_v.len() && !rtn {
            knt_cnt_v += mult(&mults_v, jj)?;

            let cp_index_v = (knt_cnt_v - 1) - degree_v;

            let p = pt(cp_index_u, cp_index_v)?;

            let mut test = true;

            // for every UDir neighbor ControlPoint - check for coincidence
            // Not upstream (#17056 review): every row's first point (ll == 0) is compared
            // too, except the reference point itself; upstream stops at ll == 1 in each row,
            // so a row whose first point differs still passed
            let mut kk = row_cnt_u - 1;
            while kk >= 0 && test {
                let mut ll = degree_v;
                let last = i64::from(kk == 0);
                while ll >= last && test {
                    // check neighbor ControlPoint for Coincidence
                    let next = pt(cp_index_u + kk, cp_index_v + ll)?;
                    test &= p.closer_than(tolerance, next);
                    ll -= 1;
                }
                kk -= 1;
            }

            // remember when patch is degenerate
            rtn |= test;
            jj += 1;
        }
        ii += 1;
    }

    // second walk V Knot vector looking for poles in the U direction along the v = VMin patch boundary
    let mut knt_cnt_v = mult(&mults_v, 0)?;
    let mut ii = 1;
    while ii + 1 < unique_v.len() && !rtn {
        knt_cnt_v += mult(&mults_v, ii)?;

        let row_cnt_v = degree_v - (mult(&mults_v, ii)? - 1);
        // as the U walk: a knot repeated more than degree + 1 times is skipped (WR-505)
        if row_cnt_v < 0 {
            ii += 1;
            continue;
        }
        // as the U walk: the row through the knot (WR-505)
        let cp_index_v = knt_cnt_v - 1 - degree_v;

        // as the U walk (#17028): at a full break, a span of the left piece's end column or
        // the right piece's start column whose degree_u + 1 points coincide
        if row_cnt_v == 0 {
            for col in [cp_index_v - 1, cp_index_v] {
                let mut knt_cnt_u = 0;
                let mut jj = 0;
                while jj + 1 < unique_u.len() && !rtn {
                    knt_cnt_u += mult(&mults_u, jj)?;
                    let cp_index_u = (knt_cnt_u - 1) - degree_u;
                    let p = pt(cp_index_u, col)?;
                    let mut collapsed = true;
                    let mut ll = degree_u;
                    while ll > 0 && collapsed {
                        collapsed &= p.closer_than(tolerance, pt(cp_index_u + ll, col)?);
                        ll -= 1;
                    }
                    rtn |= collapsed;
                    jj += 1;
                }
            }
            ii += 1;
            continue;
        }

        // for every U direction knot span - seek patch arrays of coincident control points
        let mut knt_cnt_u = 0;
        let mut jj = 0;
        while jj + 1 < unique_u.len() && !rtn {
            knt_cnt_u += mult(&mults_u, jj)?;

            let cp_index_u = (knt_cnt_u - 1) - degree_u;

            let p = pt(cp_index_u, cp_index_v)?;

            let mut test = true;

            // for every VDir neighbor ControlPoint - check for coincidence
            // Not upstream (#17056 review): as the U walk, every column's first point too
            let mut kk = row_cnt_v - 1;
            while kk >= 0 && test {
                let mut ll = degree_u;
                let last = i64::from(kk == 0);
                while ll >= last && test {
                    // check neighbor ControlPoint for Coincidence
                    let next = pt(cp_index_u + ll, cp_index_v + kk)?;
                    test &= p.closer_than(tolerance, next);
                    ll -= 1;
                }
                kk -= 1;
            }

            // remember when patch is degenerate
            rtn |= test;
            jj += 1;
        }
        ii += 1;
    }

    // all done
    Ok(rtn)
}

/// `GetSTEPInterval` of a curve derived from `SmBSplineCurve`.
pub fn curve_step_interval(c: &Curve) -> Result<Extent1d> {
    crate::surface::surf_of_revolution::p1::gen_step_interval(c)
}

// ---- SmAxis2Placement ---------------------------------------------------------------

/// `SmAxis2Placement::AssertValid` (`SM_LEVEL_0`): orthogonal unit x and y axes,
/// reported about `key` into `list`.
///
/// # Errors
///
/// Those of [`AssertReport::new`].
pub fn axis2_placement_assert_valid(
    p: &Axis2Placement,
    list: Option<&mut AssertArray>,
    key: ObjectKey,
) -> Result<bool> {
    let mut r = Reporter {
        list,
        key,
        level: 0,
        class_string: "SmAxis2Placement",
        face: None,
    };
    placement_assert_valid(p, &mut r)
}

pub fn placement_assert_valid(p: &Axis2Placement, r: &mut Reporter<'_>) -> Result<bool> {
    const CLASS: i64 = AXIS2_PLACEMENT_TYPE;
    const NAME: &str = "SmAxis2Placement";
    let x = p.x_axis();
    let y = p.y_axis();
    let mut rtn = true;

    // m_vXAxis and m_vYAxis are orthogonal
    let d0 = x.dot(y).abs();
    rtn &= r.report_as(CLASS, CLASS, NAME, 0, 0, d0 < EFF_ZERO, EFF_ZERO, d0)?;

    // m_vXAxis is a unit vector
    let d1 = (x.dot(x) - 1.0).abs();
    rtn &= r.report_as(CLASS, CLASS, NAME, 1, 0, d1 < EFF_ZERO, EFF_ZERO, d1)?;

    // m_vYAxis is a unit vector (the value is not made absolute, as upstream)
    let d2 = y.dot(y) - 1.0;
    rtn &= r.report_as(CLASS, CLASS, NAME, 2, 0, d2.abs() < EFF_ZERO, EFF_ZERO, d2)?;

    Ok(rtn)
}

// ---- SmPlane ------------------------------------------------------------------------

pub fn plane_of(s: &Surface) -> Result<&Plane> {
    match s.kind() {
        SurfaceKind::Plane(p) => Ok(p),
        _ => Err(invalid("not a plane")),
    }
}

/// Certified O(1), zero-allocation validity proof for a clean `Plane` that already carries
/// its 2×2 clamped degree-(1,1) non-rational NURB (`p.base().gw_nurb().is_some()`).
///
/// Returns `Ok(true)` only when every test of `SmSurface::AssertValid`,
/// `SmBSplineSurface::AssertValid`, `SmAxis2Placement::AssertValid`, and
/// `SmPlane::AssertValid` is mathematically guaranteed to pass without mutation; otherwise
/// returns `Ok(false)` so the caller runs the full validator verbatim.
pub fn clean_plane_with_nurb_valid(k: &Kernel, s: &Surface, p: &Plane) -> Result<bool> {
    let Some(nurb) = p.base().gw_nurb() else {
        return Ok(false);
    };
    // SmSurface test 0: owner type
    let owner_ok = s.owner().is_none_or(|o| {
        matches!(
            o.type_code,
            FACE_TYPE
                | OFFSET_SURFACE_TYPE
                | CRV_ON_SURF_TYPE
                | TANGENT_FIELD_TYPE
                | SRF_IN_VOLUME_TYPE
        )
    });
    if !owner_ok {
        return Ok(false);
    }

    // SmAxis2Placement tests 0..=2: finite orthonormal x/y axes
    let pos = p.position();
    let origin = pos.origin();
    let x = pos.x_axis();
    let y = pos.y_axis();
    let finite_bounded = |v: Vec3| {
        v.x.is_finite()
            && v.y.is_finite()
            && v.z.is_finite()
            && v.x.abs() < 1.0e140
            && v.y.abs() < 1.0e140
            && v.z.abs() < 1.0e140
    };
    if !finite_bounded(origin) || !finite_bounded(x) || !finite_bounded(y) {
        return Ok(false);
    }
    if x.dot(y).abs() >= EFF_ZERO
        || (x.dot(x) - 1.0).abs() >= EFF_ZERO
        || (y.dot(y) - 1.0).abs() >= EFF_ZERO
    {
        return Ok(false);
    }

    // SmPlane tests 0, 1, 3, 4: positive finite analytic domain and UV scales
    let anal = p.step_uv_domain();
    let scale = p.uv_scale();
    let anal_u_len = anal.x_length();
    let anal_v_len = anal.y_length();
    if !(anal.u_min().is_finite()
        && anal.u_max().is_finite()
        && anal.v_min().is_finite()
        && anal.v_max().is_finite()
        && anal_u_len.is_finite()
        && anal_v_len.is_finite()
        && anal_u_len > EFF_ZERO
        && anal_v_len > EFF_ZERO
        && scale.x.is_finite()
        && scale.y.is_finite()
        && scale.x > EFF_ZERO
        && scale.y > EFF_ZERO)
    {
        return Ok(false);
    }

    // Single-span clamped degree-(1,1) 2×2 non-rational NURB ->
    //   * SmBSplineSurface test 0 (has NURB), test 1 (knot mult <= deg+1, no interior knots),
    //     test 2 (no interior knots -> no internal pole), test 3 (2×2 -> no interior row/col),
    //     test 5 (2×2 open net -> 1 step per line -> strictly monotone) all pass.
    //   * SmSurface test 4 (no interior knots -> C_inf >= G1) passes.
    if nurb.p() != 1 || nurb.q() != 1 || nurb.n() != 1 || nurb.m() != 1 {
        return Ok(false);
    }
    let u_knots = nurb.u_knots();
    let v_knots = nurb.v_knots();
    let (&[u0, u0b, u1a, u1], &[v0, v0b, v1a, v1]) = (u_knots, v_knots) else {
        return Ok(false);
    };
    if !(u0.is_finite()
        && u1.is_finite()
        && v0.is_finite()
        && v1.is_finite()
        && u0 == u0b
        && u1a == u1
        && u0 < u1
        && v0 == v0b
        && v1a == v1
        && v0 < v1)
    {
        return Ok(false);
    }

    // SmPlane test 2: natural NURB domain matches analytic domain within EFF_ZERO
    let natural = Extent2d::from_bounds(u0, v0, u1, v1);
    if !natural.are_equal(&anal, EFF_ZERO) {
        return Ok(false);
    }

    // All 4 control points: non-rational, finite, bounded, matching analytic corners within
    // scaled_zero (SmPlane test 5 checks (u0,v0) and (u1,v1); checking all 4 also certifies
    // exact rectangle geometry for SmSurface tests 1, 2, 3, 5, 6 and closure in test 5/6).
    let (Ok(c00), Ok(c01), Ok(c10), Ok(c11)) = (
        nurb.cpt(0, 0),
        nurb.cpt(0, 1),
        nurb.cpt(1, 0),
        nurb.cpt(1, 1),
    ) else {
        return Ok(false);
    };
    let mut max_coord = 0.0_f64;
    let corners = [
        (Point2::new(u0, v0), c00),
        (Point2::new(u0, v1), c01),
        (Point2::new(u1, v0), c10),
        (Point2::new(u1, v1), c11),
    ];
    for (uv, cp) in corners {
        if cp.w != crate::nurbs::math::NOW {
            return Ok(false);
        }
        let nurb_pt = Point3::new(cp.x, cp.y, cp.z);
        if !finite_bounded(nurb_pt) {
            return Ok(false);
        }
        let anal_pt = p.evaluate_point(uv);
        if !finite_bounded(anal_pt) {
            return Ok(false);
        }
        let scaled_zero = EFF_ZERO * (1.0 + anal_pt.max_dimension());
        if !anal_pt.closer_than(scaled_zero, nurb_pt) {
            return Ok(false);
        }
        max_coord = max_coord
            .max(nurb_pt.max_dimension())
            .max(anal_pt.max_dimension());
    }

    // Conservative tolerance floor covering SmSurface tests 1, 2, 3, 5, 6 and
    // SmBSplineSurface closure/degeneracy queries: every side must strictly exceed 100× it.
    let face_z = s.face_zone_tol_3d()?.unwrap_or(0.0);
    let a_tol = surface_approx_tol(k, s)?;
    let z_sys = zone_tol_3d(k, SmallTopoType::NormalSize);
    let x_tol = xsect_tol_3d_from_zones(k, z_sys, z_sys);
    if !(face_z.is_finite()
        && face_z >= 0.0
        && a_tol.is_finite()
        && z_sys.is_finite()
        && x_tol.is_finite())
    {
        return Ok(false);
    }
    let safe_tol = EFF_ZERO_DEG
        .max(ZONE_TOL_3D)
        .max(z_sys)
        .max(x_tol)
        .max(face_z)
        .max(a_tol);
    let min_side = 100.0 * (safe_tol + EFF_ZERO * (1.0 + max_coord));
    let u_len_3d = anal_u_len * scale.x;
    let v_len_3d = anal_v_len * scale.y;
    if !(u_len_3d.is_finite() && v_len_3d.is_finite() && u_len_3d > min_side && v_len_3d > min_side)
    {
        return Ok(false);
    }
    let p00 = Point3::new(c00.x, c00.y, c00.z);
    let p01 = Point3::new(c01.x, c01.y, c01.z);
    let p10 = Point3::new(c10.x, c10.y, c10.z);
    let p11 = Point3::new(c11.x, c11.y, c11.z);
    if p00.distance(p10) <= min_side
        || p01.distance(p11) <= min_side
        || p00.distance(p01) <= min_side
        || p10.distance(p11) <= min_side
    {
        return Ok(false);
    }
    Ok(true)
}

// ---- SmSurfOfRevolution and derived classes --------------------------------------------

/// The `SmSurfOfRevolution` part of a cone, cylinder, sphere, torus or surface of
/// revolution, as it is now.
pub fn rev_of(s: &Surface) -> Result<&SurfOfRevolution> {
    match s.kind() {
        SurfaceKind::Cone(c) => Ok(c.rev()),
        SurfaceKind::Sphere(sp) => Ok(sp.base()),
        SurfaceKind::Torus(t) => Ok(t.base()),
        SurfaceKind::SurfOfRevolution(sr) => Ok(sr),
        _ => Err(invalid("not a surface of revolution")),
    }
}

pub fn cone_of(s: &Surface) -> Result<&Cone> {
    match s.kind() {
        SurfaceKind::Cone(c) => Ok(c),
        _ => Err(invalid("not a cone")),
    }
}

pub fn sphere_of(s: &Surface) -> Result<&Sphere> {
    match s.kind() {
        SurfaceKind::Sphere(sp) => Ok(sp),
        _ => Err(invalid("not a sphere")),
    }
}

pub fn torus_of(s: &Surface) -> Result<&Torus> {
    match s.kind() {
        SurfaceKind::Torus(t) => Ok(t),
        _ => Err(invalid("not a torus")),
    }
}

/// `GetInsideOut` of a curve derived from `SmBSplineCurve` ([`Curve::inside_out_bit`]).
pub fn curve_inside_out(c: &Curve) -> bool {
    c.inside_out_bit()
}

/// `GetInsideOut` of the surface (cone, sphere and torus have the bit).
pub fn surface_inside_out(s: &Surface) -> bool {
    match s.kind() {
        SurfaceKind::Cone(c) => c.inside_out(),
        SurfaceKind::Sphere(sp) => sp.inside_out(),
        SurfaceKind::Torus(t) => t.inside_out(),
        _ => false,
    }
}

pub fn extrusion_of(s: &Surface) -> Result<&SurfOfExtrusion> {
    match s.kind() {
        SurfaceKind::SurfOfExtrusion(e) => Ok(e),
        _ => Err(invalid("not an SmSurfOfExtrusion")),
    }
}

/// The angle (degrees) by which the STEP angle `step_deg` of a circle or ellipse may come
/// back changed from its NURB parameter; `0` for every other generator, whose conversion goes
/// through no point. Not upstream.
///
/// The way back reads the angle from the NURB's point, whose coordinates are rounded at their
/// own size, however small the arc is. An error `e` of the point turns the angle by up to
/// `e / r` radians, `r` the smaller radius (`d theta = (x dy - y dx) / r^2`). `e` is the
/// coordinate-aware zero `SM_EFF_ZERO (1 + |p|)`, within which the conversion itself takes two
/// points for one ([`crate::curve::ellipse::PolarConversion::convert_to_nurbs_parameter`]).
pub fn arc_angle_rounding(gen: Option<&Curve>, step_deg: f64) -> f64 {
    let Some(CurveKind::Ellipse(arc)) = gen.map(Curve::kind) else {
        return 0.0;
    };
    let radius = min2(arc.radius_x.abs(), arc.radius_y.abs());
    if radius > 0.0 {
        EFF_ZERO * (1.0 + arc.step_point(step_deg).max_dimension()) / radius * 180.0 / PI
    } else {
        0.0
    }
}
