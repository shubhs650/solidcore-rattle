// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::plane::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::plane::p1::*;
pub(crate) use ::solidcore_geometry5::surface::plane::p1::*;
pub(crate) use ::solidcore_geometry6::surface::plane::p1::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::contact::NativeSupport;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::iso_curve::IsoCurve;
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, plane_point_distance,
};
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, scaled_zero, tol3d};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt;
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::kernel::Kernel;
use crate::math::{
    max2, min2, rad_to_deg, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQ, EFF_ZERO_SQRT,
    INFINITE_PARAMETER,
};
use crate::nurbs::b_spline_curve::{BSplineCurve, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType,
};
use crate::nurbs::knots::Side;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::surface::surface::p1::{self as surface_p1, SecondDerivatives};
use crate::surface::surface::p2::{Surface, SurfaceKind, PLANE_TYPE};
use crate::surface::surface::p4::FaceTest;
use crate::surface::surface_cache::p1::SurfaceCache;

/// Methods of [`Plane`] that need more than its own crate has.
pub trait PlaneInGeometry8: Sized {
    #[allow(clippy::too_many_arguments)]
    fn drop_curve_owned_by(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        surface: &Surface,
    ) -> Result<PlaneDropCurve>;
    #[allow(clippy::too_many_arguments)]
    fn drop_curve_owned_by_face_tested(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        surface: &Surface,
        classify: FaceTest<'_>,
    ) -> Result<PlaneDropCurve>;
    #[allow(clippy::too_many_arguments)]
    fn drop_curve_owned_by_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        surface: &Surface,
        context: Option<DropSolveContext<'_, O>>,
    ) -> Result<PlaneDropCurve>;
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn drop_curve_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        owner: Option<ObjectRef>,
        owner_zone_tol_3d: Option<f64>,
        context: Option<DropSolveContext<'_, O>>,
        face_test: Option<FaceTest<'_>>,
    ) -> Result<PlaneDropCurve>;
}

impl PlaneInGeometry8 for Plane {
    /// [`Plane::drop_curve`] of the plane held by `surface`: the general
    /// `SmSurface::DropCurve` runs on the plane with `surface`'s owner and the face
    /// tolerance its B-rep recorded on it ([`Surface::owner_zone_tol_3d`]), as upstream
    /// runs it on the same `SmPlane` object.
    ///
    /// # Errors
    ///
    /// As [`Plane::drop_curve`].
    #[allow(clippy::too_many_arguments)]
    fn drop_curve_owned_by(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        surface: &Surface,
    ) -> Result<PlaneDropCurve> {
        self.drop_curve_owned_by_with_context::<crate::surface::surface::p4::NoObject>(
            k,
            uv_domain,
            curve,
            interval,
            approx_tol,
            keep_all,
            creating_uv_trim_curve,
            surface,
            None,
        )
    }

    /// [`Plane::drop_curve_owned_by`] whose general fallback's start point drop tests
    /// the face's trim boundary with `classify`.
    ///
    /// # Errors
    ///
    /// As [`Plane::drop_curve`], and those of `classify`.
    #[allow(clippy::too_many_arguments)]
    fn drop_curve_owned_by_face_tested(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        surface: &Surface,
        classify: FaceTest<'_>,
    ) -> Result<PlaneDropCurve> {
        self.drop_curve_in::<crate::surface::surface::p4::NoObject>(
            k,
            uv_domain,
            curve,
            interval,
            approx_tol,
            keep_all,
            creating_uv_trim_curve,
            surface.owner(),
            surface.owner_zone_tol_3d(),
            None,
            Some(classify),
        )
    }

    /// [`Plane::drop_curve_owned_by`] whose general fallback solves under the caller's
    /// face context.
    ///
    /// # Errors
    ///
    /// As [`Plane::drop_curve`], and those of the context.
    #[allow(clippy::too_many_arguments)]
    fn drop_curve_owned_by_with_context<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        surface: &Surface,
        context: Option<DropSolveContext<'_, O>>,
    ) -> Result<PlaneDropCurve> {
        self.drop_curve_in(
            k,
            uv_domain,
            curve,
            interval,
            approx_tol,
            keep_all,
            creating_uv_trim_curve,
            surface.owner(),
            surface.owner_zone_tol_3d(),
            context,
            None,
        )
    }

    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    fn drop_curve_in<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        curve: &Curve,
        interval: &Extent1d,
        approx_tol: f64,
        keep_all: bool,
        creating_uv_trim_curve: bool,
        owner: Option<ObjectRef>,
        owner_zone_tol_3d: Option<f64>,
        context: Option<DropSolveContext<'_, O>>,
        face_test: Option<FaceTest<'_>>,
    ) -> Result<PlaneDropCurve> {
        // init output
        let mut out = PlaneDropCurve {
            max_drop_to_surf: 0.0,
            max_approx_dev: 0.0,
            uv_curves: Vec::new(),
        };

        // locals
        let is_line =
            matches!(curve.kind(), CurveKind::Line(_)) || curve.is_line(k, 5, EFF_ZERO)?.is_some();
        let mut ivl = *interval;

        // Check the fairly trivial case of projecting a line to a plane.
        if is_line {
            // get 3d line endPts
            let mut st_pnt_3d = curve.evaluate_point(k, ivl.min())?;
            let mut end_pnt_3d = curve.evaluate_point(k, ivl.max())?;

            // Get Line 2d endPt projections to infinite plane
            let mut st_pnt_2d = self.project_point_to_uv_domain(st_pnt_3d);
            let mut end_pnt_2d = self.project_point_to_uv_domain(end_pnt_3d);
            let vec_2d = end_pnt_2d - st_pnt_2d;

            // trim drop line to plane domain
            let tol_u = approx_tol / self.uv_scale.x; // 3d tol to 2d
            let tol_v = approx_tol / self.uv_scale.y;
            let found =
                uv_domain.intersect_with_infinite_line(st_pnt_2d, vec_2d, Some(tol_u), Some(tol_v));

            // no DropCurve without UVDomain intersection
            let Some(found) = found else {
                return Ok(out);
            };

            // union the trimIvl with the line ivl
            let line_ivl = Extent1d::from_min_max(0.0, 1.0);
            let mut final_ivl = ivl;
            let trim_ivl = found
                .intersect(&line_ivl)
                .unwrap_or_else(|_| Extent1d::new());
            if trim_ivl.is_init() {
                return Ok(out);
            }

            // adjust for partial drops
            if !trim_ivl.are_equal_bounds(0.0, 1.0, EFF_ZERO) {
                // reevaluate srf[UVPts]
                end_pnt_2d = st_pnt_2d + trim_ivl.max() * vec_2d; // order dependent code
                st_pnt_2d += trim_ivl.min() * vec_2d;

                if !creating_uv_trim_curve {
                    // reevaluate crv[ivl]
                    let lo = final_ivl.evaluate(trim_ivl.min());
                    let hi = final_ivl.evaluate(trim_ivl.max());
                    let _ = final_ivl.set_min_max(lo, hi);

                    // reevaluate crv[endpts]
                    st_pnt_3d = curve.evaluate_point(k, final_ivl.min())?;
                    end_pnt_3d = curve.evaluate_point(k, final_ivl.max())?;
                }
            }

            // get srf[endPts]
            let new_st_3d = self.evaluate_point_fast(st_pnt_2d);
            let new_end_3d = self.evaluate_point_fast(end_pnt_2d);

            // Max drop distance to surface
            let dist1 = new_st_3d.distance(st_pnt_3d);
            let dist2 = new_end_3d.distance(end_pnt_3d);
            out.max_drop_to_surf = max2(dist1, dist2);

            // when the drop curve is good enough - save it to the output
            if keep_all || out.max_drop_to_surf <= approx_tol {
                // build dropCurve as a UVline
                let vector_2d = end_pnt_2d - st_pnt_2d;
                let scale = vector_2d.length();

                // skip degenerate solutions
                if scale > EFF_ZERO {
                    // compose the UVTrimCurve - same cr3dCurve parameterization
                    let vector_2d = vector_2d.unitize()?;
                    let line_interval = Extent1d::from_min_max(0.0, 1.0);
                    let mut line_2d = Line::bounded(
                        Vec3::from(st_pnt_2d),
                        Vec3::from(vector_2d),
                        &line_interval,
                        &BoundedLineOptions {
                            scale,
                            dim: 2,
                            ..BoundedLineOptions::default()
                        },
                    );
                    line_2d.edit_parameterization(&final_ivl)?;

                    // all done - set output and return
                    out.uv_curves.push(Curve::from(line_2d));
                    out.max_approx_dev = 0.0; // the UVLine is an exact rep of the UVDropCurve
                }
                return Ok(out);
            }
        }

        // arrive here for all nonLine 3d curves
        // when the curve is a BSpline Curve
        if curve.is_kind_of(BSplineCurve::TYPE) {
            let Some(b_spline) = b_spline_part(curve) else {
                return surface_drop_curve(
                    k,
                    self,
                    uv_domain,
                    curve,
                    &ivl,
                    approx_tol,
                    keep_all,
                    owner,
                    owner_zone_tol_3d,
                    context,
                    face_test,
                );
            };

            // copy and trim the original crv to the given interval
            let mut crv_copy_3d = b_spline.clone();
            ignore_status(crv_copy_3d.trim(k, &mut ivl, TrimMode::Notify))?; // may snap ivl

            // get the BSpline representation of the curve
            let c = crv_copy_3d.canonical()?;
            let mut ctrl_pts = c.control_points.clone();

            // loop locals
            let mut max_drop_sq = 0.0;
            let mut ellipse_inside = None;

            // for every control point
            for cp in &mut ctrl_pts {
                let p_3d = *cp;

                // project to infinite plane
                let projected = self.project_point_to_uv_domain(p_3d);

                // A tangent-hull control can lie outside a rectangle containing the
                // complete ellipse. Certify containment only when a clamp would move it.
                let uv_pnt = if ellipse_inside == Some(true) {
                    projected
                } else {
                    let clamped = uv_domain.clamp_point(projected);
                    if clamped != projected
                        && *ellipse_inside.get_or_insert_with(|| {
                            self.ellipse_projection_inside(curve, interval, uv_domain)
                        })
                    {
                        projected
                    } else {
                        clamped
                    }
                };

                // save largest control point drop
                let on_srf_3d = self.evaluate_point_fast(uv_pnt);
                let drop_to_surf_sq = on_srf_3d.distance_squared(p_3d);
                if drop_to_surf_sq > max_drop_sq {
                    max_drop_sq = drop_to_surf_sq;
                }

                // find out how far clamping moved the control point from the drop point
                let plane_normal = self.evaluate_normal(); // unit normal
                let (dev_from_srf_nrm_line, _) = line_point_distance(on_srf_3d, plane_normal, p_3d);

                // if clamping moves the control point - give up - pass the call along
                if dev_from_srf_nrm_line > approx_tol {
                    return surface_drop_curve(
                        k,
                        self,
                        uv_domain,
                        curve,
                        &ivl,
                        approx_tol,
                        keep_all,
                        owner,
                        owner_zone_tol_3d,
                        context,
                        face_test,
                    );
                }

                // save the dropped control point
                *cp = Point3::new(uv_pnt.x, uv_pnt.y, 0.0);
            }

            // arrive here when all control points drop nicely within the plane trim boundaries
            if keep_all || max_drop_sq < approx_tol * approx_tol {
                // build 2d UVDropCurve
                let rational = b_spline.is_rational()?;
                let uv_curve = BSplineCurve::create_canonical(&CanonicalData {
                    dim: 2,
                    degree: c.degree,
                    control_points: &ctrl_pts,
                    form: c.form,
                    knot_multiplicities: &c.knot_multiplicities,
                    knots: &c.knots,
                    knot_type: c.knot_type,
                    weights: if rational { Some(&c.weights) } else { None },
                    trim: None,
                })?;

                // set output
                out.uv_curves.push(Curve::from(uv_curve));
                out.max_drop_to_surf = sqrt(max_drop_sq);
                out.max_approx_dev = 0.0; // ControlPt projection produces an exact UVDropCurve
            }

            // all done
            return Ok(out);
        }

        // else pass the call along to the general DropCurve method
        surface_drop_curve(
            k,
            self,
            uv_domain,
            curve,
            &ivl,
            approx_tol,
            keep_all,
            owner,
            owner_zone_tol_3d,
            context,
            face_test,
        )
    }
}

/// The general `SmSurface::DropCurve(ctx, domain, curve, interval, tol, .., keep_all,
/// NULL, ..)` on the plane (a copy with the plane's `owner`, carrying the owning face's
/// tolerance `owner_zone_tol_3d` when the caller has it).
#[allow(clippy::too_many_arguments)]
fn surface_drop_curve<O: SolutionObject>(
    k: &Kernel,
    plane: &Plane,
    uv_domain: &Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    approx_tol: f64,
    keep_all: bool,
    owner: Option<ObjectRef>,
    owner_zone_tol_3d: Option<f64>,
    context: Option<DropSolveContext<'_, O>>,
    face_test: Option<FaceTest<'_>>,
) -> Result<PlaneDropCurve> {
    let mut surface = Surface::from(plane.clone());
    *surface.owner_mut() = owner;
    surface.set_owner_zone_tol_3d(owner_zone_tol_3d);
    let r = match (context, face_test) {
        (None, Some(classify)) => surface.drop_curve_base_face_tested::<O>(
            k, uv_domain, curve, interval, approx_tol, keep_all, None, classify,
        )?,
        (Some(context), _) => surface.drop_curve_base_with_context::<O>(
            k, uv_domain, curve, interval, approx_tol, keep_all, None, context,
        )?,
        (None, None) => surface
            .drop_curve_base::<O>(k, uv_domain, curve, interval, approx_tol, keep_all, None)?,
    };
    Ok(PlaneDropCurve {
        max_drop_to_surf: r.max_drop_to_surf,
        max_approx_dev: r.max_approx_dev,
        uv_curves: r.uv_curves.into_iter().map(Curve::from).collect(),
    })
}
