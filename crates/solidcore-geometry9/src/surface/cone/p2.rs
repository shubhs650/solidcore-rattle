// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::cone::p2::*;
pub(crate) use ::solidcore_geometry6::surface::cone::p2::*;
pub(crate) use ::solidcore_geometry7::surface::cone::p2::*;
pub(crate) use ::solidcore_geometry8::surface::cone::p2::*;
use crate::methods::*;

use super::Cone;
use crate::curve::curve::Curve;
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_plane_intersect, line_point_distance, shell_sort_double_array,
};
use crate::geom::geom_utility::p2::{circle_plane_intersect, CurveIntersection};
use crate::geom::tol::{approx_tol3d, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, min2, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::nurbs_crv::to_euclid;
use crate::nurbs::nurbs_srf::copy_nurb_surface;
use crate::surface::implicit;
use crate::surface::surf_of_revolution::p1::circle_direction_is_lost;

/// `pIsoCrv->IsArc(5, dScaledZero, ..)` of a plain B-spline iso curve.
fn iso_arc(k: &Kernel, curve: &BSplineCurve, scaled_zero: f64) -> Result<Option<IsoArc>> {
    iso_arc_within(k, curve, scaled_zero, scaled_zero)
}

/// Like [`iso_arc`], checking degeneracy at `degen_tol` while fitting the arc within `fit_tol`.
fn iso_arc_within(
    k: &Kernel,
    curve: &BSplineCurve,
    degen_tol: f64,
    fit_tol: f64,
) -> Result<Option<IsoArc>> {
    let arc = crate::curve::curve::p5::is_arc_base(
        k,
        curve,
        |c, _| c.is_degenerate(k, degen_tol, None),
        5,
        fit_tol,
    )?;
    Ok(arc.map(|(frame, radius, start_ang, end_ang)| IsoArc {
        frame,
        radius,
        start_ang,
        end_ang,
    }))
}

/// The top and bottom circles of the sweep iso curves at `top_knot` and `bot_knot`
/// (with a zero-radius circle at a vertex), [`EndCircles::NotCircular`] when they are not
/// two arcs or an arc and a degenerate curve, or the error of an iso curve that could not
/// be made.
pub fn end_circles(
    k: &Kernel,
    s: &BSplineSurface,
    sweep: SurfParamType,
    top_knot: f64,
    bot_knot: f64,
    scaled_zero: f64,
) -> Result<EndCircles> {
    // make temporary Top and Bot BSPline isoParameter curves - hopefully arc shapes
    // (a failed curve is not a cone)
    let top_iso = match iso_curve(k, s, sweep, top_knot)? {
        Ok(c) => c,
        Err(e) => return Ok(EndCircles::IsoFailed(e)),
    };
    let bot_iso = match iso_curve(k, s, sweep, bot_knot)? {
        Ok(c) => c,
        Err(e) => return Ok(EndCircles::IsoFailed(e)),
    };

    // Classify IsoparamCurves. Use the unscaled `EFF_ZERO` floor (`scaled_zero /
    // ANALYTIC_TOL_SCALE`) for degeneracy so a real small-radius end circle far from the
    // origin is not collapsed into a zero-radius cone apex while keeping `scaled_zero` as the
    // arc fit tolerance.
    let degen_tol = scaled_zero / ANALYTIC_TOL_SCALE;
    let mut top_degenerate = top_iso.is_degenerate(k, degen_tol, None)?;
    let mut bot_degenerate = bot_iso.is_degenerate(k, degen_tol, None)?;
    let top_arc = if top_degenerate {
        None
    } else {
        iso_arc_within(k, &top_iso, degen_tol, scaled_zero)?
    };
    let bot_arc = if bot_degenerate {
        None
    } else {
        iso_arc_within(k, &bot_iso, degen_tol, scaled_zero)?
    };
    // If an end iso curve sits in the narrow window between `degen_tol` and `scaled_zero`
    // and is too small to fit as an arc, keep treating it as a degenerate apex as before so
    // the tighter floor only adds tiny-circle recognitions and loses none.
    if !top_degenerate && top_arc.is_none() {
        top_degenerate = top_iso.is_degenerate(k, scaled_zero, None)?;
    }
    if !bot_degenerate && bot_arc.is_none() {
        bot_degenerate = bot_iso.is_degenerate(k, scaled_zero, None)?;
    }

    //  2 Arcs                       = were good, continue
    //  1 Arc and a degenerate curve = cone has a vertex, set zero radius arc parameters
    //  2 degenerate curves          = not a cone, error
    match (top_arc, bot_arc) {
        (Some(top), _) if bot_degenerate => {
            // cone with a vertex
            let point = mid_point(&bot_iso)?;
            let bot = IsoArc {
                frame: Axis2Placement::new(point, top.frame.x_axis(), top.frame.y_axis()),
                radius: 0.0,
                start_ang: top.start_ang,
                end_ang: top.end_ang,
            };
            Ok(EndCircles::Found(top, bot))
        }
        (_, Some(bot)) if top_degenerate => {
            // cone with a vertex
            let point = mid_point(&top_iso)?;
            let top = IsoArc {
                frame: Axis2Placement::new(point, bot.frame.x_axis(), bot.frame.y_axis()),
                radius: 0.0,
                start_ang: bot.start_ang,
                end_ang: bot.end_ang,
            };
            Ok(EndCircles::Found(top, bot))
        }
        (Some(top), Some(bot)) => Ok(EndCircles::Found(top, bot)),
        // not a cone - Top or Bot circular isoParameter curve is degenerate or not an arc
        _ => Ok(EndCircles::NotCircular),
    }
}

/// Methods of [`Cone`] that need more than its own crate has.
pub trait ConeInGeometry9Part3: Sized {
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()>;
    fn trim_with_domain(&mut self, k: &Kernel, new_nurb_uv_domain: &Extent2d) -> Result<()>;
    fn is_nurb_surface_cone(
        k: &Kernel,
        test_surface: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>>;
    fn is_nurb_surface_cone_on(
        k: &Kernel,
        test_surface: &BSplineSurface,
        tolerance_scale: f64,
        this: Option<&crate::surface::surface::Surface>,
    ) -> Result<Option<Self>>;
}

impl ConeInGeometry9Part3 for Cone {
    /// Maps the NURB domain onto `trim_domain` without changing the shape (the
    /// inherited `SmSurfOfRevolution::Reparameterize`): the NURB (made first when
    /// missing, with the cone's iso curves), then the generator's NURB interval, then
    /// the polar converter rebuilt with the cone's iso curves (statuses ignored).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when the NURB cannot be made; those of
    /// [`crate::surface::surf_of_revolution::SurfOfRevolution::reparameterize`].
    fn reparameterize(&mut self, k: &Kernel, trim_domain: &Extent2d) -> Result<()> {
        // GetOrCreateGwNurbPointer (the virtual MakeNurb with the cone's iso curves)
        let mut made = Ok(());
        if self.rev.base.gw_nurb().is_none() {
            made = self.make_nurb(k);
            ignore_status(made.clone())?;
        }
        if self.rev.base.gw_nurb().is_none() {
            return Err(match made {
                Err(e) => {
                    SolidError::surface_nurb_not_made(OP_REPARAM, SM_ERR_NULL_POINTER, Err(e))
                }
                Ok(()) => Failure::new(
                    OP_REPARAM,
                    SurfaceFailure::Defect {
                        why: "the NURB is missing after make_nurb returned success, which on \
                              success sets the NURB",
                    },
                )
                .with_status(SM_ERR_NULL_POINTER)
                .into_error(),
            });
        }
        let inside_out = self.inside_out;
        self.rev
            .reparameterize_using(k, trim_domain, &|s, k, p, t| {
                Ok(super::p1::cone_iso_curve(s, inside_out, k, p, t, None, false)?.curve)
            })
    }

    /// Trims to the NURB domain `new_nurb_uv_domain` (the inherited
    /// `SmSurfOfRevolution::TrimWithDomain`): its body with the cone's
    /// `ConvertUVFromNURBSToSTEP` (in `UpdateAnalyticalDomain`) and iso curves (in
    /// `MakeNurb`, `Reparameterize` and `RebuildPolarConverter`) as its virtual calls.
    ///
    /// # Errors
    ///
    /// Those of [`crate::surface::surf_of_revolution::SurfOfRevolution::trim_with_domain`]
    /// and of [`Self::convert_uv_from_nurbs_to_step`] (upstream ignores that status and
    /// reads the corner it may not have written).
    fn trim_with_domain(&mut self, k: &Kernel, new_nurb_uv_domain: &Extent2d) -> Result<()> {
        let inside_out = self.inside_out;
        self.rev.trim_with_domain_using(
            k,
            new_nurb_uv_domain,
            &|s, k, uv| super::p1::cone_convert_uv_from_nurbs_to_step(s, inside_out, k, uv),
            &|s, k, p, t| Ok(super::p1::cone_iso_curve(s, inside_out, k, p, t, None, false)?.curve),
        )
    }

    /// The cone `test_surface` is (`IsNurbSurfaceCone`), or `None`: the surface must be
    /// rational, of degree 1 with two control points in one direction and degree 2 in
    /// the other, whose knots have the multiplicities `[3, 2, .., 2, 3]`; its
    /// iso curves at both ends of the linear direction are coaxial circular arcs (or an
    /// arc and a degenerate curve: a vertex) over the same angles, and the iso curve
    /// halfway is a circle of the average radius on the same axis. Tolerances are
    /// `tolerance_scale * SM_EFF_ZERO_SQRT` for angles and
    /// `tolerance_scale * 100 * SM_EFF_ZERO * (1 + |min corner| + |max corner|)` for
    /// distances (upstream default scale `1`). The new bounded cone is reparameterised
    /// to the surface's NURB domain (its NURB is the cone's own, not a copy).
    ///
    /// # Errors
    ///
    /// Those of the arc test (a failed iso curve is not a cone).
    fn is_nurb_surface_cone(
        k: &Kernel,
        test_surface: &BSplineSurface,
        tolerance_scale: f64,
    ) -> Result<Option<Self>> {
        Self::is_nurb_surface_cone_on(k, test_surface, tolerance_scale, None)
    }

    /// [`Self::is_nurb_surface_cone`] of the `SmBSplineSurface` part of `this` (not upstream: the
    /// fork's `SmProceduralBlend`): the corner points come from its virtual
    /// `EvaluatePoint`, so a procedural blend's are its definition's. `None` evaluates
    /// `test_surface` itself.
    ///
    /// # Errors
    ///
    /// As [`Self::is_nurb_surface_cone`].
    fn is_nurb_surface_cone_on(
        k: &Kernel,
        test_surface: &BSplineSurface,
        tolerance_scale: f64,
        this: Option<&crate::surface::surface::Surface>,
    ) -> Result<Option<Self>> {
        let corner = |uv| match this {
            Some(s) => s.evaluate_point(k, uv),
            None => test_surface.evaluate_point(uv),
        };
        // low work - not rational, not proper degree, not linear in one direction or other
        let deg_u = test_surface.degree(SurfParamType::U);
        let deg_v = test_surface.degree(SurfParamType::V);
        let uv_domain = test_surface.natural_uv_domain();
        let linear_iso_param = linear_iso_param(test_surface);

        // quit when surface is not properly parameterized for a potential cone
        if deg_u + deg_v != 3
            || !test_surface.is_rational()
            || linear_iso_param == SurfParamType::Neither
        {
            return Ok(None);
        }

        // check for proper knot vector in non-linear direction:
        // [tripleKnot, doubleKnot, doubleKnot, ..., tripleKnot]
        let (_, cir_mults) = test_surface.knots(linear_iso_param, None)?;
        if cir_mults.first() != Some(&3) || cir_mults.last() != Some(&3) {
            return Ok(None);
        }
        let inner = cir_mults.len().saturating_sub(2);
        if cir_mults.iter().skip(1).take(inner).any(|&m| m != 2) {
            return Ok(None);
        }

        // evaluate Nurb min/max domain points (statuses ignored)
        let min_pnt = ignored(corner(uv_domain.min()))?.unwrap_or(Vec3::UNDEF);
        let max_pnt = ignored(corner(uv_domain.max()))?.unwrap_or(Vec3::UNDEF);

        // scale zero value and angle tolerance
        let ang_tol = tolerance_scale * EFF_ZERO_SQRT;
        let scaled_zero = tolerance_scale
            * ANALYTIC_TOL_SCALE
            * EFF_ZERO
            * (1.0 + min_pnt.max_dimension() + max_pnt.max_dimension());

        // branch on linear direction to find circular and linear directions
        let (swap_uv, sweep_iso_param, bot_knot, top_knot) = if deg_u == 1 {
            // Need to swap UV when mapping parameters from analytic domain to nurbs domain
            (true, SurfParamType::U, uv_domain.min().x, uv_domain.max().x)
        } else {
            (
                false,
                SurfParamType::V,
                uv_domain.min().y,
                uv_domain.max().y,
            )
        };

        // classify the top and bottom isoParameter curves
        // (an end iso curve that cannot be made is not a cone either)
        let EndCircles::Found(mut top, bot) = end_circles(
            k,
            test_surface,
            sweep_iso_param,
            top_knot,
            bot_knot,
            scaled_zero,
        )?
        else {
            return Ok(None);
        };

        // check for not a cone - top/bot start angles or top/bot end angles vary
        if twisted(&top, &bot, ang_tol)? {
            return Ok(None);
        }

        // get the cone height = length of axis vector from botCurve Center to TopCurve
        // Center
        let center_top = top.frame.origin();
        let center_bot = bot.frame.origin();
        let mut nurb_z_axis = center_top - center_bot;
        let height = nurb_z_axis.length();

        // not a cone - height of cone is degenerate (cone is a disk): no height at all, or
        // a height and a radial span both under the floor. A shallow cone whose radii differ
        // by more keeps its cone (tangency-labs/solidcraft#18005).
        if height < EFF_ZERO || height.max((top.radius - bot.radius).abs()) < Self::MIN_HEIGHT {
            return Ok(None);
        }
        nurb_z_axis = nurb_z_axis.unitize_or_z();

        // check for not a cone - bottom arc's plane is not perpendicular to cone axis
        if !nurb_z_axis.is_parallel_to(bot.frame.z_axis(), ang_tol) {
            return Ok(None);
        }

        // check for not a cone - a middle arc must also be concentric with axis, and in
        // a parallel plane
        let mid_param = (bot_knot + top_knot) / 2.0;
        let Ok(mid_iso) = iso_curve(k, test_surface, sweep_iso_param, mid_param)? else {
            return Ok(None);
        };

        // It must be circular.
        let Some(mid) = iso_arc(k, &mid_iso, scaled_zero)? else {
            return Ok(None);
        };

        // Radius must be halfway between top and bottom.
        if ((bot.radius + top.radius) / 2.0 - mid.radius).abs() > scaled_zero {
            return Ok(None);
        }

        // check for not a cone - middle arc's plane is not perpendicular to cone axis
        if !mid.frame.z_axis().is_parallel_to(nurb_z_axis, ang_tol) {
            return Ok(None);
        }

        // check for not a cone - middle arc's center is not on cone axis
        // (smgu_LinePointDistance always succeeds)
        let (dist_to_axis, _) = line_point_distance(center_top, nurb_z_axis, mid.frame.origin());
        if dist_to_axis > scaled_zero {
            return Ok(None);
        }

        // arrive here when surface has passed all not-a-cone filters

        // By definition: the circle rotation sets the Z axis for the cone when the
        // CenterBot to CenterTop vector opposes this Z axis, bInsideOut = TRUE
        let inside_out = nurb_z_axis.dot(bot.frame.z_axis()) < 0.0;

        // For the x-axis, use the one (top or bottom) at the beginning of the param
        // range in that direction. Not upstream: where that circle is so narrow that its
        // rounding would carry the cone's far end past the analytic check's tolerance
        // ([`circle_direction_is_lost`]), the far circle's, which points the same way
        // (`twisted` holds the two within the angle tolerance). A circle's x-axis is its
        // start point less its centre over its radius, so it carries the coordinates'
        // rounding over that radius: 3.8e-6 in radius, 100 mm from the origin, it is turned
        // 4e-9 out of the circle's plane, and the cone's far end, 3.2 in radius, 1.3e-8 off
        // its form.
        let (start, far) = if inside_out {
            (&top, &bot)
        } else {
            (&bot, &top)
        };
        let coordinate = start
            .frame
            .origin()
            .max_dimension()
            .max(far.frame.origin().max_dimension());
        let x_axis = if circle_direction_is_lost(start.radius, far.radius, coordinate) {
            far.frame.x_axis()
        } else {
            start.frame.x_axis()
        };

        // get STEP YAxis from XAxis and StepZAxis. Keep `step_z_axis` as the frame's
        // canonical Z axis when keeping the end arc's X axis would tilt the generator
        // off the form by a noticeable fraction of the model tolerance over the height
        // (for instance rational-weight rounding on a small-radius arc far from the
        // origin, #29848); otherwise keep the arc's own X axis bit for bit.
        let step_z_axis = if inside_out {
            -nurb_z_axis
        } else {
            nurb_z_axis
        };
        let (x_axis, y_axis) =
            if height * x_axis.dot(step_z_axis).abs() > 0.01 * k.tolerances.approx_tol_3d {
                let Ok(y) = step_z_axis.cross(x_axis).unitize() else {
                    return Ok(None);
                };
                (y.cross(step_z_axis), y)
            } else {
                (x_axis, step_z_axis.cross(x_axis))
            };

        // when top and bot radius values are nearly equal - make them exactly equal
        if (bot.radius - top.radius).abs() < EFF_ZERO * (1.0 + bot.radius) {
            top.radius = bot.radius;
        }

        // build the analytic cone surface
        // bInsideOut toggles the STEP Origin between Top and Bot NurbCircles
        let mut cone = Self::new_bounded(
            if inside_out {
                top.frame.origin()
            } else {
                bot.frame.origin()
            },
            x_axis,
            y_axis,
            if inside_out { top.radius } else { bot.radius },
            if inside_out { bot.radius } else { top.radius },
            top.start_ang,
            top.end_ang,
            height,
            swap_uv,
            inside_out,
            false,
        );

        // reparameterize the NURB so that AnalyticSurface->NurbDomain ==
        // InputSurface->NurbDomain (status ignored)
        ignore_status(cone.reparameterize(k, &test_surface.natural_uv_domain()))?;

        Ok(Some(cone))
    }
}
