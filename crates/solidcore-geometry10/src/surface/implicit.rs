// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::implicit` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::implicit::*;
pub(crate) use ::solidcore_geometry3::surface::implicit::*;
pub(crate) use ::solidcore_geometry6::surface::implicit::*;
pub(crate) use ::solidcore_geometry8::surface::implicit::*;
pub(crate) use ::solidcore_geometry9::surface::implicit::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent2d::Extent2d;
use crate::kernel::{CancelToken, Kernel};
use crate::math::det;
use crate::math::{Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::Torus;

/// Not upstream (#22596 follow-up): the cone `found` that a reader recognised in `form`, with
/// its own placement, radius, semi-angle, sweep and generator heights, carrying `form` itself
/// as its NURB, where it evaluates as `form` at the form's own parameters ([`evaluates_as`]).
/// `None` for a surface that is not a cone, or that does not so evaluate.
///
/// [`AnalyticSupport::build`] on the same form keeps those numbers too, but reads the
/// generator's heights again off the form's ends, which gives them back only to rounding
/// (`1.0` for a recognised `1.0000000000000018`, `-2.8e-45` for `0`, #20931). A reader that
/// keeps the recognised cone where the two differ in nothing else then wrote the cone's own
/// NURB, made again from its numbers, and read a cone a few units in the last place away the
/// next time: a body that went through the record after every feature met all its cones as
/// new ones and checked them again (each chamfer of a circular pattern re-checked every
/// earlier copy's cones). Carried on the written form, the cone writes that form again, so
/// the next read recognises the same cone.
///
/// # Errors
///
/// Those of the form's knots and of [`evaluates_as`].
pub fn found_cone_on_form(
    k: &Kernel,
    found: &Surface,
    form: &BSplineSurface,
) -> Result<Option<Surface>> {
    let mut kept = found.clone();
    let SurfaceKind::Cone(c) = kept.kind_mut() else {
        return Ok(None);
    };
    c.rev.base = form.copy();
    exact_form_converter(c, form, false)?;
    Ok(evaluates_as(k, &kept, form)?.then_some(kept))
}

/// [`evaluates_as`]'s ratio of distance to bound between the analytic surface's STEP point
/// at `step_uv` and the point `f` a caller says the form `form` has there (infinite for a
/// distance that is not a number): at most 1 where the two agree within the rounding
/// [`evaluates_as`] derives at that STEP parameter. `None` for a surface the bound does not
/// cover. A certificate of one parameter pair, for checking an evaluation or a conversion
/// a caller made (`f` the form's point at the NURB parameter the conversion pairs with
/// `step_uv`).
///
/// # Errors
///
/// Those of the STEP evaluation and of the form's net.
pub fn evaluation_ratio_of(
    k: &Kernel,
    surface: &Surface,
    form: &BSplineSurface,
    step_uv: Vec2,
    f: Vec3,
) -> Result<Option<f64>> {
    let (net, p, q) = euclidean_net(form)?;
    let size = net.iter().flatten().fold(0.0_f64, |a, x| a.max(x.length()));
    let Some(r) = Rounding::of(surface, form.is_rational(), p, q, size, &net)? else {
        return Ok(None);
    };
    let s = surface.evaluate_step_point(k, step_uv)?;
    let ratio = (s - f).length() / r.at(step_uv, s, f);
    Ok(Some(if ratio.is_nan() { f64::INFINITY } else { ratio }))
}
