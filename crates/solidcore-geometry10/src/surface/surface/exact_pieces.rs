// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::exact_pieces` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry5::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry6::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry7::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry8::surface::surface::exact_pieces::*;
pub(crate) use ::solidcore_geometry9::surface::surface::exact_pieces::*;
use crate::methods::*;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_piece, partials_hull, NurbsCurve,
};
use crate::blend::fillet_section::interval::{cmax, cmin, Ivl};
use crate::blend::fillet_section::offset_box::{
    offset_crossed_knot_jumps, offset_partials_over_parts,
};
use crate::blend::fillet_section::series::{v_add, v_hull, v_scale, v_sub, V3, VZ};
use crate::blend::fillet_section::station::{as_b_spline, knot, span, Nurbs, Partials};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::error::blend::{BlendFailure, SectionProof};
use crate::error::nurbs::{BSplineFailure, NurbsFailure};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::ScaledZero as _;
use crate::intersect::surface_drop_lib::p3::DropSolveContext;
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{NOW, NOZ};
use crate::surface::implicit::{curve_lies_on, AnalyticSupport, Implicit};
use crate::surface::surface::p1::SurfaceIntersectContext;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::{Surface, SurfaceIntersection, SurfaceKind};
use std::borrow::Cow;

/// Distance from a vertex point to a point of a UV trim on its surface,
/// enclosed by the same lift as [`certified_lift`], on a singleton interval.
pub fn point_at_trim(
    k: &Kernel,
    point: crate::math::Point3,
    surface: &Surface,
    trim: &Curve,
    t: f64,
) -> Result<f64> {
    let uv = LiftCurve::of(trim, t, t, true)?;
    if let LiftCurve::Nurbs { nc, .. } = &uv {
        // At a natural end the native evaluator returns its end control point.
        // A clamped net takes that value there. Decline other end conventions.
        if nc.u.first() != nc.u.get(nc.p) || nc.u.last() != nc.u.get(nc.n) {
            return Err(lift_not_certified());
        }
    }
    let [w, _, _] = uv.derivs(Ivl::from(t), 0)?;
    let lo = Point2::new(w.x.lo, w.y.lo);
    let hi = Point2::new(w.x.hi, w.y.hi);
    let surface = LiftSurface::of(k, surface, lo, hi)?;
    let p = V3 {
        x: Ivl::from(point.x),
        y: Ivl::from(point.y),
        z: Ivl::from(point.z),
    };
    Ok(surface
        .lift_part(&CurveSpanEval {
            w0: w,
            w1: VZ,
            w2: VZ,
            wm0: w,
            wm1: VZ,
            c0: p,
            c1: VZ,
            c2: VZ,
            cm0: p,
            cm1: VZ,
            dt: IZ,
            half_r2: IZ,
        })?
        .bound)
}

/// A boundary projection can be made on a blend's net. Charge the
/// distance to the definition even inside a scope that answers with
/// the net. Its certificate covers only the net's own domain.
pub fn certified_boundary_lift(
    k: &Kernel,
    surface: &Surface,
    uv: &Curve,
    curve: &Curve,
    tol: f64,
) -> Result<f64> {
    use crate::geom::certified::{next_down, next_up};

    let ivl = uv.natural_interval();
    let SurfaceKind::ProceduralBlend(blend) = surface.kind() else {
        return certified_lift(k, surface, uv, curve, ivl, tol);
    };
    k.check_cancelled(OP)?;
    let bound = blend.bound();
    if blend.is_uncertified() || !(0.0 <= bound && bound < tol && tol.is_finite()) {
        return Err(lift_not_certified());
    }
    let (a, b) = (ivl.min(), ivl.max());
    let (lo, hi) = LiftCurve::of(uv, a, b, true)?.uv_bounds(a, b)?;
    let dom = blend.net().natural_uv_domain();
    if !dom.contains_point(lo, 0.0) || !dom.contains_point(hi, 0.0) {
        return Err(lift_not_certified());
    }
    // A standalone intersector can also receive a net directly, without
    // a body's read-time certificate. Check it before relying on its bound.
    if let Err(e) = crate::blend::fillet_section::recertify::recertify(k, blend) {
        if e.is_unported_or_cancelled() {
            return Err(e);
        }
        return Err(lift_not_certified());
    }
    let net = Surface::from(blend.net().clone_exact_shared());
    let gap = certified_lift(k, &net, uv, curve, ivl, next_down(tol - bound))?;
    let total = next_up(bound + gap);
    if total <= tol {
        Ok(total)
    } else {
        Err(lift_not_certified())
    }
}
