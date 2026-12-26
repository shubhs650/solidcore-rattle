// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::trace_refit` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::trace_refit::*;

use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_drop_lib::boundary_moves::{MoveBound, SpeedRefusal};
use crate::math::det;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::crv_fit::shared::{fit_shared_knots_spaced, HeldKnot};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW, NOZ};

/// The partial bounds of an offset over a box that runs past its base's domain `base`: the
/// base's over the box's part inside it, the extension's over the strips outside it (the
/// strips and that part cover the box), the larger of each. The part (`1` inside, `2` a strip)
/// and the reason where one is not proved.
pub fn split_speed(
    inner: &MoveBound,
    ext: &MoveBound,
    base: &Extent2d,
    [u0, u1]: [f64; 2],
    [v0, v1]: [f64; 2],
) -> core::result::Result<(f64, f64), (u8, SpeedRefusal)> {
    let (bu0, bu1, bv0, bv1) = (base.u_min(), base.u_max(), base.v_min(), base.v_max());
    let mut parts: Vec<(&MoveBound, u8, [f64; 2], [f64; 2])> = Vec::new();
    // inside the base's domain
    let (iu, iv) = ([u0.max(bu0), u1.min(bu1)], [v0.max(bv0), v1.min(bv1)]);
    if iu[0] <= iu[1] && iv[0] <= iv[1] {
        parts.push((inner, 1, iu, iv));
    }
    // the strips past each side, whole across u past the u sides and within them past the v
    if u0 < bu0 {
        parts.push((ext, 2, [u0, u1.min(bu0)], [v0, v1]));
    }
    if u1 > bu1 {
        parts.push((ext, 2, [u0.max(bu1), u1], [v0, v1]));
    }
    let mid = [u0.max(bu0), u1.min(bu1)];
    if mid[0] <= mid[1] {
        if v0 < bv0 {
            parts.push((ext, 2, mid, [v0, v1.min(bv0)]));
        }
        if v1 > bv1 {
            parts.push((ext, 2, mid, [v0.max(bv1), v1]));
        }
    }
    let (mut lu, mut lv) = (0.0_f64, 0.0_f64);
    for (bound, part, u, v) in parts {
        let (su, sv) = bound.speed_over_or_why(u, v).map_err(|why| (part, why))?;
        lu = lu.max(su);
        lv = lv.max(sv);
    }
    Ok((lu, lv))
}
