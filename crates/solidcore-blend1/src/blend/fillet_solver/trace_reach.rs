// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::trace_reach` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use crate::error::Result;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO_SQRT};
use crate::surface::surface::Surface;

/// `smos_Max` of two doubles (the first when it is larger, else the second).
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min` of two doubles (the first when it is smaller, else the second).
pub fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// The four points `GetDomainExtension` evaluates: the ends of the domain's middle
/// lines, `[u min, u max, v min, v max]`.
pub fn domain_ends(k: &Kernel, surface: &Surface, domain: &Extent2d) -> Result<Option<[Point3; 4]>> {
    let mid = domain.mid();
    let uvs = [
        Point2::new(domain.min.x, mid.y),
        Point2::new(domain.max.x, mid.y),
        Point2::new(mid.x, domain.min.y),
        Point2::new(mid.x, domain.max.y),
    ];
    let mut ends = [Point3::UNDEF; 4];
    for (end, uv) in ends.iter_mut().zip(uvs) {
        match surface.evaluate_point(k, uv) {
            Ok(p) => *end = p,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => return Ok(None),
        }
    }
    Ok(Some(ends))
}

/// How far past its two ends, in its parameter, a parameter line can be continued before
/// the continuations meet. The line leaves its low end at `low` (its point and its first
/// derivative there) against that derivative and its high end at `high` along it; the
/// two tangent lines are nearest each other the lengths `s` and `t` on from the ends.
/// Where both are ahead, the line turns back on itself (more than half a turn between
/// its ends: an arc most of the way round its axis), and continued further than that
/// the two continuations cross, so the extended line holds a point twice. The lengths
/// are `((B - A) x b) . n / n . n` and `((B - A) x a) . n / n . n` with `n = a x b`, the
/// form that stays determined as the directions become parallel (a half turn, where the
/// lines meet at infinity); each is taken to the parameter by its end's own speed, and
/// the lesser is returned. `None` where the tangent lines do not both run on towards
/// their meeting (the line does not turn back: a straight line, an arc of at most half
/// a turn), where they are parallel, or where an end has no direction; and for a closed
/// line, its ends one point (no farther apart than a direction of no length in 3D is
/// told by, `EFF_ZERO_SQRT`): its direction is periodic, not extended to a meeting, and
/// what rounding leaves between its ends has no meeting to measure.
pub fn closing_extension(low: (Point3, Vec3), high: (Point3, Vec3)) -> Option<f64> {
    let (a_pnt, a_der) = low;
    let (b_pnt, b_der) = high;
    let (a_speed, b_speed) = (a_der.length(), b_der.length());
    // (`!( x > 0.0 )`: a NaN speed has no direction either)
    let directed = a_speed > 0.0 && b_speed > 0.0;
    if !directed {
        return None;
    }
    let w = b_pnt - a_pnt;
    let open = w.length() > EFF_ZERO_SQRT;
    if !open {
        return None;
    }
    let a = a_der * (-1.0 / a_speed);
    let b = b_der * (1.0 / b_speed);
    let n = a.cross(b);
    let nn = n.dot(n);
    let crossing = nn > 0.0;
    if !crossing {
        return None;
    }
    let s = w.cross(b).dot(n) / nn;
    let t = w.cross(a).dot(n) / nn;
    let ahead = s > 0.0 && t > 0.0;
    if !ahead {
        return None;
    }
    Some(smos_min(s / a_speed, t / b_speed))
}

/// [`closing_extension`] of the middle lines of `domain` on `surface`, `[u, v]`.
pub fn closing_extensions(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
) -> Result<[Option<f64>; 2]> {
    let mid = domain.mid();
    let end = |uv: Point2, low: bool| surface.evaluate_1st_derivatives(k, uv, !low, !low);
    let (u_low, u_low_du, _) = end(Point2::new(domain.min.x, mid.y), true)?;
    let (u_high, u_high_du, _) = end(Point2::new(domain.max.x, mid.y), false)?;
    let (v_low, _, v_low_dv) = end(Point2::new(mid.x, domain.min.y), true)?;
    let (v_high, _, v_high_dv) = end(Point2::new(mid.x, domain.max.y), false)?;
    Ok([
        closing_extension((u_low, u_low_du), (u_high, u_high_du)),
        closing_extension((v_low, v_low_dv), (v_high, v_high_dv)),
    ])
}

/// Whether `candidate` stands for the solver's base surface `base` (the fork compares
/// addresses; see the module's deviations).
pub fn is_same_surface(
    k: &Kernel,
    base: &Surface,
    candidate: &Surface,
    domain: &Extent2d,
    candidate_ends: &[Point3; 4],
) -> Result<bool> {
    if std::ptr::eq(core::ptr::from_ref(base), core::ptr::from_ref(candidate)) || base.shares_cache_slot_with(candidate) {
        return Ok(true);
    }
    let same_domain = match (
        base.natural_uv_domain_with_nurb(k),
        candidate.natural_uv_domain_with_nurb(k),
    ) {
        (Ok(a), Ok(b)) => a.min == b.min && a.max == b.max,
        (Err(e), _) | (_, Err(e)) if e.is_unported_or_cancelled() => return Err(e),
        _ => false,
    };
    if !same_domain {
        return Ok(false);
    }
    let Some(base_ends) = domain_ends(k, base, domain)? else {
        return Ok(false);
    };
    if base_ends != *candidate_ends {
        return Ok(false);
    }
    let mid = domain.mid();
    match (
        base.evaluate_point(k, mid),
        candidate.evaluate_point(k, mid),
    ) {
        (Ok(a), Ok(b)) => Ok(a == b),
        (Err(e), _) | (_, Err(e)) if e.is_unported_or_cancelled() => Err(e),
        _ => Ok(false),
    }
}
