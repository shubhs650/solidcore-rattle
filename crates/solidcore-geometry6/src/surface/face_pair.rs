// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Facing planes: whether two planar faces look at each other across material, how far apart
//! they are, and the plane halfway between them. The geometry under a mid-surface of a thin
//! wall (the face pairing of a wall's two sides).
//!
//! A face's plane is given as a point on it and its outward unit normal, as the face's side of
//! its shell has it. Two planes face each other across material when their outward normals run
//! opposite ways and each lies behind the other: the material is between them, so the outward normals point away from
//! each other. Planes whose outward normals point toward each other bound air, not a wall, and
//! two planes at the same place bound nothing between them: neither pairs.
//!
//! The two planes count as parallel when the lean between them moves the far end of the wall by
//! no more than the kernel's zone tolerance ([`Tolerances::zone_tol_3d`]) over `reach`, how far
//! the faces' points lie from the planes' points ([`leans_within`]), never within a fixed angle:
//! half a degree is 8.7 mm on a wall 1 m tall, and a mid-sheet taken parallel to one side of
//! such a wall would stand that far off its middle at the top. The thickness is measured along
//! the first plane's normal from its point to where that line meets the second plane (so any
//! point of the second plane gives it), and the plane halfway is parallel to it: within the zone
//! tolerance of the true middle all over the reach. A pair that leans more (a drafted wall, by
//! however little) is not paired here: [`drafted_planes`] gives its exact bisector.
//!
//! Drafted planes: two planes whose outward normals point apart but lean past that over the reach
//! (a moulded or cast wall, its sides drafted). The plane halfway between them is their
//! bisector: the points as far behind one as behind the other, through the line the two planes
//! meet in. With `da` and `db` how far a point stands in front of each plane (negative behind
//! it), the bisector is `da = db`, the plane with normal `ua - ub` (the two unit outward normals),
//! and the wall's thickness at a point is the length of the bisector's normal line through it
//! between the two planes, `-(da + db) / cos(draft / 2)`: positive where the point lies behind
//! both (in the wall), zero on the line they meet in. Exact: every quantity is a closed form of
//! the two planes. Whether the material is between them where the faces overlap is the caller's
//! to read from the thickness at the overlap's points.
//!
//! Not upstream: no counterpart in SMLib. Deviations: none. No recursion.
//!
//! [`Tolerances::zone_tol_3d`]: crate::kernel::Tolerances::zone_tol_3d
//! [`leans_within`]: crate::geom::tol::leans_within
pub(crate) use ::solidcore_geometry3::surface::face_pair::*;
pub(crate) use ::solidcore_geometry4::surface::face_pair::*;

use crate::error::{Result, SolidError};
use crate::geom::tol::leans_within;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;

/// Whether `a` and `b` face each other across material, and if so across how much.
///
/// `reach` is how far each face's points lie from its own plane's point (`a`'s, then `b`'s): the
/// planes count as opposite when the lean between them stays within the zone tolerance over the
/// farthest of those points from `a`'s ([`pair_reach`], [`leans_within`]).
///
/// `Ok(None)` is an answer, not a failure: the planes are not opposite within that, or bound air,
/// or are no farther apart than the zone tolerance.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a point or normal that is not finite, a normal of zero
/// length, or a reach that is negative or not a number.
pub fn facing_planes(
    kernel: &Kernel,
    a: &OutwardPlane,
    b: &OutwardPlane,
    reach: [f64; 2],
) -> Result<Option<FacingPlanes>> {
    if !(finite(a.point) && finite(b.point) && finite(a.outward) && finite(b.outward)) {
        return Err(SolidError::InvalidInput {
            operation: OP,
            reason: "a plane's point and normal must be finite",
        });
    }
    let (ua, ub) = (a.outward.unitize()?, b.outward.unitize()?);
    // Opposite normals: pointing apart, and leaning apart by less than the zone tolerance over
    // the faces' reach.
    let tol = kernel.tolerances;
    let reach = pair_reach(OP, a, b, reach)?;
    if ua.dot(ub) >= 0.0 || !leans_within(ua.cross(ub).length(), reach, tol.zone_tol_3d) {
        return Ok(None);
    }
    // How far behind `a.point`, along `ua`, the normal line through it meets `b`'s plane:
    // `(a.point - t ua - b.point) . ub = 0` gives `t = (a.point - b.point) . ub / (ua . ub)`,
    // whichever point represents `b`. Positive when `b` lies behind `a`: the material is between
    // them. `ua . ub` is below `-cos(asin(zone / reach))` here (at most -cos 90 degrees, for a
    // reach under the zone tolerance, where the line meets `b` at an angle all the same: the
    // quotient is checked below), so the division is safe.
    let thickness = a.point.distance_along(b.point, ub) / ua.dot(ub);
    if !thickness.is_finite() || thickness <= tol.zone_tol_3d {
        return Ok(None);
    }
    Ok(Some(FacingPlanes {
        thickness,
        mid_point: a.point - (ua * (thickness * 0.5)),
        toward_first: ua,
    }))
}

/// Radius of a round tangent to both sides of a wall. The diagonal of the
/// enclosing box bounds each face's reach from the supplied point on it,
/// including a sloping end where the two points lie at different heights.
/// Returns no radius for walls that do not face across material.
///
/// # Errors
/// As for [`facing_planes`], including a non-finite reach.
pub fn full_round_radius(
    kernel: &Kernel,
    walls: [&OutwardPlane; 2],
    bounds: [Point3; 2],
) -> Result<Option<f64>> {
    let [a, b] = walls;
    let [lo, hi] = bounds;
    let reach = (hi - lo).length();
    Ok(facing_planes(kernel, a, b, [reach; 2])?.map(|pair| pair.thickness * 0.5))
}

/// The bisector of `a` and `b` when their outward normals point apart (the angle between the
/// planes under a right angle) and lean apart past the zone tolerance over the faces' `reach`
/// (each face's from its own plane's point, as [`facing_planes`] takes it).
///
/// `Ok(None)` is an answer, not a failure: the planes are parallel within that (see
/// [`facing_planes`]), or their normals do not point apart. Whether material lies between
/// them is read with [`drafted_thickness`] at the points where the faces overlap.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a point or normal that is not finite, a normal of zero
/// length, or a reach that is negative or not a number.
pub fn drafted_planes(
    kernel: &Kernel,
    a: &OutwardPlane,
    b: &OutwardPlane,
    reach: [f64; 2],
) -> Result<Option<DraftedPlanes>> {
    let (ua, ub) = check_planes(DRAFT_OP, a, b)?;
    let reach = pair_reach(DRAFT_OP, a, b, reach)?;
    let sine = ua.cross(ub).length();
    if ua.dot(ub) >= 0.0 || leans_within(sine, reach, kernel.tolerances.zone_tol_3d) {
        return Ok(None);
    }
    bisector(a, b, ua, ub)
}

/// The thickness of the drafted wall between `a` and `b` at each of `points`: the length of the
/// bisector's normal line through the point between the two planes, positive where the point
/// lies behind both planes (in the wall), negative in front of both, zero on the line they meet
/// in. A sheet's corners on the bisector give the wall's thickness there.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a plane or point that is not finite, a normal of zero length,
/// more than [`crate::surface::mid_sheet::MAX_POINTS`] points, planes whose normals do not
/// point apart or have no line to meet in (exactly parallel), or a thickness past the representable range (a point far
/// from planes far from it).
pub fn drafted_thickness(
    _kernel: &Kernel,
    a: &OutwardPlane,
    b: &OutwardPlane,
    points: &[Point3],
) -> Result<Vec<f64>> {
    const OP: &str = "surface::face_pair::drafted_thickness";
    if points.len() > crate::surface::mid_sheet::MAX_POINTS {
        return Err(SolidError::InvalidInput {
            operation: OP,
            reason: "too many points",
        });
    }
    if !points.iter().all(|p| finite(*p)) {
        return Err(SolidError::InvalidInput {
            operation: OP,
            reason: "every point must be finite",
        });
    }
    let (ua, ub) = check_planes(OP, a, b)?;
    let Some(d) = (ua.dot(ub) < 0.0)
        .then(|| bisector(a, b, ua, ub))
        .transpose()?
        .flatten()
    else {
        return Err(SolidError::InvalidInput {
            operation: OP,
            reason: "the two planes are not drafted: parallel, or their normals do not point apart",
        });
    };
    // `cos(draft / 2)`: the bisector's normal against the first plane's, above cos 45 degrees.
    let half_cos = d.bisector.outward.dot(ua);
    points
        .iter()
        .map(|p| {
            let t = -(p.distance_along(a.point, ua) + p.distance_along(b.point, ub)) / half_cos;
            if t.is_finite() {
                Ok(t)
            } else {
                Err(SolidError::InvalidInput {
                    operation: OP,
                    reason: "a point's thickness is past the representable range",
                })
            }
        })
        .collect()
}

/// How the thickness of the drafted wall between `a` and `b` changes across its bisector: the
/// gradient of [`drafted_thickness`] (mm per mm). It lies in the bisector, square to the line the
/// two planes meet in, pointing away from it, and is `2 tan(draft / 2)` long: the thickness at
/// a point `p` of the bisector is the thickness at any other, `q`, plus this vector's dot with
/// `p - q`. With the mean over a sheet and the sheet's centroid, where the mean holds, it gives
/// the thickness everywhere on the sheet.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a plane that is not finite, a normal of zero length, or
/// planes whose normals do not point apart or have no line to meet in (exactly parallel).
pub fn drafted_thickness_gradient(
    _kernel: &Kernel,
    a: &OutwardPlane,
    b: &OutwardPlane,
) -> Result<Vec3> {
    const OP: &str = "surface::face_pair::drafted_thickness_gradient";
    let (ua, ub) = check_planes(OP, a, b)?;
    let Some(d) = (ua.dot(ub) < 0.0)
        .then(|| bisector(a, b, ua, ub))
        .transpose()?
        .flatten()
    else {
        return Err(SolidError::InvalidInput {
            operation: OP,
            reason: "the two planes are not drafted: parallel, or their normals do not point apart",
        });
    };
    // The thickness is -(p . ua + p . ub) / cos(draft / 2) plus a constant: its gradient is
    // -(ua + ub) / cos(draft / 2), square to the bisector's normal ua - ub.
    let half_cos = d.bisector.outward.dot(ua);
    Ok((ua + ub) * (-1.0 / half_cos))
}
