// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::face_pair` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::surface::face_pair::*;

use crate::error::{Result, SolidError};
use crate::geom::tol::leans_within;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;

pub const OP: &str = "surface::face_pair::facing_planes";

/// Two planes that face each other across material.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FacingPlanes {
    /// The distance between the planes, along the first plane's normal: the wall's thickness.
    /// Always greater than the kernel's zone tolerance.
    pub thickness: f64,
    /// A point on the plane halfway between them.
    pub mid_point: Point3,
    /// The unit normal of the first plane: the halfway plane's side toward the first plane.
    pub toward_first: Vec3,
}

pub fn finite(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// How far the points of two faces lie from `a`'s plane point, the reach over which the lean
/// between their planes is judged: `reach[0]` from `a.point`, and `reach[1]` from `b.point`
/// carried to `a.point` by the distance between the two points.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a reach that is negative or not a number.
pub fn pair_reach(
    op: &'static str,
    a: &OutwardPlane,
    b: &OutwardPlane,
    reach: [f64; 2],
) -> Result<f64> {
    if reach.iter().any(|r| r.is_nan() || *r < 0.0) {
        return Err(SolidError::InvalidInput {
            operation: op,
            reason: "a face's reach must be a number and not negative",
        });
    }
    Ok(reach[0].max((b.point - a.point).length() + reach[1]))
}

pub const DRAFT_OP: &str = "surface::face_pair::drafted_planes";

/// Two planes whose outward normals point apart, leaning apart past the zone tolerance over the
/// faces' reach: a drafted wall's two sides, and the plane halfway between them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DraftedPlanes {
    /// The angle between the two planes (radians), more than the lean [`facing_planes`] takes as
    /// parallel and less than a right angle.
    pub draft: f64,
    /// The same angle in degrees.
    pub draft_degrees: f64,
    /// The bisector: a point on it (the first plane's point dropped onto it) and its unit normal,
    /// toward the first plane's side.
    pub bisector: OutwardPlane,
    /// A frame in the bisector: the unit direction of the line the two planes meet in, and the
    /// unit direction at right angles to it in the bisector, so that `x` cross `y` is the
    /// bisector's normal.
    pub x: Vec3,
    /// See `x`.
    pub y: Vec3,
}

pub fn check_planes(op: &'static str, a: &OutwardPlane, b: &OutwardPlane) -> Result<(Vec3, Vec3)> {
    if !(finite(a.point) && finite(b.point) && finite(a.outward) && finite(b.outward)) {
        return Err(SolidError::InvalidInput {
            operation: op,
            reason: "a plane's point and normal must be finite",
        });
    }
    Ok((unit_normal(op, a.outward)?, unit_normal(op, b.outward)?))
}

/// The bisector of `a` and `b` (unit outward normals `ua` and `ub`, pointing apart, not
/// parallel): [`drafted_planes`] past its test. `Ok(None)` for normals too near parallel for
/// the line the planes meet in to have a direction.
pub fn bisector(
    a: &OutwardPlane,
    b: &OutwardPlane,
    ua: Vec3,
    ub: Vec3,
) -> Result<Option<DraftedPlanes>> {
    let cross = ua.cross(ub);
    let sine = cross.length();
    let Ok(x) = cross.unitize() else {
        return Ok(None);
    };
    // `ua - ub` is at least sqrt 2 long here (the normals point apart), so both unitize.
    let m = (ua - ub).unitize()?;
    let y = m.cross(x);
    // The bisector `da = db` is `p . (ua - ub) = pa . ua - pb . ub`. Its point nearest `pa`,
    // `pa + t m`, has `t |ua - ub| = (pa - pb) . ub`: read from `pa`, so neither point's distance
    // from the origin enters (two planes far out with one point give that point).
    let along = a.point.distance_along(b.point, ub) / (ua - ub).length();
    let point = a.point + (m * along);
    if !finite(point) {
        return Err(SolidError::InvalidInput {
            operation: DRAFT_OP,
            reason: "the bisector's point is past the representable range",
        });
    }
    let draft = det::atan2(sine, -ua.dot(ub));
    Ok(Some(DraftedPlanes {
        draft,
        draft_degrees: draft * 180.0 / crate::math::PI,
        bisector: OutwardPlane { point, outward: m },
        x,
        y,
    }))
}

/// How far apart a drafted wall's region and a neighbour's can stand where they only touch, as
/// a mid-sheet reads them (mm): its region is its faces seen along its bisector's normal, which
/// stands off a neighbour's, seen along its own, by up to half its thickness times
/// tan(draft / 2). Counted generously as `thickest` times the draft (radians) over 2, which is
/// more than that for every draft a wall pairs across.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a thickness or draft that is not finite or is negative.
pub fn drafted_contact_offset(thickest: f64, draft_degrees: f64) -> Result<f64> {
    if !(thickest.is_finite()
        && draft_degrees.is_finite()
        && thickest >= 0.0
        && draft_degrees >= 0.0)
    {
        return Err(SolidError::InvalidInput {
            operation: "surface::face_pair::drafted_contact_offset",
            reason: "the thickness and the draft must be finite and not negative",
        });
    }
    Ok(thickest * (draft_degrees * crate::math::PI / 180.0) * 0.5)
}

/// `plane` moved `by` behind itself, against its outward normal (a negative `by` moves it in
/// front): the face of a wall's material `by` in from that face.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a plane or distance that is not finite, or a normal of zero
/// length.
pub fn inset(plane: &OutwardPlane, by: f64) -> Result<OutwardPlane> {
    if !(finite(plane.point) && finite(plane.outward) && by.is_finite()) {
        return Err(SolidError::InvalidInput {
            operation: "surface::face_pair::inset",
            reason: "the plane and the distance must be finite",
        });
    }
    let n = unit_normal("surface::face_pair::inset", plane.outward)?;
    let point = plane.point - (n * by);
    if !finite(point) {
        return Err(SolidError::InvalidInput {
            operation: "surface::face_pair::inset",
            reason: "the moved plane's point is past the representable range",
        });
    }
    Ok(OutwardPlane { point, outward: n })
}
