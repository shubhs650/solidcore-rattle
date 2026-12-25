// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::from_parameters` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::eval::{Frame, Surface as Record};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::math::gamma;
use crate::nurbs::math::{CPoint, NOW};
use crate::surface::implicit::{lies_on, Implicit};
use crate::surface::plane::Plane;

pub const OP: &str = "surface::from_parameters::from_parameters";

/// A spline box `r` finite, increasing and within the knot domain of `knots`.
pub fn in_knots(r: [f64; 2], knots: &[f64]) -> Result<()> {
    let (Some(&a), Some(&b)) = (knots.first(), knots.last()) else {
        return Err(SolidError::invalid_input(OP, "the spline has no knots"));
    };
    if !(r[0].is_finite() && r[1].is_finite() && r[0] < r[1] && r[0] >= a && r[1] <= b) {
        return Err(SolidError::invalid_input(
            OP,
            "the box is not finite, increasing and within the knots",
        ));
    }
    Ok(())
}

/// The box `u x v` as given.
pub fn given(u: [f64; 2], v: [f64; 2]) -> Extent2d {
    Extent2d::from_bounds(u[0], v[0], u[1], v[1])
}

/// A frame's origin, x, y and z axes, its x and y checked unit and square to rounding.
pub fn axes(f: &Frame) -> Result<(Point3, Vec3, Vec3, Vec3)> {
    let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    let (x, y) = (v(f.x_axis), v(f.y_axis));
    if !axes_are_orthonormal(x, y) {
        return Err(SolidError::invalid_input(
            OP,
            "the frame's axes are not unit and square",
        ));
    }
    Ok((v(f.origin), x, y, x.cross(y)))
}

/// Whether a record plane's axes are square to the rounding of their dot product, as
/// [`plane`] requires and the record writes them ([`square_plane_axis`]).
#[must_use]
pub fn plane_axes_square(du: Vec3, dv: Vec3) -> bool {
    du.dot(dv).abs() <= gamma(3) * du.length() * dv.length()
}

/// A plane record whose axes are neither square nor a hair off it ([`square_record_plane`]
/// squares those): its origin and its two axes, each of some length and not parallel. `None`
/// for any other record, and for axes of no length or parallel (refused as a plane is).
pub fn skew_plane(record: &Record) -> Option<(Point3, Vec3, Vec3)> {
    let v3 = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    let p3 = |a: [f64; 3]| Point3::new(a[0], a[1], a[2]);
    let (o, du, dv) = match record {
        Record::Plane {
            origin,
            u_axis,
            v_axis,
        } => (p3(*origin), v3(*u_axis), v3(*v_axis)),
        Record::PlaneThrough {
            origin,
            u_point,
            v_point,
        } => {
            let o = p3(*origin);
            (o, p3(*u_point) - o, p3(*v_point) - o)
        }
        _ => return None,
    };
    let (a, b) = (du.length(), dv.length());
    let finite = a.is_finite() && b.is_finite() && a > 0.0 && b > 0.0;
    let crossing = du.cross(dv).length() > gamma(3) * a * b;
    (finite && crossing && !plane_axes_near_square(du, dv)).then_some((o, du, dv))
}

/// Whether a record plane's axes are off square by no more than the kernel's placement keeps
/// (`SetCanonical` keeps unit axes with `|x·y| ≤ EFF_ZERO`), to the rounding of their dot
/// product: the axes [`square_record_plane`] squares.
#[must_use]
fn plane_axes_near_square(du: Vec3, dv: Vec3) -> bool {
    du.dot(dv).abs() <= (EFF_ZERO + gamma(3)) * du.length() * dv.length()
}

/// A plane's y axis made square to its x: `y` itself when it is square to `x` to the rounding
/// the reader takes ([`plane_axes_square`]), else `y` with its part along `x` taken out and
/// made unit again. A placement keeps axes up to 10⁻¹² off square (`SetCanonical`), and a
/// plane fitted through far corners can be off by 10⁻¹⁴, which the record writes square and
/// reads square (solidcore#3377, [`square_record_plane`]).
/// `None` when two passes do not square it (axes parallel, or NaN); the reader refuses an axis
/// that is not finite on its own.
pub fn square_plane_axis(x: Vec3, y: Vec3) -> Option<Vec3> {
    let mut y = y;
    for _ in 0..2 {
        if plane_axes_square(x, y) {
            return Some(y);
        }
        let off = y - x * (x.dot(y) / x.length_squared());
        let len = off.length();
        if !(len.is_finite() && len > 0.0) {
            return None;
        }
        y = off / len;
    }
    plane_axes_square(x, y).then_some(y)
}

/// A `Plane` record whose axes are off square, but by no more than the kernel's placement
/// keeps ([`plane_axes_near_square`]; records written before solidcore#3377 carry about
/// 10⁻¹⁴), as the record with its v axis made square to its u ([`square_plane_axis`]) at its
/// own scale: unit where the kernel's placement takes it as unit ([`axis_scale`]), else its
/// length. `None` for every other record, which is read as it is ([`plane`] refuses a plane
/// further off square).
///
/// The plane's origin, u axis, normal and point set stay. A point at the record's `(u, v)`
/// moves along u by at most the skew angle times its distance `|v dv|` from the origin along
/// v, as the writer's squaring moves it ([`crate::surface::face_surface::record_face`]).
pub fn square_record_plane(record: &Record) -> Option<Record> {
    let Record::Plane {
        origin,
        u_axis,
        v_axis,
    } = record
    else {
        return None;
    };
    let v3 = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    let (du, dv) = (v3(*u_axis), v3(*v_axis));
    if plane_axes_square(du, dv) || !plane_axes_near_square(du, dv) {
        return None;
    }
    let y = square_plane_axis(du, dv)?;
    let y = if axis_scale(dv) == 1.0 {
        y
    } else {
        y * dv.length()
    };
    plane_axes_square(du, y).then_some(Record::Plane {
        origin: *origin,
        u_axis: *u_axis,
        v_axis: [y.x, y.y, y.z],
    })
}

/// How far a plane's parameter runs along its unit axis for a unit of the record's along
/// `axis`: the axis's length, except that an axis unit to the rounding the kernel's placement
/// keeps it as it is (`SetCanonical`) is the placement's axis itself, so the scale is 1 and
/// the record's parameters are the kernel's exactly.
#[must_use]
pub fn axis_scale(axis: Vec3) -> f64 {
    let kept = Axis2Placement::new(Point3::new(0.0, 0.0, 0.0), axis, Vec3::new(0.0, 0.0, 0.0));
    if kept.x_axis() == axis {
        1.0
    } else {
        axis.length()
    }
}
