// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::section_order` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::surface::procedural_sweep::section_order::*;
pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::section_order::*;

pub(crate) use cylinder_slab::{slab_cylinder_band, CylinderSlab};

use super::screw_offset::ScrewOffsetSection;
use crate::blend::fillet_section::interval::box3::{
    boxed, cross, dot, norm, scale as scale_box, subtract, Box3,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::error::{Result, SolidError};
use crate::kernel::CancelToken;
use crate::math::Vec3;

/// Enclose the common point of a normal-offset flank, a cylinder and a
/// transverse cap. The height slab and pitch bound the unwrapped turn.
/// The cylinder's radius envelope and its axial drift bound the section radius.
///
/// # Errors
/// Invalid geometry or a crossing whose transversality cannot be proved.
pub fn thread_cap_corner(
    k: &crate::kernel::Kernel,
    wall: &super::ProceduralSweep,
    cylinder: &crate::surface::cone::Cone,
    cap: &crate::geom::axis2_placement::Axis2Placement,
    tolerance: f64,
) -> Result<Option<Vec3>> {
    use crate::blend::fillet_section::interval::sin_cos_certified;
    let (Some(source), Some(motion)) = (wall.normal_offset_source(), wall.screw()) else {
        return Ok(None);
    };
    let axis = motion.axis();
    let origin = motion.origin();
    let lead =
        Ivl::from(motion.pitch()) / Ivl::checked(std::f64::consts::TAU, std::f64::consts::TAU);
    if lead.mig() <= 0.0 {
        return Ok(None);
    }
    let cap_height = |radius| cap_slab(cap, origin, axis, lead, radius);
    let (radius, angular, axial) =
        if let Some(band) = parallel_cylinder_band(cylinder, origin, axis, tolerance)? {
            (band.radius, band.radius_by_angle, 0.0)
        } else {
            let cylinder = cylinder.canonical();
            let limit = 2.0 * cylinder.radius;
            if cylinder.semi_angle_deg != 0.0 || !limit.is_finite() || limit <= 0.0 {
                return Ok(None);
            }
            let Some(band) = slab_cylinder_band(
                &cylinder.origin,
                origin,
                axis,
                cap_height(limit)?,
                Ivl::from(cylinder.radius),
            ) else {
                return Ok(None);
            };
            if band.radius.hi >= limit {
                return Ok(None);
            }
            (band.radius, band.radius_by_angle, band.radius_by_height)
        };
    let [start, end] = source.points;
    let Some((radial, [e, normal])) = screw_meridian(origin, axis, &source.points) else {
        return Ok(None);
    };
    let k_axis = unit_screw_axis(axis)?;
    // The azimuth tangent has the orientation of k × e, while the
    // coordinate-plane proof provides its exact, signed cardinal direction.
    let f = if axis
        .cross(radial)
        .dot(Vec3::new(normal[0].lo, normal[1].lo, normal[2].lo))
        > 0.0
    {
        normal
    } else {
        normal.map(|x| Ivl::new(-x.hi, -x.lo))
    };
    let [w0, w1] = source.parameters.map(Ivl::from);
    let native = wall.profile().natural_interval();
    let domain = Ivl::new(
        ((Ivl::from(native.min()) - w0) / (w1 - w0)).hi,
        ((Ivl::from(native.max()) - w0) / (w1 - w0)).lo,
    );
    let fixed = |origin| Affine {
        origin,
        rate: Ivl::from(0.0),
    };
    let flank = Flank {
        section: source.section(motion)?,
        radius: Affine {
            origin: dot(
                subtract(boxed(start.to_array()), boxed(origin.to_array())),
                e,
            ),
            rate: dot(subtract(boxed(end.to_array()), boxed(start.to_array())), e),
        },
        distance: fixed(Ivl::from(source.distance)),
        radial,
        cancel: k.cancel.clone(),
    };
    let (root, rate, azimuth) = flank
        .inverse(domain, fixed(radius), Ivl::from(0.0))?
        .follow_cylinder(Ivl::from(0.0), angular, axial, lead)?;
    if azimuth > 0.0 {
        cap_axial_motion([cap, cap], axis, lead, radius, &root, rate, azimuth)?;
    }
    let height = cap_height(radius.hi)?;
    let angle = (height - root.height) / lead;
    let profile = root.parameter();
    let phase = flank
        .section
        .meridian_bounds(profile.lo, profile.hi, radial)?
        .phase;
    let turn = angle - phase;
    let (Some(&first), Some(&last)) = (wall.stations().first(), wall.stations().last()) else {
        return Ok(None);
    };
    if !(first <= turn.lo && turn.hi <= last) {
        return Ok(None);
    }
    let (sin, cos) = sin_cos_certified(angle);
    let mut bounds = boxed(origin.to_array());
    for (((coordinate, k), e), f) in bounds.iter_mut().zip(k_axis).zip(e).zip(f) {
        *coordinate = *coordinate + k * height + radius * (e * cos + f * sin);
    }
    let point = bounds.map(Ivl::mid);
    let enclosure = bounds
        .into_iter()
        .zip(point)
        .fold(Ivl::from(0.0), |sum, (x, p)| {
            sum + Ivl::from((x - Ivl::from(p)).mag())
        })
        .hi;
    let [x, y, z] = point;
    Ok((enclosure.is_finite() && enclosure <= tolerance).then_some(Vec3::new(x, y, z)))
}

/// Prove coaxiality about a signed coordinate axis and enclose the circle radius.
///
/// # Errors
/// A proved coaxial support has a nonpositive or unbounded radius.
pub fn coaxial_cylinder_radius(
    cone: &crate::surface::cone::Cone,
    origin: Vec3,
    axis: Vec3,
) -> Result<Option<Ivl>> {
    Ok(parallel_cylinder_band(cone, origin, axis, 0.0)?.map(|band| band.radius))
}

/// Enclose a parallel circular cylinder whose axis differs from the screw axis by
/// at most `centre_budget`. With transverse centre displacement q and ray direction e,
/// the positive root is q·e + sqrt(R² - |q|² + (q·e)²).
///
/// # Errors
/// A proved parallel support has a nonpositive or unbounded radius.
pub fn parallel_cylinder_band(
    cone: &crate::surface::cone::Cone,
    origin: Vec3,
    axis: Vec3,
    centre_budget: f64,
) -> Result<Option<CylinderBand>> {
    let frame = cone.canonical();
    if frame.semi_angle_deg != 0.0
        || ![Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z].contains(&axis)
    {
        return Ok(None);
    }
    let x = frame.origin.x_axis();
    let y = frame.origin.y_axis();
    if (axis.x != 0.0 && (x.x != 0.0 || y.x != 0.0))
        || (axis.y != 0.0 && (x.y != 0.0 || y.y != 0.0))
        || (axis.z != 0.0 && (x.z != 0.0 || y.z != 0.0))
        || (y != axis.cross(x) && y != -axis.cross(x))
    {
        return Ok(None);
    }
    let centre = frame.origin.origin();
    let displacement = |centre, origin, axis| {
        if axis != 0.0 || centre == origin {
            Ivl::from(0.0)
        } else {
            Ivl::from(centre) - Ivl::from(origin)
        }
    };
    let transverse = [
        displacement(centre.x, origin.x, axis.x),
        displacement(centre.y, origin.y, axis.y),
        displacement(centre.z, origin.z, axis.z),
    ];
    let circle = Ivl::from(frame.radius) * norm(boxed(x.to_array()));
    if circle.lo <= 0.0 || !circle.hi.is_finite() {
        return Err(bad("parallel circle radius is not finite and positive"));
    }
    if transverse.iter().all(|x| x.lo == 0.0 && x.hi == 0.0) {
        return Ok(Some(CylinderBand {
            circle_radius: circle,
            radius_by_circle: Ivl::from(1.0),
            radius: circle,
            radius_by_angle: 0.0,
        }));
    }
    let e = Ivl::from(norm(transverse).hi);
    if e.hi > centre_budget || circle.lo <= e.hi {
        return Ok(None);
    }
    let smallest_circle = Ivl::from(circle.lo);
    let square_root = (smallest_circle * smallest_circle - e * e).sqrt();
    // The positive root's derivative is R/sqrt(R²-|q|²+(q·e)²).
    // It is at least one, and its upper bound decreases as R grows.
    let gain = (smallest_circle / square_root).hi;
    let radius_by_angle = (e * (Ivl::from(1.0) + e / square_root)).hi;
    if !radius_by_angle.is_finite() || !gain.is_finite() {
        return Ok(None);
    }
    Ok(Some(CylinderBand {
        circle_radius: circle,
        radius_by_circle: Ivl::new(1.0, gain),
        radius: circle + Ivl::new(-e.hi, e.hi),
        radius_by_angle,
    }))
}
