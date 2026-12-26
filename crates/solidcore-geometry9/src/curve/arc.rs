// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::arc` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::arc::*;
use crate::methods::*;

use crate::math::det;
use std::f64::consts::{PI, TAU};

use crate::curve::curve::Curve;
use crate::curve::ellipse::Ellipse;
use crate::curve::path::PathPiece;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::{
    difference, distance, dot, gamma, scaled, unit, unit_error, Bounded, Verdict,
};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::crv_common::DEFAULT_ANGLE_TOL;

/// Methods of [`Ellipse`] that need more than its own crate has.
pub trait EllipseInGeometry9: Sized {
    fn arc(k: &Kernel, arc: &ArcDefinition) -> Result<Self>;
}

impl EllipseInGeometry9 for Ellipse {
    /// The circle of an arc's definition ([`ArcDefinition::placement`]), its parameter
    /// starting at the arc's start: the placement's axes turned by `start` in their
    /// plane, its angular domain `[0, sweep]` in degrees. A sweep within the kernel's
    /// angular tolerance at the radius of a full turn (the zone tolerance over the
    /// radius, so the end is within the zone tolerance of the start) is the closed
    /// circle, `[0, 360]`; any shorter sweep is an open arc ending at `end`.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a radius or angles not finite, a radius not above
    /// [`MIN_ARC`], or a sweep not in `(MIN_ARC, 2 pi]` (to a relative `1e-12`); those
    /// of [`ArcDefinition::placement`] and [`Ellipse::create_canonical_circle`].
    fn arc(k: &Kernel, arc: &ArcDefinition) -> Result<Self> {
        if ![arc.radius, arc.start, arc.end]
            .iter()
            .all(|x| x.is_finite())
        {
            return Err(SolidError::invalid_input(OP_ARC, "not finite"));
        }
        let placement = arc.placement()?;
        let sweep = arc.end - arc.start;
        let radius_ok = arc.radius > MIN_ARC;
        let sweep_ok = sweep > MIN_ARC && sweep <= TAU * (1.0 + 1e-12);
        if !(radius_ok && sweep_ok) {
            return Err(SolidError::invalid_input(
                OP_ARC,
                "radius or sweep out of range",
            ));
        }
        // The circle's own parameter starts at the arc's start: the kernel takes
        // intervals in degrees within [-360, 360]. Both axes stay in the placement's
        // plane.
        let (x, y) = (placement.x_axis(), placement.y_axis());
        let (cos, sin) = (det::cos(arc.start), det::sin(arc.start));
        let frame = Axis2Placement::new(arc.centre, x * cos + y * sin, y * cos - x * sin);
        // A full turn to within the kernel's angular tolerance at this radius (its zone
        // tolerance over the radius: the end then lies within the zone tolerance of the
        // start) is the closed circle; anything shorter is an open arc.
        let angular_tol = k.tolerances.zone_tol_3d / arc.radius;
        let full_turn = TAU - sweep <= angular_tol;
        let degrees = if full_turn {
            360.0
        } else {
            (sweep * 180.0 / PI).min(360.0)
        };
        let interval = Extent1d::from_min_max(0.0, degrees);
        let mut circle =
            Self::create_canonical_circle(k, &frame, arc.radius, Some(&interval), None)?;
        // The circle's NURB closes any sweep past 360 - DEFAULT_ANGLE_TOL degrees, moving
        // its end onto its start (and its domain then ends at 360): an open arc that near
        // a full turn is made again over its own domain, closing only within the angular
        // tolerance.
        if !full_turn && degrees > 360.0 - DEFAULT_ANGLE_TOL {
            circle.make_open_arc_nurb(k, interval, angular_tol * 180.0 / PI)?;
        }
        Ok(circle)
    }
}
