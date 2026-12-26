// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::datum::surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::datum::surface::*;

use super::{extent, tilt_within, unit_or_no_direction, Analytic, DatumFailure, Line, Tolerances};
use crate::eval::{Frame, Surface};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::{Result, SolidError};
use std::f64::consts::FRAC_PI_2;

/// The analytic surface a record label is, with its parameters. Refuses (`NotAnalytic`) a
/// label that is not a plane, cylinder, cone, sphere or torus, and (`NoDirection`) a frame
/// whose axes do not give a unit normal.
pub fn analytic_of(s: &Surface) -> Result<Analytic> {
    match s {
        Surface::Plane {
            origin,
            u_axis,
            v_axis,
        } => Ok(Analytic::Plane {
            point: vec3(*origin),
            normal: unit(vec3(*u_axis).cross(vec3(*v_axis)))?,
        }),
        Surface::PlaneThrough {
            origin,
            u_point,
            v_point,
        } => {
            let o = vec3(*origin);
            Ok(Analytic::Plane {
                point: o,
                normal: unit((vec3(*u_point) - o).cross(vec3(*v_point) - o))?,
            })
        }
        Surface::Cylinder { frame, radius } => Ok(Analytic::Cylinder {
            origin: vec3(frame.origin),
            axis: frame_z(frame)?,
            radius: *radius,
        }),
        Surface::Cone {
            frame,
            radius_at_origin,
            half_angle,
        } => {
            let z = frame_z(frame)?;
            let origin = vec3(frame.origin);
            let t = det::tan(*half_angle);
            if t == 0.0 {
                return Ok(Analytic::Cylinder {
                    origin,
                    axis: z,
                    radius: *radius_at_origin,
                });
            }
            // r(v) = radius_at_origin + v t vanishes at v = -radius_at_origin / t.
            Ok(Analytic::Cone {
                apex: origin - z * (*radius_at_origin / t),
                axis: if *half_angle > 0.0 { z } else { -z },
                half_angle: half_angle.abs(),
            })
        }
        Surface::Sphere { frame, radius } => Ok(Analytic::Sphere {
            centre: vec3(frame.origin),
            radius: *radius,
        }),
        Surface::Torus {
            frame,
            major_radius,
            minor_radius,
            tube_start: _,
        } => Ok(Analytic::Torus {
            centre: vec3(frame.origin),
            axis: frame_z(frame)?,
            major: *major_radius,
            minor: *minor_radius,
        }),
        Surface::BallPatch { center, radius } => Ok(Analytic::Sphere {
            centre: vec3(*center),
            radius: *radius,
        }),
        _ => Err(SolidError::datum(OP, DatumFailure::NotAnalytic)),
    }
}
