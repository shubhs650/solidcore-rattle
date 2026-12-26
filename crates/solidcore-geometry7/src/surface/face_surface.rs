// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::face_surface` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::face_surface::*;

use crate::error::{Result, SolidError};
use crate::eval::form;
use crate::eval::sphere;
use crate::eval::Curve as RecordCurve;
use crate::eval::Surface as Record;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::surface::ball_patch::BallPatch;
use crate::surface::from_parameters::square_plane_axis;
use crate::surface::implicit::{AnalyticSupport, SupportKind};
use crate::surface::surface::{Surface, SurfaceKind};

/// A face's surface in the kernel.
#[derive(Debug, Clone)]
pub struct FaceSurface {
    /// The surface.
    pub surface: Surface,
    /// The face's parameter box in the surface's parameters (the face's uv domain).
    pub uv_domain: Extent2d,
    /// Whether the record's pcurves are in these parameters, so that they are the face's UV
    /// trims: true where the face's parameters are a NURBS's the record holds (a spline, a NURBS
    /// form, a ball patch's net) or a plane's (scaled by [`FaceSurface::scale`]), false where
    /// the kernel's parameters are its own (an analytic label's, a revolution's exact form),
    /// whose trims the kernel builds from the edges.
    pub trims: bool,
    /// The kernel's (u, v) of the record's, `[su u, sv v]`: a plane's parameters run along its
    /// axes made unit, so they are the record's times the axes' lengths; `[1, 1]` elsewhere.
    pub scale: [f64; 2],
}

/// A cylinder, cone, sphere or torus label's numbers as the kernel's support: the frame copied
/// as stored (its axes are checked by [`AnalyticSupport::build`]), a cone's half angle in
/// degrees. A torus's tube start moves only its parametrisation, which is its form's here.
pub fn label_support(label: &Record) -> Option<AnalyticSupport> {
    let placement = |f: &crate::eval::Frame| {
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        crate::geom::axis2_placement::Axis2Placement::from_stored(
            Point3::new(f.origin[0], f.origin[1], f.origin[2]),
            v(f.x_axis),
            v(f.y_axis),
        )
    };
    Some(match label {
        Record::Cylinder { frame, radius } => AnalyticSupport::Cylinder {
            placement: placement(frame),
            radius: *radius,
        },
        Record::Cone {
            frame,
            radius_at_origin,
            half_angle,
        } => AnalyticSupport::Cone {
            placement: placement(frame),
            base_radius: *radius_at_origin,
            semi_angle_deg: half_angle.to_degrees(),
        },
        Record::Sphere { frame, radius } => AnalyticSupport::Sphere {
            placement: placement(frame),
            radius: *radius,
        },
        Record::Torus {
            frame,
            major_radius,
            minor_radius,
            ..
        } => AnalyticSupport::Torus {
            placement: placement(frame),
            major_radius: *major_radius,
            minor_radius: *minor_radius,
        },
        _ => return None,
    })
}

/// The record's label of an analytic support: its own numbers, frame copied (no cross
/// product), angles in radians.
pub fn support_record(support: AnalyticSupport) -> Result<Record> {
    use crate::geom::axis2_placement::Axis2Placement;
    let frame = |p: &Axis2Placement| {
        let (o, x, y) = p.canonical();
        crate::eval::Frame {
            origin: [o.x, o.y, o.z],
            x_axis: [x.x, x.y, x.z],
            y_axis: [y.x, y.y, y.z],
        }
    };
    Ok(match support {
        AnalyticSupport::Cylinder { placement, radius } => Record::Cylinder {
            frame: frame(&placement),
            radius,
        },
        AnalyticSupport::Cone {
            placement,
            base_radius,
            semi_angle_deg,
        } => Record::Cone {
            frame: frame(&placement),
            radius_at_origin: base_radius,
            half_angle: semi_angle_deg.to_radians(),
        },
        AnalyticSupport::Sphere { placement, radius } => Record::Sphere {
            frame: frame(&placement),
            radius,
        },
        AnalyticSupport::Torus {
            placement,
            major_radius,
            minor_radius,
        } => Record::Torus {
            frame: frame(&placement),
            major_radius,
            minor_radius,
            tube_start: 0.0,
        },
        AnalyticSupport::Plane { .. } => {
            return Err(SolidError::invalid_input(
                OP_BACK,
                "a plane read as another kind",
            ))
        }
    })
}

/// Verify that a rational NURBS proved to lie on an analytic surface of revolution does not
/// wrap past 360° (unless `allow_multi_turn_cylinder`, which instead requires >360° along the
/// winding axis and <=1e-6 along the generator) or fold back on itself along its control polygon.
#[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN-refusing guards
pub fn non_overlapping_sweep(net: &BSplineSurface, support: &AnalyticSupport) -> bool {
    valid_sweep(net, support, false)
}

#[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN-refusing guards
pub fn valid_sweep(
    net: &BSplineSurface,
    support: &AnalyticSupport,
    allow_multi_turn_cylinder: bool,
) -> bool {
    use core::f64::consts::{PI, TAU};
    let Some(nurb) = net.gw_nurb() else {
        return false;
    };
    let Some(rows) = nurb
        .rows()
        .map(|row| {
            row.iter()
                .map(|c| {
                    let w = if c.w == crate::nurbs::math::NOW {
                        1.0
                    } else {
                        c.w
                    };
                    (w.is_finite()
                        && w > 0.0
                        && c.x.is_finite()
                        && c.y.is_finite()
                        && c.z.is_finite())
                    .then(|| Vec3::new(c.x / w, c.y / w, c.z / w))
                })
                .collect::<Option<Vec<Vec3>>>()
        })
        .collect::<Option<Vec<Vec<Vec3>>>>()
    else {
        return false;
    };
    let (nu, nv) = (rows.len(), rows.first().map_or(0, Vec::len));
    if nu < 2 || nv < 2 || rows.iter().any(|r| r.len() != nv) {
        return false;
    }
    let (origin, axis, torus_major) = match support {
        AnalyticSupport::Cylinder { placement, .. }
        | AnalyticSupport::Cone { placement, .. }
        | AnalyticSupport::Sphere { placement, .. } => {
            let (o, x, y) = placement.canonical();
            (o, x.cross(y), None)
        }
        AnalyticSupport::Torus {
            placement,
            major_radius,
            ..
        } => {
            let (o, x, y) = placement.canonical();
            (o, x.cross(y), Some(*major_radius))
        }
        AnalyticSupport::Plane { .. } => return false,
    };

    let monotone_turn_about = |seq: &[Vec3], o: Vec3, z: Vec3| -> Option<f64> {
        let mut prev: Option<Vec3> = None;
        let mut total = 0.0_f64;
        let mut sign = 0.0_f64;
        for &p in seq {
            let d = p - o;
            let r = d - z * d.dot(z);
            let len = r.length();
            if !(len > 1e-9) {
                continue;
            }
            let dir = r * (1.0 / len);
            if let Some(p_dir) = prev {
                let sin = z.dot(p_dir.cross(dir));
                let cos = p_dir.dot(dir);
                let step = crate::math::det::atan2(sin, cos);
                if !step.is_finite() || step.abs() >= PI - 1e-6 {
                    return None;
                }
                if step.abs() > 1e-9 {
                    if sign == 0.0 {
                        sign = step.signum();
                    } else if step * sign < -1e-9 {
                        return None;
                    }
                }
                total += step;
            }
            prev = Some(dir);
        }
        Some(total.abs())
    };

    let row_reach = |j: usize| -> f64 {
        rows.iter()
            .filter_map(|r| r.get(j))
            .map(|&p| {
                let d = p - origin;
                (d - axis * d.dot(axis)).length()
            })
            .fold(0.0_f64, f64::max)
    };
    let Some(best_j) = (0..nv).max_by(|&a, &b| row_reach(a).total_cmp(&row_reach(b))) else {
        return false;
    };
    let u_seq: Vec<Vec3> = rows.iter().filter_map(|r| r.get(best_j).copied()).collect();
    let Some(u_turn) = monotone_turn_about(&u_seq, origin, axis) else {
        return false;
    };

    let col_reach = |i: usize| -> f64 {
        rows.get(i).map_or(0.0, |r| {
            r.iter()
                .map(|&p| {
                    let d = p - origin;
                    (d - axis * d.dot(axis)).length()
                })
                .fold(0.0_f64, f64::max)
        })
    };
    let Some(best_i) = (0..nu).max_by(|&a, &b| col_reach(a).total_cmp(&col_reach(b))) else {
        return false;
    };
    let Some(v_seq) = rows.get(best_i) else {
        return false;
    };
    let Some(v_turn) = monotone_turn_about(v_seq, origin, axis) else {
        return false;
    };
    if allow_multi_turn_cylinder {
        if !matches!(support, AnalyticSupport::Cylinder { .. })
            || !(u_turn.max(v_turn) > TAU + 1e-6)
            || !(u_turn.min(v_turn) <= 1e-6)
        {
            return false;
        }
    } else if !(u_turn <= TAU + 1e-6 && v_turn <= TAU + 1e-6) {
        return false;
    }

    let meridian = if u_turn >= v_turn { v_seq } else { &u_seq };
    if let Some(major) = torus_major {
        // Check the tube sweep along the meridian direction (the one with smaller axis turn).
        let Some(e_r) = meridian.iter().find_map(|&p| {
            let d = p - origin;
            (d - axis * d.dot(axis)).unitize().ok()
        }) else {
            return false;
        };
        let tube_centre = origin + e_r * major;
        let tube_axis = axis.cross(e_r);
        let Some(tube_turn) = monotone_turn_about(meridian, tube_centre, tube_axis) else {
            return false;
        };
        if !(tube_turn <= TAU + 1e-6) {
            return false;
        }
    } else {
        // Check that the generator direction never folds back on itself (axial monotonicity for
        // cylinders/cones, latitude monotonicity for spheres).
        let monotone_scalar = |vals: &[f64]| -> bool {
            let mut sign = 0.0_f64;
            for (&a, &b) in vals.iter().zip(vals.iter().skip(1)) {
                let step = b - a;
                if !step.is_finite() {
                    return false;
                }
                if step.abs() > 1e-9 {
                    if sign == 0.0 {
                        sign = step.signum();
                    } else if step * sign < -1e-9 {
                        return false;
                    }
                }
            }
            sign != 0.0
        };
        let coords: Vec<f64> = match support {
            AnalyticSupport::Cylinder { .. } | AnalyticSupport::Cone { .. } => {
                meridian.iter().map(|&p| (p - origin).dot(axis)).collect()
            }
            AnalyticSupport::Sphere { .. } => meridian
                .iter()
                .map(|&p| {
                    let d = p - origin;
                    let z = d.dot(axis);
                    let r = (d - axis * z).length();
                    crate::math::det::atan2(z, r)
                })
                .collect(),
            _ => return false,
        };
        if !monotone_scalar(&coords) {
            return false;
        }
    }
    true
}

/// Propose an analytic candidate (cylinder, cone, sphere or ring torus) from a canonicalised
/// revolution meridian in the half-plane `(x_ref, axis)`. The caller MUST certify the candidate
/// against the NURBS net via [`crate::surface::implicit::lies_on`].
#[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN-refusing guards
pub fn analytic_from_meridian(
    origin: Vec3,
    axis: Vec3,
    profile: &RecordCurve,
) -> Option<AnalyticSupport> {
    use crate::geom::axis2_placement::Axis2Placement;
    let seed = if axis.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let x_ref = (seed - axis * seed.dot(axis)).unitize().ok()?;
    let y_ref = axis.cross(x_ref);
    let eval = crate::eval::CurveEval::new(profile).ok()?;
    let [t0, t1] = match profile {
        RecordCurve::Line { .. } => [0.0, 1.0],
        RecordCurve::Circle { .. } | RecordCurve::Ellipse { .. } => [0.0, core::f64::consts::TAU],
        RecordCurve::Polyline { points } if points.len() >= 2 => [0.0, (points.len() - 1) as f64],
        RecordCurve::Spline { knots, .. } | RecordCurve::RationalSpline { knots, .. } => {
            [*knots.first()?, *knots.last()?]
        }
        _ => return None,
    };
    if !(t0.is_finite() && t1.is_finite() && t0 < t1) {
        return None;
    }
    let rz = |t: f64| -> Option<(f64, f64)> {
        let p = eval.point(t)? - origin;
        let r = p.dot(x_ref);
        let z = p.dot(axis);
        (r.is_finite() && z.is_finite()).then_some((r, z))
    };
    let (r0, z0) = rz(t0)?;
    let (rm, zm) = rz(0.5 * (t0 + t1))?;
    let (r1, z1) = rz(t1)?;
    let (dr, dz) = (r1 - r0, z1 - z0);
    let chord_sq = dr * dr + dz * dz;
    if !(chord_sq > 1e-18) {
        return None;
    }
    let chord = chord_sq.sqrt();
    let cross = (rm - r0) * dz - (zm - z0) * dr;
    if cross.abs() <= 1e-9 * chord_sq {
        // Straight meridian: cylinder or cone.
        if dz.abs() <= 1e-9 * chord {
            return None;
        }
        if dr.abs() <= 1e-9 * (1.0 + r0.abs() + r1.abs() + dz.abs()) {
            let radius = 0.5 * (r0 + r1);
            if !(radius > 0.0) {
                return None;
            }
            return Some(AnalyticSupport::Cylinder {
                placement: Axis2Placement::from_stored(origin, x_ref, y_ref),
                radius,
            });
        }
        let semi_angle_deg = crate::math::det::atan(dr / dz).to_degrees();
        let base_origin = origin + axis * z0;
        return Some(AnalyticSupport::Cone {
            placement: Axis2Placement::from_stored(base_origin, x_ref, y_ref),
            base_radius: r0,
            semi_angle_deg,
        });
    }
    // Curved meridian: circumcircle of the three points `(r0, z0)`, `(rm, zm)`, `(r1, z1)`.
    let (ar, az) = (rm - r0, zm - z0);
    let (br, bz) = (r1 - r0, z1 - z0);
    let denom = 2.0 * (ar * bz - az * br);
    if !(denom.is_finite() && denom.abs() > 1e-12) {
        return None;
    }
    let a2 = ar * ar + az * az;
    let b2 = br * br + bz * bz;
    let rc = r0 + (a2 * bz - b2 * az) / denom;
    let zc = z0 + (ar * b2 - br * a2) / denom;
    let (dr0, dz0) = (r0 - rc, z0 - zc);
    let radius = (dr0 * dr0 + dz0 * dz0).sqrt();
    if !(rc.is_finite() && zc.is_finite() && radius.is_finite() && radius > 0.0) {
        return None;
    }
    let centre_origin = origin + axis * zc;
    if rc.abs() <= 1e-9 * (1.0 + radius) {
        Some(AnalyticSupport::Sphere {
            placement: Axis2Placement::from_stored(centre_origin, x_ref, y_ref),
            radius,
        })
    } else if rc > radius * (1.0 + 1e-9) {
        Some(AnalyticSupport::Torus {
            placement: Axis2Placement::from_stored(centre_origin, x_ref, y_ref),
            major_radius: rc,
            minor_radius: radius,
        })
    } else {
        None
    }
}

/// Convert a derived analytic support to a record surface valid without a separate NURBS form:
/// positive cone half-angle in `(0, pi/2)` with non-negative `radius_at_origin`, and ring torus
/// with `major_radius > minor_radius`.
pub fn normalised_analytic_record(support: AnalyticSupport, ref_pt: Vec3) -> Option<Record> {
    let make_frame = |o: Vec3, x: Vec3, y: Vec3| crate::eval::Frame {
        origin: [o.x, o.y, o.z],
        x_axis: [x.x, x.y, x.z],
        y_axis: [y.x, y.y, y.z],
    };
    match support {
        AnalyticSupport::Cylinder { placement, radius } => {
            if !(radius.is_finite() && radius > 0.0) {
                return None;
            }
            let (o, x, y) = placement.canonical();
            Some(Record::Cylinder {
                frame: make_frame(o, x, y),
                radius,
            })
        }
        AnalyticSupport::Cone {
            placement,
            base_radius,
            semi_angle_deg,
        } => {
            let (mut o, x, mut y) = placement.canonical();
            let mut z = x.cross(y);
            let mut half = semi_angle_deg.to_radians();
            let mut r = base_radius;
            if !(half.is_finite() && r.is_finite())
                || half.abs() <= 1e-12
                || half.abs() >= core::f64::consts::FRAC_PI_2 - 1e-12
            {
                return None;
            }
            if half < 0.0 {
                y = -y;
                z = -z;
                half = -half;
            }
            if r < 0.0 {
                let h = (ref_pt - o).dot(z);
                let shifted = r + h * crate::math::det::tan(half);
                if !(shifted.is_finite() && shifted >= 0.0) {
                    return None;
                }
                o += z * h;
                r = shifted;
            }
            Some(Record::Cone {
                frame: make_frame(o, x, y),
                radius_at_origin: r,
                half_angle: half,
            })
        }
        AnalyticSupport::Sphere { placement, radius } => {
            if !(radius.is_finite() && radius > 0.0) {
                return None;
            }
            let (o, x, y) = placement.canonical();
            Some(Record::Sphere {
                frame: make_frame(o, x, y),
                radius,
            })
        }
        AnalyticSupport::Torus {
            placement,
            major_radius,
            minor_radius,
        } => {
            if !(major_radius.is_finite()
                && minor_radius.is_finite()
                && minor_radius > 0.0
                && major_radius > minor_radius * (1.0 + 1e-9))
            {
                return None;
            }
            let (o, x, y) = placement.canonical();
            Some(Record::Torus {
                frame: make_frame(o, x, y),
                major_radius,
                minor_radius,
                tube_start: 0.0,
            })
        }
        AnalyticSupport::Plane { .. } => None,
    }
}
