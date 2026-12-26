// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::cylinder_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::intersect::surface_drop_lib::cylinder_section::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO_PARAM;
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::{WEIGHT_MAX, WEIGHT_MIN};
use crate::surface::cone::Cone;
use crate::surface::surface::{Surface, SurfaceKind};

/// Methods of [`Section`] that need more than its own crate has.
pub trait SectionInGeometry6: Sized {
    fn of(cone: &Cone) -> Option<Self>;
}

impl SectionInGeometry6 for Section {
    /// The section of a cylinder's NURB: its circle direction of degree 2, its linear
    /// direction of degree 1 with two rows of the same weights, the rows at two
    /// heights; `None` for any other.
    fn of(cone: &Cone) -> Option<Self> {
        if !cone.is_cylinder() {
            return None;
        }
        let rev = cone.rev();
        let nurb = rev.base().gw_nurb()?;
        let swap = rev.swap_uv();
        let position = rev.position();
        let axis = position.z_axis().unitize().ok()?;
        let x = position.x_axis();
        let e1 = (x - axis * x.dot(axis)).unitize().ok()?;
        let e2 = axis.cross(e1);
        let origin = position.origin();

        let (p, q) = nurb.degrees();
        let (circle_degree, linear_degree, circle_knots, linear_knots, n_circle, n_linear) = if swap
        {
            (q, p, nurb.v_knots(), nurb.u_knots(), nurb.m(), nurb.n())
        } else {
            (p, q, nurb.u_knots(), nurb.v_knots(), nurb.n(), nurb.m())
        };
        if circle_degree != 2 || linear_degree != 1 || n_linear != 1 {
            return None;
        }
        let at = |c: usize, l: usize| {
            let cpt = if swap { nurb.cpt(l, c) } else { nurb.cpt(c, l) };
            homogeneous(cpt.ok()?)
        };
        let row0: Vec<H4> = (0..=n_circle).map(|c| at(c, 0)).collect::<Option<_>>()?;
        let row1: Vec<H4> = (0..=n_circle).map(|c| at(c, 1)).collect::<Option<_>>()?;
        // the linear direction must be linear in the height: the same weights
        for (a, b) in row0.iter().zip(&row1) {
            if (a[3] - b[3]).abs() > 1e-12 * a[3].abs() || a[3] <= 0.0 {
                return None;
            }
        }
        let mut section = Self {
            origin,
            axis,
            e1,
            e2,
            radius: 0.0,
            segments: Vec::new(),
            joints: Vec::new(),
            v0: 0.0,
            h0: 0.0,
            dv: 0.0,
            swap,
        };
        let height = |p: H4| {
            let [_, _, h, w] = section.local(p);
            h / w
        };
        let h0 = height(*row0.first()?);
        let h1 = height(*row1.first()?);
        let v0 = *linear_knots.get(1)?;
        let v1 = *linear_knots.get(2)?;
        if h1 == h0 || v1 <= v0 {
            return None;
        }

        // the circle's Bezier segments in the section plane
        let mut segments = Vec::new();
        let mut joints: Vec<[f64; 2]> = Vec::new();
        let in_plane = |p: H4| {
            let [x, y, _, w] = section.local(p);
            [x / w, y / w]
        };
        for s in 2..=n_circle {
            let (lo, hi) = (*circle_knots.get(s)?, *circle_knots.get(s + 1)?);
            if lo >= hi {
                continue;
            }
            let b = bezier(&row0, circle_knots, 2, s, lo, hi)?;
            let [b0, b1, b2] = <[H4; 3]>::try_from(b).ok()?;
            let q = [in_plane(b0), in_plane(b1), in_plane(b2)];
            let w = [b0[3], b1[3], b2[3]];
            if w.iter().any(|&w| w <= 0.0) {
                return None;
            }
            joints.push(q[0]);
            segments.push(Segment::new([lo, hi], q, w)?);
            if s == n_circle {
                joints.push(q[2]);
            }
        }
        let first = *joints.first()?;
        let radius = det::hypot(first[0], first[1]);
        if segments.is_empty() || radius <= 0.0 {
            return None;
        }
        // the circle's two ends are one joint (the seam) when it is whole
        joints.dedup_by(|a, b| det::hypot(a[0] - b[0], a[1] - b[1]) <= 1e-12 * radius);
        if joints.len() > 1 {
            if let (Some(a), Some(b)) = (joints.first(), joints.last()) {
                if det::hypot(a[0] - b[0], a[1] - b[1]) <= 1e-12 * radius {
                    joints.pop();
                }
            }
        }
        section.radius = radius;
        section.segments = segments;
        section.joints = joints;
        section.v0 = v0;
        section.h0 = h0;
        section.dv = (v1 - v0) / (h1 - h0);
        Some(section)
    }
}

/// The NURB of a curve of a B-spline kind.
pub fn curve_nurb(curve: &Curve) -> Option<&NurbCurve> {
    let base = match curve.kind() {
        CurveKind::BSpline(c) => c,
        CurveKind::Line(c) => c.base(),
        CurveKind::Ellipse(c) => c.base(),
        CurveKind::Parabola(c) => c.base(),
        CurveKind::Hyperbola(c) => c.base(),
        _ => return None,
    };
    base.gw_nurb()
}
