// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) use ::solidcore_base::prism::profile::*;
pub(crate) use ::solidcore_geometry2::prism::profile::*;
pub(crate) use ::solidcore_geometry3::prism::profile::*;
pub(crate) use ::solidcore_geometry4::prism::profile::*;
pub(crate) use ::solidcore_geometry5::prism::profile::*;
pub(crate) use ::solidcore_geometry6::prism::profile::*;
pub(crate) use ::solidcore_geometry7::prism::profile::*;
use crate::methods::*;
 // NaN-refusing tests, kept as written

pub mod line_family;

use crate::math::det;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::fmt;

use crate::curve::curve::Curve;
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::{Result, SolidError};
use crate::eval::Frame;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::Bounded;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::crv_basic::CONIC_ANGLE_TOL_DEG;
use crate::nurbs::crv_common::DEFAULT_ANGLE_TOL;

pub(crate) use crossing::{loop_crosses, loops_meet, near_miss};
pub(crate) use crossing::{on_arc, on_seg};

/// `gamma_k = k u / (1 - k u)` (Higham §3.1): the kernel's one copy.
pub(crate) use crate::nurbs::math::gamma;

/// `seg` as the kernel's curve on `frame` at `level`, in the direction it runs: a line segment,
/// a circular arc (a circle of its own in the frame's plane, its angle 0 at the arc's start and
/// trimmed to the arc's sweep, so no two arcs share a curve and no trim crosses the circle's
/// seam; its net is proved on the arc where it is read back, [`super::read::planar_pieces`]; a
/// clockwise arc turns about the frame's reversed normal, so it runs as the segment does), a
/// conic or Bézier as its exact NURBS.
///
/// # Errors
///
/// `InvalidInput` for a frame whose axes are not orthonormal, a malformed segment, or an arc
/// that does not build at the kernel's `zone_tol_3d`: its `|sweep|` at most
/// [`smallest_arc_sweep`], or built as its closed circle (past a whole turn, or within 0.01
/// degrees short of one) with its end farther than `zone_tol_3d` from the arc's (past a turn,
/// [`largest_arc_sweep`]). [`check_regions`] holds the same rule at the zone tolerance it is given.
/// Those of the constructors.
pub fn curve_on_frame(k: &Kernel, frame: &Frame, level: f64, seg: &Seg2) -> Result<Curve> {
    if !frame_is_orthonormal(frame) || !level.is_finite() {
        return Err(SolidError::invalid_input(
            OP_CURVE,
            "a frame that is not orthonormal",
        ));
    }
    let at = |p: Point2| to_world(frame, p, level);
    match *seg {
        Seg2::Line { a, b } => Ok(Curve::from(Line::create_line_segment(
            3,
            at(a),
            at(b),
            None,
        )?)),
        Seg2::Arc {
            center,
            radius,
            start,
            sweep,
        } => {
            if !(start.is_finite() && sweep.is_finite() && radius.is_finite() && radius > 0.0) {
                return Err(SolidError::invalid_input(OP_CURVE, "a malformed segment"));
            }
            // An arc too short to build, or one the kernel would build as its closed circle
            // farther than the zone tolerance from the arc's end, is refused ([`arc_build`]).
            let build = arc_build(radius, sweep, k.tolerances.zone_tol_3d)
                .map_err(|reason| SolidError::invalid_input(OP_CURVE, reason))?;
            let (_, x, y, _) = axes(frame);
            let (y, s0) = if sweep >= 0.0 {
                (y, start)
            } else {
                (-y, -start)
            };
            // The arc's own circle, its angle 0 at the arc's start: two arcs of one circle are
            // two curves, so a boolean keeps the points where they meet, and the trim never
            // crosses the circle's seam nor runs past a whole turn, whatever the start.
            let (c, s) = (det::cos(s0), det::sin(s0));
            let placement = Axis2Placement::new(at(center), x * c + y * s, y * c - x * s);
            // The closed circle is asked for outright, so the builder's own full-turn window is
            // never what decides it.
            let deg = match build {
                ArcBuild::Closed => Extent1d::from_min_max(0.0, 360.0),
                ArcBuild::Open(deg) => Extent1d::from_min_max(0.0, deg),
            };
            let e = Ellipse::create_canonical_circle(k, &placement, radius, Some(&deg), None)?;
            Ok(Curve::from(e))
        }
        _ => {
            let span = seg
                .spans()
                .and_then(|mut s| s.pop())
                .ok_or_else(|| SolidError::invalid_input(OP_CURVE, "a malformed segment"))?;
            let degree = span
                .len()
                .checked_sub(1)
                .ok_or_else(|| SolidError::invalid_input(OP_CURVE, "a malformed segment"))?;
            let mut knots = vec![0.0; degree + 1];
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            let homogeneous: Vec<[f64; 4]> = span
                .iter()
                .map(|q| {
                    let p = at(point_of(*q));
                    [p.x * q[2], p.y * q[2], p.z * q[2], q[2]]
                })
                .collect();
            rational_curve(&knots, &homogeneous)
        }
    }
}
