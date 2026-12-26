// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::turning` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::turning::*;
pub(crate) use ::solidcore_geometry6::curve::curve::turning::*;
pub(crate) use ::solidcore_geometry8::curve::curve::turning::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part11: Sized {
    fn directional_ends(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        direction: Vec3,
    ) -> Result<[Point3; 2]>;
}

impl CurveInGeometry9Part11 for Curve {
    /// Points at the minimum and maximum of the trimmed curve's projection onto `direction`.
    ///
    /// # Errors
    /// A direction with no length, or a refusal of the curve's evaluation or extrema solve.
    fn directional_ends(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        direction: Vec3,
    ) -> Result<[Point3; 2]> {
        k.check_cancelled(OP)?;
        let (_, axis) = direction
            .length_and_unit()
            .ok_or_else(|| SolidError::invalid_input(OP, "the direction is zero or not finite"))?;
        let first = self.evaluate_point(k, interval.min())?;
        let mut low = first;
        let mut high = first;
        let mut include = |p: Point3| {
            if axis.dot(p - low) < 0.0 {
                low = p;
            }
            if axis.dot(p - high) > 0.0 {
                high = p;
            }
        };
        include(self.evaluate_point(k, interval.max())?);
        let (lo, hi) = (interval.min(), interval.max());
        let pieces = match self.kind() {
            CurveKind::BSpline(spline) => {
                let nl = spline.nurb.as_ref().ok_or_else(|| {
                    SolidError::invalid_input(OP, "the spline has no control points")
                })?;
                let past = spline.is_out_of_bounds_enabled().then_some((lo, hi));
                for &t in nl.knots().iter().filter(|&&t| t > lo && t < hi) {
                    k.check_cancelled(OP)?;
                    include(self.evaluate_point(k, t)?);
                }
                bspline_pieces(nl, past, |p| Some(projected(p, first, axis)))?
            }
            CurveKind::Hermite(h) => {
                // Translate the start to zero. The constant term cannot affect
                // the turning parameters and a large offset would mask small changes.
                let (c, d) = h.power_basis();
                let axis = axis.to_array().map(Ivl::from);
                let [(b, eb), (c, ec), (d, ed)] = [h.start_derivative(), c, d].map(|v| {
                    mid_and_error(crate::geom::interval_vector::dot(
                        v.to_array().map(Ivl::from),
                        axis,
                    ))
                });
                hermite_pieces([0.0, b, c, d], [eb, ec, ed], lo, hi)
            }
            CurveKind::Line(_) => None,
            _ => {
                let mut point = first;
                self.add_perpendicular_points(k, interval, axis, &mut point, &mut include)?;
                None
            }
        };
        let mut ranges = Vec::new();
        let mut nodes = 0;
        for piece in pieces.iter().flatten() {
            k.check_cancelled(OP)?;
            isolate(k, piece, lo, hi, &mut nodes, &mut ranges)?;
        }
        for (a, b) in ranges {
            for t in [a, b] {
                include(self.evaluate_point(k, t)?);
            }
        }
        Ok([low, high])
    }
}
