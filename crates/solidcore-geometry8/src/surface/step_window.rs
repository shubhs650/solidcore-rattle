// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::step_window` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::step_window::*;
pub(crate) use ::solidcore_geometry7::surface::step_window::*;
use crate::methods::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::local_solve1d::{EvalFunction, FunctionValue, LocalSolve1d};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point2, Point3, Vec3, EFF_ZERO};
use crate::nurbs::b_spline_surface::p1::LocationType;
use crate::nurbs::b_spline_surface_n_lib::EvaluateFlags;
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::math::{CPoint, NOW};
use crate::nurbs::nurbs_crv::create_bez_segments;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_point_solve::p2::with_out_of_bounds_enabled;

/// Methods of [`EdgeCurve`] that need more than its own crate has.
pub trait EdgeCurveInGeometry8<'a>: Sized {
    fn at(&self, k: &Kernel, t: f64, left: bool) -> Result<(Point3, Vec3)>;
    fn toward(&self, k: &Kernel, t: f64, other: f64) -> Result<Vec3>;
}

impl<'a> EdgeCurveInGeometry8<'a> for EdgeCurve<'a> {
    /// The point and the tangent along the parameter at `t` (from the left when
    /// `left`).
    fn at(&self, k: &Kernel, t: f64, left: bool) -> Result<(Point3, Vec3)> {
        let d = match self.curve.kind() {
            CurveKind::Line(l) => l.evaluate_step(t, 1),
            CurveKind::Ellipse(e) => e.evaluate_step(t, 1)?,
            _ => self.curve.evaluate(k, t, 1, left, false)?,
        };
        match (d.first(), d.get(1)) {
            (Some(&p), Some(&dp)) => Ok((p, dp)),
            _ => Err(SolidError::invalid_input(OP, "no curve derivative")),
        }
    }

    /// The tangent at `t` pointing into the piece towards `other`: where the piece's
    /// points lie seen from `t`.
    fn toward(&self, k: &Kernel, t: f64, other: f64) -> Result<Vec3> {
        let left = other < t;
        let (_, dp) = self.at(k, t, left)?;
        Ok(if left { -dp } else { dp })
    }
}
