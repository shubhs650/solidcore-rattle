// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::knot_lines` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::knot_lines::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::knot_lines::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::knot_lines::*;

use crate::error::{ignored, Result};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO_PARAM, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::knots::Side;
use crate::surface::surface::p1::evaluate_1st_derivatives;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;

/// Methods of [`KnotLine`] that need more than its own crate has.
pub trait KnotLineInGeometry9: Sized {
    fn jumps_at(&self, k: &Kernel, surface: &Surface, uv: Point2) -> Result<bool>;
}

impl KnotLineInGeometry9 for KnotLine {
    /// Whether a first derivative of `surface` jumps across this line at `uv` (put on the
    /// line): its two sides differ by more than [`JUMP`] of the longer one, as in
    /// [`KnotLines::settle`] (#18488). Where a side cannot be evaluated, nothing is known to
    /// jump.
    ///
    /// # Errors
    ///
    /// [`crate::error::SolidError::Unported`] and cancellation from the evaluations.
    fn jumps_at(&self, k: &Kernel, surface: &Surface, uv: Point2) -> Result<bool> {
        let on = self.put_on(uv);
        let across = if self.direction == SurfParamType::U {
            (Side::Right, Side::Left)
        } else {
            (Side::Left, Side::Right)
        };
        let ahead = ignored(evaluate_1st_derivatives(
            k,
            surface,
            on,
            Side::Left,
            Side::Left,
        ))?;
        let behind = ignored(evaluate_1st_derivatives(k, surface, on, across.0, across.1))?;
        Ok(ahead.zip(behind).is_some_and(|((_, au, av), (_, bu, bv))| {
            derivative_jumps(au, bu) || derivative_jumps(av, bv)
        }))
    }
}
