// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib::knot_lines` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::knot_lines::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::knot_lines::*;
use crate::methods::*;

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

/// Methods of [`KnotLines`] that need more than its own crate has.
pub trait KnotLinesInGeometry8: Sized {
    fn settle(&self, k: &Kernel, surface: &Surface, uv: Point2) -> Result<(Point2, [bool; 2])>;
}

impl KnotLinesInGeometry8 for KnotLines {
    /// `uv` put on each line within the parameter zero of it across which `surface` is
    /// smooth there and a first derivative jumps (module docs), and whether it is then on
    /// a `u = knot` line and on a `v = knot` line. Across a crease, where the two sides'
    /// derivatives agree, or where the surface cannot be evaluated, `uv` keeps its
    /// parameter and is on no line.
    ///
    /// # Errors
    ///
    /// [`crate::error::SolidError::Unported`] and cancellation from the normals.
    fn settle(&self, k: &Kernel, surface: &Surface, uv: Point2) -> Result<(Point2, [bool; 2])> {
        let near = self.on_lines(uv);
        let [mut on_u_line, mut on_v_line] = self.lines_through(near);
        if !(on_u_line || on_v_line) {
            return Ok((uv, [false; 2]));
        }
        // the unit normal and the first derivatives from the sides given
        let side = |u_side, v_side| -> Result<Option<(Vec3, Vec3, Vec3)>> {
            let normal = ignored(surface.evaluate_normal(k, near, u_side, v_side))?;
            let derivatives = ignored(evaluate_1st_derivatives(k, surface, near, u_side, v_side))?;
            Ok(normal
                .zip(derivatives)
                .map(|(normal, (_, du, dv))| (normal, du, dv)))
        };
        let ahead = side(Side::Left, Side::Left)?;
        // smooth across the line, and a first derivative that jumps there
        let turns_a_corner = |behind: Option<(Vec3, Vec3, Vec3)>| {
            ahead.zip(behind).is_some_and(|(a, b)| {
                a.0.dot(b.0) >= SMOOTH_COSINE
                    && (derivative_jumps(a.1, b.1) || derivative_jumps(a.2, b.2))
            })
        };
        on_u_line = on_u_line && turns_a_corner(side(Side::Right, Side::Left)?);
        on_v_line = on_v_line && turns_a_corner(side(Side::Left, Side::Right)?);
        let settled = Point2::new(
            if on_u_line { near.x } else { uv.x },
            if on_v_line { near.y } else { uv.y },
        );
        Ok((settled, [on_u_line, on_v_line]))
    }
}
