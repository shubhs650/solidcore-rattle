// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend::measure` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::surface::extend::measure::*;

use super::{not_exact, op_err};
use crate::error::Result;
use crate::eval::collapse::certified_partials;
use crate::eval::spline::EvalSurface;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::math::det;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, NOW};
use crate::surface::side::{Across, Bracket};
use std::f64::consts::PI;

pub fn across((length, rounding): (f64, f64)) -> Across {
    Across {
        enclosure: Bracket {
            lower: (length - rounding).max(0.0),
            upper: length + rounding,
        },
        truncation: 0.0,
        rounding,
        converged: true,
        resolution: 0.0,
    }
}
