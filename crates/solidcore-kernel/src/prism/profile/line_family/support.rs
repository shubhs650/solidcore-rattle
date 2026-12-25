// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile::line_family::support` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry3::prism::profile::line_family::support::*;
use crate::math::det;
use crate::math::Vec2;
use crate::prism::profile::{Loop2, Seg2};
use std::f64::consts::{PI, TAU};

#[cfg(test)]
pub(super) trait HatchLoop {
    fn circle(center: Vec2, radius: f64) -> Loop2;
    fn circle_from(center: Vec2, radius: f64, start: f64) -> Loop2;
}
#[cfg(test)]
impl HatchLoop for Loop2 {
    fn circle(center: Vec2, radius: f64) -> Loop2 {
        Self::circle_from(center, radius, 0.0)
    }
    fn circle_from(center: Vec2, radius: f64, start: f64) -> Loop2 {
        Loop2 {
            segs: vec![
                Seg2::Arc {
                    center,
                    radius,
                    start,
                    sweep: PI,
                },
                Seg2::Arc {
                    center,
                    radius,
                    start: start + PI,
                    sweep: PI,
                },
            ],
        }
    }
}
