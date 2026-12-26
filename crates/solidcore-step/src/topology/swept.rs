// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::swept` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_step1::topology::swept::*;
pub use ::solidcore_step2::topology::swept::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use crate::vec::Vec3Geom as _;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use solidcore_record::Vec3;
use solidcore_record::brep::{Curve as BCurve, Surface as BSurface};

use super::{MAX_NESTING, R, frame, map_bspline_curve, unsupported, v3};
use crate::assembly::SweptSurface;
use crate::geom::{Axis1, Curve, P3, Placement, Surface};
use solidcore::math::det;
use solidcore_record::brep::Frame;
use std::sync::Arc;

/// [`span`] of a closed profile, for the tests: the whole turn from a start, or the range the
/// face is in.
#[cfg(test)]
#[derive(Debug)]
pub(super) enum SpanForTests {
    Turn(f64),
    Open((f64, f64)),
}

#[cfg(test)]
pub(super) fn span_for_tests(ts: &[f64], seam: &[f64], walks: &[Vec<f64>]) -> SpanForTests {
    match span(ts, seam, walks, true) {
        Ok(Span::Turn { start }) => SpanForTests::Turn(start),
        Ok(Span::Open { inner, .. }) => SpanForTests::Open(inner),
        Err(e) => SpanForTests::Open((f64::NAN, e.len() as f64)),
    }
}
