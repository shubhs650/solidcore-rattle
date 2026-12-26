// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend::analytic` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::extend::analytic::*;

use super::ball::{knot_box, reach, source_iso, Built, Probe};
use super::sides::{round_the_axis, AxisRun, ExtendedSides, SideExtension};
use super::{below_resolution, keeps, Continuity, ExtendRefusal, Local};
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::INFINITE_PARAMETER;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::math::CPoint;
use crate::nurbs::math::{gamma, NOW};
use crate::nurbs::srf_basic::{Direction, Surface as Net};
use crate::nurbs::srf_tool::p1::extract_iso_crv;
use crate::surface::implicit::{lies_on, AnalyticSupport, Implicit};
use crate::surface::offset_surface::{
    arc_spans, generator_is_circle, OffsetSurface, WeightedPoint, SS_UNKNOWN,
};
use crate::surface::side::{Across, BoxSide, Bracket};
use crate::surface::surface::{Surface, SurfaceKind};
use std::f64::consts::{FRAC_PI_2, PI};

/// How far each side of `form` round the axis turns (module docs, **Runs**), in
/// [`BoxSide::ALL`]'s order: a quarter of the turn `open` the source leaves, unless a run ends
/// past the turn a side gets so (the `distance` asked, or that quarter). Then, with `a_i` the
/// turn the runs take past side `i` and `left = open - a_0 - a_1`, side `i` turns
/// `a_i + left / 4`: past every run, and the two sides together `left / 2` short of lapping.
///
/// # Errors
/// [`ExtendRefusal::OverATurn`] where the runs leave nothing open, naming the arc left open by
/// the source at the side's middle; those of the evaluations.
pub fn turn_reaches(
    form: &BSplineSurface,
    carrier: &Surface,
    f: &Frame,
    open: f64,
    distance: f64,
    runs: &[AxisRun],
) -> Result<[TurnReach; 4]> {
    let plain = TurnReach::UpTo(f.quarter);
    if runs.is_empty() || open.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
        return Ok([plain; 4]);
    }
    let dom = knot_box(form)?;
    // the turn the runs take past each side, and whether one ends past the side's plain reach
    let mut taken = [0.0_f64; 4];
    let (mut past, mut radius) = (false, 0.0_f64);
    for (&side, taken) in BoxSide::ALL.iter().zip(&mut taken) {
        if round_the_axis(carrier, side) != Some(true) {
            continue;
        }
        let (at, out) = side_outward(form, &dom, side, f)?;
        let rho = radial(f, at).length();
        radius = radius.max(rho);
        for run in runs {
            // from the run's start on to the side: within the source's own sweep, so a turn
            // back of more than half the open one is that sweep the long way round
            let mut to_side = out * turn_about_axis(f, run.from, at);
            if to_side < -0.5 * open {
                to_side += TURN;
            }
            // (a point on the axis, a pole, is on every turn about it)
            let about = radial(f, run.to).length();
            let beyond = if about > 0.0 { run.beyond / about } else { 0.0 };
            let turn = out * turn_about_axis(f, run.from, run.to) + beyond - to_side;
            *taken = taken.max(turn);
            past = past || turn > 0.0 && turn * rho >= distance.min(rho * f.quarter);
        }
    }
    if !past {
        return Ok([plain; 4]);
    }
    let left = open - taken.iter().sum::<f64>();
    if left.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
        return Err(refused(ExtendRefusal::OverATurn, Some(open * radius)));
    }
    Ok(taken.map(|taken| {
        let turn = taken + 0.25 * left;
        if taken > 0.0 {
            TurnReach::Past(turn)
        } else {
            TurnReach::UpTo(turn)
        }
    }))
}
