// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::extend::*;
pub(crate) use ::solidcore_geometry3::surface::extend::*;
pub(crate) use ::solidcore_geometry4::surface::extend::*;
pub(crate) use ::solidcore_geometry5::surface::extend::*;

use crate::math::det;
use std::cell::Cell;

use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::scaled_zero2;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO_PARAM;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::bezier::product_matrix;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::gamma;
use crate::nurbs::math::{CPoint, RealMatrix, NOW};
use crate::nurbs::srf_basic::{Direction, Surface as Net};
use crate::nurbs::srf_tool::p1::insert_knot;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::side::{Across, BoxSide};
use crate::surface::surface::{Surface, SurfaceKind};

/// An extended surface and its certified bounds.
#[derive(Debug, Clone)]
pub struct Extended {
    /// The extension: the same analytic surface widened, or a B-spline surface.
    pub surface: Surface,
    /// (a) How far the result over the source's box is from the source: 0, proved (the
    /// result's net and knots there are the source's, bit for bit; an analytic's label and
    /// form are the source's). Ruled past the reach of rows whose end weight ratios differ
    /// writes the source in its product form (module docs): the same surface and parameters,
    /// this the certified 3D bound of that product's rounding.
    pub source: f64,
    /// How far the extension's part past the side is from the construction's definition (the
    /// continued polynomial, the mirror, the C2 row): a certified bound on the 3D distance,
    /// from the rounding of making its net. 0 for an analytic widened, its label exact.
    pub extension: f64,
    /// (b) The length across the side, at its middle, from the side to the result's end: its
    /// certified enclosure and the enclosure's parts.
    pub across: Across,
    /// The face box `dom` on the result's parameters (an analytic widened may reparametrise).
    pub dom: Extent2d,
    /// The side of the result's parameter box each side of the source's is on, in
    /// [`BoxSide::ALL`]'s order (an analytic widened may reverse a direction).
    pub sides: [BoxSide; 4],
}

impl Extended {
    /// The side of the result's box that side `s` of the source's is on.
    #[must_use]
    pub fn side_of(&self, s: BoxSide) -> BoxSide {
        BoxSide::ALL
            .iter()
            .position(|&x| x == s)
            .and_then(|i| self.sides.get(i))
            .copied()
            .unwrap_or(s)
    }
}

impl Surface {
    /// Whether a face on this surface is extended by growing its trim within it
    /// ([`crate::topology::brep::trim_extend::extend_trim`]) rather than by continuing the
    /// surface past its box ([`Surface::extended_by_distance`]): the surface goes on past every
    /// trim as itself, its own continuation of every order. A plane.
    #[must_use]
    pub fn reaches_past_trims(&self) -> bool {
        matches!(self.kind(), SurfaceKind::Plane(_))
    }
}

/// Whether the side's least step ([`Local::least_step`]), made and measured, is proved
/// past `d` ([`below_resolution`]).
pub fn below_least_step(
    made: &dyn Fn(f64) -> Result<Option<Made>>,
    across: &dyn Fn(&Option<Surface>) -> Result<Option<Across>>,
    source: &Local,
    d: f64,
) -> Result<bool> {
    Ok(match made(source.least_step()?)? {
        Some(s) => below_resolution(across(&s.0)?.as_ref(), s.1, d),
        None => false,
    })
}

/// The extension parameter solved for the distance `d`: bracketed by scaling the ask by `d`
/// over what it gave, then Illinois false position on the enclosures' middles. An ask whose
/// weights are not positive bounds the bracket; when even the longest positive one runs short,
/// the extension is refused naming a distance that works. An ask whose length holds `d` but
/// is not measured to the stop ([`Says::Unproved`]) bounds the bracket too, when a shorter
/// ask measured to the stop reaches `d`; otherwise the extension is refused as not exact,
/// naming the longest such ask's distance.
///
/// No ask is below the shortest extension the side's knot can carry
/// ([`Local::least_step`], for every continuity's new end knot): every halving and
/// scaling stops there. A `d` that step is proved past is below the side's resolution
/// ([`below_resolution`]): `None`, no extension. At that step a length not proved short of
/// `d` otherwise meets it, with its own measured enclosure and bound.
pub fn solve(
    made: &dyn Fn(f64) -> Result<Option<Made>>,
    across: &dyn Fn(&Option<Surface>) -> Result<Option<Across>>,
    source: &Local,
    d: f64,
) -> Result<Option<(Made, Across)>> {
    if below_least_step(made, across, source, d)? {
        return Ok(None);
    }
    let least = source.least_step()?;
    // the first ask: the parameter range times d over the source's length across it
    let range = source.range()?;
    let whole = made(range)?;
    let mut ask = match &whole {
        Some(s) => {
            let l = across(&s.0)?.map_or(0.0, |b| b.enclosure.mid());
            if l > 0.0 && l.is_finite() {
                (range * d / l).max(least)
            } else {
                range
            }
        }
        None => range,
    };
    // the longest ask below `e` found measured to the stop at its own length, by halving
    // (`made` and the measure at each), stopping early at one that reaches d: its ask, its
    // length's lower bound and its middle
    let longest_workable = |e: f64| -> Result<Option<(f64, f64, f64)>> {
        let (mut lo, mut hi) = (0.0_f64, e);
        let mut found: Option<(f64, f64, f64)> = None;
        for _ in 0..BISECTIONS {
            let m = (0.5 * (lo + hi)).max(least);
            if !(m > lo && m < hi) {
                break;
            }
            let at = match made(m)? {
                Some(s) => {
                    let b = across(&s.0)?;
                    workable(b.as_ref(), s.1).map(|l| (l, b.map_or(0.0, |b| b.enclosure.mid())))
                }
                None => None,
            };
            if let Some((l, mid)) = at {
                lo = m;
                found = Some((m, l, mid));
                if l >= d {
                    break;
                }
            } else {
                hi = m;
            }
        }
        Ok(found)
    };
    // the longest ask known to give positive weights, and the shortest known not to
    let (good, bad) = (Cell::new(0.0_f64), Cell::new(f64::INFINITY));
    // an ask, or the longest positive one below it when its weights are not: the ask made,
    // its surface and its across length
    let try_ask = |e: f64| -> Result<Option<Asked>> {
        let e = if e >= bad.get() {
            0.5 * (good.get() + bad.get())
        } else {
            e
        }
        .max(least);
        if let Some(s) = made(e)? {
            good.set(good.get().max(e));
            let b = across(&s.0)?;
            return Ok(Some((e, s, b)));
        }
        bad.set(e);
        // the longest positive ask, by halving between it and the last good one
        let (mut lo, mut hi) = (good.get(), e);
        for _ in 0..BISECTIONS {
            let m = (0.5 * (lo + hi)).max(least);
            if !(m > lo && m < hi) {
                break;
            }
            if made(m)?.is_some() {
                lo = m;
            } else {
                hi = m;
            }
        }
        good.set(lo);
        bad.set(hi);
        let longest = if lo > 0.0 { made(lo)? } else { None };
        let Some(s) = longest else {
            return Err(SolidError::ExtendRefused {
                operation: OP,
                refusal: ExtendRefusal::WeightVanishes,
                distance: None,
            });
        };
        let b = across(&s.0)?;
        if matches!(says(b.as_ref(), s.1, d), Says::Met | Says::Past(_)) {
            return Ok(Some((lo, s, b)));
        }
        // not proved to reach d at the longest positive ask: near the failing weight the net
        // runs far from the curve and its length may not be measurable there. The asks
        // backing off from it are measured: one measured to the stop that reaches d bounds
        // the solve from above (so asking for a distance this names succeeds); else the
        // refusal names the longest workable one. Weight positivity need not be monotone in
        // the ask, so this is a long workable distance, not proved the longest.
        let mut longest = workable(b.as_ref(), s.1);
        let mut reaching: Option<Asked> = None;
        let mut back = 0.5;
        for _ in 0..BACK_OFFS {
            let ask = (lo * (1.0 - back)).max(least);
            if let Some(s) = made(ask)? {
                let b = across(&s.0)?;
                if let Some(l) = workable(b.as_ref(), s.1) {
                    longest = Some(longest.map_or(l, |x| x.max(l)));
                    let tighter = reaching
                        .as_ref()
                        .and_then(|r| r.2.as_ref())
                        .is_none_or(|r| l < r.enclosure.lower);
                    // reaching d: past it, or meeting it to the stop (a back-off from a
                    // longest positive ask a few ulps off the one a distance was named
                    // from measures that distance to the stop, not always past it)
                    let meets = matches!(says(b.as_ref(), s.1, d), Says::Met);
                    if (l >= d || meets) && tighter {
                        reaching = Some((ask, s, b));
                    }
                }
            }
            back *= 0.5;
        }
        if let Some(r) = reaching {
            return Ok(Some(r));
        }
        // none of the back-offs measured: the longest workable ask below the longest positive
        if longest.is_none() {
            if let Some((m, l, _)) = longest_workable(lo)? {
                if l >= d {
                    if let Some(s) = made(m)? {
                        let b = across(&s.0)?;
                        return Ok(Some((m, s, b)));
                    }
                }
                longest = Some(l);
            }
        }
        Err(SolidError::ExtendRefused {
            operation: OP,
            refusal: ExtendRefusal::WeightVanishes,
            distance: longest,
        })
    };
    // an ask whose length is not measured to the stop: the longest ask below it that is, by
    // halving (`made` and the measure at each). Reaching d, it bounds the bracket from above;
    // short of d, the extension is refused naming its distance.
    let unproved = |e: f64| -> Result<(f64, f64)> {
        match longest_workable(e)? {
            Some((m, l, mid)) if l >= d => Ok((m, mid - d)),
            other => Err(not_exact(other.map(|(_, l, _)| l))),
        }
    };
    // (ask, f) running short of d and past it
    let (mut short, mut past): (Try, Try) = (None, None);
    // the longest short ask's distance measured to the stop: what a length that saturates
    // short of d reaches
    let mut reach: Option<f64> = None;
    let mut overshoot = 1e-6;
    for _ in 0..BRACKET_TRIES {
        let asked = match try_ask(ask) {
            // the asks grew past the net's budget with every length short of d (it saturates):
            // refused, naming the longest reached, or the longest workable below the last ask
            Err(SolidError::ExtendRefused {
                refusal: ExtendRefusal::NotExact,
                distance: None,
                ..
            }) if past.is_none() => {
                let named = match (reach, short) {
                    (None, Some((e, _))) => longest_workable(e)?.map(|(_, l, _)| l),
                    (r, _) => r,
                };
                return Err(not_exact(named));
            }
            other => other?,
        };
        let Some((made_ask, s, b)) = asked else {
            break;
        };
        ask = made_ask;
        let f = match says(b.as_ref(), s.1, d) {
            Says::Met => return finish(s, b),
            Says::Past(_) | Says::Unproved if ask <= least && reaches(b.as_ref(), s.1, d) => {
                return finish(s, b)
            }
            Says::Short(f) => {
                short = Some((ask, f));
                if let Some(l) = workable(b.as_ref(), s.1) {
                    reach = Some(reach.map_or(l, |r| r.max(l)));
                }
                f
            }
            Says::Past(f) => {
                past = Some((ask, f));
                f
            }
            Says::Unproved => {
                let (x, f) = unproved(ask)?;
                past = Some((x, f));
                ask = x;
                f
            }
        };
        if short.is_some() && past.is_some() {
            break;
        }
        // scaled by d over what it gave, overshooting by a margin that doubles each try so a
        // ratio creeping to 1 still crosses d
        let got = f + d;
        overshoot *= 2.0;
        let push = 1.0 + overshoot;
        ask = if got > 0.0 {
            if got < d {
                ask * d / got * push
            } else {
                ask * d / got / push
            }
        } else {
            2.0 * ask
        };
        if !ask.is_finite() {
            break;
        }
    }
    let (Some((mut lo, mut flo)), Some((mut hi, mut fhi))) = (short, past) else {
        // every ask short of d, the length saturating (a ruled extension whose rows' end
        // weight ratios differ): refused, naming the longest reached
        if past.is_none() && reach.is_some() {
            return Err(not_exact(reach));
        }
        return Err(SolidError::NotConverged {
            operation: OP,
            iterations: u32::try_from(BRACKET_TRIES).unwrap_or(u32::MAX),
        });
    };
    let mut moved = Moved::Neither;
    // the bracket closed on two neighbouring asks, one short of d and one past it, none
    // meeting it: the net's lengths jump over d (its points' ulp moves the length by more
    // than the stop)
    let mut closed = false;
    for _ in 0..SOLVE_TRIES {
        let x = hi - fhi * (hi - lo) / (fhi - flo);
        let x = if x > lo.min(hi) && x < lo.max(hi) {
            x
        } else {
            0.5 * (lo + hi)
        };
        if !(x > lo.min(hi) && x < lo.max(hi)) {
            closed = true;
            break;
        }
        let Some((x, s, b)) = try_ask(x)? else {
            break;
        };
        let (x, f) = match says(b.as_ref(), s.1, d) {
            Says::Met => return finish(s, b),
            Says::Short(f) => {
                if let Some(l) = workable(b.as_ref(), s.1) {
                    reach = Some(reach.map_or(l, |r| r.max(l)));
                }
                (x, f)
            }
            Says::Past(f) => (x, f),
            Says::Unproved => unproved(x)?,
        };
        if f < 0.0 {
            (lo, flo) = (x, f);
            if moved == Moved::Lo {
                fhi *= 0.5;
            }
            moved = Moved::Lo;
        } else {
            (hi, fhi) = (x, f);
            if moved == Moved::Hi {
                flo *= 0.5;
            }
            moved = Moved::Hi;
        }
    }
    if closed {
        return Err(not_exact(reach));
    }
    Err(SolidError::NotConverged {
        operation: OP,
        iterations: u32::try_from(SOLVE_TRIES).unwrap_or(u32::MAX),
    })
}

/// A met ask's extension and its length (met implies a length).
fn finish(s: Made, b: Option<Across>) -> Result<Option<(Made, Across)>> {
    let b = b.ok_or_else(op_err)?;
    Ok(Some((s, b)))
}

/// An ask made: the ask, its extension and its across length (none: not measured).
pub type Asked = (f64, Made, Option<Across>);

/// An extension made: its surface (none when its net overflowed) and the bound on its part
/// past the side.
pub type Made = (Option<Surface>, f64);
pub(crate) mod measure {
    pub(crate) use ::solidcore_geometry3::surface::extend::measure::*;
    pub(crate) use ::solidcore_geometry4::surface::extend::measure::*;
}
pub(crate) use sides::AxisRun;
pub(crate) use sides::SideExtension;
