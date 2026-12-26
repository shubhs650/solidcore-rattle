// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend::ball` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::extend::ball::*;
use crate::methods::*;

use super::sides::{ExtendedSides, SideExtension};
use super::{below_resolution, keeps, Continuity, ExtendRefusal, Local};
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::math::{gamma, NOW};
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_tool::p1::extract_iso_crv;
use crate::surface::ball_patch::BallPatch;
use crate::surface::implicit::{lies_on, Implicit};
use crate::surface::side::{Across, BoxSide, Bracket};
use crate::surface::surface::Surface;
use std::f64::consts::PI;

/// `patch` (the surface `s`) extended past the sides `asked` of its natural box by
/// `distance` as itself (module docs); `None` for a patch with no collapsed side (not the
/// sphere's triangle: extended as its net is).
pub(super) fn ball_extended_sides(
    k: &Kernel,
    s: &Surface,
    patch: &BallPatch,
    asked: &[BoxSide],
    distance: f64,
) -> Result<Option<ExtendedSides>> {
    if !(distance.is_finite() && distance > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "the distance is not finite and positive",
        ));
    }
    // the caller's patch: `BallPatch::create` reads its net's control net, but the public
    // `net_mut` can replace the net with one that has no NURB
    if patch.net().gw_nurb().is_none() {
        return Err(Failure::new(OP, SurfaceFailure::NoNurb)
            .with_status(SM_ERR)
            .into_error());
    }
    // the net's knot box: the extension is past the net's ends, whatever box the patch keeps
    let dom = knot_box(patch.net())?;
    let mut pole_side = None;
    for side in BoxSide::ALL {
        if s.side_diameter(k, &dom, side)?.lower <= 0.0 {
            pole_side = Some(side);
            break;
        }
    }
    let Some(pole_side) = pole_side else {
        return Ok(None);
    };
    let away = match pole_side {
        BoxSide::UMin => BoxSide::UMax,
        BoxSide::UMax => BoxSide::UMin,
        BoxSide::VMin => BoxSide::VMax,
        BoxSide::VMax => BoxSide::VMin,
    };
    let net = patch.net();
    let (c, r) = (patch.centre(), patch.radius());
    let p = net.evaluate_point(pole_side.point(&dom, 0.5))? - c;
    let a = net.evaluate_point(away.point(&dom, 0.0))? - c;
    let b = net.evaluate_point(away.point(&dom, 1.0))? - c;
    let z = p * (1.0 / p.length());
    let (ax, bx) = (a - z * a.dot(z), b - z * b.dot(z));
    if !(ax.length() > 0.0 && bx.length() > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "the third side's end is at the pole or its antipode",
        ));
    }
    // the turn round the pole the patch spans, and the third side's farthest point from it
    let lambda = angle(ax, bx);
    let theta = farthest_from_pole(p, a, b);
    if !(lambda > 0.0 && lambda < PI && theta > 0.0 && theta < PI) {
        return Err(SolidError::invalid_input(
            OP,
            "the patch is not a triangle under a half turn of its sphere",
        ));
    }
    let mut cur = net.copy();
    let mut sides = [SideExtension::NotAsked; 4];
    let mut extension = 0.0_f64;
    for (&side, done) in BoxSide::ALL.iter().zip(sides.iter_mut()) {
        if !asked.contains(&side) {
            continue;
        }
        if side == pole_side {
            *done = SideExtension::Collapsed;
            continue;
        }
        let cap = if side == away {
            Cap::Arc(0.5 * (PI - theta))
        } else {
            Cap::Round {
                length: r * 0.25 * (2.0 * PI - lambda),
                turn: 0.5 * (2.0 * PI - lambda),
            }
        };
        let Some((grown, across, capped, bound)) = extend_side(&cur, side, c, r, z, cap, distance)?
        else {
            *done = SideExtension::Unchanged;
            continue;
        };
        cur = grown;
        extension = extension.max(bound);
        *done = if capped {
            SideExtension::UpToLimit(across)
        } else {
            SideExtension::Extended(across)
        };
    }
    // every point on the sphere, certified on the net
    let on = Implicit::Sphere {
        centre: c,
        radius: r,
    };
    if !lies_on(&cur, &on)? {
        return Err(refused(ExtendRefusal::NotExact, None));
    }
    Ok(Some(ExtendedSides {
        surface: Surface::from(BallPatch::create(&cur, c, r)?),
        sides,
        source: 0.0,
        extension,
    }))
}

/// `cur` continued Natural past `side` by `distance` across it, capped by `cap`: the
/// result, its across length, whether the cap stopped it, and its construction bound;
/// `None` where the length asked (the distance, or the length cap below it) is below the
/// side's resolution ([`below_resolution`]).
///
/// The world-frame continuation is tried first and kept where it certifies, so a result
/// that worked before does not move. Only where its position-sized bound or rounding
/// cannot certify the ask is the local-frame continuation used.
fn extend_side(
    cur: &BSplineSurface,
    side: BoxSide,
    c: Vec3,
    r: f64,
    z: Vec3,
    cap: Cap,
    distance: f64,
) -> Result<Option<(BSplineSurface, Across, bool, f64)>> {
    match extend_side_world(cur, side, c, r, z, cap, distance) {
        Err(SolidError::ExtendRefused {
            refusal: ExtendRefusal::NotExact,
            ..
        }) => extend_side_local(cur, side, c, r, z, cap, distance),
        other => other,
    }
}

fn extend_side_local(
    cur: &BSplineSurface,
    side: BoxSide,
    c: Vec3,
    r: f64,
    z: Vec3,
    cap: Cap,
    distance: f64,
) -> Result<Option<(BSplineSurface, Across, bool, f64)>> {
    let net = cur.gw_nurb().ok_or_else(|| {
        SolidError::surface(
            OP,
            SurfaceFailure::Defect {
                why: "the net continued past the side has no NURB, though it is the ball patch's net (whose NURB the entry checked) or an extension built from a NURB",
            },
        )
    })?;
    let source = Local::of(net, side)?;
    let dom = knot_box(cur)?;
    let middle = side.point(&dom, 0.5);
    let made = |e: f64| -> Result<Option<super::local_iso::Made>> {
        let Some(g) = super::local_iso::natural(&source, side, c, e)? else {
            return Ok(None);
        };
        if !keeps(net, g.world.gw_nurb().ok_or_else(super::op_err)?, side)? {
            return Err(SolidError::port_invariant(
                OP,
                "the extension moved the source's net",
            ));
        }
        Ok(Some(g))
    };
    // the iso across the side at its middle, from the side (0) to the extension's end (1)
    let from_end = side.at(&dom);
    let at = |s: &BSplineSurface, f: f64| -> Point2 {
        let end = knot_box(s).map_or(from_end, |d| side.at(&d));
        let from = side.at(&dom);
        let x = from + f * (end - from);
        if side.is_u() {
            Point2::new(x, middle.y)
        } else {
            Point2::new(middle.x, x)
        }
    };
    // Work about the sphere centre when finding the source iso's plane, too: its
    // normal must not inherit absolute-coordinate evaluation errors.
    let (lo, hi) = (dom.min(), dom.max());
    let far_uv = if side.is_u() {
        Point2::new(if side.is_high() { lo.x } else { hi.x }, middle.y)
    } else {
        Point2::new(middle.x, if side.is_high() { lo.y } else { hi.y })
    };
    let half_uv = Point2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y));
    let (x_far, ef) = super::measure::point(cur, far_uv, c)?;
    let (x_half, eh) = super::measure::point(cur, half_uv, c)?;
    let (x_side, es) = super::measure::point(cur, middle, c)?;
    let (a, b) = (x_half - x_far, x_side - x_half);
    let raw = a.cross(b);
    let norm = raw.length();
    // Higham §§3.1–3.4: `gamma_16` covers the two differences, six cross-product
    // products and three differences, squares/sums/sqrt, and bound arithmetic.
    let ea = ef + eh + gamma(2) * (x_half.length() + x_far.length());
    let eb = es + eh + gamma(2) * (x_side.length() + x_half.length());
    let en = (a.length() * eb + b.length() * ea + ea * eb + gamma(16) * a.length() * b.length())
        * (1.0 + gamma(8));
    if norm.partial_cmp(&en) != Some(std::cmp::Ordering::Greater) {
        return Err(refused(ExtendRefusal::NotExact, None));
    }
    let n = raw * (1.0 / norm);
    let nerr = (2.0 * en / (norm - en) + gamma(8)) * (1.0 + gamma(8));
    let measure = |g: &super::local_iso::Made| -> Result<Measure> {
        let s = &g.local;
        let (x0, e0) = super::measure::point(s, at(s, 0.0), Vec3::ZERO)?;
        let (x1, e1) = super::measure::point(s, at(s, 1.0), Vec3::ZERO)?;
        let cc = n * n.dot(x0);
        let (u0, u1) = (x0 - cc, x1 - cc);
        let radius = u0.length();
        // The projection's sensitivity to its normal and point, plus its dot,
        // product, difference and norm's `gamma_16` (Higham §§3.1–3.4).
        let er = (2.0 * e0
            + (2.0 * nerr + nerr * nerr) * x0.length()
            + gamma(16) * (x0.length() + radius))
            * (1.0 + gamma(8));
        let (chord, chord_err) = super::measure::chord(s, at(s, 0.0), at(s, 1.0))?;
        let bound = g.bound;
        let eu = (er + e0 + e1 + 4.0 * bound) * (1.0 + gamma(8));
        let sense = super::measure::turn_sign(u0, u1, n, eu, nerr);
        // Endpoint perturbations move the chord and projected radius. Retain
        // 4*bound conservatively, propagating it through asin rather than adding
        // a fixed length error near a diameter.
        let (length, rounding) = super::measure::oriented_arc(
            (chord, chord_err + 4.0 * bound),
            (radius, er + 4.0 * bound),
            sense,
        )?;
        let (t0, t1) = (x0 - z * x0.dot(z), x1 - z * x1.dot(z));
        Ok(Measure {
            length,
            rounding,
            turn: angle(t0, t1),
        })
    };
    // The probes that steer the solve for an extension parameter are plain evaluations in
    // the local frame: they may be asked far past what is certified, and nothing is accepted
    // from them. The extension finally built is measured by `measure`, and where the two
    // lengths differ by more than the stop the parameter is settled on `measure`'s ([`settle`]).
    let probe = |s: &BSplineSurface| -> Result<Measure> {
        let x0 = s.evaluate_point(at(s, 0.0))?;
        let x1 = s.evaluate_point(at(s, 1.0))?;
        let cc = n * n.dot(x0);
        let (u0, u1) = (x0 - cc, x1 - cc);
        let mut phi = det::atan2(u0.cross(u1).dot(n), u0.dot(u1));
        if phi < 0.0 {
            phi += 2.0 * PI;
        }
        let (t0, t1) = (x0 - z * x0.dot(z), x1 - z * x1.dot(z));
        Ok(Measure {
            length: u0.length() * phi,
            rounding: 0.0,
            turn: angle(t0, t1),
        })
    };
    let value = |e: f64, turn: bool| -> Result<Probe> {
        Ok(match made(e)? {
            Some(g) => {
                let m = probe(&g.local)?;
                Probe::Value(if turn { m.turn } else { m.length })
            }
            None => Probe::WeightVanishes,
        })
    };
    let across_of = |g: &super::local_iso::Made| -> Result<Across> {
        let m = measure(g)?;
        Ok(super::measure::across((m.length, m.rounding)))
    };
    let range = source.range()?;
    let least = source.least_step()?;
    let asked = match cap {
        Cap::Arc(arc) => distance.min(r * arc),
        Cap::Round { length, .. } => distance.min(length),
    };
    if let Some(g) = made(least)? {
        if below_resolution(Some(&across_of(&g)?), g.bound, asked) {
            return Ok(None);
        }
    }
    // the extension parameter, the length it was solved to (the distance or its cap; none
    // where the turn's cap sets it) and whether the cap holds it short of the distance
    let (e, goal, capped) = match cap {
        Cap::Arc(arc) => {
            let target = distance.min(r * arc);
            (
                reach(&|e| value(e, false), target, range, least)?,
                Some(target),
                target < distance,
            )
        }
        Cap::Round { length, turn } => {
            // within the length cap and the turn's (none where the turn never gets there)
            let at_turn = match solve(&|e| value(e, true), turn, range, least)? {
                Reach::At(e_turn) => {
                    let Probe::Value(l_turn) = value(e_turn, false)? else {
                        return Err(SolidError::surface(
                            OP,
                            SurfaceFailure::Defect {
                                why: "the extension at the turn the solve reached could not be made, though the solve returns only an ask it made and measured, and making an ask is deterministic",
                            },
                        ));
                    };
                    Some((e_turn, l_turn))
                }
                Reach::Short(_) => None,
            };
            let target = distance.min(length);
            match at_turn {
                Some((e_turn, l_turn)) if l_turn <= target => (e_turn, None, true),
                _ => (
                    reach(&|e| value(e, false), target, range, least)?,
                    Some(target),
                    target < distance,
                ),
            }
        }
    };
    let extension = |e: f64| -> Result<(super::local_iso::Made, Across)> {
        let g = made(e)?.ok_or_else(|| {
            SolidError::surface(
                OP,
                SurfaceFailure::Defect {
                    why: "the extension at the distance the solve reached could not be made, though the solve returns only an ask it made and measured, and making an ask is deterministic",
                },
            )
        })?;
        let across = across_of(&g)?;
        Ok((g, across))
    };
    let (mut e, (mut g, mut across)) = (e, extension(e)?);
    // the points' size, as in the world frame: the centre's distance from the origin and
    // the radius
    let size = c.length() + r;
    // The probe turns the side's own radius through the angle between the iso's ends; the
    // acceptance measures the chord between them. Where the stored points are off the sphere
    // by their rounding (`d` at the extension's end) the two differ by `d tan(angle / 2)`,
    // which far from the origin is past the stop (solidcraft#32235): the parameter is then
    // settled on the length that is accepted. An ask the probe's length already meets is kept.
    if let Some(goal) = goal {
        if !solved_length_met(&across, g.bound, goal, size, e <= least) {
            let measured = |e: f64| -> Result<Probe> {
                let Some(g) = made(e)? else {
                    return Ok(Probe::WeightVanishes);
                };
                match measure(&g) {
                    Ok(m) => Ok(Probe::Value(m.length)),
                    Err(SolidError::ExtendRefused { .. }) => Ok(Probe::NotExact),
                    Err(other) => Err(other),
                }
            };
            if let Some(settled) = settle(&measured, goal, e, least)? {
                e = settled;
                (g, across) = extension(e)?;
            }
        }
    }
    let bound = g.bound;
    let grown = g.world;
    // a length solved for is met, or the extension is refused naming a length that works
    if goal.is_some_and(|goal| !solved_length_met(&across, bound, goal, size, e <= least)) {
        return Err(refused(
            ExtendRefusal::NotExact,
            super::workable(Some(&across), bound),
        ));
    }
    // The certificate is sized on the ball and its extension, not the centre's position.
    certify_circle_local(&grown, side, middle, c)?;
    Ok(Some((grown, across, capped, bound)))
}
