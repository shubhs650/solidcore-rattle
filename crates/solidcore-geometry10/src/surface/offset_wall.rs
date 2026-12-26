// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! A wall between two faces of any surface kind, and the surface halfway through it: the ball
//! that touches both faces, and whether one face is the other's offset. The geometry under a
//! mid-surface of a wall whose faces are not two planes or two coaxial cylinders
//! ([`face_pair`](crate::surface::face_pair) and
//! [`face_pair_cylinder`](crate::surface::face_pair_cylinder) give those in closed form).
//!
//! **The mid-surface.** A wall is the material between two faces `A` and `B` whose outward
//! normals point apart. Its mid-surface is the set of points as far from `A` as from `B`: the
//! centres of the largest balls in the wall that touch both. Read over `A`, the ball that touches
//! `A` at `p = A(u, v)` from the material side has its centre at `c(r) = p - r n`, `n` the
//! outward unit normal there, and its radius `r` is the root of
//! `g(r) = d(c(r), B) - r` ([`medial_ball`]). `g(0) = d(p, B) > 0`, and `g` falls as `r` grows:
//! its derivative is `-(e . n) - 1 <= 0`, `e` the unit vector from the foot on `B` to `c` (the
//! distance to `B` grows by at most the step), so the root is unique and a bracketed search finds
//! it from no guess. The wall is `2 r` thick there, and the mid-surface is
//! `M(u, v) = A(u, v) - r(u, v) n(u, v)`: in `A`'s own parameters, so `A`'s trims, holes and seams
//! are `M`'s.
//!
//! **The offset wall.** Where `B` is `A`'s offset by `-t` into the material, `r = t / 2`
//! everywhere and `M` is `A`'s offset by `-t / 2`: exactly, while `t / 2` stays inside the
//! offset's reach (below the least radius of curvature on the material side,
//! `docs/offset-and-shell.md` §4). Parallel planes, coaxial cylinders, concentric spheres, coaxial
//! cones of one half-angle and tori of one centre, axis and major radius are such walls, and so is
//! every sheet a thicken or a shell makes. [`offset_relation`] decides whether a wall is one:
//! - in closed form for two analytic faces ([`analytic_thickness`]): exact, with a bound from how
//!   far the two lie from exactly aligned over the wall (0 when they are);
//! - by definition, when one face carries an [`OffsetDefinition`] whose base is the other face's
//!   surface, or both carry one on one base (a thicken's or a shell's sheet): exact, within the
//!   definitions' own certified bounds. On one base, the two bases' normals' sense comes from the
//!   proof that they are one surface, never from a reading;
//! - otherwise by a proof (`A` the face without a definition, where one has one): `G`, the
//!   certified offset of `A` by the wall's thickness `t`
//!   ([`certified_offset`]: within `e_G` of `A - t n`), lies within `e_P` of `B`
//!   ([`certify_nurbs_within_tolerance`]: a Bernstein convex-hull bound in both directions, no
//!   sampling). `B` then lies within `e = e_G + e_P` (with each face's own certified bound) of
//!   `A`'s offset by `-t`.
//!
//! **The bound.** With `B` within `e` of `O = A - t n`, a centre `c = p - r n` inside `O`'s reach
//! has `d(c, O) = t - r`, so `g(r)` lies in `[t - 2 r - e, t - 2 r + e]` and its root in
//! `[(t - e) / 2, (t + e) / 2]`: the wall is `t ± e` thick everywhere, and `A`'s offset by `-t / 2`
//! is within `e / 2` of the mid-surface. That is the bound a mid-sheet built that way carries.
//!
//! Not upstream: no counterpart in SMLib. Deviations: none. No recursion.
pub(crate) use ::solidcore_geometry5::surface::offset_wall::*;
pub(crate) use ::solidcore_geometry7::surface::offset_wall::*;
use crate::methods::*;

use crate::blend::fillet_section::station::as_b_spline;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::nurbs::srf_tool::p1::{extract_patch, insert_knots};
use crate::offset::construction::sheets::certified_offset;
use crate::surface::bspline_coincide::{
    certify_nurbs_full_coincidence_map, certify_nurbs_within_tolerance,
};
use crate::surface::face_evaluation as fe;
use crate::surface::face_surface::FaceSurface;
use crate::surface::implicit::{AnalyticSupport, Implicit};
use crate::surface::offset_definition::OffsetDefinition;
use crate::surface::procedural_blend::BlendRef;
use crate::surface::surface::{Surface, SurfaceKind};

/// One side of a wall: a face's surface over its parameter box, and which way its outward normal
/// runs.
#[derive(Debug, Clone, Copy)]
pub struct Side<'a> {
    /// The face's surface and parameter box.
    pub face: &'a FaceSurface,
    /// `1.0` where the face's outward normal is its surface's normal ([`fe::normal`]), `-1.0`
    /// where the face uses its surface the other way round.
    pub outward: f64,
}

impl Side<'_> {
    /// The outward unit normal at `uv`.
    fn normal(&self, k: &Kernel, uv: [f64; 2]) -> Result<Vec3> {
        Ok(fe::normal(k, self.face, uv)? * self.outward)
    }
}

/// The ball inside the wall that touches `a` at its parameters `uv` from the material side and
/// touches `b` (module docs): the root of `g(r) = d(p - r n, b) - r` in `(0, reach]`, found by
/// Newton steps kept inside a bracket that every step narrows (a bisection where Newton would
/// leave it), from `guess` on `b`. The distance to `b` is the nearest point of `b`'s surface over
/// its parameter box ([`fe::nearest`]), each search seeded from the last foot: a local search,
/// which [`crate::query::offset_wall::ball_clear_of`] proves where it matters.
///
/// `Ok(None)` is an answer: `p` already lies on `b` (no wall), or no ball of radius up to `reach`
/// touches `b` (no face across within `2 reach`).
///
/// # Errors
/// [`SolidError::InvalidInput`] for a `reach` or `slack` that is not finite and positive, or a
/// side whose `outward` is not `1` or `-1`; `NotConverged` past [`MAX_BALL_STEPS`]; those of the
/// evaluations and of the nearest-point searches.
pub fn medial_ball(
    k: &Kernel,
    a: &Side<'_>,
    uv: [f64; 2],
    b: &Side<'_>,
    guess: [f64; 2],
    reach: f64,
    slack: f64,
) -> Result<Option<Ball>> {
    let bad = |reason| SolidError::invalid_input(OP_BALL, reason);
    if !(reach.is_finite() && reach > 0.0 && slack.is_finite() && slack > 0.0) {
        return Err(bad("a reach and a slack that are finite and positive"));
    }
    for s in [a, b] {
        if s.outward != 1.0 && s.outward != -1.0 {
            return Err(bad("a side's outward sense must be 1 or -1"));
        }
    }
    let p = fe::point(k, a.face, uv)?;
    let n = a.normal(k, uv)?;
    let inward = n * -1.0;
    let mut foot = fe::nearest(k, b.face, p, guess)?;
    if foot.distance <= slack {
        return Ok(None);
    }
    // g at the far end of the bracket: still positive, no ball within reach touches b
    let far = fe::nearest(k, b.face, p + inward * reach, foot.uv)?;
    if far.distance - reach > 0.0 {
        return Ok(None);
    }
    let (mut lo, mut hi) = (0.0_f64, reach);
    // two walls straight apart: g(r) = d0 - 2 r, root d0 / 2
    let mut r = (0.5 * foot.distance).min(reach);
    let stop = 4.0 * f64::EPSILON * (1.0 + reach);
    for _ in 0..MAX_BALL_STEPS {
        k.check_cancelled(OP_BALL)?;
        let c = p + inward * r;
        foot = fe::nearest(k, b.face, c, foot.uv)?;
        let g = foot.distance - r;
        if g > 0.0 {
            lo = r;
        } else {
            hi = r;
        }
        if g.abs() <= stop || hi - lo <= stop {
            let contact_n = b.normal(k, foot.uv)?;
            return Ok(Some(Ball {
                radius: r,
                centre: c,
                on_first: p,
                contact: foot.point,
                contact_uv: foot.uv,
                opposed: n.dot(contact_n),
                square: touches_square(c, foot.point, contact_n),
            }));
        }
        // g' = e . inward - 1, e the unit vector from the foot to the centre (the centre moves
        // along `inward`, and the distance grows at the rate it moves away from the foot)
        let slope = if foot.distance > 0.0 {
            ((c - foot.point) * (1.0 / foot.distance)).dot(inward) - 1.0
        } else {
            -1.0
        };
        let newton = if slope < -f64::EPSILON {
            r - g / slope
        } else {
            f64::NAN
        };
        r = if newton > lo && newton < hi {
            newton
        } else {
            0.5 * (lo + hi)
        };
    }
    Err(SolidError::NotConverged {
        operation: OP_BALL,
        iterations: MAX_BALL_STEPS,
    })
}

/// The diagonal of the box that holds both sides' surfaces over their parameter boxes (certified
/// boxes): a span no two points of the wall lie farther apart than. `None` where a box is refused.
fn span(k: &Kernel, a: &Side<'_>, b: &Side<'_>) -> Option<f64> {
    let boxed = |s: &Side<'_>| {
        s.face
            .surface
            .certified_bounding_box(k, &s.face.uv_domain)
            .ok()
            .flatten()
    };
    let both = boxed(a)?.union(&boxed(b)?);
    let d = (both.max - both.min).length();
    d.is_finite().then_some(d)
}

/// `s`'s NURBS form over `box_`, its own patch cut out by knot insertion ([`extract_patch`]);
/// `None` for a surface with no NURBS form (an implicit offset, a surface bounded by curves), a
/// box the form does not span, or a form not in the surface's own parameters. The form is the
/// surface ([`as_b_spline`]); its parameters are taken for the surface's only where the two give
/// one point (within the zone tolerance) at the box's corners, the middles of its sides and its
/// centre: a check that the box names the same part of both, not part of the proof (which is of
/// the patch).
fn patch(k: &Kernel, s: &Surface, box_: &Extent2d) -> Option<Nurb> {
    let form = as_b_spline(k, s).ok()??;
    let zone = k.tolerances.zone_tol_3d;
    let mid = box_.mid();
    for u in [box_.u_min(), mid.x, box_.u_max()] {
        for v in [box_.v_min(), mid.y, box_.v_max()] {
            let uv = Point2::new(u, v);
            match (s.evaluate_point(k, uv), form.evaluate_point(uv)) {
                (Ok(x), Ok(y)) if x.distance(y) <= zone => {}
                _ => return None,
            }
        }
    }
    let nurb = form.gw_nurb()?;
    extract_patch(
        nurb,
        Rectangle {
            ul: box_.u_min(),
            ur: box_.u_max(),
            vb: box_.v_min(),
            vt: box_.v_max(),
        },
    )
    .ok()
}

/// Whether `x` and `y` are one surface, and if so which way their normals run: their NURBS forms
/// over their whole natural domains are proved identical, exactly, through an affine parameter
/// map ([`certify_nurbs_full_coincidence_map`]: a rational identity of their Bernstein
/// coefficients, no tolerance), and that map's orientation gives the sense. `Some(1.0)` where
/// their NURBS normals run the same way, `Some(-1.0)` where they run opposite ways, `None` where
/// the identity is not proved.
fn one_surface_sense(k: &Kernel, x: &Surface, y: &Surface) -> Option<f64> {
    let fx = as_b_spline(k, x).ok().flatten()?;
    let fy = as_b_spline(k, y).ok().flatten()?;
    let map = certify_nurbs_full_coincidence_map(fx.gw_nurb()?, fy.gw_nurb()?, false)?;
    Some(if map.keeps_orientation() { 1.0 } else { -1.0 })
}

/// Proves `s`'s kept bound where it was built with "Certify geometry" off (an offset sheet's or a
/// blend's own proof, [`Surface::prove_offset_in_place`], [`ProceduralBlend::prove_in_place`]),
/// on this surface, and gives whether it is proved now ([`kept_bound_proved`]). A refused proof
/// leaves it unproved.
///
/// [`ProceduralBlend::prove_in_place`]: crate::surface::procedural_blend::ProceduralBlend::prove_in_place
///
/// # Errors
/// The kernel's cancellation.
pub fn prove_kept_bound(k: &Kernel, s: &mut Surface) -> Result<bool> {
    if kept_bound_proved(s) {
        return Ok(true);
    }
    let proved = match s.prove_offset_in_place(k) {
        Ok(Some(_)) => Ok(()),
        Ok(None) => match s.kind_mut() {
            SurfaceKind::ProceduralBlend(pb) if pb.is_uncertified() => {
                pb.prove_in_place(k).map(|_| ())
            }
            _ => Ok(()),
        },
        Err(e) => Err(e),
    };
    match proved {
        Err(e) if e.is_cancelled() => Err(e),
        _ => Ok(kept_bound_proved(s)),
    }
}

/// The thickness `x` and `y`'s definitions give, when one is the other's offset by definition,
/// with the two faces' certified bounds. Each definition is a sheet `S + d n` of its base `S`
/// along the base's NURBS normal `n`:
/// - a sheet defined on the other face's surface is `|d|` from it;
/// - two sheets defined on one base, `S + d_x n` and `S' + d_y n'` with `S'` proved `S` and `n'`
///   proved `s n` (`s` = ±1, [`one_surface_sense`]), are `|d_x - s d_y|` apart.
///
/// Every value is taken from the definitions and the proved identities alone; no reading
/// chooses between them. Two found for one pair must agree within the bounds, and the value must
/// lie within `budget` and the bounds of `estimate` (the balls' reading), so a relation never
/// names a wall other than the one the balls found. `None` otherwise, and where no definition
/// relates the faces: the pair then goes to the proof.
fn defined_thickness(
    k: &Kernel,
    x: &Surface,
    y: &Surface,
    estimate: f64,
    budget: f64,
) -> Option<(f64, f64)> {
    let bounds = x.certified_bound() + y.certified_bound();
    let mut values: Vec<f64> = Vec::new();
    if let Some(d) = definition(y) {
        if one_surface_sense(k, d.base(), x).is_some() {
            values.push(d.distance().abs());
        }
    }
    if let Some(d) = definition(x) {
        if one_surface_sense(k, d.base(), y).is_some() {
            values.push(d.distance().abs());
        }
    }
    if let (Some(dx), Some(dy)) = (definition(x), definition(y)) {
        if let Some(sense) = one_surface_sense(k, dx.base(), dy.base()) {
            values.push((dx.distance() - sense * dy.distance()).abs());
        }
    }
    agreed(&values, estimate, budget, bounds).map(|t| (t, bounds))
}

/// Whether the wall between `a` and `b` is an offset wall, and how that is known (module docs):
/// in closed form, by definition, or by a proof within `budget` (the largest `e` it may give, mm).
/// `thickness` is the wall's thickness as its balls read it ([`medial_ball`]); an exact thickness
/// replaces it, and is taken only when it lies within `budget` (and the definitions' bounds) of
/// it, so a relation never names a wall other than the one the balls found.
///
/// The proof offsets `a`'s patch over its parameter box by `thickness` into the material, within
/// a quarter of `budget` ([`certified_offset`]), and proves `b`'s patch over its box within what
/// is left of `budget` of it, both ways ([`certify_nurbs_within_tolerance`]). A refused offset
/// (one that folds, or does not converge) is [`Relation::Unproved`], as is a face with no NURBS
/// form in its own parameters.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a `thickness` or `budget` that is not finite and positive;
/// the kernel's cancellation.
pub fn offset_relation(
    k: &Kernel,
    a: &Side<'_>,
    b: &Side<'_>,
    thickness: f64,
    budget: f64,
) -> Result<Relation> {
    if !(thickness.is_finite() && thickness > 0.0 && budget.is_finite() && budget > 0.0) {
        return Err(SolidError::invalid_input(
            OP_RELATION,
            "a thickness and a budget that are finite and positive",
        ));
    }
    k.check_cancelled(OP_RELATION)?;
    let (sa, sb) = (&a.face.surface, &b.face.surface);
    if let Some((t, [offset, slope])) = analytic_wall(k, sa, sb) {
        // exactly aligned: bound 0; aligned within the tolerances: their effect over the wall
        let bound = if slope == 0.0 {
            Some(offset)
        } else {
            span(k, a, b).map(|d| offset + slope * d)
        };
        return Ok(match bound {
            Some(bound) if (t - thickness).abs() <= budget && bound <= budget => Relation::Exact {
                thickness: t,
                bound,
            },
            _ => Relation::Unproved,
        });
    }
    // a kept bound only stated (not proved) cannot enter a proved one
    if !(kept_bound_proved(sa) && kept_bound_proved(sb)) {
        return Ok(Relation::Unproved);
    }
    if let Some((t, bound)) = defined_thickness(k, sa, sb, thickness, budget) {
        // the definitions' bounds are the relation's: within the budget, or nothing is proved
        return Ok(if bound <= budget {
            Relation::Exact {
                thickness: t,
                bound,
            }
        } else {
            Relation::Unproved
        });
    }
    // The proof offsets one face: the one without a kept definition where only one has one (its
    // net is its geometry). Either is sound: the proof bounds distances, and a face's distance
    // from a point moves by at most its own bound when its net stands for its definition.
    let (a, b) = if sa.procedural_definition().is_some() && sb.procedural_definition().is_none() {
        (b, a)
    } else {
        (a, b)
    };
    Ok(match offset_bound(k, a, b.face, thickness, budget)? {
        Some(bound) => Relation::Certified { thickness, bound },
        None => Relation::Unproved,
    })
}

/// How far `b` lies from `a`'s offset by `depth` into the material (against `a`'s outward
/// normal), proved within `budget`: `G`, the certified offset of `a`'s patch over its parameter
/// box ([`certified_offset`], within a quarter of `budget`), is proved within what is left of `b`'s
/// patch over its box, both ways ([`certify_nurbs_within_tolerance`]), the two refined to each
/// other's pieces within [`MAX_REFINED_POINTS`] (as they are past it). The bound is `G`'s, the
/// proof's and the faces' own kept bounds ([`Surface::certified_bound`]), which must be proved
/// ([`kept_bound_proved`]). `None` where any step is refused or the bound passes `budget`; the
/// wall's relation ([`offset_relation`]) and a built sheet's distance from the offset it stands
/// for both read it.
///
/// # Errors
/// [`SolidError::InvalidInput`] for a `depth` or `budget` that is not finite and positive; the
/// kernel's cancellation.
pub fn offset_bound(
    k: &Kernel,
    a: &Side<'_>,
    b: &FaceSurface,
    depth: f64,
    budget: f64,
) -> Result<Option<f64>> {
    if !(depth.is_finite() && depth > 0.0 && budget.is_finite() && budget > 0.0) {
        return Err(SolidError::invalid_input(
            OP_RELATION,
            "a depth and a budget that are finite and positive",
        ));
    }
    k.check_cancelled(OP_RELATION)?;
    let (sa, sb) = (&a.face.surface, &b.surface);
    if !(kept_bound_proved(sa) && kept_bound_proved(sb)) {
        return Ok(None);
    }
    let (Some(pa), Some(pb)) = (patch(k, sa, &a.face.uv_domain), patch(k, sb, &b.uv_domain)) else {
        return Ok(None);
    };
    // into the material: against the outward normal, which is the form's own where outward is 1
    let d = -a.outward * depth;
    let g = match certified_offset(k, &pa, d, 0.25 * budget) {
        Ok(g) => g,
        Err(e) if e.is_cancelled() => return Err(e),
        Err(_) => return Ok(None),
    };
    let own = sa.certified_bound() + sb.certified_bound();
    let left = budget - g.bound - own;
    if left.is_nan() || left <= 0.0 {
        return Ok(None);
    }
    // `b`'s net run as `G`'s does (a sheet made by another construction may run its parameters
    // the other way, or swap them)
    let Some(pb) = aligned(&g.surface, &pb) else {
        return Ok(None);
    };
    // refined to each other's pieces where that stays within the cap; as they are otherwise
    let refined = with_knots_of(&g.surface, &pb, MAX_REFINED_POINTS).zip(with_knots_of(
        &pb,
        &g.surface,
        MAX_REFINED_POINTS,
    ));
    let (rg, rb) = refined
        .as_ref()
        .map_or((&g.surface, &pb), |(rg, rb)| (rg, rb));
    k.check_cancelled(OP_RELATION)?;
    Ok(certify_nurbs_within_tolerance(rg, rb, left, true).map(|e| g.bound + e + own))
}
