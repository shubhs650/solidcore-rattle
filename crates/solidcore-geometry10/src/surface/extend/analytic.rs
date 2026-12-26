// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend::analytic` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::extend::analytic::*;
pub(crate) use ::solidcore_geometry7::surface::extend::analytic::*;
use crate::methods::*;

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

/// `s`, an analytic kind (cone, sphere, or a `Natural` torus; a plane with `planes`) or an
/// offset surface of one, extended past the sides `asked` of its natural box by `distance`
/// and round the axis as far as `runs` ask (module docs); `None` for any other kind (including
/// a torus asked for a non-`Natural` continuity, whose round-the-axis sides are handled by
/// [`revolution_turned_on`] and whose tube sides are then extended as asked).
pub(super) fn analytic_extended_sides(
    k: &Kernel,
    s: &Surface,
    asked: &[BoxSide],
    how: Continuity,
    distance: f64,
    planes: bool,
    runs: &[AxisRun],
) -> Result<Option<ExtendedSides>> {
    let mut offsets = Vec::new();
    let mut carrier = s;
    while let SurfaceKind::OffsetSurface(o) = carrier.kind() {
        offsets.push(o.offset_distance());
        carrier = o.base_surface();
    }
    let plane = matches!(carrier.kind(), SurfaceKind::Plane(_));
    let torus_natural =
        how == Continuity::Natural && matches!(carrier.kind(), SurfaceKind::Torus(_));
    if !(plane && planes
        || torus_natural
        || matches!(
            carrier.kind(),
            SurfaceKind::Cone(_) | SurfaceKind::Sphere(_)
        ))
    {
        return Ok(None);
    }
    if !(distance.is_finite() && distance > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "the distance is not finite and positive",
        ));
    }
    // the form proved on its label once; its continuation is certified at the end
    let support = AnalyticSupport::check(k, carrier)?;
    let implicit = support.implicit();
    let form = crate::blend::fillet_section::station::as_b_spline(k, carrier)?
        .ok_or_else(|| {
            SolidError::surface(
                OP,
                SurfaceFailure::Defect {
                    why: "the carrier has no B-spline form, though `AnalyticSupport::check` just made the same form of it and proved it on its kind",
                },
            )
        })?
        .into_owned();
    let step = carrier.step_uv_domain();
    let open = TURN - step.u_interval().length().to_radians();
    let (frame, along) = match implicit {
        Implicit::Cone {
            origin,
            axis,
            radius,
            tan_angle,
        } => (
            Frame {
                origin,
                axis,
                apex: (tan_angle != 0.0).then(|| origin + axis * (-radius / tan_angle)),
                size: 0.0,
                quarter: 0.25 * open,
                tube_left: 0.0,
            },
            Iso::Ruling,
        ),
        Implicit::Sphere { centre, radius } => {
            let AnalyticSupport::Sphere { placement, .. } = support else {
                return Err(SolidError::surface(
                    OP,
                    SurfaceFailure::Defect {
                        why: "the support is not the sphere its implicit form says, though `implicit` gives a sphere's form only of a sphere's support",
                    },
                ));
            };
            (
                Frame {
                    origin: centre,
                    axis: placement.x_axis().cross(placement.y_axis()),
                    apex: None,
                    size: radius,
                    quarter: 0.25 * open,
                    tube_left: 0.0,
                },
                Iso::Meridian { radius },
            )
        }
        Implicit::Torus {
            centre,
            axis,
            major,
            minor,
        } => (
            Frame {
                origin: centre,
                axis,
                apex: None,
                size: major + minor,
                quarter: 0.25 * open,
                tube_left: TURN - step.v_interval().length().to_radians(),
            },
            Iso::Tube { major, minor },
        ),
        // straight both ways (its form is bilinear), never capped
        Implicit::Plane { origin, normal } => (
            Frame {
                origin,
                axis: normal,
                apex: None,
                size: 0.0,
                quarter: 0.0,
                tube_left: 0.0,
            },
            Iso::Ruling,
        ),
    };
    extended_on(
        k,
        s,
        (carrier, &offsets),
        form,
        (implicit, frame, Some(along)),
        (open, runs),
        (asked, distance),
    )
    .map(Some)
}

/// `s`, a torus or a surface of revolution whose generator is an arc of one circle, or an
/// offset surface of one, with its sides round the axis among `asked` extended `distance` as
/// a torus's are (module docs: up to a quarter of the turn it leaves open, farther to hold
/// `runs`); its other sides are left [`SideExtension::NotAsked`], for the caller to extend as
/// asked. For a torus this is used on non-`Natural` continuities (`Ruled`, `Tangent`, `Curvature`), so its tube sides
/// extend with the requested continuity just as a revolved circle arc's do. For a revolution,
/// the torus is read off its generator's circle (`generator_is_circle`, whatever curve the
/// generator was made from) and proved on its NURB form by [`lies_on`] first. `None` for any
/// other surface, and for a revolution whose form is off the torus read.
///
/// # Errors
///
/// `InvalidInput` for a distance not finite and positive; those of reading the arc, making
/// the form, proving it on the torus and of the extension.
pub(super) fn revolution_turned_on(
    k: &Kernel,
    s: &Surface,
    asked: &[BoxSide],
    distance: f64,
    runs: &[AxisRun],
) -> Result<Option<ExtendedSides>> {
    let mut offsets = Vec::new();
    let mut carrier = s;
    while let SurfaceKind::OffsetSurface(o) = carrier.kind() {
        offsets.push(o.offset_distance());
        carrier = o.base_surface();
    }
    if matches!(carrier.kind(), SurfaceKind::Torus(_)) {
        if !(distance.is_finite() && distance > 0.0) {
            return Err(SolidError::invalid_input(
                OP,
                "the distance is not finite and positive",
            ));
        }
        let support = AnalyticSupport::check(k, carrier)?;
        let implicit = support.implicit();
        let Implicit::Torus {
            centre,
            axis,
            major,
            minor,
        } = implicit
        else {
            return Err(SolidError::surface(
                OP,
                SurfaceFailure::Defect {
                    why: "the support is not the torus its carrier kind says",
                },
            ));
        };
        let form = crate::blend::fillet_section::station::as_b_spline(k, carrier)?
            .ok_or_else(|| {
                SolidError::surface(
                    OP,
                    SurfaceFailure::Defect {
                        why: "the carrier has no B-spline form, though `AnalyticSupport::check` just made the same form of it and proved it on its kind",
                    },
                )
            })?
            .into_owned();
        let open = TURN - carrier.step_uv_domain().u_interval().length().to_radians();
        let frame = Frame {
            origin: centre,
            axis,
            apex: None,
            size: major + minor,
            quarter: 0.25 * open,
            tube_left: 0.0,
        };
        return extended_on(
            k,
            s,
            (carrier, &offsets),
            form,
            (implicit, frame, None),
            (open, runs),
            (asked, distance),
        )
        .map(Some);
    }
    if !matches!(carrier.kind(), SurfaceKind::SurfOfRevolution(_)) {
        return Ok(None);
    }
    // its generator read off its NURB form, whatever curve it was made from (a B-spline arc
    // or a circle), as the offset reads it; a NURB that cannot be made is not one
    let Ok(SurfaceKind::SurfOfRevolution(rev)) = carrier.kind_with_nurb(k) else {
        return Ok(None);
    };
    let Some((circle, _)) = generator_is_circle(rev) else {
        return Ok(None);
    };
    if !(distance.is_finite() && distance > 0.0) {
        return Err(SolidError::invalid_input(
            OP,
            "the distance is not finite and positive",
        ));
    }
    let Some(form) = crate::blend::fillet_section::station::as_b_spline(k, carrier)? else {
        return Ok(None);
    };
    let form = form.into_owned();
    // the torus: about the axis through the circle's foot on it, of the circle's distance from
    // the axis and its radius (to the net's first point, an end of the generator's arc)
    let position = rev.position();
    let axis = position.x_axis().cross(position.y_axis());
    let from = circle - position.origin();
    let height = axis.dot(from);
    let centre = position.origin() + axis * height;
    let major = (from - axis * height).length();
    let Some(first) = form
        .gw_nurb()
        .and_then(|n| n.cpts().first().and_then(|r| r.first()).copied())
    else {
        return Ok(None);
    };
    let w = if first.w == NOW { 1.0 } else { first.w };
    let minor = (Vec3::new(first.x / w, first.y / w, first.z / w) - circle).length();
    let implicit = Implicit::Torus {
        centre,
        axis,
        major,
        minor,
    };
    if !lies_on(&form, &implicit)? {
        return Ok(None);
    }
    let open = TURN
        - (rev.end_angle_deg() - rev.start_angle_deg())
            .abs()
            .to_radians();
    let frame = Frame {
        origin: centre,
        axis,
        apex: None,
        size: major + minor,
        quarter: 0.25 * open,
        tube_left: 0.0,
    };
    extended_on(
        k,
        s,
        (carrier, &offsets),
        form,
        (implicit, frame, None),
        (open, runs),
        (asked, distance),
    )
    .map(Some)
}

/// `s` with its carrier's `form` (the carrier `s` is under its `offsets`, outermost first)
/// extended past the sides `asked` by `distance` on `implicit` in `frame`, the turn `open`
/// left round the axis and the `runs` round it to hold, along its generator as `along` says;
/// with no `along`, only the sides round the axis, the others left
/// [`SideExtension::NotAsked`].
fn extended_on(
    k: &Kernel,
    s: &Surface,
    (carrier, offsets): (&Surface, &[f64]),
    form: BSplineSurface,
    (implicit, frame, along): (Implicit, Frame, Option<Iso>),
    (open, runs): (f64, &[AxisRun]),
    (asked, distance): (&[BoxSide], f64),
) -> Result<ExtendedSides> {
    // the size of the net's points from the origin, for the rounding of the closed forms
    let net0 = form.gw_nurb().ok_or_else(|| {
        SolidError::surface(
            OP,
            SurfaceFailure::Defect {
                why: "the carrier's form has no NURB, though it was proved on its implicit surface (`AnalyticSupport::check`, or `lies_on` for a revolution) by reading its NURB",
            },
        )
    })?;
    let mut size = frame.size;
    for c in net0.cpts().iter().flatten() {
        let w = if c.w == NOW { 1.0 } else { c.w };
        size = size.max(c.x.abs().max(c.y.abs()).max(c.z.abs()) / w.abs());
    }
    let o = frame.origin;
    let frame = Frame {
        size: size + o.x.abs().max(o.y.abs()).max(o.z.abs()),
        ..frame
    };
    let dom_src = carrier.natural_uv_domain_with_nurb(k)?;
    let turns = turn_reaches(&form, carrier, &frame, open, distance, runs)?;
    let mut cur = form;
    let mut sides = [SideExtension::NotAsked; 4];
    let mut extension = 0.0_f64;
    for ((&side, done), turn) in BoxSide::ALL.iter().zip(sides.iter_mut()).zip(turns) {
        let round = round_the_axis(carrier, side) == Some(true);
        if !asked.contains(&side) || along.is_none() && !round {
            continue;
        }
        let param = if side.is_u() {
            SurfParamType::U
        } else {
            SurfParamType::V
        };
        if carrier.is_closed(k, &dom_src, param, None, false)?.0 {
            *done = SideExtension::Closed;
            continue;
        }
        if carrier.side_diameter(k, &dom_src, side)?.lower <= 0.0 {
            *done = SideExtension::Collapsed;
            continue;
        }
        if matches!(implicit, Implicit::Plane { .. })
            && side.at(&dom_src).abs() >= INFINITE_PARAMETER
        {
            *done = SideExtension::Unbounded;
            continue;
        }
        let iso = match along {
            _ if round => {
                // (a turn not proved open, NaN too, is closed)
                if open.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
                    *done = SideExtension::Closed;
                    continue;
                }
                Iso::Parallel
            }
            Some(along) => along,
            None => continue,
        };
        let grown = match (iso, turn) {
            (Iso::Parallel, TurnReach::Past(turn)) => {
                Some(turn_side(&cur, side, &frame, turn, distance)?)
            }
            (_, TurnReach::UpTo(most) | TurnReach::Past(most)) => {
                extend_side(&cur, side, &frame, (iso, most), &implicit, distance)?
            }
        };
        let Some((grown, across, capped, bound)) = grown else {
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
    // no side extendable (each closed, collapsed or unbounded): the source itself, as
    // [`Surface::extended_sides`] leaves it. A side left `Unchanged` is extendable, its reach
    // below its resolution: the result is the form continued by nothing, the same B-spline
    // family as a reach one least step longer (a plane kept as itself here takes the shell
    // offset's plane branches, which the form does not).
    if !sides.iter().any(|x| {
        matches!(
            x,
            SideExtension::Extended(_) | SideExtension::UpToLimit(_) | SideExtension::Unchanged
        )
    }) {
        return Ok(ExtendedSides {
            surface: s.copy(k)?,
            sides,
            source: 0.0,
            extension,
        });
    }
    if !lies_on(&cur, &implicit)? {
        return Err(refused(ExtendRefusal::NotExact, None));
    }
    let mut surface = carrier.carry_round_on_continuation(Surface::from(cur));
    for &d in offsets.iter().rev() {
        surface = Surface::from(OffsetSurface::new(k, d, surface, true, SS_UNKNOWN)?);
    }
    Ok(ExtendedSides {
        surface,
        sides,
        source: 0.0,
        extension,
    })
}

/// The widened analytic path measures the distance in the side's own frame, from the
/// STEP parameters the construction widened: the closed-form radius and arc keep the
/// result the same at any position. The parameters come through the polar converters, so
/// their own rounding is in the angle and radius bounds, and a conversion that could only
/// be solved numerically is refused as not exact.
pub(super) fn widened_across(
    k: &Kernel,
    (source, source_dom, source_side): (&Surface, &crate::geom::extent2d::Extent2d, BoxSide),
    (s, dom, side): (&Surface, &crate::geom::extent2d::Extent2d, BoxSide),
) -> Result<Across> {
    let support = AnalyticSupport::check(k, s)?;
    let form = crate::blend::fillet_section::station::as_b_spline(k, s)?.ok_or_else(|| {
        SolidError::surface(
            OP,
            SurfaceFailure::Defect {
                why: "the surface has no B-spline form, though `AnalyticSupport::check` just made the same form of it and proved it on its kind",
            },
        )
    })?;
    let middle = side.point(dom, 0.5);
    let end = side.at(&knot_box(&form)?);
    let to = if side.is_u() {
        Point2::new(end, middle.y)
    } else {
        Point2::new(middle.x, end)
    };
    let from = source_side.point(source_dom, 0.5);
    let parallel = round_the_axis(s, side) == Some(true);
    // a straight iso (a cone's ruling, a plane) is its chord, on the form
    let circular = match support.implicit() {
        Implicit::Cone { .. } => parallel,
        Implicit::Sphere { .. } | Implicit::Torus { .. } => true,
        Implicit::Plane { .. } => false,
    };
    if !circular {
        return Ok(super::measure::across(super::measure::chord(
            &form, middle, to,
        )?));
    }
    let (a, a_exact) = source.convert_uv_from_nurbs_to_step_exact(k, from)?;
    let (b, b_exact) = s.convert_uv_from_nurbs_to_step_exact(k, to)?;
    // A numerical inverse is no closed form: its angle is not bounded by the conversion's
    // rounding, so the distance across cannot be certified here.
    if !(a_exact && b_exact) {
        return Err(super::not_exact(None));
    }
    // The polar converters' own rounding, in degrees: it scales with the angles converted
    // (up to a turn), so it is taken from both ends rather than from the difference alone.
    let conv_x = gamma(8) * (a.x.abs() + b.x.abs());
    let conv_y = gamma(8) * (a.y.abs() + b.y.abs());
    let (radius, radius_err, delta, conv) = match support.implicit() {
        Implicit::Cone {
            radius, tan_angle, ..
        } => {
            let term = tan_angle * a.y;
            let r = radius + term;
            (
                r,
                gamma(4) * (radius.abs() + term.abs()) + tan_angle.abs() * conv_y.to_radians(),
                b.x - a.x,
                conv_x,
            )
        }
        Implicit::Sphere { radius, .. } => {
            if parallel {
                let latitude = a.y.to_radians();
                let r = radius * det::cos(latitude);
                (
                    r,
                    gamma(8) * radius * (1.0 + latitude.abs())
                        + radius * det::sin(latitude).abs() * conv_y.to_radians(),
                    b.x - a.x,
                    conv_x,
                )
            } else {
                (radius, 0.0, b.y - a.y, conv_y)
            }
        }
        Implicit::Torus { major, minor, .. } => {
            if parallel {
                let latitude = a.y.to_radians();
                let term = minor * det::cos(latitude);
                (
                    major + term,
                    gamma(12) * (major.abs() + minor * (1.0 + latitude.abs()))
                        + minor * det::sin(latitude).abs() * conv_y.to_radians(),
                    b.x - a.x,
                    conv_x,
                )
            } else {
                (minor, 0.0, b.y - a.y, conv_y)
            }
        }
        Implicit::Plane { .. } => {
            return Ok(super::measure::across(super::measure::chord(
                &form, middle, to,
            )?));
        }
    };
    let angle = delta.to_radians().abs();
    let angle_err = gamma(4) * angle + conv.to_radians();
    Ok(super::measure::across(super::measure::circle_from_angle(
        (radius, radius_err),
        (angle, angle_err),
    )?))
}
