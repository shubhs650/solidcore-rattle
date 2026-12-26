// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::cylinder_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::cylinder_section::*;
pub(crate) use ::solidcore_geometry7::surface::procedural_sweep::cylinder_section::*;
use crate::methods::*;

use super::section_order::{Affine, Flank};
use super::{Motion, ProceduralSweep};
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface::{IsoCurveOptions, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::surface::cone::Cone;
use crate::surface::surface::exact_pieces::certified_lift;
use crate::surface::surface::p2::{SurfaceIntersection, TsectCurveType};
use crate::surface::surface::trim_row_gap::affine_row_trim_gap_bound;
use crate::surface::surface::{Surface, SurfaceKind};

/// Check the lift on the written chart with the error still available after
/// the chart is compared to the definition at this very UV. These distances
/// must be added; proximity to a different point on the screw cannot replace it.
pub fn prove_wall_trim(
    k: &Kernel,
    sweep: &ProceduralSweep,
    chart: &Surface,
    trim: &Curve,
    curve: &Curve,
    tolerance: f64,
) -> Result<Option<f64>> {
    let interval = curve.natural_interval();
    let CurveKind::Line(line) = trim.kind() else {
        return Ok(None);
    };
    let domain = chart.natural_uv_domain_with_nurb(k)?;
    // A straight line lies in the rectangle when its exact endpoints do.
    // The written chart's certificate does not cover end-span extrapolation.
    let range = [interval.min(), interval.max()];
    let [Some(a), Some(b)] = range.map(|t| line.exact_point_at_parameter(t)) else {
        return Ok(None);
    };
    let ends = [a, b].map(|p| Point2::new(p.x, p.y));
    if trim.natural_interval() != interval || !ends.iter().all(|&p| domain.contains_point(p, 0.0)) {
        return Ok(None);
    }
    let wall_error = wall_chart_error(sweep, trim)?;
    let remaining = (Ivl::from(tolerance) - Ivl::from(wall_error)).lo;
    if !(wall_error.is_finite() && wall_error >= 0.0 && remaining > 0.0) {
        return Ok(None);
    }
    // A nondegenerate bounded line is affine on its entire natural interval.
    // The row enclosure compares the same parameters and spends the same tolerance.
    let row_bound = match chart.kind() {
        SurfaceKind::BSpline(net)
            if line.is_bounded() && !crate::geom::tol::is_zero(interval.length()) =>
        {
            ignored(affine_row_trim_gap_bound(k, net, curve, ends, range))?.flatten()
        }
        _ => None,
    };
    let lift = if let Some(bound) = row_bound.filter(|&bound| bound <= remaining) {
        bound
    } else if let Some(bound) = ignored(certified_lift(k, chart, trim, curve, interval, remaining))?
    {
        bound
    } else {
        return Ok(None);
    };
    let physical = Ivl::from(wall_error) + Ivl::from(lift);
    Ok((physical.hi <= tolerance).then_some(physical.hi))
}

/// The wall `wall` (its face's parameters `domain`) cut by the cylinder `cylinder` (the surface
/// `other`, its face's parameters `other_domain`), when the module's cases hold; `None` otherwise.
///
/// # Errors
///
/// Those of evaluating the surfaces and of extracting an iso curve.
pub fn intersect(
    k: &Kernel,
    wall: (&ProceduralSweep, &BSplineSurface),
    domain: &Extent2d,
    (cylinder, other): (&Cone, &Surface),
    other_domain: &Extent2d,
    tolerance: f64,
    options: SectionOptions,
) -> Result<Option<SurfaceIntersection>> {
    let SectionOptions {
        wall_first,
        cubic_rail_bound,
    } = options;
    let (sweep, net) = wall;
    let Motion::Screw(m) = sweep.motion() else {
        return Ok(None);
    };
    if m.law().is_some() || !cylinder.is_cylinder() || !(tolerance > 0.0) {
        return Ok(None);
    }
    let normal = !sweep.is_label() && sweep.normal_offset_source().is_some();
    // A wall of at most a half turn and an eighth is a piece of a thread built in half-turn
    // faces (`Walls::Pieces`, each piece at most 202.5 degrees), the construction designs saved
    // before continuous flanks still name their faces by: it keeps the general intersection, so
    // those faces come out in the order the names were saved for. A longer wall is a joined one.
    let (Some(&first), Some(&last)) = (sweep.stations().first(), sweep.stations().last()) else {
        return Ok(None);
    };
    // (A wall that only touches the cylinder is taken at any length: the general intersection
    // makes hundreds of short curves of it, #36481. Only by `ContactReading::Exact`: a boolean may
    // build from the general intersection's curves and not from the exact one.)
    let piece = !normal && !(last - first > PIECE_TURN);
    let natural = net.natural_uv_domain();
    if !(natural.contains_point(domain.min(), 0.0) && natural.contains_point(domain.max(), 0.0)) {
        return Ok(None);
    }
    // The cylinder's axis, its radius, and the heights and turn its face covers.
    let canonical = cylinder.canonical();
    let (c_origin, c_axis) = (canonical.origin.origin(), canonical.origin.z_axis());
    let radius = canonical.radius;
    let (k_axis, o) = (m.axis(), m.origin());
    let reach = radius + (o - c_origin).length();
    let off = (o - c_origin) - c_axis * (o - c_origin).dot(c_axis);
    let tilt = c_axis.cross(k_axis).length();
    if !(radius > 0.0 && tilt * reach <= 1e-3 * tolerance && off.length() <= 1e-3 * tolerance) {
        return Ok(None);
    }
    // How far the cylinder's axis may be from the screw's over the wall's reach: added to each
    // edge's deviation.
    let misaligned = off.length() + tilt * reach;
    let (h_lo, h_hi, sector) =
        if let Some((lo, hi)) = face_heights(k, other, other_domain, c_origin, c_axis, cylinder)? {
            (lo, hi, None)
        } else if normal {
            let Some((heights, sector)) =
                partial_cylinder_face(k, other, other_domain, c_origin, c_axis, cylinder)?
            else {
                return Ok(None);
            };
            (heights.0, heights.1, Some(sector))
        } else {
            return Ok(None);
        };
    // Which of the face's parameters is the profile's: (w, t) is (u, v), or (v, u) swapped.
    let (a, b, swapped) = sweep.definition_map();
    let (w_dir, p_ivl, q_ivl) = if swapped {
        (SurfParamType::V, domain.v_interval(), domain.u_interval())
    } else {
        (SurfParamType::U, domain.u_interval(), domain.v_interval())
    };
    let to_w = |p: f64| a[0] + b[0] * p;
    // The profile's distance from the axis less the radius, at the face's profile parameter.
    let profile = sweep.profile();
    let gap = |p: f64| -> Result<f64> {
        let q = profile.evaluate_point(to_w(p))? - o;
        Ok((q - k_axis * q.dot(k_axis)).length() - radius)
    };
    let w_lo = to_w(p_ivl.min()).min(to_w(p_ivl.max()));
    let w_hi = to_w(p_ivl.min()).max(to_w(p_ivl.max()));
    let ws = if piece {
        None
    } else if normal {
        monotone_crossing(profile, o, k_axis, radius, w_lo, w_hi)?
    } else if profile.canonical()?.degree == 1 {
        line_crossings(profile, o, k_axis, radius, w_lo, w_hi, tolerance)?
    } else {
        curve_crossings(profile, o, k_axis, radius, w_lo, w_hi, tolerance)?
    };
    let (ws, touches) = match ws {
        Some(ws) => (ws, false),
        None if normal || !k.contact_readings().takes_exact() => return Ok(None),
        None => match touch(profile, o, k_axis, radius, w_lo, w_hi, tolerance)? {
            Some(w) => {
                k.contact_readings().note_exact();
                (vec![w], true)
            }
            None => return Ok(None),
        },
    };
    let roots: Vec<f64> = ws.iter().map(|&w| (w - a[0]) / b[0]).collect();
    // No crossing found: certify directly on the NURBS net's control grid that every point of the
    // wall over `p_ivl` stays strictly away from the cylinder's radius, and return empty without
    // invoking general SSI.
    if roots.is_empty() {
        let h_abs = h_lo.abs().max(h_hi.abs());
        let off_len = off.length();
        let origin_shift = (o - c_origin).length();
        if net_strictly_off_cylinder(
            k,
            net,
            sweep,
            o,
            k_axis,
            radius,
            (p_ivl.min(), p_ivl.max()),
            (tolerance, off_len, tilt, origin_shift, h_abs),
        )? {
            return Ok(Some(SurfaceIntersection::default()));
        }
        return Ok(None);
    }
    // The side the cylinder's natural normal faces: out of the axis (+1) or into it (-1).
    let cylinder_side = {
        let d = other.evaluate(k, other_domain.min(), 1, 1, EvaluateFlags::default())?;
        let (Some(p), Some(du), Some(dv)) = (
            d.first().and_then(|r| r.first()).copied(),
            d.get(1).and_then(|r| r.first()).copied(),
            d.first().and_then(|r| r.get(1)).copied(),
        ) else {
            return Ok(None);
        };
        let r = (p - c_origin) - c_axis * (p - c_origin).dot(c_axis);
        let side = du.cross(dv).dot(r);
        if !(side.abs() > 0.0) {
            return Ok(None);
        }
        side.signum()
    };
    let wall_chart = normal.then(|| Surface::from(net.clone_exact_shared()));
    let mut result = SurfaceIntersection::default();
    for p0 in roots {
        let residual = gap(p0)?.abs();
        let source_error = if normal {
            let Some(bound) = exact_section_rail_error(k, sweep, radius, [w_lo, w_hi], to_w(p0))?
            else {
                return Ok(None);
            };
            bound
        } else {
            0.0
        };
        // Along the iso curve the height above the cylinder's origin; its stretch within the
        // face's heights is the intersection.
        let point = |q: f64| {
            let uv = if swapped {
                Point2::new(q, p0)
            } else {
                Point2::new(p0, q)
            };
            net.evaluate_point(uv)
        };
        let height = |q: f64| -> Result<f64> { Ok((point(q)? - c_origin).dot(c_axis)) };
        let Some((q0, q1)) = clip(&height, q_ivl.min(), q_ivl.max(), h_lo, h_hi)? else {
            continue;
        };
        // The cylinder's face is one period of its angle, its seam at the angle of its
        // domain's first corner: the helix is cut there, each piece within the face. The
        // angle is measured from opposite the seam, so the seam is where it wraps.
        let seam = {
            let q = other.evaluate_point(k, other_domain.min())? - c_origin;
            q - c_axis * q.dot(c_axis)
        };
        let Some(x_axis) = (seam.length() > 0.0).then(|| seam * (-1.0 / seam.length())) else {
            return Ok(None);
        };
        let y_axis = c_axis.cross(x_axis);
        let angle = |q: f64| -> Result<f64> {
            let r = point(q)? - c_origin;
            Ok(crate::math::det::atan2(r.dot(y_axis), r.dot(x_axis)))
        };
        let samples = 8 * sweep.stations().len() + 64;
        let Some(mut cuts) = seam_cuts(&angle, q0, q1, samples)? else {
            return Ok(None);
        };
        if let Some(sector) = &sector {
            let y = c_axis.cross(sector.opposite_end);
            let end_angle = |q: f64| -> Result<f64> {
                let r = point(q)? - c_origin;
                Ok(crate::math::det::atan2(
                    r.dot(y),
                    r.dot(sector.opposite_end),
                ))
            };
            let Some(end_cuts) = seam_cuts(&end_angle, q0, q1, samples)? else {
                return Ok(None);
            };
            cuts.extend(end_cuts);
            cuts.sort_by(f64::total_cmp);
        }
        // A cut at an end, or within rounding of one, is the end itself (a helix that starts or
        // stops on the seam).
        let lead = m.pitch() / std::f64::consts::TAU;
        // a tolerance's length along the helix, in the face's parameter (t = a + b q)
        let near = tolerance / ((radius * radius + lead * lead).sqrt() * b[1].abs());
        let mut ends = vec![q0];
        for c in cuts {
            if c - ends.last().copied().unwrap_or(q0) > near && q1 - c > near {
                ends.push(c);
            }
        }
        ends.push(q1);
        for piece in ends.windows(2) {
            let [qa, qb] = *piece else {
                continue;
            };
            if !(qa < qb) {
                continue;
            }
            let mid = 0.5 * qa + 0.5 * qb;
            if let Some(sector) = &sector {
                let across = (sector.sense * (angle(mid)? + std::f64::consts::PI))
                    .rem_euclid(std::f64::consts::TAU);
                if !(across < sector.width) {
                    continue;
                }
            }
            let iso_domain = if swapped {
                Extent2d::from_bounds(qa, p_ivl.min(), qb, p_ivl.max())
            } else {
                Extent2d::from_bounds(p_ivl.min(), qa, p_ivl.max(), qb)
            };
            let iso = net.create_iso_parametric_curve(
                k,
                w_dir,
                p0,
                IsoCurveOptions {
                    domain: Some(iso_domain),
                    uv_iso_curve: !normal,
                },
            )?;
            // The net's iso curve lies on the net exactly. Certify the rail on the
            // cylinder before using it. The offset carries an additional proof for
            // its cubic chart, and other sections use the quadratic arc proof.
            let cubic_proof = cubic_rail_bound.filter(|_| {
                normal
                    && net
                        .gw_nurb()
                        .is_some_and(|nurb| (if swapped { nurb.p() } else { nurb.q() }) == 3)
            });
            let off_radius = if let Some(prove) = cubic_proof {
                prove(k, cylinder, &iso.curve)?
            } else {
                on_cylinder(&iso.curve, o, k_axis, radius)?
            };
            let Some(off_radius) = off_radius else {
                return Ok(None);
            };
            let rounding = 64.0 * f64::EPSILON * (reach + h_hi.abs().max(h_lo.abs()));
            // Each curve runs along the cross product of the first surface's normal and the
            // second's, as the general intersection's do: the boolean reads its sides from that.
            let uv_mid = if swapped {
                Point2::new(mid, p0)
            } else {
                Point2::new(p0, mid)
            };
            let d = net.evaluate(uv_mid, 1, 1, EvaluateFlags::default())?;
            let (Some(du), Some(dv)) = (
                d.get(1).and_then(|r| r.first()).copied(),
                d.first().and_then(|r| r.get(1)).copied(),
            ) else {
                return Ok(None);
            };
            let tangent = if swapped { du } else { dv };
            let at = net.evaluate_point(uv_mid)? - c_origin;
            let out = at - c_axis * at.dot(c_axis);
            let n_cyl = out * (cylinder_side / out.length());
            let n_wall = du.cross(dv);
            let along = if wall_first {
                n_wall.cross(n_cyl)
            } else {
                n_cyl.cross(n_wall)
            };
            let mut curve_3d = Curve::from(iso.curve);
            // The wall's line, on the piece's own stretch, as the 3D curve is.
            let mut uv = match iso.uv_iso_curve {
                Some(mut line) => {
                    let mut stretch = curve_3d.natural_interval();
                    line.trim(k, &mut stretch, TrimMode::Notify)?;
                    Some(line)
                }
                None => None,
            };
            // (where the surfaces touch, the two normals are parallel and give no direction)
            let reversed = !touches && tangent.dot(along) < 0.0;
            if reversed {
                let stretch = curve_3d.natural_interval();
                curve_3d.reverse_parameterization(k, &stretch)?;
                if let Some(line) = uv.as_mut() {
                    let stretch = line.natural_interval();
                    line.reverse_parameterization(k, &stretch)?;
                }
            }
            let deviation =
                residual.max(off_radius) + 2.0 * ARC_SLACK * radius + misaligned + rounding;
            let mut deviation = if normal {
                (Ivl::from(deviation) + Ivl::from(source_error)).hi
            } else {
                deviation
            };
            if let Some(chart) = &wall_chart {
                if !(deviation <= tolerance) {
                    return Ok(None);
                }
                let turn = Extent1d::from_min_max(qa, qb);
                let CurveKind::BSpline(rail) = curve_3d.kind() else {
                    return Ok(None);
                };
                let Some(trim) = ignored(wall_iso_trim(
                    swapped,
                    p0,
                    turn,
                    reversed,
                    curve_3d.natural_interval(),
                    Some(rail),
                ))?
                else {
                    return Ok(None);
                };
                let Some(physical) = prove_wall_trim(k, sweep, chart, &trim, &curve_3d, tolerance)?
                else {
                    return Ok(None);
                };
                uv = Some(trim);
                deviation = deviation.max(physical);
            }
            result.curves_3d.push(curve_3d);
            result.curve_types.push(if touches {
                TsectCurveType::Tangent
            } else {
                TsectCurveType::Crossing
            });
            result.deviations.push(deviation);
            result.surface1_uv_curves.push(uv);
            result.surface2_uv_curves.push(None);
        }
    }
    // Nothing within the faces: the general intersection decides.
    if result.curves_3d.is_empty() {
        return Ok(None);
    }
    Ok(Some(result))
}

/// The sector cut from a full cylindrical chart. Require both angular bounds
/// on the proved polar conversion and keep the original axial interval.
fn partial_cylinder_face(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    origin: Point3,
    axis: Vec3,
    cylinder: &Cone,
) -> Result<Option<((f64, f64), AngularSector)>> {
    let Some(polar) = cylinder.rev().polar_curve() else {
        return Ok(None);
    };
    let angular = polar.canonical().domain;
    if angular.max() - angular.min() != 360.0 {
        return Ok(None);
    }
    let natural = surface.natural_uv_domain_with_nurb(k)?;
    if !(natural.contains_point(domain.min(), 0.0) && natural.contains_point(domain.max(), 0.0)) {
        return Ok(None);
    }
    let mut whole = *domain;
    let line_is_u = cylinder.canonical().swap_uv;
    let end = if line_is_u {
        whole.min.y = natural.min.y;
        whole.max.y = natural.max.y;
        Point2::new(domain.min.x, domain.max.y)
    } else {
        whole.min.x = natural.min.x;
        whole.max.x = natural.max.x;
        Point2::new(domain.max.x, domain.min.y)
    };
    let Some(heights) = face_heights(k, surface, &whole, origin, axis, cylinder)? else {
        return Ok(None);
    };
    let (a, exact_a) = cylinder.convert_uv_from_nurbs_to_step_exact(k, domain.min())?;
    let (b, exact_b) = cylinder.convert_uv_from_nurbs_to_step_exact(k, end)?;
    let turn = (b.x - a.x).to_radians();
    if !(exact_a && exact_b && turn.abs() > 0.0 && turn.abs() < std::f64::consts::TAU) {
        return Ok(None);
    }
    let q = surface.evaluate_point(k, end)? - origin;
    let r = q - axis * q.dot(axis);
    let length = r.length();
    if !(length.is_finite() && length > 0.0) {
        return Ok(None);
    }
    Ok(Some((
        heights,
        AngularSector {
            opposite_end: r * (-1.0 / length),
            sense: turn.signum(),
            width: turn.abs(),
        },
    )))
}

/// The heights above `origin` along `axis` the cylinder's face `domain` spans, when the face goes
/// round the whole turn (its angular range is its surface's natural one); `None` otherwise.
fn face_heights(
    k: &Kernel,
    surface: &Surface,
    domain: &Extent2d,
    origin: Point3,
    axis: Vec3,
    cylinder: &Cone,
) -> Result<Option<(f64, f64)>> {
    let natural = surface.natural_uv_domain_with_nurb(k)?;
    let linear_is_u = cylinder.canonical().swap_uv;
    let (turn, whole) = if linear_is_u {
        (domain.v_interval(), natural.v_interval())
    } else {
        (domain.u_interval(), natural.u_interval())
    };
    let span = (whole.max() - whole.min()).abs();
    // The surface itself goes round the whole turn: its natural angular ends are one seam.
    let (lin_lo, lin_hi) = if linear_is_u {
        (domain.u_interval().min(), domain.u_interval().max())
    } else {
        (domain.v_interval().min(), domain.v_interval().max())
    };
    let lin = 0.5 * (lin_lo + lin_hi);
    let corner = |t: f64| {
        if linear_is_u {
            Point2::new(lin, t)
        } else {
            Point2::new(t, lin)
        }
    };
    let gap = (surface.evaluate_point(k, corner(whole.min()))?
        - surface.evaluate_point(k, corner(whole.max()))?)
    .length();
    let scale = 1.0 + (surface.evaluate_point(k, corner(whole.min()))? - origin).length();
    if !(gap <= 1e-12 * scale) {
        return Ok(None);
    }
    let slack = 1e-12 * (1.0 + whole.max().abs().max(whole.min().abs()));
    let whole_turn = (turn.min() - whole.min()).abs() <= slack
        && (turn.max() - whole.max()).abs() <= slack
        && span > 0.0;
    if !whole_turn {
        return Ok(None);
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for uv in [domain.min(), domain.max()] {
        let h = (surface.evaluate_point(k, uv)? - origin).dot(axis);
        lo = lo.min(h);
        hi = hi.max(h);
    }
    Ok((lo.is_finite() && hi.is_finite() && lo < hi).then_some((lo, hi)))
}

/// Whether a screw-swept wall `wall` over `domain` and a cylinder `cylinder` over
/// `cylinder_domain` meet in closed form ([`intersect`] gives a section at `tolerance`, as the
/// face intersection asks it, `wall_first` or not alike: it only swaps the UV curves): the Boolean's
/// backstop for a joined wall read as coincident (`boolean::screw_edge_run`) passes such a pair,
/// whose section is the exact one, and refuses the rest, whose section the general intersection
/// traced.
///
/// # Errors
///
/// Those of [`intersect`].
pub fn takes_closed_form(
    k: &Kernel,
    wall: &Surface,
    domain: &Extent2d,
    cylinder: &Surface,
    cylinder_domain: &Extent2d,
    tolerance: f64,
) -> Result<bool> {
    let (Some(sweep), SurfaceKind::BSpline(net), SurfaceKind::Cone(cone)) =
        (wall.kept_sweep(), wall.kind(), cylinder.kind())
    else {
        return Ok(false);
    };
    Ok(intersect(
        k,
        (sweep, net),
        domain,
        (cone, cylinder),
        cylinder_domain,
        tolerance,
        SectionOptions {
            wall_first: true,
            cubic_rail_bound: None,
        },
    )?
    .is_some())
}
