// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_sweep::cylinder_section` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::procedural_sweep::cylinder_section::*;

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
use crate::surface::surface::p2::{SurfaceIntersection, TsectCurveType};
use crate::surface::surface::trim_row_gap::affine_row_trim_gap_bound;
use crate::surface::surface::{Surface, SurfaceKind};

/// A straight iso trim keeps its profile coordinate along its entire interval.
pub fn wall_profile_coordinate(sweep: &ProceduralSweep, trim: &Curve) -> Option<f64> {
    let CurveKind::Line(line) = trim.kind() else {
        return None;
    };
    let (_, _, swapped) = sweep.definition_map();
    let component = |p: Vec3| if swapped { p.y } else { p.x };
    let coordinate = component(line.line_point());
    (coordinate.is_finite() && component(line.line_vector()) == 0.0).then_some(coordinate)
}

/// Bound B(uv) to S(uv) at the trim's actual fixed profile parameter. The
/// perpendicular rotation preserves the seed difference and the refined net
/// bound includes its axial lift, axis normalization and evaluation rounding.
pub fn wall_chart_error(sweep: &ProceduralSweep, trim: &Curve) -> Result<f64> {
    let Some(normal) = &sweep.normal else {
        return Ok(sweep.bound());
    };
    let (Some(net_error), Some(profile_coordinate)) = (
        normal.fitted_net_bound,
        wall_profile_coordinate(sweep, trim),
    ) else {
        return Ok(sweep.bound());
    };
    let (origin, rate, _) = sweep.definition_map();
    let w = Ivl::from(origin[0]) + Ivl::from(rate[0]) * Ivl::from(profile_coordinate);
    let Some(local) =
        normal
            .exact
            .profile_error_at(normal.source.parameters, sweep.profile(), w)?
    else {
        return Ok(sweep.bound());
    };
    Ok(sweep
        .bound()
        .min((Ivl::from(net_error) + Ivl::from(local)).hi))
}

/// Keep the angular ends as STEP parameters of an axis line and put its
/// two knots on the space curve's interval. Its UV endpoints are then exact
/// in either orientation, even when adding a rounded difference to one end
/// would put the other just outside the chart.
pub fn wall_iso_trim(
    swapped: bool,
    profile: f64,
    turn: Extent1d,
    reversed: bool,
    interval: Extent1d,
    matching: Option<&BSplineCurve>,
) -> Result<Curve> {
    use crate::nurbs::b_spline_curve::{BSplineCurveForm, CanonicalData, KnotType};

    let (origin, direction) = if swapped {
        (Point3::new(0.0, profile, 0.0), Vec3::X)
    } else {
        (Point3::new(profile, 0.0, 0.0), Vec3::Y)
    };
    let ends = if reversed {
        [turn.max(), turn.min()]
    } else {
        [turn.min(), turn.max()]
    };
    let points = ends.map(|angle| origin + direction * angle);
    let net = if let Some(curve) = matching {
        let invalid = || {
            SolidError::surface(
                "surface::cylinder_section::wall_iso_trim",
                SurfaceFailure::WallTrimRailKnotsIncompatible,
            )
        };
        let original = curve.gw_nurb().ok_or_else(invalid)?;
        let degree = original.degree();
        let knots = original.knots();
        let length = interval.length();
        if degree == 0 || !length.is_finite() || length <= 0.0 {
            return Err(invalid());
        }
        let (first, last) = (interval.min(), interval.max());
        if knots.get(degree) != Some(&first) || knots.get(original.n() + 1) != Some(&last) {
            return Err(invalid());
        }
        // A B-spline represents an affine function with its values at the
        // Greville abscissae as controls. Keep the 3D rail's degree, knots and
        // parameter direction. Set the two endpoints directly.
        let mut shape = original.clone();
        let end = original.n();
        let width = f64::from(u32::try_from(degree).map_err(|_| invalid())?);
        for (i, control) in shape.cpts_mut().iter_mut().enumerate() {
            let point = if i == 0 {
                points[0]
            } else if i == end {
                points[1]
            } else {
                let support = knots.get(i + 1..=i + degree).ok_or_else(invalid)?;
                let fraction = support.iter().map(|t| (*t - first) / length).sum::<f64>() / width;
                if !(0.0..=1.0).contains(&fraction) {
                    return Err(invalid());
                }
                (1.0 - fraction) * points[0] + fraction * points[1]
            };
            *control = CPoint::new(point.x, point.y, NOZ, NOW);
        }
        BSplineCurve::from_nurb(shape, 2, true)
    } else {
        BSplineCurve::create_canonical(&CanonicalData {
            dim: 2,
            degree: 1,
            control_points: &points,
            form: BSplineCurveForm::PolylineForm,
            knot_multiplicities: &[2, 2],
            knots: &[interval.min(), interval.max()],
            knot_type: KnotType::Unspecified,
            weights: None,
            trim: None,
        })?
    };
    Ok(Curve::from(Line::bounded(
        origin,
        direction,
        &turn,
        &BoundedLineOptions {
            dim: 2,
            nurb: Some(&net),
            inside_out: reversed,
            ..Default::default()
        },
    )))
}

pub type CubicRailBound = fn(&Kernel, &Cone, &BSplineCurve) -> Result<Option<f64>>;

#[derive(Clone, Copy)]
pub struct SectionOptions {
    pub wall_first: bool,
    /// Certifies a cubic rail against the cylinder when the caller can provide that proof.
    pub cubic_rail_bound: Option<CubicRailBound>,
}

/// Compare the represented rail with the screw image of the unique crossing
/// of the true normal-offset section. The two images use the same turn chart.
pub fn exact_section_rail_error(
    k: &Kernel,
    sweep: &ProceduralSweep,
    radius: f64,
    [w0, w1]: [f64; 2],
    fitted: f64,
) -> Result<Option<f64>> {
    let (Some(source), Some(motion)) = (sweep.normal_offset_source(), sweep.screw()) else {
        return Ok(None);
    };
    let [p0, p1] = source.points;
    let arm = p0 - motion.origin();
    let axis = motion.axis();
    let radial = arm - axis * arm.dot(axis);
    let length = radial.length();
    if !(length.is_finite() && length > 0.0) {
        return Ok(None);
    }
    let radial = radial / length;
    let component = |v: Point3, direction: Vec3| {
        Ivl::from(v.x) * Ivl::from(direction.x)
            + Ivl::from(v.y) * Ivl::from(direction.y)
            + Ivl::from(v.z) * Ivl::from(direction.z)
    };
    let flank = Flank {
        section: source.section(motion)?,
        radius: Affine {
            origin: component(p0, radial) - component(motion.origin(), radial),
            rate: component(p1, radial) - component(p0, radial),
        },
        distance: Affine {
            origin: Ivl::from(source.distance),
            rate: Ivl::from(0.0),
        },
        radial,
        cancel: k.cancel_token().cloned(),
    };
    let [lo, hi] = source.parameters;
    let domain = (Ivl::new(w0, w1) - Ivl::from(lo)) / (Ivl::from(hi) - Ivl::from(lo));
    let radius = Affine {
        origin: Ivl::from(radius),
        rate: Ivl::from(0.0),
    };
    let root = flank.inverse(domain, radius, Ivl::from(0.0))?;
    let [x, y, z] = flank.section.point_enclosure(root.parameter())?;
    let net = sweep.profile().evaluate_point(fitted)?;
    let [dx, dy, dz] = [
        x - Ivl::from(net.x),
        y - Ivl::from(net.y),
        z - Ivl::from(net.z),
    ]
    .map(|v| Ivl::from(v.mag()));
    // The seed point difference is invariant under the screw's rotation and
    // common axial translation. It already includes the fitted profile's error
    // at this section. The separate net bound covers the lift and evaluation
    // error without also covering the fit of the entire profile.
    let net_bound = sweep
        .normal
        .as_ref()
        .and_then(|normal| normal.fitted_net_bound)
        .unwrap_or_else(|| sweep.bound());
    let gap = (dx * dx + dy * dy + dz * dz).sqrt() + Ivl::from(net_bound);
    Ok(gap.is_finite().then_some(gap.hi))
}

/// Certifies directly on `net`'s control grid (without trusting the stored profile between knots)
/// that `net` is a degree-1 (profile) by degree-2 (turn) rational quadratic screw net whose rows
/// share uniform arc weights per span and sweep rigidly by `sweep.turn_at` about `(origin, axis)`,
/// and that every active span of the net's own radial polyline over `[p_lo, p_hi]` stays strictly
/// away from `radius` by a margin covering `tolerance`, axis offset/tilt, arc slack and rounding.
#[allow(clippy::too_many_arguments)]
pub fn net_strictly_off_cylinder(
    k: &Kernel,
    net: &BSplineSurface,
    sweep: &ProceduralSweep,
    origin: Point3,
    axis: Vec3,
    radius: f64,
    p_bounds: (f64, f64),
    err_terms: (f64, f64, f64, f64, f64),
) -> Result<bool> {
    use crate::math::det;
    use crate::nurbs::math::{CPoint, NOW, NOZ};

    let (p_lo, p_hi) = p_bounds;
    let (tol, off_len, tilt, origin_shift, h_abs) = err_terms;
    if !(p_lo < p_hi
        && [radius, tol, off_len, tilt, origin_shift, h_abs]
            .into_iter()
            .all(f64::is_finite))
    {
        return Ok(false);
    }
    let Some(nurb) = net.gw_nurb() else {
        return Ok(false);
    };
    let (a_map, b_map, swapped) = sweep.definition_map();
    let (p_deg, q_deg, n_prof, n_turn, prof_knots, turn_knots) = if swapped {
        (
            nurb.q(),
            nurb.p(),
            nurb.m(),
            nurb.n(),
            nurb.v_knots(),
            nurb.u_knots(),
        )
    } else {
        (
            nurb.p(),
            nurb.q(),
            nurb.n(),
            nurb.m(),
            nurb.u_knots(),
            nurb.v_knots(),
        )
    };
    let (n_prof_pts, n_turn_pts) = (n_prof + 1, n_turn + 1);
    if p_deg != 1
        || q_deg != 2
        || n_prof_pts < 2
        || n_turn_pts < 3
        || n_turn_pts % 2 == 0
        || turn_knots.len() != n_turn_pts + 3
        || prof_knots.len() != n_prof_pts + 2
        || turn_knots.first() != turn_knots.get(2)
        || turn_knots.get(n_turn_pts) != turn_knots.get(n_turn_pts + 2)
        || prof_knots.first() != prof_knots.get(1)
        || prof_knots.get(n_prof_pts) != prof_knots.get(n_prof_pts + 1)
    {
        return Ok(false);
    }
    let n_spans = (n_turn_pts - 1) / 2;
    if (1..n_spans).any(|s| turn_knots.get(2 * s + 1) != turn_knots.get(2 * s + 2)) {
        return Ok(false);
    }

    let get = |i: usize, j: usize| -> Result<Option<(Point3, f64)>> {
        let cp: CPoint = if swapped {
            nurb.cpt(j, i)?
        } else {
            nurb.cpt(i, j)?
        };
        if cp.z == NOZ {
            return Ok(None);
        }
        Ok(if cp.w == NOW {
            Some((Point3::new(cp.x, cp.y, cp.z), 1.0))
        } else if cp.w > 0.0 && cp.w.is_finite() {
            Some((Point3::new(cp.x / cp.w, cp.y / cp.w, cp.z / cp.w), cp.w))
        } else {
            None
        })
    };
    let radial = |pt: Point3| -> Vec3 {
        let q = pt - origin;
        q - axis * q.dot(axis)
    };
    let safe_len = |v: Vec3| -> f64 {
        let s = v.x.abs().max(v.y.abs()).max(v.z.abs());
        if s == 0.0 || !s.is_finite() {
            s
        } else {
            s * (v * (1.0 / s)).length()
        }
    };

    let Some(&k_start) = turn_knots.get(2) else {
        return Ok(false);
    };
    let th0 = sweep.turn_at(a_map[1] + b_map[1] * k_start).0;
    let mut base_radials = Vec::new();
    for i in 0..n_prof_pts {
        let Some((p0, _)) = get(i, 0)? else {
            return Ok(false);
        };
        let r0 = radial(p0);
        if !safe_len(r0).is_finite() {
            return Ok(false);
        }
        base_radials.push(r0);
    }

    // 1. Check active spans of the net's own piecewise-linear radial polyline over `[p_lo, p_hi]`.
    let mut active_span = false;
    for (i, pair) in base_radials.windows(2).enumerate() {
        k.check_cancelled("cylinder_section")?;
        let [ra, rb] = *pair else { continue };
        let (Some(&k0), Some(&k1)) = (prof_knots.get(i + 1), prof_knots.get(i + 2)) else {
            return Ok(false);
        };
        if !(k1 > k0) || k1 < p_lo || k0 > p_hi {
            continue;
        }
        let s_lo = ((p_lo.max(k0) - k0) / (k1 - k0)).clamp(0.0, 1.0);
        let s_hi = ((p_hi.min(k1) - k0) / (k1 - k0)).clamp(0.0, 1.0);
        if !(s_lo < s_hi) {
            continue;
        }
        active_span = true;
        let d = rb - ra;
        let (r_a, r_b) = (safe_len(ra + d * s_lo), safe_len(ra + d * s_hi));
        let (mut r_min, r_max) = (r_a.min(r_b), r_a.max(r_b));
        let scale = r_max.max(safe_len(d));
        if !scale.is_finite() {
            return Ok(false);
        }
        if scale > 0.0 {
            let (a_s, d_s) = (ra * (1.0 / scale), d * (1.0 / scale));
            let dd = d_s.dot(d_s);
            if dd > 0.0 {
                let sf = -a_s.dot(d_s) / dd;
                if sf > s_lo && sf < s_hi {
                    r_min = r_min.min(safe_len(ra + d * sf));
                }
            }
        }
        let margin = tol
            + off_len
            + tilt * (r_max + origin_shift + h_abs)
            + 2.0 * ARC_SLACK * r_max.max(1.0)
            + 128.0 * f64::EPSILON * (r_max + radius + h_abs + 1.0);
        if !(margin.is_finite() && (r_max < radius - margin || r_min > radius + margin)) {
            return Ok(false);
        }
    }
    if !active_span {
        return Ok(false);
    }

    // 2. Certify every turn span rotates every profile row rigidly with uniform row weights.
    let rot = |v: Vec3, sin: f64, cos: f64| v * cos + axis.cross(v) * sin;
    for s in 0..n_spans {
        k.check_cancelled("cylinder_section")?;
        let (Some(&ka), Some(&kb)) = (turn_knots.get(2 * s + 2), turn_knots.get(2 * s + 3)) else {
            return Ok(false);
        };
        let th_a = sweep.turn_at(a_map[1] + b_map[1] * ka).0;
        let th_b = sweep.turn_at(a_map[1] + b_map[1] * kb).0;
        let h = 0.5 * (th_b - th_a);
        let cos_h = det::cos(h);
        if !(h.abs() > 0.0 && h.abs() <= super::MAX_HALF_ANGLE && cos_h > 0.0) {
            return Ok(false);
        }
        let (da, db, inv_cos_h) = (th_a - th0, th_b - th0, 1.0 / cos_h);
        let ((sa, ca), (sb, cb), (sm, cm)) = (
            det::sin_cos(da),
            det::sin_cos(db),
            det::sin_cos(0.5 * (da + db)),
        );
        let mut ref_w0: Option<f64> = None;
        for (i, &r0) in base_radials.iter().enumerate() {
            let (Some((p0, w0)), Some((p1, w1)), Some((p2, w2))) =
                (get(i, 2 * s)?, get(i, 2 * s + 1)?, get(i, 2 * s + 2)?)
            else {
                return Ok(false);
            };
            if !(w0 > 0.0 && w1 > 0.0 && w2 > 0.0) {
                return Ok(false);
            }
            let w_base = *ref_w0.get_or_insert(w0);
            let slack = ARC_SLACK * safe_len(r0).max(1.0);
            let geom_ok = safe_len(radial(p0) - rot(r0, sa, ca)) <= slack
                && safe_len(radial(p1) - rot(r0, sm, cm) * inv_cos_h) <= slack
                && safe_len(radial(p2) - rot(r0, sb, cb)) <= slack;
            let weights_ok = (w0 - w_base).abs() <= ARC_SLACK * w_base
                && (w1 / (w0 * cos_h) - 1.0).abs() <= ARC_SLACK
                && (w2 / w0 - 1.0).abs() <= ARC_SLACK;
            if !(geom_ok && weights_ok) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}
