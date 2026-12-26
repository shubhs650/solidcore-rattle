// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::implicit` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::implicit::*;
pub(crate) use ::solidcore_geometry3::surface::implicit::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent2d::Extent2d;
use crate::kernel::{CancelToken, Kernel};
use crate::math::det;
use crate::math::{Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::Torus;

/// A support's analytic kind and parameters, beside its NURBS form (#2388): what a
/// record keeps of a plane, cylinder, cone, sphere or torus support.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AnalyticSupport {
    /// A plane `O + u su X + v sv Y` over its domain.
    Plane {
        /// Its placement.
        placement: Axis2Placement,
        /// `(su, sv)`.
        uv_scale: Vec2,
        /// The domain.
        domain: Extent2d,
    },
    /// A cylinder about the placement's z axis.
    Cylinder {
        /// Its placement.
        placement: Axis2Placement,
        /// The radius.
        radius: f64,
    },
    /// A cone about the placement's z axis.
    Cone {
        /// Its placement.
        placement: Axis2Placement,
        /// The radius at the origin.
        base_radius: f64,
        /// The semi-angle, degrees.
        semi_angle_deg: f64,
    },
    /// A sphere about the placement's origin.
    Sphere {
        /// Its placement.
        placement: Axis2Placement,
        /// The radius.
        radius: f64,
    },
    /// A torus about the placement's z axis.
    Torus {
        /// Its placement.
        placement: Axis2Placement,
        /// The major radius.
        major_radius: f64,
        /// The minor radius.
        minor_radius: f64,
    },
}

impl AnalyticSupport {
    /// The analytic kind of a surface, if it is a plane, cylinder, cone, sphere or torus.
    #[must_use]
    pub fn of(s: &Surface) -> Option<Self> {
        Some(match s.kind() {
            SurfaceKind::Plane(p) => Self::Plane {
                placement: *p.position(),
                uv_scale: p.uv_scale(),
                domain: p.step_uv_domain(),
            },
            SurfaceKind::Cone(c) if c.cylinder => Self::Cylinder {
                placement: c.rev.position,
                radius: c.base_radius,
            },
            SurfaceKind::Cone(c) => Self::Cone {
                placement: c.rev.position,
                base_radius: c.base_radius,
                semi_angle_deg: c.semi_angle_deg,
            },
            SurfaceKind::Sphere(sp) => Self::Sphere {
                placement: sp.base.position,
                radius: sp.radius,
            },
            SurfaceKind::Torus(t) => Self::Torus {
                placement: t.base.position,
                major_radius: t.major_radius,
                minor_radius: t.minor_radius,
            },
            _ => return None,
        })
    }

    /// Its implicit equation's data.
    #[must_use]
    pub fn implicit(&self) -> Implicit {
        let axis = |p: &Axis2Placement| p.x_axis().cross(p.y_axis());
        match self {
            Self::Plane { placement, .. } => Implicit::Plane {
                origin: placement.origin(),
                normal: axis(placement),
            },
            Self::Cylinder { placement, radius } => Implicit::Cone {
                origin: placement.origin(),
                axis: axis(placement),
                radius: *radius,
                tan_angle: 0.0,
            },
            Self::Cone {
                placement,
                base_radius,
                semi_angle_deg,
            } => Implicit::Cone {
                origin: placement.origin(),
                axis: axis(placement),
                radius: *base_radius,
                tan_angle: det::tan(semi_angle_deg * PI / 180.0),
            },
            Self::Sphere { placement, radius } => Implicit::Sphere {
                centre: placement.origin(),
                radius: *radius,
            },
            Self::Torus {
                placement,
                major_radius,
                minor_radius,
            } => Implicit::Torus {
                centre: placement.origin(),
                axis: axis(placement),
                major: *major_radius,
                minor: *minor_radius,
            },
        }
    }

    /// Whether [`Self::build`] and [`Self::place_on`] read this support's parametrisation off its
    /// form about its own axis where the recognised one does not prove it: a cylinder, a cone or
    /// a sphere.
    pub const fn reads_about_axis(&self) -> bool {
        matches!(
            self,
            Self::Cylinder { .. } | Self::Cone { .. } | Self::Sphere { .. }
        )
    }

    /// The placement's axes as stored: unit and square to rounding (8 ulps).
    pub fn placement_is_square(&self) -> bool {
        let p = match self {
            Self::Plane { placement, .. }
            | Self::Cylinder { placement, .. }
            | Self::Cone { placement, .. }
            | Self::Sphere { placement, .. }
            | Self::Torus { placement, .. } => placement,
        };
        axes_are_orthonormal(p.x_axis(), p.y_axis())
    }

    /// This sphere or torus with its frame turned about its own axis so that x points at
    /// `form`'s first meridian ([`Torus::conventions_on`]); `None` for another kind, or where
    /// the form gives no reading.
    pub fn turned_onto(&self, k: &Kernel, form: &BSplineSurface) -> Result<Option<Self>> {
        let (placement, major, minor) = match *self {
            Self::Sphere { placement, radius } => (placement, 0.0, radius),
            Self::Torus {
                placement,
                major_radius,
                minor_radius,
            } => (placement, major_radius, minor_radius),
            _ => return Ok(None),
        };
        let Some(read) = Torus::conventions_on(k, &placement, major, minor, form)? else {
            return Ok(None);
        };
        let mut turned = *self;
        if let Self::Sphere { placement: p, .. } | Self::Torus { placement: p, .. } = &mut turned {
            *p = Axis2Placement::new(placement.origin(), read.x, read.y);
        }
        Ok(Some(turned))
    }
}

/// Whether every span of the cone `c`'s sweep converter is the circular arc of the angle the
/// converter measured for it, as [`exact_form_converter`] needs before it changes only the
/// polar circle's knots: a span the table set-up flags exact, or one whose end weights agree
/// (`are_same`) and whose middle weight over them is the cosine of an angle that is half the
/// measured span to the rounding of the circle's points ([`same_point_angles`]).
///
/// Not upstream. The set-up flags a span exact where the middle weight is the cosine of half
/// the span to `are_same` (`set_up_polar_conversion`), but it measures the span from two of the
/// circle's points, each off by the rounding of its coordinates over the radius: a cylinder of
/// radius 0.1 about 1e4 from the origin, written to STEP and read back, has spans of
/// 90 +- 1.2e-9 degrees under weights of exactly cos 45 degrees, a cosine off by up to 8e-12
/// where `are_same` allows 1.7e-12. Its rebuilt polar knots, arc lengths measured from the
/// same points, then kept a drift of up to 7e-12 that the form's knots do not have, past
/// `Surface::assert_valid` Test #7's tolerance, in 4 of 20 placements. The half span is
/// compared because the weight is the cosine of half the span, and each end of the span is
/// one point to that rounding, so half their difference is within one point's.
///
/// # Errors
///
/// Those of reading the polar circle's control polygon.
pub fn spans_are_arcs(c: &Cone) -> Result<bool> {
    use crate::curve::ellipse::p2::same_point_angles;
    use crate::geom::tol::are_same;
    let polar = &c.rev.polar;
    let exact = &polar.exact_conversion;
    if exact.is_empty() {
        return Ok(false);
    }
    if exact.iter().all(|&e| e) {
        return Ok(true);
    }
    let Some(circle) = c.rev.polar_curve() else {
        return Ok(false);
    };
    let (_, weights) = circle.base.control_polygon()?;
    if polar.angles.len() != exact.len() + 1 || weights.len() != 2 * exact.len() + 1 {
        return Ok(false);
    }
    let scale = circle.position().origin().max_dimension() + circle.radius().abs();
    let span_weights = weights.windows(3).step_by(2);
    let span_angles = polar.angles.windows(2);
    for ((&flagged, w), a) in exact.iter().zip(span_weights).zip(span_angles) {
        if flagged {
            continue;
        }
        let ([w_a, w_b, w_c], [a_0, a_1]) = (w, a) else {
            return Ok(false);
        };
        let cos_half = w_b / w_c;
        if !(are_same(*w_a, *w_c) && cos_half > 0.0 && cos_half <= 1.0) {
            return Ok(false);
        }
        let half_deg = det::acos(cos_half) * 180.0 / PI;
        let measured_half_deg = (a_1 - a_0) / 2.0;
        if !same_point_angles(circle, measured_half_deg, half_deg, scale) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Keep a cylinder or cone's exact canonical polar circle (its control points, weights, frame,
/// angles and exact-conversion flags), updating only its knot vector (the polar circle's NURB,
/// its own polar converter and `c.rev.polar.natural_knots`) to the retained form's clamped
/// double-knot sweep vector when the form has the same span structure with different interior
/// knots (for instance, unequal spacing from `reparam_mult_knots` before draft, #25712, or
/// arc-length rounding drift on a small-radius surface far from the origin, #32347, where the
/// rebuilt polar knots would otherwise drift past `Surface::assert_valid` Test #7's tolerance).
///
/// Because every control point, weight and span angle stays canonical, both a turned support
/// frame (#2588) and a Moebius reparametrisation of a span are still refused by
/// [`evaluates_as`].
///
/// # Errors
///
/// Those of reading the form's sweep knots or constructing the reknotted polar curve.
pub fn exact_form_converter(c: &mut Cone, form: &BSplineSurface, rounding_too: bool) -> Result<bool> {
    use crate::curve::curve::CurveKind;
    use crate::nurbs::b_spline_surface::SurfParamType;
    use crate::nurbs::crv_basic::Curve as NurbCurve;
    if !c.rev.polar.is_polar_conversion_possible() || !spans_are_arcs(c)? {
        return Ok(false);
    }
    let sweep_param = if c.rev.swap_uv {
        SurfParamType::V
    } else {
        SurfParamType::U
    };
    let (knots, mults) = form.knots(sweep_param, None)?;
    // Not upstream (solidcraft#32347 follow-up): unless `rounding_too`, knots that are the
    // canonical ones to `are_same`, the tolerance the polar converter's own check holds them
    // to (`PolarConversion::is_current`), are left canonical. Taking the form's here moved
    // them by a unit in the last place on every cylinder a screw sweep makes (knots of arc
    // length 400 to 2200 apart by 1e-13 to 9e-13), which changed where a later boolean split
    // its proto edges: a box screwed inside a rod a hundred times larger was refused.
    // `proved_with_form_knots` passes `rounding_too` when the canonical knots do not prove the
    // form (#25712), for both readings.
    if knots.len() != c.rev.polar.natural_knots.len()
        || knots == c.rev.polar.natural_knots
        || (!rounding_too
            && knots
                .iter()
                .zip(&c.rev.polar.natural_knots)
                .all(|(&a, &b)| crate::geom::tol::are_same(a, b)))
        || mults.first().copied() != Some(3)
        || mults.last().copied() != Some(3)
        || !mults
            .iter()
            .take(mults.len().saturating_sub(1))
            .skip(1)
            .all(|&m| m == 2)
    {
        return Ok(false);
    }
    let Some(form_nurb) = form.gw_nurb() else {
        return Ok(false);
    };
    let form_full_knots = if c.rev.swap_uv {
        form_nurb.v_knots()
    } else {
        form_nurb.u_knots()
    };
    let Some(CurveKind::Ellipse(circle)) = c
        .rev
        .polar_curve
        .as_mut()
        .map(crate::curve::curve::Curve::kind_mut)
    else {
        return Ok(false);
    };
    let Some(polar_nurb) = circle.base.nurb.as_ref() else {
        return Ok(false);
    };
    if polar_nurb.degree() != 2 || polar_nurb.knots().len() != form_full_knots.len() {
        return Ok(false);
    }
    let reknotted = NurbCurve::new(polar_nurb.cpts().to_vec(), 2, form_full_knots.to_vec())?;
    circle.base.nurb = Some(reknotted);
    if circle.polar.is_polar_conversion_possible()
        && circle.polar.natural_knots.len() == knots.len()
    {
        circle.polar.natural_knots.clone_from(&knots);
    }
    c.rev.polar.natural_knots = knots;
    Ok(true)
}

/// Methods of [`Rounding`] that need more than its own crate has.
pub trait RoundingInGeometry6: Sized {
    fn of(
        surface: &Surface,
        rational: bool,
        p: usize,
        q: usize,
        size: f64,
        net: &[Vec<Vec3>],
    ) -> Result<Option<Self>>;
}

impl RoundingInGeometry6 for Rounding {
    /// The bound's data for `surface` (a cone, sphere, torus or surface of revolution with a
    /// B-spline generator) on its form of degrees `(p, q)`, net `net`; `None` for any other.
    fn of(
        surface: &Surface,
        rational: bool,
        p: usize,
        q: usize,
        size: f64,
        net: &[Vec<Vec3>],
    ) -> Result<Option<Self>> {
        use crate::curve::curve::CurveKind;
        let e_form = eval_bound(rational, p + q, size);
        let circle_centre = |rev: &crate::surface::surf_of_revolution::SurfOfRevolution| match rev
            .gen_curve
            .as_ref()
            .map(crate::curve::curve::Curve::kind)
        {
            Some(CurveKind::Ellipse(e)) => Some(e.position.origin().length()),
            _ => None,
        };
        let (rev, generator) = match surface.kind() {
            SurfaceKind::Torus(t) => {
                let Some(c) = circle_centre(&t.base) else {
                    return Ok(None);
                };
                (
                    &t.base,
                    Generator::Torus {
                        major: t.major_radius,
                        minor: t.minor_radius,
                        c,
                    },
                )
            }
            SurfaceKind::Sphere(sp) => {
                let Some(c) = circle_centre(&sp.base) else {
                    return Ok(None);
                };
                (
                    &sp.base,
                    Generator::Sphere {
                        radius: sp.radius,
                        c,
                    },
                )
            }
            SurfaceKind::Cone(c) => {
                let a = c.semi_angle_deg * PI / 180.0;
                let d = c.rev.anal_uv_domain;
                (
                    &c.rev,
                    Generator::Cone {
                        r0: c.base_radius,
                        t: c.tan_semi_angle(),
                        a,
                        v0: d.v_min(),
                        v1: d.v_max(),
                    },
                )
            }
            SurfaceKind::SurfOfRevolution(rev) => {
                let Some(CurveKind::BSpline(g)) =
                    rev.gen_curve.as_ref().map(crate::curve::curve::Curve::kind)
                else {
                    return Ok(None);
                };
                let pts = g.control_points()?;
                let gsize = pts.iter().fold(0.0_f64, |m, c| {
                    let w = if c.w == NOW { 1.0 } else { c.w };
                    m.max((Vec3::new(c.x, c.y, c.z) * (1.0 / w)).length())
                });
                let rational = pts.iter().any(|c| c.w != NOW);
                (
                    &**rev,
                    Generator::Spline {
                        e_gen: eval_bound(rational, g.degree()?, gsize),
                    },
                )
            }
            _ => return Ok(None),
        };
        let Some(pc) = rev.polar_curve() else {
            return Ok(None);
        };
        let e_polar = {
            let pts = pc.base().control_points()?;
            let psize = pts.iter().fold(0.0_f64, |m, c| {
                let w = if c.w == NOW { 1.0 } else { c.w };
                m.max((Vec3::new(c.x, c.y, c.z) * (1.0 / w)).length())
            });
            eval_bound(pts.iter().any(|c| c.w != NOW), pc.base().degree()?, psize)
        };
        let origin = rev.position.origin();
        let reach = net
            .iter()
            .flatten()
            .fold(0.0_f64, |m, x| m.max((*x - origin).length()));
        Ok(Some(Self {
            e_form,
            origin,
            reach,
            generator,
            polar: (
                pc.position.origin(),
                pc.position.x_axis(),
                pc.position.y_axis(),
                pc.radius_x,
                e_polar,
            ),
        }))
    }
}

impl AnalyticSupport {

    /// A torus's circles from its quadratic boundary control triangles, rather than a fit
    /// through evaluated points. The sweep circle fixes the axis; the meridian circle
    /// fixes the tube centre and radius together (The NURBS Book, sections 7.3 and 7.5).
    pub fn torus_from_net(placement: Axis2Placement, net: &[Vec<Vec3>]) -> Option<Self> {
        let at = |i: usize, j: usize| net.get(i).and_then(|r| r.get(j)).copied();
        let circle = control_circle;
        let boundary = |along_u: bool, fixed: usize| {
            if along_u {
                circle(at(0, fixed)?, at(1, fixed)?, at(2, fixed)?)
            } else {
                circle(at(fixed, 0)?, at(fixed, 1)?, at(fixed, 2)?)
            }
        };
        // Either boundary sweep can collapse on the axis. Use the boundary with
        // the larger control triangle to recover each direction's plane robustly.
        let strongest = |along_u| {
            [0, 2]
                .into_iter()
                .filter_map(|fixed| boundary(along_u, fixed))
                .max_by(|a, b| a.3.total_cmp(&b.3))
        };
        let a = strongest(true)?;
        let b = strongest(false)?;
        let sweep_along_u = a.2.dot(placement.z_axis()).abs() >= b.2.dot(placement.z_axis()).abs();
        let sweep = if sweep_along_u { a } else { b };
        // Keep the meridian at the start of the sweep: its centre defines the
        // support's radial direction, including when its first point is on-axis.
        let tube = boundary(!sweep_along_u, 0)?;
        let mut axis = sweep.2;
        if axis.dot(placement.z_axis()) < 0.0 {
            axis = -axis;
        }
        let origin = sweep.0 + axis * (tube.0 - sweep.0).dot(axis);
        let radial = tube.0 - origin;
        let major_radius = radial.length();
        let x = radial.unitize().ok()?;
        Some(Self::Torus {
            placement: Axis2Placement::from_stored(origin, x, axis.cross(x)),
            major_radius,
            minor_radius: tube.1,
        })
    }

    /// A cylinder's or cone's numbers read straight off its NURBS form's control structure
    /// (#15010): the form's circles are its rows across the generator, each a rational arc
    /// whose chord and middle weight recover its centre and radius together (The NURBS Book,
    /// §7.3 and §7.5: the weight is the cosine of the half sweep). A cylinder
    /// keeps that pair from the first row; averaging independently recovered radii breaks
    /// their correlated rounding on shallow arcs. The axis is a cylinder's columns' direction
    /// (its generators) through the first row's centre, or a cone's circular-row normal. The
    /// origin is the point of the axis nearest the recogniser's, the x axis the recogniser's
    /// made square to it, and the cone's angle the radii's change along it. No fitting and
    /// no long chains: the numbers are the stored control points' to their rounding. The
    /// recognisers' chained computations tilt the axis by about 1e-13 (an ulp of the origin's
    /// size), which a form
    /// far from the world origin turns into a parametrisation `build` refuses. The
    /// recogniser's frame turn, sweep, generator direction and swap are kept: they are
    /// conventions, not numbers. A row collapsed to one point (a cone's apex) is the axis's
    /// point of radius 0. `None` where the form gives no such rows (fewer than two circles,
    /// or a degenerate tangent and chord).
    pub fn revolved_from_rows(
        recognised: Self,
        cylinder: bool,
        net: &[Vec<Vec3>],
        form: &BSplineSurface,
    ) -> Option<Self> {
        let (placement_r, semi_r) = match recognised {
            Self::Cylinder { placement, .. } => (placement, 0.0),
            Self::Cone {
                placement,
                semi_angle_deg,
                ..
            } => (placement, semi_angle_deg),
            _ => return None,
        };
        let axis_r = placement_r.z_axis();
        let (nu, nv) = (net.len(), net.first().map_or(0, Vec::len));
        let at = |i: usize, j: usize| net.get(i).and_then(|r| r.get(j)).copied();
        // the circles run along the direction whose rows stay square to the axis
        let spread = |along_v: bool| {
            let (rows, len) = if along_v { (nu, nv) } else { (nv, nu) };
            let mut worst = 0.0_f64;
            for r in 0..rows {
                let first = if along_v { at(r, 0) } else { at(0, r) };
                for c in 0..len {
                    let p = if along_v { at(r, c) } else { at(c, r) };
                    if let (Some(p), Some(f)) = (p, first) {
                        worst = worst.max((p - f).dot(axis_r).abs());
                    }
                }
            }
            worst
        };
        let along_v = spread(true) <= spread(false);
        let (rows, len) = if along_v { (nu, nv) } else { (nv, nu) };
        // Each row's circle from its first rational quadratic arc, control points p0, p1,
        // p2 (The NURBS Book, sections 7.3 and 7.5). The angle α between the tangent leg
        // and the chord is the half sweep. A wide span recovers the centre from that leg,
        // which is exact for a circle of an exactly representable radius (a line at radius
        // 5 revolved about the axis). A short span's leg is nearly parallel to the chord,
        // and the centre built from the leg sits off the axis: 6.8×10⁻¹³ mm on the 12° rib,
        // 1.06 times the rounding `build` allows. There the middle weight w1/√(w0 w2) is
        // cos α, the radius is the chord over 2 sin α, and the centre lies r |cos α| from
        // the chord's midpoint. That puts the 12° rib 2.7×10⁻¹⁴ mm off.
        let degree = form.degree(if along_v {
            crate::nurbs::b_spline_surface::SurfParamType::V
        } else {
            crate::nurbs::b_spline_surface::SurfParamType::U
        });
        if degree != 2 || len < 3 {
            return None;
        }
        let (_, nv_cp, cps) = form.control_points().ok()?;
        let circle = |r: usize| -> Option<(Vec3, f64, Vec3)> {
            let point = |c: usize| if along_v { at(r, c) } else { at(c, r) };
            let (p0, p1, p2) = (point(0)?, point(1)?, point(2)?);
            // a row collapsed to one point is a cone's apex: a point of the axis, of radius
            // 0. Its control points are one stored point, apart only by the rounding of
            // dividing each homogeneous point by its weight (`euclidean_net`: within
            // `gamma_4` of its size)
            let size = (0..len)
                .filter_map(point)
                .fold(0.0_f64, |a, q| a.max(q.length()));
            let collapsed = (0..len)
                .filter_map(point)
                .all(|q| (q - p0).length() <= gamma(4) * size);
            if collapsed {
                return Some((p0, 0.0, Vec3::ZERO));
            }
            let leg = p1 - p0;
            let chord = p2 - p0;
            let normal = leg.cross(chord);
            let unit = |v: Vec3| {
                let length = v.length();
                (length > 0.0 && length.is_finite()).then(|| v * (1.0 / length))
            };
            let tangent = unit(leg)?;
            let across = unit(chord)?;
            // sin α. At about 15° and above the leg is a stable reading of the circle.
            // Below that the chord and the weight are.
            let sine = tangent.cross(across).length();
            let (centre, radius) = if sine >= 0.25 {
                let inward = unit(normal)?.cross(tangent);
                let radius = leg.length() * tangent.dot(across) / sine;
                (p0 + inward * radius, radius)
            } else {
                let plane = unit(normal)?;
                let at_cp = |c: usize| {
                    let (i, j) = if along_v { (r, c) } else { (c, r) };
                    let index = i.checked_mul(nv_cp)?.checked_add(j)?;
                    cps.get(index)
                };
                let weight_of = |c: &crate::nurbs::math::CPoint| if c.w == NOW { 1.0 } else { c.w };
                let (w0, w1, w2) = (
                    weight_of(at_cp(0)?),
                    weight_of(at_cp(1)?),
                    weight_of(at_cp(2)?),
                );
                // The end weights share a sign and the middle one is not zero. cos α is
                // w1/√(w0 w2), negative for a span past 180° and for a row whose weights
                // are all negated. Both are the same circle. The control triangle's normal
                // turns over with that row, and the centre offset uses |cos α|.
                if !(w0 * w2 > 0.0 && w1.is_finite() && w1 != 0.0) {
                    return None;
                }
                let cos_half = w1 / (w0 * w2).sqrt();
                let sin_half = ((1.0 - cos_half) * (1.0 + cos_half)).sqrt();
                if !(sin_half.is_finite() && sin_half > 0.0) {
                    return None;
                }
                let radius = chord.length() / (2.0 * sin_half);
                let centre = p0 + chord * 0.5 + plane.cross(across) * (radius * cos_half.abs());
                (centre, radius)
            };
            (centre.x.is_finite() && centre.y.is_finite() && centre.z.is_finite() && radius > 0.0)
                .then_some((centre, radius, normal))
        };
        let circles: Vec<(Vec3, f64, Vec3)> = (0..rows).filter_map(circle).collect();
        if circles.len() < 2 {
            return None;
        }
        let (&(c0, r0, _), &(c1, r1, _)) = (circles.first()?, circles.last()?);
        let along = c1 - c0;
        // a cylinder's axis runs along its generators, which are the form's columns: each
        // column's first and last control points differ by the stored extrusion, exactly for
        // an extruded circle. Deriving an axis from the circle centres can amplify their
        // rounding: on a 20 mm arc of radius 77.6 mm the old centres' line tilted by
        // 1.3e-14, which `build` refused. A cone's
        // axis is normal to its circular rows. Use the largest control-polygon normal
        // to avoid amplifying the centres' rounding by the rows' short separation.
        let axis_vector = if cylinder {
            let point = |r: usize, c: usize| if along_v { at(r, c) } else { at(c, r) };
            let last = rows.checked_sub(1)?;
            (0..len).try_fold(Vec3::new(0.0, 0.0, 0.0), |g, c| {
                Some(g + (point(last, c)? - point(0, c)?))
            })?
        } else {
            circles
                .iter()
                .map(|&(_, _, normal)| normal)
                .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))?
        };
        let length = axis_vector.length();
        if length.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
            return None;
        }
        let mut axis = axis_vector * (1.0 / length);
        if axis.dot(axis_r) < 0.0 {
            axis *= -1.0;
        }
        let origin = c0 + axis * (placement_r.origin() - c0).dot(axis);
        let xr = placement_r.x_axis();
        let x = xr - axis * xr.dot(axis);
        let x = x * (1.0 / x.length());
        let y = axis.cross(x);
        let placement = Axis2Placement::from_stored(origin, x, y);
        let finite = [origin, x, y]
            .iter()
            .all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite());
        if !finite {
            return None;
        }
        if cylinder {
            // Keep the first row's centre and radius together. On a shallow arc their
            // rounding is correlated: averaging radii from other rows while retaining c0
            // moves the cylinder off its own endpoints, even with joint circle recovery.
            return Some(Self::Cylinder {
                placement,
                radius: r0,
            });
        }
        // the radius changes by tan(angle) per unit along the axis
        let tan = (r1 - r0) / along.dot(axis);
        let semi_angle_deg = det::atan(tan).to_degrees();
        if semi_r != 0.0 && (semi_angle_deg > 0.0) != (semi_r > 0.0) {
            return None;
        }
        let base_radius = r0 + tan * (origin - c0).dot(axis);
        Some(Self::Cone {
            placement,
            base_radius,
            semi_angle_deg,
        })
    }

    /// Its kind, without its parameters.
    #[must_use]
    pub const fn kind(&self) -> SupportKind {
        match self {
            Self::Plane { .. } => SupportKind::Plane,
            Self::Cylinder { .. } => SupportKind::Cylinder,
            Self::Cone { .. } => SupportKind::Cone,
            Self::Sphere { .. } => SupportKind::Sphere,
            Self::Torus { .. } => SupportKind::Torus,
        }
    }
}
