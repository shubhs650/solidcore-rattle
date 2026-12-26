// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::cone::p1::*;

use crate::curve::curve::p2::{CIRCLE_TYPE, LINE_TYPE};
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions};
use crate::curve::line::{BoundedLineOptions, Line};
use crate::error::{
    ignore_status, ignored, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::next_up;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{approx_tol3d, are_same, are_same_to_tol, is_zero};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    max3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, INFINITE_PARAMETER, PI, UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, IsoCurveOptions, LocationType, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::surf_of_revolution::{RevolutionIsoCurve, SurfOfRevolution};
use crate::surface::surface::p2::{scale_step_angular_derivatives, CONE_TYPE, CYLINDER_TYPE};
use crate::topology::database_io::{DatabaseReader, FileType};

use crate::error::surface::SurfaceFailure;

/// A cone (`SmCone`) or cylinder (`SmCylinder`): the surface of revolution of a line
/// at the semi-angle to the axis, `S(u, v) = O + R(v) (cos u X + sin u Y) + v Z` with
/// `R(v) = base_radius + tan(semi_angle) v`, `u` in degrees and `v` the height along
/// the axis from the origin.
#[derive(Debug, Clone)]
pub struct Cone {
    /// The `SmSurfOfRevolution` base object.
    pub rev: SurfOfRevolution,
    /// `m_dBaseRadius`: the radius at the origin.
    pub base_radius: f64,
    /// `m_dSemiAngleDeg`: the angle from the axis to the surface, in degrees
    /// (negative when the radius shrinks along the axis).
    pub semi_angle_deg: f64,
    /// `m_bInsideOut`: the NURB's linear direction runs from the top to the bottom.
    pub inside_out: bool,
    /// The object is an `SmCylinder`.
    pub cylinder: bool,
}

/// The affine height map, shared by trimming and the generator check before a shrink.
pub fn cone_height_from_nurbs(rev: &SurfOfRevolution, inside_out: bool, height: f64) -> Result<f64> {
    let step_ivl = rev.anal_uv_domain.v_interval();
    let nurb_domain = rev.base.natural_uv_domain();
    let nurb_ivl = if rev.swap_uv {
        nurb_domain.u_interval()
    } else {
        nurb_domain.v_interval()
    };
    // WR-713: see `unbounded_maps_linearly`.
    let step_height = if rev.is_bounded()?
        || unbounded_maps_linearly(inside_out, &step_ivl, &nurb_ivl)
    {
        if inside_out {
            step_ivl.min() + ((height - nurb_ivl.max()) / -nurb_ivl.length() * step_ivl.length())
        } else {
            step_ivl.min() + ((height - nurb_ivl.min()) / nurb_ivl.length() * step_ivl.length())
        }
    } else if inside_out {
        -height
    } else {
        height
    };
    Ok(step_height)
}

impl Cone {
    /// `SmCone_TYPE` (`SURF_BASE_TYPE + 12`).
    pub const TYPE: i64 = CONE_TYPE;
    /// `SmCylinder_TYPE` (`SURF_BASE_TYPE + 13`).
    pub const CYLINDER_TYPE: i64 = CYLINDER_TYPE;

    // ---- construction ---------------------------------------------------------------

    /// The empty cone (or cylinder) `ReadFromDB` fills (`SmCone()`, `SmCylinder()`):
    /// the empty surface of revolution, undefined radius and semi-angle.
    #[must_use]
    pub fn empty(cylinder: bool) -> Self {
        Self {
            rev: SurfOfRevolution::empty(),
            base_radius: UNDEF_DOUBLE,
            semi_angle_deg: UNDEF_DOUBLE,
            inside_out: false,
            cylinder,
        }
    }

    /// The canonical placement of `origin` and the axes taken as directions: their own
    /// when `SetCanonical` makes a frame of them, else theirs scaled by their largest
    /// coordinate (a tiny axis such as `(0, -1e-300, 0)` is a direction its unit length
    /// underflows, a huge one such as `(0, -1e300, 1)` one its length overflows);
    /// `None` when a direction is zero or not finite (the inputs define no frame; a `Y`
    /// parallel to `X` takes `SetCanonical`'s perpendicular).
    ///
    /// (WR-713: upstream's `SetCanonical` status is ignored, so axes it refuses left a
    /// placement that is no frame (a zero axis becomes `Z`, a tiny one stays tiny) and a
    /// cone whose STEP form, generator and NURB disagree.)
    pub fn canonical_frame(origin: Point3, x_axis: Vec3, y_axis: Vec3) -> Option<Axis2Placement> {
        // `SetCanonical` can succeed without a frame: an axis whose squared length
        // overflows (a coordinate of 1e300) unitizes to zero
        let unit = |a: Vec3| {
            a.x.is_finite()
                && a.y.is_finite()
                && a.z.is_finite()
                && (a.dot(a) - 1.0).abs() <= EFF_ZERO
        };
        let framed = |f: &Axis2Placement| {
            unit(f.x_axis()) && unit(f.y_axis()) && f.x_axis().dot(f.y_axis()).abs() <= EFF_ZERO
        };
        let mut frame = Axis2Placement::IDENTITY;
        if frame.set_canonical(origin, x_axis, y_axis).is_ok() && framed(&frame) {
            return Some(frame);
        }
        let dir = |a: Vec3| {
            let m = a.x.abs().max(a.y.abs()).max(a.z.abs());
            (m > 0.0 && m.is_finite()).then(|| a * (1.0 / m))
        };
        let (x, y) = (dir(x_axis)?, dir(y_axis)?);
        let mut frame = Axis2Placement::IDENTITY;
        frame.set_canonical(origin, x, y).ok()?;
        framed(&frame).then_some(frame)
    }

    /// The `SmSurfOfRevolution(NULL, origin, x, y, domain, swap_uv)` base object.
    pub fn rev_base(
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        domain: Extent2d,
        swap_uv: bool,
    ) -> SurfOfRevolution {
        let mut rev = SurfOfRevolution::empty();
        rev.planar_generator = true;
        rev.position = Self::canonical_frame(origin, x_axis, y_axis)
            .unwrap_or_else(|| Axis2Placement::new(origin, x_axis, y_axis));
        rev.anal_uv_domain = domain;
        rev.swap_uv = swap_uv;

        // set form factor
        rev.base
            .set_b_spline_surface_form(BSplineSurfaceForm::SurfOfRevolution);
        rev
    }

    /// The bounded cone from the bottom circle of radius `bot_radius` at `origin` to
    /// the top circle of radius `top_radius` at `height` along `X x Y`, over the angles
    /// `[start_angle, end_angle]` (constructor `SmCone(Origin, XAxis, YAxis, BotRadius,
    /// TopRadius, StartAngle, EndAngle, Height, bSwapUV, bInsideOut,
    /// bMakeNurbGenCurve)`), without NURB. The semi-angle is
    /// `atan2(top - bot, height)` in degrees (`0` when the radii agree within
    /// `SM_EFF_ZERO`), stepped up by a few ulps where a top radius of zero would
    /// otherwise come out below zero (tangency-labs/solidcore#3689); the generator line
    /// runs from `origin + bot_radius X` over the heights `[0, height]`.
    #[must_use]
    pub fn new_bounded(
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        bot_radius: f64,
        top_radius: f64,
        start_angle: f64,
        end_angle: f64,
        height: f64,
        swap_uv: bool,
        inside_out: bool,
        make_nurb_gen_curve: bool,
    ) -> Self {
        let mut cone = Self {
            rev: Self::rev_base(
                origin,
                x_axis,
                y_axis,
                Extent2d::from_bounds(start_angle, 0.0, end_angle, height),
                swap_uv,
            ),
            base_radius: bot_radius,
            semi_angle_deg: 0.0,
            inside_out,
            cylinder: false,
        };

        // Specify GenCurve type
        cone.rev.make_nurb_gen_curve = make_nurb_gen_curve;

        // modify m_dSemiAngleDeg for nonCylinder shapes
        let radius_diff = top_radius - bot_radius;
        if radius_diff.abs() > EFF_ZERO {
            cone.semi_angle_deg = det::atan2(radius_diff, height) * 180.0 / PI;
            // Not upstream (tangency-labs/solidcore#3689): the radius at the top is
            // `bot + tan(semi-angle) height` (`Self::radius`), the semi-angle kept in
            // degrees, so it carries the angle's rounding times `height / cos^2`. A top on
            // the axis of a nearly flat cone came out below zero (-6.9e-12 for a radius of
            // 100 falling over 0.1), past the cone check's `-EFF_ZERO` (`Bad Cone Radius`).
            // The semi-angle is stepped up to the next doubles, each widening the top,
            // until the radius there is not negative: the nearest representable angle
            // whose cone does not pass its apex. The bottom radius is `bot` exactly, and a
            // top radius above zero has nothing to step for. A few steps cover the
            // rounding of `atan2`, the degrees and `tan`. The stepped angle is kept only
            // where its top radius is the requested one within `EFF_ZERO_SQRT (1 + bot)`,
            // the tolerance within which this module takes two end radii as one
            // (`Cone::rebuild_step_from_nurb_parameters`, WR-385): on a cone so flat that
            // one step of the angle moves the top by more (radius 1e6 falling over 1e-6:
            // one step about 220), no double angle gives the requested top, and the angle
            // is kept as `atan2` gave it, refused as before.
            if top_radius >= 0.0 {
                let rounded = cone.semi_angle_deg;
                for _ in 0..16 {
                    if cone.radius(height) >= 0.0 {
                        break;
                    }
                    cone.semi_angle_deg = next_up(cone.semi_angle_deg);
                }
                let top = cone.radius(height);
                let near = (top - top_radius).abs() <= EFF_ZERO_SQRT * (1.0 + bot_radius.abs());
                if !(top >= 0.0 && near) {
                    cone.semi_angle_deg = rounded;
                }
            }
        }

        // The parameterization of the generator is the height from the origin.
        // (WR-713: in the canonical placement the STEP form evaluates in, when the axes
        // have one; upstream takes the caller's axes as given, so axes that are not
        // orthonormal gave a generator off the cone. Axes with no frame define no cone;
        // this constructor cannot refuse, and keeps upstream's generator for them.)
        let (x_axis, y_axis) = Self::canonical_frame(origin, x_axis, y_axis)
            .map_or((x_axis, y_axis), |f| (f.x_axis(), f.y_axis()));
        let z_axis = x_axis.cross(y_axis).unitize_or_z();
        let line_vec = height * z_axis + (top_radius - bot_radius) * x_axis;
        let length = line_vec.length();
        let line = Line::bounded(
            origin + bot_radius * x_axis,
            line_vec / length,
            &Extent1d::from_min_max(0.0, height),
            &BoundedLineOptions {
                scale: length / height,
                dim: 3,
                nurb: None,
                inside_out,
            },
        );
        cone.rev.gen_curve = Some(Curve::from(line));
        cone
    }

    /// The bounded cylinder (constructor `SmCylinder(Origin, XAxis, YAxis, Radius,
    /// StartAngleDeg, EndAngleDeg, Height, bSwapUV, bInsideOut, bMakeNurbGenCurve)`:
    /// [`Self::new_bounded`] with equal radii).
    #[must_use]
    pub fn new_cylinder_bounded(
        origin: Point3,
        x_axis: Vec3,
        y_axis: Vec3,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        height: f64,
        swap_uv: bool,
        inside_out: bool,
        make_nurb_gen_curve: bool,
    ) -> Self {
        let mut c = Self::new_bounded(
            origin,
            x_axis,
            y_axis,
            radius,
            radius,
            start_angle,
            end_angle,
            height,
            swap_uv,
            inside_out,
            make_nurb_gen_curve,
        );
        c.cylinder = true;
        c
    }

    // ---- access ---------------------------------------------------------------------

    /// The `SmSurfOfRevolution` base object.
    #[must_use]
    pub const fn rev(&self) -> &SurfOfRevolution {
        &self.rev
    }

    /// Enables or disables out-of-bounds evaluation of the surface and of its
    /// generator (`SmSurfOfRevolution::SetOutOfBoundsEnabled`, inherited).
    pub fn set_out_of_bounds_enabled(&mut self, enabled: bool) {
        self.rev.set_out_of_bounds_enabled(enabled);
    }

    /// The object is an `SmCylinder` (not only a cone of semi-angle 0).
    #[must_use]
    pub const fn is_cylinder_class(&self) -> bool {
        self.cylinder
    }

    /// The radius at the origin (`m_dBaseRadius`).
    #[must_use]
    pub const fn base_radius(&self) -> f64 {
        self.base_radius
    }

    /// The semi-angle in degrees (`m_dSemiAngleDeg`).
    #[must_use]
    pub const fn semi_angle_deg(&self) -> f64 {
        self.semi_angle_deg
    }

    /// The NURB's linear direction runs from the top (`GetInsideOut`).
    #[must_use]
    pub const fn inside_out(&self) -> bool {
        self.inside_out
    }

    /// The radius at the height `height` (`GetRadius`).
    #[must_use]
    pub fn radius(&self, height: f64) -> f64 {
        if self.semi_angle_deg == 0.0 {
            return self.base_radius + self.semi_angle_deg * height;
        }
        self.base_radius + det::tan(deg2rad(self.semi_angle_deg)) * height
    }

    /// Not upstream: the tangent of the semi-angle, the radius's slope along the axis as
    /// [`Self::radius`] takes it (the stored angle's, not a difference of two radii).
    #[must_use]
    pub fn tan_semi_angle(&self) -> f64 {
        det::tan(deg2rad(self.semi_angle_deg))
    }

    /// The radius at the bottom of the STEP domain (`GetBotRadius`; `SmCylinder`'s
    /// `GetRadius()`).
    #[must_use]
    pub fn bot_radius(&self) -> f64 {
        self.radius(self.rev.anal_uv_domain.min().y)
    }

    /// The radius at the top of the STEP domain (`GetTopRadius`).
    #[must_use]
    pub fn top_radius(&self) -> f64 {
        self.radius(self.rev.anal_uv_domain.max().y)
    }

    /// The bottom height (`GetBotHeight`).
    #[must_use]
    pub const fn bot_height(&self) -> f64 {
        self.rev.anal_uv_domain.min().y
    }

    /// The top height (`GetTopHeight`).
    #[must_use]
    pub const fn top_height(&self) -> f64 {
        self.rev.anal_uv_domain.max().y
    }

    /// `IsCylinder`: always for an `SmCylinder`; for a cone, a semi-angle below
    /// `SM_EFF_ZERO` in magnitude.
    #[must_use]
    pub fn is_cylinder(&self) -> bool {
        self.cylinder || self.semi_angle_deg.abs() < EFF_ZERO
    }

    /// Not upstream: a lower bound on the distance from `point` to every point of the cone
    /// carried on past its domain both ways along the axis and through the apex (the whole
    /// double cone its STEP evaluation `O + R(v) (cos u X + sin u Y) + v Z` traces for every
    /// `u` and `v`, with `R(v)` the radius [`Self::radius`]), so to every point of any face on
    /// it; `None` where it is not known in closed form (a generator that is not planar, or a
    /// frame that is not orthonormal to `1e-12`).
    ///
    /// For `point` at height `h` along the axis and distance `ρ` from it, and a point of the
    /// cone at height `v` on the meridian at angle `θ` from `point`'s, the squared distance is
    /// `(h - v)² + ρ² + R(v)² - 2 ρ |R(v)| cos θ ≥ (h - v)² + (ρ - |R(v)|)²`: at least the
    /// distance in the meridian half-plane from `(h, ρ)` to the pair of lines `±R(v)`, which
    /// is `|ρ - |R(h)|| cos α` (`α` the semi-angle, `tan α` the radius's slope). Rounding
    /// moves it by a few units in the last place of the coordinates; [`Self::misses_by`]
    /// allows for it.
    #[must_use]
    pub fn distance_lower_bound(&self, point: Point3) -> Option<f64> {
        let (x, y, z) = self.orthonormal_axes()?;
        let d = point - self.rev.position.origin();
        let h = d.dot(z);
        let rho = det::hypot(d.dot(x), d.dot(y));
        let slope = self.tan_semi_angle();
        let bound = (rho - self.radius(h).abs()).abs() / det::sqrt(1.0 + slope * slope);
        bound.is_finite().then_some(bound)
    }

    /// Not upstream: whether `point` lies farther than `tolerance` from every point of the
    /// cone carried on past its domain ([`Self::distance_lower_bound`]), past a margin of
    /// `1e-9` of the coordinates' size for the bound's rounding (far above it, far below any
    /// modelling tolerance). `false` where the bound is not known.
    #[must_use]
    pub fn misses_by(&self, point: Point3, tolerance: f64) -> bool {
        let size = 1.0 + (point - self.rev.position.origin()).length() + self.base_radius.abs();
        self.distance_lower_bound(point)
            .is_some_and(|bound| bound > tolerance + 1.0e-9 * size)
    }

    /// Where the line through `origin` along unit `direction` crosses this cylinder, in closed
    /// form, as distances along it, nearest first: `Some(vec![])` when the line passes farther
    /// than `reach` from the whole cylinder, `Some([s, t])` when it crosses its side at two clearly
    /// apart points. `None` (decide by a solve) for a cone that is not a cylinder or has no
    /// square axes, a line within about 3° of the axis, one passing within `reach` of tangency
    /// (grazing the side), and anything not finite.
    #[must_use]
    pub fn line_crossings(&self, origin: Point3, direction: Vec3, reach: f64) -> Option<Vec<f64>> {
        if !self.is_cylinder() {
            return None;
        }
        let (x, y, _) = self.orthonormal_axes()?;
        let r = self.radius(0.0).abs();
        let p = origin - self.rev.position.origin();
        let (px, py, dx, dy) = (p.dot(x), p.dot(y), direction.dot(x), direction.dot(y));
        // the square of the sine of the angle to the axis
        let a = dx * dx + dy * dy;
        if a.is_nan() || a < 0.003 {
            return None;
        }
        // the line's nearest distance from the axis, and where along it
        let at = -(px * dx + py * dy) / a;
        let (qx, qy) = (px + at * dx, py + at * dy);
        let nearest = det::hypot(qx, qy);
        if !(nearest.is_finite() && r.is_finite() && at.is_finite()) {
            return None;
        }
        if nearest > r + reach {
            return Some(Vec::new());
        }
        if nearest > r - reach {
            return None;
        }
        let half = (r * r - nearest * nearest).sqrt() / a.sqrt();
        Some(vec![at - half, at + half])
    }

    /// Not upstream: whether every point of the segment from `a` to `b` lies farther than
    /// `tolerance` from the cylinder carried on past its domain both ways along the axis, past
    /// the margin [`Self::misses_by`] allows for rounding. `false` for a cone that is not a
    /// cylinder ([`Self::is_cylinder`]) and where the frame is not known in closed form
    /// ([`Self::distance_lower_bound`]). Across the axis the segment is a 2D segment and the
    /// cylinder a circle between the radii at the segment's ends' heights: the distance from
    /// the axis is convex along a segment, so the segment lies inside by more than `tolerance`
    /// when both its ends do, and outside when its point nearest the axis does. A ray along a
    /// bore's axis (a hole's, square to the face it is drilled in) is answered here without a
    /// solve.
    #[must_use]
    pub fn segment_misses_by(&self, a: Point3, b: Point3, tolerance: f64) -> bool {
        if !self.is_cylinder() {
            return false;
        }
        let Some((x, y, z)) = self.orthonormal_axes() else {
            return false;
        };
        let origin = self.rev.position.origin();
        let (da, db) = (a - origin, b - origin);
        let (ra, rb) = (self.radius(da.dot(z)), self.radius(db.dot(z)));
        // (the radius is linear along the axis: between the ends' radii when both have one sign)
        if (ra * rb).partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return false;
        }
        let (ra, rb) = (ra.abs(), rb.abs());
        let size = 1.0 + da.length().max(db.length()) + self.base_radius.abs();
        let margin = tolerance + 1.0e-9 * size;
        let (pa, pb) = (
            Point2::new(da.dot(x), da.dot(y)),
            Point2::new(db.dot(x), db.dot(y)),
        );
        let inside = det::hypot(pa.x, pa.y).max(det::hypot(pb.x, pb.y)) < ra.min(rb) - margin;
        let (ex, ey) = (pb.x - pa.x, pb.y - pa.y);
        let span = ex * ex + ey * ey;
        let t = if span > 0.0 {
            (-(pa.x * ex + pa.y * ey) / span).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let nearest = det::hypot(pa.x + t * ex, pa.y + t * ey);
        let outside = nearest > ra.max(rb) + margin;
        (inside || outside) && margin.is_finite()
    }

    /// The axes of the cone's frame, when its generator is planar and the frame orthonormal to
    /// `1e-12` ([`Self::distance_lower_bound`]).
    fn orthonormal_axes(&self) -> Option<(Vec3, Vec3, Vec3)> {
        if !self.rev.planar_generator {
            return None;
        }
        let frame = &self.rev.position;
        let (x, y, z) = (frame.x_axis(), frame.y_axis(), frame.z_axis());
        let unit = |v: Vec3| (v.length() - 1.0).abs() <= 1.0e-12;
        let square =
            x.dot(y).abs() <= 1.0e-12 && x.dot(z).abs() <= 1.0e-12 && y.dot(z).abs() <= 1.0e-12;
        (unit(x) && unit(y) && unit(z) && square).then_some((x, y, z))
    }

    /// The canonical data (`GetCanonical`).
    #[must_use]
    pub const fn canonical(&self) -> ConeCanonical {
        ConeCanonical {
            origin: self.rev.position,
            radius: self.base_radius,
            semi_angle_deg: self.semi_angle_deg,
            swap_uv: self.rev.swap_uv,
            inside_out: self.inside_out,
        }
    }

    /// Whether this is the cylinder of `placement`'s z axis and `radius` to `EFF_ZERO` as far as
    /// `form` reaches: the radii's difference and the distance between the axes, at the height of
    /// either end of the form, together. Which way an axis points does not count. `false` for a
    /// cone, or where the form gives no point. Not upstream: a reader that works a cylinder back
    /// out of its form asks it before it takes the written numbers instead (solidcraft#29904).
    #[must_use]
    pub fn is_cylinder_over(
        &self,
        placement: &Axis2Placement,
        radius: f64,
        form: &BSplineSurface,
    ) -> bool {
        if !self.cylinder {
            return false;
        }
        let (o, z) = (placement.origin(), placement.z_axis());
        let (own_o, own_z) = (self.rev.position.origin(), self.rev.position.z_axis());
        let domain = form.natural_uv_domain();
        [domain.min(), domain.max()].into_iter().all(|uv| {
            form.evaluate_point(uv).is_ok_and(|p| {
                // From the own origin: a world coordinate far out would round the distance away.
                let on_axis = (o - own_o) + z * (p - o).dot(z);
                let axes = on_axis.cross(own_z).length();
                axes + (self.base_radius - radius).abs() <= EFF_ZERO
            })
        })
    }

    /// `SmCone_TYPE` or `SmCylinder_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        if self.cylinder {
            CYLINDER_TYPE
        } else {
            CONE_TYPE
        }
    }

    /// `"SmCone_TYPE"` or `"SmCylinder_TYPE"` (`GetTypeString`: `SM_COMMON`'s `#ty`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        if self.cylinder {
            "SmCylinder_TYPE"
        } else {
            "SmCone_TYPE"
        }
    }

    /// `"SmCone"` or `"SmCylinder"` (`GetClassString`: `SM_COMMON`'s `#cl`).
    #[must_use]
    pub const fn class_string(&self) -> &'static str {
        if self.cylinder {
            "SmCylinder"
        } else {
            "SmCone"
        }
    }

    /// `IsKindOf`: the cylinder type (for an `SmCylinder`), the cone type, or a type
    /// the surface of revolution is.
    ///
    /// # Errors
    ///
    /// Those of [`SurfOfRevolution::is_kind_of`].
    pub fn is_kind_of(&self, t: i64) -> Result<bool> {
        if self.cylinder && t == CYLINDER_TYPE {
            return Ok(true);
        }
        if t == CONE_TYPE {
            return Ok(true);
        }
        self.rev.is_kind_of(t)
    }

    pub fn gen(&self) -> Result<&Curve> {
        self.rev
            .gen_curve
            .as_ref()
            .ok_or_else(|| SolidError::surface(OP_GEN, SurfaceFailure::SurfaceWithoutGenerator))
    }

    // ---- equality -------------------------------------------------------------------

    /// `operator==`: the same type, equal NURBs (`SmBSplineSurface::operator==`), and
    /// base radii and semi-angles equal to the scaled zero, equal inside-out flags.
    #[must_use]
    pub fn approx_eq(&self, other: &Self) -> bool {
        // low work
        if core::ptr::eq(core::ptr::from_ref(self), core::ptr::from_ref(other)) {
            return true;
        }

        // first check the base (SmSurface: the types; SmBSplineSurface: the NURBs)
        if self.type_code() != other.type_code() || !self.rev.base.approx_eq(&other.rev.base) {
            return false;
        }

        // check equivalence of these objects
        is_zero(self.base_radius - other.base_radius)
            && is_zero(self.semi_angle_deg - other.semi_angle_deg)
            && self.inside_out == other.inside_out
    }

    /// The apex (`GetApex`): for a cylinder (a semi-angle zero to the scaled zero) the
    /// origin with parameter `0`; otherwise the point at height `-base_radius /
    /// tan(semi_angle)` on the axis and its generator STEP parameter.
    ///
    /// # Errors
    ///
    /// Those of the generator's `STEPInversion`.
    pub fn apex(&self, k: &Kernel) -> Result<Apex> {
        let is_cylinder = is_zero(self.semi_angle_deg);
        if is_cylinder {
            return Ok(Apex {
                is_cylinder,
                point: self.rev.position.origin(),
                param: 0.0,
            });
        }
        let height = -self.base_radius / det::tan(self.semi_angle_deg * PI / 180.0);
        let point = self.rev.position.origin() + height * self.rev.position.z_axis();
        // Not upstream (#3386): a generator line that starts in the base plane with an
        // axial speed of 1 has the height along the axis as its STEP parameter (a cone
        // builds it so, and `transform` keeps it so), and the apex's is its height;
        // upstream inverts the apex point on the line, whose world coordinates round with
        // the distance the cone was moved (1e-12 inside the domain at 1e4). Both tests
        // allow the rounding of those coordinates (`EFF_ZERO` of the distance from the
        // world origin), within which the two answers differ only by that rounding. Any
        // other generator is inverted as upstream does.
        let gen = self.gen()?;
        let origin = self.rev.position.origin();
        let z_axis = self.rev.position.z_axis();
        let on_height = match gen.kind() {
            CurveKind::Line(line) => {
                let c = line.canonical();
                let rounding = EFF_ZERO * (1.0 + origin.length() + c.point.length());
                (c.point - origin).dot(z_axis).abs() <= rounding
                    && are_same_to_tol(c.vector.dot(z_axis), 1.0, rounding)
            }
            _ => false,
        };
        let param = if on_height {
            height
        } else {
            gen.step_inversion(k, point)?
        };
        Ok(Apex {
            is_cylinder,
            point,
            param,
        })
    }

    /// The STEP height interval and its STEP direction, always v
    /// (`GetSTEPLinearParamExtent`).
    #[must_use]
    pub fn step_linear_param_extent(&self) -> (Extent1d, SurfParamType) {
        (self.rev.anal_uv_domain.v_interval(), SurfParamType::V)
    }

    /// The STEP interval covered by a proposed trim along the generator's NURB axis.
    pub fn step_height_interval(&self, axial: &Extent1d) -> Result<Extent1d> {
        let mut step = Extent1d::new();
        step.add_value(cone_height_from_nurbs(
            &self.rev,
            self.inside_out,
            axial.min(),
        )?);
        step.add_value(cone_height_from_nurbs(
            &self.rev,
            self.inside_out,
            axial.max(),
        )?);
        Ok(step)
    }

    /// The point and triangular derivatives at the STEP parameters `uv` (degrees,
    /// height) (`EvaluateSTEP`): `uv` is clamped to the STEP domain unless
    /// out-of-bounds evaluation is enabled; the derivatives are per degree in u. The
    /// result is laid out as [`Self::evaluate`]'s; entries upstream does not write
    /// are `0`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for orders above 3.
    pub fn evaluate_step(&self, uv: Point2, hu: usize, hv: usize) -> Result<Vec<Vec3>> {
        // (an order above the limit is refused before the array is read)
        let n = if hu <= 5 && hv <= 5 {
            (hu + 1) * (hv + 1)
        } else {
            0
        };
        let mut d = vec![Vec3::ZERO; n];
        self.evaluate_step_into(uv, hu, hv, &mut d)?;
        Ok(d)
    }

    /// [`Self::evaluate_step`] into the caller's array `d` (`(hu + 1) * (hv + 1)` entries):
    /// the entries upstream does not write keep the caller's values, as upstream's
    /// `aDerivatives` does (a fresh `SmVector3d` array holds `SM_UNDEF_DOUBLE`).
    ///
    /// # Errors
    ///
    /// As [`Self::evaluate_step`]; `InvalidInput` when `d` is too short.
    pub fn evaluate_step_into(
        &self,
        uv: Point2,
        hu: usize,
        hv: usize,
        d: &mut [Vec3],
    ) -> Result<()> {
        // check input
        if hu > 3 || hv > 3 {
            return Err(SolidError::surface(
                OP_EVAL_STEP,
                SurfaceFailure::DerivativeOrderTooHigh { max: 3 },
            )); // Not implemented
        }

        // locals
        let mut uv = uv;
        let r_o = self.rev.position.origin();
        let r_x = self.rev.position.x_axis();
        let r_y = self.rev.position.y_axis();
        let s_z = self.rev.position.z_axis();
        let linear_ivl = self.rev.anal_uv_domain.v_interval();
        let min_highest = hu.min(hv);

        // per SMLib practice clamp out of bounds UV points
        if !self.rev.is_out_of_bounds_enabled() && !self.rev.anal_uv_domain.contains_point(uv, 0.0)
        {
            uv = self.rev.anal_uv_domain.clamp_point(uv);
        }

        // evaluate expensive radius and trigonometric functions
        let v = uv.y;
        let r = self.radius(v);
        let rv = if hv >= 1 {
            (self.radius(linear_ivl.max()) - self.radius(linear_ivl.min())) / linear_ivl.length()
        } else {
            0.0
        };
        let cos_u = det::cos(uv.x * PI / 180.0);
        let sin_u = det::sin(uv.x * PI / 180.0);

        let n = (hu + 1) * (hv + 1);
        let d = d
            .get_mut(..n)
            .ok_or_else(|| SolidError::invalid_input(OP_EVAL_STEP, "derivative array too short"))?;
        let mut set = |i: usize, val: Vec3| {
            if let Some(slot) = d.get_mut(i) {
                *slot = val;
            }
        };

        // evaluate position
        set(0, r_o + r * (cos_u * r_x + sin_u * r_y) + v * s_z);

        // 1st U and V derivatives
        if hu >= 1 {
            set(hv + 1, r * (-sin_u * r_x + cos_u * r_y));
        }
        if hv >= 1 {
            set(1, rv * (cos_u * r_x + sin_u * r_y) + s_z);
        }

        // cross derivative dUV
        if hu >= 1 && hv >= 1 && min_highest >= 2 {
            set(hv + 2, rv * (-sin_u * r_x + cos_u * r_y));
        }

        //  cross derivative dUVV
        if hu >= 1 && hv >= 2 && min_highest >= 3 {
            set(hv + 3, Vec3::ZERO);
        }

        // 2nd U and V derivatives
        if hu >= 2 {
            set(2 * hv + 2, r * (-cos_u * r_x - sin_u * r_y));
        }
        if hv >= 2 {
            set(2, Vec3::ZERO);
        }

        // cross derivative dUUV
        if hu >= 2 && hv >= 1 && min_highest >= 3 {
            set(2 * hv + 3, rv * (-cos_u * r_x - sin_u * r_y));
        }

        // 3rd U and V derivatives
        if hu >= 3 {
            set(3 * hv + 3, r * (sin_u * r_x - cos_u * r_y));
        }
        if hv >= 3 {
            set(3, Vec3::ZERO);
        }

        // The formulas above are per radian; STEP U is in degrees.
        if hu >= 1 {
            scale_step_angular_derivatives(d, hu, hv, true, false)?;
        }
        Ok(())
    }

    /// The point at the STEP parameters `uv` (`EvaluateSTEPPoint`).
    ///
    /// # Errors
    ///
    /// None in practice (those of [`Self::evaluate_step`]).
    pub fn evaluate_step_point(&self, mut uv: Point2) -> Result<Point3> {
        if !self.rev.is_out_of_bounds_enabled() && !self.rev.anal_uv_domain.contains_point(uv, 0.0)
        {
            uv = self.rev.anal_uv_domain.clamp_point(uv);
        }
        let r_o = self.rev.position.origin();
        let r_x = self.rev.position.x_axis();
        let r_y = self.rev.position.y_axis();
        let s_z = self.rev.position.z_axis();
        let v = uv.y;
        let r = self.radius(v);
        let cos_u = det::cos(uv.x * PI / 180.0);
        let sin_u = det::sin(uv.x * PI / 180.0);
        Ok(r_o + r * (cos_u * r_x + sin_u * r_y) + v * s_z)
    }

    // ---- points ---------------------------------------------------------------------

    /// `GetPositivePoint`: a point on the far side of the apex plane (below it for a
    /// positive semi-angle, above for a negative one) reflected through the apex.
    ///
    /// # Errors
    ///
    /// Those of [`Self::apex`].
    pub fn positive_point(&self, k: &Kernel, test_point: Point3) -> Result<PositivePoint> {
        // see if point lies on far side of cone apex (status ignored)
        let apex = self.apex(k)?;
        let z_axis = self.rev.position.z_axis();
        let negate = !apex.is_cylinder
            && ((self.semi_angle_deg > 0.0 && (test_point - apex.point).dot(z_axis) < 0.0)
                || (self.semi_angle_deg < 0.0 && (test_point - apex.point).dot(z_axis) > 0.0));

        // when point is on far side of apex - reflect it through the Apex Point
        let point = if negate {
            2.0 * apex.point - test_point
        } else {
            test_point
        };
        Ok(PositivePoint {
            negated: negate,
            point,
            apex_param: apex.param,
        })
    }
}

/// Not upstream: the content digest ([`crate::geom::content`]).
impl crate::geom::content::Content for Cone {
    fn content(&self, d: &mut crate::geom::content::Digest) -> Option<()> {
        let Self {
            rev,
            base_radius,
            semi_angle_deg,
            inside_out,
            cylinder,
        } = self;
        d.tag(0xC0E);
        rev.content(d)?;
        d.f64(*base_radius);
        d.f64(*semi_angle_deg);
        d.bool(*inside_out);
        d.bool(*cylinder);
        Some(())
    }
}
