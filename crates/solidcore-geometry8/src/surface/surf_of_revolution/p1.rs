// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p1::*;
use crate::methods::*;

use crate::curve::curve::p7::PropertyAnalysisOptions;
use crate::curve::curve::{Curve, CurveKind, CurvePropertyType};
use crate::curve::ellipse::p2::{same_point_angles, set_up_polar_conversion};
use crate::curve::ellipse::{Ellipse, EllipseOptions, PolarConversion};
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_point_distance, transform_point_to_start_plane, StartPlanePoint,
};
use crate::geom::geom_utility::p2::{intersect_two_planes, PlanesIntersection};
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::solution_array::{ObjectKind, SolutionObject, SolutionType};
use crate::geom::tol::{are_same, is_zero, ZONE_TOL_3D};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{rad_to_deg, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest as CurveBoxRequest};
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, IsoCurveOptions, SurfParamType,
};
use crate::surface::plane::p2::PlaneOwner;
use crate::surface::plane::Plane;
use crate::surface::surface::p2::{
    scale_step_angular_derivatives, SurfaceIntersection, TsectCurveType, SURF_OF_REVOLUTION_TYPE,
};

/// `EvaluateSTEP(dT, lNumDerivs, TRUE, aDerivs)` of a generator (virtual: the
/// analytic STEP evaluators, else the NURB evaluation).
pub fn gen_evaluate_step(k: &Kernel, c: &Curve, t: f64, num_derivs: usize) -> Result<Vec<Vec3>> {
    match c.kind() {
        CurveKind::Ellipse(e) => e.evaluate_step(t, num_derivs),
        CurveKind::Line(l) => Ok(l.evaluate_step(t, num_derivs)),
        CurveKind::Hyperbola(h) => h.evaluate_step(t, num_derivs),
        CurveKind::Parabola(p) => p.evaluate_step(t, num_derivs),
        CurveKind::BSpline(_) => crate::curve::curve::p2::evaluate_step(k, c, t, num_derivs, true),
        _ => Err(not_b_spline()),
    }
}

/// `AdjustSTEPInterval` of a generator (without owner, see the module notes).
pub fn gen_adjust_step_interval(k: &Kernel, c: &mut Curve, ivl: &Extent1d) -> Result<()> {
    match c.kind_mut() {
        CurveKind::BSpline(b) => b.adjust_step_interval(k, ivl),
        CurveKind::Ellipse(e) => e.adjust_step_interval(k, ivl, None),
        CurveKind::Line(l) => l.adjust_step_interval(ivl),
        CurveKind::Hyperbola(h) => h.adjust_step_interval(ivl, None),
        CurveKind::Parabola(p) => p.adjust_step_interval(ivl, None),
        _ => Err(not_b_spline()),
    }
}

/// `GetOrCreateGwNurbPointer` of a generator: makes the NURB of an analytic kind when
/// missing (status ignored).
pub fn gen_ensure_nurb(k: &Kernel, c: &mut Curve) -> Result<()> {
    match c.kind_mut() {
        CurveKind::BSpline(_) => Ok(()),
        CurveKind::Ellipse(e) => {
            if e.base().gw_nurb().is_none() {
                ignore_status(e.make_nurb(k))?;
            }
            Ok(())
        }
        CurveKind::Line(l) => {
            if l.base().gw_nurb().is_none() {
                ignore_status(l.make_nurb())?;
            }
            Ok(())
        }
        CurveKind::Hyperbola(h) => {
            if h.base().gw_nurb().is_none() {
                ignore_status(h.make_nurb(None))?;
            }
            Ok(())
        }
        CurveKind::Parabola(p) => {
            if p.base().gw_nurb().is_none() {
                ignore_status(p.make_nurb(None))?;
            }
            Ok(())
        }
        _ => Err(not_b_spline()),
    }
}

/// Methods of [`SurfOfRevolution`] that need more than its own crate has.
pub trait SurfOfRevolutionInGeometry8: Sized {
    fn make_nurb(&mut self, k: &Kernel) -> Result<()>;
    fn make_nurb_with_sweep_params(
        &mut self,
        k: &Kernel,
        opt_sweep_curve: Option<&Curve>,
    ) -> Result<()>;
    fn make_nurb_with_sweep_params_using(
        &mut self,
        k: &Kernel,
        opt_sweep_curve: Option<&Curve>,
        iso: SweepIsoFn<'_>,
    ) -> Result<()>;
    fn start_circle_is_too_narrow(&self, k: &Kernel, start: &Curve) -> Result<bool>;
    fn own_sweep_iso(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
    ) -> Result<Curve>;
    fn measured_from_the_profile(
        &self,
        k: &Kernel,
        circle: &Ellipse,
        t: f64,
    ) -> Result<Option<Ellipse>>;
    fn rebuild_polar_converter(
        &mut self,
        k: &Kernel,
        iso: SweepIsoFn<'_>,
    ) -> Result<()>;
    fn rebuild_polar_converter_from(
        &mut self,
        k: &Kernel,
        iso: SweepIsoFn<'_>,
        make_nurb: bool,
    ) -> Result<()>;
    fn create_iso_parametric_curve(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
        domain: Option<&Extent2d>,
    ) -> Result<RevolutionIsoCurve>;
    fn create_generator_from_angle(&self, k: &Kernel, angle_deg: f64) -> Result<Curve>;
    fn evaluate_step(&self, k: &Kernel, uv: Point2, hu: usize, hv: usize) -> Result<Vec<Vec3>>;
    fn evaluate_step_at(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
    ) -> Result<Vec<Vec3>>;
    fn evaluate_step_at_into(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        d: &mut [Vec3],
    ) -> Result<()>;
    fn evaluate_step_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn evaluate_step_point_at(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
}

impl SurfOfRevolutionInGeometry8 for SurfOfRevolution {
    /// Makes the NURB (`MakeNurb`, co-ported from unit `surface.surf_of_revolution_p2`):
    /// [`Self::make_nurb_with_sweep_params`] without sweep curve.
    ///
    /// # Errors
    ///
    /// Those of [`Self::make_nurb_with_sweep_params`].
    fn make_nurb(&mut self, k: &Kernel) -> Result<()> {
        self.make_nurb_with_sweep_params(k, None)
    }

    /// Makes the NURB (`MakeNurbWithSweepParams`, co-ported from unit
    /// `surface.surf_of_revolution_p3`): the generator rotated to the start angle
    /// (trimmed with the stored generator to the V domain when their intervals
    /// differ) swept by the domain's angle span
    /// ([`BSplineSurface::create_surf_of_revolution_with_line_vector`], whose sweep
    /// parameterisation follows `opt_sweep_curve` when given, else is by arc length for
    /// a line generator parallel to the axis); then the polar converter is rebuilt
    /// (status ignored).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator; those of the generator rotation, the
    /// interval adjustments and the sweep.
    fn make_nurb_with_sweep_params(
        &mut self,
        k: &Kernel,
        opt_sweep_curve: Option<&Curve>,
    ) -> Result<()> {
        self.make_nurb_with_sweep_params_using(k, opt_sweep_curve, &Self::own_sweep_iso)
    }

    /// [`Self::make_nurb_with_sweep_params`] with the polar converter rebuilt from the
    /// sweep iso curves of `iso` (upstream's virtual `CreateIsoParametricCurve`: a
    /// derived class such as `SmTorus` passes its override).
    fn make_nurb_with_sweep_params_using(
        &mut self,
        k: &Kernel,
        opt_sweep_curve: Option<&Curve>,
        iso: SweepIsoFn<'_>,
    ) -> Result<()> {
        // locals
        let surf_sweep_step_ivl = self.anal_uv_domain.u_interval();
        let surf_gen_step_ivl = self.anal_uv_domain.v_interval();
        // (the generator is borrowed once, beside the position, for the whole routine)
        let own = self
            .gen_curve
            .as_mut()
            .ok_or_else(|| SolidError::surface(OP_GEN, SurfaceFailure::SurfaceWithoutGenerator))?;
        let gen_curve_step_ivl = gen_step_interval(own)?;

        // get a GenCurve
        let mut gen_curve =
            generator_rotated_by(k, own, &self.position, surf_sweep_step_ivl.min())?;

        // When SurfaceCurve and generator intervals are not the same
        if !surf_gen_step_ivl.is_contained_by(&gen_curve_step_ivl, 0.0)
            || !gen_curve_step_ivl.is_contained_by(&surf_gen_step_ivl, 0.0)
        {
            // Trimming is needed.
            gen_adjust_step_interval(k, own, &surf_gen_step_ivl)?;
            gen_adjust_step_interval(k, &mut gen_curve, &surf_gen_step_ivl)?;
        }

        // Check if we need to create GenCurve's Nurb form
        gen_ensure_nurb(k, &mut gen_curve)?;

        // build the Nurb Surface (an SmLine generator parallel to the axis gets an
        // arc length sweep parameterisation)
        let line_vector = match gen_curve.kind() {
            CurveKind::Line(l) => Some(l.line_vector()),
            _ => None,
        };
        let tmp = BSplineSurface::create_surf_of_revolution_with_line_vector(
            k,
            gen_base(&gen_curve)?,
            line_vector,
            self.position.origin(),
            self.position.z_axis(),
            sweep_span_deg(surf_sweep_step_ivl.length()),
            self.swap_uv,
            opt_sweep_curve,
        )?;

        // Swap nurbs so that the old m_pNurb is deallocated
        self.base.nurb = tmp.nurb;

        // Set up the Polar conversion - create a sweep isoParametric curve
        ignore_status(self.rebuild_polar_converter_from(k, iso, false))?;
        Ok(())
    }

    /// Not upstream: whether `start`, the sweep circle at the generator's start, is too narrow
    /// for its angles to hold at the far end of a line generator ([`circle_direction_is_lost`]).
    /// The far radius is read off the generator's ends (their distance from the axis), so no
    /// other sweep circle is made to decide. Any other generator, and an unbounded line
    /// (which has no far end), keeps the start circle.
    fn start_circle_is_too_narrow(&self, k: &Kernel, start: &Curve) -> Result<bool> {
        let (Some(gen), CurveKind::Ellipse(circle)) = (self.gen_curve.as_ref(), start.kind())
        else {
            return Ok(false);
        };
        if !matches!(gen.kind(), CurveKind::Line(_)) || !gen.is_bounded() {
            return Ok(false);
        }
        let ivl = gen_step_interval(gen)?;
        if !ivl.is_bounded() {
            return Ok(false);
        }
        // the ends are at STEP parameters, so evaluated there: the line's own parameterisation
        // does not enter
        let end = |t: f64| -> Result<Option<Point3>> {
            Ok(ignored(gen_evaluate_step(k, gen, t, 0))?.and_then(|d| d.first().copied()))
        };
        let (Some(p), Some(q)) = (end(ivl.min())?, end(ivl.max())?) else {
            return Ok(false);
        };
        let (origin, axis) = (self.position.origin(), self.position.z_axis());
        let radius = |p: Point3| line_point_distance(origin, axis, p).0;
        let far = radius(p).max(radius(q));
        let coordinate = circle
            .position()
            .origin()
            .max_dimension()
            .max(p.max_dimension())
            .max(q.max_dimension());
        Ok(circle_direction_is_lost(
            circle.radius().abs(),
            far,
            coordinate,
        ))
    }

    /// This class's `CreateIsoParametricCurve` without trim domain, as a [`SweepIsoFn`],
    /// its angles measured from the profile ([`Self::measured_from_the_profile`]).
    fn own_sweep_iso(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
    ) -> Result<Curve> {
        let iso = self
            .create_iso_parametric_curve(k, surf_param, iso_parameter, None)?
            .curve;
        match iso.kind() {
            CurveKind::Ellipse(circle) => Ok(self
                .measured_from_the_profile(k, circle, iso_parameter)?
                .map_or(iso, Curve::from)),
            _ => Ok(iso),
        }
    }

    /// Not upstream: the sweep circle `circle` at the generator's NURB parameter `t` with its
    /// angles measured from the generator's own point there, where that point is not in the
    /// direction of the placement's X axis; `None` where it is, to the rounding of the
    /// coordinates of the surface's widest circle: the chord the angle makes there,
    /// `SM_EFF_ZERO * (1 + scale)`, the distance [`same_point_angles`] takes for one point.
    /// A kept circle leaves every circle of the NURB off its formula by that circle's chord,
    /// so the widest radius counts, bounded by
    /// [`Self::widest_control_point_radius`], and not the angle alone (a line 1e-6 off the X
    /// axis's half plane at radius 1 was 1e-6 off with an angle of 1e-4 degrees allowed) nor
    /// this circle's radius (a profile from 1e-4 off the axis out to 3, its X axis 1e-8 off
    /// its plane, was 3e-8 off at its far end). Turning by an angle below that is exact too,
    /// since the circle then starts at the profile's own point.
    ///
    /// The surface turns its generator by `u` ([`Self::evaluate_step`]; ISO 10303-42
    /// `surface_of_revolution`), so `u = 0` is the generator wherever it lies about the
    /// axis. `CreateIsoParametricCurve` measures from the X axis, which need not face the
    /// circle the polar converter is set up on: [`Self::create_canonical`] takes X from the
    /// profile's point at parameter 0 and the circle is at the profile's start, which is
    /// across the axis for a profile that crosses it and in any direction for one whose
    /// plane misses the axis.
    fn measured_from_the_profile(
        &self,
        k: &Kernel,
        circle: &Ellipse,
        t: f64,
    ) -> Result<Option<Ellipse>> {
        let (x, y) = (self.position.x_axis(), self.position.y_axis());
        let out = self.gen()?.evaluate_point(k, t)? - self.position.origin();
        let turned = det::atan2(out.dot(y), out.dot(x));
        // kept where turning moves no circle of the surface by more than the rounding of its
        // coordinates: a kept circle leaves every circle off by its radius times the angle, so
        // the widest the profile reaches counts, bounded by its control points' distance from the
        // axis. Not finite (a zero weight) or unknown (no NURB on the generator): the circle is
        // turned, which is exact. Not reached as measured: the constructor makes the generator's
        // NURB, and `make_nurb` refused the zero-weight profile tried
        let widest = self.widest_control_point_radius().unwrap_or(f64::INFINITY);
        let widest = widest.max(circle.radius().abs());
        let scale = circle.position().origin().max_dimension() + widest;
        if turned == 0.0
            || (widest.is_finite() && widest * turned.abs() <= EFF_ZERO * (1.0 + scale))
        {
            return Ok(None);
        }

        // the same arc, in the turn of the sweep interval
        let (sweep, measured) = (self.anal_uv_domain.u_interval(), circle.step_interval());
        let mut from = measured.min() - rad_to_deg(turned);
        from -= 360.0 * ((from - sweep.min()) / 360.0).round();

        let (c, s) = (det::cos(turned), det::sin(turned));
        Ellipse::new_circle(
            k,
            circle.position().origin(),
            x * c + y * s,
            y * c - x * s,
            Extent1d::from_min_max(from, from + measured.length()),
            circle.radius(),
            &EllipseOptions {
                dim: 3,
                nurb: Some(circle.base()),
                inside_out: false,
            },
        )
        .map(Some)
    }

    /// Rebuilds the polar converter from the sweep iso curve at the NURB domain's
    /// generator-direction start (or, when that circle is degenerate, at 45% of the
    /// domain) (`RebuildPolarConverter`); not upstream, for the revolution of a line, from
    /// the end's circle instead where the start's is too narrow for its angles to hold at
    /// the end ([`circle_direction_is_lost`]). The iso curves are made by `iso` (upstream's
    /// virtual `CreateIsoParametricCurve`: this class's
    /// [`Self::create_iso_parametric_curve`] or a derived class's override).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when both iso curves are degenerate; those of the iso curves (upstream
    /// then dereferences a null curve) and of the table set-up; `InvalidInput` when the
    /// iso curve is not a circle (upstream casts it).
    fn rebuild_polar_converter(
        &mut self,
        k: &Kernel,
        iso: SweepIsoFn<'_>,
    ) -> Result<()> {
        self.rebuild_polar_converter_from(k, iso, true)
    }

    /// [`Self::rebuild_polar_converter`]; `make_nurb` says whether a missing NURB is
    /// made first, as upstream's `GetNaturalUVDomain` does
    /// (`GetOrCreateGwNurbPointer` calls the virtual `MakeNurb`, the
    /// `MakeNurbWithSweepParams` of `iso`'s class, which rebuilds the converter itself;
    /// its status is ignored). [`Self::make_nurb_with_sweep_params_using`] passes
    /// `false`: it has just stored its NURB, and upstream would recurse without bound
    /// if that NURB were missing.
    fn rebuild_polar_converter_from(
        &mut self,
        k: &Kernel,
        iso: SweepIsoFn<'_>,
        make_nurb: bool,
    ) -> Result<()> {
        // Try the beginning of the curve if possible (GetNaturalUVDomain makes a missing
        // NURB)
        if make_nurb && self.base.gw_nurb().is_none() {
            ignore_status(self.make_nurb_with_sweep_params_using(k, None, iso))?;
        }
        let nurb_domain = self.base.natural_uv_domain();
        let nurb_min_uv = nurb_domain.min();
        self.polar.set_polar_conversion_possible(false);

        let (param, sweep_param) = if self.swap_uv {
            (SurfParamType::U, nurb_min_uv.x)
        } else {
            (SurfParamType::V, nurb_min_uv.y)
        };
        let mut sweep_iso = iso(self, k, param, sweep_param)?;
        let mut iso_degenerate = sweep_iso.is_degenerate(k, EFF_ZERO, None)?;
        // Not upstream: for the revolution of a line (a cone), the end's sweep circle where
        // the start's is so narrow that its rounding would carry the far end past the
        // analytic check's tolerance ([`circle_direction_is_lost`]). Both ends of one nappe
        // measure the same angles, but a circle's angle carries the rounding of its points
        // over its radius: a cone's end 3.8e-6 from its apex, 100 mm from the origin, turned
        // the conversion 4e-9 and put the cone's NURB 7e-9 off its formula at the converted
        // parameters. Upstream takes the start circle unless it is degenerate.
        if !iso_degenerate && self.start_circle_is_too_narrow(k, &sweep_iso)? {
            let end_param = if self.swap_uv {
                nurb_domain.max().x
            } else {
                nurb_domain.max().y
            };
            let end_iso = iso(self, k, param, end_param)?;
            // The far circle's angles are read for the surface's, so it is taken only where
            // they are its sweep interval. Measured from the line's own point they are, in
            // whatever half planes through the axis its ends lie; but where the x-axis faces
            // the far end, its circle keeps the turn the iso curve counts in, and for a sweep
            // of negative angles that can be a whole turn above the sweep's.
            if !end_iso.is_degenerate(k, EFF_ZERO, None)? && self.measures_the_sweep(&end_iso) {
                sweep_iso = end_iso;
            }
        }

        if iso_degenerate {
            // Start point was on the axis. Evaluate at the same fraction as
            // CreateCanonical
            let nurb_mid_uv = nurb_domain.evaluate(0.45, 0.45);
            self.polar.set_polar_conversion_possible(false);
            let sweep_param = if self.swap_uv {
                nurb_mid_uv.x
            } else {
                nurb_mid_uv.y
            };
            sweep_iso = iso(self, k, param, sweep_param)?;
            iso_degenerate = sweep_iso.is_degenerate(k, EFF_ZERO, None)?;
        }

        // update PolarConverter
        if iso_degenerate {
            return Err(Failure::new(OP_REBUILD, SurfaceFailure::DegenerateIsoCurve)
                .with_status(crate::error::SM_ERR)
                .into_error());
        }
        let CurveKind::Ellipse(circle) = sweep_iso.kind_mut() else {
            return Err(SolidError::invalid_input(
                OP_REBUILD,
                "the sweep iso curve is not a circle",
            ));
        };
        // The circle is the whole sweep iso: where the angles the iso curve measured from
        // the NURB are the sweep interval's to rounding, they are the sweep interval
        // (#18461; upstream keeps the measured angles). When the NURB is a whole turn and
        // the sweep interval differs from 360 degrees only by coordinate rounding, keep
        // the closed whole turn on both the polar curve and `anal_uv_domain` so the seam
        // stays closed (solidcraft#29879) and the surface's STEP domain still agrees with
        // its polar curve (solidcraft#32292).
        let sweep = self.anal_uv_domain.u_interval();
        let measured = circle.step_interval();
        let scale = circle.position().origin().max_dimension() + circle.radius().abs();
        let whole_turn = measured.length() >= 360.0 - EFF_ZERO;
        if same_point_angles(circle, measured.min(), sweep.min(), scale)
            && same_point_angles(circle, measured.max(), sweep.max(), scale)
        {
            if whole_turn && (sweep.length() - 360.0).abs() > EFF_ZERO {
                let closed = if sweep.min() <= 0.0 {
                    Extent1d::from_min_max(sweep.min(), sweep.min() + 360.0)
                } else if sweep.max() <= 360.0 {
                    Extent1d::from_min_max(sweep.max() - 360.0, sweep.max())
                } else {
                    Extent1d::from_min_max(0.0, 360.0)
                };
                if closed.min() >= -360.0 - EFF_ZERO_DEG
                    && closed.max() <= 360.0 + EFF_ZERO_DEG
                    && same_point_angles(circle, measured.min(), closed.min(), scale)
                    && same_point_angles(circle, measured.max(), closed.max(), scale)
                {
                    circle.set_step_interval(closed);
                    let d = self.anal_uv_domain;
                    self.anal_uv_domain =
                        Extent2d::from_bounds(closed.min(), d.min().y, closed.max(), d.max().y);
                } else {
                    circle.set_step_interval(sweep);
                }
            } else {
                circle.set_step_interval(sweep);
            }
        }
        let r = set_up_polar_conversion(&mut self.polar, circle, k);
        self.polar_curve = Some(sweep_iso);
        r
    }

    /// The iso-parametric curve at the NURB parameter `iso_parameter` in `surf_param`'s
    /// direction (`CreateIsoParametricCurve`): the B-spline extraction of the base
    /// surface ([`BSplineSurface::create_iso_parametric_curve`], trimmed to `domain`),
    /// replaced in the sweep direction by the circle (`SmCircle`) about the axis with
    /// that NURB, its angular domain measured from the curve's end points (moved up a
    /// period when reversed, equal with a non-zero span, or centred below the STEP
    /// domain). A degenerate sweep curve is returned as the B-spline.
    ///
    /// # Errors
    ///
    /// Those of the extraction, the end-point evaluations and the circle.
    fn create_iso_parametric_curve(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
        domain: Option<&Extent2d>,
    ) -> Result<RevolutionIsoCurve> {
        // get the BSplineCurve
        let iso = self.base.create_iso_parametric_curve(
            k,
            surf_param,
            iso_parameter,
            IsoCurveOptions {
                domain: domain.copied(),
                uv_iso_curve: false,
            },
        )?;

        // If eSurfParam corresponds to the direction of revolution, make a circle.
        let step_param = if self.swap_uv {
            if surf_param == SurfParamType::U {
                SurfParamType::V
            } else {
                SurfParamType::U
            }
        } else {
            surf_param
        };

        // done when building a gencurve directed isoParameter or a degerenate circle
        if step_param == SurfParamType::U || iso.curve.is_degenerate(k, EFF_ZERO, None)? {
            return Ok(RevolutionIsoCurve {
                curve: Curve::from(iso.curve),
                max_gap_3d: iso.max_gap_3d,
                uv_iso_curve: iso.uv_iso_curve,
            });
        }

        // Surface locals and vectors to IsoCurve NurbEndPoints
        let nurb_domain = self.base.natural_uv_domain();
        let center = self.position.origin();
        let revolution_z_axis = self.position.z_axis();

        // Nurb Surface size - trimmed to optional domain
        let (min_uv, max_uv) = if surf_param == SurfParamType::U {
            (
                Point2::new(
                    iso_parameter,
                    domain.map_or_else(|| nurb_domain.min().y, |d| d.min().y),
                ),
                Point2::new(
                    iso_parameter,
                    domain.map_or_else(|| nurb_domain.max().y, |d| d.max().y),
                ),
            )
        } else {
            (
                Point2::new(
                    domain.map_or_else(|| nurb_domain.min().x, |d| d.min().x),
                    iso_parameter,
                ),
                Point2::new(
                    domain.map_or_else(|| nurb_domain.max().x, |d| d.max().x),
                    iso_parameter,
                ),
            )
        };

        let nurb_span_size = (max_uv - min_uv).length();
        let min_point = self.base.evaluate_point(min_uv)?;
        let max_point = self.base.evaluate_point(max_uv)?;
        let vec_min = min_point - center;
        let vec_max = max_point - center;

        // let Ivl = angles (deg) to min/max points measured in circle coordinate system
        // (statuses ignored upstream; a failed angle is 0)
        let angle_min_rad =
            ignored(revolution_z_axis.ccw_angle_between(self.position.x_axis(), vec_min))?
                .unwrap_or(0.0);
        let angle_max_rad =
            ignored(revolution_z_axis.ccw_angle_between(self.position.x_axis(), vec_max))?
                .unwrap_or(0.0);
        let mut angle_min_deg = angle_min_rad * 180.0 / PI;
        let mut angle_max_deg = angle_max_rad * 180.0 / PI;
        if angle_max_deg < angle_min_deg
            || (is_zero(angle_max_deg - angle_min_deg) && !is_zero(nurb_span_size))
        {
            angle_max_deg += 360.0;
        }

        // If they are centered below our AnalyticDomain, move them up. [B171]
        if (angle_min_deg + angle_max_deg) / 2.0 < self.anal_uv_domain.min().x {
            angle_min_deg += 360.0;
            angle_max_deg += 360.0;
        }

        // (SetMinMax's status is ignored: a reversed pair leaves the "inside out" init)
        let mut anal_domain = Extent1d::new();
        let _ = anal_domain.set_min_max(angle_min_deg, angle_max_deg);

        // use distance between circle and refFrame centers to get radius and circle center
        let disp = revolution_z_axis.dot(vec_min);
        let circle_center = center + disp * revolution_z_axis;
        let radius = sqrt((vec_min.length_squared() - disp * disp).abs());

        // create the circle using the isoCurve parameterization
        let circle = Ellipse::new_circle(
            k,
            circle_center,
            self.position.x_axis(),
            self.position.y_axis(),
            anal_domain,
            radius,
            &EllipseOptions {
                dim: 3,
                nurb: Some(&iso.curve),
                inside_out: false,
            },
        )?;
        Ok(RevolutionIsoCurve {
            curve: Curve::from(circle),
            max_gap_3d: iso.max_gap_3d,
            uv_iso_curve: iso.uv_iso_curve,
        })
    }

    /// A copy of the generator rotated by `angle_deg` degrees about the axis
    /// (`CreateGeneratorFromAngle`; no rotation within `SM_EFF_ZERO` of 0).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator; those of the copy and the transform.
    fn create_generator_from_angle(&self, k: &Kernel, angle_deg: f64) -> Result<Curve> {
        generator_rotated_by(k, self.gen()?, &self.position, angle_deg)
    }

    /// The point and triangular derivatives at the STEP parameters `uv` (angle in
    /// degrees, generator parameter) (`EvaluateSTEP`): `uv` is clamped to the STEP
    /// domain unless out-of-bounds evaluation is enabled; the derivatives are per
    /// degree in u. The result is laid out `[D, Dv, .., Du, Duv, .., Duu, ..]`
    /// (`(hu + 1) * (hv + 1)` entries, index `i * (hv + 1) + j`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for orders above 3; those of the generator evaluation. Unequal
    /// orders retain release C++ behavior (including default `UNDEF` generator
    /// derivatives beyond the smaller requested order).
    fn evaluate_step(&self, k: &Kernel, uv: Point2, hu: usize, hv: usize) -> Result<Vec<Vec3>> {
        let _ = k;
        self.evaluate_step_at(k, uv, hu, hv)
    }

    /// [`Self::evaluate_step`] without the (unused) kernel, for the [`Surface`]
    /// dispatch (`SmSurface::EvaluateSTEP`, which has no kernel).
    fn evaluate_step_at(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
    ) -> Result<Vec<Vec3>> {
        // (an order above the limit is refused before the array is read)
        let n = if hu <= 5 && hv <= 5 {
            (hu + 1) * (hv + 1)
        } else {
            0
        };
        let mut d = vec![Vec3::ZERO; n];
        self.evaluate_step_at_into(k, uv, hu, hv, &mut d)?;
        Ok(d)
    }

    /// [`Self::evaluate_step_at`] into the caller's array `d` (`(hu + 1) * (hv + 1)` entries):
    /// the entries upstream does not write keep the caller's values, as upstream's
    /// `aDerivatives` does (a fresh `SmVector3d` array holds `SM_UNDEF_DOUBLE`).
    ///
    /// # Errors
    ///
    /// As [`Self::evaluate_step_at`]; `InvalidInput` when `d` is too short.
    fn evaluate_step_at_into(
        &self,
        k: &Kernel,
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
            ));
        }

        // locals
        let mut uv = uv;
        let r_o = self.position.origin();
        let r_x = self.position.x_axis();
        let r_y = self.position.y_axis();
        let s_z = self.position.z_axis();
        let min_highest = hu.min(hv);

        // per SMLib practice, clamp out of bounds UV points
        if !self.base.is_out_of_bounds_enabled() && !self.anal_uv_domain.contains_point(uv, 0.0) {
            uv = self.anal_uv_domain.clamp_point(uv);
        }

        // the generator with the surface's out-of-bounds flag
        let gen_own = self.gen()?;
        let tmp = gen_with_out_of_bounds(gen_own, self.base.is_out_of_bounds_enabled());
        let gen = tmp.as_ref().unwrap_or(gen_own);

        // evaluate expensive trigonometric functions
        let cos_u = det::cos(uv.x * PI / 180.0);
        let sin_u = det::sin(uv.x * PI / 180.0);

        let pv_eval = gen_evaluate_step(k, gen, uv.y, min_highest)?;
        let pv = |i: usize| pv_eval.get(i).copied().unwrap_or(Vec3::UNDEF);

        let p = pv(0) - r_o;
        let px = p.dot(r_x);
        let py = p.dot(r_y);
        let pz = p.dot(s_z);

        let n = (hu + 1) * (hv + 1);
        let d = d
            .get_mut(..n)
            .ok_or_else(|| SolidError::invalid_input(OP_EVAL_STEP, "derivative array too short"))?;
        let mut set = |i: usize, v: Vec3| {
            if let Some(slot) = d.get_mut(i) {
                *slot = v;
            }
        };

        // evaluate position
        set(
            0,
            r_o + (cos_u * px + -sin_u * py) * r_x + (sin_u * px + cos_u * py) * r_y + pz * s_z,
        );

        // 1st U and V derivatives
        if hu >= 1 {
            set(
                hv + 1,
                (-sin_u * px + -cos_u * py) * r_x + (cos_u * px + -sin_u * py) * r_y,
            );
        }
        if hv >= 1 {
            let (a, b) = (pv(1).dot(r_x), pv(1).dot(r_y));
            set(
                1,
                (cos_u * a + -sin_u * b) * r_x
                    + (sin_u * a + cos_u * b) * r_y
                    + pv(1).dot(s_z) * s_z,
            );
        }
        // cross derivative dUV
        if hu >= 1 && hv >= 1 && min_highest >= 2 {
            let (a, b) = (pv(1).dot(r_x), pv(1).dot(r_y));
            set(
                hv + 2,
                (-sin_u * a + -cos_u * b) * r_x + (cos_u * a + -sin_u * b) * r_y,
            );
        }

        //  cross derivative dUVV
        if hu >= 1 && hv >= 2 && min_highest >= 3 {
            let (a, b) = (pv(2).dot(r_x), pv(2).dot(r_y));
            set(
                hv + 3,
                (-sin_u * a + -cos_u * b) * r_x + (cos_u * a + -sin_u * b) * r_y,
            );
        }

        // 2nd U and V derivatives
        if hu >= 2 {
            set(
                2 * hv + 2,
                (-cos_u * px + sin_u * py) * r_x + (-sin_u * px + -cos_u * py) * r_y,
            );
        }
        if hv >= 2 {
            let (a, b) = (pv(2).dot(r_x), pv(2).dot(r_y));
            set(
                2,
                (cos_u * a + -sin_u * b) * r_x
                    + (sin_u * a + cos_u * b) * r_y
                    + pv(2).dot(s_z) * s_z,
            );
        }

        // cross derivative dUUV
        if hu >= 2 && hv >= 1 && min_highest >= 3 {
            let (a, b) = (pv(1).dot(r_x), pv(1).dot(r_y));
            set(
                2 * hv + 3,
                (-cos_u * a + sin_u * b) * r_x + (-sin_u * a + -cos_u * b) * r_y,
            );
        }
        // 3rd U and V derivatives
        if hu >= 3 {
            set(
                3 * hv + 3,
                (sin_u * px + cos_u * py) * r_x + (-cos_u * px + sin_u * py) * r_y,
            );
        }
        if hv >= 3 {
            let (a, b) = (pv(3).dot(r_x), pv(3).dot(r_y));
            set(
                3,
                (cos_u * a + -sin_u * b) * r_x
                    + (sin_u * a + cos_u * b) * r_y
                    + pv(3).dot(s_z) * s_z,
            );
        }

        // The formulas above are per radian; STEP U is in degrees.
        scale_step_angular_derivatives(d, hu, hv, true, false)?;
        Ok(())
    }

    /// The point at the STEP parameters `uv` (`EvaluateSTEPPoint`: [`Self::evaluate_step`]
    /// without derivatives).
    ///
    /// # Errors
    ///
    /// Those of [`Self::evaluate_step`].
    fn evaluate_step_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        first(&self.evaluate_step(k, uv, 0, 0)?)
    }

    /// [`Self::evaluate_step_point`] without the (unused) kernel, for the [`Surface`]
    /// dispatch.
    fn evaluate_step_point_at(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        first(&self.evaluate_step_at(k, uv, 0, 0)?)
    }
}

/// A copy of `generator` rotated by `angle_deg` about the axis of `position` (the body of
/// [`SurfOfRevolution::create_generator_from_angle`], on borrowed fields).
fn generator_rotated_by(
    k: &Kernel,
    generator: &Curve,
    position: &Axis2Placement,
    angle_deg: f64,
) -> Result<Curve> {
    // copy the current GenCurve
    let mut new_curve = generator.copy(k)?;

    // when rotating the genCurve
    if angle_deg.abs() > EFF_ZERO {
        // define the rotation matrix
        let mut rf = Axis2Placement::IDENTITY;
        rf.rotate_about_axis_at_point(angle_deg * PI / 180.0, position.origin(), position.z_axis());

        // rotate the GenCurve Copy
        new_curve.transform(k, &rf, None)?;
    }
    Ok(new_curve)
}
