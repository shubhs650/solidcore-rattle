// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::cone::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::cone::p1::*;
pub(crate) use ::solidcore_geometry6::surface::cone::p1::*;
use crate::methods::*;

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

/// The cone's `ConvertUVFromNURBSToSTEP` on its base parts (the virtual the
/// inherited `UpdateAnalyticalDomain` calls); see [`Cone::convert_uv_from_nurbs_to_step`].
pub fn cone_convert_uv_from_nurbs_to_step(
    rev: &SurfOfRevolution,
    inside_out: bool,
    k: &Kernel,
    nurbs_uv: Point2,
) -> Result<Point2> {
    Ok(cone_convert_uv_from_nurbs_to_step_exact(rev, inside_out, k, nurbs_uv)?.0)
}

/// [`cone_convert_uv_from_nurbs_to_step`] with the polar converter's exactness: `false`
/// where the sweep angle is not a closed form's.
pub(crate) fn cone_convert_uv_from_nurbs_to_step_exact(
    rev: &SurfOfRevolution,
    inside_out: bool,
    k: &Kernel,
    nurbs_uv: Point2,
) -> Result<(Point2, bool)> {
    let (sweep, height) = if rev.swap_uv {
        (nurbs_uv.y, nurbs_uv.x)
    } else {
        (nurbs_uv.x, nurbs_uv.y)
    };

    // convert sweep coordinate
    let circle = rev
        .polar_curve()
        .ok_or_else(|| SolidError::surface(OP_TO_STEP, SurfaceFailure::NoPolarConverter))?;
    let (x, exact) = rev.polar.convert_to_polar_parameter(k, circle, sweep)?;
    let y = cone_height_from_nurbs(rev, inside_out, height)?;
    Ok((Point2::new(x, y), exact))
}

/// The cone's `CreateIsoParametricCurve` on its base parts (the virtual the
/// inherited NURB rebuild calls).
pub fn cone_iso_curve(
    rev: &SurfOfRevolution,
    inside_out: bool,
    k: &Kernel,
    surf_param: SurfParamType,
    iso_parameter: f64,
    domain: Option<&Extent2d>,
    uv_iso_curve: bool,
) -> Result<RevolutionIsoCurve> {
    // get the BSplineCurve
    let iso = rev.base.create_iso_parametric_curve(
        k,
        surf_param,
        iso_parameter,
        IsoCurveOptions {
            domain: domain.copied(),
            uv_iso_curve,
        },
    )?;

    // low work - when curve is degenerate don't bother making a circle or line
    if iso.curve.is_degenerate(k, EFF_ZERO, None)? {
        return Ok(RevolutionIsoCurve {
            curve: Curve::from(iso.curve),
            max_gap_3d: iso.max_gap_3d,
            uv_iso_curve: iso.uv_iso_curve,
        });
    }
    let iso_curve = &iso.curve;

    // Step Isoparameter direction
    let step_param = if rev.swap_uv {
        if surf_param == SurfParamType::U {
            SurfParamType::V
        } else {
            SurfParamType::U
        }
    } else {
        surf_param
    };

    // Cone locals
    let cone_origin = rev.position.origin();
    let cone_x_axis = rev.position.x_axis();
    let cone_y_axis = rev.position.y_axis();
    let cone_z_axis = rev.position.z_axis();

    // Nurb Surface size - trimmed to optional domain
    let nurb_domain = rev.base.natural_uv_domain();
    let nurb_span_size = if surf_param == SurfParamType::U {
        let min_y = domain.map_or_else(|| nurb_domain.min().y, |d| d.min().y);
        let max_y = domain.map_or_else(|| nurb_domain.max().y, |d| d.max().y);
        max_y - min_y
    } else {
        let min_x = domain.map_or_else(|| nurb_domain.min().x, |d| d.min().x);
        let max_x = domain.map_or_else(|| nurb_domain.max().x, |d| d.max().x);
        max_x - min_x
    };

    // pIsoCurve Sample Points - watch for reversed linear isoCurves (statuses ignored
    // upstream, whose points would then be uninitialised)
    let nurb_ivl = iso_curve.natural_interval();
    let (min_point, max_point) = if inside_out && step_param == SurfParamType::U {
        let max_point = iso_curve.evaluate_point(nurb_ivl.min())?;
        let min_point = iso_curve.evaluate_point(nurb_ivl.max())?;
        (min_point, max_point)
    } else {
        let min_point = iso_curve.evaluate_point(nurb_ivl.min())?;
        let max_point = iso_curve.evaluate_point(nurb_ivl.max())?;
        (min_point, max_point)
    };
    let mid_point = iso_curve.evaluate_point(nurb_ivl.mid())?;

    let scaled_zero = EFF_ZERO
        * (1.0
            + max3(
                min_point.max_dimension(),
                mid_point.max_dimension(),
                cone_origin.max_dimension(),
            ));

    // branch on direction to make and return a circle or a line
    let curve = if step_param == SurfParamType::V {
        // constant V, varying U is a circle

        // Offset vector = projection of MidPoint onto cone ZAxis (averaged)
        let offset_mid = (mid_point - cone_origin).dot(cone_z_axis);
        let offset_min = (min_point - cone_origin).dot(cone_z_axis);
        let offset_max = (max_point - cone_origin).dot(cone_z_axis);
        let offset = (offset_mid + offset_min + offset_max) / 3.0;

        // Center = O + offset * Z
        let center = cone_origin + offset * cone_z_axis;
        let start_vec = min_point - center;
        let end_vec = max_point - center;

        // Get isoCurve analytic domain (SetMinMax's status is ignored: a reversed
        // pair leaves the "inside out" init)
        let mut anal_interval = Extent1d::new();
        if let Some(_dom) = domain {
            // let Ivl = angles (deg) to min/max points measured in circle coordinate
            // system (statuses ignored upstream; a failed angle is 0)
            let z_axis = cone_z_axis;
            let angle_min_rad =
                ignored(z_axis.ccw_angle_between(cone_x_axis, start_vec))?.unwrap_or(0.0);
            let angle_max_rad =
                ignored(z_axis.ccw_angle_between(cone_x_axis, end_vec))?.unwrap_or(0.0);
            let angle_min_deg = angle_min_rad * 180.0 / PI;
            let mut angle_max_deg = angle_max_rad * 180.0 / PI;
            if angle_max_deg < angle_min_deg
                || (is_zero(angle_max_deg - angle_min_deg) && !is_zero(nurb_span_size))
            {
                angle_max_deg += 360.0;
            }
            let _ = anal_interval.set_min_max(angle_min_deg, angle_max_deg);
        } else {
            // let anlytic interval = cone sweep interval
            let _ =
                anal_interval.set_min_max(rev.anal_uv_domain.min().x, rev.anal_uv_domain.max().x);
        }

        // radius = averaged length of the point to center vectors
        let radius_min = start_vec.length();
        let radius_mid = (mid_point - center).length();
        let radius_max = end_vec.length();
        let radius = (radius_min + radius_mid + radius_max) / 3.0;

        // create the circle using the isoCurve parameterization
        let circle = Ellipse::new_circle(
            k,
            center,
            cone_x_axis,
            cone_y_axis,
            anal_interval,
            radius,
            &EllipseOptions {
                dim: 3,
                nurb: Some(iso_curve),
                inside_out: false,
            },
        )?;
        Curve::from(circle)
    } else {
        // contant U, varying V is a line

        // direction and scale
        let mut line_vec = max_point - min_point;
        let length = line_vec.length();
        if length < scaled_zero {
            return Err(SolidError::surface(
                OP_ISO,
                SurfaceFailure::DegenerateIsoCurve,
            ));
        }
        let scale = length / line_vec.dot(cone_z_axis);
        line_vec /= length;

        // Get isoCurve analytic domain (SetMinMax's status is ignored)
        let mut anal_interval = Extent1d::new();
        if domain.is_none() {
            // let anlytic interval = cone linear interval
            let _ =
                anal_interval.set_min_max(rev.anal_uv_domain.min().y, rev.anal_uv_domain.max().y);
        } else {
            // let Ivl = heights to min/max points
            let min_height = (min_point - cone_origin).dot(cone_z_axis);
            let max_height = (max_point - cone_origin).dot(cone_z_axis);
            let _ = anal_interval.set_min_max(min_height, max_height);
        }

        // pick StartPoint to set IsoCurveMinPoint = StartPoint + sAnalIvl.GetMin() * dScale * dVec
        let start_point = min_point - scale * anal_interval.min() * line_vec;

        // allocate the line - with analytic domain
        let mut line = Line::bounded(
            start_point,
            line_vec,
            &anal_interval,
            &BoundedLineOptions {
                scale,
                dim: 3,
                nurb: Some(iso_curve),
                inside_out,
            },
        );

        // set pLine Nurb domain (status ignored)
        ignore_status(line.edit_parameterization(&nurb_ivl))?;
        Curve::from(line)
    };
    Ok(RevolutionIsoCurve {
        curve,
        max_gap_3d: iso.max_gap_3d,
        uv_iso_curve: iso.uv_iso_curve,
    })
}

/// Methods of [`Cone`] that need more than its own crate has.
pub trait ConeInGeometry8: Sized {
    fn make_nurb(&mut self, k: &Kernel) -> Result<()>;
    fn create_iso_parametric_curve(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
        domain: Option<&Extent2d>,
        uv_iso_curve: bool,
    ) -> Result<RevolutionIsoCurve>;
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2>;
    fn convert_uv_from_nurbs_to_step_exact(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
    ) -> Result<(Point2, bool)>;
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec3>>;
    fn evaluate_rows(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>>;
    fn evaluate_upper_into(
        &self,
        k: &Kernel,
        uv: Point2,
        order: usize,
        flags: EvaluateFlags,
        out: &mut [[Vec3; 4]; 4],
    ) -> Result<()>;
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    fn transform_notifying(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        opt_scale: Option<Vec3>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()>;
}

impl ConeInGeometry8 for Cone {
    /// Makes the NURB (the inherited `SmSurfOfRevolution::MakeNurb`), its polar
    /// converter rebuilt with the cone's iso curves.
    ///
    /// # Errors
    ///
    /// Those of `SmSurfOfRevolution::MakeNurb`.
    fn make_nurb(&mut self, k: &Kernel) -> Result<()> {
        let inside_out = self.inside_out;
        self.rev
            .make_nurb_with_sweep_params_using(k, None, &|s, k, p, t| {
                Ok(cone_iso_curve(s, inside_out, k, p, t, None, false)?.curve)
            })
    }

    /// The iso-parametric curve at the NURB parameter `iso_parameter` in `surf_param`'s
    /// direction (`CreateIsoParametricCurve`): the B-spline extraction of the base
    /// surface ([`crate::nurbs::b_spline_surface::BSplineSurface::create_iso_parametric_curve`], trimmed to `domain`,
    /// with its UV line when `uv_iso_curve`), kept when degenerate, else replaced by
    /// the circle (sweep direction) or line (linear direction) with that NURB. The
    /// circle's centre and radius average the curve's start, middle and end points; its
    /// angular domain is the STEP sweep, or with `domain` the angles of its end points.
    /// The line's height domain is the STEP one, or with `domain` the heights of its
    /// end points; its NURB keeps the curve's interval.
    ///
    /// # Errors
    ///
    /// `SM_ERR_INVALID_INPUT` for a line shorter than the scaled zero; those of the
    /// extraction, the point evaluations and the circle.
    fn create_iso_parametric_curve(
        &self,
        k: &Kernel,
        surf_param: SurfParamType,
        iso_parameter: f64,
        domain: Option<&Extent2d>,
        uv_iso_curve: bool,
    ) -> Result<RevolutionIsoCurve> {
        cone_iso_curve(
            &self.rev,
            self.inside_out,
            k,
            surf_param,
            iso_parameter,
            domain,
            uv_iso_curve,
        )
    }

    /// The STEP parameters of the NURB parameters `nurbs_uv`
    /// (`ConvertUVFromNURBSToSTEP`): the inverse of
    /// [`Self::convert_uv_from_step_to_nurbs`].
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without polar curve; those of the polar conversion.
    fn convert_uv_from_nurbs_to_step(&self, k: &Kernel, nurbs_uv: Point2) -> Result<Point2> {
        cone_convert_uv_from_nurbs_to_step(&self.rev, self.inside_out, k, nurbs_uv)
    }

    /// [`Self::convert_uv_from_nurbs_to_step`] with the polar converter's exactness.
    ///
    /// # Errors
    ///
    /// Those of [`Self::convert_uv_from_nurbs_to_step`].
    fn convert_uv_from_nurbs_to_step_exact(
        &self,
        k: &Kernel,
        nurbs_uv: Point2,
    ) -> Result<(Point2, bool)> {
        cone_convert_uv_from_nurbs_to_step_exact(&self.rev, self.inside_out, k, nurbs_uv)
    }

    /// The point and derivatives at the NURB parameters `uv` (`Evaluate`): the
    /// derivatives of the base NURB (when any is asked for), with the point replaced
    /// by the STEP evaluation when the parameters convert. Laid out `[D, Dv, .., Du,
    /// Duv, .., Duu, ..]` (`(hu + 1) * (hv + 1)` entries, index `i * (hv + 1) + j`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the NURB evaluation fails.
    fn evaluate(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec3>> {
        Ok(self.evaluate_rows(k, uv, hu, hv, flags)?.concat())
    }

    /// [`Self::evaluate`] as `D[i][j]` rows: exactly `hu + 1` rows of `hv + 1` entries
    /// (the base evaluation's rows, zero-padded), so a caller wanting rows does not
    /// flatten and re-split them.
    ///
    /// # Errors
    ///
    /// As [`Self::evaluate`].
    fn evaluate_rows(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        flags: EvaluateFlags,
    ) -> Result<Vec<Vec<Vec3>>> {
        // when asked for derivatives - pass the call along to base class (which
        // rejects orders above NL_MAXDER before anything is allocated here)
        let mut d = if hu > 0 || hv > 0 {
            match self.rev.base.evaluate(uv, hu, hv, flags) {
                Ok(mut rows) => {
                    rows.truncate(hu + 1);
                    rows.resize_with(hu + 1, Vec::new);
                    for row in &mut rows {
                        row.truncate(hv + 1);
                        row.resize(hv + 1, Vec3::ZERO);
                    }
                    rows
                }
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(e) => {
                    return Err(Failure::new(OP_EVAL, SurfaceFailure::NurbEvaluationFailed)
                        .caused_by(e)
                        .into_error())
                }
            }
        } else {
            vec![vec![Vec3::ZERO]]
        };

        // use the step position for tighter tolerances (statuses only select it)
        if let Some(step_uv) = ignored(self.convert_uv_from_nurbs_to_step(k, uv))? {
            if let Some(p) = ignored(self.evaluate_step_point(step_uv))? {
                if let Some(slot) = d.first_mut().and_then(|row| row.first_mut()) {
                    *slot = p;
                }
            }
        }
        Ok(d)
    }

    /// Zero-allocation upper-triangular evaluation (`D[i][j]` for `i + j <= order`,
    /// `order <= 3`, `flags.only_upper_half == true`), bit-for-bit identical to
    /// [`Cone::evaluate_rows`].
    fn evaluate_upper_into(
        &self,
        k: &Kernel,
        uv: Point2,
        order: usize,
        flags: EvaluateFlags,
        out: &mut [[Vec3; 4]; 4],
    ) -> Result<()> {
        if order > 0 {
            match self.rev.base.evaluate_upper_into(uv, order, flags, out) {
                Ok(()) => {}
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(e) => {
                    return Err(Failure::new(OP_EVAL, SurfaceFailure::NurbEvaluationFailed)
                        .caused_by(e)
                        .into_error())
                }
            }
        } else {
            *out = [[Vec3::ZERO; 4]; 4];
        }
        if let Some(step_uv) = ignored(self.convert_uv_from_nurbs_to_step(k, uv))? {
            if let Some(p) = ignored(self.evaluate_step_point(step_uv))? {
                out[0][0] = p;
            }
        }
        Ok(())
    }

    /// The point at the NURB parameters `uv` (`EvaluatePoint`): the STEP point of the
    /// converted parameters.
    ///
    /// # Errors
    ///
    /// Those of [`Self::convert_uv_from_nurbs_to_step`].
    fn evaluate_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        // convert to STEP parameter
        let step_uv = self.convert_uv_from_nurbs_to_step(k, uv)?;

        // pass the call along
        self.evaluate_step_point(step_uv)
    }

    /// [`Cone::transform`] with the edit notifications of the base surface of revolution's NURB transform sent through
    /// `notify`.
    ///
    /// # Errors
    ///
    /// Those of [`Cone::transform`] and of `notify`.
    fn transform_notifying(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        opt_scale: Option<Vec3>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO)
            && opt_scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        // Check input and get scaling value - allow only uniform scaling.
        let mut scale = 1.0;
        if let Some(s) = opt_scale {
            if !are_same(s.x, s.y) || !are_same(s.x, s.z) || s.x < EFF_ZERO {
                // Unable to scale analytical surfaces non-uniformly
                return Err(SolidError::surface(
                    OP_TRANSFORM,
                    SurfaceFailure::ScaleNotUniform,
                ));
            }
            scale = s.x;
        }

        // finish the call in the parent function (status ignored upstream), whose
        // polar-converter rebuild reaches the cone's iso curves (the virtual
        // CreateIsoParametricCurve)
        let inside_out = self.inside_out;
        ignore_status(self.rev.transform_using(
            k,
            rotate_n_move,
            opt_scale,
            &|s, k, p, t| Ok(cone_iso_curve(s, inside_out, k, p, t, None, false)?.curve),
            notify,
        ))?;

        // update cone size
        self.base_radius *= scale;

        // Our analytical v-domain is a linear distance, so we have to scale it.
        if (scale - 1.0).abs() > EFF_ZERO {
            // Scale it about v==0: that's where the base is.
            let mut domain_v = self.rev.anal_uv_domain.v_interval();
            domain_v.scale(scale);
            self.rev.anal_uv_domain.set_v_interval(&domain_v);
        }

        // change the GenCurve so that it shares the same analytic domain as the
        // height domain and has a LineScale determined by the semi-angle
        let v_ivl = self.rev.anal_uv_domain.v_interval();
        let semi_angle_deg = self.semi_angle_deg;
        if let Some(CurveKind::Line(gen_line)) = self.rev.gen_curve.as_mut().map(Curve::kind_mut) {
            let mut scaled_zero = EFF_ZERO * (1.0 + v_ivl.length());
            // (WR-713: also when the transform scales: an interval whose ends are both
            // infinite parameters keeps its length (`Extent1d::scale` leaves them), so
            // upstream left the scaled line's speed, and the generator's parameter was no
            // longer the height (an unbounded cylinder, or a cone whose apex lies beyond
            // the infinite parameter: its apex parameter off by the scale))
            if (scale - 1.0).abs() > EFF_ZERO
                || !are_same_to_tol(
                    v_ivl.length(),
                    gen_line.step_interval().length(),
                    scaled_zero,
                )
            {
                let angle_rad = deg2rad(semi_angle_deg);
                let speed = 1.0 / det::cos(angle_rad);
                let line_scale = gen_line.line_scale();
                scaled_zero = EFF_ZERO * (1.0 + line_scale);
                if !are_same_to_tol(line_scale, speed, scaled_zero) {
                    // Don't call SetCanonical: that recreates m_pNurb.
                    gen_line.set_line_scale(speed);
                    gen_line.set_analytic_domain(v_ivl);
                }
            } else {
                // (Not upstream, #3386: a rigid motion rebuilt the generator's step from
                // its moved ends, which rounds by an ulp of the distance moved, so a cone
                // moved 1e5 away kept a speed 1.8e-11 off 1/cos of its half angle and
                // failed "Bad Cone Line Scale". `Line::transform` still does so for a line
                // used only between its steps 0 and 1 (tangency-labs/solidcraft#34135). A
                // speed off by more than the check's own rounding term is the semi-angle's
                // again; the domain already has the height domain's length.)
                let speed = 1.0 / det::cos(deg2rad(semi_angle_deg));
                let line_scale = gen_line.line_scale();
                if !are_same_to_tol(line_scale, speed, EFF_ZERO * (1.0 + line_scale)) {
                    gen_line.set_line_scale(speed);
                }
            }
        }
        Ok(())
    }
}
