// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_surface::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry5::nurbs::b_spline_surface::p2::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_surface::p2::*;
use crate::methods::*;

use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::Curve as SmCurve;
use crate::curve::curve::CurveKind;
use crate::curve::iso_curve::IsoCurve;
use crate::error::nurbs::BSplineFailure;
use crate::error::{ignore_status, ignored, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::object::NotifyOperation;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::{Kernel, WorkCounters};
use crate::math::{EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::{
    BSplineCurve, ControlPointForm, CurveCanonical, NurbCircleParam,
};
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::geom::Rectangle;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::nurbs_crv::crv_point_by_insertion;
use crate::nurbs::nurbs_srf::{is_nsrf_degenerate, split_srf};
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_tool::p1::{extract_iso_crv, extract_patch, ISO_MULT_ABOVE_DEGREE};
use crate::surface::plane::Plane;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::surface::surface::Surface;

use super::p1::{
    BSplineSurface, BSplineSurfaceForm, BoundingBoxRequest, CanonicalSurfaceData, SurfParamType,
};

/// Methods of [`BSplineSurface`] that need more than its own crate has.
pub trait BSplineSurfaceInGeometry8Part2: Sized {
    fn create_surf_of_revolution_with_line_vector(
        k: &Kernel,
        gen_curve: &BSplineCurve,
        gen_line_vector: Option<Vec3>,
        origin: Point3,
        axis_dir: Vec3,
        angle_span_deg: f64,
        swap_uv: bool,
        opt_sweep_curve: Option<&SmCurve>,
    ) -> Result<Self>;
}

impl BSplineSurfaceInGeometry8Part2 for BSplineSurface {
    /// [`Self::create_surf_of_revolution`] of a generator that may be an `SmLine`
    /// (`CreateSurfOfRevolution` with `pGenCurve->GetType() == SmLine_TYPE`):
    /// `gen_line_vector` is the line's `GetLineVector()` (`None` for any other
    /// generator). When it is parallel to the axis within `0.001` degrees (a
    /// cylinder) and no sweep curve is given, the sweep circle is reparametrised with
    /// arc length.
    ///
    /// # Errors
    ///
    /// Those of [`Self::create_surf_of_revolution`] and of the circle's arc length
    /// reparametrisation.
    fn create_surf_of_revolution_with_line_vector(
        k: &Kernel,
        gen_curve: &BSplineCurve,
        gen_line_vector: Option<Vec3>,
        origin: Point3,
        axis_dir: Vec3,
        angle_span_deg: f64,
        swap_uv: bool,
        opt_sweep_curve: Option<&SmCurve>,
    ) -> Result<Self> {
        // unitized rotation axis (`SER(sAxisDir.Unitize())`: the exact status)
        let axis_dir = axis_dir.unitize().map_err(|_| unitize_status())?;

        // GenCurve locals
        let crv_ivl = gen_curve.natural_interval();
        let gen = gen_curve.canonical()?;
        let crv_deg = gen.degree;
        let crv_ctrl_pts = &gen.control_points;
        let is_gen_crv_rational = !gen.weights.is_empty();

        // Sweep direction locals
        let mut cir_deg = 0usize;
        let mut cir_knots: Vec<f64> = Vec::new();
        let mut cir_knot_mult: Vec<usize> = Vec::new();
        let mut cir_weights: Vec<f64> = Vec::new();
        let mut cir_ivl = Extent1d::new();
        let mut num_cir_ctrl_pts = 0usize;
        let mut knot_type = gen.knot_type;

        // A generator control point on the revolution axis can still carry O(eps * max_radius)
        // radial rounding (for example a semicircle of radius 10000 has |cos(270 deg)| * R ~=
        // 1.84e-12 even when its south pole sits at the world origin). Scaling by only
        // `pnt.max_dimension()` shrinks the on-axis threshold to 1e-12 there, turning the pole
        // into an inverted micro-circle (#30032). Using the IEEE-754 construction/projection
        // rounding bound `8 * eps * max_radius` (Higham 2002 §3.1, Theorem 3.1) rather than
        // `EFF_ZERO * max_radius` keeps the threshold identical to upstream up to R ~= 562 and
        // ~560x tighter above it, preserving genuine small off-axis rows in mixed-radius
        // generators (e.g. r = 5e-5 alongside r = 1e8).
        let max_radius = crv_ctrl_pts.iter().fold(0.0_f64, |acc, &p| {
            let v = p - origin;
            let radial = (v - v.dot(axis_dir) * axis_dir).length();
            if radial.is_finite() {
                acc.max(radial)
            } else {
                acc
            }
        });
        let pole_round_tol = 8.0 * f64::EPSILON * max_radius;

        // when given an option SweepCurve
        if let Some(sweep) = opt_sweep_curve {
            // use it to specify the sweep curve parameters
            let (c, ivl) = sweep_circle(sweep)?;
            cir_deg = c.degree;
            cir_knot_mult = c.knot_multiplicities;
            cir_knots = c.knots;
            knot_type = c.knot_type;
            cir_weights = c.weights;
            num_cir_ctrl_pts = c.control_points.len();
            cir_ivl = ivl;
        } else {
            // Rotate each control point about the axis to get a circle: find the first
            // non-degenerate one to size the circles' control points and knots
            for &pnt in crv_ctrl_pts {
                let scaled_zero = (EFF_ZERO * (1.0 + pnt.max_dimension())).max(pole_round_tol);

                // Get sPnt/RotationAxis Distance
                let mut x_vec = pnt - origin;
                let t = x_vec.dot(axis_dir);
                let center = origin + t * axis_dir;
                x_vec = pnt - center;
                let radius = x_vec.length();

                // skip points on the rotation axis
                if radius < scaled_zero {
                    continue;
                }

                // create circle segment for this point's rotational sweep
                // (operator/, not the guarded operator/= of the loop below)
                let x_unit = x_vec / radius;
                let y_vec = axis_dir.cross(x_unit);
                let ref_frame = Axis2Placement::new(center, x_unit, y_vec);
                let mut cir = BSplineCurve::create_circle_segment_tol(
                    3,
                    &ref_frame,
                    radius,
                    0.0,
                    angle_span_deg,
                    NurbCircleParam::Quadratic,
                    crate::nurbs::crv_basic::CONIC_ANGLE_TOL_DEG,
                )?;

                // If we have a cylinder, reparametrize it with arc length
                if let Some(line_vec) = gen_line_vector {
                    if line_vec.is_parallel_to(axis_dir, 0.001) {
                        cir.reparametrize_with_arc_length()?;
                    }
                }

                // get the sweep circle parameters
                let c = cir.canonical()?;
                cir_deg = c.degree;
                cir_knot_mult = c.knot_multiplicities;
                cir_knots = c.knots;
                knot_type = c.knot_type;
                cir_weights = c.weights;
                num_cir_ctrl_pts = c.control_points.len();
                cir_ivl = cir.natural_interval();

                // quit after 1st controlPoint not on rotation axis
                break;
            }
        }

        // quit when all GenCurve ControlPoints are on rotation vector
        if num_cir_ctrl_pts == 0 {
            return Err(SolidError::b_spline(
                OP_REV,
                BSplineFailure::GeneratorOnAxis,
            ));
        }

        // For every ControlPoint in the output Surface, build a sweep circle.
        let mut ctrl_pts: Vec<Point3> = Vec::new();
        let mut weights: Vec<f64> = Vec::new();
        for (j, &pnt) in crv_ctrl_pts.iter().enumerate() {
            let scaled_zero = (EFF_ZERO * (1.0 + pnt.max_dimension())).max(pole_round_tol);

            // Calculate this sweep circles new controlPoint weights
            for ii in 0..num_cir_ctrl_pts {
                let mut weight = *cir_weights.get(ii).ok_or_else(|| {
                    SolidError::invalid_input(OP_REV, "sweep circle without weights")
                })?;
                if is_gen_crv_rational {
                    weight *= *gen.weights.get(j).ok_or_else(|| {
                        SolidError::invalid_input(OP_REV, "generator weight missing")
                    })?;
                }
                weights.push(weight);
            }

            // get sweep radius for this ControlPoint
            let mut x_vec = pnt - origin;
            let t = x_vec.dot(axis_dir);
            let center = origin + t * axis_dir;
            x_vec = pnt - center;
            let radius = x_vec.length();

            // when radius is zero - make all controlPoints for this sweep circle the same
            if radius < scaled_zero {
                // Add this control point lNumCirCtrlPts times
                for _ in 0..num_cir_ctrl_pts {
                    ctrl_pts.push(pnt);
                }
                continue;
            }

            // build sweep circle for this control point and add its control points
            // to newSurface ControlPoint array
            let cir_ctrl_pts = if let Some(sweep) = opt_sweep_curve {
                // copy, scale, and move sweep circle to desired location: this lets
                // the sweep curve specify the sweep parameterization of the surface
                let CurveKind::Ellipse(sweep_ellipse) = sweep.kind() else {
                    return Err(SolidError::invalid_input(
                        OP_REV,
                        "the sweep curve is not an SmCircle",
                    ));
                };
                let mut cir = sweep_ellipse.clone();

                // set up transformation from GivenSweepCurve to needed SweepCurve
                let sweep_radius = sweep_ellipse.radius();
                let sweep_frame = sweep_ellipse.position();
                let origin_of_sweep = sweep_frame.origin();
                let mut scale = radius / sweep_radius;

                // Check for inverted circle.  [B505] This creates a transform with a
                // negative scale, which creates an SmCircle with a negative radius. That
                // works though, and the circle is transient (only its control points
                // are used).
                if x_vec.dot(sweep_frame.x_axis()) < 0.0 {
                    scale *= -1.0;
                }

                // = -dScale * rOrigin + sCenter (translate to the current origin)
                let move_vec = (-scale) * origin_of_sweep + center;
                let mut move_frame = Axis2Placement::IDENTITY;
                move_frame.translate(move_vec);
                // (the status is ignored upstream: SmEllipse::Transform refuses a scale
                // below SM_EFF_ZERO before changing anything, so the copy is used as it is)
                ignore_status(cir.transform(k, &move_frame, Some(Vec3::new(scale, scale, scale))))?;
                cir.base().polygon(&cir.base().natural_interval())?
            } else {
                // generate a sweep circle from scratch
                x_vec /= radius; // Unitize.
                                 // (`SER(sYVec.Unitize())`: the exact status)
                let y_vec = axis_dir
                    .cross(x_vec)
                    .unitize()
                    .map_err(|_| unitize_status())?;
                let ref_frame = Axis2Placement::new(center, x_vec, y_vec);
                let cir = BSplineCurve::create_circle_segment_tol(
                    3,
                    &ref_frame,
                    radius,
                    0.0,
                    angle_span_deg,
                    NurbCircleParam::Quadratic,
                    crate::nurbs::crv_basic::CONIC_ANGLE_TOL_DEG,
                )?;
                cir.polygon(&cir.natural_interval())?
            };
            let take = cir_ctrl_pts.get(..num_cir_ctrl_pts).ok_or_else(|| {
                SolidError::invalid_input(OP_REV, "sweep circle polygon too short")
            })?;
            ctrl_pts.extend_from_slice(take);
        }

        // create the rotational BSplineSurface
        let surf_form = BSplineSurfaceForm::SurfOfRevolution;
        let uv_domain =
            Extent2d::from_bounds(crv_ivl.min(), cir_ivl.min(), crv_ivl.max(), cir_ivl.max());

        let mut new_surface = if swap_uv {
            // UV params are already set for SwapUV - just build the BSpline
            Self::create_canonical(&CanonicalSurfaceData {
                u_degree: crv_deg,
                v_degree: cir_deg,
                control_points: &ctrl_pts,
                form: surf_form,
                u_multiplicities: &gen.knot_multiplicities,
                v_multiplicities: &cir_knot_mult,
                u_knots: &gen.knots,
                v_knots: &cir_knots,
                knot_type,
                weights: Some(&weights),
                uv_domain: Some(uv_domain),
            })?
        } else {
            // SwapUV is not set - Transpose Weights and control points arrays
            transpose(&mut ctrl_pts, num_cir_ctrl_pts);
            transpose(&mut weights, num_cir_ctrl_pts);
            let trans_domain = Extent2d::from_bounds(
                uv_domain.min().y,
                uv_domain.min().x,
                uv_domain.max().y,
                uv_domain.max().x,
            );
            // then build the BSpline
            Self::create_canonical(&CanonicalSurfaceData {
                u_degree: cir_deg,
                v_degree: crv_deg,
                control_points: &ctrl_pts,
                form: surf_form,
                u_multiplicities: &cir_knot_mult,
                v_multiplicities: &gen.knot_multiplicities,
                u_knots: &cir_knots,
                v_knots: &gen.knots,
                knot_type,
                weights: Some(&weights),
                uv_domain: Some(trans_domain),
            })?
        };

        // set form factor
        new_surface.set_b_spline_surface_form(BSplineSurfaceForm::SurfOfRevolution);
        Ok(new_surface)
    }
}
