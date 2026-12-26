// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve_n_lib` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::nurbs::b_spline_curve_n_lib::*;
pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve_n_lib::*;
pub(crate) use ::solidcore_geometry4::nurbs::b_spline_curve_n_lib::*;
pub(crate) use ::solidcore_geometry6::nurbs::b_spline_curve_n_lib::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::error::nurbs::BSplineFailure;
use crate::error::{nurbs::NurbsFailure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::tol::{
    are_same_to_tol, map_to_1d, zone_tol_3d, ScaledZero, SmallTopoType, ZONE_TOL_3D,
};
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{min2, EFF_ZERO};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_adv::p1::{Continuity, CurveEnd, BARE_FLAG_REASON};
use crate::nurbs::crv_adv::p2::{Closure, ConstrainedEnds, UnboundedEval};
use crate::nurbs::crv_approx::{
    approx_circ_arc_with_crv_data, approx_nurbs_with_non_rat_crv, calc_num_cpts_to_approx_arc,
    CircArcData,
};
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::crv_fit::p2::interp;
use crate::nurbs::crv_fit::p3::{
    approx_closed_conditions, interp_first_derivs, interp_high_derivs, interp_high_derivs_params,
    interp_knots_and_tangents, EndTangents, ParamSource, VectorKind,
};
use crate::nurbs::crv_fit::p4::approx_end_derivs;
use crate::nurbs::crv_geom::ToleranceKind;
use crate::nurbs::crv_tool::p2::{make_compatible_adj_knots, make_compatible_knot_tol};
use crate::nurbs::geom::{normalize, PI};
use crate::nurbs::knots::{Side, MAX_DEGREE};
use crate::nurbs::math::{translate_sum2_pts, CPoint, MODEL_TOL, NOW, NOZ};
use crate::nurbs::nurbs_crv::{copy_nurb_curve, crv_trim, is_ncrv_degenerate, to_euclid};
use crate::nurbs::spiral::{approx_spiral, Hand, SpiralSpec};
use crate::surface::surface::p2::{drop_vectors, SurfaceEvaluate};

/// `SmCurve::ApproximateLength` of `curve` over `interval` with `samples` samples.
fn approximate_length(
    k: &Kernel,
    curve: &BSplineCurve,
    interval: &Extent1d,
    samples: usize,
) -> Result<f64> {
    Ok(crate::curve::curve::p2::approximate_length(k, curve, interval, samples, false)?.0)
}

/// `SmSurface::LocalPointSolve(domain, SM_SO_MINIMIZE, point, guess, found, sol)`:
/// whether an answer was found, the solution value and the parameters of
/// `sol.m_vStart`.
fn surface_local_point_solve<S: SurfaceEvaluate>(
    k: &Kernel,
    surface: &S,
    domain: &Extent2d,
    point: Point3,
    guess: Vec2,
) -> Result<(bool, f64, Vec2)> {
    surface.local_point_solve_minimize(k, domain, point, guess)
}

/// `SmSurface::Evaluate(uv, 1, 1, TRUE, TRUE, TRUE, vals)`: `vals[i][j]` is the
/// derivative `i` times in `u` and `j` times in `v`.
fn surface_evaluate<S: SurfaceEvaluate>(
    k: &Kernel,
    surface: &S,
    uv: Vec2,
) -> Result<[[Vec3; 2]; 2]> {
    let d = surface.evaluate(
        k,
        uv,
        1,
        1,
        EvaluateFlags {
            only_upper_half: true,
            ..EvaluateFlags::default()
        },
    )?;
    let at = |i: usize, j: usize| -> Result<Vec3> {
        d.get(i)
            .and_then(|r| r.get(j))
            .copied()
            .ok_or_else(|| invalid(OP_THROUGH, "short surface evaluation"))
    };
    // [1][1] is not computed (upper half only): upstream leaves it untouched
    Ok([[at(0, 0)?, at(0, 1)?], [at(1, 0)?, Vec3::UNDEF]])
}

// ---- SmBSplineCurve methods -----------------------------------------------------------

/// Methods of [`BSplineCurve`] that need more than its own crate has.
pub trait BSplineCurveInGeometry9Part3: Sized {
    fn set_intersection_curve_through_point<S: SurfaceEvaluate>(
        &mut self,
        k: &Kernel,
        new_knot: &mut f64,
        through: Point3,
        tangent: Option<Vec3>,
        uv_curves: &mut [Self],
        surfaces: &[S],
        uv_points: &[Option<Vec2>],
        min_span_percent: f64,
    ) -> Result<bool>;
}

impl BSplineCurveInGeometry9Part3 for BSplineCurve {
    /// Makes a piecewise C0 cubic intersection curve interpolate `through` (with
    /// `tangent`, or its current tangent there) at about the parameter `*new_knot`,
    /// editing the matching UV trim curves on `surfaces` the same way
    /// (`SetIntersectionCurveThroughPoint`); `*new_knot` becomes the parameter used.
    /// Returns whether the curves were modified. `uv_points[i]` is the UV point of
    /// `through` on `surfaces[i]`, or `None` to project it; spans shorter than
    /// `min_span_percent` of the span are not created (an existing knot moves).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a curve that is not a cubic intersection approximation, a point off its
    /// surface, or a failed projection or knot insertion; `InvalidInput` for array
    /// lengths that do not match the curves; [`SolidError::Unported`] (see the module
    /// deviations).
    fn set_intersection_curve_through_point<S: SurfaceEvaluate>(
        &mut self,
        k: &Kernel,
        new_knot: &mut f64,
        through: Point3,
        tangent: Option<Vec3>,
        uv_curves: &mut [Self],
        surfaces: &[S],
        uv_points: &[Option<Vec2>],
        min_span_percent: f64,
    ) -> Result<bool> {
        const OP: &str = OP_THROUGH;

        // check state - Quit if the curve is not a piecewise C0, degree 3 curve
        if !is_intersector_approx(self)? {
            return Err(SolidError::b_spline(
                OP,
                BSplineFailure::NotIntersectionCurve,
            ));
        }

        // locals
        let interval = self.natural_interval();
        let uv_curve_count = uv_curves.len();
        let mut case: i64;
        let mut i_spn1: usize;
        let i_spn2: usize;
        let (degree, m_knots, mut pu) = {
            let crv = nurb_of(self, OP)?;
            (crv.degree(), crv.m(), crv.knots().to_vec())
        };

        // Find the target span containing or nearest to dNewKnot
        if *new_knot < interval.min() {
            i_spn1 = degree;
            case = 1;
        } else if *new_knot > interval.max() {
            i_spn1 = m_knots
                .checked_sub(degree + 1)
                .ok_or_else(|| invalid(OP, "knot vector too short"))?;
            case = 8;
        } else {
            // find the knot span, multiplicity, and nearest distance for dNewKnot
            // (the status is ignored upstream)
            let crv = nurb_of(self, OP)?;
            let kv = crv.knot_vector()?;
            i_spn1 = kv
                .find_span_and_mult(degree, *new_knot, Side::Left)
                .map_or(0, |(s, _)| s);
            case = 4;
        }

        // get the target span's size
        let u_s1 = knot_at(&pu, i_spn1, OP)?;
        let u_s1p = knot_at(&pu, i_spn1 + 1, OP)?;
        let span_interval = Extent1d::from_min_max(u_s1, u_s1p);
        let span_size = u_s1p - u_s1;

        // find the closest span boundary to dNewKnot,
        // boundary outward tangent vector, and displacement vector
        let mut near_knot_point = [Vec3::UNDEF; 2];
        let min_dist;
        let top_node;
        if (*new_knot - u_s1).abs() < (*new_knot - u_s1p).abs() {
            min_dist = (*new_knot - u_s1).abs();
            near_knot_point = eval2(self, u_s1, true, near_knot_point);
            near_knot_point[1] = -near_knot_point[1];
            top_node = false;
        } else {
            min_dist = (*new_knot - u_s1p).abs();
            near_knot_point = eval2(self, u_s1p, true, near_knot_point);
            top_node = true;
        }
        near_knot_point[1] = near_knot_point[1].unitize_or_z();
        let disp_vec = through - near_knot_point[0];

        // get span distance and 3d distance from nearest knot to through point
        let span_length = approximate_length(k, self, &span_interval, 5)?;
        let proj_dist_3d = near_knot_point[1].dot(disp_vec);

        // Use existing knots when adding a new knot would create a too small internal segment
        let move_knot = (min_dist / span_size < min_span_percent)
            && (proj_dist_3d > -0.01 * span_length)
            && (proj_dist_3d < 0.01);

        // classify the dNewKnot value into one of the cases
        let last_span = m_knots
            .checked_sub(degree + 1)
            .ok_or_else(|| invalid(OP, "knot vector too short"))?;
        case = if case == 1 && move_knot {
            2
        } else if case == 4 && move_knot && i_spn1 == degree && !top_node {
            3
        } else if case == 4 && move_knot && i_spn1 == last_span && top_node {
            6
        } else if case == 4 && move_knot {
            5
        } else if case == 8 && move_knot {
            7
        } else {
            case
        };

        // handle special case 5 when moving the bottom knot
        if case == 5 && !top_node {
            // move iSpn1 pointer down one interval
            i_spn1 = i_spn1
                .checked_sub(degree)
                .ok_or_else(|| invalid(OP, "span index out of range"))?;
        }

        // prepare a 3 point ThroughPoint array
        let mut pos_tang = [Vec3::UNDEF; 8];
        let new_tangent_index: usize;
        let mut uv_pos_tang = vec![Vec2::UNDEF; UV_VEC_COUNT * uv_curve_count];
        let scale1: f64;
        let scale2: f64;
        let mut param_array = [0.0; 3];
        let ku = |i: usize| knot_at(&pu, i, OP);

        match case {
            1 => {
                let add_knot = ku(i_spn1)?
                    + (ku(i_spn1 + 1)? - ku(i_spn1)?) * (ku(i_spn1)? - *new_knot)
                        / (ku(i_spn1 + 1)? - *new_knot);
                *new_knot = ku(i_spn1)?;

                param_array[0] = *new_knot; // to interpolate crThrough3dPoint
                param_array[1] = add_knot; // to interpolate current endPoint
                param_array[2] = ku(i_spn1 + 1)?;

                // scale CP spacing in 1st seg by ratio of segment sizes
                scale1 = (param_array[1] - param_array[0]) / (param_array[2] - param_array[1]);
                scale2 = 1.0;
                i_spn2 = i_spn1;

                pos_tang[0] = through;
                new_tangent_index = 1;
                [pos_tang[2], pos_tang[3]] =
                    eval2(self, param_array[0], true, [pos_tang[2], pos_tang[3]]);
                [pos_tang[4], pos_tang[5]] =
                    eval2(self, param_array[2], false, [pos_tang[4], pos_tang[5]]);
            }
            2 | 3 => {
                *new_knot = ku(i_spn1)?;
                param_array[0] = *new_knot;
                param_array[1] = ku(i_spn1 + 1)?;
                param_array[2] = param_array[1]; // unused - but initialized

                // scale CP spacing by change in arc length
                scale1 = (span_length - proj_dist_3d) / span_length;
                scale2 = 1.0;
                i_spn2 = i_spn1;

                pos_tang[0] = through;
                new_tangent_index = 1;
                [pos_tang[2], pos_tang[3]] =
                    eval2(self, param_array[1], false, [pos_tang[2], pos_tang[3]]);
                pos_tang[4] = pos_tang[2];
                pos_tang[5] = pos_tang[3];
            }
            4 => {
                param_array[0] = ku(i_spn1)?;
                param_array[1] = *new_knot;
                param_array[2] = ku(i_spn1 + 1)?;

                // scale CP spacing by parameter ratios
                scale1 = (param_array[1] - param_array[0]) / (param_array[2] - param_array[0]);
                scale2 = (param_array[2] - param_array[1]) / (param_array[2] - param_array[0]);
                i_spn2 = i_spn1;

                [pos_tang[0], pos_tang[1]] =
                    eval2(self, param_array[0], true, [pos_tang[0], pos_tang[1]]);
                pos_tang[2] = through;
                new_tangent_index = 3;
                [pos_tang[4], pos_tang[5]] =
                    eval2(self, param_array[2], false, [pos_tang[4], pos_tang[5]]);
            }
            5 => {
                param_array[0] = ku(i_spn1)?;
                param_array[1] = *new_knot;
                param_array[2] = ku(i_spn1 + 1 + degree)?;

                // scale CP spacing by change in param length
                scale1 = (param_array[1] - param_array[0]) / (ku(i_spn1 + 1)? - ku(i_spn1)?);
                scale2 = (param_array[2] - param_array[1])
                    / (ku(i_spn1 + 1 + degree)? - ku(i_spn1 + 1)?);
                i_spn2 = i_spn1 + degree;

                [pos_tang[0], pos_tang[1]] =
                    eval2(self, param_array[0], true, [pos_tang[0], pos_tang[1]]);
                pos_tang[2] = through;
                new_tangent_index = 3;
                [pos_tang[4], pos_tang[5]] =
                    eval2(self, param_array[2], false, [pos_tang[4], pos_tang[5]]);
            }
            6 | 7 => {
                *new_knot = ku(i_spn1 + 1)?;
                param_array[0] = ku(i_spn1)?;
                param_array[1] = *new_knot;
                param_array[2] = param_array[1]; // unused - but initialized

                // scale CP spacing by change in arc length
                scale1 = (span_length + proj_dist_3d) / span_length;
                scale2 = 1.0;
                i_spn2 = i_spn1;

                [pos_tang[0], pos_tang[1]] =
                    eval2(self, param_array[0], true, [pos_tang[0], pos_tang[1]]);
                pos_tang[2] = through;
                new_tangent_index = 3;
                pos_tang[4] = pos_tang[0];
                pos_tang[5] = pos_tang[1];
            }
            // case 8: the classification above leaves only the cases 1 to 8
            _ => {
                let add_knot = ku(i_spn1)?
                    + (ku(i_spn1 + 1)? - ku(i_spn1)?) * (ku(i_spn1)? - *new_knot)
                        / (ku(i_spn1 + 1)? - *new_knot);
                *new_knot = ku(i_spn1 + 1)?;

                param_array[0] = ku(i_spn1)?;
                param_array[1] = add_knot; // to interpolate current endPoint
                param_array[2] = *new_knot; // to interpolate crThrough3dPoint

                // scale CP spacing in 1st seg by ratio of segment sizes
                scale1 = 1.0;
                scale2 = (param_array[2] - param_array[1]) / (param_array[1] - param_array[0]);
                i_spn2 = i_spn1;

                [pos_tang[0], pos_tang[1]] =
                    eval2(self, param_array[0], true, [pos_tang[0], pos_tang[1]]);
                [pos_tang[2], pos_tang[3]] =
                    eval2(self, param_array[2], true, [pos_tang[2], pos_tang[3]]);
                pos_tang[4] = through;
                new_tangent_index = 5;
            }
        }

        // set the tangent value for the through point
        if let Some(t) = tangent {
            *pos_tang
                .get_mut(new_tangent_index)
                .ok_or_else(|| invalid(OP, "tangent index out of range"))? = t;
        } else {
            // current Tangent value at param value - allow OutOfBounds evaluations
            let saved = self.out_of_bounds_enabled;
            self.out_of_bounds_enabled = true;
            [pos_tang[6], pos_tang[7]] = eval2(self, *new_knot, true, [pos_tang[6], pos_tang[7]]);
            self.out_of_bounds_enabled = saved;
            *pos_tang
                .get_mut(new_tangent_index)
                .ok_or_else(|| invalid(OP, "tangent index out of range"))? = pos_tang[7];
        }

        // normalize the 3 tangent vectors (must have been initialised if unused)
        pos_tang[1] = pos_tang[1].unitize_or_z();
        pos_tang[3] = pos_tang[3].unitize_or_z();
        pos_tang[5] = pos_tang[5].unitize_or_z();

        // get the control point spacing for the segments being modified
        let lo1 = i_spn1
            .checked_sub(degree)
            .ok_or_else(|| invalid(OP, "span index out of range"))?;
        let lo2 = i_spn2
            .checked_sub(degree)
            .ok_or_else(|| invalid(OP, "span index out of range"))?;
        let (orig_cp_spacing1, orig_cp_spacing2) = {
            let pw = nurb_of(self, OP)?.cpts();
            (
                control_point_spacing(cpt_at(pw, lo1, OP)?, cpt_at(pw, lo1 + 1, OP)?),
                control_point_spacing(cpt_at(pw, lo2, OP)?, cpt_at(pw, lo2 + 1, OP)?),
            )
        };

        // UVCurve, segment2 spacing memory
        let mut uv_cp_spacing1: Vec<f64> = Vec::new();
        let mut uv_cp_spacing2: Vec<f64> = Vec::new();

        // for all UVCurves - set sUVPosTang array values
        for ii in 0..uv_curve_count {
            let off = UV_VEC_COUNT * ii;
            let uv_curve = uv_curves
                .get(ii)
                .ok_or_else(|| invalid(OP, "uv curve index out of range"))?;
            let surface = surfaces
                .get(ii)
                .ok_or_else(|| invalid(OP, "fewer surfaces than uv curves"))?;
            let uv_point = vec_at(uv_points, ii, OP)?;

            // for all three points
            let mut jj = 0usize;
            while jj < 3 {
                let param_jj = vec_at(&param_array, jj, OP)?;
                let pos_jj = vec_at(&pos_tang, 2 * jj, OP)?;
                let tan_jj = vec_at(&pos_tang, 2 * jj + 1, OP)?;
                // get Surface1 UV point - either as given or by projection
                let uv_slot = if let (true, Some(uv)) = (param_jj == *new_knot, uv_point) {
                    uv
                } else {
                    // evaluate UVCurve1 to get guess point for upcoming projection
                    // (the status is ignored upstream)
                    let guess_3d = uv_curve.evaluate_point(param_jj).unwrap_or(Vec3::UNDEF);

                    // project 3dPoint (sPosTang[2*jj]) to Surface1 near sUVGuessPoint
                    let guess = Vec2::new(guess_3d.x, guess_3d.y);
                    let domain = surface.natural_uv_domain_with_nurb(k)?;
                    let (_found, sol_value, sol_params) =
                        surface_local_point_solve(k, surface, &domain, pos_jj, guess)?;

                    // check and store the Surface1 answer
                    if sol_value > ON_SURFACE {
                        return Err(SolidError::b_spline(
                            OP,
                            BSplineFailure::PointOffSurface {
                                residual: sol_value,
                                tolerance: ON_SURFACE,
                            },
                        ));
                    }
                    sol_params
                };
                *uv_pos_tang
                    .get_mut(off + 2 * jj)
                    .ok_or_else(|| invalid(OP, "uv index out of range"))? = uv_slot;

                // get Surface values at UVpoints
                let vals = surface_evaluate(k, surface, uv_slot)?;

                // project unit 3D vector onto Surface plane
                let dropped = surface_drop_vector(vals[1][0], vals[0][1], tan_jj)?;

                // unitize the vector (a failed Unitize leaves it unchanged)
                let tan_slot = uv_pos_tang
                    .get_mut(off + 2 * jj + 1)
                    .ok_or_else(|| invalid(OP, "uv index out of range"))?;
                *tan_slot = dropped.unitize().unwrap_or(dropped);

                // get the control point spacing for the segments being modified
                let pw_uv = nurb_of(uv_curve, OP)?.cpts();
                uv_cp_spacing1.push(control_point_spacing(
                    cpt_at(pw_uv, lo1, OP)?,
                    cpt_at(pw_uv, lo1 + 1, OP)?,
                ));
                uv_cp_spacing2.push(control_point_spacing(
                    cpt_at(pw_uv, lo2, OP)?,
                    cpt_at(pw_uv, lo2 + 1, OP)?,
                ));

                // some cases only use two points
                if jj == 1 && (case == 2 || case == 3 || case == 6 || case == 7) {
                    jj += 1;
                }
                jj += 1;
            }
        }

        // modify the knot vector so that dNewKnot is the interpolating parameter
        let modified_curve = true;

        // new curves for cases 1, 4, 8 (the control points are edited there)
        let mut new_crv: Option<Curve> = None;
        let mut new_uv_crv: Vec<Curve> = Vec::new();

        match case {
            2 | 3 => {
                // move start Interval end-point params to dNewKnot
                let first = if i_spn1 == degree {
                    0
                } else {
                    i_spn1 + 1 - degree
                };
                for ii in first..=i_spn1 {
                    *pu.get_mut(ii)
                        .ok_or_else(|| invalid(OP, "knot index out of range"))? = *new_knot;
                    for uv_curve in uv_curves.iter_mut() {
                        let u = uv_curve.nurb_mut(OP)?.knots_mut();
                        *u.get_mut(ii)
                            .ok_or_else(|| invalid(OP, "knot index out of range"))? = *new_knot;
                    }
                }
                self.nurb_mut(OP)?.knots_mut().copy_from_slice(&pu);
            }
            5..=7 => {
                // move end Interval end-point params to dNewKnot
                let last = if i_spn1 == last_span {
                    i_spn1 + degree + 1
                } else {
                    i_spn1 + degree
                };
                let mut ii = last;
                while ii > i_spn1 {
                    *pu.get_mut(ii)
                        .ok_or_else(|| invalid(OP, "knot index out of range"))? = *new_knot;
                    for uv_curve in uv_curves.iter_mut() {
                        let u = uv_curve.nurb_mut(OP)?.knots_mut();
                        *u.get_mut(ii)
                            .ok_or_else(|| invalid(OP, "knot index out of range"))? = *new_knot;
                    }
                    ii -= 1;
                }
                self.nurb_mut(OP)?.knots_mut().copy_from_slice(&pu);
            }
            _ => {
                // cases 1, 4, 8: insert a new knot at 1st span's dParamArray[1] mid-point
                let crv = nurb_of(self, OP)?;
                new_crv = Some(
                    crv.insert_knot(param_array[1], degree)
                        .map_err(SolidError::nurbs_routine(OP))?,
                );
                for uv_curve in uv_curves.iter() {
                    let uvc = nurb_of(uv_curve, OP)?;
                    new_uv_crv.push(
                        uvc.insert_knot(param_array[1], degree)
                            .map_err(SolidError::nurbs_routine(OP))?,
                    );
                }
            }
        }

        // get the control point locations - for the first segment
        let mut p_1 = pos_tang[0];
        let mut p_4 = pos_tang[2];

        // scale mid ControlPoint spacing
        let mut d_1 = pos_tang[1] * orig_cp_spacing1 * scale1;
        let mut d_2 = pos_tang[3] * orig_cp_spacing1 * scale1;

        // mid-ControlPoint positions
        let mut p_2 = p_1 + d_1;
        let mut p_3 = p_4 - d_2;

        {
            let pw = match new_crv.as_mut() {
                Some(c) => c.cpts_mut(),
                None => self.nurb_mut(OP)?.cpts_mut(),
            };
            *cpt_mut(pw, lo1, OP)? = CPoint::new(p_1.x, p_1.y, p_1.z, NOW);
            *cpt_mut(pw, lo1 + 1, OP)? = CPoint::new(p_2.x, p_2.y, p_2.z, NOW);
            *cpt_mut(pw, lo1 + 2, OP)? = CPoint::new(p_3.x, p_3.y, p_3.z, NOW);
            *cpt_mut(pw, lo1 + 3, OP)? = CPoint::new(p_4.x, p_4.y, p_4.z, NOW);
        }

        // Do the same for every UVCurve
        for ii in 0..uv_curve_count {
            let off = UV_VEC_COUNT * ii;
            let puv_1 = vec_at(&uv_pos_tang, off, OP)?;
            let puv_4 = vec_at(&uv_pos_tang, off + 2, OP)?;
            let sp1 = vec_at(&uv_cp_spacing1, ii, OP)?;

            // scale UVCurve mid-CP spacing same as 3d curve
            let duv_1 = vec_at(&uv_pos_tang, off + 1, OP)? * sp1 * scale1;
            let duv_2 = vec_at(&uv_pos_tang, off + 3, OP)? * sp1 * scale1;

            // mid-ControlPoint positions
            let puv_2 = puv_1 + duv_1;
            let puv_3 = puv_4 - duv_2;

            let pw = if new_uv_crv.is_empty() {
                uv_curves
                    .get_mut(ii)
                    .ok_or_else(|| invalid(OP, "uv curve index out of range"))?
                    .nurb_mut(OP)?
                    .cpts_mut()
            } else {
                new_uv_crv
                    .get_mut(ii)
                    .ok_or_else(|| invalid(OP, "uv curve index out of range"))?
                    .cpts_mut()
            };
            let z_val = cpt_at(pw, lo1, OP)?.z;
            *cpt_mut(pw, lo1, OP)? = CPoint::new(puv_1.x, puv_1.y, z_val, NOW);
            *cpt_mut(pw, lo1 + 1, OP)? = CPoint::new(puv_2.x, puv_2.y, z_val, NOW);
            *cpt_mut(pw, lo1 + 2, OP)? = CPoint::new(puv_3.x, puv_3.y, z_val, NOW);
            *cpt_mut(pw, lo1 + 3, OP)? = CPoint::new(puv_4.x, puv_4.y, z_val, NOW);
        }

        // for all cases which require updating the control points for a 2nd segment
        if case == 1 || case == 4 || case == 5 || case == 8 {
            // get the control point locations - for the 2nd segment
            p_1 = pos_tang[2];
            p_4 = pos_tang[4];

            // scale mid-ControlPoint spacing
            d_1 = pos_tang[3] * orig_cp_spacing2 * scale2;
            d_2 = pos_tang[5] * orig_cp_spacing2 * scale2;

            // mid-ControlPoint positions
            p_2 = p_1 + d_1;
            p_3 = p_4 - d_2;

            {
                let pw = match new_crv.as_mut() {
                    Some(c) => c.cpts_mut(),
                    None => self.nurb_mut(OP)?.cpts_mut(),
                };
                *cpt_mut(pw, lo1 + 4, OP)? = CPoint::new(p_2.x, p_2.y, p_2.z, NOW);
                *cpt_mut(pw, lo1 + 5, OP)? = CPoint::new(p_3.x, p_3.y, p_3.z, NOW);
                *cpt_mut(pw, lo1 + 6, OP)? = CPoint::new(p_4.x, p_4.y, p_4.z, NOW);
            }

            // Do the same for every UVCurve
            for ii in 0..uv_curve_count {
                let off = UV_VEC_COUNT * ii;
                let puv_1 = vec_at(&uv_pos_tang, off + 2, OP)?;
                let puv_4 = vec_at(&uv_pos_tang, off + 4, OP)?;
                let sp2 = vec_at(&uv_cp_spacing2, ii, OP)?;

                // scale mid CP spacing the same as the 3d curve
                let duv_1 = vec_at(&uv_pos_tang, off + 3, OP)? * sp2 * scale2;
                let duv_2 = vec_at(&uv_pos_tang, off + 5, OP)? * sp2 * scale2;

                // get mid-ControlPoint positions
                let puv_2 = puv_1 + duv_1;
                let puv_3 = puv_4 - duv_2;

                let pw = if new_uv_crv.is_empty() {
                    uv_curves
                        .get_mut(ii)
                        .ok_or_else(|| invalid(OP, "uv curve index out of range"))?
                        .nurb_mut(OP)?
                        .cpts_mut()
                } else {
                    new_uv_crv
                        .get_mut(ii)
                        .ok_or_else(|| invalid(OP, "uv curve index out of range"))?
                        .cpts_mut()
                };
                let z_val = cpt_at(pw, lo1 + 4, OP)?.z;
                *cpt_mut(pw, lo1 + 4, OP)? = CPoint::new(puv_2.x, puv_2.y, z_val, NOW);
                *cpt_mut(pw, lo1 + 5, OP)? = CPoint::new(puv_3.x, puv_3.y, z_val, NOW);
                *cpt_mut(pw, lo1 + 6, OP)? = CPoint::new(puv_4.x, puv_4.y, z_val, NOW);
            }
        }

        // for all cases which inserted knots: make the changes stick
        if let Some(c) = new_crv {
            self.swap_in_nurb(&c);
            for (uv_curve, c) in uv_curves.iter_mut().zip(new_uv_crv.iter()) {
                uv_curve.swap_in_nurb(c);
            }
        }

        Ok(modified_curve)
    }
}
