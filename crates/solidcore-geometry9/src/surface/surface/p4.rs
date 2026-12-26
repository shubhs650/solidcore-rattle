// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p4::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p4::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p4::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::evaluate_geometric as curve_evaluate_geometric;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError, SM_ERR};
use crate::geom::assert_array::labels::{EDGE_TYPE, FACE_TYPE};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    circle_coplanar_circle_intersect_in_contact, line_coplanar_circle_intersect_distinct,
    line_point_distance, vec_lin_comb_two_vectors, CircleCircle,
};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{compute_jacobian, EvalNFunctions};
use crate::geom::matrix::Matrix;
use crate::geom::solution_array::{
    ObjectKind, OperandObject, Solution, SolutionArray, SolutionEnd, SolutionObject, MAX_TREES,
};
use crate::geom::tol::contact_tol_3d;
use crate::geom::vector3d::{asin, sqrt as sm_sqrt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{
    Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_PARAM, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI,
    UNDEF_DOUBLE,
};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use crate::surface::surface_point_solve::p3::{BoundedPointSolve, EmptyAnswer};

use super::p1::get_surface_cache;
use super::p1::{
    evaluate_1st_derivatives, evaluate_2nd_derivatives, evaluate_directional_derivs,
    evaluate_normal_section, zone_tol_3d, CsIntersectEnfo, CsNormalizeEnfo, SsNormalizeEnfo,
    SsiNormalizeEnfo, SspIntersectEnfo,
};
use super::p2::{
    convert_to_parameter_delta, evaluate_geometric, LocalSurfaceType, SurfaceEval, SurfaceKind,
    TsectCurveType,
};
use super::Surface;

impl EvalNFunctions for SspIntersectEnfo<'_> {
    /// `Evaluate`: true when both surface points lie on the plane and coincide.
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        check_len(x, f, 4, OP_SSP_INTERSECT)?;
        let (Some(&u1), Some(&v1), Some(&u2), Some(&v2)) =
            (x.first(), x.get(1), x.get(2), x.get(3))
        else {
            return Err(SolidError::surface(
                OP_SSP_INTERSECT,
                SurfaceFailure::Defect {
                    why: "the solver variables are fewer than the equations take, but check_len just required exactly that many",
                },
            ));
        };

        // get surface 3d points - with 1st derivatives
        let uv = Point2::new(u1, v1);
        let uv2 = Point2::new(u2, v2);
        let (s_f, duf, dvf) =
            evaluate_1st_derivatives(k, self.surface, uv, Side::Left, Side::Left)?;
        let (s_g, dug, dvg) =
            evaluate_1st_derivatives(k, self.other_surface, uv2, Side::Left, Side::Left)?;

        // pick the plane of this evaluation
        let temp_plane;
        let plane: &Plane = if self.steepest_descent {
            // plane = plane(surf1Point, surf2Point)
            let through = (s_f + s_g) / 2.0;
            let mut norm1 = duf.cross(dvf);
            let mut norm2 = dug.cross(dvg);
            if norm1.length_squared() < EFF_ZERO {
                norm1 = self
                    .surface
                    .evaluate_normal(k, uv, Side::Left, Side::Left)?;
            }
            if norm2.length_squared() < EFF_ZERO {
                norm2 = self
                    .other_surface
                    .evaluate_normal(k, uv2, Side::Left, Side::Left)?;
            }
            let plane_norm = norm1.cross(norm2);
            if plane_norm.length_squared() < EFF_ZERO_SQ {
                return Err(SolidError::surface(
                    OP_SSP_INTERSECT,
                    SurfaceFailure::ParallelNormals,
                ));
            }
            temp_plane = Plane::from_normal(through, plane_norm.unitize_or_z());
            &temp_plane
        } else {
            self.plane.ok_or_else(|| {
                SolidError::surface(
                    OP_SSP_INTERSECT,
                    SurfaceFailure::InputNotGiven {
                        what: SolveInput::Plane,
                    },
                )
            })?
        };

        // evaluate Plane derivatives
        let pe = plane.evaluate(Point2::new(0.0, 0.0), 1, 1, true)?;
        let h = nth(
            pe.first().map_or(&[][..], Vec::as_slice),
            0,
            OP_SSP_INTERSECT,
        )?;
        let duh = nth(
            pe.get(1).map_or(&[][..], Vec::as_slice),
            0,
            OP_SSP_INTERSECT,
        )?;
        let dvh = nth(
            pe.first().map_or(&[][..], Vec::as_slice),
            1,
            OP_SSP_INTERSECT,
        )?;

        // Utilize plane equation aX + bY + cZ + d = 0 in solver
        let abc = duh.cross(dvh).unitize()?;
        let d = -abc.dot(h);

        // if we have a zero length tangent then we must fail
        if duf.length_squared() < EFF_ZERO_SQ
            || dvf.length_squared() < EFF_ZERO_SQ
            || dug.length_squared() < EFF_ZERO_SQ
            || dvg.length_squared() < EFF_ZERO_SQ
        {
            return Err(SolidError::surface(
                OP_SSP_INTERSECT,
                SurfaceFailure::ZeroLengthTangent,
            ));
        }

        // get gap vector
        let diff: Vec3 = s_f - s_g;

        // evaluate F[3]
        let f3 = abc.dot(s_f) + d + abc.dot(s_g) + d;
        if let Some(slot) = f.get_mut(3) {
            *slot = f3;
        }

        // exit criteria - Surface points on plane and close to each other
        if diff.length_squared() < EFF_ZERO_SQ && f3 < EFF_ZERO {
            return Ok(true);
        }

        if let Some(jac) = jacobian {
            jac.set_at(0, 0, duf.x)?;
            jac.set_at(0, 1, dvf.x)?;
            jac.set_at(0, 2, -dug.x)?;
            jac.set_at(0, 3, -dvg.x)?;

            jac.set_at(1, 0, duf.y)?;
            jac.set_at(1, 1, dvf.y)?;
            jac.set_at(1, 2, -dug.y)?;
            jac.set_at(1, 3, -dvg.y)?;

            jac.set_at(2, 0, duf.z)?;
            jac.set_at(2, 1, dvf.z)?;
            jac.set_at(2, 2, -dug.z)?;
            jac.set_at(2, 3, -dvg.z)?;

            jac.set_at(3, 0, abc.dot(duf))?;
            jac.set_at(3, 1, abc.dot(dvf))?;
            jac.set_at(3, 2, abc.dot(dug))?;
            jac.set_at(3, 3, abc.dot(dvg))?;
        }

        // Compute function values (F[3] above)
        for (slot, value) in f.iter_mut().zip([diff.x, diff.y, diff.z]) {
            *slot = value;
        }

        Ok(false)
    }
}

impl EvalNFunctions for SsiNormalizeEnfo<'_> {
    /// `Evaluate`: never reports an answer found; the Jacobian is the finite
    /// difference one (upstream replaces its analytic one).
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        check_len(x, f, 4, OP_SSI_NORMALIZE)?;
        let (Some(&u1), Some(&v1), Some(&u2), Some(&v2)) =
            (x.first(), x.get(1), x.get(2), x.get(3))
        else {
            return Err(SolidError::surface(
                OP_SSI_NORMALIZE,
                SurfaceFailure::Defect {
                    why: "the solver variables are fewer than the equations take, but check_len just required exactly that many",
                },
            ));
        };

        let uv = Point2::new(u1, v1);
        let uv2 = Point2::new(u2, v2);
        let plane_norm = self.plane_normal;

        // Count only requests made by this residual, including finite-difference
        // residuals. Internal zero-tangent repairs are not solver requests.
        let derivatives = |surface: &Surface, uv| {
            #[cfg(feature = "test-support")]
            if let Some(sink) = self.request_sink {
                let mut counts = sink.get();
                counts[self.request_order] += 1;
                sink.set(counts);
            }
            // Retain the old request only in tests, to measure both orders through
            // the same residual and finite-difference Jacobian implementation.
            #[cfg(feature = "test-support")]
            if self.request_order == 2 {
                let d = evaluate_2nd_derivatives(k, surface, uv, Side::Left, Side::Left)?;
                return Ok((d.point, d.du, d.dv));
            }
            evaluate_1st_derivatives(k, surface, uv, Side::Left, Side::Left)
        };
        let (mut srf_point, du, dv) = derivatives(self.surface, uv)?;
        let (srf_point2, du2, dv2) = derivatives(self.other_surface, uv2)?;

        // if we have a zero length tangent then we must fail
        if du.length_squared() < EFF_ZERO_SQ
            || dv.length_squared() < EFF_ZERO_SQ
            || du2.length_squared() < EFF_ZERO_SQ
            || dv2.length_squared() < EFF_ZERO_SQ
        {
            return Err(SolidError::surface(
                OP_SSI_NORMALIZE,
                SurfaceFailure::ZeroLengthTangent,
            ));
        }

        // when the gap is small
        let mut gap: Vec3 = srf_point2 - srf_point;
        let tol = EFF_ZERO * 1000.0 * (1.0 + srf_point.max_dimension());
        if gap.length_squared() < tol {
            // translate one surface point by its normal and solve a little better
            let norm = self
                .surface
                .evaluate_normal(k, uv, Side::Left, Side::Left)?;
            let norm2 = self
                .other_surface
                .evaluate_normal(k, uv2, Side::Left, Side::Left)?;
            let ave_norm = if norm.dot(norm2) < 0.0 {
                (norm - norm2) / 2.0
            } else {
                (norm + norm2) / 2.0
            };
            // project AveNorm to Plane
            let move_in_plane = plane_norm.cross(ave_norm).cross(plane_norm);
            if norm.dot(gap) > 0.0 {
                srf_point -= move_in_plane;
                gap = srf_point2 - srf_point;
            } else {
                srf_point += move_in_plane;
                gap = srf_point2 - srf_point;
            }
        }

        // get surface normals
        let n = du.cross(dv);
        let n2 = du2.cross(dv2);

        // unitize surf1 Normal
        let mut nu = n;
        if nu.length_squared() < EFF_ZERO_SQ {
            nu = self
                .surface
                .evaluate_normal(k, uv, Side::Left, Side::Left)?;
            if nu.length_squared() < EFF_ZERO_SQ {
                return Err(SolidError::surface(
                    OP_SSI_NORMALIZE,
                    SurfaceFailure::NoNormal,
                ));
            }
        }
        let nu = nu.unitize_or_z();

        // unitize surf2 Normal (upstream evaluates it on the first surface)
        let mut n2u = n2;
        if n2u.length_squared() < EFF_ZERO_SQ {
            n2u = self
                .surface
                .evaluate_normal(k, uv2, Side::Left, Side::Left)?;
            if n2u.length_squared() < EFF_ZERO_SQ {
                return Err(SolidError::surface(
                    OP_SSI_NORMALIZE,
                    SurfaceFailure::NoNormal,
                ));
            }
        }
        let n2u = n2u.unitize_or_z();

        // Get two plane vectors equal to surf/plane intersection directions
        let v_1 = nu.cross(plane_norm);
        let v_2 = n2u.cross(plane_norm);

        // Compute function values
        set_all(
            f,
            &[
                v_1.dot(gap),
                v_2.dot(gap),
                srf_point.dot(plane_norm) + self.plane_d,
                srf_point2.dot(plane_norm) + self.plane_d,
            ],
        );

        if let Some(jac) = jacobian {
            // The analytic Jacobian upstream builds is overwritten by the finite
            // difference one over the natural domains of both surfaces.
            let dom = self.surface.natural_uv_domain_with_nurb(k)?;
            let dom2 = self.other_surface.natural_uv_domain_with_nurb(k)?;
            let domains = [
                dom.u_interval(),
                dom.v_interval(),
                dom2.u_interval(),
                dom2.v_interval(),
            ];
            let mut tmp_x = x.to_vec();
            let f_now = f.to_vec();
            compute_jacobian(self, &mut tmp_x, &f_now, jac, Some(&domains))?;
        }

        Ok(false)
    }
}

impl EvalNFunctions for SsNormalizeEnfo<'_> {
    /// `Evaluate`: never reports an answer found.
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        mut jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        // (the fork's `SER(Unitize)`: WR-663, tangency-labs/smlib 21dcf69)
        let directed = self.solver_operation == SolverOperation::Signed3dDirectedMinimize;
        let count = if directed { 5 } else { 4 };
        check_len(x, f, count, OP_SS_NORMALIZE)?;
        let (Some(&u1), Some(&v1), Some(&u2), Some(&v2)) =
            (x.first(), x.get(1), x.get(2), x.get(3))
        else {
            return Err(SolidError::surface(
                OP_SS_NORMALIZE,
                SurfaceFailure::Defect {
                    why: "the solver variables are fewer than the equations take, but check_len just required exactly that many",
                },
            ));
        };

        // Surf1Point and Surf2Point current solution values
        let uv1 = Point2::new(u1, v1);
        let uv2 = Point2::new(u2, v2);
        let d1 = evaluate_2nd_derivatives(k, self.surface, uv1, Side::Left, Side::Left)?;
        let d2 = evaluate_2nd_derivatives(k, self.other_surface, uv2, Side::Left, Side::Left)?;
        let (p1, s1u, s1v, s1uu, s1uv, s1vv) = (d1.point, d1.du, d1.dv, d1.duu, d1.duv, d1.dvv);
        let (p2, s2u, s2v, s2uu, s2uv, s2vv) = (d2.point, d2.du, d2.dv, d2.duu, d2.duv, d2.dvv);

        // if we have a zero length tangent then we must fail
        if s1u.length_squared() < EFF_ZERO_SQ
            || s1v.length_squared() < EFF_ZERO_SQ
            || s2u.length_squared() < EFF_ZERO_SQ
            || s2v.length_squared() < EFF_ZERO_SQ
        {
            return Err(SolidError::surface(
                OP_SS_NORMALIZE,
                SurfaceFailure::ZeroLengthTangent,
            ));
        }

        // when the gap is small
        let mut gap: Vec3 = p2 - p1;
        let tol = EFF_ZERO * 1000.0 * (1.0 + p1.max_dimension());
        if gap.length_squared() < tol {
            // translate one surface point by its normal and solve a little better
            let norm = if directed {
                nth(self.opt_vectors.unwrap_or(&[]), 0, OP_SS_NORMALIZE)?
            } else {
                self.surface
                    .evaluate_normal(k, uv1, Side::Left, Side::Left)?
            };
            gap = if norm.dot(gap) > 0.0 {
                p2 - (p1 - norm)
            } else {
                p2 - (p1 + norm)
            };
        }

        // Unitize S1u and S1v and get their derivatives.
        let s1u_unit = s1u.unitize()?;
        let s1u_unit_u = s1u.unitized_derivative(s1uu);
        let s1u_unit_v = s1u.unitized_derivative(s1uv);
        let s1v_unit = s1v.unitize()?;
        let s1v_unit_u = s1v.unitized_derivative(s1uv); // not the same as s1u_unit_v
        let s1v_unit_v = s1v.unitized_derivative(s1vv);

        if directed {
            if self.opt_vectors.unwrap_or(&[]).is_empty() {
                return Err(SolidError::surface(
                    OP_SS_NORMALIZE,
                    SurfaceFailure::InputNotGiven {
                        what: SolveInput::DirectionVector,
                    },
                ));
            }
            let dir = nth(self.opt_vectors.unwrap_or(&[]), 0, OP_SS_NORMALIZE)?;

            // Surf2 unit Normal and Normal derivatives
            let cross2 = s2u.cross(s2v);
            let cross2_u = s2u.derivative_of_cross_product(s2v, s2uu, s2uv);
            let cross2_v = s2u.derivative_of_cross_product(s2v, s2uv, s2vv);

            let n2 = cross2.unitize()?;
            let n2_u = cross2.unitized_derivative(cross2_u);
            let n2_v = cross2.unitized_derivative(cross2_v);

            if let Some(jac) = jacobian.as_deref_mut() {
                jac.set_at(0, 0, s1u_unit_u.dot(n2))?;
                jac.set_at(0, 1, s1u_unit_v.dot(n2))?;
                jac.set_at(0, 2, s1u_unit.dot(n2_u))?;
                jac.set_at(0, 3, s1u_unit.dot(n2_v))?;
                jac.set_at(0, 4, 0.0)?;

                jac.set_at(1, 0, s1v_unit_u.dot(n2))?;
                jac.set_at(1, 1, s1v_unit_v.dot(n2))?;
                jac.set_at(1, 2, s1v_unit.dot(n2_u))?;
                jac.set_at(1, 3, s1v_unit.dot(n2_v))?;
                jac.set_at(1, 4, 0.0)?;

                jac.set_at(2, 0, s1u.x)?;
                jac.set_at(2, 1, s1v.x)?;
                jac.set_at(2, 2, -s2u.x)?;
                jac.set_at(2, 3, -s2v.x)?;
                jac.set_at(2, 4, -dir.x)?;

                jac.set_at(3, 0, s1u.y)?;
                jac.set_at(3, 1, s1v.y)?;
                jac.set_at(3, 2, -s2u.y)?;
                jac.set_at(3, 3, -s2v.y)?;
                jac.set_at(3, 4, -dir.y)?;

                jac.set_at(4, 0, s1u.z)?;
                jac.set_at(4, 1, s1v.z)?;
                jac.set_at(4, 2, -s2u.z)?;
                jac.set_at(4, 3, -s2v.z)?;
                jac.set_at(4, 4, -dir.z)?;
            }

            // Compute function values
            let w = x.get(4).copied().unwrap_or(0.0);
            let vec: Vec3 = (p1 - p2) - w * dir;
            set_all(
                f,
                &[s1u_unit.dot(n2), s1v_unit.dot(n2), vec.x, vec.y, vec.z],
            );
        } else {
            // Unitize S2u and S2v and get their derivatives.
            let s2u_unit = s2u.unitize()?;
            let s2u_unit_u = s2u.unitized_derivative(s2uu);
            let s2u_unit_v = s2u.unitized_derivative(s2uv);
            let s2v_unit = s2v.unitize()?;
            let s2v_unit_u = s2v.unitized_derivative(s2uv); // not the same as s2u_unit_v
            let s2v_unit_v = s2v.unitized_derivative(s2vv);

            if let Some(jac) = jacobian {
                jac.set_at(0, 0, s1u_unit_u.dot(gap) - s1u_unit.dot(s1u))?;
                jac.set_at(0, 1, s1u_unit_v.dot(gap) - s1u_unit.dot(s1v))?;
                jac.set_at(0, 2, s1u_unit.dot(s2u))?;
                jac.set_at(0, 3, s1u_unit.dot(s2v))?;

                jac.set_at(1, 0, s1v_unit_u.dot(gap) - s1v_unit.dot(s1u))?;
                jac.set_at(1, 1, s1v_unit_v.dot(gap) - s1v_unit.dot(s1v))?;
                jac.set_at(1, 2, s1v_unit.dot(s2u))?;
                jac.set_at(1, 3, s1v_unit.dot(s2v))?;

                jac.set_at(2, 0, -s2u_unit.dot(s1u))?;
                jac.set_at(2, 1, -s2u_unit.dot(s1v))?;
                jac.set_at(2, 2, s2u_unit_u.dot(gap) + s2u_unit.dot(s2u))?;
                jac.set_at(2, 3, s2u_unit_v.dot(gap) + s2u_unit.dot(s2v))?;

                jac.set_at(3, 0, -s2v_unit.dot(s1u))?;
                jac.set_at(3, 1, -s2v_unit.dot(s1v))?;
                jac.set_at(3, 2, s2v_unit_u.dot(gap) + s2v_unit.dot(s2v))?;
                jac.set_at(3, 3, s2v_unit_v.dot(gap) + s2v_unit.dot(s2v))?;
            }

            // Compute function values
            set_all(
                f,
                &[
                    s1u_unit.dot(gap),
                    s1v_unit.dot(gap),
                    s2u_unit.dot(gap),
                    s2v_unit.dot(gap),
                ],
            );
        }

        Ok(false)
    }
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part11: Sized {
    fn create_seam_curve(
        &self,
        kernel: &Kernel,
        param: SurfParamType,
        known_closed: bool,
    ) -> Result<Option<CrvOnSurf>>;
    fn seam_ruling(
        &self,
        kernel: &Kernel,
        param: SurfParamType,
        seam: &CrvOnSurf,
    ) -> Result<Option<Curve>>;
    fn create_line_on_surf(
        &self,
        kernel: &Kernel,
        start_uv: Point2,
        end_uv: Point2,
    ) -> Result<CrvOnSurf>;
    fn global_point_solve_point_test_off_into<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        src_zone_tol_3d: f64,
        opt_target_distance: Option<f64>,
        requested: SolutionRequested,
        solutions: &mut SolutionArray<O>,
    ) -> Result<()>;
}

impl SurfaceInGeometry9Part11 for Surface {
    /// A 3d curve on the surface along its seam in direction `param` (`CreateSeamCurve`):
    /// `u` constant for [`SurfParamType::U`], else `v` constant; `None` when the surface
    /// is not closed in that direction. `known_closed` skips the closure test.
    ///
    /// # Errors
    ///
    /// Those of [`Surface::is_closed`], the surface's [`Surface::copy`] and the curve
    /// construction, including its documented geometry-nesting bound.
    fn create_seam_curve(
        &self,
        kernel: &Kernel,
        param: SurfParamType,
        known_closed: bool,
    ) -> Result<Option<CrvOnSurf>> {
        // locals
        let uv_domain = self.natural_uv_domain_with_nurb(kernel)?;
        let uv_min = uv_domain.min();
        let uv_max = uv_domain.max();
        let is_closed = known_closed || self.is_closed(kernel, &uv_domain, param, None, false)?.0;

        // When Surface closed
        if !is_closed {
            return Ok(None);
        }
        let (start, end) = if param == SurfParamType::U {
            // Build SeamConstU curve
            (
                Point3::new(uv_min.x, uv_min.y, 0.0),
                Point3::new(uv_min.x, uv_max.y, 0.0),
            )
        } else {
            // Build SeamConstV curve
            (
                Point3::new(uv_min.x, uv_min.y, 0.0),
                Point3::new(uv_max.x, uv_min.y, 0.0),
            )
        };
        let line = Line::from_points(start, end, 2); // Line Ivl:[0, 1]
        let seam = CrvOnSurf::new(
            kernel,
            Curve::from(line),
            self.clone_for_evaluation()?,
            Some(uv_domain),
            2,
        )?;
        Ok(Some(seam))
    }

    /// `seam`, this surface's seam in `param` ([`Surface::create_seam_curve`]), as a
    /// [`Line`] over the seam's interval when it is one, parameter for parameter; `None`
    /// otherwise.
    ///
    /// Not upstream: on a native cone or cylinder ([`SurfaceKind::Cone`]) a seam runs
    /// along the sweep, where the sweep angle is constant, and the cone's height is
    /// affine in its NURB's linear parameter (`cone_convert_uv_from_nurbs_to_step`). So
    /// the seam is the ruling between its two ends, at a parameter affine in the seam's.
    /// Any other surface, and a cone's direction that is not its sweep, has no ruling.
    ///
    /// # Errors
    ///
    /// Those of the seam's evaluation at its ends.
    fn seam_ruling(
        &self,
        kernel: &Kernel,
        param: SurfParamType,
        seam: &CrvOnSurf,
    ) -> Result<Option<Curve>> {
        // the seam is a ruling when its constant parameter is the cone's sweep: the NURB's
        // v when its UV are swapped (`SurfOfRevolution::swap_uv`), else its u
        let ruling = match self.kind() {
            SurfaceKind::Cone(cone) => (param == SurfParamType::V) == cone.rev.swap_uv(),
            _ => false,
        };
        let interval = seam.natural_interval();
        // `Line::from_points` is over [0, 1], the seam's interval (`create_seam_curve`'s
        // UV line), unless the two ends are one point, which a cone's height range is not
        if !(ruling && interval.min() == 0.0 && interval.max() == 1.0) {
            return Ok(None);
        }
        let start = seam.evaluate_point(kernel, interval.min())?;
        let end = seam.evaluate_point(kernel, interval.max())?;
        Ok(((end - start).length() > EFF_ZERO)
            .then(|| Curve::from(Line::from_points(start, end, 3))))
    }

    /// The line from `start_uv` to `end_uv` in the surface's parameter space, as a 3d
    /// curve on the surface (`CreateLineOnSurf`): a dimension-2 [`Line`] over `[0, 1]`
    /// on this surface, over its natural UV domain (owner flag 1: the line copied).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] (`SM_ERR_INVALID_INPUT`) when the points are not
    /// farther apart than `SM_EFF_ZERO_PARAM`; `SM_ERR` when either is outside the
    /// natural UV domain (by more than `SM_EFF_ZERO`); those of the domain, the
    /// surface copy and the curve construction.
    fn create_line_on_surf(
        &self,
        kernel: &Kernel,
        start_uv: Point2,
        end_uv: Point2,
    ) -> Result<CrvOnSurf> {
        // locals
        let uv_domain = self.natural_uv_domain_with_nurb(kernel)?;

        // check state - Degenerate Line
        if (end_uv - start_uv).length() <= EFF_ZERO_PARAM {
            return Err(SolidError::invalid_input(
                OP_LINE_ON_SURF,
                "start and end UV points are too close together",
            ));
        }

        // check state - input UVPoints not in sUVDomain
        if !(uv_domain.contains_point(start_uv, EFF_ZERO)
            && uv_domain.contains_point(end_uv, EFF_ZERO))
        {
            return Err(SolidError::surface(
                OP_LINE_ON_SURF,
                SurfaceFailure::EndPointOutsideDomain,
            ));
        }

        // Build the UV line
        let start = Point3::new(start_uv.x, start_uv.y, 0.0);
        let end = Point3::new(end_uv.x, end_uv.y, 0.0);
        let line = Line::from_points(start, end, 2);
        CrvOnSurf::new(
            kernel,
            Curve::from(line),
            self.clone_for_evaluation()?,
            Some(uv_domain),
            1,
        )
    }

    /// [`Surface::global_point_solve_point_test_off`] with upstream's out-parameter, as
    /// [`Surface::global_point_solve_into`]: `solutions` keeps what was found when the
    /// call fails (for callers that ignore the status).
    ///
    /// # Errors
    ///
    /// As [`Surface::global_point_solve`].
    fn global_point_solve_point_test_off_into<O: SolutionObject>(
        &self,
        k: &Kernel,
        surface: Option<O>,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        src_zone_tol_3d: f64,
        opt_target_distance: Option<f64>,
        requested: SolutionRequested,
        solutions: &mut SolutionArray<O>,
    ) -> Result<()> {
        self.global_point_solve_in(
            k,
            surface,
            None,
            None,
            uv_domain,
            op,
            test_point,
            src_zone_tol_3d,
            opt_target_distance,
            requested,
            solutions,
            None,
            true,
            PointSolveOutput::Solutions,
        )
        .map(|_| ())
    }
}

/// Classifies a curve/surface intersection point as touching, crossing, tangent,
/// coincident or near tangent, and for a near tangent one looks for the guess of a nearby
/// second intersection (`sm_ClassifyCurveSurfaceXSectPoint`): the surface's
/// normal-section osculating circle (or the Dupin indicatrix asymptotes when the curve
/// plane is tangent to the surface) is intersected with the curve's osculating circle,
/// taking Meusnier's theorem into account.
///
/// # Errors
///
/// [`SolidError::Unported`]: an edge or face tolerance of an owned curve or surface
/// (`topology.edge`, `topology.face_p2`); those of the evaluations and of the
/// line/circle intersections.
pub fn classify_curve_surface_xsect_point(
    k: &Kernel,
    surface: &Surface,
    uv_domain: &Extent2d,
    curve: &Curve,
    interval: &Extent1d,
    current_uv: Point2,
    current_t: f64,
) -> Result<XsectClassification> {
    classify_curve_surface_xsect_point_with(
        k, surface, uv_domain, curve, interval, current_uv, current_t, None, None,
    )
}
