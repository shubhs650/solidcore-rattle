// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p3::*;
use crate::methods::*;

use crate::curve::curve::p5::CurveMemoKey;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::assert_array::labels;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::{Extent2d, SS_NONE, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::local_solve_nd::{
    BoundaryHandler, EvalNFunctions, LocalSolveNd, TerminationReason,
};
use crate::geom::matrix::Matrix;
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{approx_tol3d, approx_tol_3d, SmallTopoType};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::kernel::Kernel;
use crate::math::{
    max2, max3, min2, rad_to_deg, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ,
    EFF_ZERO_SQRT,
};
use crate::nurbs::b_spline_surface::LocationType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use std::sync::Mutex;

use super::fold_certificate::{FoldCertificate, NotProvedReason};
use super::p1::evaluate_1st_derivatives;
use super::p1::evaluate_2nd_derivatives;
use super::p1::evaluate_normal_section as smsurf_evaluate_normal_section;
use super::p1::FindPsNormalEnfo;
use super::p1::SurfaceSolveContext;
use super::p1::MAX_STEP_RATIO;
use super::p2::evaluate_geometric as smsurf_evaluate_geometric;
use super::p2::{GeometricProperties, SurfaceEvaluate};
use super::p4::NoObject;
use super::p7::approx_derivative_lengths;
use super::{Surface, SurfaceKind};

/// The 3x3 evaluation matrix of `Evaluate(uv, 2, 2, .., TRUE, ..)`: entry `[i][j]` is the
/// derivative `i` times in `u` and `j` times in `v`; the entries of the lower half (not
/// computed) are undefined.
fn evaluate_pvv<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    u_side: Side,
    v_side: Side,
) -> Result<[[Vec3; 3]; 3]> {
    let m = surface.evaluate(
        k,
        uv,
        2,
        2,
        EvaluateFlags {
            u_side,
            v_side,
            only_upper_half: true,
            non_zero_tangents: false, // exact Tangent values
        },
    )?;
    let mut pvv = [[Vec3::UNDEF; 3]; 3];
    for (i, row) in pvv.iter_mut().enumerate() {
        for (j, slot) in row.iter_mut().enumerate() {
            if let Some(v) = m.get(i).and_then(|r| r.get(j)) {
                *slot = *v;
            }
        }
    }
    if m.len() < 3 {
        return Err(SolidError::invalid_input(
            OP_PVV,
            "evaluation result too short",
        ));
    }
    Ok(pvv)
}

/// `SmSurface::EvaluateGeometric` for code generic over the surface type (the
/// `SmSurface` body, which no ported surface kind overrides).
///
/// # Errors
///
/// Those of the evaluations and of `smsurf_EvaluateGeometric`.
pub fn evaluate_geometric_of<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    u_side: Side,
    v_side: Side,
) -> Result<GeometricProperties> {
    // Evaluate Target parameter for position and derivatives
    let mut pvv = evaluate_pvv(k, surface, uv, u_side, v_side)?; // exact Tangent values

    // make sure there is a normal vector - even at singular points
    let norm = pvv[0][1].cross(pvv[1][0]);
    if norm.length_squared() < EFF_ZERO {
        pvv[2][2] = surface.evaluate_normal(k, uv, u_side, v_side)?;
    }

    // pass the call along
    smsurf_evaluate_geometric(&mut pvv)
}

/// `SmSurface::EvaluateNormalSection` for code generic over the surface type (the
/// `SmSurface` body, which no ported surface kind overrides).
///
/// # Errors
///
/// Those of the evaluations, the zero-length-vector status for a vanishing normal and those of
/// `smsurf_EvaluateNormalSection`.
pub fn evaluate_normal_section_of<S: SurfaceEvaluate + ?Sized>(
    k: &Kernel,
    surface: &S,
    uv: Point2,
    u_side: Side,
    v_side: Side,
    direction: Vec3,
) -> Result<SurfaceNormalSection> {
    // Get SurfacePoint Evaluation
    let mut pvv = evaluate_pvv(k, surface, uv, u_side, v_side)?; // exact Tangent values

    // get surface Normal
    let mut surface_normal = pvv[1][0].cross(pvv[0][1]);
    if surface_normal.length_squared() < EFF_ZERO_SQ {
        surface_normal = surface.evaluate_normal(k, uv, u_side, v_side)?;
    } else {
        surface_normal = surface_normal.unitize()?;
    }

    // get output TangentPlaneDirection and Curvature
    pvv[2][2] = surface_normal;
    let section = smsurf_evaluate_normal_section(&mut pvv, direction)?;
    Ok(SurfaceNormalSection {
        tangent: section.0,
        curvature: section.1,
        normal: surface_normal,
    })
}

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry8Part6: Sized {
    fn evaluate_geometric(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<GeometricProperties>;
    fn evaluate_normal_section(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        direction: Vec3,
    ) -> Result<SurfaceNormalSection>;
    fn get_singularities(
        &self,
        k: &Kernel,
        want_pole_points: bool,
        want_pole_normals: bool,
    ) -> Result<Singularities>;
    fn get_singularities_of_face(
        &self,
        k: &Kernel,
        face_tolerance: f64,
        want_pole_points: bool,
        want_pole_normals: bool,
    ) -> Result<Singularities>;
    fn get_singularities_at(
        &self,
        k: &Kernel,
        face_tolerance: Option<f64>,
        want_pole_points: bool,
        want_pole_normals: bool,
    ) -> Result<Singularities>;
    fn clamped_boundary_is_exact_pole(
        &self,
        k: &Kernel,
        side_idx: usize,
        const_uv: f64,
        exact_tol: f64,
    ) -> Result<bool>;
    fn find_singularities(
        &self,
        k: &Kernel,
        face_tolerance: Option<f64>,
        want_pole_points: bool,
        want_pole_normals: bool,
    ) -> Result<Singularities>;
}

impl SurfaceInGeometry8Part6 for Surface {
    /// The curvatures, fundamental forms and principal directions at `uv`
    /// (`EvaluateGeometric`); `u_side` and `v_side` pick the interval at a boundary.
    ///
    /// # Errors
    ///
    /// Those of the evaluations and of `smsurf_EvaluateGeometric`.
    fn evaluate_geometric(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
    ) -> Result<GeometricProperties> {
        evaluate_geometric_of(k, self, uv, u_side, v_side)
    }

    /// The tangent-plane direction, curvature and unit normal of the normal section
    /// through `direction` (non-unit is fine) at `uv` (`EvaluateNormalSection`).
    ///
    /// # Errors
    ///
    /// Those of the evaluations, the zero-length-vector status for a vanishing normal and those of
    /// `smsurf_EvaluateNormalSection`.
    fn evaluate_normal_section(
        &self,
        k: &Kernel,
        uv: Point2,
        u_side: Side,
        v_side: Side,
        direction: Vec3,
    ) -> Result<SurfaceNormalSection> {
        evaluate_normal_section_of(k, self, uv, u_side, v_side, direction)
    }

    /// The singular sides: a natural boundary is singular (or approximately singular)
    /// when a row of natural boundary samples lies within `SM_EFF_ZERO` (the
    /// approximation tolerance) of one another (`GetSingularities`). The pole points and
    /// normals are computed when asked for.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]: the tolerance of an owned surface (`topology.face_p2`);
    /// those of the evaluations.
    fn get_singularities(
        &self,
        k: &Kernel,
        want_pole_points: bool,
        want_pole_normals: bool,
    ) -> Result<Singularities> {
        self.get_singularities_at(k, None, want_pole_points, want_pole_normals)
    }

    /// [`Surface::get_singularities`] of the face's own surface: the approximation
    /// tolerance is half `face_tolerance`, the zone tolerance of the face that owns the
    /// surface (`SmFace::GetTolerance`; the caller has the B-rep, the surface only an
    /// owner handle), so an owned surface does not stop at `SmFace::GetTolerance`.
    ///
    /// # Errors
    ///
    /// Those of the evaluations.
    fn get_singularities_of_face(
        &self,
        k: &Kernel,
        face_tolerance: f64,
        want_pole_points: bool,
        want_pole_normals: bool,
    ) -> Result<Singularities> {
        self.get_singularities_at(k, Some(face_tolerance), want_pole_points, want_pole_normals)
    }

    /// [`Surface::find_singularities`] through the surface's [`SingularitiesMemo`].
    fn get_singularities_at(
        &self,
        k: &Kernel,
        face_tolerance: Option<f64>,
        want_pole_points: bool,
        want_pole_normals: bool,
    ) -> Result<Singularities> {
        let key =
            SingularitiesKey::of(k, self, face_tolerance, want_pole_points, want_pole_normals);
        if let Some(hit) = key
            .as_ref()
            .and_then(|key| self.singularities_memo().get(key))
        {
            return Ok(hit);
        }
        let found =
            self.find_singularities(k, face_tolerance, want_pole_points, want_pole_normals)?;
        if let Some(key) = key {
            self.singularities_memo().put(&key, &found);
        }
        Ok(found)
    }

    /// The underlying NURBS net for surfaces backed by a clamped B-spline net (or an analytic
    /// surface whose NURBS representation is built on demand), so [`Surface::find_singularities`]
    /// can delegate clamped boundary collapse checks to
    /// [`crate::nurbs::srf_basic::Surface::clamped_collapsed_side`].
    fn clamped_boundary_is_exact_pole(
        &self,
        k: &Kernel,
        side_idx: usize,
        const_uv: f64,
        exact_tol: f64,
    ) -> Result<bool> {
        use crate::nurbs::srf_basic::NetSide;

        let bspline = match self.kind() {
            SurfaceKind::BSpline(s) => Some(s),
            SurfaceKind::BallPatch(s) => Some(s.net()),
            SurfaceKind::Cone(_)
            | SurfaceKind::SurfOfRevolution(_)
            | SurfaceKind::SurfOfExtrusion(_)
            | SurfaceKind::Sphere(_)
            | SurfaceKind::Torus(_) => Some(self.analytic_base_with_nurb(k)?),
            SurfaceKind::Plane(_)
            | SurfaceKind::ProceduralBlend(_)
            | SurfaceKind::CurveBounded(_)
            | SurfaceKind::OffsetSurface(_)
            | SurfaceKind::SrfInVolume(_)
            | SurfaceKind::Step(_) => None,
        };
        let Some(nurb) = bspline.and_then(|s| s.gw_nurb()) else {
            return Ok(false);
        };
        let side = match side_idx {
            0 => NetSide::UMin,
            1 => NetSide::VMin,
            2 => NetSide::UMax,
            _ => NetSide::VMax,
        };
        Ok(nurb
            .clamped_collapsed_side(side, Some(const_uv), exact_tol)
            .is_some())
    }

    /// `GetSingularities`: the search [`Surface::get_singularities`] describes, run in full.
    fn find_singularities(
        &self,
        k: &Kernel,
        face_tolerance: Option<f64>,
        want_pole_points: bool,
        want_pole_normals: bool,
    ) -> Result<Singularities> {
        // init return and output values
        let mut singularities: u32 = SS_NONE;
        let mut approx_singularities: u32 = SS_NONE;

        // locals
        let uv_domain = self.natural_uv_domain_with_nurb(k)?;
        let u_ivl = uv_domain.u_interval();
        let v_ivl = uv_domain.v_interval();
        let approx_tol = surface_approx_tol_3d(k, self, face_tolerance)?;

        // Get a tolerance for zero deriv length.  At a singularity, even if all
        // involved control points are exactly identical, for the derivatives, they get
        // multiplied by the various basis derivatives and added together.  Any
        // numerical noise in the basis derivs is multiplied by the size of the control
        // point numbers.  On very large parts, this can cause problems.  [B253]
        let mut size = approx_derivative_lengths(k, self, &uv_domain)?;
        // Multiply by domain size.
        size.x *= uv_domain.x_length();
        size.y *= uv_domain.y_length();
        let mut srf_size = size.length();
        if srf_size < 1.0 {
            srf_size = 1.0; // Don't shrink it below this tolerance.
        }
        let deriv_tol = srf_size * EFF_ZERO_SQRT * 10.0;

        // the evaluation of the last sample point; upstream ignores its status
        let mut pv: [[Vec3; 2]; 2] = [[Vec3::UNDEF; 2]; 2];

        // for every natural boundary
        for ii in 0..4_usize {
            // set iso parameter and pointers into variable memory
            //   cases 0 & 2 = Const U, Varying V
            //   cases 1 & 3 = Const V, Varying U
            let (const_uv, ivl, deriv_is_dv, size_along, test, vary_is_v) = match ii {
                0 => (uv_domain.u_min(), v_ivl, true, size.y, SS_UMIN, true),
                1 => (uv_domain.v_min(), u_ivl, false, size.x, SS_VMIN, false),
                2 => (uv_domain.u_max(), v_ivl, true, size.y, SS_UMAX, true),
                _ => (uv_domain.v_max(), u_ivl, false, size.x, SS_VMAX, false),
            };

            // interval length
            let domain_len = ivl.length();

            // init accumulation
            let mut edge_box = Extent3d::new();

            // init test result
            let mut singular = true;
            let mut approx_singular = true;

            // for every sample point
            for jj in 0..SMP_CNT {
                // set this param
                let param = if jj == 0 {
                    ivl.min()
                } else if jj == SMP_CNT - 1 {
                    ivl.max()
                } else {
                    ivl.evaluate(jj as f64 / (SMP_CNT - 1) as f64)
                };
                let uv = if vary_is_v {
                    Point2::new(const_uv, param)
                } else {
                    Point2::new(param, const_uv)
                };

                // evaluate this surface point - the 1st derivative needing checking is
                // in p1stDir (a boundary that cannot be evaluated is not shown singular,
                // as the fork, WR-663, tangency-labs/smlib 21dcf69)
                let evaluated = ignored(self.evaluate(
                    k,
                    uv,
                    1,
                    1,
                    EvaluateFlags {
                        u_side: Side::Left,
                        v_side: Side::Left,
                        only_upper_half: true,
                        non_zero_tangents: false,
                    },
                ))?;
                let Some(m) = evaluated else {
                    singular = false;
                    approx_singular = false;
                    break;
                };
                for (i, row) in pv.iter_mut().enumerate() {
                    for (j, slot) in row.iter_mut().enumerate() {
                        if let Some(v) = m.get(i).and_then(|r| r.get(j)) {
                            *slot = *v;
                        }
                    }
                }

                // get 1st derivative speed
                let first_dir = if deriv_is_dv { pv[0][1] } else { pv[1][0] };
                let speed = first_dir.length();

                // large 1st derivatives are not singular
                if domain_len * speed > approx_tol {
                    approx_singular = false;
                    singular = false;
                } else if domain_len * speed > deriv_tol {
                    singular = false;
                }

                // quit as soon as the edge is found NotSingular
                if !singular && !approx_singular {
                    break;
                }

                // accumulate test points
                edge_box.add_point(pv[0][0]);
            } // end iter every sample point

            // arrive here when singular is set for the sample tests on this boundary
            if singular || approx_singular {
                // make an extra 3d check on the size of the boundary curve
                let edge_max_length = edge_box.max_length();
                let exact_tol = EFF_ZERO * (1.0 + size_along);

                approx_singular &= edge_max_length <= approx_tol;
                if approx_singular {
                    singular &= edge_max_length <= exact_tol
                        || self.clamped_boundary_is_exact_pole(k, ii, const_uv, exact_tol)?;
                } else {
                    singular = false;
                }

                // accumulate test results
                if singular {
                    singularities |= test;
                }
                if approx_singular {
                    approx_singularities |= test;
                }
            }
        } // end iter every natural domain boundary

        let is_pole = |side: u32| (singularities & side) != 0 || (approx_singularities & side) != 0;

        // when asked - compute pole points
        let pole_points = if want_pole_points {
            let mut points = [Vec3::UNDEF; 4];
            let sides = [
                (SS_UMIN, uv_domain.evaluate(0.0, 0.5)),
                (SS_VMIN, uv_domain.evaluate(0.5, 0.0)),
                (SS_UMAX, uv_domain.evaluate(1.0, 0.5)),
                (SS_VMAX, uv_domain.evaluate(0.5, 1.0)),
            ];
            for (slot, (flag, uv)) in points.iter_mut().zip(sides) {
                if is_pole(flag) {
                    if let Some(p) = ignored(self.evaluate_point(k, uv))? {
                        *slot = p;
                    }
                }
            }
            Some(points)
        } else {
            None
        };

        // when asked - compute pole normals
        let pole_normals = if want_pole_normals {
            let mut normals = [Vec3::UNDEF; 4];
            let sides = [
                (SS_UMIN, uv_domain.evaluate(0.0, 0.5), true, true),
                (SS_VMIN, uv_domain.evaluate(0.5, 0.0), true, true),
                (SS_UMAX, uv_domain.evaluate(1.0, 0.5), false, true),
                (SS_VMAX, uv_domain.evaluate(0.5, 1.0), true, false),
            ];
            for (slot, (flag, uv, u_left, v_left)) in normals.iter_mut().zip(sides) {
                if is_pole(flag) {
                    if let Some(n) =
                        ignored(self.evaluate_normal(k, uv, side(u_left), side(v_left)))?
                    {
                        *slot = n;
                    }
                }
            }
            Some(normals)
        } else {
            None
        };

        Ok(Singularities {
            singular: singularities,
            approx_singular: approx_singularities,
            pole_points,
            pole_normals,
        })
    }
}

/// `SmFindPSNormalENFO::Evaluate` (the struct is `surface.surface_p1`): `x = [u v]`,
/// `F = [S_u.(S - P)/|S_u|, S_v.(S - P)/|S_v|]` with the normalized first derivatives.
/// Converges when both projected distances are below the tolerance.
impl EvalNFunctions for FindPsNormalEnfo<'_> {
    /// `Evaluate`: true when both projected distances are below the tolerance.
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        let (Some(&u), Some(&v)) = (x.first(), x.get(1)) else {
            return Err(SolidError::surface(
                OP_FIND_PS_NORMAL,
                SurfaceFailure::TooFewSolverVariables { needed: 2 },
            ));
        };
        if x.len() != 2 || f.len() != 2 {
            return Err(SolidError::invalid_input(
                OP_FIND_PS_NORMAL,
                "parameter or function array has the wrong length",
            ));
        }

        // get Surface evaluations
        let uv = Point2::new(u, v);
        let d = evaluate_2nd_derivatives(k, self.surface, uv, Side::Left, Side::Left)?;
        let (point, su, sv, suv, suu, svv) = (d.point, d.du, d.dv, d.duv, d.duu, d.dvv);

        // failure - zero length surface tangents
        let mu = su.length();
        let mv = sv.length();
        if mu < EFF_ZERO || mv < EFF_ZERO {
            return Err(SolidError::surface(
                OP_FIND_PS_NORMAL,
                SurfaceFailure::ZeroLengthTangent,
            ));
        }

        // get gap vector
        let gap = point - self.point;

        // A surface is normalized relative to a point when the tangents of the iso
        // parametric curves are perpendicular to the vector from the point on the
        // surface to the normalizing point:  fun[0] = du*(s-p), fun[1] = dv*(s-p).
        let su_n = su / mu;
        let sv_n = sv / mv;

        // Compute function values.
        let f0 = gap.dot(su_n);
        let f1 = gap.dot(sv_n);
        if let Some(slot) = f.get_mut(0) {
            *slot = f0;
        }
        if let Some(slot) = f.get_mut(1) {
            *slot = f1;
        }

        // Compute Jacobian (derivs of function values: Fu, Gv, Fv, Gu).
        if let Some(jac) = jacobian {
            // Note: if we're not close enough to a solution, the second-order terms can
            // dominate the first-order terms, and can change the direction.  The
            // first-order terms always give the correct sign for the step, so the
            // second-order term should not cause a sign change.  In fact, limiting the
            // second-order term to half the size of the first term (if opposite sign)
            // works well.  Note, the first order terms are always positive.
            const SECOND_DERIV_TERM_LIMIT: f64 = 0.5;

            // Calculate all of the normalized derivatives.
            let su_nu = su.unitized_derivative(suu);
            let su_nv = su.unitized_derivative(suv);
            let sv_nu = sv.unitized_derivative(suv);
            let sv_nv = sv.unitized_derivative(svv);

            // dFu:
            let dfu_1 = su.dot(su_n);
            let mut dfu_2 = gap.dot(su_nu);
            if dfu_2 < -dfu_1 * SECOND_DERIV_TERM_LIMIT {
                dfu_2 = -dfu_1 * SECOND_DERIV_TERM_LIMIT;
            }
            let dfu = dfu_1 + dfu_2;

            // dGv:
            let dgv_1 = sv.dot(sv_n);
            let mut dgv_2 = gap.dot(sv_nv);
            if dgv_2 < -dgv_1 * SECOND_DERIV_TERM_LIMIT {
                dgv_2 = -dgv_1 * SECOND_DERIV_TERM_LIMIT;
            }
            let dgv = dgv_1 + dgv_2;

            // and the other two:
            let dfv = sv.dot(su_n) + gap.dot(su_nv);
            let dgu = su.dot(sv_n) + gap.dot(sv_nu);

            jac.set_at(0, 0, dfu)?;
            jac.set_at(0, 1, dfv)?;
            jac.set_at(1, 0, dgu)?;
            jac.set_at(1, 1, dgv)?;
        }

        // check convergence - angle ~= cos(angle) * gapSize < Tolerance
        let proj_dist_u = (f0 / mu).abs();
        let proj_dist_v = (f1 / mv).abs();

        let tol = sm_sqrt(self.squared_tolerance);
        Ok(proj_dist_u < tol && proj_dist_v < tol)
    }
}
