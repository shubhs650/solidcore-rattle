// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_extrusion::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_extrusion::p1::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_extrusion::p1::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::p9::CurveSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::surface::SurfaceFailure;
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{
    line_closest_point, line_line_closest_point, line_plane_intersect,
};
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, is_zero, is_zero_to_tol};
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, EFF_ZERO_RAD, EFF_ZERO_SQ, EFF_ZERO_SQRT, INFINITE_PARAMETER, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, LocationType, SurfParamType,
};
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::Direction;
use crate::surface::surface::p2::{TsectCurveType, SURF_OF_EXTRUSION_TYPE};

/// `EvaluateSTEP(dT, lNumDerivs, TRUE, aDerivs)` of a generator (virtual: the
/// analytic STEP evaluators, else the NURB evaluation).
pub fn gen_evaluate_step(k: &Kernel, c: &Curve, t: f64, num_derivs: usize) -> Result<Vec<Vec3>> {
    let _ = k;
    match c.kind() {
        CurveKind::Ellipse(e) => e.evaluate_step(t, num_derivs),
        CurveKind::Line(l) => Ok(l.evaluate_step(t, num_derivs)),
        CurveKind::Hyperbola(h) => h.evaluate_step(t, num_derivs),
        CurveKind::Parabola(p) => p.evaluate_step(t, num_derivs),
        CurveKind::BSpline(_) => crate::curve::curve::p2::evaluate_step(k, c, t, num_derivs, true),
        _ => Err(not_b_spline()),
    }
}

/// Methods of [`SurfOfExtrusion`] that need more than its own crate has.
pub trait SurfOfExtrusionInGeometry8: Sized {
    fn make_nurb(&mut self, k: &Kernel) -> Result<()>;
    fn adjust_gen_step_interval(&mut self, k: &Kernel, ivl: &Extent1d) -> Result<()>;
    fn base_with_nurb(&self, k: &Kernel) -> Result<Cow<'_, BSplineSurface>>;
    fn base_with_nurb_or_base(&self, k: &Kernel) -> Result<Cow<'_, BSplineSurface>>;
    fn evaluate_step(&self, k: &Kernel, uv: Point2, hu: usize, hv: usize) -> Result<Vec<Vec3>>;
    fn evaluate_step_into(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        d: &mut [Vec3],
    ) -> Result<()>;
    fn evaluate_step_point(&self, k: &Kernel, uv: Point2) -> Result<Point3>;
    #[allow(clippy::too_many_arguments)]
    fn drop_point_fast<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        in_pointing_vector: Option<Vec3>,
        dist_tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        this: Option<O>,
    ) -> Result<SolutionArray<O>>;
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()>;
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
        notify: &mut EditNotify<'_>,
    ) -> Result<()>;
}

impl SurfOfExtrusionInGeometry8 for SurfOfExtrusion {
    /// Builds the NURB (`MakeNurb`): the generator trimmed to the domain's U interval
    /// (status ignored), its control points translated by the extrusion vector times
    /// the V domain ends (knots `{v0, v0, v1, v1}`, degree 1), over the generator's
    /// natural interval by the V domain, form `SM_SF_SURF_OF_LINEAR_EXTRUSION`, then
    /// swapped with [`Self::swap_uv`]. The surface's own knot type and form are left
    /// alone, as upstream.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator; `InvalidInput` for a generator not
    /// derived from `SmBSplineCurve`; those of the generator's canonical data, of
    /// [`BSplineSurface::create_canonical`] and [`BSplineSurface::swap_uv`].
    fn make_nurb(&mut self, k: &Kernel) -> Result<()> {
        let anal_u_ivl = self.anal_uv_domain.u_interval();

        // Trim the m_pGenCurve to the current m_vAnalUVDomain.UInterval() (status
        // ignored)
        ignore_status(self.adjust_gen_step_interval(k, &anal_u_ivl))?;

        // GetCanonical calls the generator's virtual GetOrCreateGwNurbPointer.
        // SmLine(StartPoint, EndPoint) deliberately starts without a NURB.
        let owner_ivl = self.owner_ivl();
        if let Some(CurveKind::Line(line)) = self.gen_curve.as_mut().map(Curve::kind_mut) {
            if line.base().gw_nurb().is_none() {
                ignore_status(line.make_nurb())?;
                if let Some(ivl) = owner_ivl {
                    ignore_status(line.edit_parameterization_owned(None, &ivl))?;
                }
            }
        }

        // Extract the m_pGenCurve BSplineCurve parameters
        let bsc = gen_base(self.gen()?)?;
        let canon = bsc.canonical()?;
        let crv_ivl = bsc.natural_interval();
        let is_gen_crv_rational = bsc.is_rational()?;

        // NewNurbSurface V direction knot vector
        let v_knots = [self.anal_uv_domain.min().y, self.anal_uv_domain.max().y];
        let v_knot_mult = [2usize, 2];

        // NewNurbSurface control points
        let mut ctrl_pts: Vec<Point3> = Vec::new();
        let mut weights: Vec<f64> = Vec::new();
        let extrusion = [
            self.extrusion_vec * v_knots[0],
            self.extrusion_vec * v_knots[1],
        ];
        for (ii, &cp) in canon.control_points.iter().enumerate() {
            for e in extrusion {
                ctrl_pts.push(cp + e);
                if is_gen_crv_rational {
                    weights.push(canon.weights.get(ii).copied().unwrap_or(f64::NAN));
                }
            }
        }

        // NewNurbSurface UVDomain: UInterval = Curve Interval, VInterval = Extrusion
        let uv_domain = Extent2d::from_points(
            Point2::new(crv_ivl.min(), v_knots[0]),
            Point2::new(crv_ivl.max(), v_knots[1]),
        );

        // Build NewNurbSurface
        let mut tmp = BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: canon.degree,
            v_degree: 1,
            control_points: &ctrl_pts,
            form: BSplineSurfaceForm::SurfOfLinearExtrusion,
            u_multiplicities: &canon.knot_multiplicities,
            v_multiplicities: &v_knot_mult,
            u_knots: &canon.knots,
            v_knots: &v_knots,
            knot_type: canon.knot_type,
            weights: Some(&weights),
            uv_domain: Some(uv_domain),
        })?;

        // remember to swap U with V when m_bSwapUV == TRUE
        if self.swap_uv {
            tmp.swap_uv()?;
        }

        // swap NewNurbSurface m_pNurb with this surface old m_pNurb pointer
        self.base.nurb = tmp.nurb;
        Ok(())
    }

    /// `AdjustSTEPInterval` of the generator, plus the step upstream's `SmLine`,
    /// `SmHyperbola` and `SmParabola` `MakeNurb` take for an owning extrusion: when the
    /// curve rebuilds its NURB (its interval changes; a line only when it has one), the
    /// NURB is reparameterised to the surface's
    /// [`Self::gen_dir_param_extent`] (status ignored; skipped while the surface has
    /// no NURB, where upstream's owner call builds the surface from the line itself and
    /// reparameterises it to its own interval).
    fn adjust_gen_step_interval(&mut self, k: &Kernel, ivl: &Extent1d) -> Result<()> {
        let owner_ivl = self.owner_ivl();
        let gen = self
            .gen_curve
            .as_mut()
            .ok_or_else(|| SolidError::surface(OP_GEN, SurfaceFailure::SurfaceWithoutGenerator))?;
        adjust_generator_interval(k, gen, ivl, owner_ivl)
    }

    /// The inherited NURB for a query (`GetOrCreateGwNurbPointer` from a `const`
    /// method): an existing (possibly reparameterised) NURB is borrowed unchanged; a
    /// missing one is made by [`SurfOfExtrusion::make_nurb`] on a bounded exact copy
    /// and kept on this surface, as upstream keeps it on the object (the copy's
    /// generator adjustments are not kept; see the module docs, **Lazy NURB**).
    fn base_with_nurb(&self, k: &Kernel) -> Result<Cow<'_, BSplineSurface>> {
        if self.base.gw_nurb().is_none() {
            let mut copy = self.clone_for_evaluation(0)?;
            copy.make_nurb(k)?;
            if let Some(made) = copy.base.nurb.take() {
                self.base.nurb.fill(made);
            }
        }
        Ok(Cow::Borrowed(&self.base))
    }

    /// The inherited NURB as `GetOrCreateGwNurbPointer` leaves it for a query whose
    /// missing NURB reads as a failure (`GetDegree`, `GetNumberControlPoints`,
    /// `GetKnots`, ...): [`SurfOfExtrusion::base_with_nurb`], or the base itself, still
    /// without a NURB, when the make fails (upstream ignores `MakeNurb`'s status).
    /// [`SolidError::Unported`] is passed on.
    fn base_with_nurb_or_base(&self, k: &Kernel) -> Result<Cow<'_, BSplineSurface>> {
        match self.base_with_nurb(k) {
            Ok(b) => Ok(b),
            Err(e) if e.is_unported_or_cancelled() => Err(e),
            Err(_) => Ok(Cow::Borrowed(&self.base)),
        }
    }

    /// The point and derivatives at the STEP parameters `uv` (`EvaluateSTEP`):
    /// `(hu + 1) * (hv + 1)` vectors, entry `i * (hv + 1) + j` the derivative of order
    /// `i` in u and `j` in v. Only the position, `Sv = E`, the pure u derivatives (the
    /// generator's STEP derivatives at `uv.x`, evaluated with the surface's
    /// out-of-bounds flag) are non-zero. With out-of-bounds evaluation off, both
    /// coordinates are clamped to the analytic domain first (WR-61; upstream clamps a
    /// copy it does not use).
    ///
    /// # Errors
    ///
    /// `SM_ERR` for an order above 5 (`MAXDER`); `SM_ERR_NULL_POINTER` without
    /// generator; those of the generator's evaluation.
    fn evaluate_step(&self, k: &Kernel, uv: Point2, hu: usize, hv: usize) -> Result<Vec<Vec3>> {
        // (an order above the limit is refused before the array is read)
        let n = if hu <= 5 && hv <= 5 {
            (hu + 1) * (hv + 1)
        } else {
            0
        };
        let mut d = vec![Vec3::ZERO; n];
        self.evaluate_step_into(k, uv, hu, hv, &mut d)?;
        Ok(d)
    }

    /// [`Self::evaluate_step`] into the caller's array `d` (`(hu + 1) * (hv + 1)` entries):
    /// the entries upstream does not write keep the caller's values, as upstream's
    /// `aDerivatives` does (a fresh `SmVector3d` array holds `SM_UNDEF_DOUBLE`).
    ///
    /// # Errors
    ///
    /// As [`Self::evaluate_step`]; `InvalidInput` when `d` is too short.
    fn evaluate_step_into(
        &self,
        k: &Kernel,
        uv: Point2,
        hu: usize,
        hv: usize,
        d: &mut [Vec3],
    ) -> Result<()> {
        // check state:
        if hu > MAX_DERIV || hv > MAX_DERIV {
            return Err(SolidError::surface(
                OP_EVAL_STEP,
                SurfaceFailure::DerivativeOrderTooHigh { max: MAX_DERIV },
            ));
        }

        let n = (hu + 1) * (hv + 1);
        let d = d
            .get_mut(..n)
            .ok_or_else(|| SolidError::invalid_input(OP_EVAL_STEP, "derivative array too short"))?;

        // Set zero derivative values - anything with a partial V term (only those to
        // be set: the rest of the caller's array is left untouched)
        for i in 0..=hu {
            for j in 0..=hv {
                if j > 0 && i + j <= hu && i + j <= hv {
                    if let Some(slot) = d.get_mut(i * (hv + 1) + j) {
                        *slot = Vec3::ZERO;
                    }
                }
            }
        }

        // per SMLib practice clamp the input point to the surface domain (upstream
        // clamps a copy it then ignores; WR-61 makes that copy the one evaluated)
        let uv = self.step_eval_uv(uv);

        // the generator with the surface's out-of-bounds flag
        let gen_own = self.gen()?;
        let tmp = gen_with_out_of_bounds(gen_own, self.base.is_out_of_bounds_enabled());
        let gen = tmp.as_ref().unwrap_or(gen_own);

        // get GenCurve position and requested derivative values
        let pv = gen_evaluate_step(k, gen, uv.x, hu)?;
        let pv_at = |i: usize| pv.get(i).copied().unwrap_or(Vec3::UNDEF);

        let mut set = |i: usize, v: Vec3| {
            if let Some(slot) = d.get_mut(i) {
                *slot = v;
            }
        };

        // position
        set(0, pv_at(0) + uv.y * self.extrusion_vec);

        // 1st derivatives
        if hv >= 1 {
            set(1, self.extrusion_vec);
        }

        // all U derivatives
        for i in 1..=hu {
            set(i * (hv + 1), pv_at(i));
        }
        Ok(())
    }

    /// The point at the STEP parameters `uv` (`EvaluateSTEPPoint`): the generator's
    /// STEP point at `uv.x` (with its own out-of-bounds flag) plus `uv.y` times the
    /// extrusion vector. With out-of-bounds evaluation off, both coordinates are
    /// clamped to the analytic domain first (WR-61; upstream clamps a copy it does not
    /// use).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without generator; those of the generator's evaluation.
    fn evaluate_step_point(&self, k: &Kernel, uv: Point2) -> Result<Point3> {
        // per SMLib practice clamp the input point to the surface domain (WR-61)
        let uv = self.step_eval_uv(uv);
        let pv = first(&gen_evaluate_step(k, self.gen()?, uv.x, 0)?)?;
        Ok(pv + uv.y * self.extrusion_vec)
    }

    /// The fast point drop of a generator perpendicular to the extrusion
    /// (`DropPointFast`): the sweep parameter is the test point's projection onto the
    /// extrusion line (clamped to the domain, mapped onto the NURB domain's diagonal),
    /// the generator parameters solve `op` for the test point projected onto the
    /// generator's plane over `uv_domain`'s generator interval (with the surface's
    /// out-of-bounds flag). With several solutions on a periodic generator and
    /// `in_pointing_vector`, the interval-end solutions whose tangent points against
    /// it (by more than `SM_EFF_ZERO_SQRT`) are skipped. Each solution names `this`
    /// and carries the NURB parameters and the 3D distance to the test point.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for any other orientation (the caller then drops generally);
    /// `SM_ERR_NULL_POINTER` without generator; those of [`Self::make_nurb`] (on an
    /// evaluation copy when the NURB is missing), the generator's solve and the
    /// evaluations.
    #[allow(clippy::too_many_arguments)] // upstream's DropPointFast signature
    fn drop_point_fast<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        op: SolverOperation,
        test_point: Point3,
        in_pointing_vector: Option<Vec3>,
        dist_tol: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        this: Option<O>,
    ) -> Result<SolutionArray<O>> {
        // return SM_ERR when this function can't compute a solution.
        if self.orientation != CurveOrientType::Perpendicular {
            return Err(SolidError::surface(
                OP_DROP,
                SurfaceFailure::GeneratorNotPerpendicular,
            ));
        }

        // upstream's GetNaturalUVDomain makes a missing NURB (GetOrCreateGwNurbPointer);
        // solve on an evaluation copy that has it, as the inherited queries do
        if self.base.gw_nurb().is_none() {
            let mut copy = self.clone_for_evaluation(0)?;
            copy.make_nurb(k)?;
            if copy.base.gw_nurb().is_none() {
                return Err(SolidError::surface(
                    OP_DROP,
                    SurfaceFailure::Defect {
                        why: "the evaluation copy has no NURB after its make_nurb returned \
                              success, which on success sets the NURB",
                    },
                ));
            }
            return copy.drop_point_fast(
                k,
                uv_domain,
                op,
                test_point,
                in_pointing_vector,
                dist_tol,
                target_distance,
                requested,
                this,
            );
        }

        // init output
        let mut out: SolutionArray<O> = SolutionArray::new();

        // locals
        let nat_domain = self.base.natural_uv_domain();
        let line_vec = self.anal_uv_domain.y_length() * self.extrusion_vec;
        let line_origin = self.origin + self.anal_uv_domain.min().y * self.extrusion_vec;
        let ivl = if self.swap_uv {
            uv_domain.v_interval()
        } else {
            uv_domain.u_interval()
        };

        // If we are allowing out-of-bounds eval, then the gen curve needs to too.
        let gen_own = self.gen()?;
        let tmp = gen_with_out_of_bounds(gen_own, self.base.is_out_of_bounds_enabled());
        let gen = tmp.as_ref().unwrap_or(gen_own);

        // Get and save the sweep param value
        let line_param = line_closest_point(line_origin, line_vec, test_point).clamp(0.0, 1.0);
        let mut uv_point = nat_domain.evaluate(line_param, line_param);

        // Project TestPoint to GenCurve Plane
        let point_in_plane_param = line_closest_point(test_point, line_vec, self.origin);
        let point_in_plane = test_point + point_in_plane_param * line_vec;

        // Now solve the problem for TestPoint projected to GenCurvePlane
        let (gen_handle, analytic_handle) = CurveHandle::gen_pair(gen);
        let solutions = gen.global_point_solve::<CurveHandle>(
            k,
            &ivl,
            op,
            point_in_plane,
            dist_tol,
            requested,
            &GlobalPointSolveOptions {
                target_distance,
                opt_vectors: None,
                handle: Some(gen_handle),
                analytic_handle: Some(analytic_handle),
                zone_tol_3d: None,
            },
        )?;

        let mut sol: Solution<O> = Solution::new();
        sol.solution_type = SolutionType::SingleValue;
        sol.num_objects = 1;
        sol.objects[0] = this;
        sol.nodes[0] = None;
        sol.num_variables = 2;

        // for every solution - add a solution to the output solution array
        let n_sols = solutions.len();
        for cr_sol in solutions.as_slice() {
            let t = cr_sol.start.parameters[0];

            // when given an option interior pointing vector and we have a possible set
            // of seam solutions - skip solutions not wanted
            if let Some(in_vec) = in_pointing_vector {
                if n_sols > 1 && gen.is_periodic(k, &ivl)? {
                    // when solution is at start of curve
                    if are_same(t, ivl.min()) {
                        let pv = gen.evaluate(k, t, 1, true, false)?;
                        let dot = pv.get(1).copied().unwrap_or(Vec3::UNDEF).dot(in_vec);
                        if dot < -EFF_ZERO_SQRT {
                            continue;
                        }
                    }

                    // when solution is at end of curve
                    if are_same(t, ivl.max()) {
                        let pv = gen.evaluate(k, t, 1, true, false)?;
                        let dot = pv.get(1).copied().unwrap_or(Vec3::UNDEF).dot(in_vec);
                        if dot > EFF_ZERO_SQRT {
                            continue;
                        }
                    }
                }
            }

            // set the output GenCurve parameter value (sweep param value is already set)
            if self.swap_uv {
                uv_point.y = t;
            } else {
                uv_point.x = t;
            }

            // compute and save the drop point distance as the m_dSolutionValue
            let point_on_surf = self.base.evaluate_point(uv_point)?;
            sol.start.solution_value = point_on_surf.distance(test_point);

            // save the UVPoint value as the Solution Param values
            sol.start.parameters[0] = uv_point.x;
            sol.start.parameters[1] = uv_point.y;

            // add solution to output array
            out.add(&sol);
        }
        Ok(out)
    }

    /// Scales (about the origin, isotropically) and then rotates and moves the
    /// surface (`Transform`): the NURB, the generator (status ignored), the origin,
    /// extrusion vector and generator plane / line data. The identity frame with no or
    /// unit scale changes nothing.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a non-isotropic scale (nothing changed); those of
    /// [`BSplineSurface::transform`].
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
    ) -> Result<()> {
        self.transform_at_depth(k, rotate_n_move, scale, 0, &mut |_| Ok(()))
    }

    /// Carries the caller's whole-geometry depth into the generator transform, and
    /// sends the edit notifications of the NURB transform
    /// ([`BSplineSurface::transform_notifying`]) through `notify`.
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        // check input - disallow non-isotropic scaling
        let mut d_scale = 1.0;
        if let Some(s) = scale {
            if s.distance_squared(identity_scale) > EFF_ZERO_SQ {
                // when scale factors are not all the same
                d_scale = s.x;
                if !are_same(s.y, d_scale) || !are_same(s.z, d_scale) {
                    return Err(SolidError::surface(
                        OP_XFORM,
                        SurfaceFailure::ScaleNotUniform,
                    ));
                }
            }
        }

        // transform m_pNurb
        // SmBSplineSurface::Transform reaches the virtual GetOrCreateGwNurbPointer.
        if self.base.gw_nurb().is_none() {
            ignore_status(self.make_nurb(k))?;
        }
        self.base
            .transform_notifying(rotate_n_move, scale, notify)?;

        // transform the rest of the 3d data (status ignored)
        if let Some(gen) = self.gen_curve.as_mut() {
            ignore_status(gen.transform_at_depth(k, rotate_n_move, scale, depth + 1))?;
        }

        // Scale first.
        if d_scale != 1.0 {
            self.origin *= d_scale;
            self.extrusion_vec *= d_scale;
            self.curve_point *= d_scale;
        }

        self.origin = rotate_n_move.transform_point(self.origin);
        self.extrusion_vec = rotate_n_move.transform_vector(self.extrusion_vec);
        self.curve_point = rotate_n_move.transform_point(self.curve_point);
        self.curve_vec = rotate_n_move.transform_vector(self.curve_vec);
        Ok(())
    }
}

/// `AdjustSTEPInterval` of the generator `gen` owned by a surface of extrusion whose
/// generator-direction NURB interval is `owner_ivl` (`None` while it has no NURB): the
/// `SmLine`, `SmHyperbola` and `SmParabola` `MakeNurb` run by the adjustment then
/// reparameterise the rebuilt NURB to that interval (status ignored).
pub fn adjust_generator_interval(
    k: &Kernel,
    gen: &mut Curve,
    ivl: &Extent1d,
    owner_ivl: Option<Extent1d>,
) -> Result<()> {
    match gen.kind_mut() {
        CurveKind::BSpline(b) => b.adjust_step_interval(k, ivl),
        CurveKind::Ellipse(e) => e.adjust_step_interval(k, ivl, None),
        CurveKind::Hyperbola(h) => {
            let anal = h.step_interval();
            let no_work =
                ivl.is_contained_by(&anal, EFF_ZERO) && anal.is_contained_by(ivl, EFF_ZERO);
            h.adjust_step_interval(ivl, None)?;
            if !no_work {
                if let Some(nurb_ivl) = owner_ivl {
                    // MakeNurb's owner step: EditParameterization(sNURBIvl, FALSE)
                    // (status ignored)
                    ignore_status(h.base.edit_parameterization(&nurb_ivl))?;
                }
            }
            Ok(())
        }
        CurveKind::Parabola(p) => {
            let anal = p.step_interval();
            let no_work = ivl.is_contained_by(&anal, 0.0) && anal.is_contained_by(ivl, 0.0);
            p.adjust_step_interval(ivl, None)?;
            if !no_work {
                if let Some(nurb_ivl) = owner_ivl {
                    // MakeNurb's owner step: EditParameterization(sNURBIvl, FALSE)
                    // (status ignored)
                    ignore_status(p.base_mut().edit_parameterization(&nurb_ivl))?;
                }
            }
            Ok(())
        }
        CurveKind::Line(l) => {
            let anal = l.step_interval();
            let no_work =
                ivl.is_contained_by(&anal, EFF_ZERO) && anal.is_contained_by(ivl, EFF_ZERO);
            let rebuilds = !no_work && l.base().gw_nurb().is_some();
            l.adjust_step_interval(ivl)?;
            if rebuilds {
                if let Some(nurb_ivl) = owner_ivl {
                    // EditParameterization(sNURBIvl, FALSE) (status ignored)
                    ignore_status(l.edit_parameterization_owned(None, &nurb_ivl))?;
                }
            }
            Ok(())
        }
        _ => Err(not_b_spline()),
    }
}
