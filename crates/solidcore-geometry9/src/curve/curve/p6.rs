// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `curve::curve::p6` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::curve::curve::p6::*;
pub(crate) use ::solidcore_geometry6::curve::curve::p6::*;
pub(crate) use ::solidcore_geometry8::curve::curve::p6::*;
use crate::methods::*;

use crate::curve::curve::p1::{ApproximateCurveOptions, GlobalPointSolveOptions};
use crate::curve::curve::p2::{
    at, snap_sol_to_specified_endpoint, Curve, CurveKind, CurvePropertyType,
};
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::p5::{
    is_point_solution_across_closed_seam_boundary, local_property_analysis,
};
use crate::curve::curve_cache::CurveCache;
use crate::error::curve::CurveFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{
    GlobalSolve, GlobalSolver, PreferredSolution, SolutionPairType, SolutionRequested,
    SolverOperation,
};
use crate::geom::object::ObjectRef;
use crate::geom::polar_box::{PolarBox, PolarBoxState};
use crate::geom::pseudo_box::{Planar, PseudoBox};
use crate::geom::solution_array::{
    ObjectKind, ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::{approx_tol_3d, are_same, is_zero, SmallTopoType, ZONE_TOL_3D};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest, BoundingBoxes};
use crate::nurbs::b_spline_curve_n_lib::InValueType;

/// Methods of [`Curve`] that need more than its own crate has.
pub trait CurveInGeometry9Part8: Sized {
    #[allow(clippy::too_many_arguments)]
    fn drop_point_in(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        point: Point3,
        vec_to_inside: Option<Vec3>,
        dist_tol: f64,
        guess: Option<f64>,
        op: SolverOperation,
        caches: &mut DropPointCaches,
        index: usize,
    ) -> Result<DroppedPoint>;
    fn global_point_solve_step<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        step_interval: &Extent1d,
        op: SolverOperation,
        test_point: Point3,
        dist_tol: f64,
        target_distance: Option<f64>,
        vectors: Option<&[Vec3]>,
        requested: SolutionRequested,
        this: Option<O>,
        analytic: Option<O>,
    ) -> Result<Vec<Solution<O>>>;
    fn approaches_without_crossing(
        &self,
        k: &Kernel,
        other: &Self,
        first: (f64, f64),
        last: (f64, f64),
        distance_between: f64,
    ) -> Result<bool>;
    fn global_coincidence_checker_with_partial<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        tol: f64,
        snap_to_ends: bool,
        objects: [Option<O>; 2],
    ) -> (Coincidence<O>, Result<()>);
    fn deform_to_end_point_targets(
        &mut self,
        k: &Kernel,
        tgt_start: Option<Point3>,
        tgt_end: Option<Point3>,
        want_new_curve: bool,
        start_tan: Option<Vec3>,
        start_tan_type: InValueType,
        end_tan: Option<Vec3>,
        end_tan_type: InValueType,
    ) -> Result<Option<Self>>;
    fn deform_to_end_point_targets_on_surface(
        &mut self,
        k: &Kernel,
        tgt_start: Option<Point3>,
        tgt_end: Option<Point3>,
        want_new_curve: bool,
        start_tan: Option<Vec3>,
        start_tan_type: InValueType,
        end_tan: Option<Vec3>,
        end_tan_type: InValueType,
        surface: Option<(
            &crate::surface::surface::Surface,
            Option<crate::nurbs::b_spline_surface_n_lib::p2::OrientType>,
        )>,
    ) -> Result<Option<Self>>;
}

impl CurveInGeometry9Part8 for Curve {
    /// [`Curve::drop_point`] keeping the curve's cache for the global solve in slot
    /// `index` of `caches` (see [`DropPointCaches`]).
    ///
    /// # Errors
    ///
    /// As [`Curve::drop_point`].
    #[allow(clippy::too_many_arguments)]
    fn drop_point_in(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        point: Point3,
        vec_to_inside: Option<Vec3>,
        dist_tol: f64,
        guess: Option<f64>,
        op: SolverOperation,
        caches: &mut DropPointCaches,
        index: usize,
    ) -> Result<DroppedPoint> {
        if caches.0.len() <= index {
            caches.0.resize_with(index + 1, || None);
        }
        let mut fresh = None;
        let slot = caches.0.get_mut(index).unwrap_or(&mut fresh);
        self.drop_point_cached(k, interval, point, vec_to_inside, dist_tol, guess, op, slot)
    }

    /// `GlobalPointSolveSTEP`: the line, hyperbola, ellipse and parabola overrides;
    /// the base passes the call to [`Curve::global_point_solve`]. `this` names the
    /// curve in the solutions (the hyperbola's, ellipse's and parabola's name no
    /// object, see their units); `analytic` names the analytic replacement the base
    /// solve may answer from ([`GlobalPointSolveOptions::analytic_handle`]: upstream's
    /// pointer to the cache's analytic curve).
    ///
    /// # Errors
    ///
    /// Those of the hyperbola and parabola overrides and of
    /// [`Curve::global_point_solve`].
    fn global_point_solve_step<O: SolutionObject>(
        &mut self,
        k: &Kernel,
        step_interval: &Extent1d,
        op: SolverOperation,
        test_point: Point3,
        dist_tol: f64,
        target_distance: Option<f64>,
        vectors: Option<&[Vec3]>,
        requested: SolutionRequested,
        this: Option<O>,
        analytic: Option<O>,
    ) -> Result<Vec<Solution<O>>> {
        let owner = self.owner();
        match self.kind_mut() {
            CurveKind::Line(l) => {
                Ok(l.global_point_solve_step(step_interval, op, test_point, dist_tol, this))
            }
            CurveKind::Hyperbola(h) => {
                let sols = h.global_point_solve_step(
                    k,
                    step_interval,
                    op,
                    test_point,
                    dist_tol,
                    target_distance,
                    requested,
                    owner,
                )?;
                Ok(sols
                    .iter()
                    .map(|s| {
                        let mut r: Solution<O> = Solution::new();
                        r.solution_type = s.solution_type;
                        r.num_variables = s.num_variables;
                        r.start = s.start;
                        r.end = s.end;
                        r.num_objects = s.num_objects;
                        r.nodes = s.nodes;
                        r
                    })
                    .collect())
            }
            CurveKind::Ellipse(e) => {
                let sols = e.global_point_solve_step(
                    k,
                    op,
                    test_point,
                    dist_tol,
                    target_distance,
                    requested,
                )?;
                Ok(sols
                    .iter()
                    .map(|s| {
                        let mut r: Solution<O> = Solution::new();
                        r.solution_type = s.solution_type;
                        r.num_variables = s.num_variables;
                        r.start = s.start;
                        r.end = s.end;
                        r.num_objects = s.num_objects;
                        r.nodes = s.nodes;
                        r
                    })
                    .collect())
            }
            CurveKind::Parabola(p) => {
                let sols = p.global_point_solve_step(
                    k,
                    owner,
                    step_interval,
                    op,
                    test_point,
                    dist_tol,
                    target_distance,
                    requested,
                )?;
                Ok(sols
                    .iter()
                    .map(|s| {
                        let mut r: Solution<O> = Solution::new();
                        r.solution_type = s.solution_type;
                        r.num_variables = s.num_variables;
                        r.start = s.start;
                        r.end = s.end;
                        r.num_objects = s.num_objects;
                        r.nodes = s.nodes;
                        r
                    })
                    .collect())
            }
            _ => {
                let opts = GlobalPointSolveOptions {
                    target_distance,
                    opt_vectors: vectors,
                    handle: this,
                    analytic_handle: analytic,
                    zone_tol_3d: None,
                };
                Ok(self
                    .global_point_solve(
                        k,
                        step_interval,
                        op,
                        test_point,
                        dist_tol,
                        requested,
                        &opts,
                    )?
                    .as_slice()
                    .to_vec())
            }
        }
    }

    /// Not upstream (case 3e, WR-647): whether a stretch of this curve over which `other`
    /// stays within tolerance is an approach rather than a coincidence. The stretch runs
    /// from the parameter pair `first` to `last` (this curve's, then `other`'s), and
    /// `distance_between` is the largest distance between the curves over it. An approach
    /// keeps one side without vanishing: the separation across this curve does not change
    /// sides between the two ends, and the largest distance is above numeric zero. A
    /// separation that changes sides is a crossing seen through the tolerance, and one that
    /// vanishes has no side. The side is taken across this curve, with its tangent's
    /// component removed. Where an end of one curve runs past the other's end, it drops
    /// onto that end. The pair's difference then points along the curves, forward at one
    /// end and back at the other, for two curves that lie on each other, and upstream took
    /// that for a crossing.
    ///
    /// The face/face tangency witness ([`crate::intersect::curve_class::witness`]) asks it
    /// of a merged range's own ends.
    ///
    /// # Errors
    ///
    /// Those of the evaluations.
    fn approaches_without_crossing(
        &self,
        k: &Kernel,
        other: &Self,
        first: (f64, f64),
        last: (f64, f64),
        distance_between: f64,
    ) -> Result<bool> {
        let this_a = self.evaluate_point(k, first.0)?;
        let this_b = self.evaluate_point(k, last.0)?;
        let other_a = other.evaluate_point(k, first.1)?;
        let other_b = other.evaluate_point(k, last.1)?;
        let separation_a = self.across_tangent(k, first.0, other_a - this_a)?;
        let separation_b = self.across_tangent(k, last.0, other_b - this_b)?;
        let scaled_zero = EFF_ZERO * (1.0 + max2(this_a.max_dimension(), this_b.max_dimension()));
        let changes_sides = separation_a.length() > scaled_zero
            && separation_b.length() > scaled_zero
            && separation_a.dot(separation_b) < 0.0;
        Ok(!changes_sides && distance_between > scaled_zero)
    }

    /// [`Curve::global_coincidence_checker`] for a caller that ignores its status, as
    /// upstream's callers that read `rSolutions` whatever the call returned: the check
    /// and, with its error, the solutions it had added before failing (the end to end
    /// point solutions; a split check adds its parts only once all of them succeeded).
    fn global_coincidence_checker_with_partial<O: SolutionObject>(
        &self,
        k: &Kernel,
        interval: &Extent1d,
        other: &Self,
        other_interval: &Extent1d,
        tol: f64,
        snap_to_ends: bool,
        objects: [Option<O>; 2],
    ) -> (Coincidence<O>, Result<()>) {
        let mut caches = [None, None];
        let mut calls = 0;
        let mut out = Coincidence {
            additional_work_needed: false,
            solutions: Vec::new(),
        };
        let r = self.global_coincidence_checker_into(
            k,
            interval,
            other,
            other_interval,
            tol,
            snap_to_ends,
            objects,
            0,
            &mut caches,
            &mut calls,
            &mut out,
        );
        (out, r)
    }

    /// `DeformToEndPointTargets`: moves the curve ends to `tgt_start` / `tgt_end` and
    /// sets the end tangents as `start_tan_type` / `end_tan_type` ask. A line uses
    /// its own override (edited in place for unconstrained tangents, else a new
    /// B-spline); a B-spline is edited in place; any other curve becomes a new
    /// B-spline (the NURB of a curve derived from B-splines, else an approximation)
    /// deformed to the targets and returned. Nothing happens when nothing is asked.
    ///
    /// # Errors
    ///
    /// `InvalidInput` when a new curve is needed but `want_new_curve` is false; those
    /// of the line and B-spline deformations; [`SolidError::Unported`] for the
    /// approximation of curves not derived from B-splines (`SmCurve::ApproximateCurve`,
    /// unit `curve.curve_p1`).
    fn deform_to_end_point_targets(
        &mut self,
        k: &Kernel,
        tgt_start: Option<Point3>,
        tgt_end: Option<Point3>,
        want_new_curve: bool,
        start_tan: Option<Vec3>,
        start_tan_type: InValueType,
        end_tan: Option<Vec3>,
        end_tan_type: InValueType,
    ) -> Result<Option<Self>> {
        self.deform_to_end_point_targets_on_surface(
            k,
            tgt_start,
            tgt_end,
            want_new_curve,
            start_tan,
            start_tan_type,
            end_tan,
            end_tan_type,
            None,
        )
    }

    /// Deforms endpoints, retaining a curve on a matching `surface` by editing its
    /// parameter-space curve. `orientation` reverses the UV target assignment when
    /// it is opposite. This is the optional-surface branch of the upstream method.
    ///
    /// # Errors
    ///
    /// Those of [`Self::deform_to_end_point_targets`], surface comparison and point
    /// dropping; `InvalidInput` when the UV curve does not derive from a B-spline.
    fn deform_to_end_point_targets_on_surface(
        &mut self,
        k: &Kernel,
        tgt_start: Option<Point3>,
        tgt_end: Option<Point3>,
        want_new_curve: bool,
        start_tan: Option<Vec3>,
        start_tan_type: InValueType,
        end_tan: Option<Vec3>,
        end_tan_type: InValueType,
        surface: Option<(
            &crate::surface::surface::Surface,
            Option<crate::nurbs::b_spline_surface_n_lib::p2::OrientType>,
        )>,
    ) -> Result<Option<Self>> {
        let same_or_free =
            |t: InValueType| t == InValueType::Same || t == InValueType::Unconstrained;

        // no work - no requested changes
        if tgt_start.is_none()
            && tgt_end.is_none()
            && same_or_free(start_tan_type)
            && same_or_free(end_tan_type)
        {
            return Ok(None);
        }

        if let (Some((surface, orientation)), CurveKind::CrvOnSurf(curve)) =
            (surface, self.kind_mut())
        {
            if !want_new_curve {
                return Err(SolidError::invalid_input(
                    OP_DEFORM,
                    "ppOptNewCurve must be NonNULL for non SmBSplineCurve_TYPE curves",
                ));
            }
            if surface.approx_eq(k, curve.surface())? {
                let ends = curve.uv_curve().ends(k)?;
                let domain = surface.natural_uv_domain_with_nurb(k)?;
                let drop_target = |target: Option<Point3>,
                                   current: Point3|
                 -> Result<Option<Point3>> {
                    let Some(target) = target else {
                        return Ok(None);
                    };
                    let options = crate::surface::surface::p5::DropPointOptions {
                        guess_uv: Some(crate::math::Vec2::new(current.x, current.y)),
                        ..Default::default()
                    };
                    // (status ignored upstream; as the fork a failed drop is passed on
                    // and a target that does not drop onto the surface has no UV
                    // point, SM_ERR, tangency-labs/smlib 8311f8e)
                    let dropped = surface.drop_point::<crate::surface::surface::p4::NoObject>(
                        k, target, &domain, &options,
                    )?;
                    if !dropped.success {
                        return Err(SolidError::curve(OP_DEFORM, CurveFailure::TargetDidNotDrop));
                    }
                    let uv = dropped.result_uv;
                    Ok(Some(Point3::new(uv.x, uv.y, 0.0)))
                };
                let start = drop_target(tgt_start, ends.start)?;
                let end = drop_target(tgt_end, ends.end)?;
                let (start, end) = if orientation
                    == Some(crate::nurbs::b_spline_surface_n_lib::p2::OrientType::Opposite)
                {
                    (end, start)
                } else {
                    (start, end)
                };
                let uv = curve.uv_curve_mut();
                if !uv.is_kind_of(crate::curve::curve::p2::BSPLINE_CURVE_TYPE) {
                    return Err(SolidError::invalid_input(
                        OP_DEFORM,
                        "the UV curve must derive from SmBSplineCurve",
                    ));
                }
                let replacement = uv.deform_to_end_point_targets(
                    k,
                    start,
                    end,
                    true,
                    None,
                    InValueType::Same,
                    None,
                    InValueType::Same,
                )?;
                if let Some(mut replacement) = replacement {
                    // (status ignored upstream; passed on as the fork before the UV
                    // curve is replaced, so a failure leaves it as it was,
                    // tangency-labs/smlib 8311f8e)
                    replacement.convert_to_2d(k)?;
                    curve.set_uv_curve(replacement)?;
                }
                return Ok(None);
            }
        }

        let dim = self.dim();
        let mut new_curve = match self.kind_mut() {
            // SmLines - edited in place when both tangent types are unconstrained,
            // otherwise outputs a new deformed BSplineCurve
            CurveKind::Line(l) => {
                return Ok(l
                    .deform_to_end_point_targets(
                        tgt_start,
                        tgt_end,
                        want_new_curve,
                        start_tan,
                        start_tan_type,
                        end_tan,
                        end_tan_type,
                    )?
                    .map(Self::from));
            }

            // SmBSplineCurves - edited in place
            CurveKind::BSpline(c) => {
                c.deform_to_end_point_targets(
                    tgt_start,
                    tgt_end,
                    start_tan,
                    start_tan_type,
                    end_tan,
                    end_tan_type,
                )?;
                return Ok(None);
            }

            // arrive here when the curve is neither a line nor a B-spline
            _ if !want_new_curve => {
                return Err(SolidError::invalid_input(
                    OP_DEFORM,
                    "ppOptNewCurve must be NonNULL for non SmBSplineCurve_TYPE curves",
                ));
            }

            // for derived BSpline types: copy the Nurb curve as a plain BSplineCurve
            CurveKind::Hyperbola(h) => {
                let nurb = h.base.get_or_create_gw_nurb()?;
                BSplineCurve::from_gw_nurb(dim, nurb)
            }
            CurveKind::Ellipse(e) => {
                // GetOrCreateGwNurbPointer: the virtual MakeNurb when missing
                if e.base.gw_nurb().is_none() {
                    ignore_status(e.make_nurb(k))?;
                }
                let nurb = e.base.get_or_create_gw_nurb()?;
                BSplineCurve::from_gw_nurb(dim, nurb)
            }
            CurveKind::Parabola(p) => {
                let nurb = p.base_mut().get_or_create_gw_nurb()?;
                BSplineCurve::from_gw_nurb(dim, nurb)
            }

            // not derived BSpline type: build a new approximation BSplineCurve
            _ => {
                let ivl = self.natural_interval();
                let breaks = [ivl.min(), ivl.max()];
                let opts = ApproximateCurveOptions {
                    create_analytics: false,
                    match_parameterization: false,
                    just_copy_bsplines: true,
                };
                // (upstream ignores the status and dereferences the new curve)
                let approx = self.approximate_curve(
                    k,
                    &breaks,
                    approx_tol_3d(k, SmallTopoType::default()),
                    &opts,
                )?;
                match approx.curve.into_kind() {
                    CurveKind::BSpline(c) => c,
                    _ => {
                        return Err(SolidError::invalid_input(
                            OP_DEFORM,
                            "the approximation is not an SmBSplineCurve",
                        ))
                    }
                }
            }
        };

        // Deform new approximate BSplineCurve to the TgtEnd values
        new_curve.deform_to_end_point_targets(
            tgt_start,
            tgt_end,
            start_tan,
            start_tan_type,
            end_tan,
            end_tan_type,
        )?;
        Ok(Some(Self::from(new_curve)))
    }
}
