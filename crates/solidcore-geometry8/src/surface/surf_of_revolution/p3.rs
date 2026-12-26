// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surf_of_revolution::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surf_of_revolution::p3::*;
pub(crate) use ::solidcore_geometry6::surface::surf_of_revolution::p3::*;
pub(crate) use ::solidcore_geometry7::surface::surf_of_revolution::p3::*;
use crate::methods::*;

use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p2::CurvePropertyType;
use crate::curve::curve::p4::is_degenerate_base;
use crate::curve::curve::p5::local_property_analysis;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::ellipse::{Ellipse, EllipseOptions, PolarConversion};
use crate::curve::iso_curve::IsoCurve;
use crate::error::surface::{AnalyticCheck, SurfaceFailure};
use crate::error::{ignore_status, ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::{line_point_distance, StartPlanePoint};
use crate::geom::global_solver::{
    GlobalSolve, GlobalSolver, OperationCategory, SolutionRequested, SolverOperation,
};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType, SortKey,
};
use crate::geom::tol::are_same;
use crate::geom::tol::contact_tol_3d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{min2, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_DEG, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, IsoCurveOptions, SurfParamType,
};
use crate::nurbs::geom::Rectangle;
use crate::nurbs::srf_basic::Direction;
use crate::surface::surface::p2::{Surface, SurfaceIntersection, TsectCurveType};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};

use super::p1::{
    gen_adjust_step_interval, gen_base, gen_base_mut, gen_with_out_of_bounds, not_b_spline,
    SurfOfRevolution, SweepIsoFn, OP_GEN,
};

/// `SmSurface::LocalPointSolve(domain, operation, point, guess, ..)`: whether an answer
/// was found and the solution.
pub fn surface_local_point_solve<O: Copy>(
    k: &Kernel,
    surface: &SurfOfRevolution,
    domain: &Extent2d,
    operation: SolverOperation,
    point: Point3,
    guess: Point2,
) -> Result<(bool, Solution<O>)> {
    // the SmSurface body (surface.surface_p5), on a Surface holding a copy
    let surface = Surface::from(surface.clone_exact());
    let r = surface.local_point_solve::<O>(k, domain, operation, point, guess)?;
    Ok((r.found, r.solution))
}

/// `SmIsoCurve::LocalPropertyAnalysis(ivl, SM_CP_POINT_INVERSION, guess, NULL, &point,
/// bFoundAnswer, sSol)`: whether an answer was found and the solution (the solution as
/// left by a failure, as upstream reads it then too).
pub fn iso_point_inversion(
    k: &Kernel,
    iso: &IsoCurve,
    interval: &Extent1d,
    guess: f64,
    point: Point3,
) -> Result<(Result<bool>, Solution<()>)> {
    let mut sol: Solution<()> = Solution::new();
    let r = local_property_analysis(
        k,
        iso,
        interval,
        CurvePropertyType::PointInversion,
        guess,
        None,
        &[point],
        &mut sol,
    );
    if let Err(e) = &r {
        if e.is_unported_or_cancelled() {
            return Err(e.clone());
        }
    }
    Ok((r, sol))
}

/// Methods of [`SurfOfRevolution`] that need more than its own crate has.
pub trait SurfOfRevolutionInGeometry8Part2: Sized {
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
        notify: &mut EditNotify<'_>,
    ) -> Result<()>;
    fn transform_using(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        iso: SweepIsoFn<'_>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()>;
    fn transform_using_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        iso: SweepIsoFn<'_>,
        depth: usize,
        notify: &mut EditNotify<'_>,
    ) -> Result<()>;
    fn drop_point_fast<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        operation: SolverOperation,
        test_point: Point3,
        in_pointing_vector: Option<Vec3>,
        distance_tolerance: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        this: Option<O>,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    #[allow(clippy::type_complexity)]
    fn drop_point_fast_using<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        operation: SolverOperation,
        test_point: Point3,
        in_pointing_vector: Option<Vec3>,
        distance_tolerance: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        this: Option<O>,
        step_point: &dyn Fn(&Kernel, Point2) -> Result<Point3>,
        evaluate_point: &dyn Fn(&Kernel, Point2) -> Result<Point3>,
        local_solve: &dyn Fn(
            &Kernel,
            &Extent2d,
            SolverOperation,
            Point3,
            Point2,
        ) -> Result<(bool, Solution<O>)>,
    ) -> Result<SolutionArray<O>>;
    #[allow(clippy::too_many_arguments)]
    fn far_side_drop(
        &self,
        k: &Kernel,
        gen: &Curve,
        gen_nurb_ivl: &Extent1d,
        sp: &StartPlanePoint,
        operation: SolverOperation,
        distance_tolerance: f64,
        opts: &GlobalPointSolveOptions<'_, GenHandle>,
    ) -> Result<Option<(f64, SolutionArray<GenHandle>)>>;
}

impl SurfOfRevolutionInGeometry8Part2 for SurfOfRevolution {
    /// [`Self::transform`] at geometry depth `depth`, with the edit notifications of
    /// the NURB transform ([`BSplineSurface::transform_notifying`]) sent through
    /// `notify`.
    fn transform_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        self.transform_using_at_depth(k, rotate_n_move, scale, &Self::own_sweep_iso, depth, notify)
    }

    /// [`Self::transform`] with the polar converter rebuilt from the sweep iso curves
    /// of `iso` (upstream's virtual `CreateIsoParametricCurve`: a derived class such
    /// as `SmTorus` passes its override), and the edit notifications of the NURB
    /// transform sent through `notify`.
    fn transform_using(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        iso: SweepIsoFn<'_>,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        self.transform_using_at_depth(k, rotate_n_move, scale, iso, 0, notify)
    }

    fn transform_using_at_depth(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        iso: SweepIsoFn<'_>,
        depth: usize,
        notify: &mut EditNotify<'_>,
    ) -> Result<()> {
        let identity_scale = Vec3::new(1.0, 1.0, 1.0);

        // no work - identity transform
        if rotate_n_move.is_identity(EFF_ZERO) && scale.is_none_or(|s| s.approx_eq(identity_scale))
        {
            return Ok(());
        }

        // check input and get scaling value - only allow uniform scaling
        let mut d_scale = 1.0;
        if let Some(s) = scale {
            if !are_same(s.x, s.y) || !are_same(s.x, s.z) || s.x < EFF_ZERO {
                return Err(SolidError::surface(
                    OP_XFORM,
                    SurfaceFailure::ScaleNotUniform,
                ));
            }
            d_scale = s.x;
        }

        // scale current surface placement
        let mut sphere_place = Axis2Placement::IDENTITY;
        sphere_place.set_canonical(
            self.position.origin() * d_scale,
            self.position.x_axis(),
            self.position.y_axis(),
        )?;

        // apply rotation to scaled placement, update surface placement
        self.position = sphere_place.transform_axis2_placement(rotate_n_move);

        // transform the GenCurve (status ignored)
        let gen = self
            .gen_curve
            .as_mut()
            .ok_or_else(|| SolidError::surface(OP_GEN, SurfaceFailure::SurfaceWithoutGenerator))?;
        ignore_status(gen.transform_at_depth(k, rotate_n_move, scale, depth + 1))?;

        // apply transformation to underlying Nurb
        if self.base.nurb.is_some() {
            self.base
                .transform_notifying(rotate_n_move, scale, notify)?;
        }

        // update PolarConverter
        ignore_status(self.rebuild_polar_converter(k, iso))?;
        Ok(())
    }

    /// Drops `test_point` onto the surface over the NURB domain `uv_domain`
    /// (`DropPointFast`): the point is swung about the axis onto the generator's
    /// plane and dropped onto the generator over the domain's generator interval
    /// (`GlobalPointSolve` with `operation`, `distance_tolerance`, `target_distance`
    /// and `requested`); each drop at each swing angle (two on a seam or the axis,
    /// unless `in_pointing_vector` picks one; at the ends of a periodic generator the
    /// vector also picks between the ends) becomes a solution `(u, v)` named `this`
    /// with its distance as value, inside `uv_domain` (and, intersecting, within the
    /// tolerance), sorted by value in a minimising global solver.
    ///
    /// # Errors
    ///
    /// `SM_ERR` without polar conversion, for a non-planar generator, for a point
    /// outside the sweep interval (callers then run a general solver) or when the
    /// iso curve inversion of an inexact angle fails; those of the start-plane
    /// transform, the generator solve, the conversions and evaluations;
    /// [`SolidError::Unported`] for an inexact angle (`SmSurface::LocalPointSolve`,
    /// unit `surface.surface_p5`).
    fn drop_point_fast<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        operation: SolverOperation,
        test_point: Point3,
        in_pointing_vector: Option<Vec3>,
        distance_tolerance: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        this: Option<O>,
    ) -> Result<SolutionArray<O>> {
        self.drop_point_fast_using(
            k,
            uv_domain,
            operation,
            test_point,
            in_pointing_vector,
            distance_tolerance,
            target_distance,
            requested,
            this,
            &|k, uv| self.evaluate_step_point(k, uv),
            &|_, uv| self.base.evaluate_point(uv),
            &|k, domain, operation, point, guess| {
                surface_local_point_solve(k, self, domain, operation, point, guess)
            },
        )
    }

    /// [`Self::drop_point_fast`] with upstream's virtual calls on `this` supplied by
    /// the derived class (`SmCone`, `SmSphere`, `SmTorus`): `step_point` is its
    /// `EvaluateSTEPPoint`, `evaluate_point` its `EvaluatePoint`, and `local_solve`
    /// its `LocalPointSolve` (`found` and the solution).
    ///
    /// # Errors
    ///
    /// Those of [`Self::drop_point_fast`] and of the callbacks.
    #[allow(clippy::too_many_arguments)] // upstream's argument list plus the virtuals
    #[allow(clippy::type_complexity)]
    fn drop_point_fast_using<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        operation: SolverOperation,
        test_point: Point3,
        in_pointing_vector: Option<Vec3>,
        distance_tolerance: f64,
        target_distance: Option<f64>,
        requested: SolutionRequested,
        this: Option<O>,
        step_point: &dyn Fn(&Kernel, Point2) -> Result<Point3>,
        evaluate_point: &dyn Fn(&Kernel, Point2) -> Result<Point3>,
        local_solve: &dyn Fn(
            &Kernel,
            &Extent2d,
            SolverOperation,
            Point3,
            Point2,
        ) -> Result<(bool, Solution<O>)>,
    ) -> Result<SolutionArray<O>> {
        // no work - can't convert to polar coordinates - does not have a planar generator
        if !self.have_polar_conversion() {
            return Err(SolidError::surface(
                OP_DROP,
                SurfaceFailure::PolarConversionImpossible,
            ));
        }
        if !self.planar_generator {
            return Err(SolidError::surface(
                OP_DROP,
                SurfaceFailure::GeneratorNotPlanar,
            ));
        }

        // the generator with the surface's out-of-bounds flag
        let gen_own = self.gen()?;
        let tmp = gen_with_out_of_bounds(gen_own, self.base.is_out_of_bounds_enabled());
        let gen = tmp.as_ref().unwrap_or(gen_own);

        // construct and init global solver
        let mut gs: GlobalSolver<'_, O> = GlobalSolver::new_with_kernel(k);
        gs.set_3d_tolerance(distance_tolerance);
        gs.set_solver_operation(operation);
        gs.set_solution_requested(SolutionRequested::All);
        gs.set_operation_category(OperationCategory::Minimize);
        gs.set_solutions(SolutionArray::new());
        gs.set_best_answer_so_far_sq(BIG_DOUBLE);
        if let Some(t) = target_distance {
            gs.set_at_distance(t);
        }

        // swing the point back to the plane of the generator curve - return error for
        // exterior points
        let sp = self.transform_point_to_start_plane(test_point, distance_tolerance, false)?;
        let inside = sp.inside;
        let mut num_angles = sp.angles_deg.len();
        let mut angles_deg = [
            sp.angles_deg.first().copied().unwrap_or(0.0),
            sp.angles_deg.get(1).copied().unwrap_or(0.0),
        ];

        // when point is not in sweep interval
        if !inside {
            return Err(Failure::new(OP_DROP, SurfaceFailure::PointOutsideSweep)
                .with_status(crate::error::SM_ERR)
                .into_error());
        }

        // For testPoints on seams and given a pointing vector - only keep the specified
        // solution
        if num_angles == 2 {
            if let Some(v) = in_pointing_vector {
                let dot = v.dot(self.position.y_axis());
                if dot > EFF_ZERO_SQRT {
                    // Keep start parameter of periodic surface
                    num_angles = 1;
                } else if dot < -EFF_ZERO_SQRT {
                    // Keep end parameter of periodic surface
                    num_angles = 1;
                    angles_deg[0] = angles_deg[1];
                }
            }
        }

        // get the generator curve's nurb interval (SetMinMax's status is ignored: a
        // reversed pair leaves the "inside out" init)
        let mut gen_nurb_ivl = Extent1d::new();
        let _ = if self.swap_uv {
            gen_nurb_ivl.set_min_max(uv_domain.min().x, uv_domain.max().x)
        } else {
            gen_nurb_ivl.set_min_max(uv_domain.min().y, uv_domain.max().y)
        };

        // drop the rotated point to the generator curve
        let gen_handle = GenHandle(0, gen.natural_interval());
        let opts = GlobalPointSolveOptions {
            target_distance,
            opt_vectors: None,
            handle: Some(gen_handle),
            analytic_handle: Some(GenHandle(2, gen_handle.1)),
            zone_tol_3d: None,
        };
        let gen_solutions = gen.global_point_solve(
            k,
            &gen_nurb_ivl,
            operation,
            sp.point,
            distance_tolerance,
            requested,
            &opts,
        )?;

        // not upstream (SCX catalogue 85): a generator that reaches past the axis (a spindle
        // torus's tube) puts the points it has there on the far side, at the opposite swing
        // angle. Upstream drops the point only at its own angle, which misses them: the
        // surface's points at the opposite angle are the generator's points seen from the
        // point mirrored across the axis in the start plane, so that point is dropped too.
        let far_side = self.far_side_drop(
            k,
            gen,
            &gen_nurb_ivl,
            &sp,
            operation,
            distance_tolerance,
            &opts,
        )?;

        // init a solution object
        let mut sol: Solution<O> = Solution::new();
        sol.solution_type = SolutionType::SingleValue;
        sol.num_objects = 1;
        sol.objects[0] = this;
        sol.nodes[0] = None;
        sol.num_variables = 2;

        let circle = self
            .polar_curve()
            .ok_or_else(|| SolidError::surface(OP_DROP, SurfaceFailure::NoPolarConverter))?;
        let mut passes: Vec<(f64, &SolutionArray<GenHandle>)> = angles_deg
            .iter()
            .take(num_angles)
            .map(|&angle| (angle, &gen_solutions))
            .collect();
        if let Some((angle, solutions)) = &far_side {
            passes.push((*angle, solutions));
        }

        // for every rotation angle (normally 1, 2 for points on seams; one more for a
        // generator past the axis)
        for (angle, gen_solutions) in passes {
            let num_gen = gen_solutions.len();
            // convert the angles (degrees) to NURBS parameters
            let (mut u_parameter, exact_conversion) = self
                .polar
                .convert_to_nurbs_parameter(k, circle, angle, 0.0)?;

            // for every drop point to generator curve solution
            for cr_sol in gen_solutions.as_slice() {
                // get generator curve parameter
                let t = cr_sol.start.param(0)?;

                // Resolve ambiguities with cpOptInPointingVector if present.
                if !exact_conversion {
                    // get surface isoCurve in the generator curve param direction
                    let srf_param = if self.swap_uv {
                        SurfParamType::U
                    } else {
                        SurfParamType::V
                    };
                    let iso = IsoCurve::new(self.base.clone(), srf_param, t, true, true);
                    let nurb_ivl = iso.natural_interval();

                    // when isoCurve is degenerate - use Interval min
                    if is_degenerate_base(k, &iso, EFF_ZERO, None)? {
                        u_parameter = nurb_ivl.min();
                    } else {
                        // get the 3dDropPoint
                        let pnt = step_point(k, Point2::new(angle, t))?;

                        // transform the DropPoint coordinates
                        let (r, sol3) = iso_point_inversion(k, &iso, &nurb_ivl, u_parameter, pnt)?;
                        match r {
                            Ok(true) => u_parameter = sol3.start.param(0)?,
                            Ok(false) => {
                                return Err(SolidError::surface(
                                    OP_DROP,
                                    SurfaceFailure::Defect {
                                        why: "the inversion of the surface's own point at the \
                                              drop's angle and generator parameter onto the \
                                              NURB's iso circle at that parameter found no \
                                              answer; point and circle both come from this \
                                              surface, not from the caller",
                                    },
                                ))
                            }
                            Err(e) => {
                                return Err(Failure::new(
                                    OP_DROP,
                                    SurfaceFailure::CurveInversionFailed,
                                )
                                .caused_by(e)
                                .into_error())
                            }
                        }
                    }
                }

                // when more than 1 drop point was found and a specified direction is
                // given for a periodic genCurve
                if num_gen > 1 {
                    if let Some(v) = in_pointing_vector {
                        if gen.is_periodic(k, &gen_nurb_ivl)? {
                            // skip solution when solution is ivl min and PointingVector
                            // opposes curve tangent
                            if are_same(t, gen_nurb_ivl.min()) {
                                let pv = gen.evaluate(k, t, 1, true, true)?;
                                let d1 = pv.get(1).copied().unwrap_or(Vec3::UNDEF);
                                if d1.dot(v) < -EFF_ZERO_SQRT {
                                    continue;
                                }
                            }

                            // skip solution when solution is ivl max and PointingVector
                            // does not oppose curve tangent
                            if are_same(t, gen_nurb_ivl.max()) {
                                let pv = gen.evaluate(k, t, 1, true, true)?;
                                let d1 = pv.get(1).copied().unwrap_or(Vec3::UNDEF);
                                if d1.dot(v) > EFF_ZERO_SQRT {
                                    continue;
                                }
                            }
                        }
                    }
                }

                // set the solution parameters
                if self.swap_uv {
                    sol.start.parameters[0] = t;
                    sol.start.parameters[1] = u_parameter;
                } else {
                    sol.start.parameters[0] = u_parameter;
                    sol.start.parameters[1] = t;
                }

                // get the surface UVpoint
                let mut uv = Point2::new(sol.start.parameters[0], sol.start.parameters[1]);
                if !exact_conversion {
                    let (found, s) = local_solve(k, uv_domain, operation, test_point, uv)?;
                    sol = s;
                    if found {
                        uv = Point2::new(sol.start.parameters[0], sol.start.parameters[1]);
                    }
                }

                // Skip solution if not in requested domain
                if !uv_domain.contains_point(uv, 0.0) {
                    continue;
                }

                // set SolutionValue = dropSurfacePoint to TestPoint distance
                let surf_pnt = evaluate_point(k, uv)?;
                sol.start.solution_value = test_point.distance(surf_pnt);

                // skip intersection solutions whose value exceed the DistanceTolerance
                if operation == SolverOperation::Intersect
                    && sol.start.solution_value > distance_tolerance
                {
                    continue;
                }

                // put the solution into the output
                gs.add_sorted_solution(&sol, SortKey::BySolutionValue, true)?;
            }
        }

        // all done
        Ok(gs.set_solutions(SolutionArray::new()))
    }

    /// Not upstream (SCX catalogue 85): the drops onto the generator of the point `sp`
    /// mirrored across the axis in the start plane, with the swing angle opposite the
    /// point's, mapped into the sweep. A generator point past the axis (radial coordinate
    /// `-rho`) at swing angle `a` is the surface point at radius `rho` on the side of angle
    /// `a + 180`, so the distance from the point at angle `a + 180` to the surface's
    /// points on its own side, swung back by 180 degrees, is the distance from the mirrored
    /// point to the generator; only the drops on the generator's part past the axis are
    /// kept. `None` when the generator keeps to the point's side of the axis (its whole
    /// hull's radial coordinates are all above `-distance_tolerance`) or its hull is not
    /// known, when the point is on the axis, when the opposite angle is outside the sweep,
    /// or when no drop lies past the axis.
    #[allow(clippy::too_many_arguments)] // the drop's own arguments
    fn far_side_drop(
        &self,
        k: &Kernel,
        gen: &Curve,
        gen_nurb_ivl: &Extent1d,
        sp: &StartPlanePoint,
        operation: SolverOperation,
        distance_tolerance: f64,
        opts: &GlobalPointSolveOptions<'_, GenHandle>,
    ) -> Result<Option<(f64, SolutionArray<GenHandle>)>> {
        let origin = self.position.origin();
        let x_axis = self.position.x_axis();
        let z_axis = self.position.z_axis();
        if sp.dist_to_z_axis <= distance_tolerance {
            return Ok(None);
        }
        // the whole generator's hull: a generator whose hull is not known, or keeps to the
        // point's side of the axis, has no points past it, and upstream's drop stands
        let Some(hull) = gen.piece_hull_points(&gen.natural_interval()) else {
            return Ok(None);
        };
        let past_axis = hull
            .iter()
            .any(|&(p, err)| (p - origin).dot(x_axis) + err < -distance_tolerance);
        if !past_axis {
            return Ok(None);
        }
        let Some(&angle) = sp.angles_deg.first() else {
            return Ok(None);
        };
        let opposite =
            self.anal_uv_domain
                .u_interval()
                .contains_periodic_value(angle + 180.0, 360.0, -1.0);
        if !opposite.contained {
            return Ok(None);
        }
        let foot = origin + z_axis * (sp.point - origin).dot(z_axis);
        let mirrored = foot * 2.0 - sp.point;
        // every drop, then only those on the generator's part past the axis: they are the
        // surface's points on the point's own side. A drop on the generator's near part is
        // a point on the far side of the surface (a saddle of the distance, not a nearest
        // point), which upstream's own drop already covers from the point's side.
        let all = gen.global_point_solve(
            k,
            gen_nurb_ivl,
            operation,
            mirrored,
            distance_tolerance,
            SolutionRequested::All,
            opts,
        )?;
        let mut solutions = SolutionArray::new();
        for sol in all.as_slice() {
            let t = sol.start.param(0)?;
            let p = gen.evaluate_point(k, t)?;
            if (p - origin).dot(x_axis) < -distance_tolerance {
                solutions.add(sol);
            }
        }
        if solutions.is_empty() {
            return Ok(None);
        }
        Ok(Some((opposite.periodic_value, solutions)))
    }
}
