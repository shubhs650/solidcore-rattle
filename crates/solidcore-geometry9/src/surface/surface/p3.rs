// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p3::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p3::*;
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
use super::p1::{
    crossed_seam_or_pole, evaluate_1st_derivatives, evaluate_2nd_derivatives,
    evaluate_normal_section as smsurf_evaluate_normal_section, FindPsNormalEnfo, SsNormalizeEnfo,
    SspIntersectEnfo, SssIntersectEnfo, SurfaceSolveContext, MAX_STEP_RATIO,
};
use super::p2::evaluate_geometric as smsurf_evaluate_geometric;
use super::p2::{GeometricProperties, SurfaceEvaluate};
use super::p4::NoObject;
use super::p7::{approx_derivative_lengths, check_seam_drop};
use super::{Surface, SurfaceKind};

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part10: Sized {
    fn calculate_tight_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
    ) -> Result<Extent3d>;
    fn continuation_fold(&self, k: &Kernel, domain: &Extent2d) -> Result<Option<ContinuationFold>>;
    fn step_normal(&self, k: &Kernel, uv: Point2) -> Result<Option<(Vec3, f64)>>;
    fn step_normal_with_noise(&self, k: &Kernel, uv: Point2) -> Result<Option<(Vec3, f64, f64)>>;
    fn local_plane_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        xsect_tol_3d: f64,
        uv_guess: Point2,
        other_uv_guess: Point2,
        plane_origin: Point3,
        plane_normal: Vec3,
    ) -> Result<Option<LocalSurfaceSolution>>;
    fn unevaluated_guess_solution(
        &self,
        k: &Kernel,
        other: &Surface,
        operation: SolverOperation,
        guess: &[f64],
    ) -> Result<Option<LocalSurfaceSolution>>;
    fn local_surface_solve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        operation: SolverOperation,
        opt_vectors: &[Vec3],
        uv_guess: Point2,
        other_uv_guess: Point2,
    ) -> Result<Option<LocalSurfaceSolution>>;
    fn local_surface_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain1: &Extent2d,
        surface2: &Surface,
        uv_domain2: &Extent2d,
        surface3: &Surface,
        uv_domain3: &Extent2d,
        uv_guess1: Point2,
        uv_guess2: Point2,
        uv_guess3: Point2,
    ) -> Result<Option<LocalSssSolution>>;
}

impl SurfaceInGeometry9Part10 for Surface {
    /// The tight axis-aligned box of the surface over `uv_domain`
    /// (`CalculateTightBoundingBox`): for a B-spline-based surface with fewer than three
    /// control points in each direction, the box of its four corner points; otherwise
    /// the points maximising the signed distance along `±x`, `±y`, `±z` over the domain
    /// (`SM_SR_ALL` global solves, statuses ignored), and the tight boxes of the four
    /// boundary iso curves of the domain.
    ///
    /// # Errors
    ///
    /// Those of the boundary iso curves and their boxes; [`SolidError::Unported`] from
    /// the solves and evaluations.
    fn calculate_tight_bounding_box(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
    ) -> Result<Extent3d> {
        use crate::geom::global_solver::SolutionRequested;
        use crate::nurbs::b_spline_surface::SurfParamType;

        let mut tight_box = Extent3d::new();
        // the statuses SMLib drops here are passed on, as the fork (WR-663,
        // tangency-labs/smlib 21dcf69)

        // Special case for 2x2 B-Spline surfaces (SM_CAST_NONNULL_PTR(SmBSplineSurface)):
        let bspline_based = !matches!(
            self.kind(),
            SurfaceKind::OffsetSurface(_)
                | SurfaceKind::CurveBounded(_)
                | SurfaceKind::Step(_)
                | SurfaceKind::SrfInVolume(_)
        );
        if bspline_based
            && self.number_control_points(k, SurfParamType::U) < 3
            && self.number_control_points(k, SurfParamType::V) < 3
        {
            // This works even if the domain is different from the natural domain
            // (statuses passed on):
            for (u, v) in [
                (uv_domain.min().x, uv_domain.min().y),
                (uv_domain.max().x, uv_domain.min().y),
                (uv_domain.min().x, uv_domain.max().y),
                (uv_domain.max().x, uv_domain.max().y),
            ] {
                tight_box.add_point(self.evaluate_point(k, Point2::new(u, v))?);
            }
            return Ok(tight_box);
        } // end 2x2 B-Spline check.

        // Loop on three directions, positive then negative (statuses ignored)
        let mut dir_vec = Vec3::new(1.0, 0.0, 0.0); // +/- x
        for idx in 0..3 {
            if idx == 1 {
                dir_vec = Vec3::new(0.0, 1.0, 0.0); // +/- y
            }
            if idx == 2 {
                dir_vec = Vec3::new(0.0, 0.0, 1.0); // +/- z
            }
            for side in 0..2 {
                if side == 1 {
                    dir_vec = -dir_vec;
                }
                let solutions = super::p4::global_point_solve_starts(
                    k,
                    self,
                    uv_domain,
                    SolverOperation::Signed3dDirectedMaximize,
                    dir_vec,
                    EFF_ZERO_SQRT,
                    SolutionRequested::All,
                )?;
                for sol in &solutions {
                    let mut eval = super::p2::SurfaceEval::with_uv(
                        k,
                        Some(self),
                        sol.parameters.first().copied().unwrap_or(0.0),
                        sol.parameters.get(1).copied().unwrap_or(0.0),
                    );
                    // (`SER` on the fork's `SetUV`)
                    tight_box.add_point(eval.pos()?);
                }
            }
        }

        // Now do the boundaries.  [B203]
        for (param, ivl) in [
            (SurfParamType::U, uv_domain.u_interval()),
            (SurfParamType::V, uv_domain.v_interval()),
        ] {
            for iso in [ivl.min(), ivl.max()] {
                let curve = self
                    .create_iso_parametric_curve(k, param, iso, 0.0, Some(uv_domain), false)?
                    .curve;
                let crv_box = curve.calculate_tight_bounding_box(k, &curve.natural_interval())?;
                tight_box = tight_box.union(&crv_box);
            }
        }
        Ok(tight_box)
    }

    /// The first fold of this surface (with out-of-bounds evaluation on) over `domain`
    /// in its STEP parameters, on the `21 x 21` grid `CoverCoincidentSurface`'s fold rule
    /// samples (WR-407): two neighbouring samples whose unit normals turn back
    /// (`!(dot > 0)`, so a NaN dot refuses), a sample past the natural domain whose normal
    /// vanishes (not longer than `SM_EFF_ZERO_SQRT` times the normal at the natural
    /// domain's centre, the fork's cut-off, or than its own rounding bound), or a sample
    /// that cannot be evaluated or whose normal is not finite. Inside the natural domain
    /// (boundary included), a sample whose computed normal is no longer than its own
    /// rounding bound ([`Surface::step_normal_with_noise`]; an exact zero included, as
    /// at a degenerate edge where `Du` and `Dv` are parallel) has no direction and
    /// witnesses nothing; the next sample along its row and its column is compared with
    /// the last one before it that has a direction, so a reversal across it is still
    /// found.
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn continuation_fold(&self, k: &Kernel, domain: &Extent2d) -> Result<Option<ContinuationFold>> {
        // An affine plane with out-of-bounds evaluation enabled has identical constant
        // derivatives `du = x_axis * uv_scale.x`, `dv = y_axis * uv_scale.y` at every grid
        // sample, and `certify_no_fold` proves every finite positive-width rectangle.
        if let SurfaceKind::Plane(plane) = self.kind() {
            if out_of_bounds_enabled(self) == Some(true) {
                let (lo, hi) = (domain.min(), domain.max());
                if lo.x.is_finite()
                    && lo.y.is_finite()
                    && hi.x.is_finite()
                    && hi.y.is_finite()
                    && crate::geom::certified::above(hi.x, lo.x)
                    && crate::geom::certified::above(hi.y, lo.y)
                {
                    let centre = self.step_uv_domain().evaluate(0.5, 0.5);
                    let [_, du, dv] = plane.first_partials(centre);
                    let normal = du.cross(dv);
                    let length = normal.length();
                    let noise = 2.0 * crate::nurbs::math::gamma(4) * du.length() * dv.length();
                    let cutoff = EFF_ZERO_SQRT * length;
                    if length.is_finite()
                        && noise.is_finite()
                        && length.partial_cmp(&cutoff) == Some(core::cmp::Ordering::Greater)
                        && length > noise
                    {
                        let unit = normal / length;
                        if unit.dot(unit).partial_cmp(&0.0) == Some(core::cmp::Ordering::Greater) {
                            return Ok(None);
                        }
                    }
                }
            }
        }
        // The natural domain and the length of the normal at its centre, the scale of the
        // continuation's vanishing-normal cut-off.
        let natural = self.step_uv_domain();
        let centre = natural.evaluate(0.5, 0.5);
        let Some((_, reference)) = self.step_normal(k, centre)? else {
            return Ok(Some(ContinuationFold::NotEvaluated { uv: centre }));
        };
        let cutoff = EFF_ZERO_SQRT * reference;
        // The last sample with a direction in each grid column (fixed v), and its uv.
        let mut column: [Option<(Point2, Vec3)>; NUM_FOLD_SAMPLES] = [None; NUM_FOLD_SAMPLES];
        for ii in 0..NUM_FOLD_SAMPLES {
            // The last sample with a direction in this grid row (fixed u).
            let mut row: Option<(Point2, Vec3)> = None;
            for (jj, above) in column.iter_mut().enumerate() {
                let uv = domain.evaluate(
                    ii as f64 / NUM_FOLD_SAMPLES_DENOM,
                    jj as f64 / NUM_FOLD_SAMPLES_DENOM,
                );
                let Some((normal, length, noise)) = self.step_normal_with_noise(k, uv)? else {
                    return Ok(Some(ContinuationFold::NotEvaluated { uv }));
                };
                // A non-finite normal, or a bound that overflowed (it would skip a sample
                // that has a direction), refuses.
                if !length.is_finite() || !noise.is_finite() {
                    return Ok(Some(ContinuationFold::NotEvaluated { uv }));
                }
                // Past the natural domain, a normal that vanishes (not above the fork's
                // cut-off, `!(length > cutoff)`, so an incomparable cut-off refuses too)
                // refuses, as one with no direction (within its rounding bound) does:
                // neither is skipped there. A pole or a cusp the continuation runs into
                // would become a singularity of the merged face. The refusal is sampled and
                // conservative: a continuation sample just past one of the surface's own
                // degenerate edges can be below the cut-off too, and also refuses. (A NaN
                // `uv` would count as inside; the grid of a finite domain has none.)
                if !Extent2d::from_points(uv, uv).is_contained_by(&natural, 0.0)
                    && (length.partial_cmp(&cutoff) != Some(core::cmp::Ordering::Greater)
                        || length <= noise)
                {
                    return Ok(Some(ContinuationFold::Vanishes {
                        uv,
                        length,
                        cutoff,
                        noise,
                    }));
                }
                // Inside the natural domain, no direction: within the cross product's own
                // rounding (also an exact zero, and a normal whose length underflows).
                if length <= noise {
                    continue;
                }
                let unit = normal / length;
                for (neighbour, other) in [row, *above].into_iter().flatten() {
                    let dot = unit.dot(other);
                    if dot.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
                        return Ok(Some(ContinuationFold::TurnsBack { uv, neighbour, dot }));
                    }
                }
                row = Some((uv, unit));
                *above = Some((uv, unit));
            }
        }
        // No sampled witness: the samples alone prove nothing between them, so the
        // continuation must be proved free of folds
        // ([`super::fold_certificate::certify_no_fold`]).
        Ok(
            match super::fold_certificate::certify_no_fold(k, self, &natural, domain)? {
                FoldCertificate::Proved => None,
                FoldCertificate::NotProved { uv, reason } => {
                    Some(ContinuationFold::NotCertified { uv, reason })
                }
            },
        )
    }

    /// The normal (`Du × Dv`) and its length at `uv` in the STEP parameterisation
    /// (`EvaluateSTEP(uv, 1, 1, .., TRUE, ..)`); `None` when the evaluation fails, which
    /// `CoverCoincidentSurface`'s fold rule treats as "not coincident".
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn step_normal(&self, k: &Kernel, uv: Point2) -> Result<Option<(Vec3, f64)>> {
        Ok(self
            .step_normal_with_noise(k, uv)?
            .map(|(n, length, _)| (n, length)))
    }

    /// [`Surface::step_normal`] with the length below which the computed normal has no
    /// direction: `2 γ_4 |Du| |Dv|` of the computed derivatives. Each component of
    /// `Du × Dv` is `a b - c d` in two products and a difference, so the computed
    /// normal `n'` is off the exact cross product `n` of the computed derivatives by
    /// `|e| <= √2 γ_2 |Du| |Dv|`. A computed length (three squares, a sum of three and
    /// a root) is within `γ_4` relative of the true one. So a computed `|n'|` above
    /// `2 γ_4 |Du| |Dv|` (computed lengths) gives `|n'| > |e|` in exact arithmetic,
    /// hence `n' · n >= |n'| (|n'| - |e|) > 0`: the computed direction is within 90
    /// degrees of the cross product's. At or below it the direction is not determined.
    ///
    /// # Errors
    ///
    /// Those of the evaluation.
    fn step_normal_with_noise(&self, k: &Kernel, uv: Point2) -> Result<Option<(Vec3, f64, f64)>> {
        let Some(d) = ignored(self.evaluate_step(k, uv, 1, 1, EvaluateFlags::default()))? else {
            return Ok(None);
        };
        let (Some(du), Some(dv)) = (
            d.get(1).and_then(|row| row.first()).copied(),
            d.first().and_then(|row| row.get(1)).copied(),
        ) else {
            return Ok(None);
        };
        let normal = du.cross(dv);
        let noise = 2.0 * crate::nurbs::math::gamma(4) * du.length() * dv.length();
        Ok(Some((normal, normal.length(), noise)))
    }

    /// The point where this surface and `other` meet the plane through `plane_origin`
    /// with normal `plane_normal`, near the guesses (`LocalPlaneSurfaceIntersect`);
    /// `None` when no solution within `xsect_tol_3d` was found.
    ///
    /// # Errors
    ///
    /// Those of the solver and of the evaluations.
    fn local_plane_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        xsect_tol_3d: f64,
        uv_guess: Point2,
        other_uv_guess: Point2,
        plane_origin: Point3,
        plane_normal: Vec3,
    ) -> Result<Option<LocalSurfaceSolution>> {
        // allowed interval for the 4 NR unknowns (U0, V0, U1, V1)
        let intervals = domain_intervals(&[uv_domain, other_uv_domain], None);

        // periodicity of 4 NR unknowns (U0, V0, U1, V1)
        let periodicities = [false; 4];

        // initial guesses of 4 NR unknowns (U0, V0, U1, V1)
        let guess = [uv_guess.x, uv_guess.y, other_uv_guess.x, other_uv_guess.y];

        // In some cases like tracing tangency curves we need to get a normal from
        // outside because of the problems with the surface normals being the same.
        let steepest_descent = false;
        // (status ignored upstream; passed on as the fork does, WR-663,
        // tangency-labs/smlib 21dcf69)
        let plane_norm = plane_normal.unitize()?;

        let plane_surface = Plane::from_normal(plane_origin, plane_norm);

        // construct surf/surf/plane
        let node_tol = xsect_tol_3d / 100.0; // max allowed Param Space deviations for solution
        let sq_node_tol = node_tol * node_tol;
        let mut equations = SspIntersectEnfo::new(
            k,
            self,
            other,
            steepest_descent,
            Some(&plane_surface),
            sq_node_tol,
        );
        let mut solver = LocalSolveNd::new(&mut equations, Some(&intervals), Some(&periodicities));

        solver.set_desired_accuracy(EFF_ZERO_SQ);
        solver.set_boundary_handler(BoundaryHandler::TotalBoundaryHits, 3);
        solver.set_maximum_iterations(20);

        // Solve at 4 times tolerance and filter solutions after down to tolerance
        let solution = solver.solve_it(&guess, xsect_tol_3d * 4.0)?;

        // when a solution was found
        if solution.found {
            let uv = uv_at(&solution.x, 0, OP_LOCAL_SOLVE)?;
            let p1 = self.evaluate_point(k, uv)?;
            let other_uv = uv_at(&solution.x, 2, OP_LOCAL_SOLVE)?;
            let p2 = other.evaluate_point(k, other_uv)?;
            let dist = p1.distance(p2);

            // when dist between surf pts is less than dist Tolerance - save a solution
            if dist < xsect_tol_3d {
                return Ok(Some(LocalSurfaceSolution {
                    distance: dist,
                    uv,
                    other_uv,
                }));
            }
        }

        Ok(None)
    }

    /// `local_surface_solve`'s answer at a guess its equations cannot evaluate: for a
    /// minimum only, the guess when both surfaces give points there (the position an
    /// evaluation writes even when its status fails, as at a cone's apex) that coincide
    /// by the equations' own small-gap test (`SsNormalizeEnfo`: `|gap|^2 <
    /// 1000 EFF_ZERO (1 + max |p1|)`); `None` otherwise. A zero gap is the least
    /// distance, so it is a minimum; whether it solves any other operation (a
    /// normalization's parallel normals, a directed minimum's tangents) cannot be
    /// checked without the normal that failed.
    fn unevaluated_guess_solution(
        &self,
        k: &Kernel,
        other: &Surface,
        operation: SolverOperation,
        guess: &[f64],
    ) -> Result<Option<LocalSurfaceSolution>> {
        if operation != SolverOperation::Minimize {
            return Ok(None);
        }
        let uv = uv_at(guess, 0, OP_LOCAL_SOLVE)?;
        let other_uv = uv_at(guess, 2, OP_LOCAL_SOLVE)?;
        let (Some(p1), Some(p2)) = (
            self.evaluate_point_written(k, uv)?,
            other.evaluate_point_written(k, other_uv)?,
        ) else {
            return Ok(None);
        };
        let gap = p2 - p1;
        let tol = EFF_ZERO * 1000.0 * (1.0 + p1.max_dimension());
        let gap_sq = gap.length_squared();
        if gap_sq.is_nan() || gap_sq >= tol {
            return Ok(None);
        }
        Ok(Some(LocalSurfaceSolution {
            distance: p1.distance(p2),
            uv,
            other_uv,
        }))
    }

    /// The local minimum, maximum, normalization (the gap vector perpendicular to both
    /// tangent planes) or signed directed minimum (the gap vector parallel to
    /// `opt_vectors[0]`) of two surfaces near the guesses (`LocalSurfaceSolve`); `None`
    /// when no solution was found.
    ///
    /// # Errors
    ///
    /// Those of the solver and of the evaluations; `InvalidInput` for a signed directed
    /// solve without a vector (upstream dereferences `NULL`).
    fn local_surface_solve(
        &self,
        k: &Kernel,
        uv_domain: &Extent2d,
        other: &Surface,
        other_uv_domain: &Extent2d,
        operation: SolverOperation,
        opt_vectors: &[Vec3],
        uv_guess: Point2,
        other_uv_guess: Point2,
    ) -> Result<Option<LocalSurfaceSolution>> {
        let signed = operation == SolverOperation::Signed3dDirectedMinimize;

        // for SM_SO_3D_SIGNED_DIRECTED_MINIMIZE call SmSSNormalizeENFO solver: the
        // solution value is the Surf1Point/Surf2Point signed gap size in cpOptVectors[0]
        // direction; and a fifth equation to solve.  ALL OTHER CASES call the equations
        // without using the vector.
        let intervals = domain_intervals(
            &[uv_domain, other_uv_domain],
            signed.then(|| Extent1d::from_min_max(-BIG_DOUBLE, BIG_DOUBLE)),
        );
        let periodicities = [false; 5];
        let mut guess = vec![uv_guess.x, uv_guess.y, other_uv_guess.x, other_uv_guess.y];
        if signed {
            guess.push(0.0);
        }
        let n = guess.len();
        let periodicities = periodicities.get(..n).unwrap_or(&[]);

        let mut equations =
            SsNormalizeEnfo::new(k, self, other, operation, Some(opt_vectors), EFF_ZERO_SQ);
        let mut solver = LocalSolveNd::new(&mut equations, Some(&intervals), Some(periodicities));
        solver.set_boundary_handler(BoundaryHandler::TotalBoundaryHits, 8);

        // Solve it
        let solution = solver.solve_it(&guess, EFF_ZERO_SQRT)?;

        // a guess the equations cannot evaluate (a surface without normal there, an
        // apex) is no solver solution (WR-20) and is checked by its points alone
        // (upstream's solver reported it found, handing back the unchecked guess). Only
        // a minimum can be shown, by two coincident points.
        if solver.guess_unevaluated() {
            return self.unevaluated_guess_solution(k, other, operation, &guess);
        }

        if !solution.found {
            // no solutions - exit; when not signed directed, if we terminate because of
            // hitting bounds that is ok in the closest point problem.  We have returned
            // the bound hit in dFoundT.
            if signed
                || solver.termination_reason() != TerminationReason::OutOfBounds
                || operation == SolverOperation::Normalize
            {
                // when normalizing must be within bounds
                return Ok(None);
            }
        }

        // compute Surf1Point/Surf2Point gap distance
        let uv = uv_at(&solution.x, 0, OP_LOCAL_SOLVE)?;
        let p1 = self.evaluate_point(k, uv)?;
        let other_uv = uv_at(&solution.x, 2, OP_LOCAL_SOLVE)?;
        let p2 = other.evaluate_point(k, other_uv)?;
        let mut dist = p1.distance(p2);
        if signed {
            // Gap Vector going from surface1Point to surface2Point
            let gap = p2 - p1;
            let along = opt_vectors
                .first()
                .ok_or_else(|| SolidError::invalid_input(OP_LOCAL_SOLVE, "no direction vector"))?;
            if gap.dot(*along) < 0.0 {
                dist = -dist;
            }
        }

        Ok(Some(LocalSurfaceSolution {
            distance: dist,
            uv,
            other_uv,
        }))
    }

    /// The local intersection of three surfaces (this one, `surface2` and `surface3`)
    /// near the guesses (`LocalSurfaceSurfaceIntersect`); `None` when no solution (or one
    /// with a degenerate surface normal) was found.
    ///
    /// # Errors
    ///
    /// Those of the solver and of the evaluations.
    fn local_surface_surface_intersect(
        &self,
        k: &Kernel,
        uv_domain1: &Extent2d,
        surface2: &Surface,
        uv_domain2: &Extent2d,
        surface3: &Surface,
        uv_domain3: &Extent2d,
        uv_guess1: Point2,
        uv_guess2: Point2,
        uv_guess3: Point2,
    ) -> Result<Option<LocalSssSolution>> {
        // temporarily enable OutOfBounds evaluations for all B-spline based surfaces
        let copy1 = out_of_bounds_copy(self)?;
        let copy2 = out_of_bounds_copy(surface2)?;
        let copy3 = out_of_bounds_copy(surface3)?;
        let s1 = copy1.as_ref().unwrap_or(self);
        let s2 = copy2.as_ref().unwrap_or(surface2);
        let s3 = copy3.as_ref().unwrap_or(surface3);

        // gather parameter bounds into a single array
        let intervals = domain_intervals(&[uv_domain1, uv_domain2, uv_domain3], None);

        // create a periodicity array set to ignore periodicity behavior
        let periodicities = [false; 6];

        // create a current problem parameter value guess array
        let guess = [
            uv_guess1.x,
            uv_guess1.y,
            uv_guess2.x,
            uv_guess2.y,
            uv_guess3.x,
            uv_guess3.y,
        ];

        // Construct the Newton-Raphson Solver class with the surf/surf/surf equation set
        let mut equations = SssIntersectEnfo::new(k, s1, s2, s3, EFF_ZERO_SQ);
        let mut solver = LocalSolveNd::new(&mut equations, Some(&intervals), Some(&periodicities));

        // set the solver's exit behavior for solutions that run outside the boundary
        solver.set_boundary_handler(BoundaryHandler::TotalBoundaryHits, 8);

        // Make the Newton-Raphson solve call
        let solution = solver.solve_it(&guess, EFF_ZERO_SQRT)?;

        // failure case 1 - no solution found
        if !solution.found {
            return Ok(None);
        }

        // failure case 2 - one or more of the surfaces have a degenerate surface normal.
        let [[du1, dv1], [du2, dv2], [du3, dv3]] = equations.srf_tangents;
        let len1 = du1.cross(dv1).length();
        let len2 = du2.cross(dv2).length();
        let len3 = du3.cross(dv3).length();
        if len1 < 1.0e-8 || len2 < 1.0e-8 || len3 < 1.0e-8 {
            return Ok(None);
        }

        // failure case 3 (no unique solution: two or more of the solution point surface
        // normals are parallel) is ok: it happens when removing fillet surface with a
        // miter.

        // find the max distance between any pair of surface evaluations
        let dist = equations.srf_points[0].distance(equations.srf_points[1]);
        let dist2 = equations.srf_points[1].distance(equations.srf_points[2]);
        let dist3 = equations.srf_points[2].distance(equations.srf_points[0]);
        let dist = max3(dist, dist2, dist3);

        Ok(Some(LocalSssSolution {
            distance: dist,
            uv1: uv_at(&solution.x, 0, OP_LOCAL_SOLVE)?,
            uv2: uv_at(&solution.x, 2, OP_LOCAL_SOLVE)?,
            uv3: uv_at(&solution.x, 4, OP_LOCAL_SOLVE)?,
        }))
    }
}

/// `SmSSSIntersectENFO::Evaluate` (the struct is `surface.surface_p1`): `x = [u1 v1 u2 v2
/// u3 v3]`, `F = [S1 - S2, S1 - S3]`; keeps the surface points and tangents of the last
/// evaluation (`m_sSrfPoint*`, `m_sDU*`, `m_sDV*`).
impl EvalNFunctions for SssIntersectEnfo<'_> {
    /// `Evaluate`: never reports an answer found.
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let k = self.kernel;
        if x.len() != 6 || f.len() != 6 {
            return Err(SolidError::invalid_input(
                OP_SSS_INTERSECT,
                "parameter or function array has the wrong length",
            ));
        }
        self.count += 1;

        // evaluate the positions and tangents of the three surfaces
        let surfaces = [self.surface1, self.surface2, self.surface3];
        for (i, surface) in surfaces.iter().enumerate() {
            let uv = uv_at(x, 2 * i, OP_SSS_INTERSECT)?;
            let (p, du, dv) = evaluate_1st_derivatives(k, *surface, uv, Side::Left, Side::Left)?;
            if let (Some(sp), Some(st)) = (self.srf_points.get_mut(i), self.srf_tangents.get_mut(i))
            {
                *sp = p;
                *st = [du, dv];
            }
        }

        // if we have a zero length tangent then we must fail
        if self
            .srf_tangents
            .iter()
            .flatten()
            .any(|t| t.length_squared() < EFF_ZERO_SQ)
        {
            return Err(SolidError::surface(
                OP_SSS_INTERSECT,
                SurfaceFailure::ZeroLengthTangent,
            ));
        }

        // force near zero tangent components to equal zero to prevent matrix inversions
        // of non-invertable matrices
        for t in self.srf_tangents.iter_mut().flatten() {
            *t = snap_tangent(*t);
        }

        let [p1, p2, p3] = self.srf_points;
        let [[du1, dv1], [du2, dv2], [du3, dv3]] = self.srf_tangents;

        // Intersection simply tries to minimize the following six functions
        // fun[0..3] = S1(u1,v1) - S2(u2,v2); fun[3..6] = S1(u1,v1) - S3(u3,v3)
        let s1_minus_s2 = p1 - p2;
        let s1_minus_s3 = p1 - p3;

        // It produces the following Jacobian
        //  | dS1/du1   dS1/dv1  -dS2/du2  -dS2/dv2   0          0         |
        //  | dS1/du1   dS1/dv1  0          0           -dS3/du3  -dS3/dv3 |
        if let Some(jac) = jacobian {
            let rows = [
                (du1.x, dv1.x, du2.x, dv2.x, du3.x, dv3.x),
                (du1.y, dv1.y, du2.y, dv2.y, du3.y, dv3.y),
                (du1.z, dv1.z, du2.z, dv2.z, du3.z, dv3.z),
            ];
            for (k, (a1, b1, a2, b2, a3, b3)) in rows.into_iter().enumerate() {
                jac.set_at(k, 0, a1)?;
                jac.set_at(k, 1, b1)?;
                jac.set_at(k, 2, -a2)?;
                jac.set_at(k, 3, -b2)?;
                jac.set_at(k, 4, 0.0)?;
                jac.set_at(k, 5, 0.0)?;

                jac.set_at(k + 3, 0, a1)?;
                jac.set_at(k + 3, 1, b1)?;
                jac.set_at(k + 3, 2, 0.0)?;
                jac.set_at(k + 3, 3, 0.0)?;
                jac.set_at(k + 3, 4, -a3)?;
                jac.set_at(k + 3, 5, -b3)?;
            }
        }

        // Compute function values
        for (slot, value) in f.iter_mut().zip([
            s1_minus_s2.x,
            s1_minus_s2.y,
            s1_minus_s2.z,
            s1_minus_s3.x,
            s1_minus_s3.y,
            s1_minus_s3.z,
        ]) {
            *slot = value;
        }

        Ok(false)
    }
}
