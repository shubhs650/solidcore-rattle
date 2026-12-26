// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p5` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p5::*;
pub(crate) use ::solidcore_geometry6::surface::surface::p5::*;
pub(crate) use ::solidcore_geometry7::surface::surface::p5::*;
pub(crate) use ::solidcore_geometry8::surface::surface::p5::*;
use crate::methods::*;

use crate::curve::curve::p1::ApproximateCurveOptions;
use crate::curve::curve::p2::evaluate_geometric as curve_evaluate_geometric;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::error::nurbs::BSplineFailure;
use crate::error::surface::{SolveInput, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd, ExtentPointType};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{
    GlobalSolver, PreferredSolution, SolutionPairType, SolutionRequested, SolverOperation,
};
use crate::geom::local_solve_nd::{BoundaryHandler, LocalSolveNd, TerminationReason};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::{
    OwnDomains, ParameterDomains, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{are_same, ZONE_TOL_3D};
use crate::geom::vector2d::Vec2;
use crate::kernel::Kernel;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;

use super::p1::{
    evaluate_1st_derivatives, make_surface_cache, FindPsNormalEnfo, SurfaceSolveContext,
};
use super::p2::{LsiGlobalSolver, SurfaceEval, B_SPLINE_SURFACE_TYPE};
use super::p4::is_point_on_normal;
use super::p4::NoObject;
use super::p7::{drop_result_verdict, load_guesses, DropVerdict, SpGlobalSolver};
use super::{Surface, SurfaceKind};

// ---- LocalSurfaceSurfaceIntersect (from an image-space guess) -----------------------------------

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry9Part12: Sized {
    #[allow(clippy::too_many_arguments)]
    fn local_surface_surface_intersect_xyz<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain1: &Extent2d,
        surface2: &Self,
        uv_domain2: &Extent2d,
        surface3: &Self,
        uv_domain3: &Extent2d,
        xyz_guess1: Point3,
        opt_xyz_guess2: Option<Point3>,
    ) -> Result<(bool, Solution<O>)>;
}

impl SurfaceInGeometry9Part12 for Surface {
    /// The local intersection of this surface and two others near the image-space guess
    /// `xyz_guess1` (or `opt_xyz_guess2` when the first does not project): each surface's
    /// nearest point is found with a global point solve, then the local
    /// three-surface solve (`surface.surface_p3`) refines them
    /// (`LocalSurfaceSurfaceIntersect`). Faces' tolerances are `1e-5` for surfaces no
    /// face owns.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`]: `GetFace`/`SmFace::GetTolerance` for an owned surface
    /// without the face tolerance cached ([`Surface::owner_zone_tol_3d`]), and those of
    /// building the untrimmed surface caches ([`make_surface_cache`]). The status of the
    /// UV-guess `LocalSurfaceSurfaceIntersect` is ignored, as upstream (no answer).
    #[allow(clippy::too_many_arguments)] // upstream's argument list
    fn local_surface_surface_intersect_xyz<O: SolutionObject>(
        &self,
        k: &Kernel,
        uv_domain1: &Extent2d,
        surface2: &Self,
        uv_domain2: &Extent2d,
        surface3: &Self,
        uv_domain3: &Extent2d,
        xyz_guess1: Point3,
        opt_xyz_guess2: Option<Point3>,
    ) -> Result<(bool, Solution<O>)> {
        // GWC:TODO - upstream's magic numbers for the tolerance
        // GetFace() ? its tolerance (cached on the surface; UNPORTED(topology.face_p2)
        // for a bare face handle) : 1e-05
        // Proof (unreachable): a B-rep face's surface carries the face tolerance
        // (Brep::sync_face_surface_tolerance invariant, see Surface::face_zone_tol_3d); 0
        // hits in the green difftest sweep.
        let face_tol = |s: &Self| -> Result<f64> { Ok(s.face_zone_tol_3d()?.unwrap_or(1e-05)) };
        let tol1 = face_tol(self)?;
        let tol2 = face_tol(surface2)?;
        let tol3 = face_tol(surface3)?;
        let new_tol = 10.0 * (tol1 + tol2 + tol3);

        let kernel = k;
        for surface in [self, surface2, surface3] {
            // The corner solver only drops points onto these clear, unowned screw
            // offsets. It does not read the standalone subdivision tree. Check
            // the same surface evaluations used to set up that tree and let the
            // global point solver build the search data it actually uses.
            if surface.is_unowned_normal_offset_screw() || kernel.context.doing_boolean() {
                super::p1::cache_tolerances(kernel, surface)?;
            } else {
                make_surface_cache(kernel, surface, None::<NoObject>)?;
            }
        }

        // nearest point of each surface without trim-boundary point testing (statuses
        // ignored upstream; passed on as the fork does, WR-663, tangency-labs/smlib 21dcf69)
        let nearest =
            |s: &Self, domain: &Extent2d, fallback_domain: &Extent2d| -> Result<Option<Point2>> {
                let mut sols = s.global_point_solve_point_test_off::<O>(
                    kernel,
                    None,
                    domain,
                    SolverOperation::Minimize,
                    xyz_guess1,
                    new_tol,
                    None,
                    SolutionRequested::Single,
                )?;
                if sols.is_empty() {
                    if let Some(g2) = opt_xyz_guess2 {
                        sols = s.global_point_solve_point_test_off::<O>(
                            kernel,
                            None,
                            fallback_domain,
                            SolverOperation::Minimize,
                            g2,
                            new_tol,
                            None,
                            SolutionRequested::Single,
                        )?;
                    }
                }
                sols.get(0)
                    .map(|f| Ok(Point2::new(f.start.param(0)?, f.start.param(1)?)))
                    .transpose()
            };

        // (upstream passes the first surface's domain to the second guess of surfaces
        // two and three)
        let Some(uv1) = nearest(self, uv_domain1, uv_domain1)? else {
            return Ok((false, Solution::new()));
        };
        let Some(uv2) = nearest(surface2, uv_domain2, uv_domain1)? else {
            return Ok((false, Solution::new()));
        };
        let Some(uv3) = nearest(surface3, uv_domain3, uv_domain1)? else {
            return Ok((false, Solution::new()));
        };

        // find surf/surf/surf intersection in this neighborhood (status ignored upstream:
        // a failing solve leaves rbFoundAnswer FALSE and rSolution untouched; passed on
        // as the fork does)
        let mut solution = Solution::new();
        let Some(sss) = self.local_surface_surface_intersect(
            k, uv_domain1, surface2, uv_domain2, surface3, uv_domain3, uv1, uv2, uv3,
        )?
        else {
            return Ok((false, solution));
        };
        solution.solution_type = SolutionType::SingleValue;
        solution.start.solution_value = sss.distance;
        *solution.start.param_mut(0)? = sss.uv1.x;
        *solution.start.param_mut(1)? = sss.uv1.y;
        *solution.start.param_mut(2)? = sss.uv2.x;
        *solution.start.param_mut(3)? = sss.uv2.y;
        *solution.start.param_mut(4)? = sss.uv3.x;
        *solution.start.param_mut(5)? = sss.uv3.y;
        Ok((true, solution))
    }
}

/// `SmCSGlobalSolver::IdenticalSolutions`: solutions are `[t, u, v]` of a curve and
/// `surface`.
///
/// # Errors
///
/// Those of the parent and of the singularity and seam tests.
pub fn cs_identical_solutions<O: SolutionObject>(
    k: &Kernel,
    base: &GlobalSolver<'_, O>,
    surface: Option<&Surface>,
    sol1: &Solution<O>,
    sol2: &Solution<O>,
) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
    cs_identical_solutions_in(k, base, surface, None, sol1, sol2, &OwnDomains)
}

/// [`cs_identical_solutions`] reading the parameter intervals of the solutions'
/// objects through `domains` (the solve's operands, which upstream's objects are).
///
/// # Errors
///
/// As [`cs_identical_solutions`].
pub fn cs_identical_solutions_in<O: SolutionObject>(
    k: &Kernel,
    base: &GlobalSolver<'_, O>,
    surface: Option<&Surface>,
    curve: Option<&Curve>,
    sol1: &Solution<O>,
    sol2: &Solution<O>,
    domains: &dyn ParameterDomains<O>,
) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
    surface_identical_solutions(k, base, surface, curve, sol1, sol2, 1, true, domains)
}

/// `SmCSIGlobalSolver::IdenticalSolutions`: as [`cs_identical_solutions`].
///
/// # Errors
///
/// Those of the parent and of the singularity and seam tests.
pub fn csi_identical_solutions<O: SolutionObject>(
    k: &Kernel,
    base: &GlobalSolver<'_, O>,
    surface: Option<&Surface>,
    sol1: &Solution<O>,
    sol2: &Solution<O>,
) -> Result<(SolutionPairType, Option<PreferredSolution>)> {
    csi_identical_solutions_in(k, base, surface, None, sol1, sol2, &OwnDomains)
}
