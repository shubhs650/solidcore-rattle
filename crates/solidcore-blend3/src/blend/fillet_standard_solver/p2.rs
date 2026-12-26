// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Standard fillet solvers (part 2): the constant-radius solver's initial values, the
//! assisted solver's plane solves (with the file-local guess sphere/plane equations), the
//! constant-distance and variable-radius constructors, the variable-radius equations,
//! initial values and geometry recalculation, the surface/surface solver's constructor
//! and geometry, the cross-section generators' `CreateSurface` and the solvers'
//! run-time type queries.
//!
//! Upstream: `source/SMLib/src/SmFilletStandardSolver.cpp`,
//! `source/SMLib/inc/SmFilletStandardSolver.h`.
//!
//! | Rust                                                     | Upstream                                              |
//! |----------------------------------------------------------|-------------------------------------------------------|
//! | [`constant_radius_load_initial_values`], [`ConstantRadiusAssistedFs::load_initial_values`], [`SurfaceSurfaceFs::load_initial_values`] | `SmConstantRadiusFS::LoadInitialValues` |
//! | [`ConstantRadiusOps`]                                    | the `SetupOffsetExtension` virtual of the `SmConstantRadiusFS` classes |
//! | [`GuessSphereEnfo`], [`GuessSphereEnfo::evaluate`]       | `SmGuessSphereSolveENFO` (as `GuessPointOnPlaneSolve` evaluates it), `SmGuessSphereSolveENFO::Evaluate` |
//! | [`ConstantRadiusAssistedFs::guess_point_on_plane_solve`] | `SmConstantRadiusAssistedFS::GuessPointOnPlaneSolve`  |
//! | [`point_on_plane_solve`]                                 | `SmConstantRadiusAssistedFS::PointOnPlaneSolve`       |
//! | [`constant_radius_assisted_is_kind_of`]                  | `SmConstantRadiusAssistedFS::IsKindOf`                |
//! | [`ConstantDistanceFs::from_edgeuse`]                     | `SmConstantDistanceFS::SmConstantDistanceFS`          |
//! | [`VariableRadiusFs::from_edgeuse`]                       | `SmVariableRadiusFS::SmVariableRadiusFS` (edge use)   |
//! | [`VariableRadiusFs::from_surfaces`]                      | `SmVariableRadiusFS::SmVariableRadiusFS` (surfaces)   |
//! | [`VariableRadiusFs::re_calc_fillet_geom`]                | `SmVariableRadiusFS::ReCalcFilletGeom`                |
//! | [`VariableRadiusFs::load_jacobian`]                      | `SmVariableRadiusFS::LoadJacobian`                    |
//! | [`VariableRadiusFs::load_initial_values`]                | `SmVariableRadiusFS::LoadInitialValues`               |
//! | [`VariableRadiusFs::is_kind_of`]                         | `SmVariableRadiusFS::IsKindOf`                        |
//! | `impl FilletSolverOps for VariableRadiusFs`              | the `SmVariableRadiusFS` virtuals (`GetJacobianSize`, `SetupOffsetValues`, `OffsetRadiiCanChange`, `LoadJacobian`, `LoadInitialValues`, `GetType`, `IsKindOf`, `GetSolverType`) |
//! | `impl FilletSolverOps for ConstantDistanceFs`            | the `SmConstantDistanceFS` virtuals (`CanMakeAnalytic`, `GetJacobianSize`, `GetSolverType`, `LoadJacobian`, `LoadInitialValues`, `SetupOffsetValues`, `GetType`, `IsKindOf`) and `GetDistance` |
//! | [`CircularCrossSectionFsg::create_surface`]              | `SmCircularCrossSectionFSG::CreateSurface`            |
//! | [`SurfaceSurfaceFs::new`]                                | `SmSurfaceSurfaceFS::SmSurfaceSurfaceFS`              |
//! | [`SurfaceSurfaceFs::calc_fillet_geom`], [`SurfaceSurfaceFs::calc_fillet_start`], [`SurfaceSurfaceStart`] | `SmSurfaceSurfaceFS::CalcFilletGeom` (up to `GetPseudoBrep`; the rest is `surface_surface`'s) |
//! | [`SurfaceSurfaceFs::is_kind_of`]                         | `SmSurfaceSurfaceFS::IsKindOf`                        |
//!
//! Deviations:
//! - **Object model** as in `blend.fillet_standard_solver_p1` (the solvers are its
//!   structs). The tangent-rollover guess of `SmConstantRadiusFS::LoadInitialValues`
//!   comes from [`ConstantRadiusOps::tangent_rollover_guess`]: every scope that sets
//!   the solver's geometry for the surfaces (`SmFilletGeom::RailEdgeuseIntersect`, the
//!   corners' `ReCalcFilletGeom` scopes) hands the solver that geometry's rail guesses,
//!   taken when the scope starts (`blend::fillet_solver::surfaces`); context-free
//!   callers have none.
//! - **Virtual dispatch.** `SetupOffsetExtension` is dispatched on the solver's class
//!   through [`ConstantRadiusOps`]: `SmSurfaceSurfaceFS` has its own version
//!   (`blend.fillet_standard_solver_p1`); every other constant-radius solver uses the
//!   base `SmFilletSolver::SetupOffsetExtension` (unit `blend.fillet_solver_p1`).
//!   [`point_on_plane_solve`] takes `*this` as a `blend.fillet_solver_p1`
//!   [`FilletSolverOps`] (`dyn`), so `GetJacobianSize`, `LoadInitialValues` and the
//!   `LoadJacobian` its `SmFilletSphereSolveENFO` calls dispatch on the solver's class:
//!   `SmConstantRadiusAssistedFS` (`blend.fillet_custom_solver`'s
//!   `impl FilletSolverOps for ConstantRadiusAssistedFs`) or the custom solvers derived
//!   from it, which inherit the method. `blend.fillet_intersector`'s
//!   `FilletSolverOps::point_on_plane_solve` of all three classes calls it (without a
//!   B-rep).
//! - **Surfaces.** As in `blend.fillet_custom_solver`, `crSurface1` is the caller's
//!   offset surface (a copy when upstream passes `GetSurface(i)`), except for
//!   `SmVariableRadiusFS::LoadInitialValues`, which re-evaluates it after changing the
//!   solver's offset distances: there `None` stands for `GetSurface(lRailIndex)`.
//!   `PointOnPlaneSolve` passes a copy of `*GetSurface(0)` and hands its base extension
//!   back to the solver's offset afterwards, unless the solver's own offset was extended
//!   meanwhile (the custom solvers' `GuessPointOnPlaneSolve`), which upstream does on the
//!   one object. `GuessPointOnPlaneSolve` runs on the solver itself (`&mut`): its
//!   offsets keep the extensions the `SmGuessSphereSolveENFO` evaluations make.
//! - **Constructors.** `SmConstantDistanceFS` and `SmVariableRadiusFS` from an edge use
//!   signal `SM_ERR` (or nothing) for tangent faces and leave a solver without edge
//!   uses or offset surfaces: the same half-built solver is returned (`Ok`). They take
//!   the B-rep mutably (`SmEdgeuse::EvaluateBinormal` may create a UV trim curve).
//!   Every constructor takes the executive's pseudo B-rep ([`FilletBrep`]) and the
//!   solver's identity ([`FilletSolverId`]): the `SmFilletSolver` constructor's default
//!   fillet geometry is stored there (`FilletSolver::new_in`, `CurveBasedFs::new_in`),
//!   and `FinishConstruction` (`FilletSolver::finish_construction`) installs copies of
//!   the offsets into it where upstream calls it: at the end of the
//!   `SmConstantDistanceFS` and edge-use `SmVariableRadiusFS` constructors (not on their
//!   tangent-face early returns), not in the surface `SmVariableRadiusFS` constructor.
//!   A construction that fails after the base leaves that geometry in `pseudo` (the
//!   arena does not delete; upstream's half-built solver holds it).
//! - **`SmGuessSphereSolveENFO`.** [`GuessSphereEnfo`] holds the plane state and the
//!   solver as the `SmConstantRadiusFS` its `Evaluate` casts `m_crFilletSolver` to
//!   (`blend.fillet_standard_solver_p1`'s `GuessSphereSolve` holds it as a
//!   `dyn FilletSolverOps`, which cannot be cast back for the qualified
//!   `SmConstantRadiusFS::LoadJacobian`).
//! - **`ReCalcFilletGeom`** runs `DoLawIntersection` on its `SmFilletIntersector`
//!   (`FilletIntersector::do_law_intersection`), whose overrides step through this
//!   solver's virtuals (`blend.fillet_solver_p4`'s `IntersectorSolver`: the
//!   intersector's surfaces are copies of the solver's offsets, kept at the same offset
//!   distances and base extensions as upstream's one object). The law argument is a copy
//!   of the solver's law (`SmFilletIntersector::EvaluateLawPoint` does not read it).
//!   `SetExtensionFlags` through the `FilletSolverOps` hook is
//!   [`VariableRadiusFs::set_extension_flags`].
//! - **Surface/surface geometry.** `CalcFilletGeom` steps with the ported
//!   `SmFilletSolver::StepSolve` (without a B-rep: the executive of a surface/surface
//!   fillet has none). Its part from `GetPseudoBrep` on needs the live executive's
//!   pseudo-B-rep and original faces (`surface_surface`); without them
//!   [`SurfaceSurfaceFs::calc_fillet_geom`] returns [`SolidError::Unported`] there.
//! - **Arguments.** Out-params become return values (`rbFoundSolution` /
//!   `rTsectPnt`: `Some` point when found). `SmContext` arguments are dropped or become
//!   the [`Kernel`]. The generators' `CreateSurface` take the solver's tolerance and
//!   type (the only solver values they read).
//! - **Indexing.** `rF`, the Jacobian, `crX`, `rGuessT` and `rIntervals` are indexed
//!   with checks: an index upstream would read or write out of bounds is
//!   [`SolidError::InvalidInput`].
//! - No recursion; the loops are bounded by the caller's arrays and the solver's
//!   iteration limits.
//! - **The other rail's guess** (solidcore's, #2826): `LoadInitialValues` makes the other
//!   edge use's UV trim curve where it has none (`GetOrCreateUVTrimCurve`), so the guess on
//!   the other base is the edge use's own UV point. Upstream reads an existing curve only and
//!   otherwise solves globally on the base, which finds a point on a closed surface's seam
//!   once at each end of the period and refuses the two answers.
pub(crate) use ::solidcore_blend1::blend::fillet_standard_solver::p2::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::edge_support::FanParameter;
use crate::blend::fillet_custom_solver::{
    face_owner, offset_compute_inward_vector, offset_evaluate_1st, offset_evaluate_2nd,
    offset_evaluate_point, offset_local_point_solve, surface_global_point_solve,
    unique_surface_foot, ConstantRadiusAssistedFs, InitialValues, JacobianLoad, OffsetSurface,
    SurfaceId,
};
use crate::blend::fillet_geom::p1::{
    FilStatus, FilletBrep, FilletGeomId, FilletSolverId, FilletVertexType,
};
use crate::blend::fillet_intersector::FilletIntersector;
use crate::blend::fillet_law::RoundSection;
use crate::blend::fillet_solver::p1::{
    seam_periods, wrap_closed_directions, FilletSolver, FilletSolverOps, FilletSphereSolveEnfo,
    OffsetSurfaceSlot, SeamDomain,
};
use crate::blend::fillet_solver::p3::{law_station, StepSolveOutcome};
use crate::blend::fillet_solver::p4::IntersectorSolver;
use crate::blend::fillet_standard_solver::p1::SolverRails;
use crate::blend::fillet_standard_solver::p1::{
    constant_radius_is_kind_of, BoundaryTrimmingType, CircularCrossSectionFsg, ConstantDistanceFs,
    ConstantRadiusFs, CurveBasedFs, DistanceInitialValues, FilletLaw, FilletLawKind,
    FilletSolverType, JacobianSurfaces, SurfaceSurfaceFs, VariableRadiusFs,
    CONSTANT_RADIUS_ASSISTED_FS_TYPE, CURVE_BASED_FS_TYPE, FIRST_PARTIALS,
};
use crate::blend::law_corners::{ArcApproximation, LawCornerPieces};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::trace::defect;
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure, TraceFailure};
use crate::error::{ignored, Failure, Result, SolidError};
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::local_solve_nd::{BoundaryHandler, EvalNFunctions, LocalSolveNd, NdSolution};
use crate::geom::matrix::Matrix;
use crate::geom::vector2d::Point2;
use crate::intersect::adv_surface_intersector::NoSurfaceHandle;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::intersect::surface_intersector::p4::LawIntersectionOptions;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::surface::offset_surface::{closed_turn, SS_UNKNOWN};
use crate::surface::surface::p3::{out_of_bounds_enabled, set_out_of_bounds_enabled};
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1 as edgeuse;
use crate::topology::edgeuse::p3 as edgeuse_p3;
use crate::topology::face::p2 as face;
use crate::topology::{edge, vertexuse, Brep, EdgeuseId, ObjectHandle, VertexuseId};

// ---- SmConstantRadiusFS::LoadInitialValues -------------------------------------------------

/// A constant-radius solver of some class (`SmConstantRadiusFS` and its subclasses):
/// its `SmConstantRadiusFS` data and the class's `SetupOffsetExtension` virtual.
pub trait ConstantRadiusOps {
    /// The `SmConstantRadiusFS` data.
    fn constant_radius(&self) -> &ConstantRadiusFs;

    /// The `SmConstantRadiusFS` data, mutable.
    fn constant_radius_mut(&mut self) -> &mut ConstantRadiusFs;

    /// The selected offset object for this context.
    fn offset_surface(&self, rail: usize) -> Result<&OffsetSurface> {
        self.constant_radius().surface(rail)
    }

    /// The same selected offset object for an in-place write.
    fn offset_surface_mut(&mut self, rail: usize) -> Result<&mut OffsetSurface> {
        self.constant_radius_mut().surface_mut(rail)
    }

    /// Reset the selected offset using the actual radius and orientation.
    fn set_offset_by_radius(&mut self, rail: usize) -> Result<()> {
        self.constant_radius_mut().set_offset_by_radius(rail)
    }

    /// The tangent-rollover guess of rail `rail`'s other surface: in the
    /// tangent-rollover case (`GetFilletGeomForSurfaces()` of type
    /// `SM_FG_TANGENT_ROLLOVER`) the UV position stored in a rail vertex use's
    /// intersection point (`None`: no such point, or no such geometry). The geometry
    /// for the surfaces is the solver's, set by the scope that lent its surfaces
    /// (`FilletSolver::tangent_rollover_guess`); context-free callers have none.
    ///
    /// # Errors
    /// `SM_ERR_NULL_POINTER` without the geometry's rail; [`SolidError::InvalidInput`]
    /// for a geometry for the surfaces set outside a lending scope.
    fn tangent_rollover_guess(&self, rail: usize) -> Result<Option<Point2>> {
        self.constant_radius().solver.tangent_rollover_guess(rail)
    }

    /// `SetupOffsetExtension(pSurf, rDomain)` of the solver's class.
    ///
    /// # Errors
    ///
    /// Those of the class's version.
    fn setup_offset_extension(
        &self,
        k: &Kernel,
        surface: &Surface,
        domain: &mut Extent2d,
    ) -> Result<()>;
}

impl ConstantRadiusOps for ConstantRadiusAssistedFs {
    fn constant_radius(&self) -> &ConstantRadiusFs {
        self
    }

    fn constant_radius_mut(&mut self) -> &mut ConstantRadiusFs {
        self
    }

    /// The base `SmFilletSolver::SetupOffsetExtension`.
    ///
    /// # Errors
    ///
    /// Those of [`FilletSolver::setup_offset_extension`].
    fn setup_offset_extension(
        &self,
        k: &Kernel,
        surface: &Surface,
        domain: &mut Extent2d,
    ) -> Result<()> {
        self.solver.setup_offset_extension(k, surface, domain)
    }
}

impl ConstantRadiusOps for SurfaceSurfaceFs {
    fn constant_radius(&self) -> &ConstantRadiusFs {
        &self.base
    }

    fn constant_radius_mut(&mut self) -> &mut ConstantRadiusFs {
        &mut self.base
    }

    /// `SmSurfaceSurfaceFS::SetupOffsetExtension`.
    fn setup_offset_extension(
        &self,
        k: &Kernel,
        surface: &Surface,
        domain: &mut Extent2d,
    ) -> Result<()> {
        SurfaceSurfaceFs::setup_offset_extension(self, k, surface, domain)
    }
}

/// `SmConstantRadiusFS::LoadInitialValues(rbDoSurf2Calcs, lRailIndex, crSrf1Offset,
/// lSurface1Index, rpSrf2Offset, rlSurface2Index, rIntervals, rPeriodicities, rGuessT)`
/// of a solver of class `S`. Without `do_surf2_calcs` nothing is touched (`None`).
/// Otherwise the point of `surface1` at the guess `rGuessT[surface1_index..+2]` is
/// carried to the other rail: through the other edge use's UV trim curve (when it lies
/// on that rail's base surface; made when missing, solidcore's, #2826) or a global point
/// solve on the base when there is none or that UV point is near a parametric
/// degeneracy, then refined by a local point solve on the other
/// offset surface inside its extended base domain. That domain becomes
/// `rIntervals[len(rGuessT)..+2]`, two `false` periodicities and the UV guess are
/// appended. The other base evaluates out of bounds meanwhile (restored on every exit).
///
/// # Errors
///
/// `SM_ERR` when a point solve finds no single solution; those of the evaluations,
/// solves and `SetupOffsetExtension`;
/// [`SolidError::InvalidInput`] for an out-of-range index (upstream reads or writes out
/// of bounds), a rail index above 1, a missing surface, or edge uses without `brep`.
#[allow(clippy::too_many_arguments)]
pub fn constant_radius_load_initial_values<S: ConstantRadiusOps + ?Sized>(
    solver: &mut S,
    k: &Kernel,
    brep: Option<&mut Brep>,
    do_surf2_calcs: bool,
    rail_index: usize,
    surface1: &mut OffsetSurface,
    surface1_index: usize,
    intervals: &mut ExtentNd,
    periodicities: &mut Vec<bool>,
    guess_t: &mut Vec<f64>,
) -> Result<Option<InitialValues>> {
    const OP: &str = OP_CR_INIT;
    // No work - second surface info already calculated.
    if !do_surf2_calcs {
        return Ok(None);
    }

    // get Other OffsetSurface
    if rail_index > 1 {
        return Err(SolidError::invalid_input(OP, "rail index out of range"));
    }
    let other_rail = 1 - rail_index;

    // SmTemporaryChangeValue on the other base's out-of-bounds flag (surface1 is a
    // separate copy: when it has the same base, its copy changes too)
    let base2_id = solver.offset_surface(other_rail)?.base_id;
    let saved2 = enable_base_out_of_bounds(solver.offset_surface_mut(other_rail)?);
    let saved1 = if surface1.base_id == base2_id {
        enable_base_out_of_bounds(surface1)
    } else {
        None
    };
    let r = cr_initial_body(
        solver,
        k,
        brep,
        other_rail,
        surface1,
        surface1_index,
        intervals,
        periodicities,
        guess_t,
    );
    restore_base_out_of_bounds(surface1, saved1);
    restore_base_out_of_bounds(solver.offset_surface_mut(other_rail)?, saved2);
    r
}

/// [`constant_radius_load_initial_values`] inside the temporary change.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn cr_initial_body<S: ConstantRadiusOps + ?Sized>(
    solver: &S,
    k: &Kernel,
    mut brep: Option<&mut Brep>,
    other_rail: usize,
    surface1: &mut OffsetSurface,
    surface1_index: usize,
    intervals: &mut ExtentNd,
    periodicities: &mut Vec<bool>,
    guess_t: &mut Vec<f64>,
) -> Result<Option<InitialValues>> {
    const OP: &str = OP_CR_INIT;
    let fs = solver.constant_radius();
    let surface2 = solver.offset_surface(other_rail)?;
    let mut other_eu = fs.solver.edgeuses.get(other_rail).copied().flatten();
    let base2 = surface2.base_surface();
    let base2_id = surface2.base_id;

    // Get given 3d guess point
    let uv = Point2::new(
        at(guess_t, surface1_index, OP)?,
        at(guess_t, plus(surface1_index, 1, OP)?, OP)?,
    );
    let pnt = offset_evaluate_point(k, surface1, uv)?;

    let mut srf2_guess_uv = Point3::UNDEF;

    // In the tangent-rollover case, the proper uv guess points are set in the TsectPnts
    // of the FilletVertexuses.  They might be on the other side of a seam.
    let rollover_guess = solver.tangent_rollover_guess(1 - other_rail)?;
    if let Some(uv) = rollover_guess {
        srf2_guess_uv.x = uv.x;
        srf2_guess_uv.y = uv.y;
    }

    if rollover_guess.is_none() {
        let mut found_uv = false;

        // If we have edgeuses - use them.
        // If not - drop the GuessPoint to the other surface.

        // But first: if we are rolling on a different face (e.g., doing a rollover),
        // then this is the wrong Edgeuse, and we don't have an appropriate one to use.
        let need_brep = || SolidError::invalid_input(OP, "edge uses without their B-rep");
        if let Some(eu) = other_eu {
            let b = brep.as_deref().ok_or_else(need_brep)?;
            if let Some(f) = edgeuse::face(b, eu)? {
                let same = b.face(f)?.surface.is_some() && base2_id == SurfaceId::Face(f);
                if !same {
                    other_eu = None;
                }
            }
        }

        // Not upstream (#2826): the edge use's own UV point is the guess, so its UV trim
        // curve is made where it has none (an edge a boolean imprinted can come without one).
        // A global solve on the base is no substitute on a closed surface: a point on its
        // seam is found at both ends of the period, and the side of the seam the edge use
        // lies on is the one its trim curve knows. Where the curve cannot be made the edge
        // use has none, as before.
        if let Some(eu) = other_eu {
            let b = brep.as_deref_mut().ok_or_else(need_brep)?;
            let _made = edgeuse_p3::get_or_create_uv_trim_curve(k, b, eu, false, false, true)?;
        }
        let trimmed_eu = match other_eu {
            Some(eu) => {
                let b = brep.as_deref().ok_or_else(need_brep)?;
                edgeuse::uv_trim_curve(b, eu)?.0.map(|_| (b, eu))
            }
            None => None,
        };
        if let Some((b, eu)) = trimmed_eu {
            // Drop pt to the filleted edge, in 3D
            let edge_id = edgeuse::edge(b, eu)?
                .ok_or_else(|| SolidError::invalid_input(OP, "edge use without edge"))?;
            let e = b.edge(edge_id)?;
            let curve = e
                .curve
                .as_ref()
                .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?;
            let ivl = e.interval;
            let sols = curve.global_point_solve(
                k,
                &ivl,
                SolverOperation::Minimize,
                pnt,
                fs.solver.approx_tol_3d,
                SolutionRequested::Single,
                &GlobalPointSolveOptions::<ObjectHandle>::default(),
            )?;
            let [sol] = sols.as_slice() else {
                return Err(SolidError::blend_solver(
                    OP,
                    SolverFailure::NoSingleCurveFoot { count: sols.len() },
                ));
            };

            // get OtherFilletEdge Parameter
            let mut fillet_edge_t = sol.start.param(0)?;

            // If the curve is closed, and the solution is within tol of an
            // end point, snap the solution to whichever end (start or finish)
            // such that the direction that moves towards the interior of the curve
            // also moves generally towards the interior of the surface.
            if curve.is_closed(k, &ivl, 0.0)? {
                let p3 = curve.evaluate_point(k, fillet_edge_t)?;
                let inward = offset_compute_inward_vector(k, surface1, uv)?;
                let snap_tol = 0.001 * curve.approximate_length(k, &ivl, 9, false)?.0;
                let dropped = curve.drop_point(
                    k,
                    &ivl,
                    p3,
                    Some(inward),
                    snap_tol,
                    None,
                    SolverOperation::Minimize,
                )?;
                if dropped.success {
                    fillet_edge_t = dropped.parameter;
                }
            }

            let (uv_curve, _) = edgeuse::uv_trim_curve(b, eu)?;
            let uv_curve = uv_curve
                .ok_or_else(|| SolidError::invalid_input(OP, "edge use without UV curve"))?;
            srf2_guess_uv = uv_curve.evaluate_point(k, fillet_edge_t)?;
            found_uv = true;
        }

        // If we found a uv, check that it's good enough.
        // Check how it looks on the other base surface.
        // If we are near a singularity then use global point solve.
        if found_uv {
            // Check parametric degeneracies:
            // (1) 1st derivs lining up,
            let uv_pnt = Point2::new(srf2_guess_uv.x, srf2_guess_uv.y);
            let flags = EvaluateFlags {
                u_side: Side::Left,
                v_side: Side::Left,
                only_upper_half: true,
                non_zero_tangents: true,
            };
            let mat = base2.evaluate(k, uv_pnt, 1, 1, flags)?;
            let du = mat
                .get(1)
                .and_then(|r| r.first())
                .copied()
                .ok_or_else(|| defect(OP, FIRST_PARTIALS))?;
            let dv = mat
                .first()
                .and_then(|r| r.get(1))
                .copied()
                .ok_or_else(|| defect(OP, FIRST_PARTIALS))?;
            let mut deg = du.angle_between(dv)?;
            deg *= 180.0 / PI;
            // (not a range test: a NaN angle keeps the guess, as upstream)
            #[allow(clippy::manual_range_contains)]
            if deg < 30.0 || deg > 150.0 {
                found_uv = false;
            }

            // (2) one deriv going to zero.
            if du.max_dimension() > 10000.0 * dv.max_dimension()
                || dv.max_dimension() > 10000.0 * du.max_dimension()
            {
                found_uv = false;
            }
        }

        // If we didn't get a good enough uv on surface2, take an edge support's guess, else
        // try a global solve (the closed pipe's seam gives it two feet).
        if !found_uv {
            let fan = fs
                .solver
                .rolled_edges
                .get(other_rail)
                .copied()
                .flatten()
                .map(|rolled| rolled.fan);
            if let Some(g) = edge_support_guess(k, base2, fan, pnt)? {
                srf2_guess_uv.x = g.x;
                srf2_guess_uv.y = g.y;
            } else {
                let base2_domain = base2.natural_uv_domain_with_nurb(k)?;
                let sols = surface_global_point_solve(
                    k,
                    base2,
                    face_owner(brep.as_deref_mut(), base2_id),
                    &base2_domain,
                    pnt,
                    EFF_ZERO_SQ,
                )?;
                let Some(s) = unique_surface_foot(
                    k,
                    base2,
                    surface2.surface.is_periodic(),
                    &base2_domain,
                    &sols,
                )?
                else {
                    return Err(SolidError::blend_trace(
                        OP,
                        TraceFailure::NoSingleSurfaceFoot { count: sols.len() },
                    ));
                };
                srf2_guess_uv.x = s.x;
                srf2_guess_uv.y = s.y;
            }
        }

        // Before we add the rGuessT values, drop point to other offset surface
        // to get a better guess
        let uv_guess = Point2::new(srf2_guess_uv.x, srf2_guess_uv.y);
        let mut domain = base2.natural_uv_domain_with_nurb(k)?;
        solver.setup_offset_extension(k, base2, &mut domain)?; // expands sDomain

        if let Some((sol_uv, dist)) = offset_local_point_solve(k, surface2, &domain, pnt, uv_guess)?
        {
            // when local solve worked: save solution
            let [r0, r1] = fs.fillet_radii;
            if dist < (r0.abs() + r1.abs()) {
                srf2_guess_uv.x = sol_uv.x;
                srf2_guess_uv.y = sol_uv.y;
            }
        } else {
            // use global solve
            let base2_domain = base2.natural_uv_domain_with_nurb(k)?;
            let sols = surface_global_point_solve(
                k,
                base2,
                face_owner(brep, base2_id),
                &base2_domain,
                pnt,
                EFF_ZERO_SQ,
            )?;
            if let Some(s) = unique_surface_foot(
                k,
                base2,
                surface2.surface.is_periodic(),
                &base2_domain,
                &sols,
            )? {
                srf2_guess_uv.x = s.x;
                srf2_guess_uv.y = s.y;
            }
        }
    } // end if not bFoundSrf2UVGuess

    // Start setting the return values:
    // the next two entries in rIntervals and rPeriodicities.
    let mut domain = base2.natural_uv_domain_with_nurb(k)?;
    solver.setup_offset_extension(k, base2, &mut domain)?; // expands sDomain
    let mut ivls = [
        Extent1d::from_min_max(domain.min().x, domain.max().x),
        Extent1d::from_min_max(domain.min().y, domain.max().y),
    ];
    let mut periodic = [false, false];
    // Not upstream (#13538): an offset continued as itself names each of its points by one
    // parameter pair inside its closed turn (`closed_turn`): round the axis it wraps there
    // (WR-650), along a circle generator it ends there. Solved on the extension's multiple
    // turns, a rail end found the right point by another turn's parameters, which the face's
    // trim reads as off the face. The closed turn only narrows the extension
    // ([`within_closed_turn`]): where the extension is shorter than the turn (a face of less
    // than half a turn, extended by half its length either side) it already names each point
    // once, and the solve keeps upstream's interval, not wrapped. Widened to the whole turn,
    // the rail ends of an R 5 round along a 45 degree chamfer round a block's R 7 corners
    // (quarter-turn cylinders and cones) were solved off the extension and the round was
    // refused ("Corner Edge Computation Failure").
    if let Some(dirs) = closed_turn(k, base2)? {
        for ((ivl, p), dir) in ivls.iter_mut().zip(periodic.iter_mut()).zip(dirs) {
            if let Some((closed, wraps)) = dir {
                (*ivl, *p) = within_closed_turn(*ivl, closed, wraps);
            }
        }
    }
    // Not upstream (#15767): the ball's section solve wraps a closed base across its seam
    if fs.solver.seam_domain == SeamDomain::Wrapped {
        for ((ivl, p), period) in ivls
            .iter_mut()
            .zip(periodic.iter_mut())
            .zip(seam_periods(k, base2)?)
        {
            if let Some(period) = period {
                *ivl = period;
                *p = true;
            }
        }
    }

    let surface2_index = guess_t.len();
    let [ivl_u, ivl_v] = ivls;
    *interval_at(intervals, surface2_index, OP)? = ivl_u;
    *interval_at(intervals, plus(surface2_index, 1, OP)?, OP)? = ivl_v;

    periodicities.extend(periodic);

    // set output
    guess_t.push(srf2_guess_uv.x);
    guess_t.push(srf2_guess_uv.y);

    Ok(Some(InitialValues {
        surface2_rail: other_rail,
        surface2_index,
    }))
}

impl ConstantRadiusAssistedFs {
    /// `SmConstantRadiusFS::LoadInitialValues` of a constant-radius (or assisted)
    /// solver: [`constant_radius_load_initial_values`] with the base
    /// `SetupOffsetExtension`.
    ///
    /// # Errors
    ///
    /// Those of [`constant_radius_load_initial_values`] (with
    /// [`FilletSolver::setup_offset_extension`]).
    #[allow(clippy::too_many_arguments)]
    pub fn load_initial_values(
        &mut self,
        k: &Kernel,
        brep: Option<&mut Brep>,
        do_surf2_calcs: bool,
        rail_index: usize,
        surface1: &mut OffsetSurface,
        surface1_index: usize,
        intervals: &mut ExtentNd,
        periodicities: &mut Vec<bool>,
        guess_t: &mut Vec<f64>,
    ) -> Result<Option<InitialValues>> {
        constant_radius_load_initial_values(
            self,
            k,
            brep,
            do_surf2_calcs,
            rail_index,
            surface1,
            surface1_index,
            intervals,
            periodicities,
            guess_t,
        )
    }
}

// ---- SmGuessSphereSolveENFO -----------------------------------------------------------------

/// `SmGuessSphereSolveENFO` (file-local) as `GuessPointOnPlaneSolve` evaluates it: the
/// plane state of its `SmFilletSphereSolveENFO` base, set up as
/// `blend.fillet_standard_solver_p1`'s [`GuessSphereSolve::new`](crate::blend::fillet_standard_solver::p1::GuessSphereSolve::new)
/// does (the plane starts as the "sphere centre and radius", not adjusting), and
/// `m_crFilletSolver` as the `SmConstantRadiusFS` its `Evaluate` casts it to. (That
/// `GuessSphereSolve` holds the solver as a `dyn FilletSolverOps`, which cannot be cast
/// back for the qualified `SmConstantRadiusFS::LoadJacobian`.)
pub struct GuessSphereEnfo<'a> {
    /// `m_vPlaneABC`: plane normal.
    pub plane_abc: Vec3,
    /// `m_dPlaneD`: plane offset.
    pub plane_d: f64,
    /// `m_bPlaneAdjusts`.
    pub plane_adjusts: bool,
    kernel: &'a Kernel,
    solver: &'a mut ConstantRadiusFs,
}

impl<'a> GuessSphereEnfo<'a> {
    /// `SmGuessSphereSolveENFO(crSphereCenter, dSphereRadius, crFilletSolver)`.
    pub fn new(
        k: &'a Kernel,
        sphere_center: Point3,
        sphere_radius: f64,
        solver: &'a mut ConstantRadiusFs,
    ) -> Self {
        Self {
            plane_abc: sphere_center,
            plane_d: sphere_radius,
            plane_adjusts: false,
            kernel: k,
            solver,
        }
    }

    /// `SetPlaneAdjusts`.
    pub fn set_plane_adjusts(&mut self, plane_adjusts: bool) {
        self.plane_adjusts = plane_adjusts;
    }

    /// `SmGuessSphereSolveENFO::Evaluate(crX, rF, pOptJacobian, rbFoundAnswer)`: with a
    /// Jacobian, it and the matching `rF` rows are zeroed; `SmConstantRadiusFS::LoadJacobian`
    /// loads rows 1-3 (from parameter 2, rail 0, `crX[0..2]` on rail 0's surface); row 0
    /// is the plane distance `m_vPlaneABC . F + m_dPlaneD` of the first offset surface's
    /// point at `crX[0..2]` (with plane adjusting, the plane first moves to the line of
    /// the two surfaces' normals through the middle of their points). Returns
    /// `rbFoundAnswer`. Base extensions the evaluations make stay on the solver's
    /// offsets, as upstream's `const` evaluators store them.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when `LoadJacobian` fails; those of the evaluations and unitizations;
    /// [`SolidError::InvalidInput`] for arrays too short (upstream reads or writes past
    /// them) or a missing surface.
    pub fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        mut jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        const OP: &str = OP_GUESS;
        let k = self.kernel;
        let solver = &mut *self.solver;
        let mut found = false;

        if let Some(j) = jacobian.as_deref_mut() {
            for ll in 0..j.num_rows() {
                for mm in 0..j.num_columns() {
                    put_j(j, ll, mm, 0.0, OP)?;
                }
                put(f, ll, 0.0, OP)?;
            }
        }

        let mut num_equations = 1;
        let mut num_parameters = 2;
        let surface = Some(solver.surface(0)?.base_id);
        let mut offsets = [0, 0];
        let rail_index = 0;

        let found_answer = solver
            .load_jacobian(
                k,
                &mut num_equations,
                &mut num_parameters,
                rail_index,
                [surface, None],
                &mut offsets,
                x,
                f,
                jacobian.as_deref_mut(),
            )
            .map_err(|e| as_sm_err(e, OP))?;
        let surf2_offset = offsets[1];

        let uv = Point2::new(at(x, 0, OP)?, at(x, 1, OP)?);
        let (sf, sduf, sdvf) = offset_evaluate_1st(k, solver.surface_mut(0)?, uv)?;

        // Let's try using the plane instead of the sphere equation
        // f0 = A*x + B*y + C*z + D
        // || A*du.x + B*du.y + C*du.z    A*dv.x + B*dv.y + C*dv.z
        if self.plane_adjusts {
            let mut norm1 = sduf.cross(sdvf);
            if norm1.length_squared() < EFF_ZERO_SQ {
                norm1 = offset_evaluate_normal(k, solver.surface_mut(0)?, uv)?;
            }
            let norm1 = norm1.unitize()?;

            let uv2 = Point2::new(
                at(x, surf2_offset, OP)?,
                at(x, plus(surf2_offset, 1, OP)?, OP)?,
            );
            let (sg, sdug, sdvg) = offset_evaluate_1st(k, solver.surface_mut(1)?, uv2)?;

            let mut norm2 = sdug.cross(sdvg);
            if norm2.length_squared() < EFF_ZERO_SQ {
                norm2 = offset_evaluate_normal(k, solver.surface_mut(1)?, uv2)?;
            }
            let norm2 = norm2.unitize()?;

            let plane_orig = (sf + sg) / 2.0;
            let mut plane_abc = norm1.cross(norm2);
            if plane_abc.dot(self.plane_abc) < 0.0 {
                plane_abc = -plane_abc;
            }
            self.plane_abc = plane_abc;
            self.plane_d = -self.plane_abc.dot(plane_orig);
        }

        put(f, 0, self.plane_abc.dot(sf) + self.plane_d, OP)?;

        if let Some(j) = jacobian {
            put_j(j, 0, 0, self.plane_abc.dot(sduf), OP)?;
            put_j(j, 0, 1, self.plane_abc.dot(sdvf), OP)?;
        }

        // Jacobian answer looks good now check our answer to see if we return
        // TRUE for rbFoundAnswer
        if found_answer {
            let scaled_tol = solver.solver.conversion_tol * (1.0 + sf.max_dimension());
            if at(f, 0, OP)?.abs() < scaled_tol {
                found = true;
            }
        }

        Ok(found)
    }
}

impl EvalNFunctions for GuessSphereEnfo<'_> {
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        GuessSphereEnfo::evaluate(self, x, f, jacobian)
    }
}

/// `SmConstantRadiusAssistedFS::IsKindOf`: `SmConstantRadiusAssistedFS_TYPE` or a type
/// a constant-radius solver is.
#[must_use]
pub const fn constant_radius_assisted_is_kind_of(t: i64) -> bool {
    t == CONSTANT_RADIUS_ASSISTED_FS_TYPE || constant_radius_is_kind_of(t)
}

impl ConstantRadiusAssistedFs {
    /// `SmConstantRadiusAssistedFS::GuessPointOnPlaneSolve(crPlaneOrig, crPlaneNormal,
    /// crUVDomain1, crUVDomain2, rUV1, rUV2, rbFoundSolution, rTsectPnt)`: solves the
    /// constant-radius equations plus the plane `crPlaneNormal . P = crPlaneNormal .
    /// crPlaneOrig` for the first offset surface's point from `(rUV1, rUV2)` inside the
    /// two domains, then again with the plane adjusting to the solution when that
    /// fails. Returns `rbFoundSolution`; when found, the UV points (and user doubles) of
    /// `point` (`rTsectPnt`) are set, the rest of it is kept. `GetJacobianSize` is
    /// `SmConstantRadiusFS`'s, which every solver derived from this class inherits. The
    /// solver's offsets keep the base extensions the evaluations make, as upstream's
    /// `const` evaluators store them on `*this`.
    ///
    /// # Errors
    ///
    /// Those of the local solves ([`SolidError::Unported`] from an evaluation);
    /// [`SolidError::InvalidInput`] for a missing surface.
    #[allow(clippy::too_many_arguments)]
    pub fn guess_point_on_plane_solve(
        &mut self,
        k: &Kernel,
        plane_orig: Point3,
        plane_normal: Vec3,
        uv_domain1: &Extent2d,
        uv_domain2: &Extent2d,
        uv1: Point2,
        uv2: Point2,
        point: &mut TsectPnt,
    ) -> Result<bool> {
        // Now Set up Solver
        let jacobian_size = ConstantRadiusAssistedFs::jacobian_size(self);
        let intervals = plane_intervals(jacobian_size, uv_domain1, uv_domain2)?;
        let periodicities = vec![false; 4];
        let guess_t = vec![uv1.x, uv1.y, uv2.x, uv2.y];

        let surf1_index = 0; // UV values of Surface1
        let surf2_index = 2; // UV values of Surface2

        let plane_d = -plane_orig.dot(plane_normal);
        let approx_tol_3d = self.solver.approx_tol_3d;
        let mut eval = GuessSphereEnfo::new(k, plane_normal, plane_d, self);
        let mut ls = plane_local_solver(&mut eval, &intervals, &periodicities);

        // Solve it
        let mut sol = ls.solve_it(&guess_t, approx_tol_3d)?;

        // Try it again and allow the plane to adjust as convergance happens
        if !sol.found {
            ls.evaluator().set_plane_adjusts(true);
            sol = ls.solve_it(&guess_t, approx_tol_3d)?;
        }

        if sol.found {
            store_plane_solution(point, &sol.x, surf1_index, surf2_index, OP_GUESS)?;
        }
        Ok(sol.found)
    }
}

/// `SmConstantRadiusAssistedFS::PointOnPlaneSolve(crPlaneOrig, crPlaneNormal,
/// crUVDomain1, crUVDomain2, rUV1, rUV2, rbFoundSolution, rTsectPnt)` on `*this` =
/// `solver`, an `SmConstantRadiusAssistedFS` or a class derived from it that inherits
/// the method (`SmEiffelTowerFS`, `SmSecantConstantRadiusFS`): its virtual
/// `GetJacobianSize`, `LoadInitialValues` and (through the `SmFilletSphereSolveENFO`)
/// `LoadJacobian` dispatch on the solver's class. Loads the initial values from `rUV1`
/// on rail 0 (`rUV2` is not used), solves the solver's equations on the plane through
/// `crPlaneOrig` normal to `crPlaneNormal` (again with the plane adjusting when that
/// fails) and, when found, stores both UV points, the surface points, derivatives and
/// unit normals and the first surface point as the curve point in `point`
/// (`rTsectPnt`; the rest of it is kept). Returns `rbFoundSolution`.
///
/// `crSurface1` of `LoadInitialValues` is `*GetSurface(0)`: it runs on a copy (the
/// solver is borrowed mutably meanwhile) whose base extension is handed back to the
/// solver's rail 0 offset afterwards, as upstream evaluates the solver's own offset.
/// `brep` is the B-rep of the solver's edge uses (`None` without).
///
/// # Errors
///
/// Those of the solver's `LoadInitialValues` and of the plane solves
/// (`SmFilletSphereSolveENFO::Evaluate`, unit `blend.fillet_solver_p1`); `SM_ERR` for a
/// zero normal at the solution; [`SolidError::InvalidInput`] for a missing surface.
#[allow(clippy::too_many_arguments)]
pub fn point_on_plane_solve(
    solver: &mut dyn FilletSolverOps,
    k: &Kernel,
    brep: Option<&mut Brep>,
    plane_orig: Point3,
    plane_normal: Vec3,
    uv_domain1: &Extent2d,
    uv_domain2: &Extent2d,
    uv1: Point2,
    _uv2: Point2,
    point: &mut TsectPnt,
) -> Result<bool> {
    const OP: &str = OP_PLANE;
    // Now Set up Solver
    let jacobian_size = solver.jacobian_size()?;
    let mut intervals = plane_intervals(jacobian_size, uv_domain1, uv_domain2)?;
    let mut periodicities = vec![false; 2];
    // Not upstream (#15767): the ball's section solve wraps a closed base across its seam (the
    // second surface's in `LoadInitialValues`)
    if solver.solver().seam_domain == SeamDomain::Wrapped {
        let base = rail_offset(solver.solver(), 0)?.base_surface().clone();
        wrap_closed_directions(k, &base, &mut intervals, &mut periodicities, 0)?;
    }
    let mut guess_t = vec![uv1.x, uv1.y];

    let mut surface1 = rail_offset(solver.solver(), 0)?.clone();
    let domain_before = surface1.surface.natural_uv_domain_with_nurb(k)?;
    let surf1_index = 0; // UV values of Surface1
    let rail_index = 0;

    // Load the initial values
    // given current inputs - place a good guess for upcoming solve in sGuessT
    let init = solver.load_initial_values(
        k,
        brep,
        true,
        rail_index,
        &mut surface1,
        surf1_index,
        &mut intervals,
        &mut periodicities,
        &mut guess_t,
    );
    // (upstream's crSurface1 is the solver's own offset: it keeps the extension the
    // evaluations of crSurface1 made, unless the solver's own offset was extended
    // later in the call, as by the custom solvers' GuessPointOnPlaneSolve)
    let own = &mut rail_offset_mut(solver.solver_mut(), 0)?.surface;
    if own.natural_uv_domain_with_nurb(k)? == domain_before {
        own.take_extension_of(&surface1.surface);
    }
    let init = init?;
    let surf2_index = init.map_or(0, |v| v.surface2_index);

    // get plane equation for given PlanePt and PlaneNormal
    let plane_d = -plane_orig.dot(plane_normal);

    // Solve equations with NewtonRaphson iteration (and again with the plane
    // adjusting)
    let sol = fillet_sphere_solve(
        k,
        solver,
        plane_normal,
        plane_d,
        &intervals,
        &periodicities,
        &guess_t,
    )?;

    // when a solution point was found
    if !sol.found {
        return Ok(false);
    }
    store_plane_solution(point, &sol.x, surf1_index, surf2_index, OP)?;

    // for both surfaces - get and store solution point surface values
    for (rail, srf) in [(0, SrfIndex::First), (1, SrfIndex::Second)] {
        // get and store the surface point values
        let uv = point.uv_pos(srf);
        let s = rail_offset_mut(solver.solver_mut(), rail)?;
        let (p, du, dv) = offset_evaluate_1st(k, s, uv)?;
        *point.srf_pos_mut(srf) = p;
        *point.srf_du_mut(srf) = du;
        *point.srf_dv_mut(srf) = dv;

        // Store a unitized surface normal.
        let mut norm = du.cross(dv);
        if norm.length_squared() < EFF_ZERO_SQ {
            norm = offset_evaluate_normal(k, rail_offset_mut(solver.solver_mut(), rail)?, uv)?;
            if norm.length_squared() < EFF_ZERO_SQ {
                return Err(SolidError::blend_solver(
                    OP,
                    SolverFailure::OffsetNormalVanishes {
                        side: rail,
                        u: uv.x,
                        v: uv.y,
                    },
                ));
            }
        }
        // (the Unitize status is ignored: the normal is not zero here)
        let norm = norm.unitize_or_z();
        // SrfNorm(lSrf) is the [2][2] entry of the evaluation matrix
        // (SmSurfaceIntersector.h:224)
        point.srf_eval_matrix_mut(srf)[2][2] = norm;
    }

    // Now compute the point and vectors for the 3D curve
    // Point is average of surface points
    *point.crv_pos_mut() = point.srf_pos(SrfIndex::First);
    Ok(true)
}

/// `GetSurface(rail)` of the solver base.
fn rail_offset(s: &FilletSolver, rail: usize) -> Result<&OffsetSurface> {
    s.surface(rail)?
        .map(|slot| &slot.surface)
        .ok_or_else(|| SolidError::invalid_input(OP_PLANE, "no offset surface"))
}

/// `GetSurface(rail)` of the solver base, for evaluation.
fn rail_offset_mut(s: &mut FilletSolver, rail: usize) -> Result<&mut OffsetSurface> {
    s.surface_mut(rail)?
        .map(|slot| &mut slot.surface)
        .ok_or_else(|| SolidError::invalid_input(OP_PLANE, "no offset surface"))
}

/// The `SmFilletSphereSolveENFO` as the equation set of an `SmLocalSolveNd`.
pub struct SphereEquations<'a>(&'a Kernel, FilletSphereSolveEnfo<'a>);

impl EvalNFunctions for SphereEquations<'_> {
    fn evaluate(
        &mut self,
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        self.1.evaluate(self.0, x, f, jacobian)
    }
}

/// `SmFilletSphereSolveENFO sEvalFun(crPlaneNormal, dPlaneD, *this)` solved by the
/// plane local solver at `m_dThisApproxTol3d`, again with `SetPlaneAdjusts(TRUE)` when
/// not found.
///
/// # Errors
///
/// Those of the local solves (`SmFilletSphereSolveENFO::Evaluate`, unit
/// `blend.fillet_solver_p1`).
fn fillet_sphere_solve(
    k: &Kernel,
    solver: &mut dyn FilletSolverOps,
    plane_normal: Vec3,
    plane_d: f64,
    intervals: &ExtentNd,
    periodicities: &[bool],
    guess_t: &[f64],
) -> Result<NdSolution> {
    let approx_tol_3d = solver.solver().approx_tol_3d;
    // (the constructor's "sphere centre and radius" are the plane normal and D)
    let mut eval = SphereEquations(k, FilletSphereSolveEnfo::new(plane_normal, plane_d, solver));
    let mut ls = plane_local_solver(&mut eval, intervals, periodicities);

    // Solve equations with NewtonRaphson iteration
    let mut sol = ls.solve_it(guess_t, approx_tol_3d)?;

    // Try it again and allow the plane to adjust as convergance happens
    if !sol.found {
        ls.evaluator().1.set_plane_adjusts(true);
        sol = ls.solve_it(guess_t, approx_tol_3d)?;
    }
    Ok(sol)
}

// ---- SmConstantDistanceFS constructor -------------------------------------------------------

impl ConstantDistanceFs {
    /// `SmConstantDistanceFS(crContext, dThisApproxTol3d, dAngleTolerance,
    /// dTangencyTolerance, dDistance, pEdgeuse)`: the edge use and its radial, offset
    /// orientations from the binormals at the middle of the edge, and offset surfaces of
    /// both faces by `dDistance * sqrt(2) / 2` (extension allowed). For faces tangent at
    /// the middle of the edge upstream signals `SM_ERR` and returns a solver without edge
    /// uses or surfaces (orientations as far as computed): so does this. The
    /// constructor's fillet geometry is stored in `pseudo` for solver `id` and, unless
    /// the faces are tangent, receives copies of the offsets (`FinishConstruction`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an edge use without radial, edge, face use or
    /// face surface (upstream dereferences `NULL`); those of [`OffsetSurface::new`],
    /// [`FilletSolver::new_in`] and [`FilletSolver::finish_construction`];
    /// [`SolidError::Unported`] from `SmEdgeuse::EvaluateBinormal`.
    #[allow(clippy::too_many_arguments)]
    pub fn from_edgeuse(
        k: &Kernel,
        brep: &mut Brep,
        pseudo: &mut FilletBrep,
        id: FilletSolverId,
        approx_tol_3d: f64,
        ang_tol_rad: f64,
        tangency_tolerance: f64,
        distance: f64,
        edgeuse: EdgeuseId,
    ) -> Result<Self> {
        const OP: &str = OP_CD_CTOR;
        let mut solver = FilletSolver::new_in(
            k,
            pseudo,
            id,
            approx_tol_3d,
            ang_tol_rad,
            tangency_tolerance,
        )?;
        solver.edgeuses = [Some(edgeuse), edgeuse::radial(brep, edgeuse)?];

        // Create offset surfaces of appropriate radius in appropriate
        // direction.  For now assume that the orientations at the center of the
        // edge work for the rest of the edge.
        if k.fixes.fillet_knife_edge_rounds {
            // (fork b7ec55b) offset each surface to the side of it the other face lies
            // on (sm_SectorSides), a cusp's faces too
            let mut cd = Self { solver, distance };
            let radial = cd.solver.edgeuses[1];
            let Some(sides) =
                super::p1::sector_sides(k, brep, [Some(edgeuse), radial], cd.distance, OP)?
            else {
                // Smooth, or no sector: can't fillet this.
                cd.solver.edgeuses = [None, None];
                // (SE(SM_ERR): only signalled)
                return Ok(cd);
            };
            cd.solver.orientations = sides;
            let eu1 =
                radial.ok_or_else(|| SolidError::invalid_input(OP, "edge use without radial"))?;
            return cd.finish_offsets(k, brep, pseudo, edgeuse, eu1, OP);
        }
        let fr = edgeuse_frame(k, brep, edgeuse, OP)?;
        let mut cd = Self { solver, distance };

        cd.solver.orientations = [1.0, 1.0];
        let dot1 = fr.bin_vec2.dot(fr.faceuse_normal);
        if dot1.abs() < EFF_ZERO_SQRT {
            cd.solver.edgeuses = [None, None];
            // (SE(SM_ERR): only signalled)
            return Ok(cd);
        }
        if dot1 < 0.0 {
            cd.solver.orientations[0] = -1.0;
        }
        let dot2 = fr.bin_vec.dot(fr.faceuse_normal2);
        if dot2.abs() < EFF_ZERO_SQRT {
            cd.solver.edgeuses = [None, None];
            // (SE(SM_ERR): only signalled)
            return Ok(cd);
        }
        if dot2 < 0.0 {
            cd.solver.orientations[1] = -1.0;
        }

        let eu1 = fr
            .radial
            .ok_or_else(|| SolidError::invalid_input(OP, "edge use without radial"))?;
        cd.finish_offsets(k, brep, pseudo, edgeuse, eu1, OP)
    }

    /// The tail of [`ConstantDistanceFs::from_edgeuse`] once the orientations are set:
    /// offset surfaces of both faces by `dDistance * sqrt(2) / 2` (extension allowed),
    /// then `FinishConstruction`.
    fn finish_offsets(
        mut self,
        k: &Kernel,
        brep: &Brep,
        pseudo: &mut FilletBrep,
        edgeuse: EdgeuseId,
        eu1: EdgeuseId,
        op: &'static str,
    ) -> Result<Self> {
        let s0 = face_base(brep, edgeuse, op)?;
        let s1 = face_base(brep, eu1, op)?;
        let approx_radius = self.distance * 2.0_f64.sqrt() / 2.0;
        let [o0, o1] = self.solver.orientations;
        self.solver.surfaces = rail_slots(
            extending_offset(k, approx_radius * o0, s0)?,
            extending_offset(k, approx_radius * o1, s1)?,
        );

        self.solver.finish_construction(k, pseudo)?; // Take care of other things in the base class.
        Ok(self)
    }
}

impl VariableRadiusFs {
    /// Not upstream: caps how far the trace's base surface domains run on past their own
    /// (the solver's extension factor, upstream's 0.5 of each domain's size) where a variable
    /// round would run on past what it can use.
    ///
    /// The run-on past the edge's ends reads the law continued past them
    /// ([`FilletLaw::evaluate`]), and its stations' law parameters are their feet on the edge's
    /// curve continued past its ends. Upstream's half of the face's size is no measure of
    /// either, and on a curved edge it can run the trace onto itself: the rim of a half
    /// cylinder, a half turn, takes a quarter turn of run-on at each end, so the two run-ons
    /// meet behind the cylinder, where a point's foot on the continued edge is either one's, and
    /// a law that grows along the rim reads two radii there (1 and about 3 for a round of 1 to
    /// 2): the trace's sections across that seam are not one round's, and the solve between
    /// them fails (`CrossSectionPointNotFound`, "Fillet Surface Computation Failure"). So for
    /// an edge whose tangent turns through `theta` (less than a full turn) the factor is at
    /// most a quarter of the turn left, `2 pi - theta`, over `theta`: the share of the edge
    /// that turns half of the way to where its two continuations meet (an arc's own
    /// continuation turns on as it does, and a run-on of `(2 pi - theta) / 2` at each end
    /// closes the circle). The turn is the sum of the angles between its tangents at
    /// [`TURN_SPANS`] + 1 points evenly spaced in its parameter, each taken as the atan2 of
    /// its sine and cosine, so a straight edge in any direction turns by a rounding.
    ///
    /// On such a curved edge a law that falls toward an end runs on past it, along the
    /// curve, toward a radius of 0, where the balls shrink to nothing and the trace's
    /// sections fail (the rim's round of 0.5 to 3, run on a quarter turn past its 0.5 end,
    /// reaches 0.025 and fails; held to a tenth of the end's radius it builds, to the
    /// rolling ball's volume). So there the factor is also at most the share of the edge's
    /// parameter that takes the law from its radius `r` at that end to a tenth of it
    /// ([`LAW_RUN_ON_SHARE`] `r / |r'|`, `r'` the law's slope in the edge's parameter). A
    /// straight edge keeps its run-on whatever its law: there the run-on past a falling end
    /// runs to a radius of 0 and below and the round builds whatever its continuation does
    /// out there, which the end faces trim away, as before (a steep law, 2 to 50, builds so).
    ///
    /// A closed edge (its ends one point) keeps the factor: its faces run on round it as
    /// periodic ones.
    ///
    /// Across the edge the trace's reach is the session's (`extend_trace_to_its_rails`,
    /// which takes the larger of it and the factor's), so a round wider than its faces is
    /// still traced to its rails.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] and a cancellation from the edge curve's or the law's
    /// evaluation (a failed evaluation otherwise caps nothing).
    pub fn cap_run_on(&mut self, k: &Kernel) -> Result<()> {
        let ivl = self.law_interval;
        let length = ivl.max() - ivl.min();
        if !(length > 0.0 && length.is_finite()) {
            return Ok(());
        }
        let Some(curve) = self.curve_based.original.as_ref() else {
            return Ok(());
        };
        let tol = self.curve_based.solver.approx_tol_3d;
        // a closed edge (a whole rim) runs on as its periodic faces do: nothing to cap
        let ends = (
            curve.evaluate_point(k, ivl.min()),
            curve.evaluate_point(k, ivl.max()),
        );
        match ends {
            (Ok(a), Ok(b)) if a.distance(b) > tol => {}
            (Err(e), _) | (_, Err(e)) if e.is_unported_or_cancelled() => return Err(e),
            _ => return Ok(()),
        }
        let mut factor = self.curve_based.solver.extension_factor();
        // the edge's turn
        {
            let mut turn = 0.0;
            let mut last: Option<Vec3> = None;
            for i in 0..=TURN_SPANS {
                let t = ivl.evaluate(i as f64 / TURN_SPANS as f64);
                let derivs = match curve.evaluate(k, t, 1, true, true) {
                    Ok(derivs) => derivs,
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    // a curve with no evaluation of its own (a composite) is not measured
                    Err(_) => {
                        turn = f64::NAN;
                        break;
                    }
                };
                let Some(tangent) = derivs.get(1).and_then(|d| d.unitize().ok()) else {
                    continue;
                };
                if let Some(prev) = last {
                    // (the angle by its sine and cosine: acos of a dot a rounding under 1
                    // reads a straight edge as turning by 1e-8 a span)
                    turn += det::atan2(prev.cross(tangent).length(), prev.dot(tangent));
                }
                last = Some(tangent);
            }
            let left = 2.0 * PI - turn;
            if turn > 0.0 && left > 0.0 {
                let room = left / (4.0 * turn);
                if room < factor {
                    factor = room;
                }
            }
            // a turning edge's law: from each end where it falls outward, as far as a tenth
            // of the end's radius
            if turn > TURN_TOL {
                for (t, outward) in [(ivl.min(), -1.0), (ivl.max(), 1.0)] {
                    let [r, slope, _] = match self.law.evaluate(t, &ivl, self.law_orientation) {
                        Ok(values) => values,
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        // a law with no value there caps nothing
                        Err(_) => continue,
                    };
                    if slope * outward < 0.0 && r.abs() > tol {
                        let room = LAW_RUN_ON_SHARE * r.abs() / slope.abs() / length;
                        if room < factor {
                            factor = room;
                        }
                    }
                }
            }
        }
        self.curve_based.solver.set_extension_factor(factor);
        Ok(())
    }

    /// `SmVariableRadiusFS(crContext, dThisApproxTol3d, dAngleTolerance,
    /// dTangencyTolerance, dDistance, pEdgeuse, rFilletLaw, bLawOrientation)`: the edge
    /// use and its radial, the edge curve as original curve and its interval as law
    /// interval (with the law's edge arc length for a curved edge), the offset
    /// orientations from the binormals at the middle of the edge and offset surfaces of
    /// both faces by the law's radius at the middle of the interval (extension
    /// allowed). For faces tangent at the middle of the edge upstream returns a solver
    /// without edge uses or surfaces (signalling `SM_ERR` only for the second test): so
    /// does this. `dDistance` is not used. The constructor's fillet geometry is stored
    /// in `pseudo` for solver `id` and, unless the faces are tangent, receives copies of
    /// the offsets (`FinishConstruction`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an edge use without radial, edge, curve, face
    /// use or face surface (upstream dereferences `NULL`); [`SolidError::Unported`] from
    /// `SmEdgeuse::EvaluateBinormal`; those of the law evaluation, [`OffsetSurface::new`],
    /// [`CurveBasedFs::new_in`] and [`FilletSolver::finish_construction`].
    #[allow(clippy::too_many_arguments)]
    pub fn from_edgeuse(
        k: &Kernel,
        brep: &mut Brep,
        pseudo: &mut FilletBrep,
        id: FilletSolverId,
        approx_tol_3d: f64,
        ang_tol_rad: f64,
        tangency_tolerance: f64,
        _distance: f64,
        edgeuse: EdgeuseId,
        mut law: FilletLaw,
        law_orientation: bool,
    ) -> Result<Self> {
        const OP: &str = OP_VR_CTOR;
        let mut curve_based = CurveBasedFs::new_in(
            k,
            pseudo,
            id,
            approx_tol_3d,
            ang_tol_rad,
            tangency_tolerance,
        )?;
        curve_based.solver.edgeuses = [Some(edgeuse), edgeuse::radial(brep, edgeuse)?];
        let e = edgeuse::edge(brep, edgeuse)?
            .ok_or_else(|| SolidError::invalid_input(OP, "edge use without edge"))?;
        let law_interval = edge::interval(brep, e)?;
        let original = brep
            .edge(e)?
            .curve
            .clone()
            .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?;
        set_law_arc_length(
            k,
            &original,
            &law_interval,
            approx_tol_3d,
            &mut law,
            Some(law_orientation),
        )?;
        curve_based.original = Some(original);

        if k.fixes.fillet_knife_edge_rounds {
            // (fork b7ec55b) the law's radius at the middle first, then each surface
            // offset to the side of it the other face lies on (sm_SectorSides), a cusp's
            // faces too
            let mut vr = Self {
                curve_based,
                law,
                law_orientation,
                law_interval,
            };
            // (SE: a failed law evaluation leaves the radius undefined; only Unported
            // propagates)
            let values = ignored(vr.law.evaluate(
                vr.law_interval.evaluate(0.5),
                &vr.law_interval,
                vr.law_orientation,
            ))?
            .ok_or_else(|| SolidError::invalid_input(OP, "undefined fillet law radius"))?;
            let [approx_radius, _, _] = values;
            let radial = vr.curve_based.solver.edgeuses[1];
            let Some(sides) =
                super::p1::sector_sides(k, brep, [Some(edgeuse), radial], approx_radius.abs(), OP)?
            else {
                // Smooth, or no sector: can't fillet this.
                vr.curve_based.solver.edgeuses = [None, None];
                // (SE(SM_ERR): only signalled)
                return Ok(vr);
            };
            vr.curve_based.solver.orientations = sides;
            let eu1 =
                radial.ok_or_else(|| SolidError::invalid_input(OP, "edge use without radial"))?;
            return vr.finish_offsets(k, brep, pseudo, edgeuse, eu1, approx_radius, OP);
        }
        let fr = edgeuse_frame(k, brep, edgeuse, OP)?;
        let mut vr = Self {
            curve_based,
            law,
            law_orientation,
            law_interval,
        };

        vr.curve_based.solver.orientations = [1.0, 1.0];
        let dot1 = fr.bin_vec2.dot(fr.faceuse_normal);
        if dot1.abs() < EFF_ZERO_SQRT {
            vr.curve_based.solver.edgeuses = [None, None];
            return Ok(vr);
        }
        if dot1 < 0.0 {
            vr.curve_based.solver.orientations[0] = -1.0;
        }
        let dot2 = fr.bin_vec.dot(fr.faceuse_normal2);
        if dot2.abs() < EFF_ZERO_SQRT {
            vr.curve_based.solver.edgeuses = [None, None];
            // (SE(SM_ERR): only signalled)
            return Ok(vr);
        }
        if dot2 < 0.0 {
            vr.curve_based.solver.orientations[1] = -1.0;
        }

        // (SE: a failed law evaluation leaves the radius undefined; only Unported
        // propagates)
        let values = ignored(vr.law.evaluate(
            vr.law_interval.evaluate(0.5),
            &vr.law_interval,
            vr.law_orientation,
        ))?
        .ok_or_else(|| SolidError::invalid_input(OP, "undefined fillet law radius"))?;
        let [approx_radius, _, _] = values;
        let eu1 = fr
            .radial
            .ok_or_else(|| SolidError::invalid_input(OP, "edge use without radial"))?;
        vr.finish_offsets(k, brep, pseudo, edgeuse, eu1, approx_radius, OP)
    }

    /// The tail of [`VariableRadiusFs::from_edgeuse`] once the orientations and the
    /// law's radius at the middle are known: offset surfaces of both faces by that radius
    /// (extension allowed), then `FinishConstruction`.
    #[allow(clippy::too_many_arguments)]
    fn finish_offsets(
        mut self,
        k: &Kernel,
        brep: &Brep,
        pseudo: &mut FilletBrep,
        edgeuse: EdgeuseId,
        eu1: EdgeuseId,
        approx_radius: f64,
        op: &'static str,
    ) -> Result<Self> {
        let s0 = face_base(brep, edgeuse, op)?;
        let s1 = face_base(brep, eu1, op)?;
        let [o0, o1] = self.curve_based.solver.orientations;
        self.curve_based.solver.surfaces = rail_slots(
            extending_offset(k, approx_radius * o0, s0)?,
            extending_offset(k, approx_radius * o1, s1)?,
        );

        self.curve_based.solver.finish_construction(k, pseudo)?; // Take care of other things in the base class.
        Ok(self)
    }

    /// `SmVariableRadiusFS(crContext, dThisApproxTol3d, dAngleTolerance,
    /// dTangencyTolerance, pSurface, pSurface2, dOffsetOrientation, dOffsetOrientation2,
    /// pCenterCurve, rFilletLaw, bLawOrientation)`: no edge uses, the centre curve as
    /// original curve and its natural interval as law interval (with the law's edge arc
    /// length for a curved centre), the given orientations and offset surfaces of both
    /// surfaces by the law's radius at the middle of the interval (extension allowed).
    /// The constructor's fillet geometry is stored in `pseudo` for solver `id`; this
    /// constructor does not call `FinishConstruction` upstream, so that geometry keeps
    /// no offsets.
    ///
    /// # Errors
    ///
    /// Those of the law evaluation, [`OffsetSurface::new`] and [`CurveBasedFs::new_in`].
    #[allow(clippy::too_many_arguments)]
    pub fn from_surfaces(
        k: &Kernel,
        pseudo: &mut FilletBrep,
        id: FilletSolverId,
        approx_tol_3d: f64,
        ang_tol_rad: f64,
        tangency_tolerance: f64,
        surfaces: [(Surface, SurfaceId); 2],
        orientations: [f64; 2],
        center_curve: Curve,
        mut law: FilletLaw,
        law_orientation: bool,
    ) -> Result<Self> {
        const OP: &str = OP_VR_CTOR;
        let mut curve_based = CurveBasedFs::new_in(
            k,
            pseudo,
            id,
            approx_tol_3d,
            ang_tol_rad,
            tangency_tolerance,
        )?;
        curve_based.solver.edgeuses = [None, None];
        let law_interval = center_curve.natural_interval();
        // (a law over a centre curve, a corner's, keeps its parameter)
        set_law_arc_length(
            k,
            &center_curve,
            &law_interval,
            approx_tol_3d,
            &mut law,
            None,
        )?;
        curve_based.original = Some(center_curve);
        curve_based.solver.orientations = orientations;

        // (SE: a failed law evaluation leaves the radius undefined; only Unported
        // propagates)
        let values =
            ignored(law.evaluate(law_interval.evaluate(0.5), &law_interval, law_orientation))?
                .ok_or_else(|| SolidError::invalid_input(OP, "undefined fillet law radius"))?;
        let [approx_radius, _, _] = values;
        let [o0, o1] = orientations;
        let [s0, s1] = surfaces;
        curve_based.solver.surfaces = rail_slots(
            extending_offset(k, approx_radius * o0, s0)?,
            extending_offset(k, approx_radius * o1, s1)?,
        );
        // (no FinishConstruction() here upstream: the fillet geometry keeps no offsets)
        Ok(Self {
            curve_based,
            law,
            law_orientation,
            law_interval,
        })
    }

    /// `SmVariableRadiusFS::IsKindOf`: its own type or a type a curve-based solver is.
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == Self::TYPE || t == CURVE_BASED_FS_TYPE || FilletSolver::is_kind_of(t)
    }

    /// `SmVariableRadiusFS::ReCalcFilletGeom(bIsAnalyticFillet, pOptMarchDir,
    /// pOptRefCurve)`: clears the extension flags; collects the intersection points of
    /// the rail ends of the solver's first fillet geometry (in `pseudo`, the pseudo
    /// B-rep the geometry lives in), skipping unprocessed, mate and
    /// rail-x-extended-edge-use vertices, sorted by their projection on the reference
    /// curve (points within `SM_EFF_ZERO_SQRT` of the curve's length of one already
    /// taken are dropped); then traces the law intersection of the two offsets over
    /// their extended domains through those points (`SmFilletIntersector::
    /// DoLawIntersection`), which updates the points in place, and fails when a point
    /// after the first has a negative curve parameter. `bIsAnalyticFillet` and
    /// `pOptMarchDir` are unused upstream.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without reference curve, rail or original curve; `SM_ERR`
    /// for a rail without exactly two edge uses, a projection without exactly one
    /// solution or a point with a negative curve parameter; those of the projection,
    /// `SetupOffsetExtension` and the law intersection (its overrides through this
    /// solver);
    /// [`SolidError::InvalidInput`] for a solver without fillet geometry or surfaces, or
    /// a rail edge use without vertex use or fillet vertex (upstream reads out of
    /// bounds or dereferences `NULL`).
    #[allow(clippy::too_many_lines)]
    pub fn re_calc_fillet_geom(
        &mut self,
        k: &Kernel,
        pseudo: &mut FilletBrep,
        _is_analytic_fillet: bool,
        _march_dir: Option<Vec3>,
        ref_curve: Option<&Curve>,
    ) -> Result<()> {
        const OP: &str = OP_VR_RECALC;
        self.curve_based.solver.extend_before = false;
        self.curve_based.solver.extend_after = false;

        // pCurve = pOptRefCurve; NER(pCurve); (m_vFilletGeoms[0] is read before, but
        // first dereferenced in the rail loop)
        let curve = ref_curve.ok_or_else(|| {
            Failure::new(
                OP,
                BlendFailure::FilletSetUpInvalid(FilletSetUp::ReferenceCurve),
            )
            .into_error()
        })?;
        let fillet_geom = *self
            .curve_based
            .solver
            .fillet_geoms
            .first()
            .ok_or_else(|| SolidError::invalid_input(OP, "solver without fillet geometry"))?;
        // (b3DTest is TRUE: the 2D test on the edge uses' UV trim curves is never taken)
        let b3d_test = true;

        let ivl = curve.natural_interval();
        // (the closed solver edge test is disabled upstream: `#if 0`)
        let is_closed_solver_edge = false;

        let tol = self.curve_based.solver.approx_tol_3d;
        let scale = ivl.length();

        // Sort the SmTsectPnt's of each rail-end, the rails should
        // go in the same 'direction' as the solver edge
        // (sTsectPnts holds pointers to the vertex uses' points: their ids here)
        let mut tsect_pnts: Vec<VertexuseId> = Vec::new();
        let mut proj_params: Vec<f64> = Vec::new();
        for i in 0..2 {
            // (m_vOtherRails1 / m_vOtherRails2 are not appended upstream)
            let all_rails = [pseudo.geom(fillet_geom)?.rail(i)];
            for rail in all_rails {
                let rail = rail.ok_or_else(|| {
                    SolidError::blend_solver(
                        OP,
                        SolverFailure::FilletGeomWithoutRail {
                            fillet_geom,
                            side: i,
                        },
                    )
                })?;
                let fil_eus = edge::edgeuses(pseudo.brep(), rail, None, None)?;
                if fil_eus.len() != 2 {
                    return Err(SolidError::blend_solver(
                        OP,
                        SolverFailure::RailEdgeUseCount {
                            fillet_geom,
                            side: i,
                            count: fil_eus.len(),
                        },
                    ));
                }
                for &eu in &fil_eus {
                    let vu = pseudo.brep().edgeuse(eu)?.vertexuse.ok_or_else(|| {
                        SolidError::invalid_input(OP, "rail edge use without vertex use")
                    })?;
                    let v = vertexuse::vertex(pseudo.brep(), vu)?.ok_or_else(|| {
                        SolidError::invalid_input(OP, "vertex use without vertex")
                    })?;
                    let fv = pseudo.fillet_vertex(v)?;
                    if fv.status == FilStatus::Unprocessed
                        || fv.vertex_type == FilletVertexType::Mate
                        || fv.vertex_type == FilletVertexType::RailXExtendedEdgeuse
                    {
                        continue;
                    }
                    let tsect_pnt = pseudo.fillet_vertexuse(vu)?.tsect_pnt();
                    // Do a 3D test (an SM_IP_UNKNOWN point is not set up: commented out
                    // upstream)
                    let pnt = tsect_pnt.crv_pos();

                    // Drop 3D point on surface
                    let solutions = curve.global_point_solve(
                        k,
                        &ivl,
                        SolverOperation::Minimize,
                        pnt,
                        tol,
                        SolutionRequested::Single,
                        &GlobalPointSolveOptions::<ObjectHandle>::default(),
                    )?;
                    let [solution] = solutions.as_slice() else {
                        return Err(SolidError::blend_solver(
                            OP,
                            SolverFailure::NoSingleCurveFoot {
                                count: solutions.len(),
                            },
                        ));
                    };
                    let mut t = solution.start.param(0)?;
                    if b3d_test && ivl.is_value_on_boundary(t, EFF_ZERO).0 && is_closed_solver_edge
                    {
                        // Do this logical test if dT is on boundary of a
                        // closed edge. (Please noted that the rail is already
                        // in the same direction as the solver)
                        if pseudo.brep().edgeuse(eu)?.orientation == OrientType::Opposite {
                            t = ivl.max();
                        }
                    }

                    let mut index_of_insert = proj_params.len();
                    let mut do_insertion = true;
                    for (kk, &p) in proj_params.iter().enumerate() {
                        if (t - p).abs() < EFF_ZERO_SQRT * scale {
                            do_insertion = false;
                            break;
                        } else if t < p {
                            index_of_insert = kk;
                            break;
                        }
                    }
                    if do_insertion {
                        proj_params.insert(index_of_insert, t);
                        tsect_pnts.insert(index_of_insert, vu);
                    }
                }
            }
        }

        let solver = &self.curve_based.solver;
        let surf1 = Surface::from(rail_offset(solver, 0)?.surface.clone());
        let surf2 = Surface::from(rail_offset(solver, 1)?.surface.clone());
        let mut domain1 = rail_offset(solver, 0)?
            .surface
            .natural_uv_domain_with_nurb(k)?;
        let mut domain2 = rail_offset(solver, 1)?
            .surface
            .natural_uv_domain_with_nurb(k)?;
        solver.setup_offset_extension(k, &surf1, &mut domain1)?;
        solver.setup_offset_extension(k, &surf2, &mut domain2)?;
        // Setup FilletIntersector (no current fillet geometry: the default NULL)
        let mut fi: FilletIntersector<'_, '_, NoSurfaceHandle, FilletGeomId> =
            FilletIntersector::new(k, &surf1, &domain1, &surf2, &domain2, None)?;
        let mut ids = Vec::new();
        for &vu in &tsect_pnts {
            let p = pseudo.fillet_vertexuse(vu)?.tsect_pnt().clone();
            ids.push(fi.base.base.alloc_point(p));
        }

        // (bUseNormalAveraging and bUniformSteps are TRUE; the uniform-steps flag and
        // the angle tolerance are unused by DoLawIntersection)
        let orientations = solver.orientations;
        let original = self.curve_based.original.clone().ok_or_else(|| {
            Failure::new(
                OP,
                BlendFailure::FilletSetUpInvalid(FilletSetUp::SolverOriginalCurve),
            )
            .into_error()
        })?;
        let opts = LawIntersectionOptions {
            law_orient: self.law_orientation,
            point_curve: &original,
            point_curve_interval: self.law_interval,
            surface_orientations: orientations,
            use_normal_plane_averaging: true,
            approx_tol_3d: Some(tol),
        };
        // `*m_rLaw` is also the solver's own law (SetupOffsetValues evaluates it while
        // the solver is borrowed as the intersector's); SmFilletIntersector's
        // EvaluateLawPoint does not read its law argument, so a copy stands in for it.
        let mut law = self.law.clone();
        // DoLawIntersection runs on the SmFilletIntersector: its EvaluateLawPoint,
        // ComputePointValuesDelta, TestSpanAccuracy and FlushCurve overrides step
        // through this solver's virtuals (the intersector's surfaces are copies of the
        // solver's offsets, kept at its offset distances)
        let trace = [
            fi.base.base.surface(SrfIndex::First),
            fi.base.base.surface(SrfIndex::Second),
        ];
        let traced = match IntersectorSolver::new(self, trace) {
            Ok(mut fs) => fi.do_law_intersection(&mut fs, pseudo, k, &ids, &opts, &mut law),
            Err(e) => Err(e),
        };
        // the points are SmTsectPnt references upstream: copy them back
        for (&vu, &id) in tsect_pnts.iter().zip(&ids) {
            let p = fi.base.base.point(id)?.clone();
            pseudo.fillet_vertexuse_mut(vu)?.set_tsect_pnt(&p);
        }
        traced?;
        for &vu in tsect_pnts.iter().skip(1) {
            let parameter = pseudo.fillet_vertexuse(vu)?.tsect_pnt().curve_parameter;
            if parameter < 0.0 {
                return Err(SolidError::blend_solver(
                    OP,
                    SolverFailure::IntersectionPointBeforeCurve { parameter },
                ));
            }
        }

        Ok(())
    }

    /// `SmVariableRadiusFS::LoadJacobian`: with `crX = [.. u1 v1 u2 v2 t ..]` (the UV
    /// points located as `SmConstantRadiusFS::LoadJacobian` does, `t` the next
    /// parameter), the law's radius `r(t)` and slope `r'(t)` set both offset distances;
    /// `rF[ne..ne+3] = F - G` of the offset points, `rF[ne+3] = C'(t) . (C(t) - F)` with
    /// `C` the (extended) edge curve, and the Jacobian rows `ne..ne+4`. Advances
    /// `num_equations` by 4 and `num_parameters` by 1 plus 2 per surface whose UV point
    /// is not already in `crX`. Returns `rbFoundAnswer`.
    ///
    /// # Errors
    ///
    /// Those of the law evaluation; `SM_ERR` for a zero first derivative; those of the evaluations and
    /// unitizations; [`SolidError::InvalidInput`] for an out-of-range index or a
    /// missing surface or curve.
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    pub fn load_jacobian(
        &mut self,
        k: &Kernel,
        num_equations: &mut usize,
        num_parameters: &mut usize,
        rail_index: usize,
        surfaces: JacobianSurfaces,
        surf_offsets: &[usize; 2],
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        const OP: &str = OP_VR_JAC;
        let mut found = false;
        let [surface1, surface2] = surfaces;
        let base0 = self.curve_based.solver.rail(0)?.base_id;
        let base1 = self.curve_based.solver.rail(1)?.base_id;

        let mut surf1_off = *num_parameters;
        *num_parameters = plus(*num_parameters, 2, OP)?;
        if rail_index == 0 && surface1 == Some(base0) {
            surf1_off = surf_offsets[0];
            *num_parameters = minus(*num_parameters, 2, OP)?;
        }
        if rail_index == 1 && surface2 == Some(base0) {
            surf1_off = surf_offsets[1];
            *num_parameters = minus(*num_parameters, 2, OP)?;
        }

        let mut surf2_off = *num_parameters;
        *num_parameters = plus(*num_parameters, 2, OP)?;
        if rail_index == 1 && surface1 == Some(base1) {
            surf2_off = surf_offsets[0];
            *num_parameters = minus(*num_parameters, 2, OP)?;
        }
        if rail_index == 0 && surface2 == Some(base1) {
            surf2_off = surf_offsets[1];
            *num_parameters = minus(*num_parameters, 2, OP)?;
        }

        let t = at(x, *num_parameters, OP)?;
        *num_parameters = plus(*num_parameters, 1, OP)?;
        let [offset_distance, lp, _] =
            self.law
                .evaluate(t, &self.law_interval, self.law_orientation)?;
        if self.law.section == RoundSection::SquareToEdge {
            return self.load_jacobian_square_to_edge(
                k,
                num_equations,
                *num_parameters,
                [surf1_off, surf2_off],
                [t, offset_distance, lp],
                x,
                f,
                jacobian,
            );
        }

        let [o0, o1] = self.curve_based.solver.orientations;
        let uv = Point2::new(at(x, surf1_off, OP)?, at(x, plus(surf1_off, 1, OP)?, OP)?);
        let s0 = self.surface_mut(0)?;
        s0.set_offset_distance(offset_distance * o0);
        let (sf, sduf, sdvf) = offset_evaluate_1st(k, s0, uv)?;
        let mut sn = sduf.cross(sdvf).unitize()?;
        sn *= o0;

        let uv2 = Point2::new(at(x, surf2_off, OP)?, at(x, plus(surf2_off, 1, OP)?, OP)?);
        let s1 = self.surface_mut(1)?;
        s1.set_offset_distance(offset_distance * o1);
        let (sg, sdug, sdvg) = offset_evaluate_1st(k, s1, uv2)?;
        let mut sn2 = sdug.cross(sdvg).unitize()?;
        sn2 *= o1;

        if sduf.length_squared() < EFF_ZERO_SQ
            || sdvf.length_squared() < EFF_ZERO_SQ
            || sdug.length_squared() < EFF_ZERO_SQ
            || sdvg.length_squared() < EFF_ZERO_SQ
        {
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::BaseDerivativeZero,
            ));
        }

        let diff1 = sf - sg;

        let last_column = minus(*num_parameters, 1, OP)?;
        let pv = self.curve_based.evaluate_base_curve(k, t, 2)?;
        let pv0 = at3(&pv, 0, OP)?;
        let pv1 = at3(&pv, 1, OP)?;
        let pv2 = at3(&pv, 2, OP)?;

        if let Some(j) = jacobian {
            let s1c = plus(surf1_off, 1, OP)?;
            let s2c = plus(surf2_off, 1, OP)?;
            let mut i = *num_equations;
            for (a, b, c, d, n, n2) in [
                (sduf.x, sdvf.x, sdug.x, sdvg.x, sn.x, sn2.x),
                (sduf.y, sdvf.y, sdug.y, sdvg.y, sn.y, sn2.y),
                (sduf.z, sdvf.z, sdug.z, sdvg.z, sn.z, sn2.z),
            ] {
                put_j(j, i, surf1_off, a, OP)?;
                put_j(j, i, s1c, b, OP)?;
                put_j(j, i, surf2_off, -c, OP)?;
                put_j(j, i, s2c, -d, OP)?;
                put_j(j, i, last_column, lp * (n - n2), OP)?;
                i = plus(i, 1, OP)?; // Move to next equation
            }
            put_j(j, i, surf1_off, -pv1.dot(sduf), OP)?;
            put_j(j, i, s1c, -pv1.dot(sdvf), OP)?;
            put_j(j, i, surf2_off, 0.0, OP)?;
            put_j(j, i, s2c, 0.0, OP)?;
            put_j(
                j,
                i,
                last_column,
                pv2.dot(pv0) + pv1.dot(pv1) - pv2.dot(sf) - pv1.dot(sn) * lp,
                OP,
            )?;
        }

        for v in [diff1.x, diff1.y, diff1.z] {
            put(f, *num_equations, v, OP)?;
            *num_equations = plus(*num_equations, 1, OP)?;
        }
        let diff2 = pv0 - sf;
        put(f, *num_equations, pv1.dot(diff2), OP)?;
        *num_equations = plus(*num_equations, 1, OP)?;

        let scaled_tol = self.curve_based.solver.conversion_tol * (1.0 + sf.max_dimension());
        if diff1.x.abs() < scaled_tol
            && diff1.y.abs() < scaled_tol
            && diff1.z.abs() < scaled_tol
            && at(f, minus(*num_equations, 1, OP)?, OP)?.abs() < scaled_tol
        {
            found = true;
        }
        Ok(found)
    }

    /// [`Self::load_jacobian`] for a law building [`RoundSection::SquareToEdge`] (not
    /// upstream): the section at `t` is the circle of radius `r(t)` in the plane square to
    /// the edge curve `C` at `t`, tangent there to both faces' sections. The unknowns are
    /// the rolling ball's (`u1 v1 u2 v2 t`, at the offsets `offs`, `t` last); the equations
    /// are `b1 + r m1 - b2 - r m2 = 0` (3), the circle's centre reached from both rails, and
    /// `C'(t) . (C(t) - b1) = 0` (1), the first rail in the plane; the first three put the
    /// second rail in it too, the `m_i` lying in it. `b_i` are the base faces' points, `m_i`
    /// their normals (oriented as the rolling ball's offsets) taken into the plane and
    /// unitised: the in-plane normal of the face's section there. The Jacobian is closed
    /// form, from the faces' second derivatives (the normal's derivative by Weingarten's
    /// formula); between two planes along a line it is constant and one Newton step solves
    /// the station. `trl` is `[t, r(t), r'(t)]`. Nothing here allocates but the edge
    /// curve's evaluation.
    ///
    /// The station's centre is read off the faces' offsets, as the rolling ball's is, so a
    /// face whose normal at the rail leaves the station's plane (by more than the tolerance
    /// over the radius) is not built yet: [`SolidError::Unsupported`].
    ///
    /// # Errors
    ///
    /// [`TraceFailure::BaseDerivativeZero`] for an edge curve or face with a vanishing
    /// derivative, or a face normal along the edge (its section degenerates); those of the
    /// evaluations; [`SolidError::InvalidInput`] for an out-of-range index.
    #[allow(clippy::too_many_arguments, clippy::many_single_char_names)]
    fn load_jacobian_square_to_edge(
        &mut self,
        k: &Kernel,
        num_equations: &mut usize,
        num_parameters: usize,
        offs: [usize; 2],
        trl: [f64; 3],
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        const OP: &str = OP_VR_JAC;
        let [t, r, lp] = trl;
        let degenerate = || SolidError::blend_trace(OP, TraceFailure::BaseDerivativeZero);
        let orient = self.curve_based.solver.orientations;
        let pv = self.curve_based.evaluate_base_curve(k, t, 2)?;
        let c0 = at3(&pv, 0, OP)?;
        let tt = at3(&pv, 1, OP)?;
        let t2 = at3(&pv, 2, OP)?;
        let tl2 = tt.dot(tt);
        if tl2 < EFF_ZERO_SQ {
            return Err(degenerate());
        }
        // per rail: the base point and its partials, m and its partials by u, v and t
        let zero = Vec3::new(0.0, 0.0, 0.0);
        let mut b = [zero; 2];
        let mut bu = [zero; 2];
        let mut bv = [zero; 2];
        let mut m = [zero; 2];
        let mut mu = [zero; 2];
        let mut mv = [zero; 2];
        let mut mt = [zero; 2];
        for (i, (&off, &o)) in offs.iter().zip(orient.iter()).enumerate() {
            let uv = Point2::new(at(x, off, OP)?, at(x, plus(off, 1, OP)?, OP)?);
            // the face through its offset at distance zero, which reads the face's extension
            // past its domain as the rolling ball's offsets do; then the offset the station's
            // centre is read from
            let s = self.surface_mut(i)?;
            s.set_offset_distance(0.0);
            let base = offset_evaluate_2nd(k, s, uv);
            s.set_offset_distance(r * o);
            let [p, du, dv, duv, duu, dvv] = base?;
            if du.length_squared() < EFF_ZERO_SQ || dv.length_squared() < EFF_ZERO_SQ {
                return Err(degenerate());
            }
            let nn = du.cross(dv);
            let nl = nn.length();
            if nl < EFF_ZERO_SQ {
                return Err(degenerate());
            }
            let n = nn * (o / nl);
            // dn = o (I - n n^T) dN / |N|, N = Su x Sv
            let dn = |dnn: Vec3| {
                let v = dnn * (o / nl);
                v - n * n.dot(v)
            };
            let nu = dn(duu.cross(dv) + du.cross(duv));
            let nv = dn(duv.cross(dv) + du.cross(dvv));
            // q = n - (n . T) T / |T|^2, the normal taken into the plane; m = q / |q|
            let q = n - tt * (n.dot(tt) / tl2);
            let ql = q.length();
            if ql < EFF_ZERO_SQRT {
                return Err(degenerate());
            }
            let mi = q / ql;
            // the tracer reads the station's centre off the faces' offsets, `b + r n`: the
            // section's centre `b + r m` only while the face's normal lies in the station's
            // plane (planes, cylinders and cones along their lines, extrusions' sides, faces
            // of revolution about a rim's axis); elsewhere not built yet
            if (n - mi).length() * r.abs() > self.curve_based.solver.approx_tol_3d {
                return Err(SolidError::Unsupported {
                    operation: OP,
                    reason: "a round square to its edge where a face's normal leaves the plane \
                             square to the edge",
                });
            }
            let dm = |dq: Vec3| (dq - mi * mi.dot(dq)) / ql;
            let qu = nu - tt * (nu.dot(tt) / tl2);
            let qv = nv - tt * (nv.dot(tt) / tl2);
            let qt = -(tt * n.dot(t2) + t2 * n.dot(tt)) / tl2
                + tt * (n.dot(tt) * 2.0 * tt.dot(t2) / (tl2 * tl2));
            let slot = |a: &mut [Vec3; 2], v: Vec3| -> Result<()> {
                *a.get_mut(i)
                    .ok_or_else(|| SolidError::invalid_input(OP, "rail index"))? = v;
                Ok(())
            };
            slot(&mut b, Vec3::new(p.x, p.y, p.z))?;
            slot(&mut bu, du)?;
            slot(&mut bv, dv)?;
            slot(&mut m, mi)?;
            slot(&mut mu, dm(qu))?;
            slot(&mut mv, dm(qv))?;
            slot(&mut mt, dm(qt))?;
        }
        let [b1, b2] = b;
        let [m1, m2] = m;
        let diff = (b1 + m1 * r) - (b2 + m2 * r);
        let c0b = c0 - b1;
        let plane = tt.dot(c0b);
        if let Some(j) = jacobian {
            let last_column = minus(num_parameters, 1, OP)?;
            let [o1, o2] = offs;
            let o1v = plus(o1, 1, OP)?;
            let o2v = plus(o2, 1, OP)?;
            let [bu1, bu2] = bu;
            let [bv1, bv2] = bv;
            let [mu1, mu2] = mu;
            let [mv1, mv2] = mv;
            let [mt1, mt2] = mt;
            let cu1 = bu1 + mu1 * r;
            let cv1 = bv1 + mv1 * r;
            let cu2 = bu2 + mu2 * r;
            let cv2 = bv2 + mv2 * r;
            let ct = (m1 - m2) * lp + (mt1 - mt2) * r;
            let mut i = *num_equations;
            for (a, bb, c, d, e) in [
                (cu1.x, cv1.x, cu2.x, cv2.x, ct.x),
                (cu1.y, cv1.y, cu2.y, cv2.y, ct.y),
                (cu1.z, cv1.z, cu2.z, cv2.z, ct.z),
            ] {
                put_j(j, i, o1, a, OP)?;
                put_j(j, i, o1v, bb, OP)?;
                put_j(j, i, o2, -c, OP)?;
                put_j(j, i, o2v, -d, OP)?;
                put_j(j, i, last_column, e, OP)?;
                i = plus(i, 1, OP)?;
            }
            put_j(j, i, o1, -tt.dot(bu1), OP)?;
            put_j(j, i, o1v, -tt.dot(bv1), OP)?;
            put_j(j, i, o2, 0.0, OP)?;
            put_j(j, i, o2v, 0.0, OP)?;
            put_j(j, i, last_column, t2.dot(c0b) + tl2, OP)?;
        }
        for v in [diff.x, diff.y, diff.z, plane] {
            put(f, *num_equations, v, OP)?;
            *num_equations = plus(*num_equations, 1, OP)?;
        }
        let centre = b1 + m1 * r;
        let scaled_tol = self.curve_based.solver.conversion_tol * (1.0 + centre.max_dimension());
        Ok(diff.x.abs() < scaled_tol
            && diff.y.abs() < scaled_tol
            && diff.z.abs() < scaled_tol
            && plane.abs() < scaled_tol)
    }

    /// `GetSurface(rail)`, mutable.
    fn surface_mut(&mut self, rail: usize) -> Result<&mut OffsetSurface> {
        self.curve_based.solver.rail_mut(rail)
    }

    /// `SmVariableRadiusFS::LoadInitialValues(rbDoSurf2Calcs, lRailIndex, crSurface1,
    /// lSurface1Index, pSurface2, rlSurface2Index, rIntervals, rPeriodicities, rGuessT)`:
    /// the point of `surface1` (`None`: the solver's `GetSurface(lRailIndex)`) at the
    /// guess `rGuessT[surface1_index..+2]` is dropped on the (extended) edge curve; that
    /// parameter (moved along the tangent line when outside the curve's interval) sets
    /// the offset distances (`SetupOffsetValues`). With `do_surf2_calcs` the
    /// re-evaluated point is carried to the other rail's offset surface (through the
    /// other edge use's UV trim curve or a global point solve) and that rail's
    /// extended base domain, two `false` periodicities and the UV guess are appended.
    /// Then always: `rIntervals[surface2_index + 2]` is the curve interval extended by
    /// `5 m_dSurfaceExtensionFactor` lengths, a `false` periodicity and the parameter
    /// are appended.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the curve drop finds no single solution; those of
    /// `SetupOffsetValues` (the fillet law), the evaluations and solves; [`SolidError::InvalidInput`] for an out-of-range
    /// index, a rail index above 1, a missing surface or curve, or edge uses without
    /// `brep`.
    #[allow(clippy::too_many_arguments, clippy::too_many_lines)]
    pub fn load_initial_values(
        &mut self,
        k: &Kernel,
        brep: Option<&Brep>,
        do_surf2_calcs: bool,
        rail_index: usize,
        mut surface1: Option<&mut OffsetSurface>,
        surface1_index: usize,
        surface2_index: usize,
        intervals: &mut ExtentNd,
        periodicities: &mut Vec<bool>,
        guess_t: &mut Vec<f64>,
    ) -> Result<DistanceInitialValues> {
        const OP: &str = OP_VR_INIT;
        if rail_index > 1 {
            return Err(SolidError::invalid_input(OP, "rail index out of range"));
        }
        let uv = Point2::new(
            at(guess_t, surface1_index, OP)?,
            at(guess_t, plus(surface1_index, 1, OP)?, OP)?,
        );
        let mut pnt = match surface1.as_deref_mut() {
            Some(s) => offset_evaluate_point(k, s, uv)?,
            None => offset_evaluate_point(k, self.surface_mut(rail_index)?, uv)?,
        };

        let curve: Curve = match &self.curve_based.extended {
            Some(e) => Curve::from(e.clone()),
            None => self
                .curve_based
                .original
                .clone()
                .ok_or_else(|| SolidError::invalid_input(OP, "no original curve"))?,
        };
        let ivl = curve.natural_interval();
        let mut sols = curve.global_point_solve(
            k,
            &ivl,
            SolverOperation::Minimize,
            pnt,
            self.curve_based.solver.approx_tol_3d,
            SolutionRequested::All,
            &GlobalPointSolveOptions::<ObjectHandle>::default(),
        )?;
        if let [sol0, sol1] = sols.as_slice() {
            // [B391]
            let t0 = sol0.start.param(0)?;
            let t1 = sol1.start.param(0)?;
            let dist0 = self.law_interval.distance_from(t0);
            let dist1 = self.law_interval.distance_from(t1);
            if dist0 < dist1 / 2.0 {
                sols.remove_at(1, 1);
            } else if dist1 < dist0 / 2.0 {
                sols.remove_at(0, 1);
            } else {
                let val0 = sol0.start.solution_value;
                let val1 = sol1.start.solution_value;
                if val0 < val1 * 0.9 {
                    sols.remove_at(1, 1);
                } else if val1 < val0 * 0.9 {
                    sols.remove_at(0, 1);
                } else {
                    // (SE_MSG(SM_ERR, ..): only signalled) This preserves previous
                    // behavior.
                    sols.remove_at(1, 1);
                }
            }
        }
        let [sol] = sols.as_slice() else {
            return Err(SolidError::blend_solver(
                OP,
                SolverFailure::NoSingleCurveFoot { count: sols.len() },
            ));
        };
        // A foot on or past the curve's end moves along the tangent there (upstream's
        // `!ivl.contains_value(fillet_edge_t, -EFF_ZERO)` block, shared with `StepSolve`).
        let drop_t = sol.start.param(0)?;
        let fillet_edge_t = law_station(k, &curve, drop_t, pnt)?;

        let mut tsect = TsectPnt::new();
        if let Some(slot) = tsect.user_doubles.first_mut() {
            *slot = fillet_edge_t; // SetupOffsetValues() looks for this here.
        }
        let radius = self.setup_offset_values(&tsect)?;
        pnt = match surface1 {
            Some(s) => offset_evaluate_point(k, s, uv)?,
            None => offset_evaluate_point(k, self.surface_mut(rail_index)?, uv)?,
        };

        let mut surface2_rail = None;
        let mut surface2_index = surface2_index;
        if do_surf2_calcs {
            let other_rail = 1 - rail_index;
            let solver = &self.curve_based.solver;
            let surface2 = solver.rail(other_rail)?;
            let domain = surface2.base_surface().natural_uv_domain_with_nurb(k)?;
            // fork WR-609: and the trace's reach (0 without `fillet_trace_reaches_rails`)
            let size = solver.domain_extension(k, Some(surface2.base_surface()), &domain)?;
            let extended = Extent2d::from_points(
                Point2::new(domain.min().x - size.x, domain.min().y - size.y),
                Point2::new(domain.max().x + size.x, domain.max().y + size.y),
            );
            surface2_rail = Some(other_rail);
            let mut s2d = Point3::UNDEF;

            let need_brep = || SolidError::invalid_input(OP, "edge uses without their B-rep");
            let mut other_eu = solver.edgeuses.get(other_rail).copied().flatten();
            if let Some(eu) = other_eu {
                let b = brep.ok_or_else(need_brep)?;
                if edgeuse::uv_trim_curve(b, eu)?.0.is_none() {
                    other_eu = None;
                }
            }
            if let Some(eu) = other_eu {
                let b = brep.ok_or_else(need_brep)?;
                if let Some(f) = edgeuse::face(b, eu)? {
                    let same =
                        b.face(f)?.surface.is_some() && surface2.base_id == SurfaceId::Face(f);
                    if !same {
                        other_eu = None;
                    }
                }
            }
            if let Some(eu) = other_eu {
                let b = brep.ok_or_else(need_brep)?;
                let (uv_curve, _) = edgeuse::uv_trim_curve(b, eu)?;
                let uv_curve = uv_curve
                    .ok_or_else(|| SolidError::invalid_input(OP, "edge use without UV curve"))?;
                s2d = uv_curve.evaluate_point(k, drop_t)?;
                let guess = Point2::new(s2d.x, s2d.y);
                if let Some((sol_uv, dist)) =
                    offset_local_point_solve(k, surface2, &extended, pnt, guess)?
                {
                    if dist < 1.1 * radius {
                        s2d.x = sol_uv.x;
                        s2d.y = sol_uv.y;
                    }
                }
            } else {
                let sols = surface_global_point_solve(
                    k,
                    &Surface::from(surface2.surface.clone()),
                    None,
                    &extended,
                    pnt,
                    EFF_ZERO_SQ,
                )?;
                if let [s] = *sols.as_slice() {
                    s2d.x = s.x;
                    s2d.y = s.y;
                }
            }

            let n = guess_t.len();
            *interval_at(intervals, n, OP)? =
                Extent1d::from_min_max(domain.min().x - size.x, domain.max().x + size.x);
            *interval_at(intervals, plus(n, 1, OP)?, OP)? =
                Extent1d::from_min_max(domain.min().y - size.y, domain.max().y + size.y);
            periodicities.push(false);
            periodicities.push(false);
            surface2_index = n;
            guess_t.push(s2d.x);
            guess_t.push(s2d.y);
        }

        let edge_extension =
            5.0 * self.curve_based.solver.surface_extension_factor * (ivl.max() - ivl.min());
        *interval_at(intervals, plus(surface2_index, 2, OP)?, OP)? =
            Extent1d::from_min_max(ivl.min() - edge_extension, ivl.max() + edge_extension);
        periodicities.push(false);
        guess_t.push(fillet_edge_t);

        Ok(DistanceInitialValues {
            surface2_rail,
            surface2_index,
        })
    }
}

// ---- SmVariableRadiusFS virtuals ----------------------------------------------------------------

/// The virtuals of `SmVariableRadiusFS` (the class `ReCalcFilletGeom` runs its
/// `SmFilletIntersector` on): its overrides of `GetJacobianSize`, `SetupOffsetValues`,
/// `OffsetRadiiCanChange`, `LoadJacobian`, `LoadInitialValues`, `SetExtensionFlags`,
/// `GetType`, `IsKindOf` and `GetSolverType`; the rest is the `SmFilletSolver` base
/// (`SmCurveBasedFS` overrides none of these but `GetSolverType`, which
/// `SmVariableRadiusFS` overrides again).
impl FilletSolverOps for VariableRadiusFs {
    fn as_solver_ops(&mut self) -> &mut dyn FilletSolverOps {
        self
    }

    fn solver(&self) -> &FilletSolver {
        &self.curve_based.solver
    }

    fn solver_mut(&mut self) -> &mut FilletSolver {
        &mut self.curve_based.solver
    }

    /// `SmVariableRadiusFS::GetJacobianSize`: 5.
    fn jacobian_size(&self) -> Result<usize> {
        Ok(VariableRadiusFs::jacobian_size(self))
    }

    /// `SmVariableRadiusFS::SetupOffsetValues`.
    fn setup_offset_values(
        &mut self,
        tsect: &TsectPnt,
        offset_dist: Option<&mut f64>,
    ) -> Result<()> {
        let d = VariableRadiusFs::setup_offset_values(self, tsect)?;
        if let Some(out) = offset_dist {
            *out = d;
        }
        Ok(())
    }

    /// `SmVariableRadiusFS::OffsetRadiiCanChange`.
    fn offset_radii_can_change(&self) -> Result<bool> {
        VariableRadiusFs::offset_radii_can_change(self)
    }

    /// `SmVariableRadiusFS::LoadJacobian` ([`VariableRadiusFs::load_jacobian`], which
    /// leaves the in/out offsets as they are).
    fn load_jacobian(
        &mut self,
        k: &Kernel,
        num_equations: &mut usize,
        num_parameters: &mut usize,
        load: &mut JacobianLoad<'_>,
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let offsets = [load.surf1_offset, load.surf2_offset];
        VariableRadiusFs::load_jacobian(
            self,
            k,
            num_equations,
            num_parameters,
            load.rail_index,
            [load.surface1, load.surface2],
            &offsets,
            load.x,
            f,
            jacobian,
        )
    }

    /// The law's slope times the first rail's orientation at the law parameter
    /// [`VariableRadiusFs::load_jacobian`] reads, the unknown it adds last: the first
    /// offset's rate along it (that offset is `r(t)` times the orientation).
    fn first_offset_rate(
        &mut self,
        _k: &Kernel,
        x: &[f64],
        num_parameters: usize,
    ) -> Result<Option<(usize, f64)>> {
        let Some(column) = num_parameters.checked_sub(1) else {
            return Ok(None);
        };
        let Some(&t) = x.get(column) else {
            return Ok(None);
        };
        let [_, slope, _] = self
            .law
            .evaluate(t, &self.law_interval, self.law_orientation)?;
        let [o0, _] = self.curve_based.solver.orientations;
        Ok(Some((column, slope * o0)))
    }

    /// `SmVariableRadiusFS::LoadInitialValues` ([`VariableRadiusFs::load_initial_values`]).
    ///
    /// Every upstream caller passes `*GetSurface(lRailIndex)` as `crSurface1`, so the
    /// offset distances `SetupOffsetValues` sets in the call change it: the call runs
    /// on the solver's own rail surface, which is then copied into `surface1` (the
    /// callers' copy of it). `rlSurface2Index` is `2` on entry (the callers that pass
    /// `rbDoSurf2Calcs == 0` set it so; the others leave it to this call).
    fn load_initial_values(
        &mut self,
        k: &Kernel,
        brep: Option<&mut Brep>,
        do_surf2_calcs: bool,
        rail_index: usize,
        surface1: &mut OffsetSurface,
        surface1_index: usize,
        intervals: &mut ExtentNd,
        periodicities: &mut Vec<bool>,
        guess_t: &mut Vec<f64>,
    ) -> Result<Option<InitialValues>> {
        self.curve_based
            .solver
            .rail_mut(rail_index)?
            .clone_from(surface1);
        let r = VariableRadiusFs::load_initial_values(
            self,
            k,
            brep.as_deref(),
            do_surf2_calcs,
            rail_index,
            None,
            surface1_index,
            2,
            intervals,
            periodicities,
            guess_t,
        );
        surface1.clone_from(self.curve_based.solver.rail(rail_index)?);
        let v = r?;
        Ok(v.surface2_rail.map(|surface2_rail| InitialValues {
            surface2_rail,
            surface2_index: v.surface2_index,
        }))
    }

    /// `SmVariableRadiusFS::SetExtensionFlags` ([`VariableRadiusFs::set_extension_flags`]).
    ///
    /// # Errors
    ///
    /// Those of [`VariableRadiusFs::set_extension_flags`].
    fn set_extension_flags(
        &mut self,
        k: &Kernel,
        b: &Brep,
        corners: &dyn crate::blend::fillet_solver::p1::ExtensionCorners,
    ) -> Result<()> {
        VariableRadiusFs::set_extension_flags(self, k, b, corners)
    }

    /// `SmVariableRadiusFS::GetType`.
    fn type_code(&self) -> Result<i64> {
        Ok(VariableRadiusFs::TYPE)
    }

    /// `SmVariableRadiusFS::IsKindOf`.
    fn is_kind_of(&self, t: i64) -> Result<bool> {
        Ok(VariableRadiusFs::is_kind_of(self, t))
    }

    /// `SmVariableRadiusFS::GetSolverType`.
    fn solver_type(&self) -> Result<FilletSolverType> {
        Ok(VariableRadiusFs::solver_type(self))
    }

    /// `SM_CAST_PTR(SmVariableRadiusFS, this)`.
    fn variable_radius_mut(&mut self) -> Option<&mut VariableRadiusFs> {
        Some(self)
    }

    fn round_section(&self) -> RoundSection {
        self.law.section
    }
}

// ---- SmConstantDistanceFS virtuals --------------------------------------------------------------

/// The virtuals of `SmConstantDistanceFS`: its overrides of `CanMakeAnalytic`,
/// `GetJacobianSize`, `GetSolverType`, `LoadJacobian`, `LoadInitialValues`,
/// `SetupOffsetValues`, `GetType` and `IsKindOf` (unit
/// `blend.fillet_standard_solver_p1`), plus the `GetDistance` cast
/// `SmFindClippedRadiusEFO` makes; the rest is the `SmFilletSolver` base.
impl FilletSolverOps for ConstantDistanceFs {
    fn as_solver_ops(&mut self) -> &mut dyn FilletSolverOps {
        self
    }

    fn solver(&self) -> &FilletSolver {
        &self.solver
    }

    fn solver_mut(&mut self) -> &mut FilletSolver {
        &mut self.solver
    }

    /// `SmConstantDistanceFS::GetJacobianSize`: 5.
    fn jacobian_size(&self) -> Result<usize> {
        Ok(ConstantDistanceFs::jacobian_size(self))
    }

    /// `SmConstantDistanceFS::SetupOffsetValues`.
    fn setup_offset_values(
        &mut self,
        tsect: &TsectPnt,
        offset_dist: Option<&mut f64>,
    ) -> Result<()> {
        let d = ConstantDistanceFs::setup_offset_values(self, tsect)?;
        if let Some(out) = offset_dist {
            *out = d;
        }
        Ok(())
    }

    /// `SmConstantDistanceFS::CanMakeAnalytic`: `TRUE`.
    fn can_make_analytic(&self) -> Result<bool> {
        Ok(ConstantDistanceFs::can_make_analytic(self))
    }

    /// `SmConstantDistanceFS::LoadJacobian` ([`ConstantDistanceFs::load_jacobian`], which
    /// only reads the in/out offsets).
    fn load_jacobian(
        &mut self,
        k: &Kernel,
        num_equations: &mut usize,
        num_parameters: &mut usize,
        load: &mut JacobianLoad<'_>,
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        ConstantDistanceFs::load_jacobian(
            self,
            k,
            num_equations,
            num_parameters,
            load.rail_index,
            [load.surface1, load.surface2],
            [load.surf1_offset, load.surf2_offset],
            load.x,
            f,
            jacobian,
        )
    }

    /// The first rail's orientation on the radius unknown [`ConstantDistanceFs::load_jacobian`]
    /// adds last: the first offset is `o0 * r`, so its rate with respect to `r` is `o0`.
    fn first_offset_rate(
        &mut self,
        _k: &Kernel,
        _x: &[f64],
        num_parameters: usize,
    ) -> Result<Option<(usize, f64)>> {
        let Some(column) = num_parameters.checked_sub(1) else {
            return Ok(None);
        };
        let [o0, _] = self.solver.orientations;
        Ok(Some((column, o0)))
    }

    /// `SmConstantDistanceFS::LoadInitialValues` ([`ConstantDistanceFs::load_initial_values`]).
    ///
    /// Every upstream caller passes `*GetSurface(lRailIndex)` as `crSurface1`, so the
    /// offset distances the call sets change it: the call runs on the solver's own rail
    /// surface, which is then copied into `surface1` (the callers' copy of it), as for
    /// `SmVariableRadiusFS`. `rlSurface2Index` is `2` on entry (the callers that pass
    /// `rbDoSurf2Calcs == 0` set it so; the others leave it to this call).
    fn load_initial_values(
        &mut self,
        k: &Kernel,
        brep: Option<&mut Brep>,
        do_surf2_calcs: bool,
        rail_index: usize,
        surface1: &mut OffsetSurface,
        surface1_index: usize,
        intervals: &mut ExtentNd,
        periodicities: &mut Vec<bool>,
        guess_t: &mut Vec<f64>,
    ) -> Result<Option<InitialValues>> {
        self.solver.rail_mut(rail_index)?.clone_from(surface1);
        let r = ConstantDistanceFs::load_initial_values(
            self,
            k,
            brep.as_deref(),
            do_surf2_calcs,
            rail_index,
            crate::blend::fillet_standard_solver::p1::InitialSurface::Rail(rail_index),
            surface1_index,
            2,
            intervals,
            periodicities,
            guess_t,
        );
        surface1.clone_from(self.solver.rail(rail_index)?);
        let v = r?;
        Ok(v.surface2_rail.map(|surface2_rail| InitialValues {
            surface2_rail,
            surface2_index: v.surface2_index,
        }))
    }

    /// `SmConstantDistanceFS::GetType`.
    fn type_code(&self) -> Result<i64> {
        Ok(ConstantDistanceFs::TYPE)
    }

    /// `SmConstantDistanceFS::IsKindOf`.
    fn is_kind_of(&self, t: i64) -> Result<bool> {
        Ok(ConstantDistanceFs::is_kind_of(self, t))
    }

    /// `SmConstantDistanceFS::GetSolverType`.
    fn solver_type(&self) -> Result<FilletSolverType> {
        Ok(ConstantDistanceFs::solver_type(self))
    }

    /// `((SmConstantDistanceFS*)this)->GetDistance()`.
    fn constant_distance(&self) -> Result<f64> {
        Ok(self.distance())
    }
}

// ---- SmSurfaceSurfaceFS ---------------------------------------------------------------------------

impl SurfaceSurfaceFs {
    /// `SmSurfaceSurfaceFS(crContext, dThisApproxTol3d, dAngleTolerance,
    /// dTangencyTolerance, dOffsetRadiusSurface1, dOffsetRadiusSurface2, crSurface1,
    /// crSurface2, bOrientationSurface1, bOrientationSurface2, crUVGuessSurface1,
    /// crUVGuessSurface2)`: the constant-radius solver over the two surfaces, the UV
    /// guesses and `SM_BT_MINIMAL` trimming. The constructor's fillet geometry is
    /// stored in `pseudo` for solver `id` and receives copies of the offsets
    /// (`FinishConstruction`, in the `SmConstantRadiusFS` constructor).
    ///
    /// # Errors
    ///
    /// Those of [`ConstantRadiusAssistedFs::from_surfaces`].
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        k: &Kernel,
        pseudo: &mut FilletBrep,
        id: FilletSolverId,
        approx_tol_3d: f64,
        ang_tol_rad: f64,
        tangency_tolerance: f64,
        offset_radii: [f64; 2],
        surfaces: [(Surface, SurfaceId); 2],
        orientations: [bool; 2],
        uv_guesses: [Point2; 2],
    ) -> Result<Self> {
        let base = ConstantRadiusAssistedFs::from_surfaces(
            k,
            pseudo,
            id,
            approx_tol_3d,
            ang_tol_rad,
            tangency_tolerance,
            offset_radii,
            surfaces,
            orientations,
        )?;
        Ok(Self {
            base,
            uv_guesses,
            trim_type: BoundaryTrimmingType::Minimal,
        })
    }

    /// `SmSurfaceSurfaceFS::IsKindOf`: its own type or a type a constant-radius solver
    /// is.
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == Self::TYPE || constant_radius_is_kind_of(t)
    }

    /// `SmConstantRadiusFS::LoadInitialValues` of a surface/surface solver (its
    /// `SetupOffsetExtension`): [`constant_radius_load_initial_values`].
    ///
    /// # Errors
    ///
    /// Those of [`constant_radius_load_initial_values`].
    #[allow(clippy::too_many_arguments)]
    pub fn load_initial_values(
        &mut self,
        k: &Kernel,
        brep: Option<&mut Brep>,
        do_surf2_calcs: bool,
        rail_index: usize,
        surface1: &mut OffsetSurface,
        surface1_index: usize,
        intervals: &mut ExtentNd,
        periodicities: &mut Vec<bool>,
        guess_t: &mut Vec<f64>,
    ) -> Result<Option<InitialValues>> {
        constant_radius_load_initial_values(
            self,
            k,
            brep,
            do_surf2_calcs,
            rail_index,
            surface1,
            surface1_index,
            intervals,
            periodicities,
            guess_t,
        )
    }

    /// `SmSurfaceSurfaceFS::CalcFilletGeom`: the start point of the ball from the UV
    /// guesses (curve point the middle of the two offset points, curve tangent the
    /// cross product of their normals), then a step along the offset intersection.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for parallel normals at the guesses; those of the evaluations and of
    /// `StepSolve`; `SM_ERR_NULL_POINTER` once the geometry is to be built: this entry
    /// point is a solver outside an executive, whose `m_pExecutive->GetPseudoBrep()`
    /// upstream dereferences `NULL` (a solver in a live fillet session runs
    /// [`SurfaceSurfaceFs::calc_fillet_geom_with_context`]).
    pub fn calc_fillet_geom(&mut self, k: &Kernel) -> Result<()> {
        if self.calc_fillet_start(k)?.is_none() {
            return Ok(());
        }
        Err(Failure::new(
            OP_SS_CALC,
            BlendFailure::FilletSetUpInvalid(FilletSetUp::SolverExecutive),
        )
        .into_error())
    }

    /// `SmSurfaceSurfaceFS::CalcFilletGeom` up to `m_pExecutive->GetPseudoBrep()`: the
    /// start point from the UV guesses, the step along the offset intersection
    /// (`StepSolve`, retried after three alternating point solves), the extended
    /// domains. `None` where upstream returns `SM_SUCCESS` before that (no good step,
    /// or no fillet geometry).
    ///
    /// # Errors
    ///
    /// As [`SurfaceSurfaceFs::calc_fillet_geom`] before the pseudo-B-rep.
    pub fn calc_fillet_start(&mut self, k: &Kernel) -> Result<Option<SurfaceSurfaceStart>> {
        const OP: &str = OP_SS_CALC;
        let domain1 = self
            .base
            .surface(0)?
            .surface
            .natural_uv_domain_with_nurb(k)?;
        let domain2 = self
            .base
            .surface(1)?
            .surface
            .natural_uv_domain_with_nurb(k)?;

        // Need to solve for start point using guess point
        let [g0, g1] = self.uv_guesses;
        let mut curr = TsectPnt::new();
        *curr.uv_pos_mut(SrfIndex::First) = g0;
        *curr.uv_deriv_mut(SrfIndex::First) = Point2::new(0.0, 0.0);
        *curr.uv_pos_mut(SrfIndex::Second) = g1;
        *curr.uv_deriv_mut(SrfIndex::Second) = Point2::new(0.0, 0.0);
        let p1 = offset_evaluate_point(k, self.base.surface_mut(0)?, g0)?;
        let p2 = offset_evaluate_point(k, self.base.surface_mut(1)?, g1)?;
        *curr.crv_pos_mut() = (p1 + p2) / 2.0;
        let n1 = offset_evaluate_normal(k, self.base.surface_mut(0)?, g0)?;
        let n2 = offset_evaluate_normal(k, self.base.surface_mut(1)?, g1)?;
        *curr.crv_deriv_mut() = n1.cross(n2);
        if curr.crv_deriv().length_squared() < EFF_ZERO_SQ {
            return Err(SolidError::blend_solver(
                OP,
                SolverFailure::OffsetNormalsParallel,
            ));
        }

        let mut step = 0.0001;
        let mut stepped = TsectPnt::new();
        let mut outcome = StepSolveOutcome::default();
        FilletSolver::step_solve(
            self,
            k,
            None,
            &curr,
            &mut step,
            &domain1,
            &domain2,
            &mut stepped,
            &mut outcome,
        )?;
        if !outcome.found_good_point {
            for _ii in 0..3 {
                let p4 = offset_evaluate_point(
                    k,
                    self.base.surface_mut(1)?,
                    curr.uv_pos(SrfIndex::Second),
                )?;
                if let Some((uv, _)) = offset_local_point_solve(
                    k,
                    self.base.surface(0)?,
                    &domain1,
                    p4,
                    curr.uv_pos(SrfIndex::First),
                )? {
                    *curr.uv_pos_mut(SrfIndex::First) = uv;
                }
                let p3 = offset_evaluate_point(
                    k,
                    self.base.surface_mut(0)?,
                    curr.uv_pos(SrfIndex::First),
                )?;
                if let Some((uv, _)) = offset_local_point_solve(
                    k,
                    self.base.surface(1)?,
                    &domain2,
                    p3,
                    curr.uv_pos(SrfIndex::Second),
                )? {
                    *curr.uv_pos_mut(SrfIndex::Second) = uv;
                }
            }
            FilletSolver::step_solve(
                self,
                k,
                None,
                &curr,
                &mut step,
                &domain1,
                &domain2,
                &mut stepped,
                &mut outcome,
            )?;
            if !outcome.found_good_point {
                return Ok(None);
            }
        }

        let tsect_pnts = vec![stepped];
        let mut domain1 = domain1;
        let mut domain2 = domain2;
        let base1 = Surface::from(self.base.surface(0)?.surface.clone());
        let base2 = Surface::from(self.base.surface(1)?.surface.clone());
        ConstantRadiusOps::setup_offset_extension(self, k, &base1, &mut domain1)?;
        ConstantRadiusOps::setup_offset_extension(self, k, &base2, &mut domain2)?;

        if self.base.solver.fillet_geoms.is_empty() {
            return Ok(None);
        }
        Ok(Some(SurfaceSurfaceStart {
            tsect_pnts,
            domains: [domain1, domain2],
        }))
    }
}
