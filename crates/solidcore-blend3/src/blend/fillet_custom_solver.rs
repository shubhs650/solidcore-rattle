// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Custom fillet solvers: the "Eiffel tower" solver (two different offset radii and
//! a swept angle of the larger arc), the secant constant-radius solver (the rolling
//! ball cuts one surface at a secant angle) and the surface generator building the
//! "Eiffel tower" cross-section fillet surface.
//!
//! Upstream: `source/SMLib/src/SmFilletCustomSolver.cpp`,
//! `source/SMLib/inc/SmFilletCustomSolver.h`.
//!
//! | Rust                                              | Upstream                                          |
//! |---------------------------------------------------|---------------------------------------------------|
//! | [`EiffelTowerFs`], [`EiffelTowerFs::new`]         | `SmEiffelTowerFS` (members, constructor; `Drop` is the destructor) |
//! | [`EiffelTowerFs::load_initial_values`]            | `SmEiffelTowerFS::LoadInitialValues`              |
//! | [`EiffelTowerFs::load_jacobian`]                  | `SmEiffelTowerFS::LoadJacobian`                   |
//! | [`EiffelTowerCrossSectionFsg`]                    | `SmEiffelTowerCrossSectionFSG` (constructor; `Drop` is the destructor) |
//! | [`EiffelTowerCrossSectionFsg::create_surface`]    | `SmEiffelTowerCrossSectionFSG::CreateSurface`     |
//! | [`SecantConstantRadiusFs`], [`SecantConstantRadiusFs::new`] | `SmSecantConstantRadiusFS` (members, constructor; `Drop` is the destructor) |
//! | [`SecantConstantRadiusFs::load_initial_values`]   | `SmSecantConstantRadiusFS::LoadInitialValues`     |
//! | [`SecantConstantRadiusFs::load_jacobian`]         | `SmSecantConstantRadiusFS::LoadJacobian`          |
//! | [`ConstantRadiusAssistedFs`] (CO-PORTED)          | `SmConstantRadiusFS` / `SmConstantRadiusAssistedFS` over the `SmFilletSolver` base ([`FilletSolver`]) |
//! | `impl FilletSolverOps for ConstantRadiusAssistedFs` | the same inherited overrides plus `SmConstantRadiusFS::LoadJacobian` (`blend.fillet_standard_solver_p1`'s methods), `SmConstantRadiusAssistedFS::IsKindOf`, `SmConstantRadiusFS::LoadInitialValues` and `SmConstantRadiusAssistedFS::PointOnPlaneSolve` (`_p2`'s) (the class `blend.fillet_intersector` runs `ComputeSurfaceValues` on) |
//! | `impl FilletSolverOps` for both solvers            | their `LoadJacobian` / `LoadInitialValues` overrides; the inherited `SmConstantRadiusFS` / `SmConstantRadiusAssistedFS` overrides `GetJacobianSize`, `SetupOffsetValues`, `OffsetRadiiCanChange`, `GetType` call `blend.fillet_standard_solver_p1`'s, `IsKindOf` and `PointOnPlaneSolve` `_p2`'s |
//! | [`OffsetSurface`], [`SurfaceId`]                  | an `SmOffsetSurface*` rail surface (unit `surface.offset_surface`) and the identity of its base pointer |
//! | [`JacobianLoad`], [`InitialValues`]               | the in/out arguments of `LoadJacobian`, `LoadInitialValues` |
//!
//! Deviations:
//! - **Object model.** The solvers are structs over a co-ported
//!   [`ConstantRadiusAssistedFs`] (the `SmConstantRadiusFS` / `SmConstantRadiusAssistedFS`
//!   members, units `blend.fillet_standard_solver_p1/_p2`) holding the ported
//!   `SmFilletSolver` base ([`FilletSolver`], `blend.fillet_solver_p1`); both solvers
//!   implement [`FilletSolverOps`]. `GetSurface` is the base's (the fillet geometry for
//!   the surfaces is never set here). A
//!   missing surface or an out-of-range rail index (upstream dereferences `NULL` or
//!   indexes past the two-element arrays) is [`SolidError::InvalidInput`]. The
//!   base-class constructor from an edge use ([`ConstantRadiusAssistedFs::from_edgeuse`])
//!   is `blend.fillet_standard_solver_p1`'s `constant_radius_from_edgeuse` (it takes the
//!   B-rep mutably: `SmEdgeuse::EvaluateBinormal` may create UV trim curves, and the
//!   pseudo B-rep that receives the base constructor's fillet geometry, which
//!   `FinishConstruction` fills); [`ConstantRadiusAssistedFs::from_parts`] builds the
//!   members directly with the base-class defaults, without that geometry
//!   ([`ConstantRadiusAssistedFs::from_solver_parts`] on a constructed base).
//! - **Offset surfaces.** A rail surface is an [`OffsetSurface`]: the ported
//!   `SmOffsetSurface` ([`offset_surface::OffsetSurface`], which owns a copy of its
//!   base) with a [`SurfaceId`] standing for the base `SmSurface*`: upstream compares
//!   base pointers (`GetBaseSurface() == ...`, `pF->GetSurface() != pBase2`), which
//!   compare these ids. Its evaluations store the base extension they make, as
//!   upstream's `const` evaluators do, so `crSurface1` of `LoadInitialValues` is
//!   `&mut`. Upstream's `crSurface1` may be one of the solver's own surfaces
//!   (`GetSurface(i)`), which then keeps that extension after the call; here it is the
//!   caller's surface, a separate object (`SmConstantRadiusAssistedFS::PointOnPlaneSolve`,
//!   `blend.fillet_standard_solver_p2`, hands its extension back to the solver's
//!   offset). `GuessPointOnPlaneSolve` runs on the solver itself, whose offsets keep
//!   the extensions it makes.
//!   For the same reason `rpSurface2->LocalPointSolve` runs on a copy of the other
//!   rail's offset and drops an extension it makes (its `MINIMIZE` solve is
//!   `LocalPointSolve_1`).
//! - **Arguments.** Out-params become return values; `SmContext` arguments are dropped.
//!   `LoadJacobian` takes the base-surface identities of `rpSurface1` / `rpSurface2`
//!   (the only use of those pointers) and their offsets by value (never written);
//!   `rbFoundAnswer` is the result. `LoadInitialValues` returns the rail index of
//!   `rpSurface2` (always `GetSurface(1 - lRailIndex)`) and `rlSurface2Index`, or
//!   `None` when `rbDoSurf2Calcs` is `0` (nothing is touched); on an error nothing
//!   is returned (upstream has already set `rpSurface2`, to that same surface).
//!   `CreateSurface` takes
//!   the solver's `GetThisApproxTol3d()` (the only solver value it reads) and drops
//!   its unused centre line, surface and UV curve arguments; the rails are plain
//!   B-spline curves (the fillet intersector builds them with `sm_FlushCrv`) and are
//!   changed in place as upstream (knot insertion and the skinning's rail
//!   synchronisation). The fillet points are the `SmTsectPnt`s themselves.
//! - **Indexing.** `rF`, the Jacobian, `crX`, `rGuessT` and `rIntervals` are indexed
//!   with checks: an index upstream would read or write out of bounds is
//!   [`SolidError::InvalidInput`]. `rIntervals` must have room for the two new
//!   intervals, as upstream's fixed-size `SmExtentNd`.
//! - **Callees.** `SmConstantRadiusAssistedFS::GuessPointOnPlaneSolve` is
//!   `blend.fillet_standard_solver_p2`'s
//!   [`ConstantRadiusAssistedFs::guess_point_on_plane_solve`]. Offset
//!   evaluations use the real offset port; point solvers and default singularity
//!   construction propagate the errors of their surface dispatchers.
pub(crate) use ::solidcore_blend1::blend::fillet_custom_solver::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_geom::p1::{FilletBrep, FilletSolverId};
use crate::blend::fillet_intersector::FilletSolverOps as IntersectorOps;
use crate::blend::fillet_solver::p1::{
    FilletSolver, FilletSolverOps, FilletSolverType, OffsetSurfaceSlot,
};
use crate::blend::fillet_standard_solver::p1::CONSTANT_RADIUS_ASSISTED_FS_TYPE;
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p5::is_arc_base;
use crate::curve::curve::Curve;
use crate::error::blend::trace::defect;
use crate::error::blend::{SolverFailure, TraceFailure};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::segment_segment_intersect;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::matrix::Matrix;
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::NurbCircleParam;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::SkinnedSurfaceOptions;
use crate::nurbs::knots::Side;
use crate::surface::offset_surface;
use crate::surface::surf_of_extrusion::SurfOfExtrusion;
use crate::surface::surface::p1::{evaluate_1st_derivatives, evaluate_2nd_derivatives};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p7::{compute_inward_vector, drop_vectors_at};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as edgeuse;
use crate::topology::{Brep, EdgeuseId, FaceId, ObjectHandle};

// ---- co-ported solver data ------------------------------------------------------------

/// The `SmConstantRadiusFS` / `SmConstantRadiusAssistedFS` part the custom solvers read
/// (CO-PORTED from `blend.fillet_standard_solver_p1`): the `SmFilletSolver` base
/// ([`FilletSolver`], unit `blend.fillet_solver_p1`) and the offset radii.
#[derive(Debug, Clone)]
pub struct ConstantRadiusAssistedFs {
    /// The `SmFilletSolver` base.
    pub solver: FilletSolver,
    /// `m_dFilletRadii`: the offset radius of each surface.
    pub fillet_radii: [f64; 2],
    /// The object is an `SmConstantRadiusFS` itself, not an
    /// `SmConstantRadiusAssistedFS`: `GetType`, `IsKindOf`, `GetSolverType` and
    /// `PointOnPlaneSolve` are then `SmConstantRadiusFS`'s (the last the base
    /// `SmFilletSolver::PointOnPlaneSolve`). Set by the constructors that build a plain
    /// `SmConstantRadiusFS` (`SetFilletParameters`); `false` from [`Self::from_parts`].
    pub plain: bool,
}

impl ConstantRadiusAssistedFs {
    /// The base as the `SmFilletSolver` constructor initialises it
    /// (`m_dSurfaceExtensionFactor = 0.5`, `m_dConversionTol = SM_EFF_ZERO / 10`), with
    /// the edge uses, offset surfaces (keys 0 and 1), orientations and radii given (what
    /// the `SmConstantRadiusFS` constructor computes from the edge use). The base is
    /// [`FilletSolver::new`], without the constructor's fillet geometry.
    #[must_use]
    pub fn from_parts(
        approx_tol_3d: f64,
        ang_tol_rad: f64,
        tangency_tolerance: f64,
        fillet_radii: [f64; 2],
        surfaces: [Option<OffsetSurface>; 2],
        orientations: [f64; 2],
        edgeuses: [Option<EdgeuseId>; 2],
    ) -> Self {
        Self::from_solver_parts(
            FilletSolver::new(approx_tol_3d, ang_tol_rad, tangency_tolerance),
            fillet_radii,
            surfaces,
            orientations,
            edgeuses,
        )
    }

    /// [`ConstantRadiusAssistedFs::from_parts`] on a constructed base (the
    /// `SmConstantRadiusFS` constructors pass [`FilletSolver::new_in`]'s, which holds
    /// the constructor's fillet geometry).
    #[must_use]
    pub fn from_solver_parts(
        mut solver: FilletSolver,
        fillet_radii: [f64; 2],
        surfaces: [Option<OffsetSurface>; 2],
        orientations: [f64; 2],
        edgeuses: [Option<EdgeuseId>; 2],
    ) -> Self {
        solver.edgeuses = edgeuses;
        let [s0, s1] = surfaces;
        solver.surfaces = [
            s0.map(|surface| OffsetSurfaceSlot { key: 0, surface }),
            s1.map(|surface| OffsetSurfaceSlot { key: 1, surface }),
        ];
        solver.orientations = orientations;
        Self {
            solver,
            fillet_radii,
            plain: false,
        }
    }

    /// `SmConstantRadiusAssistedFS(crContext, dThisApproxTol3d, dAngleTolerance,
    /// dTangencyTolerance, dFilletRadius1, dFilletRadius2, pEdgeuse)`: the offset
    /// surfaces and orientations of the faces at `edgeuse` and its radial, with the
    /// constructor's fillet geometry in `pseudo` for solver `id`.
    ///
    /// # Errors
    ///
    /// Those of `SmConstantRadiusFS::SmConstantRadiusFS`
    /// ([`crate::blend::fillet_standard_solver::p1::constant_radius_from_edgeuse`]).
    #[allow(clippy::too_many_arguments)]
    pub fn from_edgeuse(
        k: &Kernel,
        brep: &mut Brep,
        pseudo: &mut FilletBrep,
        id: FilletSolverId,
        approx_tol_3d: f64,
        ang_tol_rad: f64,
        tangency_tolerance: f64,
        fillet_radius1: f64,
        fillet_radius2: f64,
        edgeuse: EdgeuseId,
    ) -> Result<Self> {
        crate::blend::fillet_standard_solver::p1::constant_radius_from_edgeuse(
            k,
            brep,
            pseudo,
            id,
            approx_tol_3d,
            ang_tol_rad,
            tangency_tolerance,
            fillet_radius1,
            edgeuse,
            Some(fillet_radius2),
        )
    }

    /// `GetSurface(lRailIndex)`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a rail index above 1 or a missing surface.
    pub fn surface(&self, rail: usize) -> Result<&OffsetSurface> {
        self.solver
            .surface(rail)?
            .map(|slot| &slot.surface)
            .ok_or_else(|| SolidError::invalid_input(OP, "no offset surface for the rail"))
    }

    /// Takes over the base extension of `copy`, a copy of `GetSurface(rail)` that a
    /// caller evaluated in its place (`LoadInitialValues`' `crSurface1`): upstream
    /// evaluates the solver's own offset surface, whose `m_pExtendedSurface` then holds
    /// it. A caller that passes a copy of `GetSurface(i)` must hand it back this way
    /// (as `point_on_plane_solve` does).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a rail index above 1 or a missing surface.
    pub fn take_surface_extension(&mut self, rail: usize, copy: &OffsetSurface) -> Result<()> {
        self.surface_mut(rail)?
            .surface
            .take_extension_of(&copy.surface);
        Ok(())
    }

    pub(crate) fn surface_mut(&mut self, rail: usize) -> Result<&mut OffsetSurface> {
        self.solver
            .surface_mut(rail)?
            .map(|slot| &mut slot.surface)
            .ok_or_else(|| SolidError::invalid_input(OP, "no offset surface for the rail"))
    }

    fn orientation(&self, rail: usize) -> Result<f64> {
        self.solver.orientation(rail)
    }

    fn radius(&self, rail: usize) -> Result<f64> {
        self.fillet_radii
            .get(rail)
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP, "rail index out of range"))
    }

    /// `GetSurface(i)->SetOffsetDistance(m_dFilletRadii[i]*m_dOrientations[i])`.
    fn reset_offset(&mut self, rail: usize) -> Result<()> {
        let d = self.radius(rail)? * self.orientation(rail)?;
        self.surface_mut(rail)?.set_offset_distance(d);
        Ok(())
    }
}

#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn initial_setup(
    fs: &ConstantRadiusAssistedFs,
    k: &Kernel,
    brep: Option<&mut Brep>,
    rail_index: usize,
    surface1: &mut OffsetSurface,
    surface1_index: usize,
    intervals: &ExtentNd,
    guess_t: &[f64],
    op: &'static str,
) -> Result<InitialSetup> {
    if rail_index > 1 {
        return Err(SolidError::invalid_input(op, "rail index out of range"));
    }
    let other_rail = 1 - rail_index;
    let surface2 = fs.surface(other_rail)?;

    let uv1 = Point2::new(
        x_at(guess_t, surface1_index, op)?,
        x_at(guess_t, checked_add(surface1_index, 1, op)?, op)?,
    );
    let pnt = offset_evaluate_point(k, surface1, uv1)?;
    let base2 = surface2.base_surface();
    let mut domain1 = offset_natural_uv_domain(surface1);
    let mut domain2 = offset_natural_uv_domain(surface2);

    // Now find the UV guess on the other Rail's surface
    let mut fillet_edge: Option<(&Curve, f64)> = None;
    let uv2: Point2;

    // If we have edgeuses then use them to compute a point on the other surfaces
    // If not then drop the point to the other surface.
    let mut other_eu = fs.solver.edgeuses.get(other_rail).copied().flatten();
    let need_brep = || SolidError::invalid_input(op, "edge uses without their B-rep");
    if let Some(eu) = other_eu {
        let b = brep.as_deref().ok_or_else(need_brep)?;
        if edgeuse::uv_trim_curve(b, eu)?.0.is_none() {
            other_eu = None;
        }
    }

    // But: if we are rolling on a different face (e.g., doing a rollover),
    // then this is the wrong Edgeuse, and we don't have an appropriate one to use.
    if let Some(eu) = other_eu {
        let b = brep.as_deref().ok_or_else(need_brep)?;
        if let Some(f) = edgeuse::face(b, eu)? {
            let same = b.face(f)?.surface.is_some() && surface2.base_id == SurfaceId::Face(f);
            if !same {
                other_eu = None;
            }
        }
    }

    if let Some(eu) = other_eu {
        let b = brep.as_deref().ok_or_else(need_brep)?;
        let edge_id = edgeuse::edge(b, eu)?
            .ok_or_else(|| SolidError::invalid_input(op, "edge use without edge"))?;
        let edge = b.edge(edge_id)?;
        let curve = edge
            .curve
            .as_ref()
            .ok_or_else(|| SolidError::invalid_input(op, "edge without curve"))?;
        let ivl = edge.interval;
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
                op,
                SolverFailure::NoSingleCurveFoot { count: sols.len() },
            ));
        };
        let mut t = sol.start.param(0)?;

        // If the curve is closed, and the solution is within tol of an
        // end point, snap the solution to whichever end (start or finish)
        // such that the direction that moves towards the interior of the curve
        // also moves generally towards the interior of the surface.
        if curve.is_closed(k, &ivl, 0.0)? {
            let p3 = curve.evaluate_point(k, t)?;
            let inward = offset_compute_inward_vector(k, surface1, uv1)?;
            let dropped = curve.drop_point(
                k,
                &ivl,
                p3,
                Some(inward),
                fs.solver.approx_tol_3d,
                None,
                SolverOperation::Minimize,
            )?;
            if dropped.success {
                t = dropped.parameter;
            }
        }

        // Now determine edgeuses, surfaces and orientations for current
        // iteration of the solver.
        let (uv_curve, _) = edgeuse::uv_trim_curve(b, eu)?;
        let uv_curve =
            uv_curve.ok_or_else(|| SolidError::invalid_input(op, "edge use without UV curve"))?;
        let p2d = uv_curve.evaluate_point(k, t)?;
        let mut guess2 = Point2::new(p2d.x, p2d.y);

        // Before we add it drop point to other surface to get a better guess
        if let Some((sol_uv, dist)) = offset_local_point_solve(k, surface2, &domain2, pnt, guess2)?
        {
            if dist < (fs.radius(0)?.abs() + fs.radius(1)?.abs()) {
                guess2 = sol_uv;
            }
        }
        uv2 = guess2;
        fillet_edge = Some((curve, t));
    } else {
        let base2_domain = base2.natural_uv_domain_with_nurb(k)?;
        let sols = surface_global_point_solve(
            k,
            base2,
            face_owner(brep, surface2.base_id),
            &base2_domain,
            pnt,
            EFF_ZERO_SQ,
        )?;
        let Some(sol) = unique_surface_foot(
            k,
            base2,
            surface2.surface.is_periodic(),
            &base2_domain,
            &sols,
        )?
        else {
            return Err(SolidError::blend_trace(
                op,
                TraceFailure::NoSingleSurfaceFoot { count: sols.len() },
            ));
        };
        uv2 = sol;
    }

    let base1 = surface1.base_surface();
    let normal1 = base1
        .evaluate_normal(k, uv1, Side::Left, Side::Left)?
        .unitize()?;
    let normal2 = base2
        .evaluate_normal(k, uv2, Side::Left, Side::Left)?
        .unitize()?;

    let (plane_orig, plane_normal) = if let Some((curve, t)) = fillet_edge {
        let pv = curve.evaluate(k, t, 1, true, true)?;
        let [p, d, ..] = *pv.as_slice() else {
            return Err(defect(op, ONE_DERIVATIVE));
        };
        (p, d)
    } else {
        (pnt, normal1.cross(normal2))
    };

    let ivl_u = intervals
        .get(surface1_index)
        .ok_or_else(|| SolidError::invalid_input(op, "rIntervals index out of range"))?;
    let ivl_v = intervals
        .get(checked_add(surface1_index, 1, op)?)
        .ok_or_else(|| SolidError::invalid_input(op, "rIntervals index out of range"))?;
    let min = Point2::new(ivl_u.min(), ivl_v.min());
    let max = Point2::new(ivl_u.max(), ivl_v.max());
    // (status ignored upstream)
    // fork 66b02de passes this on (SER)
    domain1.set_min_max(min, max)?;
    let size2: Vec2 = fs.solver.surface_extension_factor * domain2.size();
    let min = Point2::new(domain2.min().x - size2.x, domain2.min().y - size2.y);
    let max = Point2::new(domain2.max().x + size2.x, domain2.max().y + size2.y);
    // fork 66b02de passes this on (SER)
    domain2.set_min_max(min, max)?;

    Ok(InitialSetup {
        surface2_rail: other_rail,
        uv1,
        uv2,
        normal1,
        normal2,
        plane_orig,
        plane_normal,
        domain1,
        domain2,
    })
}

// ---- SmEiffelTowerFS ------------------------------------------------------------------

/// The "Eiffel tower" fillet solver (`SmEiffelTowerFS`): constant-radius filleting
/// between two surfaces with different offset radii, where the arc of the larger
/// radius sweeps `tower_angle`.
#[derive(Debug, Clone)]
pub struct EiffelTowerFs {
    /// The `SmConstantRadiusAssistedFS` base (radius 0 is `dFilletRadius1`, the
    /// offset of the input edge use's surface; radius 1 is `dFilletRadius2`).
    pub base: ConstantRadiusAssistedFs,
    /// `m_dTowerAngle`: secant angle for surface 2, in radians.
    pub tower_angle: f64,
}

impl EiffelTowerFs {
    /// `SmEiffelTowerFS(..., dFilletRadius1, dFilletRadius2, dTowerAngle, pEdgeuse)`
    /// over its already built base (see [`ConstantRadiusAssistedFs`]).
    #[must_use]
    pub const fn new(base: ConstantRadiusAssistedFs, tower_angle: f64) -> Self {
        Self { base, tower_angle }
    }

    /// `LoadInitialValues`: with `do_surf2_calcs`, the UV guess on the other rail's
    /// surface (from the other edge use's curve, or by dropping the point onto the
    /// other base surface), both guesses solved onto the cross-section plane and
    /// moved apart by the tower geometry, the second surface's intervals and
    /// periodicities appended, and the guesses stored. Without it nothing changes and
    /// the result is `None`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when a point solve does not give exactly one solution or the plane
    /// solve finds nothing; [`SolidError::InvalidInput`] for out-of-range indices or
    /// a missing surface; those of the evaluations; [`SolidError::Unported`] (module
    /// notes).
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
        const OP: &str = OP_EIFFEL_INIT;
        if !do_surf2_calcs {
            // Don't really need to do anything because both surfaces have already
            // been loaded.
            return Ok(None);
        }
        let s = initial_setup(
            &self.base,
            k,
            brep,
            rail_index,
            surface1,
            surface1_index,
            intervals,
            guess_t,
            OP,
        )?;
        let (mut uv1, mut uv2) = (s.uv1, s.uv2);

        let rad_diff = self.base.radius(0)? - self.base.radius(1)?;
        // Will first solve for the regular tangent case on the cross-section plane
        let scale_factor = 1.2;
        let mut tsect = TsectPnt::new();
        // (GuessPointOnPlaneSolve runs on *this: its evaluations extend the solver's
        // own offsets)
        let found = if rail_index == 0 {
            self.base.guess_point_on_plane_solve(
                k,
                s.plane_orig,
                s.plane_normal,
                &s.domain1,
                &s.domain2,
                uv1,
                uv2,
                &mut tsect,
            )?
        } else {
            self.base.guess_point_on_plane_solve(
                k,
                s.plane_orig,
                s.plane_normal,
                &s.domain2,
                &s.domain1,
                uv2,
                uv1,
                &mut tsect,
            )?
        };
        if !found {
            return Err(SolidError::blend_solver(
                OP,
                SolverFailure::CrossSectionNotFound,
            ));
        }
        let fs = &self.base;
        let base1 = surface1.base_surface();
        let base2 = fs.surface(s.surface2_rail)?.base_surface();
        if rail_index == 0 {
            uv1 = tsect.uv_pos(SrfIndex::First);
            uv2 = tsect.uv_pos(SrfIndex::Second);
            // Then we want to move sUV1 along sNormal2 for a (3D-)distance
            // of (R1-R2)*sin(m_dTowerAngle) as our final guess sUV1
            // Similarily, move sUV2 along -sNormal1 for a distance of
            // (R1-R2)*cos(m_dTowerAngle) as our final guess sUV2
            let len1 = fs.orientation(1)? * scale_factor * rad_diff * det::sin(self.tower_angle);
            let v1 = len1 * s.normal2;
            let delta1 = drop_vector(k, base1, uv1, v1, OP)?;
            uv1 += delta1;
            let len2 = -fs.orientation(0)? * rad_diff * det::cos(self.tower_angle);
            let v2 = len2 * s.normal1;
            let delta2 = drop_vector(k, base2, uv2, v2, OP)?;
            uv2 += delta2;
        } else {
            uv1 = tsect.uv_pos(SrfIndex::Second);
            uv2 = tsect.uv_pos(SrfIndex::First);
            // Then we want to move sUV2 along sNormal1 for a (3D-)distance
            // of (R1-R2)*sin(m_dTowerAngle) as our final guess sUV2
            // Similarily, move sUV2 along -sNormal1 for a distance of
            // (R1-R2)*cos(m_dTowerAngle) as our final guess sUV2
            let len2 = fs.orientation(1)? * scale_factor * rad_diff * det::sin(self.tower_angle);
            let v2 = len2 * s.normal1;
            let delta2 = drop_vector(k, base2, uv2, v2, OP)?;
            uv2 += delta2;
            let len1 = -fs.orientation(0)? * rad_diff * det::cos(self.tower_angle);
            let v1 = len1 * s.normal2;
            let delta1 = drop_vector(k, base1, uv1, v1, OP)?;
            uv1 += delta1;
        }

        store_initial_values(
            surface1_index,
            s.surface2_rail,
            &s.domain2,
            uv1,
            uv2,
            intervals,
            periodicities,
            guess_t,
            OP,
        )
        .map(Some)
    }

    /// `LoadJacobian`: the three equations of the tower cross section at the current
    /// solution `crX = [u1 v1 u2 v2]` (`F`, `G` the offset surface points, `nF`, `nG`
    /// the base surface normals, `diffR` the radius difference): `(F-G).(F-G) -
    /// diffR^2`, `(nF x nG).(F-G)` and `nF/|nF| . (F-G)/|F-G| - cos(tower angle)`,
    /// written to `f[num_equations..]` and, when given, their partial derivatives to
    /// the Jacobian rows; `num_equations` advances by 3 and `num_parameters` by the
    /// UV points not shared with `load`'s surfaces. Leaves both offset surfaces at
    /// their fillet offsets. Returns whether all three values are below the scaled
    /// conversion tolerance.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a zero first derivative or base surface normal;
    /// [`SolidError::InvalidInput`] for out-of-range indices or a missing surface;
    /// those of the evaluations and [`Vec3::unitize`]; [`SolidError::Unported`]
    /// (module notes).
    #[allow(clippy::too_many_lines)]
    pub fn load_jacobian(
        &mut self,
        k: &Kernel,
        num_equations: &mut usize,
        num_parameters: &mut usize,
        load: &mut JacobianLoad<'_>,
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        const OP: &str = OP_EIFFEL_JAC;
        let fs = &mut self.base;
        let x = load.x;

        // Always need to reset offset surface offset distance prior to solving
        fs.reset_offset(0)?;
        fs.reset_offset(1)?;

        // get lSurf1Off index into crX array for lSurf1 parameters
        let base0 = fs.surface(0)?.base_id;
        let surf1_off = surface_offset(num_parameters, load, 0, base0, OP)?;

        // get BaseSurface1 F point values for given crX values
        let uv = Point2::new(
            x_at(x, surf1_off, OP)?,
            x_at(x, checked_add(surf1_off, 1, OP)?, OP)?,
        );
        fs.surface_mut(0)?.set_offset_distance(0.0);
        let [_, duf, dvf, duvf, duuf, dvvf] = offset_evaluate_2nd(k, fs.surface_mut(0)?, uv)?;

        // get lSurf2Off index into crX array for lSurf2 parameters
        let base1 = fs.surface(1)?.base_id;
        let surf2_off = surface_offset(num_parameters, load, 1, base1, OP)?;

        // get BaseSurface2 G point values for given crX values
        let uv2 = Point2::new(
            x_at(x, surf2_off, OP)?,
            x_at(x, checked_add(surf2_off, 1, OP)?, OP)?,
        );
        fs.surface_mut(1)?.set_offset_distance(0.0);
        let [_, dug, dvg, duvg, duug, dvvg] = offset_evaluate_2nd(k, fs.surface_mut(1)?, uv2)?;

        // check surface tangent magnitudes
        let duf_len_sq = duf.length_squared();
        let dvf_len_sq = dvf.length_squared();

        let dug_len_sq = dug.length_squared();
        let dvg_len_sq = dvg.length_squared();

        // failure: zero length tangent
        if duf_len_sq < EFF_ZERO_SQ
            || dvf_len_sq < EFF_ZERO_SQ
            || dug_len_sq < EFF_ZERO_SQ
            || dvg_len_sq < EFF_ZERO_SQ
        {
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::BaseDerivativeZero,
            ));
        }

        // get baseSurface SurfaceNormals at current solution points
        let nf = duf.cross(dvf); // Normal on base surface #1
        let ng = dug.cross(dvg); // Normal on base surface #2

        // failure: zero length SurfaceNormal
        if nf.length_squared() < EFF_ZERO_SQ || ng.length_squared() < EFF_ZERO_SQ {
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::BaseNormalZero { side: None },
            ));
        }

        // get derivatives of SurfaceNormals
        let nfdu = duf.derivative_of_cross_product(dvf, duuf, duvf);
        let nfdv = duf.derivative_of_cross_product(dvf, duvf, dvvf);
        let ngdu = dug.derivative_of_cross_product(dvg, duug, duvg);
        let ngdv = dug.derivative_of_cross_product(dvg, duvg, dvvg);

        // get fillet-curve tangent direction and its derivatives
        // from base surface surface normal values
        let n3 = nf.cross(ng);
        let n3duf = nfdu.cross(ng);
        let n3dvf = nfdv.cross(ng);
        let n3dug = nf.cross(ngdu);
        let n3dvg = nf.cross(ngdv);

        // normalize SurfaceNormal derivatives
        let orient0 = fs.orientation(0)?;
        let unit_nfdu = orient0 * nf.unitized_derivative(nfdu);
        let unit_nfdv = orient0 * nf.unitized_derivative(nfdv);
        let unit_nf = (orient0 * nf).unitize()?;

        // evaluate offsetSurface F and G point positions
        let d0 = fs.radius(0)? * orient0;
        fs.surface_mut(0)?.set_offset_distance(d0);
        let (pf, duf, dvf) = offset_evaluate_1st(k, fs.surface_mut(0)?, uv)?;
        let d1 = fs.radius(1)? * fs.orientation(1)?;
        fs.surface_mut(1)?.set_offset_distance(d1);
        let (pg, dug, dvg) = offset_evaluate_1st(k, fs.surface_mut(1)?, uv2)?;

        // set sV = distance between offsetSurface points
        let v = pf - pg;
        let unit_vduf = v.unitized_derivative(duf);
        let unit_vdvf = v.unitized_derivative(dvf);
        let unit_vdug = v.unitized_derivative(-dug);
        let unit_vdvg = v.unitized_derivative(-dvg);
        let unit_v = v.unitize()?;

        let diff_r = fs.radius(0)? - fs.radius(1)?;

        if let Some(j) = jacobian {
            let i = *num_equations;
            let c1 = checked_add(surf1_off, 1, OP)?;
            let c2 = checked_add(surf2_off, 1, OP)?;
            set_j(j, i, surf1_off, 2.0 * v.dot(duf), OP)?;
            set_j(j, i, c1, 2.0 * v.dot(dvf), OP)?;
            set_j(j, i, surf2_off, -2.0 * v.dot(dug), OP)?;
            set_j(j, i, c2, -2.0 * v.dot(dvg), OP)?;

            let i = checked_add(i, 1, OP)?; // Move to next equation;
            set_j(j, i, surf1_off, n3duf.dot(v) + n3.dot(duf), OP)?;
            set_j(j, i, c1, n3dvf.dot(v) + n3.dot(dvf), OP)?;
            set_j(j, i, surf2_off, n3dug.dot(v) - n3.dot(dug), OP)?;
            set_j(j, i, c2, n3dvg.dot(v) - n3.dot(dvg), OP)?;

            let i = checked_add(i, 1, OP)?;
            set_j(
                j,
                i,
                surf1_off,
                unit_nfdu.dot(unit_v) + unit_nf.dot(unit_vduf),
                OP,
            )?;
            set_j(j, i, c1, unit_nfdv.dot(unit_v) + unit_nf.dot(unit_vdvf), OP)?;
            set_j(j, i, surf2_off, unit_nf.dot(unit_vdug), OP)?;
            set_j(j, i, c2, unit_nf.dot(unit_vdvg), OP)?;
        }

        // Compute function values
        let initial = *num_equations;
        set_f(f, *num_equations, v.dot(v) - diff_r * diff_r, OP)?;
        *num_equations += 1;
        set_f(f, *num_equations, n3.dot(v), OP)?;
        *num_equations += 1;
        set_f(
            f,
            *num_equations,
            unit_nf.dot(unit_v) - det::cos(self.tower_angle),
            OP,
        )?;
        *num_equations += 1;

        // See if we have converged
        let scaled_tol = self.base.solver.conversion_tol * (1.0 + pf.max_dimension());
        Ok(get_f(f, initial, OP)?.abs() < scaled_tol
            && get_f(f, initial + 1, OP)?.abs() < scaled_tol
            && get_f(f, initial + 2, OP)?.abs() < scaled_tol)
    }
}

// ---- SmSecantConstantRadiusFS ---------------------------------------------------------

/// The secant constant-radius fillet solver (`SmSecantConstantRadiusFS`): the rolling
/// ball touches one surface tangentially and cuts the input edge use's surface at
/// `secant_angle`.
#[derive(Debug, Clone)]
pub struct SecantConstantRadiusFs {
    /// The `SmConstantRadiusAssistedFS` base (both radii are `dFilletRadius`).
    pub base: ConstantRadiusAssistedFs,
    /// `m_dSecantAngle`: secant angle for surface 2, in radians.
    pub secant_angle: f64,
}

impl SecantConstantRadiusFs {
    /// `SmSecantConstantRadiusFS(..., dFilletRadius, dSecantAngle, pEdgeuse)` over its
    /// already built base (see [`ConstantRadiusAssistedFs`]).
    #[must_use]
    pub const fn new(base: ConstantRadiusAssistedFs, secant_angle: f64) -> Self {
        Self { base, secant_angle }
    }

    /// `LoadInitialValues`: as [`EiffelTowerFs::load_initial_values`], but after the
    /// plane solve the guess on the secant surface moves by twice the drop of
    /// `-R sin(secant angle)` times the other surface's normal.
    ///
    /// # Errors
    ///
    /// As [`EiffelTowerFs::load_initial_values`].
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
        const OP: &str = OP_SECANT_INIT;
        if !do_surf2_calcs {
            // Don't really need to do anything because both surfaces have already
            // been loaded.
            return Ok(None);
        }
        let s = initial_setup(
            &self.base,
            k,
            brep,
            rail_index,
            surface1,
            surface1_index,
            intervals,
            guess_t,
            OP,
        )?;
        let (mut uv1, mut uv2) = (s.uv1, s.uv2);

        // Will first solve for the regular tangent case on the cross-section plane
        let mut tsect = TsectPnt::new();
        // (GuessPointOnPlaneSolve runs on *this: its evaluations extend the solver's
        // own offsets)
        let found = if rail_index == 0 {
            self.base.guess_point_on_plane_solve(
                k,
                s.plane_orig,
                s.plane_normal,
                &s.domain1,
                &s.domain2,
                uv1,
                uv2,
                &mut tsect,
            )?
        } else {
            self.base.guess_point_on_plane_solve(
                k,
                s.plane_orig,
                s.plane_normal,
                &s.domain2,
                &s.domain1,
                uv2,
                uv1,
                &mut tsect,
            )?
        };
        if !found {
            return Err(SolidError::blend_solver(
                OP,
                SolverFailure::CrossSectionNotFound,
            ));
        }
        let fs = &self.base;
        let base1 = surface1.base_surface();
        let base2 = fs.surface(s.surface2_rail)?.base_surface();
        if rail_index == 0 {
            uv1 = tsect.uv_pos(SrfIndex::First);
            uv2 = tsect.uv_pos(SrfIndex::Second);
            // Now we have a point corresponding to sUV2 where the ball touches
            // surface2 tangentially. Then we want to move sUV2 along -sNormal1 for
            // a (3-d)distance of 2*Radius*sin(theta) as our final guess point
            let len = -fs.orientation(1)? * fs.radius(1)? * det::sin(self.secant_angle);
            let v = len * s.normal1;
            let delta = drop_vector(k, base2, uv2, v, OP)?;
            uv2 += delta * 2.0;
        } else {
            uv1 = tsect.uv_pos(SrfIndex::Second);
            uv2 = tsect.uv_pos(SrfIndex::First);
            // Now we have a point corresponding to sUV1 where the ball touches
            // surface1 tangentially. Then we want to move sUV1 along -sNormal2 for
            // a (3-d)distance of 2*Radius*sin(theta) as our final guess point
            let len = -fs.orientation(0)? * fs.radius(0)? * det::sin(self.secant_angle);
            let v = len * s.normal2;
            let delta = drop_vector(k, base1, uv1, v, OP)?;
            uv1 += delta * 2.0;
        }

        store_initial_values(
            surface1_index,
            s.surface2_rail,
            &s.domain2,
            uv1,
            uv2,
            intervals,
            periodicities,
            guess_t,
            OP,
        )
        .map(Some)
    }

    /// `LoadJacobian`: the three equations of the secant ball at the current solution
    /// `crX = [u1 v1 u2 v2]` (`V2 = F - G2` from the first offset surface to the second
    /// base surface, `N2` its unit normal, `N3 = N1 x N2`): `V2.V2 - R1 R2`, `V2.N2 -
    /// R2 cos(secant angle)` and `V2.N3`, written to `f[num_equations..]` and, when
    /// given, their partial derivatives to the Jacobian rows; `num_equations` advances
    /// by 3 and `num_parameters` as in [`EiffelTowerFs::load_jacobian`]. Leaves both
    /// offset surfaces at their fillet offsets. Returns whether every coordinate of
    /// `V2` is below the scaled conversion tolerance.
    ///
    /// # Errors
    ///
    /// As [`EiffelTowerFs::load_jacobian`].
    #[allow(clippy::too_many_lines)]
    pub fn load_jacobian(
        &mut self,
        k: &Kernel,
        num_equations: &mut usize,
        num_parameters: &mut usize,
        load: &mut JacobianLoad<'_>,
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        const OP: &str = OP_SECANT_JAC;
        let fs = &mut self.base;
        let x = load.x;

        // Always need to reset offsetSurface offset distances prior to solving
        fs.reset_offset(0)?;
        fs.reset_offset(1)?;

        // get lSurf1Off index into crX array for lSurf1 parameters
        let base0 = fs.surface(0)?.base_id;
        let surf1_off = surface_offset(num_parameters, load, 0, base0, OP)?;

        // get baseSurface1 F2 point values for given crX values
        let uv = Point2::new(
            x_at(x, surf1_off, OP)?,
            x_at(x, checked_add(surf1_off, 1, OP)?, OP)?,
        );
        fs.surface_mut(0)?.set_offset_distance(0.0);
        let (_, duf2, dvf2) = offset_evaluate_1st(k, fs.surface_mut(0)?, uv)?;

        // get baseSurface1 surface normal and check its size
        let n = duf2.cross(dvf2);
        if n.length_squared() < EFF_ZERO_SQ {
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::BaseNormalZero { side: Some(0) },
            ));
        }
        let orient0 = fs.orientation(0)?;
        let n = n.unitize()? * orient0;

        // get offsetSurface1 F point values for given crX
        let d0 = fs.radius(0)? * orient0;
        fs.surface_mut(0)?.set_offset_distance(d0);
        let (pf, duf, dvf) = offset_evaluate_1st(k, fs.surface_mut(0)?, uv)?;

        // get lSurf2Off index into crX array for lSurf2 parameters
        let base1 = fs.surface(1)?.base_id;
        let surf2_off = surface_offset(num_parameters, load, 1, base1, OP)?;

        // get baseSurface2 G2 point values for given crX values
        let uv2 = Point2::new(
            x_at(x, surf2_off, OP)?,
            x_at(x, checked_add(surf2_off, 1, OP)?, OP)?,
        );
        fs.surface_mut(1)?.set_offset_distance(0.0);
        let (pg2, dug2, dvg2) = offset_evaluate_1st(k, fs.surface_mut(1)?, uv2)?;

        // get baseSurface surface normal value
        let n2 = dug2.cross(dvg2);
        if n2.length_squared() < EFF_ZERO_SQ {
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::BaseNormalZero { side: Some(1) },
            ));
        }
        let orient1 = fs.orientation(1)?;
        let n2 = n2.unitize()? * orient1;

        // restore offsetSurface2 offset distance
        let d1 = fs.radius(1)? * orient1;
        fs.surface_mut(1)?.set_offset_distance(d1);

        // check surface tangent magnitudes
        let duf_len_sq = duf.length_squared();
        let dvf_len_sq = dvf.length_squared();

        let dug2_len_sq = dug2.length_squared();
        let dvg2_len_sq = dvg2.length_squared();

        // failure: zero length tangents
        if duf_len_sq < EFF_ZERO_SQ
            || dvf_len_sq < EFF_ZERO_SQ
            || dug2_len_sq < EFF_ZERO_SQ
            || dvg2_len_sq < EFF_ZERO_SQ
        {
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::BaseDerivativeZero,
            ));
        }

        // set sDiff = distance between OffsetSurface1 and baseSurface2
        let diff = pf - pg2;

        // set sN3 = crossProduct(BaseSurface1Normal, BaseSurface2Normal)
        let n3 = n.cross(n2);

        if let Some(j) = jacobian {
            let i = *num_equations;
            let c1 = checked_add(surf1_off, 1, OP)?;
            let c2 = checked_add(surf2_off, 1, OP)?;
            set_j(j, i, surf1_off, 2.0 * diff.dot(duf), OP)?;
            set_j(j, i, c1, 2.0 * diff.dot(dvf), OP)?;
            set_j(j, i, surf2_off, -2.0 * diff.dot(dug2), OP)?;
            set_j(j, i, c2, -2.0 * diff.dot(dvg2), OP)?;

            let i = checked_add(i, 1, OP)?; // Move to next equation;
            set_j(j, i, surf1_off, duf.dot(n2), OP)?;
            set_j(j, i, c1, dvf.dot(n2), OP)?;
            set_j(j, i, surf2_off, -dug2.dot(n2), OP)?;
            set_j(j, i, c2, -dvg2.dot(n2), OP)?;

            let i = checked_add(i, 1, OP)?;
            set_j(j, i, surf1_off, duf.dot(n3), OP)?;
            set_j(j, i, c1, dvf.dot(n3), OP)?;
            set_j(j, i, surf2_off, -dug2.dot(n3), OP)?;
            set_j(j, i, c2, -dvg2.dot(n3), OP)?;
        }

        // Compute function values
        let r0 = fs.radius(0)?;
        let r1 = fs.radius(1)?;
        set_f(f, *num_equations, diff.dot(diff) - r0 * r1, OP)?;
        *num_equations += 1;
        set_f(
            f,
            *num_equations,
            diff.dot(n2) - r1 * det::cos(self.secant_angle),
            OP,
        )?;
        *num_equations += 1;
        set_f(f, *num_equations, diff.dot(n3), OP)?;
        *num_equations += 1;

        // See if we have converged
        let scaled_tol = self.base.solver.conversion_tol * (1.0 + pf.max_dimension());
        Ok(diff.x.abs() < scaled_tol && diff.y.abs() < scaled_tol && diff.z.abs() < scaled_tol)
    }
}

// ---- virtual dispatch -----------------------------------------------------------------

macro_rules! fillet_solver_ops {
    ($t:ty) => {
        impl FilletSolverOps for $t {
            fn as_solver_ops(&mut self) -> &mut dyn FilletSolverOps {
                self
            }

            fn solver(&self) -> &FilletSolver {
                &self.base.solver
            }

            fn solver_mut(&mut self) -> &mut FilletSolver {
                &mut self.base.solver
            }

            /// `SmConstantRadiusFS::GetJacobianSize` (inherited).
            fn jacobian_size(&self) -> Result<usize> {
                Ok(ConstantRadiusAssistedFs::jacobian_size(&self.base))
            }

            /// `SmConstantRadiusFS::SetupOffsetValues` (inherited).
            fn setup_offset_values(
                &mut self,
                tsect: &TsectPnt,
                offset_dist: Option<&mut f64>,
            ) -> Result<()> {
                constant_radius_setup_offset_values(&mut self.base, tsect, offset_dist)
            }

            /// `SmConstantRadiusFS::OffsetRadiiCanChange` (inherited).
            fn offset_radii_can_change(&self) -> Result<bool> {
                Ok(ConstantRadiusAssistedFs::offset_radii_can_change(
                    &self.base,
                ))
            }

            /// `SmConstantRadiusAssistedFS::GetType` (inherited, `SM_COMMON`).
            fn type_code(&self) -> Result<i64> {
                Ok(CONSTANT_RADIUS_ASSISTED_FS_TYPE)
            }

            /// `SmConstantRadiusAssistedFS::IsKindOf` (inherited).
            fn is_kind_of(&self, t: i64) -> Result<bool> {
                Ok(
                    crate::blend::fillet_standard_solver::p2::constant_radius_assisted_is_kind_of(
                        t,
                    ),
                )
            }

            /// `SmConstantRadiusAssistedFS::GetSolverType` (inherited):
            /// `SM_FS_CONST_RADIUS_ASSISTED` (`SmFilletStandardSolver.h:112`).
            fn solver_type(&self) -> Result<FilletSolverType> {
                Ok(FilletSolverType::ConstRadiusAssisted)
            }

            fn load_jacobian(
                &mut self,
                k: &Kernel,
                num_equations: &mut usize,
                num_parameters: &mut usize,
                load: &mut JacobianLoad<'_>,
                f: &mut [f64],
                jacobian: Option<&mut Matrix>,
            ) -> Result<bool> {
                <$t>::load_jacobian(self, k, num_equations, num_parameters, load, f, jacobian)
            }

            fn load_initial_values(
                &mut self,
                k: &Kernel,
                mut brep: Option<&mut Brep>,
                do_surf2_calcs: bool,
                rail_index: usize,
                surface1: &mut OffsetSurface,
                surface1_index: usize,
                intervals: &mut ExtentNd,
                periodicities: &mut Vec<bool>,
                guess_t: &mut Vec<f64>,
            ) -> Result<Option<InitialValues>> {
                <$t>::load_initial_values(
                    self,
                    k,
                    brep.as_deref_mut(),
                    do_surf2_calcs,
                    rail_index,
                    surface1,
                    surface1_index,
                    intervals,
                    periodicities,
                    guess_t,
                )
            }

            /// `SmConstantRadiusAssistedFS::PointOnPlaneSolve` (inherited, unit
            /// `blend.fillet_standard_solver_p2`): the override `StepSolve` and the
            /// other callers of the virtual dispatch to.
            fn point_on_plane_solve(
                &mut self,
                k: &Kernel,
                mut brep: Option<&mut Brep>,
                plane_origin: Point3,
                plane_normal: Vec3,
                uv_domain1: &Extent2d,
                uv_domain2: &Extent2d,
                uv1: Point2,
                uv2: Point2,
                point: &mut TsectPnt,
            ) -> Result<bool> {
                crate::blend::fillet_standard_solver::p2::point_on_plane_solve(
                    self,
                    k,
                    brep.as_deref_mut(),
                    plane_origin,
                    plane_normal,
                    uv_domain1,
                    uv_domain2,
                    uv1,
                    uv2,
                    point,
                )
            }
        }
    };
}

fillet_solver_ops!(EiffelTowerFs);
fillet_solver_ops!(SecantConstantRadiusFs);

/// The `SmFilletSolver` interface `SmFilletIntersector` uses
/// ([`crate::blend::fillet_intersector::FilletSolverOps`]) for a solver derived from
/// `SmConstantRadiusAssistedFS`: everything is inherited (the base's implementation),
/// except that `ComputeSurfaceValues` and `PointOnPlaneSolve` dispatch their virtual
/// calls (`SetupOffsetValues`; `GetJacobianSize`, `LoadInitialValues`, `LoadJacobian`)
/// on the derived class.
macro_rules! fillet_intersector_ops {
    ($t:ty) => {
        impl crate::blend::fillet_intersector::FilletSolverOps for $t {
            type FilletGeom = crate::blend::fillet_geom::p1::FilletGeomId;

            /// `SmFilletSolver::ComputePointValues` (non-virtual, unit
            /// `blend.fillet_solver_p4`) on this class's virtuals.
            fn compute_point_values(
                &mut self,
                k: &Kernel,
                uv_values: [Point2; 2],
                uv_domain1: &Extent2d,
                uv_domain2: &Extent2d,
                curve_trace_direction: f64,
                point: &mut TsectPnt,
                previous: Option<&TsectPnt>,
            ) -> Result<()> {
                FilletSolver::compute_point_values(
                    self,
                    k,
                    uv_values,
                    uv_domain1,
                    uv_domain2,
                    curve_trace_direction,
                    point,
                    previous,
                )
            }

            fn compute_surface_values(
                &mut self,
                k: &Kernel,
                uv_values: [Point2; 2],
                point: &mut TsectPnt,
            ) -> Result<()> {
                FilletSolver::compute_surface_values(k, self, uv_values, point)
            }

            fn compute_uv_vectors(&mut self, k: &Kernel, point: &mut TsectPnt) -> Result<()> {
                IntersectorOps::compute_uv_vectors(&mut self.base, k, point)
            }

            /// `SmConstantRadiusAssistedFS::PointOnPlaneSolve` (inherited, unit
            /// `blend.fillet_standard_solver_p2`) on this class.
            fn point_on_plane_solve(
                &mut self,
                k: &Kernel,
                plane_origin: Point3,
                plane_normal: Vec3,
                uv_domain1: &Extent2d,
                uv_domain2: &Extent2d,
                uv1: Point2,
                uv2: Point2,
                point: &mut TsectPnt,
            ) -> Result<bool> {
                crate::blend::fillet_standard_solver::p2::point_on_plane_solve(
                    self,
                    k,
                    None,
                    plane_origin,
                    plane_normal,
                    uv_domain1,
                    uv_domain2,
                    uv1,
                    uv2,
                    point,
                )
            }

            /// `SmFilletSolver::StepSolve` (non-virtual, unit `blend.fillet_solver_p3`):
            /// it dispatches on this class's virtuals, so the derived solver is passed.
            fn step_solve(
                &mut self,
                k: &Kernel,
                point: &TsectPnt,
                step_size: &mut f64,
                uv_domain1: &Extent2d,
                uv_domain2: &Extent2d,
                flags: &mut crate::blend::fillet_intersector::StepSolve,
                next: &mut TsectPnt,
            ) -> Result<()> {
                let mut out = crate::blend::fillet_solver::p3::StepSolveOutcome::default();
                let r = FilletSolver::step_solve(
                    self, k, None, point, step_size, uv_domain1, uv_domain2, next, &mut out,
                );
                flags.found_answer = out.found_good_point;
                flags.clipped = out.clipped;
                flags.boundary_hit = out.boundary_hit;
                r
            }

            fn set_surfaces_to_zero_offset(&mut self) -> Result<()> {
                IntersectorOps::set_surfaces_to_zero_offset(&mut self.base)
            }

            fn reload_surface_offsets(&mut self) -> Result<()> {
                IntersectorOps::reload_surface_offsets(&mut self.base)
            }

            fn offset_radii_can_change(&self) -> Result<bool> {
                IntersectorOps::offset_radii_can_change(&self.base)
            }

            fn rail_surface_evaluate_1st_derivatives(
                &mut self,
                k: &Kernel,
                rail: usize,
                uv: Point2,
            ) -> Result<(Point3, Vec3, Vec3)> {
                IntersectorOps::rail_surface_evaluate_1st_derivatives(&mut self.base, k, rail, uv)
            }

            fn set_status(
                &mut self,
                status: crate::blend::fillet_intersector::FilStatus,
            ) -> Result<()> {
                IntersectorOps::set_status(&mut self.base, status)
            }

            fn last_fillet_geom(&self) -> Result<Self::FilletGeom> {
                IntersectorOps::last_fillet_geom(&self.base)
            }

            fn self_intersection_handler(
                &self,
            ) -> Result<Option<crate::blend::fillet_intersector::HandlingAlgorithmType>> {
                IntersectorOps::self_intersection_handler(&self.base)
            }

            fn smooth_out_intersection(
                &mut self,
                k: &Kernel,
                pseudo: &mut FilletBrep,
                geom: &Self::FilletGeom,
                curves_3d: &mut Vec<BSplineCurve>,
                uv_curves1: &mut Vec<BSplineCurve>,
                uv_curves2: &mut Vec<BSplineCurve>,
            ) -> Result<()> {
                IntersectorOps::smooth_out_intersection(
                    &mut self.base,
                    k,
                    pseudo,
                    geom,
                    curves_3d,
                    uv_curves1,
                    uv_curves2,
                )
            }

            fn has_surface_generator(&self) -> Result<bool> {
                IntersectorOps::has_surface_generator(&self.base)
            }

            fn create_fillet_surface(
                &mut self,
                k: &Kernel,
                center_line: &mut BSplineCurve,
                curve1: &mut BSplineCurve,
                curve2: &mut BSplineCurve,
                points: &[TsectPnt],
                uv1: &mut BSplineCurve,
                uv2: &mut BSplineCurve,
            ) -> Result<(
                Option<Surface>,
                Option<crate::blend::law_corners::LawCornerPieces>,
            )> {
                IntersectorOps::create_fillet_surface(
                    &mut self.base,
                    k,
                    center_line,
                    curve1,
                    curve2,
                    points,
                    uv1,
                    uv2,
                )
            }

            fn keep_law_corner_pieces(
                &mut self,
                pieces: crate::blend::law_corners::LawCornerPieces,
            ) -> Result<()> {
                IntersectorOps::keep_law_corner_pieces(&mut self.base, pieces)
            }

            fn skins_varying_balls(&self) -> Result<bool> {
                IntersectorOps::skins_varying_balls(&self.base)
            }

            fn set_fillet_surface(
                &mut self,
                pseudo: &mut crate::blend::fillet_geom::p1::FilletBrep,
                geom: &Self::FilletGeom,
                surface: Option<Surface>,
            ) -> Result<()> {
                IntersectorOps::set_fillet_surface(&mut self.base, pseudo, geom, surface)
            }

            fn set_center_line_curve(
                &mut self,
                pseudo: &mut crate::blend::fillet_geom::p1::FilletBrep,
                geom: &Self::FilletGeom,
                center_line: BSplineCurve,
            ) -> Result<()> {
                IntersectorOps::set_center_line_curve(&mut self.base, pseudo, geom, center_line)
            }

            fn set_rail_curve(
                &mut self,
                pseudo: &mut crate::blend::fillet_geom::p1::FilletBrep,
                geom: &Self::FilletGeom,
                rail: usize,
                curve: BSplineCurve,
            ) -> Result<()> {
                IntersectorOps::set_rail_curve(&mut self.base, pseudo, geom, rail, curve)
            }

            fn set_rail_mate_uv_curve(
                &mut self,
                pseudo: &mut crate::blend::fillet_geom::p1::FilletBrep,
                geom: &Self::FilletGeom,
                rail: usize,
                uv_curve: BSplineCurve,
            ) -> Result<()> {
                IntersectorOps::set_rail_mate_uv_curve(&mut self.base, pseudo, geom, rail, uv_curve)
            }
        }
    };
}

fillet_intersector_ops!(EiffelTowerFs);
fillet_intersector_ops!(SecantConstantRadiusFs);

/// `SmConstantRadiusFS::SetupOffsetValues` with the optional `pOffsetDist` out-param
/// (`blend.fillet_standard_solver_p1`'s
/// [`ConstantRadiusAssistedFs::setup_offset_values`] returns it).
fn constant_radius_setup_offset_values(
    fs: &mut ConstantRadiusAssistedFs,
    tsect: &TsectPnt,
    offset_dist: Option<&mut f64>,
) -> Result<()> {
    let d = ConstantRadiusAssistedFs::setup_offset_values(fs, tsect)?;
    if let Some(out) = offset_dist {
        *out = d;
    }
    Ok(())
}

/// The virtuals of `SmConstantRadiusAssistedFS` itself (the class `blend.fillet_intersector`
/// runs `SmFilletSolver::ComputeSurfaceValues` on): the `SmConstantRadiusFS` overrides
/// are `blend.fillet_standard_solver_p1`'s, `IsKindOf` and `LoadInitialValues`
/// `_p2`'s, so none falls through to the base.
impl FilletSolverOps for ConstantRadiusAssistedFs {
    fn as_solver_ops(&mut self) -> &mut dyn FilletSolverOps {
        self
    }

    fn uses_constant_offset_equations(&self) -> bool {
        true
    }

    fn solver(&self) -> &FilletSolver {
        &self.solver
    }

    /// `GetFilletRadius(0)`, `(1)`.
    fn constant_radii(&self) -> Option<[f64; 2]> {
        Some(self.fillet_radii)
    }

    fn solver_mut(&mut self) -> &mut FilletSolver {
        &mut self.solver
    }

    fn rail_edgeuse_intersect_on_geometry(
        &mut self,
        k: &Kernel,
        geometry: &mut crate::blend::fillet_geom::p1::FilletGeom,
        target: &mut Brep,
        rail_index: usize,
        edgeuse: EdgeuseId,
        guess: f64,
        tsect: &mut TsectPnt,
    ) -> Result<Option<f64>> {
        crate::blend::fillet_solver::surfaces::rail_edgeuse_intersect(
            self, k, geometry, target, rail_index, edgeuse, guess, tsect,
        )
    }

    /// `SmConstantRadiusFS::GetJacobianSize`.
    fn jacobian_size(&self) -> Result<usize> {
        Ok(ConstantRadiusAssistedFs::jacobian_size(self))
    }

    /// `SmConstantRadiusFS::SetupOffsetValues`.
    fn setup_offset_values(
        &mut self,
        tsect: &TsectPnt,
        offset_dist: Option<&mut f64>,
    ) -> Result<()> {
        constant_radius_setup_offset_values(self, tsect, offset_dist)
    }

    /// `SmConstantRadiusFS::OffsetRadiiCanChange`.
    fn offset_radii_can_change(&self) -> Result<bool> {
        Ok(ConstantRadiusAssistedFs::offset_radii_can_change(self))
    }

    /// `SmConstantRadiusAssistedFS::GetType` (`SM_COMMON`); `SmConstantRadiusFS`'s for a
    /// [`plain`](Self::plain) solver.
    fn type_code(&self) -> Result<i64> {
        if self.plain {
            return Ok(crate::blend::fillet_standard_solver::p1::CONSTANT_RADIUS_FS_TYPE);
        }
        Ok(CONSTANT_RADIUS_ASSISTED_FS_TYPE)
    }

    /// `SmConstantRadiusAssistedFS::GetSolverType`: `SM_FS_CONST_RADIUS_ASSISTED`
    /// (`SmFilletStandardSolver.h:112`; `StepSolve` branches on it). The fillet
    /// intersector's shim builds a real `SmConstantRadiusAssistedFS`; a harness that
    /// models a plain `SmConstantRadiusFS` with this type overrides it (as
    /// `blend.fillet_solver_p4`'s `ShimSolver` does). It returned `SM_FS_CONST_RADIUS`
    /// until `blend.fillet_solver_p4` wired `ComputePointValues`, which made the
    /// intersector's `ComputeNextPoint` cases reach `StepSolve` and showed the gap.
    /// A [`plain`](Self::plain) solver is `SmConstantRadiusFS`: `SM_FS_CONST_RADIUS`.
    fn solver_type(&self) -> Result<FilletSolverType> {
        if self.plain {
            return Ok(FilletSolverType::ConstRadius);
        }
        Ok(FilletSolverType::ConstRadiusAssisted)
    }

    /// `SmConstantRadiusAssistedFS::IsKindOf` (unit `blend.fillet_standard_solver_p2`);
    /// `SmConstantRadiusFS::IsKindOf` for a [`plain`](Self::plain) solver.
    fn is_kind_of(&self, t: i64) -> Result<bool> {
        if self.plain {
            return Ok(crate::blend::fillet_standard_solver::p1::constant_radius_is_kind_of(t));
        }
        Ok(crate::blend::fillet_standard_solver::p2::constant_radius_assisted_is_kind_of(t))
    }

    /// `SmConstantRadiusFS::LoadJacobian` ([`ConstantRadiusAssistedFs::load_jacobian`]);
    /// the in/out `rlSurf1Offset`, `rlSurf2Offset` are written back into `load`.
    fn load_jacobian(
        &mut self,
        k: &Kernel,
        num_equations: &mut usize,
        num_parameters: &mut usize,
        load: &mut JacobianLoad<'_>,
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        let mut offsets = [load.surf1_offset, load.surf2_offset];
        let found = ConstantRadiusAssistedFs::load_jacobian(
            self,
            k,
            num_equations,
            num_parameters,
            load.rail_index,
            [load.surface1, load.surface2],
            &mut offsets,
            load.x,
            f,
            jacobian,
        );
        [load.surf1_offset, load.surf2_offset] = offsets;
        found
    }

    /// `SmConstantRadiusFS::LoadInitialValues` (unit `blend.fillet_standard_solver_p2`:
    /// [`ConstantRadiusAssistedFs::load_initial_values`]).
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
        ConstantRadiusAssistedFs::load_initial_values(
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

    /// `SmConstantRadiusAssistedFS::PointOnPlaneSolve` (unit
    /// `blend.fillet_standard_solver_p2`): the override `StepSolve` and the other
    /// callers of the virtual dispatch to (the base `SmFilletSolver` version solves
    /// a different system, and is the one a [`plain`](Self::plain) solver inherits).
    fn point_on_plane_solve(
        &mut self,
        k: &Kernel,
        mut brep: Option<&mut Brep>,
        plane_origin: Point3,
        plane_normal: Vec3,
        uv_domain1: &Extent2d,
        uv_domain2: &Extent2d,
        uv1: Point2,
        uv2: Point2,
        point: &mut TsectPnt,
    ) -> Result<bool> {
        if self.plain {
            return FilletSolver::point_on_plane_solve(
                self,
                k,
                brep.as_deref_mut(),
                plane_origin,
                plane_normal,
                uv_domain1,
                uv_domain2,
                uv1,
                uv2,
                point,
            );
        }
        crate::blend::fillet_standard_solver::p2::point_on_plane_solve(
            self,
            k,
            brep,
            plane_origin,
            plane_normal,
            uv_domain1,
            uv_domain2,
            uv1,
            uv2,
            point,
        )
    }
}
