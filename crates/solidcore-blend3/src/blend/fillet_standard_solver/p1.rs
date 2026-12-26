// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_standard_solver::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_standard_solver::p1::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_custom_solver::{
    offset_compute_inward_vector, offset_evaluate_1st, offset_evaluate_2nd, offset_evaluate_point,
    offset_local_point_solve, offset_natural_uv_domain, surface_global_point_solve,
    unique_surface_foot, ConstantRadiusAssistedFs, OffsetSurface, SurfaceId,
};
use crate::blend::fillet_geom::p1::{FilletBrep, FilletSolverId};
use crate::blend::fillet_solver::p1::{
    ExtensionCorners, FilletSolverOps, FilletSphereSolveEnfo, FilletSurfaceGenerator,
};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::p5::is_arc_base;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::trace::defect;
use crate::error::blend::{SolverFailure, TraceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::{Extent1d, ExtentNd};
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::matrix::Matrix;
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI, UNDEF_DOUBLE};
use crate::nurbs::b_spline_curve::p1::NurbCircleParam;
use crate::nurbs::b_spline_curve::{BSplineCurve, ControlPointForm};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType, SkinnedSurfaceOptions};
use crate::nurbs::crv_basic::Curve as NurbCurve;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Direction as NurbDirection;
use crate::nurbs::srf_tool;
use crate::surface::offset_surface::SS_UNKNOWN;
use crate::surface::surface::p1::zone_tol_3d;
use crate::surface::surface::p3::{out_of_bounds_enabled, set_out_of_bounds_enabled};
use crate::surface::surface::p5::{SS_UMAX, SS_UMIN};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as edgeuse;
use crate::topology::edgeuse::p3 as edgeuse_p3;
use crate::topology::face::p2 as face;
use crate::topology::{edge, Brep, EdgeuseId};

/// `SmFilletSolver_TYPE` (`TOPO_BASE_TYPE + 37`, [`FilletSolver::TYPE`]).
pub const FILLET_SOLVER_TYPE: i64 = FilletSolver::TYPE;

/// `SmConstantRadiusFS::IsKindOf`: `SmConstantRadiusFS_TYPE` or a type a fillet solver
/// is ([`FilletSolver::is_kind_of`]).
#[must_use]
pub const fn constant_radius_is_kind_of(t: i64) -> bool {
    t == CONSTANT_RADIUS_FS_TYPE || FilletSolver::is_kind_of(t)
}

/// The fillet solver base (`SmFilletSolver`), the solver kind (`SmFilletSolverType`)
/// and the surface generator kind (`SmFilletSurfaceGeneratorType`) of unit
/// `blend.fillet_solver_p1`, re-exported here.
pub use crate::blend::fillet_solver::p1::FilletSolver;
/// The fillet solver base (`SmFilletSolver`), the solver kind (`SmFilletSolverType`)
/// and the surface generator kind (`SmFilletSurfaceGeneratorType`) of unit
/// `blend.fillet_solver_p1`, re-exported here.
pub(crate) use crate::blend::fillet_solver::p1::FilletSolverType;
/// The fillet solver base (`SmFilletSolver`), the solver kind (`SmFilletSolverType`)
/// and the surface generator kind (`SmFilletSurfaceGeneratorType`) of unit
/// `blend.fillet_solver_p1`, re-exported here.
pub(crate) use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;

/// How a fillet surface is trimmed (`SmBoundaryTrimmingType`): the enum co-ported by
/// `blend.fillet_geom_p1` (PR #147), re-exported here.
pub(crate) use crate::blend::fillet_geom::p1::BoundaryTrimmingType;
use crate::blend::fillet_law::ONE_DERIVATIVE;
pub(crate) use crate::blend::fillet_law::{FilletLaw, FilletLawKind};

// ---- the SmFilletSolver base --------------------------------------------------------------

/// `GetSurface(lRailIndex)` of the [`FilletSolver`] base as these solvers dereference
/// it: the rail's offset surface, which must be set.
pub trait SolverRails {
    /// `*GetSurface(rail)`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a rail index above 1 or a missing surface
    /// (upstream dereferences `NULL`); those of [`FilletSolver::surface`].
    fn rail(&self, rail: usize) -> Result<&OffsetSurface>;

    /// `*GetSurface(rail)`, mutable.
    ///
    /// # Errors
    ///
    /// As [`SolverRails::rail`].
    fn rail_mut(&mut self, rail: usize) -> Result<&mut OffsetSurface>;

    /// `GetSurface(0)->SetOffsetDistance(r * m_dOrientations[0])`, then rail 1.
    ///
    /// # Errors
    ///
    /// As [`SolverRails::rail`].
    fn set_offsets(&mut self, radius: f64) -> Result<()>;
}

impl SolverRails for FilletSolver {
    fn rail(&self, rail: usize) -> Result<&OffsetSurface> {
        self.surface(rail)?
            .map(|slot| &slot.surface)
            .ok_or_else(|| SolidError::invalid_input(OP, "no offset surface for the rail"))
    }

    fn rail_mut(&mut self, rail: usize) -> Result<&mut OffsetSurface> {
        self.surface_mut(rail)?
            .map(|slot| &mut slot.surface)
            .ok_or_else(|| SolidError::invalid_input(OP, "no offset surface for the rail"))
    }

    fn set_offsets(&mut self, radius: f64) -> Result<()> {
        self.check_station_radius(radius, OP)?;
        // the radius is rail 0's offset; rail 1's is it times the station's ratio (T-7073)
        for (rail, r) in [(0, radius), (1, radius * self.station_ratio)] {
            let d = r * self.orientation(rail)?;
            self.rail_mut(rail)?.set_offset_distance(d);
        }
        Ok(())
    }
}

// ---- SmConstantRadiusFS -------------------------------------------------------------------

/// The constant-radius fillet solver (`SmConstantRadiusFS`): the co-ported
/// [`ConstantRadiusAssistedFs`] holds its members.
pub type ConstantRadiusFs = ConstantRadiusAssistedFs;

/// `SmConstantRadiusFS(crContext, dThisApproxTol3d, dAngleTolerance,
/// dTangencyTolerance, dFilletRadius, pEdgeuse, pdOptSecondRadius)`: the offset
/// surfaces (offset by the radius, extension allowed) of the faces at `edgeuse` and its
/// radial, oriented by the binormals at the middle of the edge. The radius of rail 1
/// is `second_radius` when given. The constructor's fillet geometry is stored in
/// `pseudo` for solver `id` and receives copies of the offsets (`FinishConstruction`).
///
/// # Errors
///
/// `SM_ERR` when the surfaces are tangent at the middle of the edge (upstream signals
/// it and leaves the solver without edge uses or surfaces);
/// [`SolidError::InvalidInput`] for an edge use without radial, edge, face use or face
/// surface; those of [`OffsetSurface::new`]; [`SolidError::Unported`] from
/// `SmEdgeuse::EvaluateBinormal` (whose other failures are only signalled upstream and
/// end here as tangent surfaces); those of [`FilletSolver::new_in`] and
/// [`FilletSolver::finish_construction`].
#[allow(clippy::too_many_arguments)]
pub fn constant_radius_from_edgeuse(
    k: &Kernel,
    brep: &mut Brep,
    pseudo: &mut FilletBrep,
    id: FilletSolverId,
    approx_tol_3d: f64,
    ang_tol_rad: f64,
    tangency_tolerance: f64,
    fillet_radius: f64,
    edgeuse: EdgeuseId,
    second_radius: Option<f64>,
) -> Result<ConstantRadiusFs> {
    const OP: &str = OP_CR_CTOR;
    let solver = FilletSolver::new_in(
        k,
        pseudo,
        id,
        approx_tol_3d,
        ang_tol_rad,
        tangency_tolerance,
    )?;
    let mut radii = [fillet_radius, fillet_radius];
    if let Some(r) = second_radius {
        radii[1] = r;
    }

    // Create offset surfaces of appropriate radius in appropriate direction.
    let ([eu0, eu1], orientations) = if k.fixes.fillet_knife_edge_rounds {
        // (fork b7ec55b) offset each surface to the side of it the other face lies on
        // (sm_SectorSides), a cusp's faces too
        let radial = edgeuse::radial(brep, edgeuse)?;
        let [r0, r1] = radii;
        let length = if r0.abs() > r1.abs() {
            r0.abs()
        } else {
            r1.abs()
        }; // smos_Max
        let Some(sides) = sector_sides(k, brep, [Some(edgeuse), radial], length, OP)? else {
            // Smooth, or no sector: can't fillet this. A round fading to nothing where the
            // faces touch is named (not built yet, #22694).
            let cause = match sector_fades(k, brep, [Some(edgeuse), radial], length, OP)? {
                Some(at) => TraceFailure::RoundFades {
                    at: [at.x, at.y, at.z],
                },
                None => TraceFailure::EdgeFacesTangent { dot: None },
            };
            return Err(SolidError::blend_trace(OP, cause));
        };
        let eu1 = radial.ok_or_else(|| SolidError::invalid_input(OP, "edge use without radial"))?;
        ([edgeuse, eu1], sides)
    } else {
        edgeuse_orientations(k, brep, edgeuse, OP)?
    };
    let (s0, id0) = face_surface(brep, eu0, OP)?;
    let (s1, id1) = face_surface(brep, eu1, OP)?;
    let [r0, r1] = radii;
    let [o0, o1] = orientations;
    let mut off0 = OffsetSurface::new(k, r0 * o0, s0, id0, SS_UNKNOWN)?;
    let mut off1 = OffsetSurface::new(k, r1 * o1, s1, id1, SS_UNKNOWN)?;
    off0.set_allow_extension(true);
    off1.set_allow_extension(true);

    let cr = ConstantRadiusAssistedFs::from_solver_parts(
        solver,
        radii,
        [Some(off0), Some(off1)],
        orientations,
        [Some(eu0), Some(eu1)],
    );
    cr.solver.finish_construction(k, pseudo)?; // Take care of other things in the base class.
    Ok(cr)
}

impl ConstantRadiusAssistedFs {
    /// `SmConstantRadiusFS(crContext, dThisApproxTol3d, dAngleTolerance,
    /// dTangencyTolerance, dOffsetRadiusSurface1, dOffsetRadiusSurface2, crSurface1,
    /// crSurface2, bOrientationSurface1, bOrientationSurface2)`: offset surfaces of the
    /// two surfaces (offset by radius times orientation, extension allowed); an
    /// orientation is `1.0`, or `-1.0` for `false`. No edge uses. The offsets take
    /// upstream's default `lSingularities`, `SM_SS_UNKNOWN`. The constructor's fillet
    /// geometry is stored in `pseudo` for solver `id` and receives copies of the
    /// offsets (`FinishConstruction`).
    ///
    /// # Errors
    ///
    /// Those of [`OffsetSurface::new`], [`FilletSolver::new_in`] and
    /// [`FilletSolver::finish_construction`].
    #[allow(clippy::too_many_arguments)]
    pub fn from_surfaces(
        k: &Kernel,
        pseudo: &mut FilletBrep,
        id: FilletSolverId,
        approx_tol_3d: f64,
        ang_tol_rad: f64,
        tangency_tolerance: f64,
        offset_radii: [f64; 2],
        surfaces: [(Surface, SurfaceId); 2],
        orientations: [bool; 2],
    ) -> Result<Self> {
        let solver = FilletSolver::new_in(
            k,
            pseudo,
            id,
            approx_tol_3d,
            ang_tol_rad,
            tangency_tolerance,
        )?;
        let o = orientations.map(|b| if b { 1.0 } else { -1.0 });
        let [(s0, id0), (s1, id1)] = surfaces;
        let [r0, r1] = offset_radii;
        let [o0, o1] = o;
        let mut off0 = OffsetSurface::new(k, r0 * o0, s0, id0, SS_UNKNOWN)?;
        let mut off1 = OffsetSurface::new(k, r1 * o1, s1, id1, SS_UNKNOWN)?;
        off0.set_allow_extension(true);
        off1.set_allow_extension(true);
        let cr = Self::from_solver_parts(
            solver,
            offset_radii,
            [Some(off0), Some(off1)],
            o,
            [None, None],
        );
        cr.solver.finish_construction(k, pseudo)?; // Take care of other things in the base class.
        Ok(cr)
    }

    /// `GetFilletRadius(lIndex)`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an index above 1.
    pub fn fillet_radius(&self, index: usize) -> Result<f64> {
        self.fillet_radii
            .get(index)
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP, "radius index out of range"))
    }

    /// `SmConstantRadiusFS::OffsetRadiiCanChange`: never.
    #[must_use]
    pub const fn offset_radii_can_change(&self) -> bool {
        false
    }

    /// `SmConstantRadiusFS::GetJacobianSize`: 4.
    #[must_use]
    pub const fn jacobian_size(&self) -> usize {
        4
    }

    /// `SmConstantRadiusFS::GetSolverType`.
    #[must_use]
    pub const fn constant_radius_solver_type(&self) -> FilletSolverType {
        FilletSolverType::ConstRadius
    }

    /// `SmConstantRadiusFS::SetupOffsetValues`: sets both offset distances to radius
    /// times orientation and returns the rail 0 radius (`*pOffsetDist`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a missing offset surface.
    pub fn setup_offset_values(&mut self, _tsect_pnt: &TsectPnt) -> Result<f64> {
        // get offset distance
        let offset_dist = self.fillet_radius(0)?;

        // set offset surface offset distance - Orientation is +/- 1
        self.set_offset_by_radius(0)?;
        self.set_offset_by_radius(1)?;
        Ok(offset_dist)
    }

    /// Not upstream (#15906): the offset distances
    /// [`ConstantRadiusAssistedFs::setup_offset_values`] gives the two surfaces, each rail's
    /// fillet radius times its orientation. They are the solver's fixed data, unlike the
    /// offset surfaces' distances, which `SetSurfacesToZeroOffset` and the offset setups
    /// overwrite.
    ///
    /// # Errors
    ///
    /// Those of [`ConstantRadiusAssistedFs::fillet_radius`].
    pub fn oriented_offsets(&self) -> Result<[f64; 2]> {
        let [o0, o1] = self.solver.orientations;
        Ok([self.fillet_radius(0)? * o0, self.fillet_radius(1)? * o1])
    }

    /// `GetSurface(i)->SetOffsetDistance(m_dFilletRadii[i]*m_dOrientations[i])`.
    pub(crate) fn set_offset_by_radius(&mut self, rail: usize) -> Result<()> {
        let o = self
            .solver
            .orientations
            .get(rail)
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP, "rail index out of range"))?;
        let d = self.fillet_radius(rail)? * o;
        let s = self
            .solver
            .surfaces
            .get_mut(rail)
            .and_then(Option::as_mut)
            .map(|slot| &mut slot.surface)
            .ok_or_else(|| SolidError::invalid_input(OP, "no offset surface for the rail"))?;
        s.set_offset_distance(d);
        Ok(())
    }

    /// `SmConstantRadiusFS::LoadJacobian`: with `crX = [.. u1 v1 u2 v2 ..]` and `F`,
    /// `G` the points of the two offset surfaces, sets `rF[ne..ne+3] = F - G` and the
    /// Jacobian rows `ne..ne+3` (`[dF/du dF/dv -dG/du -dG/dv]` in the UV columns),
    /// advancing `num_equations` by 3 and `num_parameters` by 2 per surface whose UV
    /// point is not already in `crX` (one of `surfaces` with the same base, at its
    /// offset in `surf_offsets`); a `NULL` entry of `surfaces` receives the offset
    /// picked for its rail. The offset distances are reset to radius times orientation
    /// first. Returns `rbFoundAnswer`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a zero first derivative of either offset surface; those of the
    /// evaluations;
    /// [`SolidError::InvalidInput`] for an out-of-range index (upstream reads or writes
    /// out of bounds) or a missing surface.
    pub fn load_jacobian(
        &mut self,
        k: &Kernel,
        num_equations: &mut usize,
        num_parameters: &mut usize,
        rail_index: usize,
        surfaces: JacobianSurfaces,
        surf_offsets: &mut [usize; 2],
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        constant_radius_load_jacobian(
            self,
            k,
            num_equations,
            num_parameters,
            rail_index,
            surfaces,
            surf_offsets,
            x,
            f,
            jacobian,
        )
    }
}

/// Constant-radius Jacobian evaluated against the context's actual offset objects.
#[allow(clippy::too_many_arguments)]
pub fn constant_radius_load_jacobian<S: super::p2::ConstantRadiusOps + ?Sized>(
    solver: &mut S,
    k: &Kernel,
    num_equations: &mut usize,
    num_parameters: &mut usize,
    rail_index: usize,
    surfaces: JacobianSurfaces,
    surf_offsets: &mut [usize; 2],
    x: &[f64],
    f: &mut [f64],
    jacobian: Option<&mut Matrix>,
) -> Result<bool> {
    const OP: &str = OP_CR_JAC;
    // init output
    let mut found = false;
    let [surface1, surface2] = surfaces;

    // Always need to set the offset surface offset distances prior to solving
    solver.set_offset_by_radius(0)?;
    solver.set_offset_by_radius(1)?;

    let base0 = solver.offset_surface(0)?.base_id;
    let base1 = solver.offset_surface(1)?.base_id;

    // get lSurf1Off index into crX array for lSurf1 parameters
    let mut surf1_off = *num_parameters;
    *num_parameters = add(*num_parameters, 2, OP)?;
    if rail_index == 0 && surface1 == Some(base0) {
        surf1_off = surf_offsets[0];
        *num_parameters = sub(*num_parameters, 2, OP)?;
    } else if rail_index == 1 && surface2 == Some(base0) {
        surf1_off = surf_offsets[1];
        *num_parameters = sub(*num_parameters, 2, OP)?;
    }

    // get offsetSurface1 F Point values for given crX values
    let uv = uv_at(x, surf1_off, OP)?;
    let (p_f, du_f, dv_f) = offset_evaluate_1st(k, solver.offset_surface_mut(0)?, uv)?;

    // get lSurf2Off index into crX array for lSurf2 parameters
    let mut surf2_off = *num_parameters;
    *num_parameters = add(*num_parameters, 2, OP)?;
    if rail_index == 1 && surface1 == Some(base1) {
        surf2_off = surf_offsets[0];
        *num_parameters = sub(*num_parameters, 2, OP)?;
    }
    if rail_index == 0 && surface2 == Some(base1) {
        surf2_off = surf_offsets[1];
        *num_parameters = sub(*num_parameters, 2, OP)?;
    }

    // set rlSurfffset as needed
    if rail_index == 0 && surface1.is_none() {
        surf_offsets[0] = surf1_off;
    }
    if rail_index == 0 && surface2.is_none() {
        surf_offsets[1] = surf2_off;
    }
    if rail_index == 1 && surface1.is_none() {
        surf_offsets[1] = surf1_off;
    }
    if rail_index == 1 && surface2.is_none() {
        surf_offsets[0] = surf2_off;
    }

    // get offsetSurface2 G Point values for given crX values
    let uv2 = uv_at(x, surf2_off, OP)?;
    let (p_g, du_g, dv_g) = offset_evaluate_1st(k, solver.offset_surface_mut(1)?, uv2)?;

    // check surface tangent magnitudes
    // failure: zero length tangents
    if du_f.length_squared() < EFF_ZERO_SQ
        || dv_f.length_squared() < EFF_ZERO_SQ
        || du_g.length_squared() < EFF_ZERO_SQ
        || dv_g.length_squared() < EFF_ZERO_SQ
    {
        return Err(SolidError::blend_trace(
            OP,
            TraceFailure::BaseDerivativeZero,
        ));
    }

    // set sDiff1 = distance between offset points
    let diff1 = p_f - p_g;

    if let Some(j) = jacobian {
        let s1 = add(surf1_off, 1, OP)?;
        let s2 = add(surf2_off, 1, OP)?;
        let mut i = *num_equations;
        for (a, b, c, d) in [
            (du_f.x, dv_f.x, du_g.x, dv_g.x),
            (du_f.y, dv_f.y, du_g.y, dv_g.y),
            (du_f.z, dv_f.z, du_g.z, dv_g.z),
        ] {
            set_j(j, i, surf1_off, a, OP)?;
            set_j(j, i, s1, b, OP)?;
            set_j(j, i, surf2_off, -c, OP)?;
            set_j(j, i, s2, -d, OP)?;
            i = add(i, 1, OP)?; // Move to next equation
        }
    }

    // Compute function values
    for v in [diff1.x, diff1.y, diff1.z] {
        set_f(f, *num_equations, v, OP)?;
        *num_equations = add(*num_equations, 1, OP)?;
    }

    // See if we have converged
    let scaled_tol = solver.constant_radius().solver.conversion_tol * (1.0 + p_f.max_dimension());
    if diff1.x.abs() < scaled_tol && diff1.y.abs() < scaled_tol && diff1.z.abs() < scaled_tol {
        found = true;
    }

    Ok(found)
}

// ---- SmSurfaceSurfaceFS -------------------------------------------------------------------

/// The rolling-ball fillet solver between two surfaces that need not share an edge
/// (`SmSurfaceSurfaceFS`): a constant-radius solver with start guesses on both
/// surfaces and a trimming type.
#[derive(Debug, Clone)]
pub struct SurfaceSurfaceFs {
    /// The `SmConstantRadiusFS` base.
    pub base: ConstantRadiusFs,
    /// `m_vUVGuesses`: where to start rolling the ball on each surface.
    pub uv_guesses: [Point2; 2],
    /// `m_eTrimType`: how to trim the fillet surface.
    pub trim_type: BoundaryTrimmingType,
}

impl SurfaceSurfaceFs {
    /// `SmSurfaceSurfaceFS::GetType`.
    pub const TYPE: i64 = SURFACE_SURFACE_FS_TYPE;

    /// `SetFilletTrimType`.
    pub fn set_fillet_trim_type(&mut self, trim_type: BoundaryTrimmingType) {
        self.trim_type = trim_type;
    }

    /// `SmSurfaceSurfaceFS::GetSolverType`.
    #[must_use]
    pub const fn solver_type(&self) -> FilletSolverType {
        FilletSolverType::SurfSurf
    }

    /// `SmSurfaceSurfaceFS_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmSurfaceSurfaceFS_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmSurfaceSurfaceFS_TYPE"
    }

    /// `SmSurfaceSurfaceFS::SetupOffsetExtension`: grows `domain` by the extension
    /// factor times its size at each corner (no growth in a periodic direction), only
    /// in `u` (`v`) at a corner that is singular in `u` (otherwise). Upstream's method
    /// is `void` and `IsPeriodic` / `IsSingularity` return an `SmBoolean`: a failing
    /// test reads as `TRUE` (singular in no known direction: the `v` branch), as in the
    /// base `SmFilletSolver::SetupOffsetExtension`.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from `IsPeriodic` or `IsSingularity` (other failures
    /// read as `TRUE`).
    pub fn setup_offset_extension(
        &self,
        k: &Kernel,
        surf: &Surface,
        domain: &mut Extent2d,
    ) -> Result<()> {
        // get length of extensions
        let mut size: Vec2 = self.base.solver.surface_extension_factor * domain.size();

        // Do not extend if periodic.
        let periodic_extension_factor = 0.0;

        if boolean_status(surf.is_periodic(k, domain, SurfParamType::U))? {
            size.x *= periodic_extension_factor;
        }
        if boolean_status(surf.is_periodic(k, domain, SurfParamType::V))? {
            size.y *= periodic_extension_factor;
        }

        // process the min domain boundaries
        let sing = singularity_status(surf.is_singularity(k, domain.min(), EFF_ZERO, false))?;
        if !sing.singular {
            // when surface is not singular - extend the min domain boundary
            domain.add_point(domain.min() - size);
        } else if sing.direction == SurfParamType::U {
            // singular in U direction only extend the u direction
            let mut new_min = domain.min();
            new_min.x -= size.x;
            domain.add_point(new_min);
        } else {
            // eSingDir == SM_SP_V
            // singular in V direction only extend the v direction
            let mut new_min = domain.min();
            new_min.y -= size.y;
            domain.add_point(new_min);
        }

        // process the max domain boundaries
        let sing = singularity_status(surf.is_singularity(k, domain.max(), EFF_ZERO, false))?;
        if !sing.singular {
            // when surface is not singular - extend the max domain boundary
            domain.add_point(domain.max() + size);
        } else if sing.direction == SurfParamType::U {
            // singular in U direction only extend the u direction
            let mut new_max = domain.max();
            new_max.x += size.x;
            domain.add_point(new_max);
        } else {
            // eSingDir == SM_SP_V
            // singular in V direction only extend the v direction
            let mut new_max = domain.max();
            new_max.y += size.y;
            domain.add_point(new_max);
        }
        Ok(())
    }
}

// ---- SmConstantDistanceFS -----------------------------------------------------------------

/// The constant-distance fillet/chamfer solver (`SmConstantDistanceFS`): a fixed
/// chord between rails, or a fixed common setback on the two tangent planes.
#[derive(Debug, Clone)]
pub struct ConstantDistanceFs {
    /// The `SmFilletSolver` base.
    pub solver: FilletSolver,
    /// `m_dDistance`: the distance between corresponding rail points.
    pub distance: f64,
}

/// The offset surface `surface1` denotes.
fn initial_surface<'b>(
    solver: &'b mut FilletSolver,
    surface1: &'b mut InitialSurface<'_>,
) -> Result<&'b mut OffsetSurface> {
    match surface1 {
        InitialSurface::Rail(i) => solver.rail_mut(*i),
        InitialSurface::Other(s) => Ok(&mut **s),
    }
}

impl ConstantDistanceFs {
    /// `SmConstantDistanceFS::GetType`.
    pub const TYPE: i64 = CONSTANT_DISTANCE_FS_TYPE;

    /// `CanMakeAnalytic`: always (the radius could change, but might not).
    #[must_use]
    pub const fn can_make_analytic(&self) -> bool {
        true
    }

    /// `GetDistance`.
    #[must_use]
    pub const fn distance(&self) -> f64 {
        self.distance
    }

    /// `SmConstantDistanceFS::GetJacobianSize`: 5.
    #[must_use]
    pub const fn jacobian_size(&self) -> usize {
        5
    }

    /// `SmConstantDistanceFS::GetSolverType`.
    #[must_use]
    pub const fn solver_type(&self) -> FilletSolverType {
        FilletSolverType::ConstDist
    }

    /// `SmConstantDistanceFS_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmConstantDistanceFS_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmConstantDistanceFS_TYPE"
    }

    /// `SmConstantDistanceFS::IsKindOf`: its own type or a type a fillet solver is.
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == Self::TYPE || FilletSolver::is_kind_of(t)
    }

    /// `SmConstantDistanceFS::SetupOffsetValues`: the fillet radius stored in the
    /// intersection point (`m_adUserDoubles[0]`) becomes both offset distances (times
    /// the orientations); returns it (`*pOffsetDist`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for a missing offset surface.
    pub fn setup_offset_values(&mut self, tsect_pnt: &TsectPnt) -> Result<f64> {
        // get fillet radius at this point
        let radius = tsect_pnt
            .user_doubles
            .first()
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP, "no user doubles"))?;

        // Not upstream (T-7073): two different station setbacks put rail 1's offset at the
        // ratio the solve that found the point stamped on it
        if let Some(ratio) = self.solver.station_ratio_of(tsect_pnt) {
            self.solver.station_ratio = ratio;
        }
        // save fillet radius and set OffsetSurface Offset distances
        self.solver.set_offsets(radius)?;
        Ok(radius)
    }

    /// `SmConstantDistanceFS::LoadJacobian`: with `crX = [.. u1 v1 u2 v2 R ..]`, `F`,
    /// `G` the base surface points, `nF`, `nG` their oriented unit normals and `L` the
    /// distance, sets `rF[ne..ne+4] = [F - G + R (nF - nG), (F-G).(F-G) - L^2]` and the
    /// Jacobian rows `ne..ne+4` (UV columns and the radius column
    /// `max(uv offsets) + 2`), advancing `num_equations` by 4 and `num_parameters` by 2
    /// per surface whose UV point is not already in `crX` (one of `surfaces` with the
    /// same base, at its offset in `surf_offsets`, which are only read) and by 1 for
    /// the radius. Both offset distances become `R` (times the orientations) unless the
    /// rail points are more than `10 L` apart. Returns `rbFoundAnswer`.
    ///
    /// # Errors
    ///
    /// `SM_ERR` for a zero first derivative or normal of either base surface or rail
    /// points more than `10 L` apart; `SM_ERR_INVALID_INPUT` from `Unitize`; those of
    /// the evaluations; [`SolidError::InvalidInput`] for an out-of-range index
    /// (upstream reads or writes out of bounds) or a missing surface.
    pub fn load_jacobian(
        &mut self,
        k: &Kernel,
        num_equations: &mut usize,
        num_parameters: &mut usize,
        rail_index: usize,
        surfaces: JacobianSurfaces,
        surf_offsets: [usize; 2],
        x: &[f64],
        f: &mut [f64],
        jacobian: Option<&mut Matrix>,
    ) -> Result<bool> {
        const OP: &str = OP_CD_JAC;
        // init output
        let mut found = false;
        let [surface1, surface2] = surfaces;
        let base0 = self.solver.rail(0)?.base_id;
        let base1 = self.solver.rail(1)?.base_id;

        // get lSurf1Off index into crX array for lSurf1 parameters
        let mut surf1_off = *num_parameters;
        if rail_index == 0 && surface1 == Some(base0) {
            surf1_off = surf_offsets[0];
        } else if rail_index == 1 && surface2 == Some(base0) {
            surf1_off = surf_offsets[1];
        } else {
            *num_parameters = add(*num_parameters, 2, OP)?;
        }

        // get lSurf2Off index into crX array for lSurf2 parameters
        let mut surf2_off = *num_parameters;
        if rail_index == 1 && surface1 == Some(base1) {
            surf2_off = surf_offsets[0];
        } else if rail_index == 0 && surface2 == Some(base1) {
            surf2_off = surf_offsets[1];
        } else {
            *num_parameters = add(*num_parameters, 2, OP)?;
        }

        // get baseSurface1 F point values for given crX values
        let uv = uv_at(x, surf1_off, OP)?;
        self.solver.rail_mut(0)?.set_offset_distance(0.0);
        let [p_f, du_f, dv_f, duv_f, duu_f, dvv_f] =
            offset_evaluate_2nd(k, self.solver.rail_mut(0)?, uv)?;

        // get baseSurface2 G point values for given crX values
        let uv2 = uv_at(x, surf2_off, OP)?;
        self.solver.rail_mut(1)?.set_offset_distance(0.0);
        let [p_g, du_g, dv_g, duv_g, duu_g, dvv_g] =
            offset_evaluate_2nd(k, self.solver.rail_mut(1)?, uv2)?;

        // get current radius value
        let radius = x_at(x, *num_parameters, OP)?;
        *num_parameters = add(*num_parameters, 1, OP)?;

        // failure: zero length tangents
        if du_f.length_squared() < EFF_ZERO_SQ
            || dv_f.length_squared() < EFF_ZERO_SQ
            || du_g.length_squared() < EFF_ZERO_SQ
            || dv_g.length_squared() < EFF_ZERO_SQ
        {
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::BaseDerivativeZero,
            ));
        }

        // get baseSurface SurfaceNormals at current solution points
        let mut n_f = du_f.cross(dv_f); // Normal on base surface #1
        let mut n_g = du_g.cross(dv_g); // Normal on base surface #2

        // failure: zero length SurfaceNormal
        if n_f.length_squared() < EFF_ZERO_SQ || n_g.length_squared() < EFF_ZERO_SQ {
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::BaseNormalZero { side: None },
            ));
        }

        // get derivatives of SurfaceNormals
        let n_f_du = du_f.derivative_of_cross_product(dv_f, duu_f, duv_f);
        let n_f_dv = du_f.derivative_of_cross_product(dv_f, duv_f, dvv_f);
        let n_g_du = du_g.derivative_of_cross_product(dv_g, duu_g, duv_g);
        let n_g_dv = du_g.derivative_of_cross_product(dv_g, duv_g, dvv_g);

        // normalize SurfaceNormal derivatives
        let o0 = self.solver.orientation(0)?;
        let o1 = self.solver.orientation(1)?;
        let unit_n_f_du = o0 * n_f.unitized_derivative(n_f_du);
        let unit_n_f_dv = o0 * n_f.unitized_derivative(n_f_dv);
        let unit_n_g_du = o1 * n_g.unitized_derivative(n_g_du);
        let unit_n_g_dv = o1 * n_g.unitized_derivative(n_g_dv);

        // orient and normalize SurfaceNormal vectors
        n_f = (n_f * o0).unitize()?;
        n_g = (n_g * o1).unitize()?;

        // set sDiff1 = vector between current rail points (desire sDiff1.Length == m_dDistance
        let diff1 = p_f - p_g;

        // Not upstream (T-7073): two different setbacks held at every station. The radius is
        // rail 0's offset, `r1(p)`, and rail 1's is `rho(p)` times it, `p = nF . nG`; `rho` and
        // its derivative `drho` enter the centre's rows (`(1, 0)` otherwise).
        let unequal = match self.solver.station_setbacks() {
            Some([a, b]) if a != b => Some([a, b]),
            _ => None,
        };
        let (rho, drho) = match unequal {
            Some([a, b]) => {
                let p = n_f.dot(n_g);
                let den = b + p * a;
                ((a + p * b) / den, (b * b - a * a) / (den * den))
            }
            None => (1.0, 0.0),
        };

        // set sDiff2 = vector between points on the fillet center curve (desire sDiff2.Length == 0.0)
        let diff2 = diff1 + radius * (n_f - rho * n_g);

        let (value, row, diverged) = if let Some([a, b]) = unequal {
            let ([target, _], [dr_dp, _]) =
                crate::surface::procedural_blend::chamfer::ChamferDefinition::station_offsets(
                    [a, b],
                    n_f.dot(n_g),
                )
                .map_err(|_| {
                    SolidError::blend_trace(
                        OP_CD_JAC,
                        TraceFailure::EdgeFacesTangent {
                            dot: Some(n_f.dot(n_g)),
                        },
                    )
                })?;
            (
                radius - target,
                (
                    -dr_dp * n_g.dot(unit_n_f_du),
                    -dr_dp * n_g.dot(unit_n_f_dv),
                    -dr_dp * n_f.dot(unit_n_g_du),
                    -dr_dp * n_f.dot(unit_n_g_dv),
                    1.0,
                ),
                diff1.length() > 20.0 * a.max(b),
            )
        } else if let Some(setback) = self.solver.station_setback() {
            let (target, dr_dp) = equal_setback_radius(setback, [n_f, n_g])?;
            (
                radius - target,
                (
                    -dr_dp * n_g.dot(unit_n_f_du),
                    -dr_dp * n_g.dot(unit_n_f_dv),
                    -dr_dp * n_f.dot(unit_n_g_du),
                    -dr_dp * n_f.dot(unit_n_g_dv),
                    1.0,
                ),
                diff1.length() > 20.0 * setback,
            )
        } else {
            let value = diff1.dot(diff1) - self.distance * self.distance;
            (
                value,
                (
                    2.0 * diff1.dot(du_f),
                    2.0 * diff1.dot(dv_f),
                    -2.0 * diff1.dot(du_g),
                    -2.0 * diff1.dot(dv_g),
                    0.0,
                ),
                value.abs().sqrt() > 10.0 * self.distance,
            )
        };

        if let Some(j) = jacobian {
            let mut i = *num_equations;
            let last_column = add(surf2_off.max(surf1_off), 2, OP)?;
            let s1 = add(surf1_off, 1, OP)?;
            let s2 = add(surf2_off, 1, OP)?;

            // the centre's columns: with rail 1's offset `rho(p) R`, moving a foot also turns
            // `rho` through `p` (`drho = 0` for equal offsets, upstream's rows)
            let g = radius * drho;
            let c_uf = du_f + radius * unit_n_f_du - n_g * (g * n_g.dot(unit_n_f_du));
            let c_vf = dv_f + radius * unit_n_f_dv - n_g * (g * n_g.dot(unit_n_f_dv));
            let c_ug = -du_g - radius * rho * unit_n_g_du - n_g * (g * n_f.dot(unit_n_g_du));
            let c_vg = -dv_g - radius * rho * unit_n_g_dv - n_g * (g * n_f.dot(unit_n_g_dv));
            let c_r = n_f - rho * n_g;
            for (a, b, c, d, e) in [
                (c_uf.x, c_vf.x, c_ug.x, c_vg.x, c_r.x),
                (c_uf.y, c_vf.y, c_ug.y, c_vg.y, c_r.y),
                (c_uf.z, c_vf.z, c_ug.z, c_vg.z, c_r.z),
                row,
            ] {
                set_j(j, i, surf1_off, a, OP)?;
                set_j(j, i, s1, b, OP)?;
                set_j(j, i, surf2_off, c, OP)?;
                set_j(j, i, s2, d, OP)?;
                set_j(j, i, last_column, e, OP)?;
                i = add(i, 1, OP)?; // Move to next equation
            }
        }

        // Compute function values - distance vector between offset points on fillet center curve
        //                           distance between points on rail curves
        for v in [diff2.x, diff2.y, diff2.z, value] {
            set_f(f, *num_equations, v, OP)?;
            *num_equations = add(*num_equations, 1, OP)?;
        }

        // failure: railPoints more than 10*m_Distance apart
        if diverged {
            // No convergance just skip out of here
            return Err(SolidError::blend_trace(
                OP,
                TraceFailure::RailPointsDiverged {
                    gap: diff1.length(),
                    distance: self.distance,
                },
            ));
        }

        // set offset surface distances = current radius solution
        self.solver.station_ratio = rho;
        self.solver.set_offsets(radius)?;

        // See if we have converged
        let scaled_tol = self.solver.conversion_tol * (1.0 + p_f.max_dimension());
        if diff2.x.abs() < scaled_tol
            && diff2.y.abs() < scaled_tol
            && diff2.z.abs() < scaled_tol
            && value.abs() < scaled_tol
        {
            found = true;
        }

        Ok(found)
    }

    /// `SmConstantDistanceFS::LoadInitialValues`. With `do_surf2_calcs`: the point of
    /// `surface1` at the guess `rGuessT[surface1_index..+2]` is carried to the other
    /// rail's offset surface (through the other edge use's UV trim curve when it has
    /// one on that surface, else by a global point solve); that surface's base domain
    /// extended by the extension factor becomes two new intervals at
    /// `rIntervals[len(rGuessT)..]`, two `false` periodicities and the new UV guess are
    /// appended, and `surface2_index` becomes the old guess count. Then always:
    /// the radius is nonnegative, bounded above by `10 L` for a chord and free to
    /// take any finite value for equal setbacks. A `false` periodicity is appended
    /// and the initial radius (`L sqrt(2) / 2`, or the local station offset from the
    /// base normals at `(uv0, uv1)` when station-wise setbacks are active) sets both
    /// offsets (with orientations).
    ///
    /// # Errors
    ///
    /// `SM_ERR` when a point solve finds no single solution; those of the evaluations
    /// and solves;
    /// [`SolidError::InvalidInput`] for an out-of-range index (upstream reads or writes
    /// out of bounds), a rail index above 1, a missing surface, or edge uses without
    /// `brep`.
    pub fn load_initial_values(
        &mut self,
        k: &Kernel,
        brep: Option<&Brep>,
        do_surf2_calcs: bool,
        rail_index: usize,
        mut surface1: InitialSurface<'_>,
        surface1_index: usize,
        surface2_index: usize,
        intervals: &mut ExtentNd,
        periodicities: &mut Vec<bool>,
        guess_t: &mut Vec<f64>,
    ) -> Result<DistanceInitialValues> {
        const OP: &str = OP_CD_INIT;
        let mut surface2_rail = None;
        let mut surface2_index = surface2_index;
        if do_surf2_calcs {
            // Now find the UV guess on the other Rail's surface
            let uv = uv_at(guess_t, surface1_index, OP)?;
            let pnt =
                offset_evaluate_point(k, initial_surface(&mut self.solver, &mut surface1)?, uv)?;

            if rail_index > 1 {
                return Err(SolidError::invalid_input(OP, "rail index out of range"));
            }
            let other_rail = 1 - rail_index;
            surface2_rail = Some(other_rail);
            let uv2 = self.surface2_guess(k, brep, other_rail, &mut surface1, uv, pnt)?;

            let other_base = self.solver.rail(other_rail)?.base_surface();
            let domain = other_base.natural_uv_domain_with_nurb(k)?;
            // fork WR-609: and the trace's reach (0 without `fillet_trace_reaches_rails`)
            let size: Vec2 = self.solver.domain_extension(k, Some(other_base), &domain)?;

            let n = guess_t.len();
            *interval_mut(intervals, n, OP)? =
                Extent1d::from_min_max(domain.min().x - size.x, domain.max().x + size.x);
            *interval_mut(intervals, add(n, 1, OP)?, OP)? =
                Extent1d::from_min_max(domain.min().y - size.y, domain.max().y + size.y);

            periodicities.push(false);
            periodicities.push(false);

            surface2_index = n;

            guess_t.push(uv2.x);
            guess_t.push(uv2.y);
        }

        // For equal setbacks the radius is d cot(phi / 2), unbounded as the
        // normal separation phi decreases to zero. The reference wedge only
        // seeds the solve, so retain the whole nonnegative finite range.
        let upper = if self.solver.station_setbacks().is_some() {
            f64::MAX
        } else {
            self.distance * 10.0
        };
        *interval_mut(intervals, add(surface2_index, 2, OP)?, OP)? =
            Extent1d::from_min_max(0.0, upper);
        periodicities.push(false);
        let mut approx_radius = self.distance * 2.0_f64.sqrt() / 2.0;
        if let Some(setbacks) = self.solver.station_setbacks() {
            let uv0_idx = if rail_index == 0 {
                surface1_index
            } else {
                surface2_index
            };
            let uv1_idx = if rail_index == 0 {
                surface2_index
            } else {
                surface1_index
            };
            if let (Ok(uv0), Ok(uv1)) = (uv_at(guess_t, uv0_idx, OP), uv_at(guess_t, uv1_idx, OP)) {
                let mut inward = [Vec3::ZERO; 2];
                let mut ok = true;
                for (rail, (n_slot, uv)) in inward.iter_mut().zip([uv0, uv1]).enumerate() {
                    let orient = self.solver.orientation(rail)?;
                    let surf = &mut self.solver.rail_mut(rail)?.surface;
                    match surf.evaluate_normal_extending(k, uv, Side::Left, Side::Left) {
                        Ok(n) => *n_slot = orient * n,
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Err(_) => {
                            ok = false;
                            break;
                        }
                    }
                }
                if ok {
                    let p = inward[0].dot(inward[1]);
                    if let Ok(([r0, r1], _)) =
                        crate::surface::procedural_blend::chamfer::ChamferDefinition::station_offsets(
                            setbacks, p,
                        )
                    {
                        approx_radius = r0;
                        self.solver.station_ratio = r1 / r0;
                    }
                }
            }
        }
        self.solver.set_offsets(approx_radius)?;

        guess_t.push(approx_radius);

        Ok(DistanceInitialValues {
            surface2_rail,
            surface2_index,
        })
    }

    /// The UV guess on the other rail's surface for the point `pnt` of `surface1` at
    /// `uv` (the `rbDoSurf2Calcs` body of `LoadInitialValues` up to `s2DPnt`). The
    /// other rail's base (and `surface1`'s, when it is the same surface) evaluates out
    /// of bounds meanwhile (`SmTemporaryChangeValue`, restored on every exit).
    fn surface2_guess(
        &mut self,
        k: &Kernel,
        brep: Option<&Brep>,
        other_rail: usize,
        surface1: &mut InitialSurface<'_>,
        uv: Point2,
        pnt: Point3,
    ) -> Result<Point2> {
        let base2_id = self.solver.rail(other_rail)?.base_id;
        // (`rpSurface2` itself: its base is the one changed)
        let aliased = matches!(surface1, InitialSurface::Rail(i) if *i == other_rail);
        let same_base =
            !aliased && initial_surface(&mut self.solver, surface1)?.base_id == base2_id;
        let saved2 = enable_out_of_bounds(self.solver.rail_mut(other_rail)?);
        let saved1 = if same_base {
            enable_out_of_bounds(initial_surface(&mut self.solver, surface1)?)
        } else {
            None
        };
        let r = self.surface2_guess_body(k, brep, other_rail, surface1, uv, pnt);
        if let Some(old) = saved1 {
            set_out_of_bounds_enabled(
                initial_surface(&mut self.solver, surface1)?
                    .surface
                    .base_surface_mut(),
                old,
            );
        }
        if let Some(old) = saved2 {
            set_out_of_bounds_enabled(
                self.solver.rail_mut(other_rail)?.surface.base_surface_mut(),
                old,
            );
        }
        r
    }

    /// [`Self::surface2_guess`] inside the temporary change.
    fn surface2_guess_body(
        &mut self,
        k: &Kernel,
        brep: Option<&Brep>,
        other_rail: usize,
        surface1: &mut InitialSurface<'_>,
        uv: Point2,
        pnt: Point3,
    ) -> Result<Point2> {
        const OP: &str = OP_CD_INIT;
        let base2_id = self.solver.rail(other_rail)?.base_id;
        let approx_tol_3d = self.solver.approx_tol_3d;

        // If we have edgeuses then use them to compute a point on the other surfaces
        // If not then drop the point to the other surface.
        let mut found_uv = false;
        let mut uv2 = Point2::new(0.0, 0.0);
        let mut other_eu = self.solver.edgeuses.get(other_rail).copied().flatten();
        let need_brep = || SolidError::invalid_input(OP, "edge uses without their B-rep");
        if let Some(eu) = other_eu {
            let b = brep.ok_or_else(need_brep)?;
            if edgeuse::uv_trim_curve(b, eu)?.0.is_none() {
                other_eu = None;
            }
        }

        // But: if we are rolling on a different face (e.g., doing a rollover),
        // then this is the wrong Edgeuse, and we don't have an appropriate one to use.
        if let Some(eu) = other_eu {
            let b = brep.ok_or_else(need_brep)?;
            if let Some(f) = edgeuse::face(b, eu)? {
                let same = b.face(f)?.surface.is_some() && base2_id == SurfaceId::Face(f);
                if !same {
                    other_eu = None;
                }
            }
        }

        if let Some(eu) = other_eu {
            let b = brep.ok_or_else(need_brep)?;
            let edge_id = edgeuse::edge(b, eu)?
                .ok_or_else(|| SolidError::invalid_input(OP, "edge use without edge"))?;
            let edge = b.edge(edge_id)?;
            let curve = edge
                .curve
                .as_ref()
                .ok_or_else(|| SolidError::invalid_input(OP, "edge without curve"))?;
            let ivl = edge.interval;
            let sols = curve.global_point_solve(
                k,
                &ivl,
                SolverOperation::Minimize,
                pnt,
                approx_tol_3d,
                SolutionRequested::Single,
                &GlobalPointSolveOptions::<crate::topology::ObjectHandle>::default(),
            )?;
            let [sol] = sols.as_slice() else {
                return Err(SolidError::blend_solver(
                    OP,
                    SolverFailure::NoSingleCurveFoot { count: sols.len() },
                ));
            };
            let mut t = sol.start.param(0)?;

            // If the curve is closed, and the solution is within tol of an
            // end point, snap the solution to whichever end (start or finish)
            // such that the direction that moves towards the interior of the
            // curve also moves generally towards the interior of the surface.
            if curve.is_closed(k, &ivl, 0.0)? {
                let p3 = curve.evaluate_point(k, t)?;
                let inward = offset_compute_inward_vector(
                    k,
                    initial_surface(&mut self.solver, surface1)?,
                    uv,
                )?;
                let dropped = curve.drop_point(
                    k,
                    &ivl,
                    p3,
                    Some(inward),
                    approx_tol_3d,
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
            let uv_curve = uv_curve
                .ok_or_else(|| SolidError::invalid_input(OP, "edge use without UV curve"))?;
            let p2d = uv_curve.evaluate_point(k, t)?;
            uv2 = Point2::new(p2d.x, p2d.y);
            found_uv = true;
            let surface2 = self.solver.rail(other_rail)?;
            let domain2 = offset_natural_uv_domain(surface2);
            if let Some((sol_uv, dist)) = offset_local_point_solve(k, surface2, &domain2, pnt, uv2)?
            {
                if dist < 2.0 * self.distance {
                    uv2 = sol_uv;
                }
            }
        }

        if found_uv {
            let flags = EvaluateFlags {
                u_side: Side::Left,
                v_side: Side::Left,
                only_upper_half: true,
                non_zero_tangents: true,
            };
            let base2 = self.solver.rail(other_rail)?.base_surface();
            let mat = base2.evaluate(k, uv2, 1, 1, flags)?;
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
            // If we are near a singularity then use global point solve
            if du.max_dimension() > 10000.0 * dv.max_dimension()
                || dv.max_dimension() > 10000.0 * du.max_dimension()
            {
                found_uv = false;
            }
        }

        if !found_uv {
            let surface2 = self.solver.rail(other_rail)?;
            let domain2 = offset_natural_uv_domain(surface2);
            let off_surface2 = Surface::from(surface2.surface.clone());
            let sols =
                surface_global_point_solve(k, &off_surface2, None, &domain2, pnt, EFF_ZERO_SQ)?;
            let Some(sol) = unique_surface_foot(
                k,
                &off_surface2,
                surface2.surface.is_periodic(),
                &domain2,
                &sols,
            )?
            else {
                return Err(SolidError::blend_trace(
                    OP,
                    TraceFailure::NoSingleSurfaceFoot { count: sols.len() },
                ));
            };
            uv2 = sol;
        }
        Ok(uv2)
    }
}

// ---- SmCurveBasedFS -----------------------------------------------------------------------

/// The fillet solvers that follow an edge or curve (`SmCurveBasedFS`): the original
/// curve (`m_pOriginal`, here owned) and its extension (`m_pExtended`).
#[derive(Debug, Clone)]
pub struct CurveBasedFs {
    /// The `SmFilletSolver` base.
    pub solver: FilletSolver,
    /// `m_pOriginal`: the curve of the edge being filleted.
    pub original: Option<Curve>,
    /// `m_pExtended`: the extended edge curve, when one was made.
    pub extended: Option<BSplineCurve>,
}

impl CurveBasedFs {
    /// `SmCurveBasedFS::GetType`.
    pub const TYPE: i64 = CURVE_BASED_FS_TYPE;

    /// `SmCurveBasedFS(crContext, dThisApproxTol3d, dAngleTolerance,
    /// dTangencyTolerance)`: no original or extended curve. The base is
    /// [`FilletSolver::new`], without the constructor's fillet geometry
    /// ([`CurveBasedFs::new_in`] adds it).
    #[must_use]
    pub fn new(approx_tol_3d: f64, ang_tol_rad: f64, tangency_tolerance: f64) -> Self {
        Self {
            solver: FilletSolver::new(approx_tol_3d, ang_tol_rad, tangency_tolerance),
            original: None,
            extended: None,
        }
    }

    /// `SmCurveBasedFS(crContext, dThisApproxTol3d, dAngleTolerance,
    /// dTangencyTolerance)` with the base's fillet geometry: [`FilletSolver::new_in`]
    /// in `pseudo`, with `id` as the solver's identity.
    ///
    /// # Errors
    ///
    /// Those of [`FilletSolver::new_in`].
    pub fn new_in(
        k: &Kernel,
        pseudo: &mut FilletBrep,
        id: FilletSolverId,
        approx_tol_3d: f64,
        ang_tol_rad: f64,
        tangency_tolerance: f64,
    ) -> Result<Self> {
        Ok(Self {
            solver: FilletSolver::new_in(
                k,
                pseudo,
                id,
                approx_tol_3d,
                ang_tol_rad,
                tangency_tolerance,
            )?,
            original: None,
            extended: None,
        })
    }

    /// `GetOriginalCurve`.
    #[must_use]
    pub const fn original_curve(&self) -> Option<&Curve> {
        self.original.as_ref()
    }

    /// `SM_CAST_PTR(SmBSplineCurve, GetBaseCurve())` (the fork's 0d43b4c): the curve
    /// `EvaluateBaseCurve` evaluates, the extended one where there is one, as a B-spline
    /// curve (`None` where it is not one). A line is its B-spline part (its NURB); the
    /// fork's copy of an `SmLine` keeps the line's own `Evaluate`.
    ///
    /// # Errors
    ///
    /// Those of a line's NURB.
    pub fn base_b_spline_curve(&self) -> Result<Option<BSplineCurve>> {
        if let Some(e) = &self.extended {
            return Ok(Some(e.clone()));
        }
        match &self.original {
            Some(c) => Ok(bspline_part(c)?.map(std::borrow::Cow::into_owned)),
            None => Ok(None),
        }
    }

    /// `SetOriginalCurve`.
    pub fn set_original_curve(&mut self, curve: Option<Curve>) {
        self.original = curve;
    }

    /// `SmCurveBasedFS::GetSolverType`.
    #[must_use]
    pub const fn solver_type(&self) -> FilletSolverType {
        FilletSolverType::CurveBased
    }

    /// `SmCurveBasedFS_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmCurveBasedFS_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmCurveBasedFS_TYPE"
    }

    /// `SmCurveBasedFS::IsKindOf`: its own type or a type a fillet solver is.
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        t == Self::TYPE || FilletSolver::is_kind_of(t)
    }

    /// `SmCurveBasedFS::EvaluateBaseCurve`: the point and derivatives
    /// `0..=num_derivs` of the extended curve (when there is one) or the original
    /// curve at `parameter`. A parameter within `SM_EFF_ZERO * (1 + |min| + |max|)`
    /// outside that curve's interval snaps to its end; one further out extends the
    /// original (a B-spline based curve) as its end span's polynomial (C-infinity, not
    /// upstream's G1: the parameter runs on past the end at the speed it has there, as the
    /// radius law read by it does, #2706) to twice the overshoot, at least a tenth of the
    /// interval length past the end, and keeps the extension.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when a parameter outside the interval needs a curve that is not
    /// B-spline based extended; those of the extension and the evaluation;
    /// [`SolidError::InvalidInput`] without original curve (upstream dereferences
    /// `NULL`).
    pub fn evaluate_base_curve(
        &mut self,
        k: &Kernel,
        parameter: f64,
        num_derivs: usize,
    ) -> Result<Vec<Vec3>> {
        const OP: &str = OP_BASE;
        let original = self
            .original
            .as_ref()
            .ok_or_else(|| SolidError::invalid_input(OP, "no original curve"))?;

        // pick curve to use
        let mut use_extended = self.extended.is_some();

        // get curve interval
        let ivl = match &self.extended {
            Some(e) => e.natural_interval(),
            None => original.natural_interval(),
        };
        let mut parameter = parameter;

        // when parameter is not within interval
        if !ivl.contains_value(parameter, 0.0) {
            // pick parameter space tolerance
            let scaled_tol = EFF_ZERO * (1.0 + ivl.min().abs() + ivl.max().abs());

            // snap to begin point
            if parameter < ivl.min() && parameter + scaled_tol > ivl.min() {
                parameter = ivl.min();
            }

            // snap to end point
            if parameter > ivl.max() && parameter - scaled_tol < ivl.max() {
                parameter = ivl.max();
            }

            // when parameter is still outside interval
            if !ivl.contains_value(parameter, 0.0) {
                // Works better to extend the original: extending the extension
                // results in progressively smaller extensions.  [B551]
                // when curve is a BSpline
                let Some(bsc) = bspline_part(original)? else {
                    // Unable to extend non BSpline curves
                    return Err(SolidError::blend_trace(
                        OP,
                        TraceFailure::CurveNotExtendable,
                    ));
                };
                // But extend farther than requested, so that we won't have to do this too often.
                // This doubles the extension distance:
                let mut extend_param = if parameter < ivl.min() {
                    parameter - (ivl.min() - parameter)
                } else {
                    parameter + (parameter - ivl.max())
                };
                // But never do a really tiny extension: it might get snapped to the end,
                // and therefore not extended at all.  [Fillet 308]
                let len = ivl.length();
                if extend_param < ivl.min() {
                    if extend_param > ivl.min() - len / 10.0 {
                        extend_param = ivl.min() - len / 10.0;
                    }
                } else if extend_param < ivl.max() + len / 10.0 {
                    extend_param = ivl.max() + len / 10.0;
                }
                // (not upstream's G1, which keeps the tangent but not the speed: the radius law
                // read by this parameter would turn at the joint, a corner of the balls; the
                // module's Deviations)
                let extended =
                    bsc.create_extended_curve(extend_param, ContinuityType::CInfinity, true)?;
                // (upstream evaluates a NULL extension: it is always made here, the
                // parameter lies outside the original's interval)
                let extended = extended.ok_or_else(|| {
                    SolidError::invalid_input(OP, "extension parameter inside the interval")
                })?;
                self.extended = Some(extended);
                use_extended = true;
            }
        }

        // evaluate the curve (`SmCurve::Evaluate`'s default `bNonZeroTangents = TRUE`)
        match (&self.extended, use_extended) {
            (Some(e), true) => e.evaluate(parameter, num_derivs, true, true),
            _ => self
                .original
                .as_ref()
                .ok_or_else(|| SolidError::invalid_input(OP, "no original curve"))?
                .evaluate(k, parameter, num_derivs, true, true),
        }
    }
}

// ---- co-ported fillet laws ----------------------------------------------------------------

// ---- SmVariableRadiusFS -------------------------------------------------------------------

/// The variable-radius fillet solver (`SmVariableRadiusFS`): the radius follows a law
/// over the parameter of the filleted edge.
#[derive(Debug, Clone)]
pub struct VariableRadiusFs {
    /// The `SmCurveBasedFS` base.
    pub curve_based: CurveBasedFs,
    /// `m_rLaw`: the radius law (owned, as upstream deletes it with the solver).
    pub law: FilletLaw,
    /// `m_bLawOrientation`: the law runs against the edge.
    pub law_orientation: bool,
    /// `m_vLawInterval`: the edge interval the law maps.
    pub law_interval: Extent1d,
}

impl VariableRadiusFs {
    /// `SmVariableRadiusFS::GetType`.
    pub const TYPE: i64 = VARIABLE_RADIUS_FS_TYPE;

    /// `GetFilletLaw`.
    #[must_use]
    pub const fn fillet_law(&self) -> &FilletLaw {
        &self.law
    }

    /// `GetFilletLawOrientation`.
    #[must_use]
    pub const fn fillet_law_orientation(&self) -> bool {
        self.law_orientation
    }

    /// `GetFilletLawInterval`.
    #[must_use]
    pub const fn fillet_law_interval(&self) -> Extent1d {
        self.law_interval
    }

    /// `SetFilletLawInterval`.
    pub fn set_fillet_law_interval(&mut self, interval: Extent1d) {
        self.law_interval = interval;
    }

    /// `GetRadiusCornerParameters` (the fork's 6eecf04, not upstream): the edge parameters
    /// where the radius law has a corner, ascending ([`FilletLaw::corner_parameters`] over
    /// the law's interval and orientation): the law corners of WR-685.
    ///
    /// # Errors
    ///
    /// Those of [`FilletLaw::corner_parameters`].
    pub fn radius_corner_parameters(&self) -> Result<Vec<f64>> {
        self.law
            .corner_parameters(&self.law_interval, self.law_orientation)
    }

    /// `IsAtRadiusCorner` (the fork's 6eecf04): whether the point's law parameter
    /// (`m_adUserDoubles[0]`, see `SetupOffsetValues`) is at one of
    /// [`Self::radius_corner_parameters`], within `1e-9` of the law interval's size;
    /// `false` where those fail.
    #[must_use]
    pub fn is_at_radius_corner(&self, point: &TsectPnt) -> bool {
        let Ok(corners) = self.radius_corner_parameters() else {
            return false;
        };
        let tol = 1.0e-9 * (1.0 + self.law_interval.min().abs() + self.law_interval.max().abs());
        let t = point.user_doubles.first().copied().unwrap_or(f64::NAN);
        corners.iter().any(|&corner| (t - corner).abs() <= tol)
    }

    /// `GetRadiusParameter` (the fork's 6eecf04): the point's edge parameter (its law
    /// parameter, `m_adUserDoubles[0]`) where the law has corners; `None` where it has none
    /// or they fail.
    #[must_use]
    pub fn radius_parameter(&self, point: &TsectPnt) -> Option<f64> {
        match self.radius_corner_parameters() {
            Ok(corners) if !corners.is_empty() => {
                Some(point.user_doubles.first().copied().unwrap_or(f64::NAN))
            }
            _ => None,
        }
    }

    /// `SmVariableRadiusFS::GetJacobianSize`: 5.
    #[must_use]
    pub const fn jacobian_size(&self) -> usize {
        5
    }

    /// `SmVariableRadiusFS::GetSolverType`.
    #[must_use]
    pub const fn solver_type(&self) -> FilletSolverType {
        FilletSolverType::VariableRadius
    }

    /// `SmVariableRadiusFS_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        Self::TYPE
    }

    /// `"SmVariableRadiusFS_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        "SmVariableRadiusFS_TYPE"
    }

    /// `SmVariableRadiusFS::OffsetRadiiCanChange`: false only for a circular cross
    /// section with a linear law whose end radii agree within `SM_EFF_ZERO`.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] without surface generator (upstream dereferences
    /// `NULL`); those of `IsLinearLaw`.
    pub fn offset_radii_can_change(&self) -> Result<bool> {
        let mut ret = true;
        let fsg = self
            .curve_based
            .solver
            .fillet_surface_generator()
            .map(FilletSurfaceGenerator::fillet_surface_generator_type)
            .ok_or_else(|| SolidError::invalid_input(OP_VR, "no fillet surface generator"))?;
        if fsg == FilletSurfaceGeneratorType::Circular && self.law.is_linear_law()? {
            if let FilletLawKind::Linear {
                start_radius,
                end_radius,
            } = self.law.kind
            {
                if (start_radius - end_radius).abs() < EFF_ZERO {
                    ret = false;
                }
            }
        }
        Ok(ret)
    }

    /// `SmVariableRadiusFS::SetExtensionFlags`: the base-class flags, then, for a
    /// B-spline based edge curve of degree above 1 that is not a line and has no
    /// extended curve yet, the law's extended edge curve: the curve extended
    /// (`C-infinity`) by its interval length at both ends.
    ///
    /// # Errors
    ///
    /// Those of `SmFilletSolver::SetExtensionFlags` ([`FilletSolver::set_extension_flags`]
    /// on `b`, the B-rep of the edge uses); [`SolidError::InvalidInput`] without original
    /// curve or when the first extension fails (upstream then dereferences `NULL`).
    pub fn set_extension_flags(
        &mut self,
        k: &Kernel,
        b: &Brep,
        corners: &dyn ExtensionCorners,
    ) -> Result<()> {
        self.curve_based.solver.set_extension_flags(b, corners)?;
        self.extend_edge_curve(k)
    }

    /// The `SmVariableRadiusFS` part of `SetExtensionFlags`.
    fn extend_edge_curve(&mut self, k: &Kernel) -> Result<()> {
        // In order to help out computing fillet radius outside the curve boundary
        // when the filleted edge is not linear. Let's extend the edge.
        let original = self
            .curve_based
            .original
            .as_ref()
            .ok_or_else(|| SolidError::invalid_input(OP_VR, "no original curve"))?;
        let Some(bsc) = bspline_part(original)? else {
            return Ok(());
        };
        if self.law.extended_edge_curve().is_none()
            && original.degree()? > 1
            && original.is_line(k, 5, ANALYTIC_TOL)?.is_none()
        {
            // Should come in here only once.
            let ivl = original.natural_interval();
            let precise_extension = true; // Otherwise it adds another length of sIvl.
            let new_t = ivl.min() - ivl.length();
            // (status only signalled upstream; a failure leaves a NULL curve it then
            // dereferences)
            let first = ignored(bsc.create_extended_curve(
                new_t,
                ContinuityType::CInfinity,
                precise_extension,
            ))?
            .flatten()
            .ok_or_else(|| SolidError::invalid_input(OP_VR, "edge curve extension failed"))?;
            let new_t = ivl.max() + ivl.length();
            let second = ignored(first.create_extended_curve(
                new_t,
                ContinuityType::CInfinity,
                precise_extension,
            ))?
            .flatten();
            self.law.set_extended_edge_curve(second);
        }
        Ok(())
    }

    /// `SmVariableRadiusFS::SetupOffsetValues`: the law's radius at the parameter
    /// stored in the intersection point (`m_adUserDoubles[0]`) becomes both offset
    /// distances (times the orientations); returns it (`*pdOffsetDist`).
    ///
    /// # Errors
    ///
    /// Those of the law evaluation ([`FilletLaw::evaluate`]);
    /// [`SolidError::InvalidInput`] for a missing offset surface.
    pub fn setup_offset_values(&mut self, tsect_pnt: &TsectPnt) -> Result<f64> {
        // compute the radius value at this intersection point
        let t = tsect_pnt
            .user_doubles
            .first()
            .copied()
            .ok_or_else(|| SolidError::invalid_input(OP_VR, "no user doubles"))?;
        // (status ignored upstream: the values are then undefined)
        let values = self
            .law
            .evaluate(t, &self.law_interval, self.law_orientation)?;
        let [radius, _, _] = values;

        // save fillet radius and set OffsetSurface offset distances
        self.curve_based.solver.set_offsets(radius)?;
        Ok(radius)
    }
}

// ---- SmGuessSphereSolveENFO ---------------------------------------------------------------

/// The sphere/plane solve of a fillet point at a given distance from a known point
/// (`SmGuessSphereSolveENFO`, file-local): its `SmFilletSphereSolveENFO` base is
/// [`FilletSphereSolveEnfo`] of unit `blend.fillet_solver_p1`, which holds the solver.
/// Its `Evaluate` belongs to unit `blend.fillet_standard_solver_p2`.
pub struct GuessSphereSolve<'a> {
    /// The `SmFilletSphereSolveENFO` base.
    pub base: FilletSphereSolveEnfo<'a>,
}

impl<'a> GuessSphereSolve<'a> {
    /// `SmGuessSphereSolveENFO(crSphereCenter, dSphereRadius, crFilletSolver)`: the
    /// base constructor (the plane starts as the sphere, not adjusting).
    pub fn new(
        sphere_center: Point3,
        sphere_radius: f64,
        solver: &'a mut dyn FilletSolverOps,
    ) -> Self {
        Self {
            base: FilletSphereSolveEnfo::new(sphere_center, sphere_radius, solver),
        }
    }
}
