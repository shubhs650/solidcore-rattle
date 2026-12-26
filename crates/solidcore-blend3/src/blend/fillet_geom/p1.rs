// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_geom::p1::*;
pub(crate) use ::solidcore_blend2::blend::fillet_geom::p1::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::math::det;
use std::collections::BTreeMap;

use crate::blend::fillet_classification::FilletClassObject;
use crate::blend::fillet_corner::p3::{FilletCorner, FilletExecutiveData};
use crate::blend::fillet_custom_solver::{ConstantRadiusAssistedFs, OffsetSurface};
use crate::blend::fillet_solver::p1::{FilletSolver, FilletSolverOps};
use crate::curve::curve::p1::GlobalPointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::blend::{BlendFailure, FilletSetUp};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p1::line_line_closest_point;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{ObjectKind, SolutionArray, SolutionObject};
use crate::geom::tol::{approx_tol3d, zone_tol3d, USE_DEFAULT};
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::nurbs::math::CPoint;
use crate::surface::surface::p1::{cache_tolerances, make_surface_cache};
use crate::surface::surface::p2::PointIntersection;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edge::{self as edge_unit, set_interval};
use crate::topology::edgeuse::p1::{self as eu1, face as edgeuse_face, mate, primary_edgeuse};
use crate::topology::edgeuse::p2::{evaluate_binormal_step_off, StepOffOptions};
use crate::topology::face::p1::calculate_uv_domain_from_uv_trim_curves;
use crate::topology::face::p2 as face2;
use crate::topology::vertex::vertexuses;
use crate::topology::vertexuse as vertexuse_unit;
use crate::topology::{
    Brep, EdgeId, Edgeuse, EdgeuseId, EdgeuseOwner, FaceId, RegionId, ShellId, VertexId,
    VertexuseId, VertexuseOwner,
};

pub(crate) use crate::blend::ids::{
    FilStatus, FilletCornerType, FilletErrorType, FilletGeomId, FilletVertexType,
};
/// `SM_ERR_BAD_INTERSECTIONS`.
pub(crate) use crate::error::SM_ERR_BAD_INTERSECTIONS;

/// How the fillet geometry calculators reach the `SmFilletCorner` a [`FilletCornerId`]
/// names (upstream's `GetFilletCorner()` pointer, dereferenced) and the executive
/// members a corner reads (`GetExtendedSurface`).
///
/// [`CornerLookup::default`] is a caller without an executive (a standalone entry
/// point): an empty corner table and an empty extended-surface map.
#[derive(Debug, Clone, Copy, Default)]
pub struct CornerLookup<'c> {
    /// The executive's corner table (`m_vFilletCorners`), indexed by the id (`id.0`);
    /// `None`: the caller has none.
    pub table: Option<&'c [FilletCorner]>,
    /// The corner whose method is running and its id (`SmFilletCorner::CalcCornerVertGeom`
    /// / `CalcCornerEdgeGeom` on its own vertices and edges, while it is borrowed out of
    /// any table): an id equal to it resolves to it before the table.
    pub this: Option<(Option<FilletCornerId>, &'c FilletCorner)>,
    /// The executive's members the corners read; `None`: the caller has none.
    pub exec: Option<&'c FilletExecutiveData>,
}

impl<'c> CornerLookup<'c> {
    /// The executive's corner table `corners`, without executive data.
    #[must_use]
    pub const fn table(corners: &'c [FilletCorner]) -> Self {
        Self {
            table: Some(corners),
            this: None,
            exec: None,
        }
    }

    /// Only the running corner `corner` (with its id `id`) and the executive data it
    /// reads: another corner's id is `SM_ERR_NULL_POINTER` (upstream's corner methods
    /// only reach their own vertices and edges).
    #[must_use]
    pub const fn of_corner(
        id: Option<FilletCornerId>,
        corner: &'c FilletCorner,
        exec: &'c FilletExecutiveData,
    ) -> Self {
        Self {
            table: None,
            this: Some((id, corner)),
            exec: Some(exec),
        }
    }

    /// Lookup backed by [`FilletExecutiveData::corners`] (`SmFilletExecutive` routines).
    #[must_use]
    pub const fn of_executive(exec: &'c FilletExecutiveData) -> Self {
        Self {
            table: None,
            this: None,
            exec: Some(exec),
        }
    }

    /// Not upstream (#32020): whether one of the table's corners is an End at `vertex`.
    #[must_use]
    pub fn end_at(&self, vertex: VertexId) -> bool {
        self.table.is_some_and(|corners| {
            corners.iter().any(|c| {
                c.vertex == Some(vertex)
                    && c.blend
                        .is_some_and(crate::blend::blend_corner::BlendCorner::is_end)
            })
        })
    }

    /// The corner `id` (`GetFilletCorner()`, dereferenced).
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` for an id neither the running corner nor in the table (a
    /// caller without a corner store holds an empty table).
    pub fn corner(&self, id: FilletCornerId) -> Result<&'c FilletCorner> {
        if let Some((this_id, this)) = self.this {
            if this_id == Some(id) {
                return Ok(this);
            }
        }
        if let Some(exec) = self.exec {
            if let Some(c) = exec.corners.get(&id) {
                return Ok(c);
            }
        }
        // upstream dereferences the corner pointer; one this caller cannot resolve is
        // the NULL its NER would return for
        self.table
            .and_then(|table| usize::try_from(id.0).ok().and_then(|i| table.get(i)))
            .ok_or_else(|| broken_link(OP_CORNER, CORNER_NOT_RECORDED))
    }

    /// `pCorner->GetExtendedSurface(pOriginalFace)`
    /// ([`FilletCorner::extended_surface`]): the extended surface the executive holds
    /// for `face`, `None` when it has none.
    ///
    /// # Errors
    ///
    /// None: a caller without executive data holds an empty map (`None` for every
    /// face).
    pub fn extended_surface(
        &self,
        corner: &FilletCorner,
        face: FaceId,
    ) -> Result<Option<&'c Surface>> {
        match self.exec {
            Some(exec) => Ok(corner.extended_surface(exec, face)),
            // a caller without an executive holds an empty m_vExtendedSurfacesMap
            None => Ok(None),
        }
    }
}

/// Methods of [`FilletGeom`] that need more than its own crate has.
pub trait FilletGeomInBlend3: Sized {
    fn new(
        k: &Kernel,
        solver: Option<(FilletSolverId, &FilletSolver)>,
        geom_type: FilletGeomType,
    ) -> Result<Self>;
    fn offset_surface<'a>(
        &'a self,
        rail_index: usize,
        solver: Option<&'a FilletSolver>,
    ) -> Result<Option<&'a OffsetSurface>>;
}

impl FilletGeomInBlend3 for FilletGeom {
    /// `SmFilletGeom(pFilletSolver, eType)` (CO-PORTED from `blend.fillet_geom_p5`):
    /// no rails, curves or surface, unprocessed; with a solver, copies of its offset
    /// surfaces. The solver is its `SmFilletSolver` base (the constructor reads only
    /// `GetSurface(i)`), so any solver class passes its base.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] from copying a solver offset surface
    /// (`SmOffsetSurface::Copy`); any other failed copy leaves that slot `None`.
    fn new(
        k: &Kernel,
        solver: Option<(FilletSolverId, &FilletSolver)>,
        geom_type: FilletGeomType,
    ) -> Result<Self> {
        let mut off_surfs = [None, None];
        for (slot, i) in off_surfs.iter_mut().zip(0..2usize) {
            if let Some((_, fs)) = solver {
                *slot = match fs.surface(i)?.map(|slot| &slot.surface) {
                    // SmOffsetSurface::Copy() returns an SmSurface*, not SmOffsetSurface*;
                    // its status is ignored, so a failed copy leaves NULL
                    Some(off_srf) => match offset_surface_copy(k, off_srf) {
                        Ok(new_surf) => Some(new_surf),
                        Err(e) if e.is_unported_or_cancelled() => return Err(e),
                        Err(_) => None,
                    },
                    None => None,
                };
            }
        }
        Ok(Self {
            geom_type,
            solver: solver.map(|(id, _)| id),
            rails: [None, None],
            other_rails1: Vec::new(),
            other_rails2: Vec::new(),
            center_line_curve: None,
            fillet_surface: None,
            off_surfs,
            orientations: [0.0, 0.0],
            deviations: [0.0, 0.0],
            capped: [false, false],
            need_split: false,
            status: FilStatus::Unprocessed,
            edges: Vec::new(),
            vertices: Vec::new(),
            ref_eus: Vec::new(),
            side_eus: Vec::new(),
            exact_class: false,
        })
    }

    /// `GetOffsetSurface(lRailIndex)`: this geometry's offset surface for the rail,
    /// else the solver's (`SmFilletSolver::GetSurface`, read from the co-ported
    /// `solver`, the geometry's [`FilletSolver`]).
    ///
    /// # Errors
    ///
    /// [`BlendFailure::FilletSetUpInvalid`] ([`FilletSetUp::RailOffsetSurface`],
    /// `SM_ERR_NULL_POINTER`) when the fallback is needed and the caller passed no
    /// `solver` (upstream dereferences `NULL`); [`SolidError::InvalidInput`] for a rail
    /// index past the two rails (upstream reads out of bounds).
    fn offset_surface<'a>(
        &'a self,
        rail_index: usize,
        solver: Option<&'a FilletSolver>,
    ) -> Result<Option<&'a OffsetSurface>> {
        let own = self
            .off_surfs
            .get(rail_index)
            .ok_or_else(|| SolidError::invalid_input(OP_OFFSET, "rail index past 1"))?;
        if let Some(s) = own {
            return Ok(Some(s));
        }
        let fs = solver.ok_or_else(|| no_solver_passed(OP_OFFSET))?;
        Ok(fs.surface(rail_index)?.map(|slot| &slot.surface))
    }
}

/// `sm_FindStepoffUV`: the guess UVs for `PointOnPlaneSolve`: for each of the solver's
/// two edge uses, the point stepped off the edge along the binormal by
/// `|stepoff_dist|` at `curve_param`, dropped (closest point) onto the edge use's face
/// surface within the face's UV domain.
///
/// # Errors
///
/// A blend failure (`SM_ERR_NULL_POINTER`) for a solver without both edge
/// uses, an edge use without a face or a face without a surface; `SM_ERR` when a drop
/// finds nothing; those of the step-off evaluation and point solve.
pub fn find_stepoff_uv(
    k: &Kernel,
    brep: &mut Brep,
    solver: &ConstantRadiusAssistedFs,
    curve_param: f64,
    stepoff_dist: f64,
) -> Result<[Point2; 2]> {
    let mut uvs = [Point2::new(0.0, 0.0); 2];
    for (slot, edgeuse) in uvs.iter_mut().zip(solver.solver.edgeuses) {
        let eu = edgeuse.ok_or_else(|| broken_link(OP_STEPOFF, SOLVER_NO_EU))?;
        let face =
            edgeuse_face(brep, eu)?.ok_or_else(|| broken_link(OP_STEPOFF, SOLVER_EU_NO_FACE))?;
        face2::surface(brep, face)?
            .ok_or_else(|| broken_link(OP_STEPOFF, SOLVER_FACE_NO_SURFACE))?;
        // Step off the edge along the binormal direction
        let step = evaluate_binormal_step_off(
            k,
            brep,
            eu,
            curve_param,
            stepoff_dist.abs(),
            &StepOffOptions::default(),
        )?;
        // The step-off needs the B-rep mutably, so the face's surface (checked above,
        // in upstream's order) is borrowed again after it.
        let surface = face2::surface(brep, face)?
            .ok_or_else(|| broken_link(OP_STEPOFF, SOLVER_FACE_NO_SURFACE))?;
        let tol = solver.solver.approx_tol_3d;
        // Make the surface think that it is a standalone surface (point testing off).
        let solutions = surface.global_point_solve_point_test_off::<NoObject>(
            k,
            Some(NoObject),
            &face2::uv_domain(brep, face)?,
            SolverOperation::Minimize,
            step.point,
            zone_tol3d(k, tol),
            None,
            SolutionRequested::Single,
        )?;
        if solutions.is_empty() {
            return Err(defect(OP_STEPOFF, STEPOFF_NO_FOOT));
        }
        *slot = solution_uv(&solutions, 0);
    }
    Ok(uvs)
}

/// `sm_CreateCubicRailRailInterpolant`: a 2D (parameter space) cubic round the
/// intersection of two solvers' rails on `face`, from `start_pnt` with `start_tangent`
/// to `end_pnt` with `end_tangent`; `bulge_factor` in `[0, 1]` sets how far towards the
/// intersection its handles go (bigger is sharper). The curve itself is
/// [`cubic_rail_rail_curve`]. `hold_end_radii` is passed to `RailRailIntersect` (the
/// fork's `bHoldEndRadii`, tangency-labs/smlib@465b62b; `true` is upstream).
///
/// # Errors
///
/// Those of `SmFilletSolver::FindIndexOfRailOnFace` and `RailRailIntersect`
/// ([`SolidError::Unported`] at its `SmTemporaryRadiusChange`,
/// `blend.fillet_executive_p2`); a blend failure (`SM_ERR_NULL_POINTER`) for a
/// rail index past the solver's two edge uses, a missing edge use or vertex use (all
/// dereferenced unchecked upstream); `SM_ERR` when the rails do not intersect; those of
/// the angle computations and [`BSplineCurve::create_canonical`].
pub fn create_cubic_rail_rail_interpolant(
    k: &Kernel,
    brep: &mut Brep,
    fil_solver1: &mut dyn FilletSolverOps,
    fil_solver2: &mut dyn FilletSolverOps,
    face: FaceId,
    corner_vert: VertexId,
    start_pnt: Point3,
    start_tangent: Vec3,
    end_pnt: Point3,
    end_tangent: Vec3,
    bulge_factor: f64,
    hold_end_radii: bool,
) -> Result<BSplineCurve> {
    const OP: &str = "blend::fillet_geom::p1::create_cubic_rail_rail_interpolant";
    let solver_edgeuse = |fs: &FilletSolver, i: usize| {
        fs.edgeuses
            .get(i)
            .copied()
            .flatten()
            .ok_or_else(|| broken_link(OP, RAIL_INDEX_NO_EU))
    };
    // First, calculate the intersection of two rails
    let rail_index = fil_solver1
        .solver()
        .find_index_of_rail_on_face(brep, Some(face))?;
    let other_rail_index = fil_solver2
        .solver()
        .find_index_of_rail_on_face(brep, Some(face))?;
    // Derive guess uv point here
    let mut eu = solver_edgeuse(fil_solver1.solver(), rail_index)?;
    let eu_vertex = |brep: &Brep, eu: EdgeuseId| -> Result<(VertexuseId, Option<VertexId>)> {
        let vu = eu1::vertexuse(brep, eu)?.ok_or_else(|| broken_link(OP, EU_NO_VU))?;
        Ok((vu, vertexuse_unit::vertex(brep, vu)?))
    };
    if eu_vertex(brep, eu)?.1 != Some(corner_vert) {
        eu = solver_edgeuse(fil_solver2.solver(), other_rail_index)?;
    }
    let (vu, _) = eu_vertex(brep, eu)?;
    // ComputeUVPoint(sUVGuess) with its default bOKToMakeUVTrimCurve = TRUE; its status
    // is ignored upstream, so a failure leaves SmPoint2d()'s undefined point;
    // fork 9b7cd48 passes this on (SER)
    let uv_guess = vertexuse_unit::compute_uv_point(k, brep, vu, true)?;

    let mut tsect_pnt1 = TsectPnt::default();
    let mut tsect_pnt2 = TsectPnt::default();
    let found_intersection = FilletSolver::rail_rail_intersect(
        fil_solver1,
        fil_solver2,
        k,
        Some(&mut *brep),
        uv_guess,
        rail_index,
        other_rail_index,
        &mut tsect_pnt1,
        &mut tsect_pnt2,
        hold_end_radii,
    )?;
    if !found_intersection {
        return Err(
            Failure::new(OP, BlendFailure::RailCrossingNotConverged { face })
                .at(EntityRef::Face(face))
                .into_error(),
        );
    }
    let rail_srf = match rail_index {
        0 => SrfIndex::First,
        1 => SrfIndex::Second,
        _ => return Err(broken_link(OP, RAIL_INDEX_PAST)),
    };
    // SmPoint2d to SmPoint3d: z = 0
    let uv_pnt = Point3::from(tsect_pnt1.uv_pos(rail_srf));

    cubic_rail_rail_curve(
        start_pnt,
        start_tangent,
        end_pnt,
        end_tangent,
        uv_pnt,
        bulge_factor,
    )
}

/// `sm_ExamineNFixFilletGeoms`: at an Nx2 tangent corner where the rails of two
/// adjacent fillets (`geom1` at its start or end, `geom2` likewise) fail to meet at
/// the fillet vertices `start_fv` and `end_fv`, copies the boundary control-point row
/// of the fillet surface that does meet them (within `dist_tol`) onto the one that
/// does not (reversed when the surfaces run in opposite directions; end points only
/// when the rows differ in length) and rebuilds the adjusted surface's rails as its
/// iso-curves. Only cubic-or-higher B-spline fillet surfaces are examined; nothing is
/// done when neither surface needs adjusting. Not upstream (#23151): a round kept as its
/// definition needs none either where both vertices lie on it within `dist_tol`, inside
/// its domain: the shared section then runs across it.
///
/// # Errors
///
/// `solvers` are the two geometries' fillet solvers (`GetFilletSolver()`), used on the
/// adjusting path for the offset surface each rebuilt rail is dropped onto. The same
/// geometry may be passed twice (`SmFilletEdge::CalcCrossSection` does so for a closed
/// loop).
///
/// # Errors
///
/// A blend failure (`SM_ERR_NULL_POINTER`) for a geometry without a fillet
/// surface or rails, or, on the adjusting path, a solver without the rail's offset
/// surface (upstream dereferences them); [`BlendFailure::FilletSetUpInvalid`]
/// ([`FilletSetUp::RailOffsetSurface`], `SM_ERR_NULL_POINTER`) when the adjusting path
/// needs a solver the caller did not pass in `solvers`; `SM_ERR` when both surfaces
/// need adjusting and one does not hold both vertices; those of the rail drop onto the solver's offset surface
/// (`SmSurface::DropCurve`, unit `intersect.surface_drop_lib_p3`; a failed drop only
/// skips the rail, [`SolidError::Unported`] propagates).
pub fn examine_n_fix_fillet_geoms(
    k: &Kernel,
    fb: &mut FilletBrep,
    geom1: FilletGeomId,
    at_start_of_geom1: bool,
    geom2: FilletGeomId,
    at_start_of_geom2: bool,
    start_fv: VertexId,
    end_fv: VertexId,
    dist_tol: f64,
    solvers: [Option<&mut ConstantRadiusAssistedFs>; 2],
) -> Result<()> {
    let [solver1, solver2] = solvers;
    examine_n_fix_fillet_geoms_with_solvers(
        k,
        fb,
        geom1,
        at_start_of_geom1,
        geom2,
        at_start_of_geom2,
        start_fv,
        end_fv,
        dist_tol,
        [solver1.map(|s| &s.solver), solver2.map(|s| &s.solver)],
    )
    .map(|_| ())
}

/// [`examine_n_fix_fillet_geoms`] with the geometries' `SmFilletSolver` bases
/// (`GetFilletSolver()`, resolved by the caller; the same solver may be passed twice).
/// The rebuilt rail is dropped onto a copy of the solver's offset surface with its
/// offset distance set to `0` (upstream sets it on the solver's surface and restores it
/// after the drop, which itself runs on a copy here).
///
/// Returns the round the shared section runs across short of its end, if there is one
/// (not upstream, #23151): a round kept as its definition that holds both vertices away
/// from its end row. It is not adjusted; its trim there is the section lifted onto it
/// ([`crate::blend::blend_corner::proved_trim::lifted_trim`]), which the caller makes.
///
/// # Errors
///
/// As [`examine_n_fix_fillet_geoms`]; `Unsupported` where the section runs across one
/// round and is not the other's end row either.
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn examine_n_fix_fillet_geoms_with_solvers(
    k: &Kernel,
    fb: &mut FilletBrep,
    geom1: FilletGeomId,
    at_start_of_geom1: bool,
    geom2: FilletGeomId,
    at_start_of_geom2: bool,
    start_fv: VertexId,
    end_fv: VertexId,
    dist_tol: f64,
    solvers: [Option<&FilletSolver>; 2],
) -> Result<Option<FilletGeomId>> {
    // the round the shared section runs across, short of its end
    let mut crossed = None;
    let start_pnt = fb.vertex_point(start_fv)?;
    let end_pnt = fb.vertex_point(end_fv)?;

    let geoms = [geom1, geom2];
    let at_start_of_geom = [at_start_of_geom1, at_start_of_geom2];

    // check state - only high degree bspline surfaces can be examined
    {
        let surface1 = fb
            .geom(geom1)?
            .fillet_surface(None)?
            .ok_or_else(|| broken_link(OP_EXAMINE, GEOM_NO_SURFACE))?;
        let surface2 = fb
            .geom(geom2)?
            .fillet_surface(None)?
            .ok_or_else(|| broken_link(OP_EXAMINE, GEOM_NO_SURFACE))?;
        if surface1.degree_with_nurb(k, SurfParamType::U)? < 3
            || surface2.degree_with_nurb(k, SurfParamType::U)? < 3
            || !surface1.is_kind_of(BSplineSurface::TYPE)?
            || !surface2.is_kind_of(BSplineSurface::TYPE)?
        {
            // Can only fix non-analytic nurb fillets
            return Ok(crossed);
        }
    }

    // Determine which fillet surface need be adjusted
    let mut adjust_surf = [true, true];
    let mut orient = [OrientType::Same, OrientType::Same];
    // the corners of each surface's end row the two vertices are matched with
    let mut matched = [[Point2::new(0.0, 0.0); 2]; 2];

    // iter each Surface
    for ((((&geom, &at_start), adjust), orient_i), matched_i) in geoms
        .iter()
        .zip(&at_start_of_geom)
        .zip(adjust_surf.iter_mut())
        .zip(orient.iter_mut())
        .zip(matched.iter_mut())
    {
        let surface = fb
            .geom(geom)?
            .fillet_surface(None)?
            .ok_or_else(|| broken_link(OP_EXAMINE, GEOM_NO_SURFACE))?;
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let (uv1, uv2) = if at_start {
            (domain.evaluate(0.0, 0.0), domain.evaluate(0.0, 1.0))
        } else {
            (domain.evaluate(1.0, 0.0), domain.evaluate(1.0, 1.0))
        };

        let pnt1 = surface.evaluate_point(k, uv1)?;
        let pnt2 = surface.evaluate_point(k, uv2)?;
        let mut start_dist = start_pnt.distance(pnt1);
        let dist2 = start_pnt.distance(pnt2);
        let end_dist;
        // the corner of the end row each vertex is matched with
        let (start_uv, end_uv);
        if start_dist < dist2 {
            end_dist = end_pnt.distance(pnt2);
            (start_uv, end_uv) = (uv1, uv2);
        } else {
            start_dist = dist2;
            end_dist = end_pnt.distance(pnt1);
            *orient_i = OrientType::Opposite;
            (start_uv, end_uv) = (uv2, uv1);
        }
        *matched_i = [start_uv, end_uv];

        if start_dist < dist_tol && end_dist < dist_tol {
            *adjust = false;
        } else if matches!(surface.kind(), SurfaceKind::ProceduralBlend(_)) {
            // Not upstream (#23151): a round by its definition that holds both vertices is
            // not adjusted either. Two rounds meeting at a slight angle `a` share the first
            // one's section (a Join over the second, `blend_corner::join_gap`): the second
            // round's own end row stands its reach times `sin a` from that section along
            // its rail on the face they share, while the section lies on its surface to
            // second order in `a`. The section is then a curve across the round, lifted
            // onto it and proved against the edge by the cross section's step; moving the
            // end row onto it would move the round off its definition by the first-order
            // distance.
            if holds_both(
                k,
                surface,
                [(start_pnt, start_uv), (end_pnt, end_uv)],
                dist_tol,
            )? {
                *adjust = false;
                crossed = Some(geom);
            }
        }
    }

    let [adjust0, adjust1] = adjust_surf;
    if (crossed.is_some() && (adjust0 || adjust1)) || (adjust0 && adjust1) {
        // Not upstream (solidcraft#36730): where both surfaces hold both vertices, the section
        // runs across both, short of either's end row: two rounds meeting at a slight angle,
        // each with a vertex at its own end (a small round along a chamfer that turns by a
        // fraction of a degree where its edge runs on into an arc). Neither end row moves. The
        // section is drawn on one and lifted onto the other, proved within the tolerance.
        let mut both = geom1 != geom2;
        for (&geom, uv) in geoms.iter().zip(matched) {
            let surface = fb
                .geom(geom)?
                .fillet_surface(None)?
                .ok_or_else(|| broken_link(OP_EXAMINE, GEOM_NO_SURFACE))?;
            let [start_uv, end_uv] = uv;
            both = both
                && holds_both(
                    k,
                    surface,
                    [(start_pnt, start_uv), (end_pnt, end_uv)],
                    dist_tol,
                )?;
        }
        if both {
            return Ok(crossed.or(Some(geom2)));
        }
    }
    if crossed.is_some() && (adjust0 || adjust1) {
        // the section is the end row of neither round: there is no row to share
        return Err(SolidError::Unsupported {
            operation: OP_EXAMINE,
            reason: "two rounds that meet at a corner apart by more than the tolerance: \
                     the section they would share is the end of neither",
        });
    }
    if !adjust0 && !adjust1 {
        // Nothing need to be adjusted
        return Ok(crossed);
    }
    if adjust0 && adjust1 {
        // Can not adjust both surfaces
        return Err(defect(OP_EXAMINE, BOTH_NEED_ADJUSTING));
    }

    // Copy one row of control points from the 'good' fillet to the 'bad' fillet.
    let (to_geom, to_at_start, from_geom, from_at_start) = if adjust0 {
        (geom1, at_start_of_geom1, geom2, at_start_of_geom2)
    } else {
        (geom2, at_start_of_geom2, geom1, at_start_of_geom1)
    };
    let from_row: Vec<CPoint>;
    {
        let from_surface = fb
            .geom_mut(from_geom)?
            .fillet_surface_mut(None)?
            .ok_or_else(|| broken_link(OP_EXAMINE, GEOM_NO_SURFACE))?;
        let Some(bs) = b_spline_net_mut(from_surface) else {
            return Ok(crossed);
        };
        let gw = bs.get_or_create_gw_nurb()?;
        let row_index = if from_at_start { 0 } else { gw.n() };
        from_row = gw.row(row_index)?.to_vec();
    }
    {
        let to_surface = fb
            .geom_mut(to_geom)?
            .fillet_surface_mut(None)?
            .ok_or_else(|| broken_link(OP_EXAMINE, GEOM_NO_SURFACE))?;
        // Not upstream (#17015): a blend by its definition takes the row on a copy, whose
        // net's distance from the definition is proved again before it replaces the blend.
        // The row moves the net's end by about the gap the join closes, so the old bound
        // no longer holds; the copy keeps the larger of the old bound and the proved one, and
        // a net not proved within the fillet's tolerance (`dist_tol`, the gap this join
        // allows) is refused, never kept with a bound it does not meet.
        if let SurfaceKind::ProceduralBlend(pb) = to_surface.kind_mut() {
            let mut edited = (**pb).clone();
            write_end_row(&mut edited.net, &from_row, to_at_start, orient)?;
            let bound = pb.bound();
            // (a net not proved within the tolerance is the join's refusal; any other
            // failure of the proof, a cancel among them, is passed on as it is)
            let Some(proved) =
                crate::blend::fillet_section::recertify::rebound(k, &edited, dist_tol.max(bound))?
            else {
                return Err(SolidError::Unsupported {
                    operation: OP_EXAMINE,
                    reason: "two rounds that meet at a corner apart by more than the tolerance: \
                             joining them moves a round off its definition",
                });
            };
            edited.def.bound = bound.max(proved);
            **pb = edited;
        } else {
            let Some(bs) = b_spline_net_mut(to_surface) else {
                return Ok(crossed);
            };
            write_end_row(bs, &from_row, to_at_start, orient)?;
        }
    }

    // Recreate rail curves
    let adjust_fg = to_geom;
    // pAdjustFG->GetFilletSolver()
    let [solver1, solver2] = solvers;
    let adjust_solver = if adjust0 { solver1 } else { solver2 };
    let (surf_domain, rails) = {
        let g = fb.geom(adjust_fg)?;
        let surface = g
            .fillet_surface(None)?
            .ok_or_else(|| broken_link(OP_EXAMINE, GEOM_NO_SURFACE))?;
        (surface.natural_uv_domain_with_nurb(k)?, g.rails)
    };

    for (kk, rail) in rails.into_iter().enumerate() {
        let rail = rail.ok_or_else(|| broken_link(OP_EXAMINE, GEOM_NO_RAIL))?;
        let iso_parameter = if kk == 1 {
            surf_domain.max().y
        } else {
            surf_domain.min().y
        };

        // Produce iso-curve for rail
        let iso = {
            let surface = fb
                .geom(adjust_fg)?
                .fillet_surface(None)?
                .ok_or_else(|| broken_link(OP_EXAMINE, GEOM_NO_SURFACE))?;
            surface.create_iso_parametric_curve(
                k,
                SurfParamType::V,
                iso_parameter,
                0.0,
                None,
                false,
            )?
        };
        // pRail->SetCurve(pIsoCrv, TRUE): the old curve is deleted and the change
        // notification clears the edge uses' UV trim curves and cached gaps
        set_rail_curve(fb.brep_mut(), rail, iso.curve)?;

        // Project the new curve onto the surface of the original brep
        drop_rail_onto_offset_surface(k, fb, adjust_solver, kk, rail, dist_tol)?;
    }

    Ok(crossed)
}

/// The tail of `sm_ExamineNFixFilletGeoms` for one rebuilt rail: drops the rail's new
/// curve onto the solver's offset surface for that rail with its offset distance set to
/// `0` and, when the drop yields one UV curve, makes it the rail's mate edge use's UV
/// curve.
///
/// `adjust_solver` is the adjusted geometry's `GetFilletSolver()`; upstream dereferences
/// it (and `GetSurface(k)` with `NER`) without a null check, so a missing solver or
/// offset surface is `SM_ERR_NULL_POINTER`.
fn drop_rail_onto_offset_surface(
    k: &Kernel,
    fb: &mut FilletBrep,
    adjust_solver: Option<&FilletSolver>,
    rail_index: usize,
    rail: EdgeId,
    dist_tol: f64,
) -> Result<()> {
    let solver = adjust_solver.ok_or_else(|| no_solver_passed(OP_EXAMINE))?;
    // SmFilletSolver::GetSurface(k); NER(pOffsetSurf). The offset distance is set to
    // 0 on a copy (upstream sets it on the solver's surface and restores it below).
    let mut offset_surf = solver
        .surface(rail_index)?
        .ok_or_else(|| broken_link(OP_EXAMINE, SOLVER_NO_OFFSET_SURFACE))?
        .surface
        .clone();
    let offset_surf = &mut offset_surf;
    offset_surf.set_offset_distance(0.0);

    // Drop the 3d curve onto the surface
    let iso_crv = fb
        .brep()
        .edge(rail)?
        .curve
        .as_ref()
        .ok_or_else(|| broken_link(OP_EXAMINE, REBUILT_RAIL_NO_CURVE))?;
    let domain = offset_natural_uv_domain(offset_surf);
    let drop = offset_surface_drop_curve(
        k,
        offset_surf,
        &domain,
        iso_crv,
        &iso_crv.natural_interval(),
        // the double converts to DropCurve's SmApproxTol3d parameter
        approx_tol3d(k, dist_tol),
    );
    let uv_curves = match drop {
        // the sampled max distance and the deviation are not used
        Ok((_max_dist_to_surf, _deviation, uv_curves)) => uv_curves,
        Err(e) if e.is_unported_or_cancelled() => return Err(e),
        // if (eStatus != SM_SUCCESS) continue
        Err(_) => return Ok(()),
    };

    // Will replace the original UV-curve when we have only one result
    if let Ok([uv_curve]) = <[Curve; 1]>::try_from(uv_curves) {
        // upstream dereferences the primary edge use and its mate unchecked
        let prim_eu = primary_edgeuse(fb.brep(), rail)?
            .ok_or_else(|| broken_link(OP_EXAMINE, FE_NO_PRIMARY_EU))?;
        let mate_eu =
            mate(fb.brep(), prim_eu)?.ok_or_else(|| broken_link(OP_EXAMINE, EU_NO_MATE))?;
        // SetUVCurve(pUVCurve) with its defaults (bDeleteOldCurve = FALSE, bDbgWarnLeaks =
        // TRUE); upstream then deletes the curve it replaced
        fb.set_edgeuse_uv_curve(mate_eu, Some(uv_curve), false, true)?;
    }
    Ok(())
}
