// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_intersector` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_intersector::*;
pub(crate) use ::solidcore_blend2::blend::fillet_intersector::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
pub(crate) use skin_bound::round_within_radius;

use crate::blend::fillet_custom_solver::{offset_evaluate_1st, ConstantRadiusAssistedFs};
use crate::blend::fillet_geom::p1::{set_rail_curve, FilletBrep, FilletGeomId};
use crate::blend::fillet_solver::p1::{compute_uv_vectors, FilletSolver};
use crate::blend::fillet_solver::p3::StepSolveOutcome;
use crate::blend::fillet_standard_solver::p1::FilletLaw;
use crate::blend::law_corners::LawCornerPieces;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p3::PointSolveOptions;
use crate::curve::curve::Curve;
use crate::curve::hermite_curve::HermiteCurve;
use crate::error::blend::{BlendFailure, SolverFailure, TraceFailure};
use crate::error::Failure;
use crate::error::{Result, SolidError};
use crate::geom::certified::above;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::geom_utility::p1::line_closest_point;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::SolutionObject;
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{sqrt, Point3, Vec3};
use crate::intersect::adv_surface_intersector::AdvSurfaceIntersector;
use crate::intersect::surface_intersector::p1::{
    IntersectionPointType, SpanAccuracy, SrfIndex, SurfaceIntersector, TsectId, TsectPnt,
};
use crate::intersect::surface_intersector::p2::TsectCurves;
use crate::intersect::surface_intersector::p3::NextPoint;
use crate::intersect::surface_intersector::p4::{
    do_law_intersection_with, do_point_intersection_with, IntersectionCurve, IntersectorVirtuals,
    LawIntersectionOptions, PointIntersectionOptions,
};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{max2, max4, min2, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::math::gamma;
use crate::offset::construction::bernstein::Binomials;
use crate::query::distance_bound::BezierPatches;
use crate::surface::surface::p2::{drop_vectors, TsectCurveType};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{edge, EdgeId};
use skin_bound::{Ball, BallFamily, SpanProofs};

// ---- co-ported enums ------------------------------------------------------------------------

/// The filleting status `SmFilStatus` is unit `blend.fillet_geom_p1`'s
/// [`FilStatus`] (one type per class).
pub(crate) use crate::blend::fillet_geom::p1::FilStatus;

/// The `SmFilletSolver` members `SmFilletIntersector` reaches through the
/// co-ported constant-radius solver, delegated to the base ([`FilletSolver`], unit
/// `blend.fillet_solver_p1`). The fillet geometry handle is a [`FilletGeomId`] of the
/// pseudo B-rep the geometry writes go to (`blend.fillet_geom_p1`).
impl FilletSolverOps for ConstantRadiusAssistedFs {
    type FilletGeom = FilletGeomId;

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
        // non-virtual in the base (unit blend.fillet_solver_p4); it dispatches on this
        // solver's virtuals (SetupOffsetValues, ..), so the solver itself is passed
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
        // non-virtual in the base; it calls the virtual SetupOffsetValues, which
        // SmConstantRadiusFS overrides (blend.fillet_standard_solver_p1)
        FilletSolver::compute_surface_values(k, self, uv_values, point)
    }

    fn set_surfaces_to_zero_offset(&mut self) -> Result<()> {
        self.solver.set_surfaces_to_zero_offset()
    }

    fn reload_surface_offsets(&mut self) -> Result<()> {
        self.solver.reload_surface_offsets()
    }

    fn offset_radii_can_change(&self) -> Result<bool> {
        // SmConstantRadiusFS::OffsetRadiiCanChange
        Ok(ConstantRadiusAssistedFs::offset_radii_can_change(self))
    }

    fn compute_uv_vectors(&mut self, _k: &Kernel, point: &mut TsectPnt) -> Result<()> {
        // SmFilletSolver::ComputeUVVectors reads only the intersection point
        compute_uv_vectors(point)
    }

    /// `SmConstantRadiusAssistedFS::PointOnPlaneSolve` (unit
    /// `blend.fillet_standard_solver_p2`). The intersector holds no B-rep: a solver with
    /// edge uses fails in `LoadInitialValues` ([`SolidError::InvalidInput`]).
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

    fn step_solve(
        &mut self,
        k: &Kernel,
        point: &TsectPnt,
        step_size: &mut f64,
        uv_domain1: &Extent2d,
        uv_domain2: &Extent2d,
        flags: &mut StepSolve,
        next: &mut TsectPnt,
    ) -> Result<()> {
        // non-virtual in the base; it dispatches on this solver's virtuals
        // (GetSolverType, LoadInitialValues, ...), so the solver itself is passed. The
        // flags are copied back on an error too: upstream sets them in place.
        let mut out = StepSolveOutcome::default();
        let r = FilletSolver::step_solve(
            self, k, None, point, step_size, uv_domain1, uv_domain2, next, &mut out,
        );
        flags.found_answer = out.found_good_point;
        flags.clipped = out.clipped;
        flags.boundary_hit = out.boundary_hit;
        r
    }

    fn set_status(&mut self, status: FilStatus) -> Result<()> {
        self.solver.set_status(status);
        Ok(())
    }

    fn last_fillet_geom(&self) -> Result<FilletGeomId> {
        self.solver.last_fillet_geom()
    }

    fn self_intersection_handler(&self) -> Result<Option<HandlingAlgorithmType>> {
        // the handler is the executive's member: the base reports the missing
        // executive (a NULL dereference upstream)
        self.solver.self_intersection_handler()
    }

    fn smooth_out_intersection(
        &mut self,
        k: &Kernel,
        pseudo: &mut FilletBrep,
        geom: &FilletGeomId,
        curves_3d: &mut Vec<BSplineCurve>,
        uv_curves1: &mut Vec<BSplineCurve>,
        uv_curves2: &mut Vec<BSplineCurve>,
    ) -> Result<()> {
        // FlushCurve calls this only after `self_intersection_handler` found the
        // executive's smoothing handler (without an executive that read has already
        // failed: a NULL dereference upstream), and the only smoothing handler is
        // SmMakeCurveBlendSIH: run its SmoothOutIntersection on this solver
        let handler = self.solver.executive_curve_blend_sih.ok_or_else(|| {
            SolidError::invalid_input(OP_FLUSH, "no smoothing self-intersection handler")
        })?;
        handler.smooth_out_intersection(self, k, pseudo, *geom, curves_3d, uv_curves1, uv_curves2)
    }

    fn has_surface_generator(&self) -> Result<bool> {
        // GetFilletSurfaceGenerator() != NULL
        Ok(self.solver.fillet_surface_generator().is_some())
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
    ) -> Result<(Option<Surface>, Option<LawCornerPieces>)> {
        // the virtual m_pFSG->CreateSurface(*this, pCenterLine, pCurve1, pCurve2,
        // sPnts, pSur[0], pUV1, pSur[1], pUV2, ..): the base's generator (SM_ERR for
        // the base class); it reads the solver's tolerance and GetSolverType()
        // (SM_FS_CONST_RADIUS_ASSISTED); pSur[i] = GetSurface(i), passed as copies
        let approx_tol_3d = self.solver.this_approx_tol_3d();
        let sur0 = Surface::from(self.surface(0)?.surface.clone());
        let sur1 = Surface::from(self.surface(1)?.surface.clone());
        // FlushCurve asks only after has_surface_generator, but the solver and this trait
        // method are pub: a solver built by from_parts has no generator
        let generator = self.solver.fillet_surface_generator_mut().ok_or_else(|| {
            SolidError::blend_trace(
                "blend::fillet_intersector::create_fillet_surface",
                TraceFailure::SurfaceGeneratorMissing,
            )
        })?;
        generator
            .create_surface_replacing_uv(
                k,
                approx_tol_3d,
                crate::blend::fillet_solver::p1::FilletSolverType::ConstRadiusAssisted,
                Some(center_line),
                curve1,
                curve2,
                points,
                [&sur0, &sur1],
                [uv1, uv2],
                None,
            )
            .map(|(surface, kept)| (Some(surface), kept))
    }

    fn keep_law_corner_pieces(&mut self, pieces: LawCornerPieces) -> Result<()> {
        self.solver.law_corner_pieces.push(pieces);
        Ok(())
    }

    fn skins_varying_balls(&self) -> Result<bool> {
        // a constant radius solver's ball keeps its radius
        Ok(false)
    }

    fn rail_base_surface(&self, rail: usize) -> Option<&Surface> {
        self.surface(rail)
            .ok()
            .map(crate::blend::fillet_custom_solver::OffsetSurface::base_surface)
    }

    fn rail_surface_evaluate_1st_derivatives(
        &mut self,
        k: &Kernel,
        rail: usize,
        uv: Point2,
    ) -> Result<(Point3, Vec3, Vec3)> {
        offset_evaluate_1st(k, self.surface_mut(rail)?, uv)
    }

    fn set_fillet_surface(
        &mut self,
        pseudo: &mut FilletBrep,
        geom: &FilletGeomId,
        surface: Option<Surface>,
    ) -> Result<()> {
        pseudo.geom_mut(*geom)?.set_fillet_surface(surface);
        Ok(())
    }

    fn set_center_line_curve(
        &mut self,
        pseudo: &mut FilletBrep,
        geom: &FilletGeomId,
        center_line: BSplineCurve,
    ) -> Result<()> {
        pseudo.geom_mut(*geom)?.center_line_curve = Some(Curve::from(center_line));
        Ok(())
    }

    fn set_rail_curve(
        &mut self,
        pseudo: &mut FilletBrep,
        geom: &FilletGeomId,
        rail: usize,
        curve: BSplineCurve,
    ) -> Result<()> {
        let rail_edge = geom_rail(pseudo, *geom, rail)?;
        let interval = curve.natural_interval();
        // SetCurve(curve, TRUE): the old curve is deleted and the change notification
        // clears the edge uses' UV trim curves and cached gaps; SetOwner is identity
        set_rail_curve(pseudo.brep_mut(), rail_edge, Curve::from(curve))?;
        edge::set_interval(pseudo.brep_mut(), rail_edge, &interval)
    }

    fn set_rail_mate_uv_curve(
        &mut self,
        pseudo: &mut FilletBrep,
        geom: &FilletGeomId,
        rail: usize,
        uv_curve: BSplineCurve,
    ) -> Result<()> {
        let rail_edge = geom_rail(pseudo, *geom, rail)?;
        let prim = eu1::primary_edgeuse(pseudo.brep(), rail_edge)?
            .ok_or_else(|| SolidError::invalid_input(OP_FLUSH, "rail without edge use"))?;
        let mate = eu1::mate(pseudo.brep(), prim)?
            .ok_or_else(|| SolidError::invalid_input(OP_FLUSH, "rail edge use without mate"))?;
        pseudo.set_edgeuse_uv_curve(mate, Some(Curve::from(uv_curve)), true, true)
    }
}

/// The solver members `SmMakeCurveBlendSIH::SmoothOutIntersection` reaches when this
/// solver is the intersector's own (no target B-rep: the rail faces' surfaces cannot
/// be read, [`SolidError::InvalidInput`] where upstream reads them).
impl crate::blend::fillet_solver::curve_blend_sih::SmoothingSolver for ConstantRadiusAssistedFs {
    fn original_face_has_surface(&self, _face: crate::topology::FaceId) -> Result<bool> {
        Err(SolidError::invalid_input(
            OP_FLUSH,
            "no target B-rep for the rail faces",
        ))
    }

    fn setup_offset_radius(&mut self, tsect: &TsectPnt) -> Result<f64> {
        let mut radius = 0.0;
        crate::blend::fillet_solver::p1::FilletSolverOps::setup_offset_values(
            self,
            tsect,
            Some(&mut radius),
        )?;
        Ok(radius)
    }

    fn base_natural_uv_domain(&self, rail: usize) -> Result<Extent2d> {
        Ok(own_offset_surface(&self.solver, rail)?
            .base_surface()
            // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
            .natural_uv_domain_if_built())
    }

    fn rail_surface(&self, rail: usize) -> Result<Surface> {
        Ok(Surface::from(
            own_offset_surface(&self.solver, rail)?.surface.clone(),
        ))
    }

    fn this_approx_tol_3d(&self) -> f64 {
        self.solver.approx_tol_3d
    }
}

/// `GetSurface(rail)` (an `SmOffsetSurface*`; upstream dereferences it unchecked).
fn own_offset_surface(
    solver: &FilletSolver,
    rail: usize,
) -> Result<&crate::blend::fillet_custom_solver::OffsetSurface> {
    solver
        .surface(rail)?
        .map(|slot| &slot.surface)
        .ok_or_else(|| SolidError::invalid_input(OP_FLUSH, "no offset surface"))
}
