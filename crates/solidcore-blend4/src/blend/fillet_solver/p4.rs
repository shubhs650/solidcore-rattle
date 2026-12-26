// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::p4::*;
pub(crate) use ::solidcore_blend2::blend::fillet_solver::p4::*;
pub(crate) use ::solidcore_blend3::blend::fillet_solver::p4::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::{FilletSolver, FilletSolverOps};
use super::p2::SolverErrorObject;
use crate::blend::fillet_custom_solver::OffsetSurface;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletErrorType, FilletGeomId, FilletGeomType, FilletSolverId,
};
use crate::blend::fillet_geom::p3::{NoCorners, SplitCorners};
use crate::blend::fillet_intersector::{FilletIntersector, StepSolve as StepSolveFlags};
use crate::blend::fillet_solver::p1::NoExtensionCorners;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, FilletSetUp, SolverFailure};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::TsectPnt;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::p7::drop_vectors_at;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::edgeuse::p3::{self as edgeuse_p3, BinormalOptions};
use crate::topology::{Brep, EdgeId, EdgeuseId, VertexuseId};

// =====================================================================================
// PUBLIC API: orchestration (keep the upstream control flow here; chunk bodies below)
// =====================================================================================

/// Methods of [`FilletSolver`] that need more than its own crate has.
pub trait FilletSolverInBlend4: Sized {
    fn calc_fillet_geom(
        ops: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        solvers: &[FilletSolver],
    ) -> Result<()>;
    fn calc_fillet_geom_with_context(
        ops: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        context: &mut impl FilletGeometryContext,
        error_info: &mut ErrorInfo<SolverErrorObject>,
    ) -> Result<()>;
    fn calc_fillet_geom_resolved<'a>(
        ops: &mut dyn FilletSolverOps,
        k: &'a Kernel,
        target: &'a mut Brep,
        fillets: &'a mut FilletBrep,
        solvers: GeometrySolvers<'a>,
        error_info: Option<&'a mut ErrorInfo<SolverErrorObject>>,
    ) -> Result<()>;
}

impl FilletSolverInBlend4 for FilletSolver {
    /// `CalcFilletGeom()`: the fillet geometry of the solver's sector. Collects the
    /// rail-end points of the first fillet geometry, the points at the filleted edge's
    /// G1 knots (and at the split parameter), orders them along a UV trim curve of
    /// the edge, tries an analytic (cylinder / torus) fillet, and otherwise traces the
    /// offset-surface intersection through the points (recovering from cusps), then
    /// splits the geometry when asked, finishes self-intersection patches and undoes a
    /// reversed trace. `ops` is the solver (its virtuals); `target` holds the filleted
    /// edge; `fillets` the pseudo B-rep; `geoms` resolves `m_vFilletGeoms`.
    ///
    /// # Errors
    ///
    /// Upstream's statuses (`SM_ERR`, `SM_ERR_NULL_POINTER`, the callees');
    /// [`SolidError::InvalidInput`] where upstream dereferences `NULL`;
    /// [`SolidError::Unported`] from unported callees.
    fn calc_fillet_geom(
        ops: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        solvers: &[FilletSolver],
    ) -> Result<()> {
        Self::calc_fillet_geom_resolved(
            ops,
            k,
            target,
            fillets,
            GeometrySolvers::Indexed(solvers),
            None,
        )
    }

    /// Calculate geometry using the executive's actual corner and solver context.
    ///
    /// # Errors
    /// As [`Self::calc_fillet_geom`], including actual context resolution failures.
    /// `error_info` is the executive's record its `RecordFilletError` calls note into.
    fn calc_fillet_geom_with_context(
        ops: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        context: &mut impl FilletGeometryContext,
        error_info: &mut ErrorInfo<SolverErrorObject>,
    ) -> Result<()> {
        Self::calc_fillet_geom_resolved(
            ops,
            k,
            target,
            fillets,
            GeometrySolvers::Live(context),
            Some(error_info),
        )
    }

    fn calc_fillet_geom_resolved<'a>(
        ops: &mut dyn FilletSolverOps,
        k: &'a Kernel,
        target: &'a mut Brep,
        fillets: &'a mut FilletBrep,
        solvers: GeometrySolvers<'a>,
        error_info: Option<&'a mut ErrorInfo<SolverErrorObject>>,
    ) -> Result<()> {
        crate::profile::profile_scope!(k, "blend::solver::calc_fillet_geom");
        let mut cx = Cx {
            k,
            target,
            fillets,
            solvers,
            error_info,
        };

        // :1495-1553 SetExtensionFlags, edge, curve end points, surfaces, geometry 0
        let mut st = c1_setup(ops, &mut cx)?;

        // :1582-1867 build the ordered sTsectPnts on one of the two edge uses
        for which_surf in 0..2 {
            st.tsect_pnts.clear();
            // :1587-1752 trim curve, closed test, split parameter, G1 points, rail ends
            let Some(pass) = c1_collect_points(ops, &mut cx, &mut st, which_surf)? else {
                // closed UV trim curve on the first edge use: try the other one
                continue;
            };
            if st.do_sorting {
                // :1754-1858 drop to the trim curve and insertion-sort
                c2_sort_points(ops, &mut cx, &mut st, which_surf, &pass)?;
                if st.tsect_pnts.len() > 1 {
                    break;
                }
            } else {
                // :1860-1863 both trim curves closed: sTsectPnts.Append(sAllTsectPnts)
                st.tsect_pnts.extend(pass.all.iter().copied());
            }
        }

        // From smlib#82 (WR-697): at an end its corner does not blend, a trace that stops
        // short of the edge's end runs on to it first
        c2_trace_to_edge_ends(ops, &mut cx, &mut st)?;

        // :1872-1920 no points; drop near-duplicate end points
        c2_clean_ends(ops, &mut cx, &mut st)?;

        // :1955-2011 analytic fillet (WR-669, opt-in: the round's exact class instead)
        let conic = matches!(
            ops.solver().fsg,
            Some(super::p1::FilletSurfaceGenerator::Conic)
        );
        let exact = if conic || cx.k.fixes.fillet_exact_round_classes {
            c3_exact_by_class(ops, &mut cx, &mut st)?
        } else {
            c3_try_analytic(ops, &mut cx, &mut st)?
        };
        if exact {
            return Ok(());
        }

        // :2028-2034 domains (and the intersector's surfaces)
        let surfaces = c3_trace_setup(ops, &mut cx, &mut st)?;
        {
            // :2037-2052 SmFilletIntersector sFI(..), extension distance
            let mut fi = c3_make_intersector(ops, cx.k, &st, &surfaces)?;
            // :2054-2090 trace locals, reversal at a tangent last point
            c3_trace_start(ops, &mut cx, &mut st)?;
            // :2093-2467 while (!bFoundAllPoints)
            c4_trace(ops, &mut cx, &mut st, &mut fi)?;
        }

        // :2470-2671 split, self-intersection patches, undo the reversal
        c5_post_process(ops, &mut cx, &mut st)
    }
}

/// Not upstream (WR-669, the SolidCraft fork's tangency-labs/smlib@b5f2867 and 7ac037e,
/// opt-in `fixes.fillet_exact_round_classes`): in place of the try-chain, the round's exact
/// class from its faces' kinds and placement at the first point
/// (`ClassifyExactBlend(*sTsectPnts[0])`), and its exact surface by that class
/// (`CalcExactFilletGeom(.., NULL, FALSE)`); a round of no exact class is traced. Every
/// failure is an error, not a fall-through to the trace.
fn c3_exact_by_class(
    ops: &mut dyn FilletSolverOps,
    cx: &mut Cx<'_>,
    st: &mut CalcState,
) -> Result<bool> {
    use crate::blend::fillet_exact::{calc_exact_fillet_geom, classify_exact_blend};
    if st.tsect_pnts.is_empty() {
        return Ok(false);
    }
    let tsects = st.store.snapshot(cx.fillets, &st.tsect_pnts)?;
    let Some(first) = tsects.first() else {
        return Ok(false);
    };
    let blend = classify_exact_blend(ops, cx.k, cx.target, first)?;
    calc_exact_fillet_geom(
        ops, cx.k, cx.target, cx.fillets, &blend, &tsects, None, false,
    )
}

// P4-CHUNK(C4) END

// =====================================================================================
// P4-CHUNK(C5) BEGIN: post-processing, SmFilletSolver.cpp:2470-2671
// (chunk-local imports go inside the functions: never edit the shared `use` block)
// =====================================================================================

/// :2470-2671: with one geometry and the split flag, `TopologySplit`, the rail and UV
/// curve copies, the `DropPoint` ladder, trims, the new start vertex and its rail
/// vertex uses, and the fillet surface split at the rail parameter; with several
/// geometries, `CalcCrossSection` of their cross-section edges and
/// `CalcBlendingGeom` of the blends; after a reversed trace, the rails' 3D and UV
/// curves, the centre line and the fillet surface reversed.
pub fn c5_post_process(
    ops: &mut dyn FilletSolverOps,
    cx: &mut Cx<'_>,
    st: &mut CalcState,
) -> Result<()> {
    crate::profile::profile_scope!(cx.k, "blend::solver::post_process");
    // when just one filletGeom was created (no selfIntersections), see if we are
    // required to split FG
    if ops.solver().fillet_geoms.len() == 1 && st.split_original_fillet {
        c5_split_original_fillet(ops, cx, st)?;
    }

    // when more than one filletGeom was created (self intersections; also right
    // after the split above, as upstream)
    if ops.solver().fillet_geoms.len() > 1 {
        c5_self_intersection_patches(ops, cx)?;
    }

    // when trace was reversed (due to endPoint degeneracies) - restore output trace
    // directions
    if st.trace.reverse_tracing {
        c5_undo_reversal(ops, cx)?;
    }

    // all done
    Ok(())
}

/// :2473-2587: `TopologySplit` of geometry 0, the new geometry's rails (copies of
/// the old rails and their mate UV trim curves, trimmed at the split parameter), its
/// start vertex, and the fillet surface split in two at the rail-0 parameter.
fn c5_split_original_fillet(
    ops: &mut dyn FilletSolverOps,
    cx: &mut Cx<'_>,
    st: &CalcState,
) -> Result<()> {
    use crate::nurbs::b_spline_surface::SurfParamType;

    let geom0 = st.geom0;
    let new_geom = topology_split(&*ops, cx, geom0, FilletGeomType::Default)?;
    add_fillet_geom(ops, new_geom);
    let mut split_at_param = 0.0;

    // Setup rail curves for new FilletGeom
    for mm in 0..2usize {
        split_at_param = c5_split_rail(cx, st, new_geom, mm, split_at_param)?;
    }

    // Split fillet into two
    let (sur_l, sur_r) = {
        let fillet_surface = cx
            .fillets
            .geom(geom0)?
            .fillet_surface(None)?
            .ok_or_else(|| fail(SolverFailure::FilletGeomWithoutSurface { fillet_geom: geom0 }))?;
        fillet_surface.split_at(cx.k, split_at_param, SurfParamType::U)?
    };
    // delete pFilletSurface; m_pFilletSurface = SM_CAST_PTR(SmBSplineSurface, ..)
    cx.fillets
        .geom_mut(geom0)?
        .set_fillet_surface(c5_bspline_surface_cast(sur_l));
    cx.fillets
        .geom_mut(new_geom)?
        .set_fillet_surface(c5_bspline_surface_cast(sur_r));
    Ok(())
}

/// `pFilletGeom->TopologySplit(rpNewFilletGeom, eType)`: the new geometry.
fn topology_split(
    ops: &dyn FilletSolverOps,
    cx: &mut Cx<'_>,
    geom: FilletGeomId,
    geom_type: FilletGeomType,
) -> Result<FilletGeomId> {
    // the geometry's GetFilletSolver() is this solver
    let solver_id = cx
        .fillets
        .geom(geom)?
        .fillet_solver()
        .ok_or_else(|| fail(SolverFailure::FilletGeomWithoutSolver { fillet_geom: geom }))?;
    // a standalone entry point holds no executive: no corner of any vertex
    let corners: &mut dyn SplitCorners = match &mut cx.solvers {
        GeometrySolvers::Indexed(_) => &mut NoCorners,
        GeometrySolvers::Live(context) => context.split_corners(),
    };
    cx.fillets.topology_split(
        cx.k,
        geom,
        geom_type,
        solver_id,
        ops.solver(),
        cx.target,
        corners,
    )
}
