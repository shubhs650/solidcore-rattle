// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Rail classification and rollover processing for a fillet solver.
//!
//! Upstream: `source/SMLib/src/SmFilletSolver.cpp` (5714–5822, 7161–7899).
//!
//! | Rust | Upstream |
//! |------|----------|
//! | [`FilletSolver::test_roll_over`], [`FilletSolver::test_roll_over_with_ops`] | `SmFilletSolver::TestRollOver` |
//! | [`FilletSolver::process_roll_over`], [`FilletSolver::process_roll_over_with_ops`] | `SmFilletSolver::ProcessRollOver` |
//! | [`FilletSolver::end_sections_fit_their_faces_with_ops`] | the fork's `SmFilletSolver::EndSectionsFitTheirFaces` (tangency-labs/smlib `a307480`; `p5/end_sections_fit.rs`) |
//!
//! Deviations: pseudo-B-rep objects use typed arenas and geometry uses the same
//! typed ids as the solver list. Completed mutations survive failures. Only unavailable
//! callees are stubbed; the entire caller continuation is ported, including both
//! full-rollover calls, the segment walk and topology/surface/corner updates.
//! The four-argument classification constructor calls the real `reset`
//! (`intersect.curve_class_p2`), preserving its defaults and source tolerance.
//! Internal short intervals are retained in descending order for refinement.
//! See `p5/recovery.rs` for the bounded segment-walk deviation. No recursion.
pub(crate) use ::solidcore_blend1::blend::fillet_solver::p5::*;
pub(crate) use ::solidcore_blend2::blend::fillet_solver::p5::*;
pub(crate) use ::solidcore_blend3::blend::fillet_solver::p5::*;
use crate::methods::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::p1::{FilletSolver, FilletSolverOps};
use crate::blend::fillet_classification::{FilletClassObject, LegacyClassificationObjects};
use crate::blend::fillet_geom::p1::{
    CornerLookup, FilletBrep, FilletCornerId, FilletCornerType, FilletGeomId, FilletGeomType,
};
use crate::blend::fillet_geom::p3::SplitCorners;
#[cfg(feature = "test-support")]
use crate::curve::curve::p2::OwnerChange;
use crate::error::{ignored, EntityRef, Result, SolidError};
#[cfg(feature = "test-support")]
use crate::geom::object::ObjectRef;
use crate::intersect::curve_class::p1::{CurveClassification, IntervalPosition};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::query::face::p2::{curve_on_classify, CurveOnClassifyObjects};
use crate::surface::surf_of_revolution::SurfOfRevolution;
use crate::topology::{edge, edgeuse::p1 as eu, edgeuse::p2, Brep, EdgeId, EdgeuseId};

#[path = "p5/recovery.rs"]
pub mod recovery;

#[path = "p5/end_sections_fit.rs"]
pub mod end_sections_fit;
pub use end_sections_fit::MixedEndRun;

pub(crate) mod rails_fit {
    pub(crate) use ::solidcore_blend1::blend::fillet_solver::p5::rails_fit::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_solver::p5::rails_fit::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_solver::p5::rails_fit::*;
}
#[cfg(feature = "test-support")]
pub(crate) use rails_fit::PassedCrossing;
pub(crate) use rails_fit::{
    edge_bounds_material, edge_bounds_material_linked, inside_material, is_concave_edge,
    is_knife_edge, RailsFit,
};

pub(crate) use super::p1::RailOwnership as RolloverOwnership;

/// Methods of [`FilletSolver`] that need more than its own crate has.
pub trait FilletSolverInBlend4Part2: Sized {
    fn test_roll_over(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        objects: &impl RolloverObjects,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()>;
    fn test_roll_over_with_context(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        context: &mut impl RailClassificationContext,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()>;
    fn test_roll_over_with_ops(
        solver: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        context: &mut impl RailClassificationContext,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()>;
    fn apply_end_plans_with_ops(
        solver: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        context: &mut impl RailClassificationContext,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()>;
    fn process_roll_over(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        id: FilletGeomId,
        corners: &mut dyn SplitCorners,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()>;
    #[allow(clippy::too_many_arguments)]
    fn process_roll_over_with_ops(
        solver: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        id: FilletGeomId,
        corners: &mut dyn SplitCorners,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()>;
}

impl FilletSolverInBlend4Part2 for FilletSolver {
    /// Classify both rails against their original faces, squeeze tiny end
    /// intervals, refine their classifications and process rollover. Iterates a
    /// snapshot of the solver's geometry list, as upstream does. Every entry is
    /// the geometry's actual id in the caller's pseudo-B-rep arena.
    ///
    /// # Errors
    /// Missing rails/curves/mates are invalid inputs (upstream dereferences them).
    /// Classification and unported recovery errors propagate; completed earlier
    /// changes and the caller's adjusted-corner list are retained.
    fn test_roll_over(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        objects: &impl RolloverObjects,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()> {
        self.test_roll_over_with_context(
            k,
            target,
            fillets,
            &mut LegacyRolloverContext(objects),
            adjusted_corners,
            ownership,
        )
    }

    /// Classify actual retained rails through a scoped, short-lived geometry provider.
    ///
    /// # Errors
    /// As [`Self::test_roll_over`], preserving attached partial classifications.
    fn test_roll_over_with_context(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        context: &mut impl RailClassificationContext,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()> {
        Self::test_roll_over_with_ops(
            self,
            k,
            target,
            fillets,
            context,
            adjusted_corners,
            ownership,
        )
    }

    /// Classify rails and recover rollover with the actual concrete solver's virtuals.
    /// Existing base entry points delegate to the same implementation.
    ///
    /// # Errors
    /// As [`Self::test_roll_over_with_context`], retaining each mutation before failure.
    fn test_roll_over_with_ops(
        solver: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        context: &mut impl RailClassificationContext,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()> {
        let geoms = solver.solver().fillet_geoms();
        for id in geoms {
            for ii in 0..2 {
                let rail = fillets
                    .geom(id)?
                    .rail(ii)
                    .ok_or_else(|| SolidError::invalid_input(OP, "TestRollOver: missing rail"))?;
                let curve = edge::curve(fillets.brep(), rail)?.ok_or_else(|| {
                    SolidError::invalid_input(OP, "TestRollOver: missing rail curve")
                })?;
                let interval = curve.natural_interval();
                let primary = eu::primary_edgeuse(fillets.brep(), rail)?.ok_or_else(|| {
                    SolidError::invalid_input(OP, "TestRollOver: missing primary edgeuse")
                })?;
                let mate = eu::mate(fillets.brep(), primary)?
                    .ok_or_else(|| SolidError::invalid_input(OP, "TestRollOver: missing mate"))?;
                let mut cc = CurveClassification::new(k);
                cc.reset(
                    k,
                    &ResetOptions {
                        curve: Some(context.rail_curve(rail)),
                        interval: Some(interval),
                        uv_curve: context.rail_mate_uv_curve(fillets.brep(), mate),
                        zone_tol_3d: solver.solver().approx_tol_3d,
                        ..ResetOptions::default()
                    },
                )?;
                fillets.fillet_edge_mut(rail)?.set_curve_class(Some(cc));
                let face = fillets.fillet_edge(rail)?.original_face().ok_or_else(|| {
                    SolidError::invalid_input(OP, "TestRollOver: missing original face")
                })?;
                // Install the classification before calling the fallible operation:
                // upstream leaves that object attached even when classification fails.
                fillets.with_rail_classification(rail, |pseudo, cc| {
                    context.classify(k, target, pseudo, face, cc)
                })?;
                join_intervals_on_face(fillets, rail)?;
                finish_classification(
                    solver,
                    k,
                    target,
                    fillets,
                    id,
                    ii,
                    rail,
                    &mut MissingClassification,
                )?;
            }
            context.with_split_corners(&mut |corners| {
                Self::process_roll_over_with_ops(
                    solver,
                    k,
                    target,
                    fillets,
                    id,
                    corners,
                    adjusted_corners,
                    ownership,
                )
            })?;
        }
        Ok(())
    }

    /// Not upstream: the pieces of the solver's planned end, after its trace
    /// (`Recovery::apply_end_plan`). A plan is held by its body vertex: the solver's
    /// edge use is turned between the plan and the corner topology, and from there on the
    /// rails run from the solver's vertex 0 to its vertex 1.
    ///
    /// # Errors
    /// Those of the pieces' construction; a defect for a plan at neither vertex of the solver.
    fn apply_end_plans_with_ops(
        solver: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        context: &mut impl RailClassificationContext,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()> {
        for slot in 0..2 {
            let Some(plan) = solver.solver().end_plans.get(slot).cloned().flatten() else {
                continue;
            };
            let end = usize::from(solver.solver().vertex(target, 1)? == Some(plan.at));
            if solver.solver().vertex(target, end)? != Some(plan.at) {
                return Err(SolidError::blend_null_defect(
                    OP,
                    "a planned end is at neither vertex of its solver's edge",
                ));
            }
            // the plan is an End's: its last piece ends at Q and R, a radius past the bound
            let Some(last) = recovery::planned::LastPieceEnd::of_end(solver.solver(), &plan)?
            else {
                continue;
            };
            context.with_split_corners(&mut |corners| {
                recovery::Recovery {
                    solver,
                    k,
                    target,
                    fillets,
                    corners,
                    ownership,
                }
                .apply_end_plan(end, &plan, &last)
            })?;
        }
        Ok(())
    }

    /// Process an existing pair of rail classifications. Blend patches and
    /// single-interval rails that both remain classified need no repair.
    /// `corners` resolves the type of the corner on rail 0's start vertex only when
    /// full rollover is needed; `adjusted_corners` is append-only upstream output.
    ///
    /// # Errors
    /// A missing classification or corner returns `SM_ERR_NULL_POINTER`. Unsupported
    /// full-rollover corner types return `SM_ERR`. Recovery through unavailable
    /// units returns `Unported`; invalid handles are reported by the arena.
    fn process_roll_over(
        &mut self,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        id: FilletGeomId,
        corners: &mut dyn SplitCorners,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()> {
        Self::process_roll_over_with_ops(
            self,
            k,
            target,
            fillets,
            id,
            corners,
            adjusted_corners,
            ownership,
        )
    }

    /// Process rollover through the actual concrete solver's virtual operations.
    ///
    /// # Errors
    /// As [`Self::process_roll_over`], preserving the original mutation/error order.
    #[allow(clippy::too_many_arguments)]
    fn process_roll_over_with_ops(
        solver: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        id: FilletGeomId,
        corners: &mut dyn SplitCorners,
        adjusted_corners: &mut Vec<FilletCornerId>,
        ownership: &mut impl RolloverOwnership,
    ) -> Result<()> {
        recovery::Recovery {
            solver,
            k,
            target,
            fillets,
            corners,
            ownership,
        }
        .process(id, adjusted_corners, &mut recovery::Missing)
    }
}

pub trait ClassificationOps {
    fn connect(
        &mut self,
        _k: &Kernel,
        fillets: &mut FilletBrep,
        rail: EdgeId,
        interval: usize,
        at_end: bool,
        allow_removal_of_ends: bool,
    ) -> Result<()> {
        fillets
            .fillet_edge_mut(rail)?
            .curve_class
            .as_mut()
            .ok_or_else(|| SolidError::blend_null_defect(OP, CONNECT_CLASSIFIED))?
            .connect_intervals(
                interval,
                if at_end {
                    IntervalPosition::End
                } else {
                    IntervalPosition::Start
                },
                allow_removal_of_ends,
            )
    }
    fn refine(
        &mut self,
        solver: &mut dyn FilletSolverOps,
        k: &Kernel,
        target: &mut Brep,
        fillets: &mut FilletBrep,
        _geom: FilletGeomId,
        which: usize,
        rail: EdgeId,
        small: &[usize],
    ) -> Result<()> {
        let mut classification = fillets
            .fillet_edge_mut(rail)?
            .curve_class
            .take()
            .ok_or_else(|| SolidError::blend_null_defect(OP, REFINE_CLASSIFIED))?;
        let result = super::p3::refine_rail_curve_classification_scoped_with_ops(
            solver,
            k,
            target,
            fillets,
            which,
            small,
            rail,
            &mut classification,
        );
        // The classification is detached only to share immutable rail data with
        // the callee; restore its partial writes on every return path.
        fillets.fillet_edge_mut(rail)?.curve_class = Some(classification);
        result
    }
}
pub struct MissingClassification;
impl ClassificationOps for MissingClassification {}

pub fn finish_classification(
    solver: &mut dyn FilletSolverOps,
    k: &Kernel,
    target: &mut Brep,
    fillets: &mut FilletBrep,
    geom: FilletGeomId,
    which: usize,
    rail: EdgeId,
    ops: &mut impl ClassificationOps,
) -> Result<()> {
    let small = squeeze_rail(k, fillets, rail, solver.solver().approx_tol_3d, ops)?;
    // Refinement is warning-only upstream, but retain its completed mutations
    // and propagate an unavailable implementation rather than faking success.
    ignored(ops.refine(solver, k, target, fillets, geom, which, rail, &small))?;
    Ok(())
}

pub fn squeeze_rail(
    k: &Kernel,
    fillets: &mut FilletBrep,
    rail: EdgeId,
    tolerance: f64,
    ops: &mut impl ClassificationOps,
) -> Result<Vec<usize>> {
    let count = fillets
        .fillet_edge(rail)?
        .curve_class()
        .ok_or_else(|| SolidError::blend_null_defect(OP, SQUEEZE_CLASSIFIED))?
        .size();
    let mut small = Vec::new();
    if count > 1 {
        for index in (0..count).rev() {
            let interval = fillets
                .fillet_edge(rail)?
                .curve_class()
                .ok_or_else(|| SolidError::blend_null_defect(OP, SQUEEZE_CLASSIFIED))?
                .sub_interval(index)?;
            let curve = edge::curve(fillets.brep(), rail)?.ok_or_else(|| {
                SolidError::blend_null_defect(
                    OP,
                    "the squeeze found no curve on the rail: `test_roll_over` read the rail's \
                     curve before it classified the rail, and nothing since removes it",
                )
            })?;
            let start = curve.evaluate_point(k, interval.min())?;
            let end = curve.evaluate_point(k, interval.max())?;
            if start.distance(end) > 50.0 * tolerance {
                continue;
            }
            if index == 0 {
                ops.connect(k, fillets, rail, 0, false, true)?;
            } else if index == count - 1 {
                ops.connect(k, fillets, rail, index, true, true)?;
            } else {
                small.push(index);
            }
        }
    }
    Ok(small)
}
