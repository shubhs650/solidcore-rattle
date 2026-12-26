// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::p2::*;
pub(crate) use ::solidcore_blend3::blend::fillet_executive::p2::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use crate::blend::fillet_executive::p3::ContextMark;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_executive::p3::ExecutionOptions;
use crate::blend::fillet_executive::p3::FilletExecutive;
use crate::blend::fillet_geom::p1::{FilStatus, FilletEdgeType, FilletErrorType};
use crate::blend::fillet_section::section::{GnSectionFsg, OperationScope};
use crate::blend::fillet_solver::p1::FilletSurfaceGenerator;
use crate::blend::fillet_standard_solver::p1::{
    BoundaryTrimmingType, FilletLaw, FilletLawKind, FilletSolverType, FilletSurfaceGeneratorType,
};
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::SolutionObject;
use crate::geom::vector2d::Vec2;
use crate::geom::vector3d::Point3;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::{EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::surface::Surface;

pub struct SmoothSolverIndex<O: Ord> {
    pub solver_pos: std::collections::BTreeMap<O, Vec<usize>>,
    pub live_count: usize,
    pub first_live: usize,
    pub law_lists_by_slot: Vec<Vec<usize>>,
    pub law_live_count: Vec<usize>,
    pub active_laws: std::collections::BTreeSet<usize>,
}

impl<O: ClassObject + SolutionObject + Ord + 'static> SmoothSolverIndex<O> {

    pub fn find_live(&mut self, solvers: &[Option<O>], target: &O) -> Option<usize> {
        let positions = self.solver_pos.get_mut(target)?;
        while let Some(pos) = positions.pop() {
            if solvers.get(pos).copied().flatten().is_some() {
                return Some(pos);
            }
        }
        None
    }

    pub fn clear_slot(&mut self, solvers: &mut [Option<O>], idx: usize) {
        if solvers.get_mut(idx).and_then(Option::take).is_none() {
            return;
        }
        self.live_count = self.live_count.saturating_sub(1);
        if let Some(laws) = self.law_lists_by_slot.get(idx) {
            for &li in laws {
                if let Some(c) = self.law_live_count.get_mut(li) {
                    *c = c.saturating_sub(1);
                    if *c == 0 {
                        self.active_laws.remove(&li);
                    }
                }
            }
        }
    }

    pub fn active_start_edge(&self, law_sequence_edges: &[Vec<O>]) -> Option<O> {
        let &li = self.active_laws.first()?;
        law_sequence_edges.get(li)?.first().copied()
    }
}
