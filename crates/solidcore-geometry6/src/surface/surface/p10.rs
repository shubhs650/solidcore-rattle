// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::p10` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::p10::*;

use core::cell::RefCell;
use std::sync::Arc;

use super::certified_line;
use super::p1::{is_node_inside, is_node_valid, is_surface_cache_owner, surface_to_evaluate};
use super::p2::original_surface;
use super::p2::Surface;
use super::p2::TsectCurveType;
use super::p4;
use super::p6::{CurveIntersection, RangeTangentPoint};
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::Curve;
use crate::curve::line::Line;
use crate::error::surface::{SolverPart, SurfaceFailure};
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::LineHit as BoxHit;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::global_solver::Branch;
use crate::geom::global_solver::SolverOperation;
use crate::geom::pseudo_box::LineHit as PseudoHit;
use crate::geom::solution_array::{
    Contact, SideRecord, Solution, SolutionArray, SolutionEnd, SolutionObject, SolutionType,
    SortKey,
};
use crate::geom::tol::{are_same, scaled_zero2};
use crate::geom::tree::{AuxDataType, NodeId, Tree};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::Point3;
use crate::kernel::Kernel;
use crate::math::{max2, min2, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::surface::surface_cache::p1::{SolveModes, SurfaceCache};
use crate::topology::ObjectHandle;

/// The outputs of `SmSurface::DropAndTrimCurve` used here.
pub struct DropAndTrim {
    /// `rdDistToSurface`.
    pub dist_to_surface: f64,
    /// `rUVCurves`.
    pub uv_curves: Vec<Curve>,
}

/// Read-only state of one leaf solve.
pub struct LsiLeaf<'s, O> {
    pub cache: &'s SurfaceCache<O>,
    pub owner: Option<crate::geom::tree::TreeOwner>,
    pub parent: O,
    pub eval: &'s Surface,
    pub domain: Extent2d,
    pub line: Curve,
    pub interval: Extent1d,
    pub conts: [[ContinuityType; 2]; 3],
    pub nodes: [Option<NodeId>; 2],
}

impl<O: SolutionObject> LsiLeaf<'_, O> {
    /// A line/surface solution `[t, u, v]` of this leaf (upstream's field-by-field
    /// set up of `sSolution`).
    pub fn solution(&self, t: f64, uv: Point2, deviation: f64) -> Result<Solution<O>> {
        let mut solution = Solution::new();
        self.adopt(&mut solution);
        solution.num_variables = 3;
        set_p(&mut solution.start, 0, t)?;
        set_p(&mut solution.start, 1, uv.x)?;
        set_p(&mut solution.start, 2, uv.y)?;
        solution.start.solution_value = deviation;
        solution.solution_type = SolutionType::SingleValue;
        Ok(solution)
    }

    /// Names this leaf's objects (`NULL`, the parent surface) and nodes in `solution`.
    pub fn adopt(&self, solution: &mut Solution<O>) {
        solution.num_objects = 2;
        solution.objects[0] = None;
        solution.objects[1] = Some(self.parent);
        solution.nodes[0] = self.nodes[0];
        solution.nodes[1] = self.nodes[1];
    }
}

/// Where the combination finds the cache nodes and objects of the solutions (see the
/// module deviations).
#[derive(Debug, Clone, Copy)]
pub struct CombineContext<'a, O> {
    /// The curve cache tree `m_apNodes[0]` indexes.
    pub curve_tree: Option<&'a Tree<O>>,
    /// The surface cache whose tree `m_apNodes[1]` indexes.
    pub surface_cache: Option<&'a SurfaceCache<O>>,
    /// The curve's handle (upstream `&crCurve`).
    pub curve_handle: Option<O>,
    /// The surface's handle (upstream `&crSurface`).
    pub surface_handle: Option<O>,
    /// The tolerance of the curve's owning edge (`pCurveOwner->GetTolerance()` of
    /// `sm_ClassifyCurveSurfaceXSectPoint`), when the caller resolves it.
    pub edge_tolerance: Option<f64>,
}

impl<O> Default for CombineContext<'_, O> {
    fn default() -> Self {
        Self {
            curve_tree: None,
            surface_cache: None,
            curve_handle: None,
            surface_handle: None,
            edge_tolerance: None,
        }
    }
}

impl<O: SolutionObject> CombineContext<'_, O> {
    /// The curve tree node of a solution (`m_apNodes[0]`).
    fn curve_node(&self, id: NodeId) -> Result<&crate::geom::tree::TreeNode<O>> {
        self.curve_tree
            .ok_or(SolidError::invalid_input(
                OP_COMBINE,
                "solution curve node without a curve tree",
            ))?
            .node(id)
    }

    /// The surface cache tree node of a solution (`m_apNodes[1]`).
    fn surface_node(&self, id: NodeId) -> Result<&crate::geom::tree::TreeNode<O>> {
        self.surface_cache
            .ok_or(SolidError::invalid_input(
                OP_COMBINE,
                "solution surface node without a surface cache",
            ))?
            .tree()
            .ok_or(SolidError::invalid_input(
                OP_COMBINE,
                "surface cache has no tree",
            ))?
            .node(id)
    }

    /// `bNode1Valid && bNode2Valid`: the curve node is a span or curve data node and
    /// the surface node a patch, patch head or aux data node; then the curve node's
    /// interval and the surface node's domain.
    pub fn node_spans(&self, nodes: &[Option<NodeId>]) -> Result<Option<(Extent1d, Extent2d)>> {
        let mut valid1 = None;
        if let Some(id) = nodes.first().copied().flatten() {
            let n = self.curve_node(id)?;
            if matches!(
                n.aux_type,
                AuxDataType::BezierCurve | AuxDataType::CurveData
            ) {
                valid1 = Some(n);
            }
        }
        let mut valid2 = None;
        if let Some(id) = nodes.get(1).copied().flatten() {
            let n = self.surface_node(id)?;
            if matches!(
                n.aux_type,
                AuxDataType::BezierSurface | AuxDataType::BezierSurfaceHead | AuxDataType::AuxData
            ) {
                valid2 = Some(id);
            }
        }
        let (Some(n1), Some(id2)) = (valid1, valid2) else {
            return Ok(None);
        };
        let tree = self.curve_tree.ok_or_else(|| {
            SolidError::surface(
                OP_COMBINE,
                SurfaceFailure::SolverWithout {
                    part: SolverPart::CurveTree,
                },
            )
        })?;
        let cache = self.surface_cache.ok_or_else(|| {
            SolidError::surface(
                OP_COMBINE,
                SurfaceFailure::SolverWithout {
                    part: SolverPart::SurfaceCache,
                },
            )
        })?;
        Ok(Some((
            tree.curve_aux(n1)?.interval,
            cache.aux(id2)?.uv_domain,
        )))
    }
}
