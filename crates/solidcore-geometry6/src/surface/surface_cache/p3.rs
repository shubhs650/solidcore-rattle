// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p3` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_cache::p3::*;

use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, Tree, TreeNode,
    TreeOwner,
};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_surface::{BSplineSurface, BoundingBoxRequest, SurfParamType};
use crate::nurbs::nurbs_srf::split_srf;
use crate::nurbs::srf_basic::Direction;
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::procedural_blend::NetScope;
use crate::surface::surface::{Surface, SurfaceKind};

use crate::geom::geom_utility::p2::ContinuityType;

use super::p1::bspline_of;
use super::p1::invalid;
use super::p1::BezierAux2d;
use super::p1::BezierPatch;
use super::p1::FaceContainment;
use super::p1::SurfaceCache;
use super::p2::create_bezier_patch_block;
use super::p2::ToleranceTester;

impl<O: Copy + PartialEq> SurfaceCache<O> {
    pub fn tree_or(&self, op: &'static str) -> Result<&Tree<O>> {
        self.tree().ok_or_else(|| invalid(op, "cache has no tree"))
    }

    pub fn tree_mut_or(&mut self, op: &'static str) -> Result<&mut Tree<O>> {
        self.tree_mut()
            .ok_or_else(|| invalid(op, "cache has no tree"))
    }

    /// The `SmBezierAux2d` fields kept on a node (`m_eSplitDir`, `m_bIsMarked`,
    /// `m_eNodeClass`, `m_pFace`, `mBA_pSurface`, the data slot).
    pub fn surface_aux(&self, node: NodeId, op: &'static str) -> Result<SurfaceAux<O>> {
        match self.tree_or(op)?.node(node)?.data {
            NodeData::Surface(a) => Ok(a),
            _ => Err(invalid(op, "node has no surface data")),
        }
    }

    pub fn surface_aux_mut(&mut self, node: NodeId, op: &'static str) -> Result<&mut SurfaceAux<O>> {
        match &mut self.tree_mut_or(op)?.node_mut(node)?.data {
            NodeData::Surface(a) => Ok(a),
            _ => Err(invalid(op, "node has no surface data")),
        }
    }

    /// The end of `SubdivideNode` for a parent on the boundary, with the base class's
    /// `ImplantEdgeuse` / `ImplantPolyEdge` (both fail, the status is ignored): the
    /// parent's edge uses are dropped, last first.
    pub fn move_boundary_uses_base(
        &mut self,
        node: NodeId,
        node1: NodeId,
        node2: NodeId,
    ) -> Result<()> {
        let poly_edges = self.aux(node)?.poly_edge_list.clone();
        if poly_edges.is_empty() {
            // for every edge use in the parent node, last first
            while let Some(eu) = self.aux_mut(node)?.edgeuse_list.last().copied() {
                // implant the edge use in both children without subsequent subdivision
                ignore(self.implant_edgeuse_in(eu, node1))?;
                ignore(self.implant_edgeuse_in(eu, node2))?;
                self.aux_mut(node)?.edgeuse_list.pop();
            }
        } else {
            for pe in poly_edges {
                ignore(self.implant_poly_edge(pe, node1))?;
                ignore(self.implant_poly_edge(pe, node2))?;
            }
        }
        Ok(())
    }

    /// The patch in slot `slot` of the patch arena.
    pub fn patch_mut_slot(&mut self, slot: usize) -> Result<&mut BezierPatch<O>> {
        self.patches_mut()
            .get_mut(slot)
            .ok_or_else(|| invalid(OP_NODE, "patch slot out of range"))
    }

    /// Children of an aux data split get their parent's box (upstream copies it whether
    /// or not the node has a Bezier shape: the sub-domain boxes are not computed yet).
    pub fn copy_parent_boxes(
        &mut self,
        node1: NodeId,
        node2: NodeId,
        parent_bbox: crate::geom::extent3d::Extent3d,
    ) -> Result<()> {
        let tree = self.tree_mut_or(OP_NODE)?;
        tree.node_mut(node1)?.bbox = parent_bbox;
        tree.node_mut(node2)?.bbox = parent_bbox;
        Ok(())
    }

    /// `ImplantEdgeuse(pEU, FALSE, sTempExt, pNode)` into one child.
    fn implant_edgeuse_in(&mut self, edgeuse: O, node: NodeId) -> Result<()> {
        let _ = node;
        self.implant_edgeuse(edgeuse, false)
    }
}

/// `sm_DefinitionBound` (the fork's 729f893): how far a surface may be off its net, a blend
/// by its definition's certified bound, 0 for any other surface (its net is it).
pub fn definition_bound(surface: &Surface) -> f64 {
    match surface.kind() {
        SurfaceKind::ProceduralBlend(p) => p.bound(),
        _ => 0.0,
    }
}
