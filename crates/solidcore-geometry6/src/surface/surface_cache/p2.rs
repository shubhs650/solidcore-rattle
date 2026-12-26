// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface_cache::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface_cache::p2::*;

use crate::curve::curve::Curve;
use crate::curve::iso_curve::IsoCurve;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::ZONE_TOL_3D;
use crate::geom::tree::{
    AuxDataType, NodeClass, NodeData, NodeGeomType, NodeId, SplitDir, SurfaceAux, TreeNode,
};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_surface::{BoundingBoxRequest, SurfParamType};
use crate::nurbs::knots::Side;
use crate::nurbs::nurbs_srf::{
    compute_net_constants, compute_surf_constants, decompose_srf, ConstantsRequest, PointEvaluator,
};
use crate::nurbs::srf_basic::Surface as NurbSurface;
use crate::surface::surface::{Surface, SurfaceKind};

use super::p1::bspline_of;
use super::p1::cull_array;
use super::p1::invalid;
use super::p1::AltCacheKey;
use super::p1::AltSrfCache;
use super::p1::AltSrfCacheType;
use super::p1::BezierAux2d;
use super::p1::PatchBoundaryBoundingPlanes;
use super::p1::SurfaceCache;
use super::p1::MAX_ALT_CACHES;
use super::p1::PB_SAMPLE_COUNT;

/// A `TestAgainstTolerances` for `SubdivideToTolerances` (upstream's virtual call:
/// [`SurfaceCache::test_against_tolerances`] for the base class, a derived cache's
/// override otherwise).
pub type ToleranceTester<'a, O> =
    dyn FnMut(&mut SurfaceCache<O>, &Kernel, NodeId) -> Result<ToleranceTest> + 'a;

impl<O: Copy + PartialEq> SurfaceCache<O> {
    /// Adds an alternate cache of `curves_3d` / `curves_uv` (consumed) made with the
    /// given parameters as the newest cache; when the cache is full the oldest one is
    /// deleted first (`AddCurvesToCache`).
    ///
    /// # Errors
    ///
    /// `SM_ERR` ([`SurfaceFailure::AltCachesFull`]) when more than `SM_MAX_ALT_CACHES`
    /// caches are held: this method's eviction never allows it, but a caller can push
    /// past the limit through [`SurfaceCache::alt_caches_mut`].
    pub fn add_curves_to_cache(
        &mut self,
        cache_type: AltSrfCacheType,
        approx_tol: f64,
        angle_tol: f64,
        key: &AltCacheKey,
        curves_3d: Option<Vec<Curve>>,
        curves_uv: Option<Vec<Curve>>,
    ) -> Result<()> {
        let caches = self.alt_caches_mut();
        if caches.len() > MAX_ALT_CACHES {
            return Err(SolidError::surface(OP_ADD, SurfaceFailure::AltCachesFull));
        }

        if caches.len() == MAX_ALT_CACHES {
            caches.pop();
        }

        // Move caches up by one to make space at beginning.
        let new_cache =
            AltSrfCache::new(curves_3d, curves_uv, cache_type, approx_tol, angle_tol, key);
        caches.insert(0, new_cache);
        Ok(())
    }

    /// The parent of `n1` and `n2` in the block subdivision: `root` the last time,
    /// else a new `SM_AD_AUX_DATA` node over the union of their domains and boxes;
    /// its split direction is `split`.
    pub fn block_parent(
        &mut self,
        root: NodeId,
        n1: NodeId,
        n2: NodeId,
        last_time: bool,
        split: SplitDir,
    ) -> Result<NodeId> {
        let new_node = if last_time {
            root
        } else {
            let uv = {
                let a1 = self.aux(n1)?;
                let a2 = self.aux(n2)?;
                a1.uv_domain.union(&a2.uv_domain)
            };
            let slot = self.auxs().len();
            let tree = self
                .tree_mut()
                .ok_or_else(|| invalid(OP_BLOCK, "cache has no tree"))?;
            let b1 = tree.node(n1)?.bbox;
            let b2 = tree.node(n2)?.bbox;
            let id = tree.add_node(TreeNode {
                parent: None,
                child1: None,
                child2: None,
                bbox: b1.union(&b2),
                aux_type: AuxDataType::AuxData,
                data: NodeData::Surface(SurfaceAux {
                    split_dir: SplitDir::U,
                    is_marked: false,
                    node_class: NodeClass::Unknown,
                    face: None,
                    surface: None,
                    slot: Some(slot),
                }),
                geom_type: NodeGeomType::Default,
            });
            self.auxs_mut().push(BezierAux2d {
                owning_tree_node: Some(id),
                uv_domain: uv,
                ..BezierAux2d::default()
            });
            id
        };
        let tree = self
            .tree_mut()
            .ok_or_else(|| invalid(OP_BLOCK, "cache has no tree"))?;
        match &mut tree.node_mut(new_node)?.data {
            NodeData::Surface(a) => a.split_dir = split,
            _ => return Err(invalid(OP_BLOCK, "node has no surface data")),
        }
        let nn = tree.node_mut(new_node)?;
        nn.child1 = Some(n1);
        nn.child2 = Some(n2);
        tree.node_mut(n1)?.parent = Some(new_node);
        tree.node_mut(n2)?.parent = Some(new_node);
        Ok(new_node)
    }
}
