// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::grid` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::grid::*;
use crate::methods::*;

use crate::error::geom::GeomFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::{Extent3d, LineHit};
use crate::geom::polar_box::PolarBox;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tree::{AuxDataType, NodeClass, NodeData, NodeId, Tree};
use crate::kernel::Kernel;
use crate::limits::try_filled;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::Surface;
use crate::surface::surface_cache::SurfaceCache;

/// Methods of [`SurfaceGridElement`] that need more than its own crate has.
pub trait SurfaceGridElementInGeometry10<O: Copy>: Sized {
    fn from_leaf_data(
        k: &Kernel,
        handle: O,
        surface: &Surface,
        uv_domain: &Extent2d,
        bbox: &Extent3d,
        pseudo_box: &PseudoBox,
        polar_box: &PolarBox,
    ) -> Result<Self>;
}

impl<O: Copy> SurfaceGridElementInGeometry10<O> for SurfaceGridElement<O> {
    /// The leaf data `SmSurfaceGridElement::Init` derives from the surface once it has
    /// the Bezier patch data (domain, box, pseudo box and polar box): the surface
    /// point, derivatives and unit normal at the middle of the domain. `handle` is the
    /// surface's handle (`m_pSurface`).
    ///
    /// # Errors
    ///
    /// Only [`SolidError::Unported`], or an `Evaluate` that also fails without
    /// `non_zero_tangents`: upstream signals those with `SE` and carries on.
    fn from_leaf_data(
        k: &Kernel,
        handle: O,
        surface: &Surface,
        uv_domain: &Extent2d,
        bbox: &Extent3d,
        pseudo_box: &PseudoBox,
        polar_box: &PolarBox,
    ) -> Result<Self> {
        // Precomputation of derivative information for this little patch
        let uv_mid = uv_domain.evaluate(0.5, 0.5);
        let eval_flags = |non_zero_tangents: bool| EvaluateFlags {
            u_side: Side::Left,
            v_side: Side::Left,
            only_upper_half: true,
            non_zero_tangents,
        };
        // `SE(Evaluate)` signals the error and carries on. Asking for (1,1) derivatives
        // makes `SmBSplineSurface::Evaluate` take its "not enough derivatives" branch,
        // `SER(Evaluate(crUV, 2, 2, ...))` (SmBSplineSurfaceNLib.cpp:8335), which returns
        // before the fixed-up tangents are written back: `sEval` keeps the plain NLib
        // derivatives, which is what `non_zero_tangents: false` gives.
        let eval = match surface.evaluate(k, uv_mid, 1, 1, eval_flags(true)) {
            Ok(eval) => eval,
            Err(e) if e.is_unported_or_cancelled() => return Err(e),
            Err(_) => surface.evaluate(k, uv_mid, 1, 1, eval_flags(false))?,
        };
        let at = |i: usize, j: usize| -> Result<Vec3> {
            eval.get(i).and_then(|r| r.get(j)).copied().ok_or_else(|| {
                SolidError::geom(
                    "geom::grid::SurfaceGridElement::from_leaf_data",
                    GeomFailure::Defect {
                        why: "Surface::evaluate returned fewer than the (1, 1) derivatives asked for, against its contract of returning every derivative asked for",
                    },
                )
            })
        };
        let mid_point = at(0, 0)?;
        let mid_du = at(1, 0)?;
        let mid_dv = at(0, 1)?;
        let mut mid_normal = mid_du.cross(mid_dv);
        if mid_normal.length_squared() > EFF_ZERO {
            mid_normal = mid_normal.unitize()?;
        } else {
            // `SE(EvaluateNormal)`: on failure keep the cross product (the unit's
            // `m_sMidNormal` is whatever the call left in it; see findings.md)
            mid_normal = match surface.evaluate_normal(k, uv_mid, Side::Left, Side::Left) {
                Ok(n) => n,
                Err(e) if e.is_unported_or_cancelled() => return Err(e),
                Err(_) => mid_normal,
            };
        }
        Ok(Self {
            surface: handle,
            uv_domain: *uv_domain,
            bbox: *bbox,
            pseudo_box: *pseudo_box,
            polar_box: *polar_box,
            mid_point,
            mid_du,
            mid_dv,
            mid_normal,
        })
    }
}

/// Methods of [`SurfaceGridElement`] that need more than its own crate has.
pub trait SurfaceGridElementInGeometry10Part2<O: Copy + PartialEq>: Sized {
    fn init(k: &Kernel, cache: &mut SurfaceCache<O>, node: NodeId) -> Result<Self>;
}

impl<O: Copy + PartialEq> SurfaceGridElementInGeometry10Part2<O> for SurfaceGridElement<O> {
    /// `SmSurfaceGridElement::Init(pNode)`: the leaf for the `SM_AD_BEZIER_SURFACE`
    /// subdivision tree node `node` of `cache`, in upstream's statement order. The
    /// surface is the node's owner object, the domain and pseudo box those of the
    /// node's `SmBezierPatch`, the box the node's own (unexpanded) one, and the polar
    /// box the one `SmBezierAux2d::GetPolarBox` builds on first use.
    ///
    /// # Errors
    ///
    /// `SM_ERR` when the tree has no owner object (upstream `SM_ASSERT`);
    /// `InvalidInput` for a cache without a tree (a node can only come from a built
    /// one: upstream `Init` never fetches the tree, which for a face-owned surface
    /// would rebuild it), for an unknown node and for a node that is not a Bezier
    /// patch node (upstream casts it and reads garbage); those of
    /// [`SurfaceGridElement::from_leaf_data`].
    fn init(k: &Kernel, cache: &mut SurfaceCache<O>, node: NodeId) -> Result<Self> {
        const OP: &str = "geom::grid::SurfaceGridElement::init";
        let no_tree = || SolidError::InvalidInput {
            operation: OP,
            reason: "surface cache has no tree",
        };
        let owner = cache
            .tree()
            .ok_or_else(no_tree)?
            .node_owner_object(node)?
            .ok_or_else(|| SolidError::geom(OP, GeomFailure::NodeWithoutOwner))?;
        let (uv_domain, pseudo_box) = {
            let patch = cache.patch(node)?;
            (patch.aux.uv_domain, *patch.pseudo_box())
        };
        let bbox = cache.tree().ok_or_else(no_tree)?.node(node)?.bbox;
        let polar_box = cache.polar_box(k, node)?;
        let surface = cache.node_surface(Some(owner))?;
        Self::from_leaf_data(
            k,
            owner,
            surface,
            &uv_domain,
            &bbox,
            &pseudo_box,
            &polar_box,
        )
    }
}

/// Methods of [`Grid`] that need more than its own crate has.
pub trait GridInGeometry10<O: Copy + PartialEq>: Sized {
    fn expand_hierarchy(
        &mut self,
        k: &Kernel,
        id: HierarchyId,
        cache: &mut SurfaceCache<O>,
    ) -> Result<()>;
    fn expand_hierarchy_fetched(
        &mut self,
        k: &Kernel,
        id: HierarchyId,
        cache: &mut SurfaceCache<O>,
    ) -> Result<()>;
    fn expand_hierarchy_in(
        &mut self,
        k: &Kernel,
        id: HierarchyId,
        cache: &mut SurfaceCache<O>,
        fetch: bool,
    ) -> Result<()>;
    fn add_surface_node(
        &mut self,
        k: &Kernel,
        cache: &mut SurfaceCache<O>,
        node: NodeId,
        bbox: &Extent3d,
    ) -> Result<ElementId>;
}

impl<O: Copy + PartialEq> GridInGeometry10<O> for Grid<O> {
    /// Embeds the subdivision leaves of hierarchy element `id` into the voxels
    /// (`SmSurfaceHierarchyElement::ExpandHierarchy`; on a base-class element,
    /// `SmHierarchyElement::ExpandHierarchy`, which fails with `SM_ERR`).
    ///
    /// `cache` is `smsurf_GetSurfaceCache(m_pSurface)`: the one cache of the element's
    /// surface, which the caller holds and keeps between calls (so its polar boxes are
    /// built once). The leaves are made by [`SurfaceGridElement::init`].
    ///
    /// # Errors
    ///
    /// `InvalidInput` for an unknown id and for a cache of another surface (upstream
    /// always fetches the cache of `m_pSurface`); `SM_ERR` for a base-class element,
    /// before the cache is touched; those of [`Grid::expand_hierarchy_with`] and of
    /// the cache's tree build.
    fn expand_hierarchy(
        &mut self,
        k: &Kernel,
        id: HierarchyId,
        cache: &mut SurfaceCache<O>,
    ) -> Result<()> {
        self.expand_hierarchy_in(k, id, cache, true)
    }

    /// [`Grid::expand_hierarchy`] for a cache whose `GetTree` the caller has already
    /// run (a face-owned trimmed cache, whose tree build needs its face:
    /// [`TrimSrfCache::get_tree_with_face`](crate::surface::trim_srf_cache::TrimSrfCache::get_tree_with_face)):
    /// the cache's tree is read as is, never rebuilt.
    ///
    /// # Errors
    ///
    /// As [`Grid::expand_hierarchy`]; `InvalidInput` when the cache has no tree.
    fn expand_hierarchy_fetched(
        &mut self,
        k: &Kernel,
        id: HierarchyId,
        cache: &mut SurfaceCache<O>,
    ) -> Result<()> {
        self.expand_hierarchy_in(k, id, cache, false)
    }

    fn expand_hierarchy_in(
        &mut self,
        k: &Kernel,
        id: HierarchyId,
        cache: &mut SurfaceCache<O>,
        fetch: bool,
    ) -> Result<()> {
        const OP: &str = "geom::grid::Grid::expand_hierarchy";
        let element = self.hierarchy.get(id.0).ok_or_else(|| bad_id(OP))?;
        let surface = element
            .surface
            .ok_or_else(|| SolidError::geom(OP, GeomFailure::ElementWithoutSurface))?;
        if cache.surface_handle() != Some(surface) {
            return Err(SolidError::InvalidInput {
                operation: OP,
                reason: "surface cache is not the cache of the element's surface",
            });
        }
        // The clone lets `init` borrow the cache mutably (it builds polar boxes).
        let tree = if fetch {
            cache.get_tree(k)?.clone()
        } else {
            cache
                .tree()
                .ok_or(SolidError::InvalidInput {
                    operation: OP,
                    reason: "surface cache has no tree",
                })?
                .clone()
        };
        self.expand_hierarchy_with(id, &tree, |_, node| {
            SurfaceGridElement::init(k, cache, node)
        })
    }

    /// `AddElement(pNode, SM_GE_SURFACE, bbox)`: `SmSurfaceGridElement::Init` of the
    /// Bezier patch node `node` of `cache` first (polar box included), then the
    /// sphere bound, box and voxel lists as [`Grid::add_surface_element`].
    ///
    /// # Errors
    ///
    /// Those of [`SurfaceGridElement::init`] and of the voxel lookup.
    fn add_surface_node(
        &mut self,
        k: &Kernel,
        cache: &mut SurfaceCache<O>,
        node: NodeId,
        bbox: &Extent3d,
    ) -> Result<ElementId> {
        let leaf = SurfaceGridElement::init(k, cache, node)?;
        self.add_surface_element(leaf, bbox)
    }
}
