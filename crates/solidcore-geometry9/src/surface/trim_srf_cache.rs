// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::trim_srf_cache` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::trim_srf_cache::*;
pub(crate) use ::solidcore_geometry6::surface::trim_srf_cache::*;
pub(crate) use ::solidcore_geometry8::surface::trim_srf_cache::*;
use crate::methods::*;

use std::sync::Arc;

use crate::curve::curve::p5::{CurveMemo, CurveMemoKey, TrimTessellationKey};
use crate::curve::curve::Curve;
use crate::curve::curve_cache::{CurveCache, CurveCacheOptions};
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::geom::tree::{NodeClass, NodeData, NodeId, Tree};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{max2, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::{BSplineCurve, BoundingBoxRequest};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::surface::surface::p2::PLANE_TYPE;
use crate::surface::surface::Surface;
use crate::surface::surface_cache::face_context::FaceQueries;
use crate::surface::surface_cache::p1::{self as sc, FaceContainment, SurfaceCacheOptions};
use crate::surface::surface_cache::{BezierAux2d, SurfaceCache, SurfaceCacheState};

/// Methods of [`TrimSrfCache`] that need more than its own crate has.
pub trait TrimSrfCacheInGeometry9<O: Copy + PartialEq>: Sized {
    fn point_test_in(
        &self,
        k: &Kernel,
        face: &mut dyn CacheFace<O>,
        uv_point: Point2,
        opt_zone_tol_3d: Option<f64>,
    ) -> Result<(bool, Option<O>)>;
    fn get_tree_with_face(
        &mut self,
        k: &Kernel,
        face: &mut dyn CacheFace<O>,
    ) -> Result<&mut Tree<O>>;
    fn implant_edgeuse(
        &mut self,
        k: &Kernel,
        input: EdgeuseInput<O>,
        do_subdivision: bool,
        face_extent: &mut Extent2d,
        opt_tree_node: Option<NodeId>,
    ) -> Result<()>;
    fn implant_poly_edge(
        &mut self,
        k: &Kernel,
        input: PolyEdgeInput<'_, O>,
        node: NodeId,
    ) -> Result<()>;
}

impl<O: Copy + PartialEq> TrimSrfCacheInGeometry9<O> for TrimSrfCache<O> {
    /// [`TrimSrfCache::point_test`] with the surface's face given (`GetFace()`).
    ///
    /// # Errors
    ///
    /// Those of the face classification.
    fn point_test_in(
        &self,
        k: &Kernel,
        face: &mut dyn CacheFace<O>,
        uv_point: Point2,
        opt_zone_tol_3d: Option<f64>,
    ) -> Result<(bool, Option<O>)> {
        // when testing is off or cache is not current
        if !self.base.point_test_enabled || self.base.face_was_modified {
            // return TRUE so this point won't be culled
            return Ok((true, None));
        }

        self.check_face_binding(face.face())?;

        // a face without loop uses has no trim boundaries: every point is kept
        if !face.has_loopuses()? {
            return Ok((true, None));
        }

        // classify point (with optional tolerance) against face
        let src_zone_tol_3d = match opt_zone_tol_3d {
            Some(t) => t,
            None => face.zone_tol_3d(k, face.face())?,
        };
        let (class, object) = face.point_classify(k, uv_point, src_zone_tol_3d)?;

        // Point is ok when it classified to a topology object
        let ok =
            class == POINT_CLASS_FACE || class == POINT_CLASS_EDGE || class == POINT_CLASS_VERTEX;
        Ok((ok, object))
    }

    /// The tree, built first when there is none, or when the surface belongs to a face
    /// whose boundary is not in the tree yet and no build is under way
    /// (`SmSurfaceCache::GetTree`, whose virtual `BuildTree` is this cache's
    /// [`TrimSrfCache::build_tree_with_face`]); `face` is the face owning the cache's
    /// surface (`GetFace()`). A cache that is not a trimmed one (the plain
    /// `SmSurfaceCache` fallback of `smsurf_GetSurfaceCache`) runs its own
    /// [`SurfaceCache::get_tree`].
    ///
    /// # Errors
    ///
    /// Those of [`TrimSrfCache::build_tree_with_face`] (upstream returns NULL), and
    /// of [`SurfaceCache::get_tree`] for a plain cache.
    fn get_tree_with_face(
        &mut self,
        k: &Kernel,
        face: &mut dyn CacheFace<O>,
    ) -> Result<&mut Tree<O>> {
        if !self.base.trimmed_dispatch {
            return self.base.get_tree(k);
        }
        let face_owned = self.base.surface().face()?.is_some();
        if self.base.tree().is_none()
            || (!self.base.have_t_surface_cache
                && face_owned
                && self.base.face_containment_done != FaceContainment::UnderConstruction)
        {
            self.build_tree_with_face(k, face)?;
        }
        self.base
            .tree_mut()
            .ok_or_else(|| invalid(OP_GET_TREE, "cache has no tree"))
    }

    /// Embeds the edge use and its UV curve / owner context from `input` into
    /// the decomposition (`ImplantEdgeuse`): every leaf near the curve (or near a pole
    /// side of the surface) is marked on the boundary and gets the edge use, the
    /// change is propagated to its ancestors; with `do_subdivision` large leaves are
    /// split first. Only `opt_tree_node` is visited when given, else every node whose
    /// domain meets the curve box. `face_extent` grows by the curve box.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` without trim curve; [`SolidError::InvalidInput`] for a
    /// curve box that is not finite, or with `do_subdivision` a minimum node size that
    /// is not a positive finite number (module docs, subdivision stop); those of the
    /// curve box, the curve cache and the tree; [`SolidError::Unported`] for
    /// `FindUVNodes` and `SubdivideNode`.
    fn implant_edgeuse(
        &mut self,
        k: &Kernel,
        input: EdgeuseInput<O>,
        do_subdivision: bool,
        face_extent: &mut Extent2d,
        opt_tree_node: Option<NodeId>,
    ) -> Result<()> {
        self.implant_edgeuse_with_memo(k, input, do_subdivision, face_extent, opt_tree_node, None)
    }

    /// Embeds a poly edge segment into `node` (`ImplantPolyEdge`): when the node's
    /// domain, enlarged by ten times the parametric tolerances, holds an end point,
    /// or the segment's line crosses the domain within the segment, the node is put
    /// on the boundary (neither marked nor propagated) and gets the poly edge.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a node without surface data; errors from tolerance mapping
    /// or from making the bounded evaluation copy of the original surface.
    fn implant_poly_edge(
        &mut self,
        k: &Kernel,
        input: PolyEdgeInput<'_, O>,
        node: NodeId,
    ) -> Result<()> {
        let domain = self.base.aux(node)?.uv_domain;
        let embed = poly_edge_in_domain(k, &input, domain)?;
        // An existing handle can occur in other nodes even when this particular
        // implantation misses. Those nodes must also see the caller's latest input.
        if embed
            || self
                .poly_edge_geometry
                .iter()
                .any(|(handle, _)| *handle == input.poly_edge)
        {
            let geometry = PolyEdgeGeometry {
                start: input.start,
                end: input.end,
                tolerance: input.tolerance,
                surface: input.surface.clone_for_evaluation()?,
            };
            if let Some((_, retained)) = self
                .poly_edge_geometry
                .iter_mut()
                .find(|(handle, _)| *handle == input.poly_edge)
            {
                *retained = geometry;
            } else {
                self.poly_edge_geometry.push((input.poly_edge, geometry));
            }
        }
        if embed {
            self.set_on_boundary(node, false)?;
            self.aux_mut(node)?
                .poly_edge_list
                .insert(0, input.poly_edge);
        }
        Ok(())
    }
}
