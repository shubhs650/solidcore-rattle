// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::trim_srf_cache` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::trim_srf_cache::*;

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

/// What `ImplantPolyEdge` reads from the poly edge (see the module deviations).
#[derive(Debug, Clone, Copy)]
pub struct PolyEdgeInput<'a, O> {
    /// The poly edge (stored in the node poly edge lists).
    pub poly_edge: O,
    /// `GetStartPoint()` (its x and y are the parameter point).
    pub start: Point3,
    /// `GetEndPoint()`.
    pub end: Point3,
    /// `GetTolerance()`.
    pub tolerance: f64,
    /// `GetPolyFace()->GetOriginalFace()->GetSurface()`.
    pub surface: &'a Surface,
}

/// Geometry read again when `SubdivideNode` reimplants a polygon edge. The surface
/// is an exact evaluation copy, independent of the cache's surface and handle space.
#[derive(Debug, Clone)]
pub struct PolyEdgeGeometry {
    pub start: Point3,
    pub end: Point3,
    pub tolerance: f64,
    pub surface: Surface,
}

impl PolyEdgeGeometry {
    pub fn input<O>(&self, poly_edge: O) -> PolyEdgeInput<'_, O> {
        PolyEdgeInput {
            poly_edge,
            start: self.start,
            end: self.end,
            tolerance: self.tolerance,
            surface: &self.surface,
        }
    }
}

/// The memo of an edge use's UV trim curve ([`CacheFace::edgeuse_uv_trim_memo`]): the
/// curve cache memo of the curve the topology keeps, which a clone of the curve shares
/// and an edit of it replaces, so it never holds the tessellation of another curve.
#[derive(Debug)]
pub struct TrimCurveMemo(pub CurveMemo);

impl TrimCurveMemo {
    /// The memo `curve` shares with its clones.
    #[must_use]
    pub fn of(curve: &Curve) -> Self {
        Self(curve.memo().share())
    }
}

/// The trimmed surface cache (`SmTrimSrfCache`): a [`SurfaceCache`] whose tree
/// knows the face boundary.
#[derive(Debug, Clone)]
pub struct TrimSrfCache<O> {
    /// The `SmSurfaceCache` base.
    pub base: SurfaceCache<O>,
    /// UV trim geometry and resolved owner tolerance, read again when subdivision
    /// moves an edge use into the new children.
    pub edgeuse_curves: Vec<(O, EdgeuseGeometry)>,
    /// Geometry of implanted polygon edges, keyed by their opaque handles.
    pub poly_edge_geometry: Vec<(O, PolyEdgeGeometry)>,
}

impl<O: Copy + PartialEq> TrimSrfCache<O> {
    /// A trimmed cache of `surface` over its natural domain, not built
    /// (`SmTrimSrfCache::SmTrimSrfCache`): the state anticipates a face with trim
    /// curves (boundary curves off) until [`TrimSrfCache::build_tree`] finds out. Point
    /// testing is on; whether a point is tested is asked of the face at each test.
    #[must_use]
    pub fn new(surface: Surface, opts: SurfaceCacheOptions) -> Self {
        // (kernel-free: a lazy analytic answers its NURB-less base's empty domain)
        let domain = surface.natural_uv_domain_if_built();
        let mut base = SurfaceCache::new(surface, domain, opts);

        // set state bits anticipating a Trim Surface cache with UVTrimCurves.
        // BuildTree() will change these values when there are no UVTrimCurves.
        base.face_was_modified = false;
        base.process_boundary_curves = false; // solvers skip naturalBoundaryCurve/target solutions
        base.point_test_enabled = true; // solvers only accept point solutions within trim boundaries (of a face with loop uses)
        base.have_t_surface_cache = false; // Set to true after adding UVTrimCurves to cache
        base.face_containment_done = FaceContainment::NotDone;
        base.trimmed_dispatch = true;
        Self {
            base,
            edgeuse_curves: Vec::new(),
            poly_edge_geometry: Vec::new(),
        }
    }

    /// Wraps an existing cache as is (no state change).
    #[must_use]
    pub const fn from_base(base: SurfaceCache<O>) -> Self {
        Self {
            base,
            edgeuse_curves: Vec::new(),
            poly_edge_geometry: Vec::new(),
        }
    }

    /// Whether nothing was built into this cache yet: no tree and no implanted edge-use or
    /// polygon-edge geometry.
    #[must_use]
    pub fn is_unbuilt(&self) -> bool {
        self.base.tree().is_none()
            && self.edgeuse_curves.is_empty()
            && self.poly_edge_geometry.is_empty()
    }

    /// The `SmSurfaceCache` base.
    #[must_use]
    pub const fn base(&self) -> &SurfaceCache<O> {
        &self.base
    }

    /// The `SmSurfaceCache` base, mutable.
    pub fn base_mut(&mut self) -> &mut SurfaceCache<O> {
        &mut self.base
    }

    /// The same cache with every handle mapped by `map` (the base's
    /// [`SurfaceCache::map_handles`] and the implanted edge-use and polygon-edge geometry).
    ///
    /// # Errors
    ///
    /// Those of `map` and of the base's mapping.
    pub fn map_handles<P: Copy + PartialEq>(
        &self,
        map: impl Fn(O) -> Result<P>,
    ) -> Result<TrimSrfCache<P>> {
        let edgeuse_curves = self
            .edgeuse_curves
            .iter()
            .map(|(o, g)| {
                Ok((
                    map(*o)?,
                    EdgeuseGeometry {
                        curve: g.curve.clone_exact(),
                        owner_zone_tol_3d: g.owner_zone_tol_3d,
                    },
                ))
            })
            .collect::<Result<_>>()?;
        Ok(TrimSrfCache {
            base: self.base.map_handles(&map)?,
            edgeuse_curves,
            poly_edge_geometry: self
                .poly_edge_geometry
                .iter()
                .map(|(o, g)| {
                    Ok((
                        map(*o)?,
                        PolyEdgeGeometry {
                            start: g.start,
                            end: g.end,
                            tolerance: g.tolerance,
                            surface: g.surface.clone_for_evaluation()?,
                        },
                    ))
                })
                .collect::<Result<_>>()?,
        })
    }

    /// The state bits of the base that `self.map_handles(|o| Ok(map(o)))` would answer
    /// ([`SurfaceCache::mapped_state`]), read without making the copy, with the copy's
    /// errors: the base's, then the nesting bound of its polygon-edge surfaces'
    /// evaluation copies.
    ///
    /// # Errors
    ///
    /// Those of [`TrimSrfCache::map_handles`] with an infallible map.
    pub fn mapped_state<P: Copy + PartialEq>(
        &self,
        map: impl Fn(O) -> P,
    ) -> Result<SurfaceCacheState<P>> {
        let state = self.base.mapped_state(map)?;
        for (_, g) in &self.poly_edge_geometry {
            g.surface.check_evaluation_copy_depth(0)?;
        }
        Ok(state)
    }

    /// Unwraps the `SmSurfaceCache` base.
    #[must_use]
    pub fn into_base(self) -> SurfaceCache<O> {
        self.base
    }

    /// `SmTrimSrfCache_TYPE` (`GetType`).
    #[must_use]
    pub const fn type_code(&self) -> i64 {
        TYPE
    }

    /// `"SmTrimSrfCache_TYPE"` (`GetTypeString`).
    #[must_use]
    pub const fn type_string(&self) -> &'static str {
        TYPE_STRING
    }

    /// [`is_kind_of`] (`IsKindOf`).
    #[must_use]
    pub const fn is_kind_of(&self, t: i64) -> bool {
        is_kind_of(t)
    }

    // ---- point tests ------------------------------------------------------------------

    /// Whether `uv_point` lies in or on the face boundary (`PointTest`): `(ok,
    /// object)`, `ok` true when point testing is off, the face was modified, or the
    /// point classifies to the face, one of its edges or vertices (`object`).
    /// `opt_zone_tol_3d` is the tolerance of the object the point comes from (else the
    /// face's).
    ///
    /// # Errors
    ///
    /// Those of the face classification; [`SolidError::Unported`] for its unported
    /// callees. A surface with no face keeps every point (upstream:
    /// `SM_ERR_NULL_POINTER` before the tree is built, kept after it).
    pub fn point_test(
        &self,
        k: &Kernel,
        uv_point: Point2,
        opt_zone_tol_3d: Option<f64>,
    ) -> Result<(bool, Option<O>)> {
        self.base
            .point_test_with(k, uv_point, opt_zone_tol_3d, None)
    }

    /// Point test using an operation-scoped prepared face-query service.
    pub fn point_test_with(
        &self,
        k: &Kernel,
        uv_point: Point2,
        opt_zone_tol_3d: Option<f64>,
        queries: Option<&dyn FaceQueries<O>>,
    ) -> Result<(bool, Option<O>)> {
        self.base
            .point_test_with(k, uv_point, opt_zone_tol_3d, queries)
    }

    /// Classifies a point using the shared operation-scoped face-query service.
    pub fn point_classify_with(
        &self,
        k: &Kernel,
        uv_point: Point2,
        src_zone_tol_3d: f64,
        face: O,
        queries: &dyn FaceQueries<O>,
    ) -> Result<(i32, Option<O>)> {
        if self.base.face()? != Some(face) {
            return Err(invalid(
                OP_CLASSIFY,
                "classifier face does not match cache binding",
            ));
        }
        self.base
            .point_classify_with(k, uv_point, src_zone_tol_3d, queries)
    }

    /// Binds this cache to the caller's actual owning face without building its
    /// tree. Classification can then run while Boolean construction is delayed.
    ///
    /// # Errors
    ///
    /// A key that does not match the source surface's reached face owner. The
    /// caller supplies the key and handle explicitly; neither is decoded as an id.
    pub fn bind_face(&mut self, key: ObjectRef, face: O, tolerance: f64) -> Result<()> {
        self.base.bind_trimmed_face(key, face)?;
        self.base.set_owner_zone_tol_3d(tolerance);
        Ok(())
    }

    /// The state of a cache whose tree holds no trims (upstream also turns point
    /// testing off here; the port leaves it alone: whether to test is asked of the
    /// face, see [`SurfaceCache::point_test_enabled`]).
    pub fn set_standalone_flags(&mut self) {
        self.base.process_boundary_curves = true;
        self.base.have_t_surface_cache = false;
    }

    /// Restores the containment guard and releases temporary subdivision geometry,
    /// including on errors. Edge-use curves stay available for reimplantation.
    pub fn finish_build(
        &mut self,
        result: Result<bool>,
        saved: FaceContainment,
        fresh_tree: bool,
    ) -> Result<()> {
        let cleanup = if fresh_tree {
            self.clean_up_build_data()
        } else {
            Ok(())
        };
        let result = result.and_then(|done| cleanup.map(|()| done));
        self.base.face_containment_done = if matches!(result, Ok(true)) {
            FaceContainment::Done
        } else {
            saved
        };
        if result.is_err() {
            self.base.have_t_surface_cache = false;
        }
        result.map(|_| ())
    }

    /// Classifies `uv_point` against the face (`PointClassify`): the
    /// `SmPointClassificationType` value and the face, edge or vertex the point is
    /// in or on (`None` for `SM_PC_UNKNOWN`). `src_zone_tol_3d` is the tolerance of
    /// the object the point comes from.
    ///
    /// # Errors
    ///
    /// `SM_ERR_NULL_POINTER` when the surface has no face; those of the face
    /// classification; [`SolidError::Unported`] for its unported callees.
    pub fn point_classify(
        &self,
        _k: &Kernel,
        _uv_point: Point2,
        _src_zone_tol_3d: f64,
    ) -> Result<(i32, Option<O>)> {
        self.base.face()?.ok_or_else(|| {
            SolidError::surface(OP_CLASSIFY, SurfaceFailure::TrimmedCacheHasNoFace)
        })?;
        Err(SolidError::unported(
            "prepared face classifier for bound trim",
            "query.face_p2",
        ))
    }

    pub fn check_face_binding(&self, face: O) -> Result<()> {
        if self.base.trimmed_face.is_some() && self.base.face()? != Some(face) {
            return Err(invalid(
                OP_BUILD,
                "supplied face does not match cache binding",
            ));
        }
        Ok(())
    }

    /// Drops the construction data of a freshly built tree: the subdivision surfaces
    /// and the patches' Bezier surfaces; every node's surface becomes the cache
    /// surface.
    fn clean_up_build_data(&mut self) -> Result<()> {
        self.base.subdivision_surfaces_mut().clear();
        for p in self.base.patches_mut() {
            p.bezier = None;
        }
        let handle = self.base.surface_handle();
        if let Some(tree) = self.base.tree_mut() {
            let ids: Vec<NodeId> = (0..tree.nodes().len()).map(NodeId).collect();
            for id in ids {
                if let NodeData::Surface(a) = &mut tree.node_mut(id)?.data {
                    if a.slot.is_some() {
                        a.surface = handle;
                    }
                }
            }
        }
        Ok(())
    }

    // ---- implanting -----------------------------------------------------------------

    /// Puts `node` on the boundary (`SM_NC_ON_BOUNDARY`), marked when `mark`.
    pub fn set_on_boundary(&mut self, node: NodeId, mark: bool) -> Result<()> {
        let tree = self
            .base
            .tree_mut()
            .ok_or_else(|| invalid(OP_EU, "cache has no tree"))?;
        match &mut tree.node_mut(node)?.data {
            NodeData::Surface(a) => {
                a.node_class = NodeClass::OnBoundary;
                if mark {
                    a.is_marked = true;
                }
            }
            _ => return Err(invalid(OP_EU, "node has no surface data")),
        }
        Ok(())
    }

    /// `SmTreeNode::PropagateToParents` of `node`.
    pub fn propagate(&mut self, node: NodeId) -> Result<()> {
        self.base
            .tree_mut()
            .ok_or_else(|| invalid(OP_EU, "cache has no tree"))?
            .propagate_to_parents(node)
    }

    pub fn aux_mut(&mut self, node: NodeId) -> Result<&mut BezierAux2d<O>> {
        self.base.aux_mut(node)
    }
}
