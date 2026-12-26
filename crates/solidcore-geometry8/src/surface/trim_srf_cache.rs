// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! The trimmed surface cache `SmTrimSrfCache`: a surface cache whose decomposition
//! tree also records the face's trim curves (edge uses), vertices and poly edges per
//! node, classifies its nodes in, on or out of the face, and tests and classifies
//! parameter points against the face boundary.
//!
//! Upstream: `source/SMLib/src/SmTrimSrfCache.cpp`, `source/SMLib/inc/SmTrimSrfCache.h`.
//!
//! | Rust                                      | Upstream                                   |
//! |-------------------------------------------|--------------------------------------------|
//! | [`TrimSrfCache`]                          | `SmTrimSrfCache`                           |
//! | [`TrimSrfCache::new`]                     | `SmTrimSrfCache::SmTrimSrfCache`           |
//! | `Drop` (implicit)                         | `SmTrimSrfCache::~SmTrimSrfCache`          |
//! | [`TYPE`], [`TYPE_STRING`], [`TrimSrfCache::type_code`], [`TrimSrfCache::type_string`] | `GetType`, `GetTypeString` (`SM_COMMON`) |
//! | [`is_kind_of`], [`TrimSrfCache::is_kind_of`] | `SmTrimSrfCache::IsKindOf`              |
//! | [`TrimSrfCache::point_test`]              | `SmTrimSrfCache::PointTest`                |
//! | [`TrimSrfCache::point_classify`]          | `SmTrimSrfCache::PointClassify`            |
//! | [`TrimSrfCache::build_tree`], [`TrimSrfCache::build_tree_with_face`] | `SmTrimSrfCache::BuildTree` |
//! | [`TrimSrfCache::get_tree_with_face`]      | `SmSurfaceCache::GetTree` of a trimmed cache (virtual `BuildTree`) |
//! | [`TrimSrfCache::point_test_in`], [`TrimSrfCache::point_classify_in`] | `PointTest`, `PointClassify` over the given face |
//! | [`CacheFace`]                             | `GetFace()` and what the cache reads from the face and its B-rep |
//! | [`TrimSrfCache::bind_face`]                 | `GetFace()` with an explicit caller-handle mapping |
//! | [`TrimSrfCache::implant_edgeuse`]         | `SmTrimSrfCache::ImplantEdgeuse`           |
//! | [`TrimSrfCache::implant_poly_edge`], [`PolyEdgeInput`] | `SmTrimSrfCache::ImplantPolyEdge` |
//! | [`TrimSrfCache::implant_vertexuse`], [`VertexuseInput`] | `SmTrimSrfCache::ImplantVertexuse` |
//!
//! Deviations:
//! - **Inheritance.** `SmTrimSrfCache` derives from `SmSurfaceCache`; here it wraps a
//!   [`SurfaceCache`] ([`TrimSrfCache::base`], [`TrimSrfCache::base_mut`]) and adds
//!   the overriding methods. The constructor's `dAngleTolDeg` is handed to the base
//!   constructor's `dAngTolRad` unconverted, as upstream does: pass it as
//!   [`SurfaceCacheOptions::ang_tol_rad`].
//! - **Topology reads.** The topology objects are caller handles (`O`), so what the
//!   implant functions read from them is passed in: the edge use's UV trim curve
//!   (`SmEdgeuse::GetUVTrimCurve`), the vertex use's parameter point and vertex
//!   tolerance (`SmVertexuse::ComputeUVPoint`, `SmVertex::GetTolerance`), the poly
//!   edge's end points and tolerance and the surface of its original face
//!   (`SmPolyEdge::GetStartPoint`, `GetEndPoint`, `GetTolerance`,
//!   `GetPolyFace()->GetOriginalFace()->GetSurface()`). `GetFace()` is a
//!   [`CacheFace`] the caller gives ([`TrimSrfCache::build_tree_with_face`],
//!   [`TrimSrfCache::point_test_in`], [`TrimSrfCache::point_classify_in`]): the
//!   surface's owner is an object reference the cache cannot follow to the B-rep.
//!   Without it ([`TrimSrfCache::build_tree`], [`TrimSrfCache::point_test`],
//!   [`TrimSrfCache::point_classify`]) a face-owned surface stops at
//!   [`SurfaceCache::face`] ([`SolidError::Unported`]). `BuildTree` reads the natural
//!   domain of `GetFace()->GetSurface()` through [`CacheFace::natural_uv_domain`],
//!   falling back to the cache surface only when the adapter does not supply it.
//!   An explicit [`TrimSrfCache::bind_face`] validates the source owner key and
//!   records its caller handle without decoding the key as a topology id.
//!   `SubdivideNode` re-implants a moved edge use with its retained exact UV curve
//!   and resolved edge owner tolerance, without cloning it for either child.
//!   [`EdgeuseInput`] transfers that input into the cache; face construction resolves
//!   the tolerance through [`CacheFace::zone_tol_3d`], and `None` is reserved for
//!   ownerless standalone UV curves. Handle mapping retains the same tolerance.
//!   Poly edges retain their endpoints, tolerance and an evaluation copy of their
//!   original face surface;
//!   callers must reimplant an edited edge before subdividing, as for edge-use curves.
//! - **Node lists.** `SmTList::Prepend` onto a node's edge use, vertex and poly edge
//!   lists inserts at the front of the [`BezierAux2d`] `Vec`s (list order, head first).
//!   The list memory managers (`m_sVLMgr`, `m_sEdgeuseListMgr`) have no counterpart.
//! - **Temporary state.** `SmTemporaryChangeValue` (restored on every return) becomes
//!   explicit save / restore around the inner bodies.
//! - **Point testing.** Upstream's `BuildTree` stores whether the cache tests points
//!   (`m_bPointTestEnabled`): off for a standalone build (no face, a face without
//!   loop uses, or a B-rep in editing mode), on at the end of the face branch, which
//!   the branch's restore then overwrites with the value from before the build. The
//!   stored value thus depended on when and in which mode the tree was built, so the
//!   same face accepted or rejected the same point depending on what ran before. Here
//!   no build writes it: it stays on unless a caller switches it off for a scope,
//!   and a trimmed cache tests a point only when its face has loop uses, asked of the
//!   face at each test ([`TrimSrfCache::point_test_in`],
//!   [`SurfaceCache::point_test_with`], [`FaceQueries::face_has_loopuses`]). A surface
//!   with no face keeps every point.
//! - **Virtual dispatch.** `MarkFaceContainment` runs the base traversal through
//!   [`sc::FaceContainmentClassifier`], with the face as classifier. Point tests on
//!   an unwrapped base retain trimmed dispatch and require an operation-scoped
//!   [`FaceQueries`] service. A base fallback wrapped by [`TrimSrfCache::from_base`]
//!   keeps its untrimmed dispatch. Poly-edge reimplantation reads the retained
//!   geometry, visits the parent list head first and leaves that list intact, as native.
//! - **Recursion.** Edge implantation uses an explicit subdivision stack. Its
//!   nested reimplantation always disables subdivision, so that call chain has
//!   at most one nested implantation. Geometric subdivision retains the base
//!   cache's documented bounds; construction uses its containment guard.
//! - **Subdivision stop.** `ImplantEdgeuse` splits a leaf near the curve (or near a
//!   pole side) until it is smaller than the minimum node size, which it derives from
//!   the cache domain and the curve's box. Upstream subdivides whatever those are; a
//!   trim curve with a non-finite box (one evaluated on an invalid surface) makes the
//!   size NaN, no comparison with it is true, and the leaves at a pole split forever
//!   down to zero width. The port refuses a curve whose box is not finite, and a
//!   subdividing implant whose minimum node size is not a positive finite number,
//!   with [`SolidError::InvalidInput`] before splitting anything.
//! - **Unported callees** (all return [`SolidError::Unported`]): `SmSurface::GetFace`
//!   without a [`CacheFace`] (through [`SurfaceCache::face`]); `SmTol::GetZoneTol3d`
//!   and `SmFace::PointClassify` of [`TrimSrfCache::point_test`] /
//!   [`TrimSrfCache::point_classify`] without a [`CacheFace`].
//! - **Undefined behaviour.** Upstream dereferences a null face in `PointTest` /
//!   `PointClassify` of a cache whose surface has no face; the port returns
//!   `SM_ERR_NULL_POINTER`. A node without surface data in this cache gives
//!   [`SolidError::InvalidInput`].
//! - **Statuses.** `BuildTree`'s `SER(sSurfaceDomain.Intersect(sFaceDomain, ..))` of
//!   disjoint domains (no edge use grew the face domain) is the upstream status
//!   `SM_ERR_INVALID_INPUT` ([`SurfaceFailure::DisjointFaceDomain`]), not
//!   [`SolidError::InvalidInput`], so the cache factory falls back to the plain
//!   surface cache as `smsurf_GetSurfaceCache` does when `CacheMakeOrValidate` fails;
//!   a `GetTree` that builds a deferred tree returns the same status.
//! - **Not ported here.** `GetMemoryUsed` (the base class sum) and `Dump` (debug
//!   output).
pub(crate) use ::solidcore_geometry4::surface::trim_srf_cache::*;
pub(crate) use ::solidcore_geometry6::surface::trim_srf_cache::*;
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

/// The owning face of a trimmed surface cache's surface (`GetFace()`) and what
/// `BuildTree` and `PointClassify` read from it and its B-rep. The face, its loop uses,
/// edge uses and vertex uses are handles in the cache's object space (`O`); the B-rep
/// layer implements this over its records (`query::face::p2`), so the cache reaches
/// the face the surface's owner names without holding the B-rep.
pub trait CacheFace<O> {
    /// The face (`GetFace()`).
    fn face(&self) -> O;

    /// `GetFace()->GetBrep()->m_bEditingEnabled`.
    ///
    /// # Errors
    ///
    /// The implementor's (a face without B-rep).
    fn brep_editing_enabled(&self) -> Result<bool>;

    /// Sets `GetFace()->GetBrep()->m_bEditingEnabled`.
    ///
    /// # Errors
    ///
    /// The implementor's (a face without B-rep).
    fn set_brep_editing_enabled(&mut self, enabled: bool) -> Result<()>;

    /// Whether `BuildTree` implants the face's trims even while its B-rep is being
    /// edited. Not upstream, which builds the tree untrimmed then: a B-rep point
    /// classification answers against the face's current trims (WR-732, #2503). `false` by
    /// default, as upstream.
    fn implants_while_editing(&self) -> bool {
        false
    }

    /// `GetFace()->CreateUVTrimCurves(TRUE, NULL, NULL, ..)` (its gap statistics are
    /// not read).
    ///
    /// # Errors
    ///
    /// Those of `CreateUVTrimCurves`.
    fn create_uv_trim_curves(&mut self, k: &Kernel) -> Result<()>;

    /// `GetFace()->GetUpwardLoopuses(sLoopuses)`.
    ///
    /// # Errors
    ///
    /// The implementor's.
    fn upward_loopuses(&self) -> Result<Vec<O>>;

    /// Whether [`CacheFace::upward_loopuses`] is not empty (the point test asks it per
    /// point; an implementor answers it without listing the loop uses).
    ///
    /// # Errors
    ///
    /// The implementor's.
    fn has_loopuses(&self) -> Result<bool> {
        Ok(!self.upward_loopuses()?.is_empty())
    }

    /// `pLU->GetEdgeuses(sEUses)`.
    ///
    /// # Errors
    ///
    /// The implementor's.
    fn loopuse_edgeuses(&self, loopuse: O) -> Result<Vec<O>>;

    /// `pLU->GetVertexuses(sVUses)`.
    ///
    /// # Errors
    ///
    /// The implementor's (a null vertex use, which upstream dereferences).
    fn loopuse_vertexuses(&self, loopuse: O) -> Result<Vec<O>>;

    /// `SM_CAST_PTR(SmBSplineCurve, pEdgeuse->GetUVTrimCurve())` (`None` when there is
    /// none or it is no B-spline curve).
    ///
    /// # Errors
    ///
    /// The implementor's.
    fn edgeuse_uv_trim_curve(&self, edgeuse: O) -> Result<Option<BSplineCurve>>;

    /// Not upstream (T-5008): the memo of the UV trim curve
    /// [`Self::edgeuse_uv_trim_curve`] copies, shared with the curve the topology keeps,
    /// so a tree build of a later state of the face finds the tessellation an earlier
    /// build made of the same curve. `None` (the default) when there is none to share.
    ///
    /// # Errors
    ///
    /// The implementor's.
    fn edgeuse_uv_trim_memo(&self, _edgeuse: O) -> Result<Option<TrimCurveMemo>> {
        Ok(None)
    }

    /// `pVertexuse->ComputeUVPoint(sUV)` (`bOKToMakeUVTrimCurve` default `TRUE`).
    ///
    /// # Errors
    ///
    /// Those of `ComputeUVPoint`.
    fn vertexuse_uv_point(&mut self, k: &Kernel, vertexuse: O) -> Result<Point2>;

    /// `pVertexuse->GetVertex()->GetTolerance()`.
    ///
    /// # Errors
    ///
    /// The implementor's (a vertex use without vertex).
    fn vertexuse_vertex_tolerance(&self, vertexuse: O) -> Result<f64>;

    /// `SmTol::GetZoneTol3d(pObject)` of the face or of an object a node records.
    ///
    /// # Errors
    ///
    /// The implementor's.
    fn zone_tol_3d(&self, k: &Kernel, object: O) -> Result<f64>;

    /// The natural domain of `GetFace()->GetSurface()`, when available. It can
    /// differ from the generated surface whose decomposition is being cached.
    /// `None` preserves the cache-surface domain for adapters without this query.
    ///
    /// # Errors
    ///
    /// The implementor's (for example, a face without a surface).
    fn natural_uv_domain(&self) -> Result<Option<Extent2d>> {
        Ok(None)
    }

    /// `GetFace()->PointClassify(uv, tol, FALSE, TRUE, sPC)` into a fresh
    /// `SmPointClassification(tol)`: its class (`SmPointClassificationType`) and
    /// object.
    ///
    /// # Errors
    ///
    /// Those of `SmFace::PointClassify`.
    fn point_classify(
        &mut self,
        k: &Kernel,
        uv_point: Point2,
        src_zone_tol_3d: f64,
    ) -> Result<(i32, Option<O>)>;
}

/// [`CacheFace`] as `MarkFaceContainment`'s classifier: `PointClassify` dispatches to
/// [`TrimSrfCache::point_classify_in`].
pub struct FaceClassifier<'f, O>(&'f mut dyn CacheFace<O>);

impl<O> sc::FaceContainmentClassifier<O> for FaceClassifier<'_, O> {
    fn zone_tol_3d(&mut self, k: &Kernel, face: O) -> Result<f64> {
        self.0.zone_tol_3d(k, face)
    }

    fn point_classify(
        &mut self,
        k: &Kernel,
        uv_point: Point2,
        src_zone_tol_3d: f64,
    ) -> Result<(i32, Option<O>)> {
        classify_in_face(k, self.0, uv_point, src_zone_tol_3d)
    }
}

/// The body of `SmTrimSrfCache::PointClassify` over the cache's face.
fn classify_in_face<O>(
    k: &Kernel,
    face: &mut dyn CacheFace<O>,
    uv_point: Point2,
    src_zone_tol_3d: f64,
) -> Result<(i32, Option<O>)> {
    // Classify the Point against the surface->Face
    let (class, object) = face.point_classify(k, uv_point, src_zone_tol_3d)?;

    // set output
    let object = if class == POINT_CLASS_UNKNOWN {
        None
    } else {
        object
    };
    Ok((class, object))
}

/// The curve cache of `geometry`'s trim curve that `ImplantEdgeuse` builds and
/// tessellates with `off_axis_tolerance`. Not upstream (T-5008): taken from `memo` when
/// an earlier build made it with the same key (the kernel's memo key with the owner zone
/// tolerance, and the off-axis tolerance), and left there when built; a fresh build of
/// the same key is the same cache. No memo while a finite proof meters the work or when
/// the kernel's curve cache memo is off.
///
/// # Errors
///
/// Those of [`CurveCache::tessellate`].
fn trim_curve_cache(
    k: &Kernel,
    geometry: &EdgeuseGeometry,
    off_axis_tolerance: f64,
    memo: Option<&TrimCurveMemo>,
) -> Result<Arc<CurveCache<()>>> {
    let key = memo
        .filter(|_| k.context.proof_work().is_none())
        .and_then(|memo| {
            CurveMemoKey::of_kernel(k).map(|kernel| {
                (
                    memo,
                    TrimTessellationKey {
                        kernel: kernel.with_owner_zone_tol(geometry.owner_zone_tol_3d),
                        off_axis_tolerance_bits: off_axis_tolerance.to_bits(),
                    },
                )
            })
        });
    if let Some(hit) = key.and_then(|(memo, key)| memo.0.trim_tessellation(&key)) {
        return Ok(hit);
    }
    let eu_curve = &geometry.curve;
    let mut cc: CurveCache<()> = CurveCache::new(
        Curve::from(eu_curve.clone_exact()),
        eu_curve.natural_interval(),
        CurveCacheOptions {
            make_full_tree: true,
            chord_height_tolerance: 0.0,
            angle_tol_deg: 20.0,
            off_axis_tolerance,
            min_segments: 0,
            compute_aux_tree_data: true,
            ..CurveCacheOptions::default()
        },
    );
    cc.set_owner_zone_tol_3d(geometry.owner_zone_tol_3d);
    cc.tessellate(k)?;
    let cache = Arc::new(cc);
    if let Some((memo, key)) = key {
        memo.0.store_trim_tessellation(&key, &cache);
    }
    Ok(cache)
}

/// Methods of [`TrimSrfCache`] that need more than its own crate has.
pub trait TrimSrfCacheInGeometry8<O: Copy + PartialEq>: Sized {
    fn point_classify_in(
        &self,
        k: &Kernel,
        face: &mut dyn CacheFace<O>,
        uv_point: Point2,
        src_zone_tol_3d: f64,
    ) -> Result<(i32, Option<O>)>;
    fn build_tree(&mut self, k: &Kernel) -> Result<()>;
    fn build_tree_with_face(&mut self, k: &Kernel, face: &mut dyn CacheFace<O>) -> Result<()>;
    fn build_tree_in(&mut self, k: &Kernel, face: Option<&mut dyn CacheFace<O>>) -> Result<()>;
    fn build_tree_body(&mut self, k: &Kernel, face: Option<&mut dyn CacheFace<O>>) -> Result<bool>;
    fn implant_face(&mut self, k: &Kernel, face: &mut dyn CacheFace<O>) -> Result<bool>;
    fn implant_face_body(&mut self, k: &Kernel, face: &mut dyn CacheFace<O>) -> Result<bool>;
    fn implant_edgeuse_with_memo(
        &mut self,
        k: &Kernel,
        input: EdgeuseInput<O>,
        do_subdivision: bool,
        face_extent: &mut Extent2d,
        opt_tree_node: Option<NodeId>,
        memo: Option<&TrimCurveMemo>,
    ) -> Result<()>;
    #[allow(clippy::too_many_lines)]
    fn implant_retained_edgeuse(
        &mut self,
        k: &Kernel,
        index: usize,
        do_subdivision: bool,
        face_extent: &mut Extent2d,
        opt_tree_node: Option<NodeId>,
        memo: Option<&TrimCurveMemo>,
    ) -> Result<()>;
    fn subdivide_node(
        &mut self,
        k: &Kernel,
        node: NodeId,
        dir: SurfParamType,
    ) -> Result<(NodeId, NodeId)>;
    fn implant_vertexuse(
        &mut self,
        k: &Kernel,
        input: VertexuseInput<O>,
        face_extent: &mut Extent2d,
    ) -> Result<()>;
}

impl<O: Copy + PartialEq> TrimSrfCacheInGeometry8<O> for TrimSrfCache<O> {
    /// [`TrimSrfCache::point_classify`] with the surface's face given (`GetFace()`).
    ///
    /// # Errors
    ///
    /// Those of the face classification.
    fn point_classify_in(
        &self,
        k: &Kernel,
        face: &mut dyn CacheFace<O>,
        uv_point: Point2,
        src_zone_tol_3d: f64,
    ) -> Result<(i32, Option<O>)> {
        self.check_face_binding(face.face())?;
        classify_in_face(k, face, uv_point, src_zone_tol_3d)
    }

    /// Builds a standalone surface's decomposition tree (`BuildTree`). A face-owned
    /// surface requires [`Self::build_tree_with_face`] to prepare and implant its
    /// actual trims; opaque handles alone cannot service that build.
    ///
    /// # Errors
    ///
    /// Those of tree construction; [`SolidError::Unported`] for a face-owned surface
    /// without a [`CacheFace`] adapter.
    fn build_tree(&mut self, k: &Kernel) -> Result<()> {
        self.build_tree_in(k, None)
    }

    /// [`TrimSrfCache::build_tree`] with the surface's face given (`GetFace()`): `face`
    /// must be the face owning the cache's surface. Its UV trim curves are created
    /// (`CreateUVTrimCurves`, which changes the B-rep) and its edge uses and vertex uses
    /// implanted unless its B-rep is being edited.
    ///
    /// # Errors
    ///
    /// Those of the tree construction, of the face reads, the implanting and the
    /// classification.
    fn build_tree_with_face(&mut self, k: &Kernel, face: &mut dyn CacheFace<O>) -> Result<()> {
        self.check_face_binding(face.face())?;
        self.build_tree_in(k, Some(face))
    }

    fn build_tree_in(&mut self, k: &Kernel, face: Option<&mut dyn CacheFace<O>>) -> Result<()> {
        // prevent bad recursion back into BuildTree
        let saved = self.base.face_containment_done;
        let fresh_tree = self.base.tree().is_none();
        self.base.face_containment_done = FaceContainment::UnderConstruction;
        let result = self.build_tree_body(k, face);
        self.finish_build(result, saved, fresh_tree)
    }

    /// `BuildTree` inside the face containment guard; `true` when the guard was
    /// cleared (containment done).
    fn build_tree_body(&mut self, k: &Kernel, face: Option<&mut dyn CacheFace<O>>) -> Result<bool> {
        // Build m_ptree surface subdivision tree when it does not exist
        if self.base.tree().is_none() {
            surface_cache_build_tree(&mut self.base, k)?;
        }

        // skip inserting UVTrimCurves and classifying node containment
        //   when Surface is not owned by a face (no UVTrimCurves to process)
        //     or Brep Editing is enabled (face data structure may be in an intermediate state)
        // (`GetFace()`: the caller's face, else the surface's owner, which has no
        // handle here when it is a face)
        let face = if let Some(f) = face {
            Some(f)
        } else {
            self.base.face()?;
            // A bound handle is not a mutable topology service. Do not silently
            // turn a face-owned cache into an untrimmed rectangle without one.
            if self.base.surface().face()?.is_some() {
                return Err(SolidError::unported(
                    "TrimSrfCache::build_tree_with_face for a face-owned surface",
                    "surface.trim_srf_cache",
                ));
            }
            None
        };
        let mut cleared = false;
        let editing_face = match face {
            None => None,
            Some(f) => {
                if f.brep_editing_enabled()? && !f.implants_while_editing() {
                    None
                } else {
                    Some(f)
                }
            }
        };
        match editing_face {
            None => self.set_standalone_flags(),
            Some(f) => {
                // SmTemporaryChangeValue restores point testing on every exit.
                let saved_point_test = self.base.point_test_enabled;
                self.base.point_test_enabled = false;
                let result = self.implant_face(k, f);
                self.base.point_test_enabled = saved_point_test;
                cleared = result?;
            }
        }
        Ok(cleared)
    }

    /// The face branch of `BuildTree` (editing disabled in the brep): implant every
    /// edge use and vertex use, reduce the cache domain to the face domain and
    /// classify the nodes. `true` when the face containment is done.
    fn implant_face(&mut self, k: &Kernel, face: &mut dyn CacheFace<O>) -> Result<bool> {
        let saved_editing = face.brep_editing_enabled()?;
        face.set_brep_editing_enabled(true)?;
        let result = self.implant_face_body(k, face);
        // SmTemporaryChangeValue restores the brep editing flag on errors too.
        face.set_brep_editing_enabled(saved_editing)?;
        result
    }

    fn implant_face_body(&mut self, k: &Kernel, face: &mut dyn CacheFace<O>) -> Result<bool> {
        // create UVTrimCurve for every face->edge
        let created = face.create_uv_trim_curves(k);
        // Creation may raise the owning face's tolerance even on an error.
        // Refresh the evaluation copy before propagating either failure.
        let refreshed = face
            .zone_tol_3d(k, face.face())
            .map(|tol| self.base.set_owner_zone_tol_3d(tol));
        created?;
        refreshed?;

        // Now implant edgeuses and vertexuses into the cache tree
        let loopuses = face.upward_loopuses()?;
        let mut face_domain = Extent2d::new();

        // do subdivision on nonPlanar faces.
        let do_subdivision = !self.base.surface().is_kind_of(PLANE_TYPE)?;

        // for every loopuse - implant edgeuses into TrimSurfaceCache
        for &lu in &loopuses {
            for eu in face.loopuse_edgeuses(lu)? {
                let curve = face.edgeuse_uv_trim_curve(eu)?;
                let memo = face.edgeuse_uv_trim_memo(eu)?;
                self.implant_edgeuse_with_memo(
                    k,
                    EdgeuseInput {
                        edgeuse: eu,
                        owner_zone_tol_3d: curve
                            .as_ref()
                            .map(|_| face.zone_tol_3d(k, eu))
                            .transpose()?,
                        uv_trim_curve: curve,
                    },
                    do_subdivision,
                    &mut face_domain,
                    None,
                    memo.as_ref(),
                )?;
            }
        }

        // for every Loopuse - implant every vertexuse into the TrimSurfCache
        for &lu in &loopuses {
            for vu in face.loopuse_vertexuses(lu)? {
                let input = VertexuseInput {
                    vertexuse: vu,
                    uv_point: face.vertexuse_uv_point(k, vu)?,
                    vertex_tolerance: face.vertexuse_vertex_tolerance(vu)?,
                };
                self.implant_vertexuse(k, input, &mut face_domain)?;
            }
        }

        // set SurfaceCacheDomain as SurfaceNaturalDomain/FaceDomain intersection
        let surface_domain = match face.natural_uv_domain()? {
            Some(d) => d,
            None => self.base.surface().natural_uv_domain_with_nurb(k)?,
        };
        // SER: disjoint domains (a face domain no edge use grew) are the status
        // SM_ERR_INVALID_INPUT, a failed build the cache factory falls back from
        let domain = surface_domain
            .intersect(&face_domain)
            .map_err(|_| SolidError::surface(OP_BUILD, SurfaceFailure::DisjointFaceDomain))?;
        self.base.set_uv_domain(domain);

        // When the surface has UVTrimCurves
        if loopuses.is_empty() {
            // there are no UVTrimCurves - treat as a standalone surface
            self.set_standalone_flags();
            Ok(false)
        } else {
            // mark state to run Solvers for TrimSurfaces (point testing is not set
            // here: the face's loop uses decide it when a point is tested)
            self.base.process_boundary_curves = false;
            self.base.have_t_surface_cache = true;

            // Classify every TrimSurfCache Node not on a boundary as INSIDE or OUTSIDE
            //
            // (the virtual `MarkFaceContainment`, whose `PointClassify` is this cache's
            // `SmTrimSrfCache::PointClassify` over the face)
            self.base
                .mark_face_containment_with(k, &mut FaceClassifier(face))?;
            // set a permament value into m_bFaceContainment
            self.base.face_containment_done = FaceContainment::Done;
            Ok(true)
        }
    }

    /// [`Self::implant_edgeuse`] taking the trim curve's tessellation from `memo` when
    /// it holds one of the same key, and leaving the one it makes there.
    fn implant_edgeuse_with_memo(
        &mut self,
        k: &Kernel,
        input: EdgeuseInput<O>,
        do_subdivision: bool,
        face_extent: &mut Extent2d,
        opt_tree_node: Option<NodeId>,
        memo: Option<&TrimCurveMemo>,
    ) -> Result<()> {
        let geometry = EdgeuseGeometry {
            curve: input
                .uv_trim_curve
                .ok_or_else(|| SolidError::surface(OP_EU, SurfaceFailure::EdgeuseHasNoTrimCurve))?,
            owner_zone_tol_3d: input.owner_zone_tol_3d,
        };
        let index = if let Some(index) = self
            .edgeuse_curves
            .iter()
            .position(|(handle, _)| *handle == input.edgeuse)
        {
            let (_, retained) = self
                .edgeuse_curves
                .get_mut(index)
                .ok_or_else(|| invalid(OP_EU, "edge use has no retained geometry"))?;
            *retained = geometry;
            index
        } else {
            let index = self.edgeuse_curves.len();
            self.edgeuse_curves.push((input.edgeuse, geometry));
            index
        };
        self.implant_retained_edgeuse(k, index, do_subdivision, face_extent, opt_tree_node, memo)
    }

    #[allow(clippy::too_many_lines)]
    fn implant_retained_edgeuse(
        &mut self,
        k: &Kernel,
        index: usize,
        do_subdivision: bool,
        face_extent: &mut Extent2d,
        opt_tree_node: Option<NodeId>,
        memo: Option<&TrimCurveMemo>,
    ) -> Result<()> {
        let (edgeuse, geometry) = self
            .edgeuse_curves
            .get(index)
            .ok_or_else(|| invalid(OP_EU, "edge use has no retained geometry"))?;
        let edgeuse = *edgeuse;
        let eu_curve = &geometry.curve;

        // set up for poles
        let (poles, u_ivl, v_ivl, u_tol, v_tol) = {
            let uv_domain = self.base.surface().natural_uv_domain_with_nurb(k)?;

            // save natural domain sizes
            let u_ivl = uv_domain.u_interval();
            let v_ivl = uv_domain.v_interval();
            let u_tol = u_ivl.length() / 100.0;
            let v_tol = v_ivl.length() / 100.0;

            // list m_sUVDomain boundaries near SrfNaturalDomain boundaries
            let d = self.base.uv_domain();
            let mut poles = u64::from((d.min().x - u_ivl.min()).abs() < u_tol)
                + (if (d.min().y - v_ivl.min()).abs() < v_tol {
                    2
                } else {
                    0
                })
                + (if (d.max().x - u_ivl.max()).abs() < u_tol {
                    4
                } else {
                    0
                })
                + (if (d.max().y - v_ivl.max()).abs() < v_tol {
                    8
                } else {
                    0
                });

            // eliminate boundaries which are not poles
            if poles != 0 {
                let srf_poles = surface_singularities(k, self.base.surface())?;
                poles &= srf_poles;
            }
            (poles, u_ivl, v_ivl, u_tol, v_tol)
        };

        // sCurveBBox = EUCurve 2D Bounding Box expanded by tolerance
        let bbox = eu_curve
            .calculate_bounding_box(
                &eu_curve.natural_interval(),
                BoundingBoxRequest {
                    normal: true,
                    ..BoundingBoxRequest::default()
                },
            )?
            .normal
            .ok_or_else(|| invalid(OP_EU, "no curve box"))?;
        let corners = [bbox.min().x, bbox.min().y, bbox.max().x, bbox.max().y];
        // (not upstream) every size below derives from this box: see the module docs
        if !corners.iter().all(|c| c.is_finite()) {
            return Err(invalid(OP_EU, "trim curve box is not finite"));
        }
        let [x0, y0, x1, y1] = corners;
        let mut curve_bbox = Extent2d::from_bounds(x0, y0, x1, y1);
        let expand = (1.0 + curve_bbox.size().length()) * EFF_ZERO_SQRT;
        curve_bbox.expand_absolute(expand);

        // when EUCurve is a line - get its local values
        let line = eu_curve
            .is_line(4, ZONE_TOL_3D / 10.0)?
            .map(|(p, v)| (Point2::new(p.x, p.y), Vec2::new(v.x, v.y)));

        // Compute OffAxisTolerance - maximum size of non largest component
        //                            of the bounding box of the curve segment.
        let mut diff = self.base.uv_domain().size();
        let mut scale = 1.0;

        let mut clamp_node_growth = false;
        if diff.x > diff.y * 20.0 {
            clamp_node_growth = true;
            scale = diff.x / diff.y;
        }
        if diff.y > diff.x * 20.0 {
            clamp_node_growth = true;
            scale = diff.x / diff.y;
        }
        // Scale things to smaller size if one dimension of UV domain is
        // very large compared to the other.
        if diff.x > diff.y * 100.0 {
            diff.x /= 100.0;
        } else if diff.x > diff.y * 10.0 {
            diff.x = diff.y * 10.0;
        }

        if diff.y > diff.x * 100.0 {
            diff.y /= 100.0;
        } else if diff.y > diff.x * 10.0 {
            diff.y = diff.x * 10.0;
        }

        let uv_size = diff.length();
        let off_axis_tolerance = uv_size / self.base.trim_subdivision_factor;
        let mut min_node_size_squared = off_axis_tolerance * off_axis_tolerance;

        // increase dMinNodeSizeSquared when working on very long lines
        if line.is_some() {
            let line_size = curve_bbox.size().length() / 10.0;
            min_node_size_squared = max2(min_node_size_squared, line_size * line_size);
        }

        // (not upstream) the subdivision stops only below a positive finite size
        if do_subdivision && !(min_node_size_squared.is_finite() && min_node_size_squared > 0.0) {
            return Err(invalid(
                OP_EU,
                "minimum node size is not a positive finite number",
            ));
        }

        // sMinSize
        let mut min_size = Vec2::new(0.0, 0.0);
        if clamp_node_growth {
            let diff2 = self.base.uv_domain().size();
            min_size = diff2 / self.base.trim_subdivision_factor;
        }

        // find all tree nodes that intersect sCurveBBox - use pOptTreeNode if given
        let nodes = match opt_tree_node {
            None => find_uv_nodes(&mut self.base, k, &curve_bbox, true)?,
            Some(n) => vec![n],
        };

        // no work - no nodes
        if nodes.is_empty() {
            return Ok(());
        }

        // Create the curve cache for nonLinear EUCurves
        let curve_cache = if line.is_none() {
            Some(trim_curve_cache(k, geometry, off_axis_tolerance, memo)?)
        } else {
            None
        };

        // for every node that intersects the EUCurve bounding box
        let mut stack: Vec<NodeId> = Vec::new();
        for &start in &nodes {
            // init stack with current node
            stack.push(start);

            // while nodes exist in the stack
            while let Some(node) = stack.pop() {
                // skip non-leaf nodes
                let tree = self
                    .base
                    .tree()
                    .ok_or_else(|| invalid(OP_EU, "cache has no tree"))?;
                if tree.node(node)?.child1.is_some() {
                    continue;
                }

                // sNodeBBox = this node's 2D bounding box
                let node_dom = self.base.aux(node)?.uv_domain;
                let node_bbox =
                    Extent3d::from_points(Vec3::from(node_dom.min()), Vec3::from(node_dom.max()));

                // nodes by position
                let keep_for_position = match (&curve_cache, line) {
                    // when working with nonlinear curves - keep nodes that intersect the curve cache
                    (Some(cc), _) => cc
                        .tree()
                        .ok_or_else(|| invalid(OP_EU, "curve cache has no tree"))?
                        .intersects_box(&node_bbox)?,
                    // when working with lines - skip nodes too far from line
                    (None, Some((line_point, line_vec))) => {
                        // First do bounding box check (uv).
                        let mut keep =
                            !curve_bbox.are_disjoint(&Extent2d::from_extent3d(&node_bbox), 0.0);
                        // BBoxes intersect, check against line.
                        if keep {
                            keep = node_dom
                                .intersect_with_infinite_line(line_point, line_vec, None, None)
                                .is_some();
                        }
                        keep
                    }
                    (None, None) => false,
                };

                // also keep nodes near poles
                let mut keep_for_pole = false;
                if poles != 0 && !keep_for_position {
                    keep_for_pole = ((poles & SS_UMIN) != 0
                        && (node_dom.min().x - u_ivl.min()).abs() < u_tol)
                        || ((poles & SS_UMAX) != 0
                            && (node_dom.max().x - u_ivl.max()).abs() < u_tol)
                        || ((poles & SS_VMIN) != 0
                            && (node_dom.min().y - v_ivl.min()).abs() < v_tol)
                        || ((poles & SS_VMAX) != 0
                            && (node_dom.max().y - v_ivl.max()).abs() < v_tol);
                }

                // skip nodes too far away from this node's bounding box
                if !keep_for_position && !keep_for_pole {
                    continue;
                }

                // When not doing subdividing, when node is small enough
                let uv_diff = node_dom.size();
                if !do_subdivision
                    || uv_diff.length_squared() < min_node_size_squared
                    || uv_diff.x < min_size.x
                    || uv_diff.y < min_size.y
                {
                    // mark the AuxData as on the boundary, add the Edgeuse to the
                    // AuxData's curve list, propagate state change to ancestors
                    self.set_on_boundary(node, true)?;
                    self.aux_mut(node)?.edgeuse_list.insert(0, edgeuse);
                    self.propagate(node)?;
                } else {
                    // subdivide the node's largest UV direction
                    let dir = if uv_diff.x > uv_diff.y * scale {
                        SurfParamType::U
                    } else {
                        SurfParamType::V
                    };

                    // promote leaf node into a parent->Child(1,2) triplet
                    let (c1, c2) = self.subdivide_node(k, node, dir)?;

                    // put the children on the stack
                    stack.push(c1);
                    stack.push(c2);
                }
            }
        }

        // Update the domain of the face extents
        if face_extent.is_init() || face_extent.has_negative_area() {
            *face_extent = curve_bbox;
        } else {
            *face_extent = curve_bbox.union(face_extent);
        }

        // all done
        Ok(())
    }

    /// `SmSurfaceCache::SubdivideNode(node, dir, TRUE, NULL)` on this cache: the two new
    /// children. A parent on the boundary moves its edge uses into them through the
    /// trimmed surface cache's `ImplantEdgeuse(pEU, FALSE, sTempExt, pNode)` (virtual
    /// upstream), last first, and its poly edges through `ImplantPolyEdge`.
    ///
    /// # Errors
    ///
    /// Those of [`SurfaceCache::subdivide_node_split`]. `InvalidInput` for a polygon
    /// edge handle inserted directly into the base lists without its geometry. An
    /// edge use's `GetUVTrimCurve` is the curve it was implanted with.
    fn subdivide_node(
        &mut self,
        k: &Kernel,
        node: NodeId,
        dir: SurfParamType,
    ) -> Result<(NodeId, NodeId)> {
        const OP: &str = "surface::trim_srf_cache::TrimSrfCache::subdivide_node";
        if let Some((node1, node2)) = self.base.subdivide_node_split(k, node, dir, true)? {
            if self.base.aux(node)?.poly_edge_list.is_empty() {
                // for every edge use in the parent node, last first
                while let Some(eu) = self.base.aux(node)?.edgeuse_list.last().copied() {
                    // implant the edge use in both children without subsequent
                    // subdivision (the status is ignored)
                    let index = self.edgeuse_curves.iter().position(|(e, _)| *e == eu);
                    for child in [node1, node2] {
                        let mut temp_ext = Extent2d::new();
                        let r = if let Some(index) = index {
                            self.implant_retained_edgeuse(
                                k,
                                index,
                                false,
                                &mut temp_ext,
                                Some(child),
                                None,
                            )
                        } else {
                            // an edge use handle inserted directly into the base
                            // lists (through `base_mut`) has no implanted curve
                            Err(SolidError::surface(
                                OP_EU,
                                SurfaceFailure::EdgeuseHasNoTrimCurve,
                            ))
                        };
                        if let Err(e) = r {
                            if e.is_unported_or_cancelled() {
                                return Err(e);
                            }
                        }
                    }
                    self.base.aux_mut(node)?.edgeuse_list.pop();
                }
            } else {
                // Native GetAllNodes visits head first and leaves the parent's list
                // intact. Each child's Prepend reverses that order independently.
                let poly_edges = self.base.aux(node)?.poly_edge_list.clone();
                for pe in poly_edges {
                    for child in [node1, node2] {
                        let geometry = self
                            .poly_edge_geometry
                            .iter()
                            .find(|(handle, _)| *handle == pe)
                            .map(|(_, geometry)| geometry)
                            .ok_or_else(|| invalid(OP, "polygon edge has no retained geometry"))?;
                        let domain = self.base.aux(child)?.uv_domain;
                        // The native caller ignores ordinary implantation errors.
                        let embed = match poly_edge_in_domain(k, &geometry.input(pe), domain) {
                            Ok(embed) => embed,
                            Err(e) if e.is_unported_or_cancelled() => return Err(e),
                            Err(_) => continue,
                        };
                        if embed {
                            self.set_on_boundary(child, false)?;
                            self.aux_mut(child)?.poly_edge_list.insert(0, pe);
                        }
                    }
                }
            }
        }
        let n = self
            .base
            .tree()
            .ok_or(SolidError::InvalidInput {
                operation: OP,
                reason: "cache has no tree",
            })?
            .node(node)?;
        match (n.child1, n.child2) {
            (Some(c1), Some(c2)) => Ok((c1, c2)),
            _ => Err(SolidError::InvalidInput {
                operation: OP,
                reason: "split node has no children",
            }),
        }
    }

    /// Embeds a vertex use into the decomposition (`ImplantVertexuse`): every leaf
    /// meeting the point's parametric tolerance box (widened to a whole pole side) is
    /// marked on the boundary and gets the vertex use; `face_extent` grows by the box.
    ///
    /// # Errors
    ///
    /// Those of the tree, of `Evaluate1stDerivatives` and of
    /// [`SurfaceCache::find_uv_nodes`] and `GetSingularities`.
    fn implant_vertexuse(
        &mut self,
        k: &Kernel,
        input: VertexuseInput<O>,
        face_extent: &mut Extent2d,
    ) -> Result<()> {
        let _ = k;
        // locals: UVPoint, Vertex, 3D Surface Properties
        let uv = input.uv_point;
        let (_pnt, du, dv) = evaluate_1st_derivatives(k, self.base.surface(), uv)?;

        // get surface u and v speeds
        let mut du_len = du.length();
        let mut dv_len = dv.length();

        // keep the parameter space tolerance from getting too long and skinny
        if du_len < dv_len / 10.0 {
            du_len = dv_len;
        }
        if dv_len < du_len / 10.0 {
            dv_len = du_len;
        }

        // pick u and v tolerance
        let mut uv_tol = Vec2::new(
            input.vertex_tolerance / du_len,
            input.vertex_tolerance / dv_len,
        );

        // expand the UV tolerances when near surface poles
        let uv_domain = self.base.surface().natural_uv_domain_with_nurb(k)?;
        let u_ivl = uv_domain.u_interval();
        let v_ivl = uv_domain.v_interval();
        let u_tol = u_ivl.length() / 100.0;
        let v_tol = v_ivl.length() / 100.0;

        // Get boundaries close to sUV
        let mut poles = u64::from((uv.x - u_ivl.min()).abs() < u_tol)
            + (if (uv.y - v_ivl.min()).abs() < v_tol {
                2
            } else {
                0
            })
            + (if (uv.x - u_ivl.max()).abs() < u_tol {
                4
            } else {
                0
            })
            + (if (uv.y - v_ivl.max()).abs() < v_tol {
                8
            } else {
                0
            });

        // when sUV is close enough to boundaries for a pole check
        if poles != SS_NONE {
            // only check those boundaries which are poles
            poles &= surface_singularities(k, self.base.surface())?;

            // when UV point is in constant U singular side
            if (poles & SS_UMIN) != 0 || (poles & SS_UMAX) != 0 {
                uv_tol.y = v_ivl.length();
            }

            // when UV point is in constant V singular side
            if (poles & SS_VMIN) != 0 || (poles & SS_VMAX) != 0 {
                uv_tol.x = u_ivl.length();
            }
        }

        // set point extent to include the point and its tolerance
        let uv_ext = Extent2d::from_points(uv - uv_tol, uv + uv_tol);

        // get all nodes that intersect the point extent
        let nodes = find_uv_nodes(&mut self.base, k, &uv_ext, false)?;

        // for every intersecting node
        for node in nodes {
            // skip non-leaf nodes
            let tree = self
                .base
                .tree()
                .ok_or_else(|| invalid(OP_VU, "cache has no tree"))?;
            if tree.node(node)?.child1.is_some() {
                continue;
            }

            // mark node as on boundary, add vertexuse to node's vertex list,
            // propagate state change to ancestors
            self.set_on_boundary(node, true)?;
            self.aux_mut(node)?.vertex_list.insert(
                0,
                sc::VertexListItem {
                    vertexuse: Some(input.vertexuse),
                    uv_point: uv,
                    uv_tol,
                },
            );
            self.propagate(node)?;
        }

        // Update the domain of the face extents
        let size = face_extent.size();
        if size.x < 0.0 || size.y < 0.0 {
            *face_extent = uv_ext;
        } else {
            *face_extent = uv_ext.union(face_extent);
        }

        // all done
        Ok(())
    }
}

// ---- shared construction and geometry operations ------------------------------------

/// `SmSurfaceCache::BuildTree(&sBezierBlock)` (base class tree construction for a derived
/// cache, which finishes it), or the tree it would build, kept on the surface
/// ([`SurfaceCache::build_tree_for_derived_cache`]).
fn surface_cache_build_tree<O: Copy + PartialEq>(
    cache: &mut SurfaceCache<O>,
    k: &Kernel,
) -> Result<()> {
    cache.build_tree_for_derived_cache(k)
}

/// `SmSurfaceCache::FindUVNodes`.
fn find_uv_nodes<O: Copy + PartialEq>(
    cache: &mut SurfaceCache<O>,
    k: &Kernel,
    uv_box: &Extent2d,
    near_poles: bool,
) -> Result<Vec<NodeId>> {
    cache.find_uv_nodes(k, uv_box, near_poles)
}

/// `SmSurface::GetSingularities`: the `SM_SS_*` sides that are poles.
fn surface_singularities(k: &Kernel, surface: &Surface) -> Result<u64> {
    Ok(u64::from(
        surface.get_singularities(k, false, false)?.singular,
    ))
}

/// `SmSurface::Evaluate1stDerivatives(uv, TRUE, TRUE, ..)`: point, `dS/du`, `dS/dv`.
///
/// When wiring, keep upstream's flag arguments exactly: `(uv, TRUE, TRUE, ..)`
/// (`SmTrimSrfCache.cpp:856`).
fn evaluate_1st_derivatives(
    k: &Kernel,
    surface: &Surface,
    uv: Point2,
) -> Result<(Point3, Vec3, Vec3)> {
    crate::surface::surface::p1::evaluate_1st_derivatives(
        k,
        surface,
        uv,
        crate::nurbs::knots::Side::Left,
        crate::nurbs::knots::Side::Left,
    )
}

/// The geometric test shared by initial polygon-edge implantation and subdivision.
pub fn poly_edge_in_domain<O>(
    k: &Kernel,
    input: &PolyEdgeInput<'_, O>,
    domain: Extent2d,
) -> Result<bool> {
    // get segment endpoints
    let start = Point2::new(input.start.x, input.start.y);
    let end = Point2::new(input.end.x, input.end.y);

    // Tolerance: get uv space tols, expand the uv domain of the node by tols
    let tol_3d = input.tolerance;
    let mid_uv = (start + end) / 2.0;
    let tol_u = map_to_2d(k, tol_3d, mid_uv, Vec2::new(1.0, 0.0), input.surface)?;
    let tol_v = map_to_2d(k, tol_3d, mid_uv, Vec2::new(0.0, 1.0), input.surface)?;
    let tol_expansion = Vec2::new(tol_u, tol_v);

    let mut domain_exp = domain;
    domain_exp.expand_absolute_vec(tol_expansion * 10.0);

    // locals for intersection test with node domain
    let line_vec = end - start;
    let is_degenerate = line_vec.x.abs() <= tol_u && line_vec.y.abs() <= tol_v;
    let unit = Extent1d::from_min_max(0.0, 1.0);

    // testing to see if node contains the start/end points of PolyEdge or
    // PolyEdge intersects the domain
    let mut embed = true;
    if !domain_exp.contains_point(start, 0.0) && !domain_exp.contains_point(end, 0.0) {
        if is_degenerate {
            embed = false;
        } else {
            match domain.intersect_with_infinite_line(start, line_vec, None, None) {
                None => embed = false,
                Some(ivl) => {
                    if ivl.intersect(&unit).is_err() {
                        embed = false;
                    }
                }
            }
        }
    }

    Ok(embed)
}

/// `SmTol::MapTo2d(tol, uv, dir, surface)`.
fn map_to_2d(k: &Kernel, tol_3d: f64, uv: Point2, dir: Vec2, surface: &Surface) -> Result<f64> {
    crate::surface::surface::p1::map_to_2d_dir(k, tol_3d, uv, dir, surface)
}
