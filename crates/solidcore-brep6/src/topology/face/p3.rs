// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! `SmFace`, part 3: loop orientation, UV trim curve creation, the face/face
//! intersection, degeneracy and lamina tests, composite boundary curves, tolerance
//! setting and change notification.
//!
//! Upstream: `source/SMLib/src/SmFace.cpp`, `source/SMLib/inc/SmFace.h`.
//!
//! | Rust                                         | Upstream                                  |
//! |----------------------------------------------|-------------------------------------------|
//! | [`compute_loop_orientation`], [`compute_loop_orientation_3d`] | `SmFace::ComputeLoopOrientation` |
//! | [`create_composites`], [`create_composites_with_edges`] | `SmFace::CreateComposites` |
//! | [`create_uv_trim_curves`], [`create_uv_trim_curves_notified`], [`UvTrimCurveGaps`] | `SmFace::CreateUVTrimCurves` |
//! | [`face_intersect`], [`FaceIntersectOptions`], [`FaceIntersection`], [`IntersectObject`] | `SmFace::FaceIntersect` |
//! | [`notify`]                                   | `SmFace::Notify`                          |
//! | [`set_tolerance`]                            | `SmFace::SetTolerance` (`SM_USE_OLDTOL`)  |
//! | [`is_degenerate`]                            | `SmFace::IsDegenerate`                    |
//! | [`is_closed_surface_with_vertex_loops`]      | `SmFace::IsClosedSurfaceWithVertexLoops`  |
//! | [`is_lamina`]                                | `SmFace::IsLamina`                        |
//! | [`has_consecutive_lamina_edges`]             | `SmFace::HasConsecutiveLaminaEdges`       |
//! | [`has_lamina_edge`]                          | `SmFace::HasLaminaEdge` (CO-PORTED in `topology.topology_traverser`, re-exported) |
//!
//! Deviations:
//! - **UV trim curve edit notifications.** Only the end point moves of
//!   `sm_FixUVTrimCurves` notify ([`create_uv_trim_curves_notified`], through the
//!   caller's [`NotifyEnv`]); `SmBSplineCurve::EditParameterization` of the curves
//!   `SmSurface::DropIsoCurve` builds notifies nobody (no edge use owns them yet, so no
//!   change tracker records it).
//! - **Object model.** A face is a record in the [`Brep`]'s arenas; the methods are free
//!   functions taking the B-rep and the face's id. Out-parameters are return values.
//!   Where upstream dereferences null (a face without surface, an edge without curve, an
//!   edge use without vertex use or clockwise neighbour, `GetLast` of an empty array, an
//!   uninitialised `SmPoint2d`) the port returns [`SolidError::InvalidInput`]. `SER` /
//!   `NER` returns are the callee's error or [`SolidError::Upstream`] `SM_ERR`.
//! - **`SmFace::GetEdges`** with default arguments is the co-ported
//!   `topology_traverser::face_edges`; `GetEdges(.., TRUE)` (outer loop only),
//!   `GetUpwardLoopuses`, `GetUpwardEdgeuses`, `GetUpwardVertexuses` (default arguments)
//!   and `GetBrep` call `topology::face::p4`.
//! - **The UV loop's orientation** (not upstream; #15107). `ComputeLoopOrientation`'s
//!   UV path decides from the sign of the trims' loop's certified signed area
//!   ([`crate::mass::loop_area`]), not from `ComputeProjectedLoopOrientation`'s sampled
//!   polygon area against its box (a thin loop far from the origin, whose area is far
//!   below its box's, came out zero area). An undecided sign, a failure, or a trim with
//!   no NURBS form falls through to the 3D walk, as upstream's `Unknown` and failures
//!   do; on this path `uv_bounds` still receives the samples of upstream's walk.
//! - **Statuses.** `sm_AreConnected` and `IsDegenerate` of a
//!   curve return values. Passed on as the fork does where upstream ignores them
//!   (WR-663, tangency-labs/smlib 6997962): the `Trim`, `EvaluatePoint` and
//!   `Point3DClassify` calls of `FaceIntersect` and the `sm_FixUVTrimCurves` of
//!   `CreateUVTrimCurves`. Ignored as upstream: the `NormalizedEvaluate` /
//!   `Evaluate1stDerivatives` / `PointClassify` of the quick check, the
//!   `InsertTopologyIntersections` of `IsDegenerate` and the `SetUVTrimCurve` of
//!   `CreateUVTrimCurves`; [`SolidError::Unported`] always propagates. `CreateUVTrimCurves` reads the face domain, the surface poles and the
//!   natural domain before clearing the surface owner, as upstream.
//! - **`FaceIntersect`'s classifications.** With lent B-reps ([`FaceBreps::One`] /
//!   [`FaceBreps::Two`]) both `CurveOnClassify` calls run on the faces' own B-reps
//!   ([`crate::query::face::p2::curve_on_classify_mut`]), so their lazy edits stay on
//!   them in upstream order; as queries they keep the kept face caches. So do the
//!   touching points' `Point3DClassify` calls. Every caller lends the B-reps: there is no
//!   shared variant, so nothing classifies on a copy.
//! - **`ComputeLoopOrientation`** walks with a copy of the face surface. The anonymous
//!   `SmLoopOrientationSample` / `SmLoopOrientationSampler` helpers are the private
//!   `LoopOrientationSample` / `LoopOrientationSampler`; a sampling or refinement `FALSE`
//!   with a failing status is the error, with a successful one `Unknown`. A loop use of
//!   edge type without edge uses reaches `GetLast` of an empty array on the UV path
//!   (UB-189) and returns [`SolidError::InvalidInput`].
//! - **`CreateUVTrimCurves`** takes the optional UV curves and their orientations as one
//!   argument (upstream requires both or neither). The surface owner is cleared and
//!   restored around the walk ([`face2::RescueSurfaceOwner`]), also on errors, and the
//!   scope is recorded on the B-rep ([`Brep::begin_surface_owner_cleared`]): a nested
//!   `smsurf_GetSurfaceCache` of the face's surface (an edge use's `EvaluateBinormal`)
//!   then builds no face trim and does not create the face's UV trim curves itself,
//!   as upstream, whose surface has no face meanwhile. A chosen
//!   candidate curve is moved out of its slot; unused candidates stay with the caller
//!   (upstream deletes them).
//! - **`FaceIntersect`** returns its outputs in [`FaceIntersection`] (the optional ones
//!   when asked for in [`FaceIntersectOptions`]). Its classifications refer to the
//!   surface/surface intersection curves by index ([`IntersectObject::Curve`]); with
//!   `want_cc_curves` (or any classification array) those curves are returned. The coincidence solutions of
//!   `IsDegenerate` name the curves by a handle carrying their natural interval; the
//!   objects are then switched to the edges, as upstream. All returned curves are owned
//!   (upstream hands out deleted ones through `pOptCC3DCrvs` without classification
//!   arrays, UB-193). Outputs are return values, so upstream's quirk that
//!   `pOptThisCCUVCrvs` / `pOptOtherCCUVCrvs` are never reset (they append to the
//!   caller's arrays) has no counterpart; in the coincident branch the failing-copy
//!   path replaces all four vectors with the intersector's.
//! - **Caps within the tolerance** (not upstream; WR-79, #2412). `FaceIntersect` takes a
//!   crossing curve whose cap (the region it bounds) lies within `approx_tol_3d` of both
//!   surfaces as a touching point at the cap's centre (`cap_centre_within_tolerance`):
//!   upstream's sphere closed forms collapsed such circles in the intersector itself,
//!   which loses them for every other caller.
//! - **A crossing beside a tangent curve** (not upstream; #15049). A crossing or
//!   near-tangent curve of a face pair that runs beside the pair's tangent curve, with the
//!   surfaces' separation between them within `zone_tol` by the quadratic bound of the
//!   cap rule, is the other edge of the same contact and is dropped
//!   (`crossing_beside_tangent_contact`).
//! - **`Notify`** takes the face surface's trimmed surface cache (if any) for
//!   `SM_NO_PRE_EDIT` (`SmCacheMgr::GetObjectCache(SM_OC_TRIMSRF, ..)` has no counterpart:
//!   B-rep surfaces carry no object cache) and the notification state of
//!   [`edge::NotifyEnv`]. `SE_MSG` for `SM_NO_UNKNOWN` is compiled out.
//! - **Unported callees** return [`SolidError::Unported`]: the curve constructor of
//!   `SmCurveClassification` (`intersect.curve_class_p4`), `SmFace::Point3DClassify`
//!   (`query.face_p1`). `SmEdgeuse::NormalizedEvaluate`
//!   and `GetOrCreateUVTrimCurve` are wired (`topology.edgeuse_p3`; their own unported
//!   callees still return it).
//! - **`IsClosedSurfaceWithVertexLoops`** reads the cached closure when the face
//!   properties name this face and have read its surface ([`FaceProps::has_surface`]):
//!   the properties hold no surface handle to compare with `GetSurface()`.
//! - **Bounds.** `ComputeLoopOrientation`'s refinement recurses at most 20 levels deep
//!   (upstream's own bound) within a budget of 65536 samples; every other loop is over
//!   B-rep arrays or a fixed sample count.
pub(crate) use ::solidcore_geometry1::topology::face::p3::*;
pub(crate) use ::solidcore_geometry4::topology::face::p3::*;
pub(crate) use ::solidcore_geometry6::topology::face::p3::*;
pub(crate) use ::solidcore_geometry7::topology::face::p3::*;
pub(crate) use ::solidcore_geometry8::topology::face::p3::*;
pub(crate) use ::solidcore_brep1::topology::face::p3::*;
pub(crate) use ::solidcore_brep3::topology::face::p3::*;
use crate::methods::*;

use crate::blend::fillet_section::certificate::NurbsCurve;
use crate::curve::composite_curve::CompositeCurve;
use crate::curve::curve::p2::CRV_ON_SURF_TYPE;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::check_memo;
use crate::geom::content::{ContentId, Digest};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, MAX_TREES};
use crate::geom::tol::{xsect_tol3d, xsect_tol_3d_from_zones};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::heal::face_props::{FaceProps, LoopObject, PropStage, Tri};
use crate::intersect::curve_class::p1::{CurveClassification, SourceReach};
use crate::intersect::curve_class::p5::{ClassGeometryMut, ExtractOptions};
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::mass::loop_area::{loop_area_sign, LoopAreaSign};
use crate::mass::loop_moments::{
    pieces_length, projected_area_sign, sign_cuts, CoordinatePlane, LoopPiece,
};
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::brep::{BrepFaceServices, FaceCaches, SideObject, SidedFaceServices};
use crate::query::face::p2 as qf2;
use crate::surface::normal_cone::intersection_reach;
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::p2::{smos_max, TsectCurveType};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::surface::trim_srf_cache::TrimSrfCache;
use crate::surface::volume::Volume;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edge::{self, NotifyEnv};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as face2;
use crate::topology::loopuse as lu1;
use crate::topology::topology as topo;
use crate::topology::topology_traverser::face_edges;
use crate::topology::vertex;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseId, VertexId, VertexuseId,
};
use std::collections::BTreeMap;

pub(crate) use crate::topology::topology_traverser::has_lamina_edge;

// ---- face/face intersection ---------------------------------------------------------------

/// The objects [`face_intersect`]'s classifications refer to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntersectObject {
    /// The surface/surface intersection curve at this index
    /// ([`FaceIntersection::cc_curves_3d`]).
    Curve(usize),
    /// The UV curve of intersection curve `.0` on this face (`.1 == false`) or the
    /// other face.
    UvCurve(usize, bool),
    /// The surface of a face. As for [`IntersectObject::UvCurve`], `.1` is the side:
    /// `false` for an object of this face's B-rep, `true` for one of the other face's
    /// (always `false` when both faces are in one B-rep).
    Surface(FaceId, bool),
    /// The 3D curve of an edge (`.1`: the side).
    EdgeCurve(EdgeId, bool),
    /// The UV trim curve stored on an edge use (`.1`: the side).
    Trim(EdgeuseId, bool),
    /// A topology entity (`.1`: the side).
    Topology(EntityRef, bool),
    /// A surface owned by no face, held by the adapter at this index: the
    /// `pOptIntersectionSurface` of `SmBrep::MergeCurvesOnSurface`
    /// ([`crate::topology::brep::p10::merge_curves_on_surface_through_surface`]).
    /// `IntersectObjects` resolves none; the adapter that holds such surfaces
    /// resolves them.
    FreeSurface(usize),
}

impl ClassObject for IntersectObject {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Curve(_) | Self::UvCurve(..) | Self::EdgeCurve(..) | Self::Trim(..) => {
                ClassObjectKind::Curve
            }
            Self::Surface(..) | Self::FreeSurface(_) => ClassObjectKind::Surface,
            Self::Topology(e, _) => e.class_kind(),
        }
    }
}

/// The outputs of [`face_intersect`].
#[derive(Debug, Clone, Default)]
pub struct FaceIntersection {
    /// `r3DCurves`: the intersection curves lying in both faces.
    pub curves_3d: Vec<Curve>,
    /// `pOptThisUVCurves`: their UV curves on this face (when asked).
    pub this_uv_curves: Option<Vec<Option<Curve>>>,
    /// `pOptOtherUVCurves`: their UV curves on the other face (when asked).
    pub other_uv_curves: Option<Vec<Option<Curve>>>,
    /// `pOpt3DPoints`: single-point intersections (when asked).
    pub points_3d: Option<Vec<Point3>>,
    /// `pOptThisCrvClasses`: this face's classification of every surface/surface curve
    /// that yielded curves (when asked).
    pub this_classes: Option<Vec<CurveClassification<IntersectObject>>>,
    /// `pOptOtherCrvClasses`: the other face's classifications (when asked).
    pub other_classes: Option<Vec<CurveClassification<IntersectObject>>>,
    /// `pOptCC3DCrvs`: the surface/surface intersection curves (when asked).
    pub cc_curves_3d: Option<Vec<Curve>>,
    /// `pOptThisCCUVCrvs`: their UV curves on this surface (when asked).
    pub cc_this_uv_curves: Option<Vec<Option<Curve>>>,
    /// `pOptOtherCCUVCrvs`: their UV curves on the other surface (when asked).
    pub cc_other_uv_curves: Option<Vec<Option<Curve>>>,
}

/// The classification objects of [`face_intersect`] (also used by
/// `topology::brep::p7`'s `MergeSelfIntersectionCurves`).
pub struct IntersectObjects<'a> {
    /// The B-rep of this face (objects of side `false`).
    pub b: &'a Brep,
    /// The B-rep of the other face (objects of side `true`; `b` for one B-rep).
    pub other: &'a Brep,
    /// The side of the objects the classification callbacks name.
    pub side: bool,
    /// The curves behind [`IntersectObject::Curve`].
    pub curves_3d: &'a [Curve],
    /// The curves behind [`IntersectObject::UvCurve`] `(i, false)`.
    pub uv1: &'a [Option<Curve>],
    /// The curves behind [`IntersectObject::UvCurve`] `(i, true)`.
    pub uv2: &'a [Option<Curve>],
}

impl qf2::CurveOnClassifyObjects<IntersectObject> for IntersectObjects<'_> {
    fn face(&self, f: FaceId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Face(f), self.side)
    }
    fn vertex(&self, v: VertexId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Vertex(v), self.side)
    }
    fn edge(&self, e: EdgeId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Edge(e), self.side)
    }
    fn vertexuse(&self, vu: VertexuseId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Vertexuse(vu), self.side)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> IntersectObject {
        IntersectObject::Topology(EntityRef::Edgeuse(eu), self.side)
    }
    fn edge_curve(&self, e: EdgeId) -> IntersectObject {
        IntersectObject::EdgeCurve(e, self.side)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> IntersectObject {
        IntersectObject::Trim(eu, self.side)
    }
    fn face_surface(&self, f: FaceId) -> Option<IntersectObject> {
        Some(IntersectObject::Surface(f, self.side))
    }
    fn loop_id(&self, tgt_loop: IntersectObject) -> Option<LoopId> {
        match tgt_loop {
            IntersectObject::Topology(EntityRef::Loop(l), _) => Some(l),
            _ => None,
        }
    }
}

impl<'a> IntersectObjects<'a> {
    /// The B-rep of the objects of `side`.
    fn brep(&self, side: bool) -> &'a Brep {
        if side {
            self.other
        } else {
            self.b
        }
    }

    /// [`ClassGeometry::curve`] for the borrowed lifetime (a mutable adapter over the
    /// same objects answers from a view of its own fields).
    pub(crate) fn object_curve(&self, o: IntersectObject) -> Option<&'a Curve> {
        match o {
            IntersectObject::Curve(i) => self.curves_3d.get(i),
            IntersectObject::UvCurve(i, false) => self.uv1.get(i)?.as_ref(),
            IntersectObject::UvCurve(i, true) => self.uv2.get(i)?.as_ref(),
            IntersectObject::EdgeCurve(e, side) => self.brep(side).edge(e).ok()?.curve.as_ref(),
            IntersectObject::Trim(eu, side) => eu1::uv_trim_curve(self.brep(side), eu).ok()?.0,
            IntersectObject::Surface(..)
            | IntersectObject::Topology(..)
            | IntersectObject::FreeSurface(_) => None,
        }
    }

    /// [`ClassGeometry::surface`] for the borrowed lifetime.
    pub(crate) fn object_surface(&self, o: IntersectObject) -> Option<&'a Surface> {
        match o {
            IntersectObject::Surface(f, side) => self.brep(side).face(f).ok()?.surface.as_ref(),
            _ => None,
        }
    }

    /// [`ClassGeometry::topology_entity`] for the borrowed lifetime.
    pub(crate) fn object_entity(&self, o: IntersectObject) -> Option<(&'a Brep, EntityRef)> {
        match o {
            IntersectObject::Topology(e, side) => Some((self.brep(side), e)),
            _ => None,
        }
    }

    fn distinct_breps(&self) -> [&'a Brep; 2] {
        [self.b, self.other]
    }

    /// [`ClassGeometry::owner_entity`] for the borrowed lifetime.
    pub(crate) fn object_owner_entity(&self, owner: ObjectRef) -> Option<(&'a Brep, EntityRef)> {
        let same = core::ptr::eq(core::ptr::from_ref(self.b), core::ptr::from_ref(self.other));
        let breps = self.distinct_breps();
        let slice = if same { &breps[..1] } else { &breps[..] };
        if owner.type_code == edge::TYPE {
            for &b in slice {
                for e in b.edges().ids() {
                    let entity = EntityRef::Edge(e);
                    if b.geometry_owner_key(entity) == Some(owner)
                        || b.notify_serial().is_some_and(|s| {
                            crate::topology::brep::p3::topology_ref(s, entity) == owner
                        })
                    {
                        return Some((b, entity));
                    }
                }
            }
            let mut fallback = None;
            for &b in slice {
                for e in b.edges().ids() {
                    let actual = b.edge(e).ok().and_then(|r| r.curve.as_ref()?.owner());
                    if actual == Some(owner)
                        && crate::topology::brep::p1::default_edge_owner(b, e) == owner
                    {
                        if fallback.is_some() {
                            return None;
                        }
                        fallback = Some((b, EntityRef::Edge(e)));
                    }
                }
            }
            return fallback;
        }
        if owner.type_code == face2::TYPE {
            for &b in slice {
                for f in b.faces().ids() {
                    let entity = EntityRef::Face(f);
                    if b.geometry_owner_key(entity) == Some(owner)
                        || b.notify_serial().is_some_and(|s| {
                            crate::topology::brep::p3::topology_ref(s, entity) == owner
                        })
                    {
                        return Some((b, entity));
                    }
                }
            }
            let mut fallback = None;
            for &b in slice {
                for f in b.faces().ids() {
                    let actual = b.face(f).ok().and_then(|r| r.surface.as_ref()?.owner());
                    if actual == Some(owner)
                        && crate::topology::brep::p1::default_face_owner(b, f) == owner
                    {
                        if fallback.is_some() {
                            return None;
                        }
                        fallback = Some((b, EntityRef::Face(f)));
                    }
                }
            }
            return fallback;
        }
        None
    }

    /// [`ClassGeometry::owner_of`] for the borrowed lifetime.
    pub(crate) fn object_owner_of(&self, owner: ObjectRef) -> Option<ObjectRef> {
        if owner.type_code != eu1::TYPE {
            return None;
        }
        let same = core::ptr::eq(core::ptr::from_ref(self.b), core::ptr::from_ref(self.other));
        let breps = self.distinct_breps();
        let slice = if same { &breps[..1] } else { &breps[..] };
        let edge_owner_in = |b: &Brep, e: EdgeId| -> ObjectRef {
            b.geometry_owner_key(EntityRef::Edge(e))
                .or_else(|| b.edge(e).ok()?.curve.as_ref()?.owner())
                .unwrap_or_else(|| crate::topology::brep::p1::default_edge_owner(b, e))
        };
        for &b in slice {
            for eu in b.edgeuses().ids() {
                let entity = EntityRef::Edgeuse(eu);
                if b.notify_serial()
                    .is_some_and(|s| crate::topology::brep::p3::topology_ref(s, entity) == owner)
                {
                    let e = eu1::edge(b, eu).ok()??;
                    return Some(edge_owner_in(b, e));
                }
            }
        }
        let mut fallback = None;
        for &b in slice {
            for eu in b.edgeuses().ids() {
                let actual = b
                    .edgeuse(eu)
                    .ok()
                    .and_then(|r| r.uv_trim_curve.as_ref()?.owner());
                if actual == Some(owner) {
                    let e = eu1::edge(b, eu).ok()??;
                    if fallback.is_some() {
                        return None;
                    }
                    fallback = Some(edge_owner_in(b, e));
                }
            }
        }
        fallback
    }
}

impl ClassGeometry<IntersectObject> for IntersectObjects<'_> {
    fn classification_vertex_point(&self, o: IntersectObject) -> Option<Point3> {
        match o {
            IntersectObject::Topology(EntityRef::Vertex(v), side) => {
                self.brep(side).vertex(v).ok().map(|v| v.point)
            }
            _ => None,
        }
    }
    fn topology_zone_tol_3d(&self, o: IntersectObject) -> Option<f64> {
        match o {
            IntersectObject::Topology(EntityRef::Vertex(v), side) => {
                self.brep(side).vertex(v).ok().map(|v| v.tolerance)
            }
            IntersectObject::Topology(EntityRef::Edge(e), side) => {
                self.brep(side).edge(e).ok().map(|e| e.tolerance)
            }
            IntersectObject::Topology(EntityRef::Face(f), side) => {
                self.brep(side).face(f).ok().map(|f| f.tolerance)
            }
            _ => None,
        }
    }
    fn curve(&self, o: IntersectObject) -> Option<&Curve> {
        self.object_curve(o)
    }
    fn surface(&self, o: IntersectObject) -> Option<&Surface> {
        self.object_surface(o)
    }
    fn volume(&self, _o: IntersectObject) -> Option<&Volume> {
        None
    }
    fn point(&self, _o: IntersectObject) -> Option<Point3> {
        None
    }
    // the topology handles name entities of the B-rep of their side, so the face
    // queries of the interval classification (`SmFace::PointClassify`,
    // `FindVertexSector`, ...) reach them as upstream's pointers do
    fn topology_entity(&self, o: IntersectObject) -> Option<(&Brep, EntityRef)> {
        self.object_entity(o)
    }
    fn topology_handle(&self, e: EntityRef) -> Option<IntersectObject> {
        Some(IntersectObject::Topology(e, self.side))
    }
    fn topology_handle_in(&self, brep: &Brep, e: EntityRef) -> Option<IntersectObject> {
        // side `true` only for the other face's B-rep when it is a different one
        let side = !core::ptr::eq(core::ptr::from_ref(brep), core::ptr::from_ref(self.b));
        (!side || core::ptr::eq(core::ptr::from_ref(brep), core::ptr::from_ref(self.other))).then_some(IntersectObject::Topology(e, side))
    }
    fn brep_id(&self, brep: &Brep) -> Option<BrepId> {
        if core::ptr::eq(core::ptr::from_ref(brep), core::ptr::from_ref(self.b)) {
            Some(BrepId::from_index(0))
        } else if core::ptr::eq(core::ptr::from_ref(brep), core::ptr::from_ref(self.other)) {
            Some(BrepId::from_index(1))
        } else {
            None
        }
    }
    fn owner_entity(&self, owner: ObjectRef) -> Option<(&Brep, EntityRef)> {
        self.object_owner_entity(owner)
    }
    fn owner_of(&self, owner: ObjectRef) -> Option<ObjectRef> {
        self.object_owner_of(owner)
    }
}

/// [`IntersectObjects`] over the faces' B-reps lent mutably, for the curve
/// classifications' `ExtractGeometry`: its boundary point drops make the faces'
/// trimmed surface caches on the B-reps and keep them (`smsurf_GetSurfaceCache`, which
/// creates the faces' UV trim curves), as upstream does through its face pointers.
pub struct IntersectObjectsMut<'a> {
    /// The B-rep of this face.
    b: &'a mut Brep,
    /// The B-rep of the other face when it is a different one.
    other: Option<&'a mut Brep>,
    side: bool,
    curves_3d: &'a [Curve],
    uv1: &'a [Option<Curve>],
    uv2: &'a [Option<Curve>],
    /// Set when an edit lent a B-rep ([`ClassGeometryMut::topology_entity_mut`]).
    edited: bool,
}

impl<'a> IntersectObjectsMut<'a> {
    /// The objects of free 3D curves (`IntersectObject::Curve(i)` is `curves_3d[i]`)
    /// classified on a face of `b`, without UV curves.
    pub(crate) fn of_curves(b: &'a mut Brep, curves_3d: &'a [Curve]) -> Self {
        Self {
            b,
            other: None,
            side: false,
            curves_3d,
            uv1: &[],
            uv2: &[],
            edited: false,
        }
    }
}

impl IntersectObjectsMut<'_> {
    /// The shared view of the same objects.
    fn view(&self) -> IntersectObjects<'_> {
        let b: &Brep = self.b;
        IntersectObjects {
            b,
            other: self.other.as_deref().unwrap_or(b),
            side: self.side,
            curves_3d: self.curves_3d,
            uv1: self.uv1,
            uv2: self.uv2,
        }
    }
}

impl ClassGeometry<IntersectObject> for IntersectObjectsMut<'_> {
    fn classification_vertex_point(&self, o: IntersectObject) -> Option<Point3> {
        self.view().classification_vertex_point(o)
    }
    fn topology_zone_tol_3d(&self, o: IntersectObject) -> Option<f64> {
        self.view().topology_zone_tol_3d(o)
    }
    fn curve(&self, o: IntersectObject) -> Option<&Curve> {
        self.view().object_curve(o)
    }
    fn surface(&self, o: IntersectObject) -> Option<&Surface> {
        self.view().object_surface(o)
    }
    fn volume(&self, _o: IntersectObject) -> Option<&Volume> {
        None
    }
    fn point(&self, _o: IntersectObject) -> Option<Point3> {
        None
    }
    fn topology_entity(&self, o: IntersectObject) -> Option<(&Brep, EntityRef)> {
        self.view().object_entity(o)
    }
    fn topology_handle(&self, e: EntityRef) -> Option<IntersectObject> {
        self.view().topology_handle(e)
    }
    fn topology_handle_in(&self, brep: &Brep, e: EntityRef) -> Option<IntersectObject> {
        self.view().topology_handle_in(brep, e)
    }
    fn brep_id(&self, brep: &Brep) -> Option<BrepId> {
        self.view().brep_id(brep)
    }
    fn owner_entity(&self, owner: ObjectRef) -> Option<(&Brep, EntityRef)> {
        self.view().object_owner_entity(owner)
    }
    fn owner_of(&self, owner: ObjectRef) -> Option<ObjectRef> {
        self.view().object_owner_of(owner)
    }
}

impl ClassGeometryMut<IntersectObject> for IntersectObjectsMut<'_> {
    // the classification curves are the intersection's, which the drops do not edit
    fn curve_mut(&mut self, _o: IntersectObject) -> Option<&mut Curve> {
        None
    }
    fn topology_entity_mut(&mut self, o: IntersectObject) -> Option<(&mut Brep, EntityRef)> {
        self.edited = true;
        self.topology_entity_for_query(o)
    }
    fn topology_entity_for_query(&mut self, o: IntersectObject) -> Option<(&mut Brep, EntityRef)> {
        let IntersectObject::Topology(e, side) = o else {
            return None;
        };
        // side `true` is the other face's B-rep (this one when they are the same)
        let brep = match (side, self.other.as_deref_mut()) {
            (true, Some(other)) => other,
            _ => &mut *self.b,
        };
        Some((brep, e))
    }
}

impl qf2::CurveOnClassifyObjects<IntersectObject> for IntersectObjectsMut<'_> {
    fn face(&self, f: FaceId) -> IntersectObject {
        self.view().face(f)
    }
    fn vertex(&self, v: VertexId) -> IntersectObject {
        self.view().vertex(v)
    }
    fn edge(&self, e: EdgeId) -> IntersectObject {
        self.view().edge(e)
    }
    fn vertexuse(&self, vu: VertexuseId) -> IntersectObject {
        self.view().vertexuse(vu)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> IntersectObject {
        self.view().edgeuse(eu)
    }
    fn edge_curve(&self, e: EdgeId) -> IntersectObject {
        self.view().edge_curve(e)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> IntersectObject {
        self.view().trim_curve(eu)
    }
    fn face_surface(&self, f: FaceId) -> Option<IntersectObject> {
        self.view().face_surface(f)
    }
    fn loop_id(&self, tgt_loop: IntersectObject) -> Option<LoopId> {
        self.view().loop_id(tgt_loop)
    }
}

/// The classified face's B-rep: the other face's for side `true` when it is a
/// different one, else this face's.
impl qf2::FaceBrep for IntersectObjectsMut<'_> {
    fn brep(&self) -> &Brep {
        match (self.side, self.other.as_deref()) {
            (true, Some(other)) => other,
            _ => self.b,
        }
    }
}

impl qf2::CurveOnClassifyBrep<IntersectObject> for IntersectObjectsMut<'_> {
    fn brep_mut(&mut self) -> &mut Brep {
        match (self.side, self.other.as_deref_mut()) {
            (true, Some(other)) => other,
            _ => &mut *self.b,
        }
    }
}

/// `FaceIntersect`: the curves (and, when asked, points) where face `f` meets
/// `other`. Coincident surfaces (by `options.coincidence`, else
/// `SmSurface::CoincidenceCheck` within `approx_tol_3d`) give copies of both faces'
/// non-degenerate edge curves trimmed to their edges; otherwise the surfaces are
/// intersected (`GlobalSurfaceIntersect` over the face domains, angle tolerance
/// `crv_ang_tol_deg`). Each intersection curve is classified on both faces and the
/// pieces inside both are kept; touching points inside or on both faces are points.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a face
/// without surface; those of the intersection, copies and classifications;
/// [`SolidError::Unported`] (the curve classification constructor).
pub fn face_intersect(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    other: FaceId,
    approx_tol_3d: f64,
    crv_ang_tol_deg: f64,
    options: &FaceIntersectOptions,
) -> Result<FaceIntersection> {
    face_intersect_breps(
        k,
        FaceBreps::One(b),
        f,
        other,
        approx_tol_3d,
        crv_ang_tol_deg,
        options,
    )
}

/// [`face_intersect`] of face `this.1` of B-rep `this.0` and face `other.1` of B-rep
/// `other.0` (upstream's faces reach their B-reps through their pointers). The
/// classification objects of the other face are of side `true` when the B-reps
/// differ (see [`IntersectObject`]); with one B-rep this is [`face_intersect`].
///
/// # Errors
///
/// Those of [`face_intersect`].
pub fn face_intersect_breps(
    k: &Kernel,
    breps: FaceBreps<'_>,
    f: FaceId,
    other: FaceId,
    approx_tol_3d: f64,
    crv_ang_tol_deg: f64,
    options: &FaceIntersectOptions,
) -> Result<FaceIntersection> {
    face_intersect_breps_cached(
        k,
        breps,
        f,
        other,
        approx_tol_3d,
        crv_ang_tol_deg,
        options,
        [None, None],
    )
}

/// [`face_intersect_breps`] keeping what it learns of the lent B-reps' faces in
/// `face_caches` (this face's B-rep's, then the other face's; the second is unused with
/// [`FaceBreps::One`]) for the next call on the same unchanged B-reps: the trimmed
/// surface caches the surface intersection makes, as upstream keeps each face's cache on
/// its surface, and whether each face has a seam edge. The caches must have been made on
/// the B-rep they are given with, and the B-rep must not have changed since.
///
/// # Errors
///
/// Those of [`face_intersect`].
#[allow(clippy::too_many_lines)] // one upstream routine
#[allow(clippy::too_many_arguments)]
pub fn face_intersect_breps_cached(
    k: &Kernel,
    breps: FaceBreps<'_>,
    f: FaceId,
    other: FaceId,
    approx_tol_3d: f64,
    crv_ang_tol_deg: f64,
    options: &FaceIntersectOptions,
    mut face_caches: [Option<&mut FaceIntersectCaches>; 2],
) -> Result<FaceIntersection> {
    let (this_brep, mut other_brep) = match breps {
        FaceBreps::One(b) => (b, None),
        FaceBreps::Two(b, ob) => (b, Some(ob)),
    };
    // the other face's objects name its own B-rep when it is not this one
    let other_side = other_brep.is_some();
    // read shared until the surface intersection lends the B-reps
    let b: &Brep = this_brep;
    let ob: &Brep = other_brep.as_deref().unwrap_or(b);
    let mut out = FaceIntersection {
        this_uv_curves: options.want_this_uv_curves.then(Vec::new),
        other_uv_curves: options.want_other_uv_curves.then(Vec::new),
        points_3d: options.want_points.then(Vec::new),
        this_classes: options.want_this_classes.then(Vec::new),
        other_classes: options.want_other_classes.then(Vec::new),
        ..FaceIntersection::default()
    };

    let use_surface_edges = [true, true];
    let ang_tol_rad = crv_ang_tol_deg * PI / 180.0;
    let other_zone_tol = face2::tolerance(ob, other)?;
    let this_zone_tol = face2::tolerance(b, f)?;
    let zone_tol = smos_max(this_zone_tol, other_zone_tol);

    let mut curves_3d: Vec<Curve> = Vec::new();
    let mut uv_curves1: Vec<Option<Curve>> = Vec::new();
    let mut uv_curves2: Vec<Option<Curve>> = Vec::new();
    let mut curve_types: Vec<TsectCurveType> = Vec::new();
    let mut curve_own_edges: Vec<Option<(usize, EdgeId)>> = Vec::new();
    // (not upstream, #13645) each edge copy's side and its edge's tolerance, as
    // `curve_own_edges`
    let mut curve_edge_tols: Vec<Option<(usize, f64)>> = Vec::new();

    let (are_coincident, coinc_dist) = if let Some(c) = options.coincidence {
        (c, 0.0)
    } else {
        // run the Coincidence checker
        coincidence_check(k, surface_of(b, f)?, surface_of(ob, other)?, approx_tol_3d)?
    };

    let mut have_curves = false;
    if are_coincident && coinc_dist < approx_tol_3d {
        have_curves = true;
        // (not upstream) an edge whose box lies apart from the other face's box lies inside
        // no part of it, and its classification on both faces keeps nothing: it is left out.
        // Upstream classifies every edge of each face on both, the other face's edges again
        // for each face it is paired with, so a 2D boolean of one face of n edges against m
        // small faces classified n·m curves, each against all n edges. A box that cannot be
        // computed, or holds nothing, rules nothing out.
        let reach = smos_max(approx_tol_3d, zone_tol);
        let face_box = |fb: &Brep, face: FaceId| {
            crate::query::face::p1::calculate_bounding_box(k, fb, face, false)
                .ok()
                .filter(|x| !x.has_negative_volume())
        };
        let boxes = [face_box(ob, other), face_box(b, f)];
        let distinct_faces = other_side || f != other;
        'faces: for (side_idx, ((fb, face), apart_from)) in
            [(b, f), (ob, other)].into_iter().zip(boxes).enumerate()
        {
            for e in face_edges(fb, face)? {
                if let Some(far) = &apart_from {
                    if edge_box(k, fb, e).is_some_and(|x| x.are_disjoint(far, reach)) {
                        continue;
                    }
                }
                let edge_crv = edge_curve(fb, e)?;
                if edge_crv.is_degenerate(k, EFF_ZERO, None)? {
                    continue;
                }
                let mut new_crv = match edge_crv.copy(k) {
                    Ok(c) => c,
                    Err(e) if e.is_unported_or_cancelled() => return Err(e),
                    Err(_) => {
                        have_curves = false;
                        break 'faces;
                    }
                };
                let mut interval = fb.edge(e)?.interval;
                // may snap sIvl by tol to existing knots (status ignored upstream, passed
                // on by the fork)
                new_crv.trim(k, &mut interval, TrimMode::Notify)?;
                curves_3d.push(new_crv);
                uv_curves1.push(None);
                uv_curves2.push(None);
                curve_types.push(TsectCurveType::RegionBoundary);
                curve_own_edges.push(distinct_faces.then_some((side_idx, e)));
                curve_edge_tols.push(distinct_faces.then_some((side_idx, edge::tolerance(fb, e)?)));
                k.work_counters.add_coincident_curve_classified();
            }
        }
    }

    // (not upstream) the curves are the faces' own edge curves, known to their tolerance;
    // an intersection curve is known as far as the two surfaces' angle fixes it
    let curves_are_edges = have_curves;
    let [this_native_support, other_native_support] = if curves_are_edges {
        [None, None]
    } else {
        [
            crate::surface::implicit::AnalyticSupport::of(surface_of(b, f)?),
            crate::surface::implicit::AnalyticSupport::of(surface_of(ob, other)?),
        ]
    };
    // (not upstream, #18705) whether each face has a seam edge, read once from the kept
    // caches (scanned once for each face while its B-rep is unchanged) and again only
    // after an edit of the B-reps
    let mut seams: Option<[Option<bool>; 2]> = None;
    if !have_curves {
        // the surfaces reach their faces' caches through the B-reps
        // (smsurf_GetSurfaceCache); exact evaluation copies, as the caches are made
        // on the B-reps meanwhile
        let mut surface = surface_of(b, f)?.clone_for_evaluation()?;
        let mut other_copy = surface_of(ob, other)?.clone_for_evaluation()?;
        // the copies reach their faces, whose tolerances (`GetFace()->GetTolerance()`,
        // read by the plane/plane intersector's boxes) were read above
        surface.set_owner_zone_tol_3d(Some(this_zone_tol));
        other_copy.set_owner_zone_tol_3d(Some(other_zone_tol));
        // a face intersected with itself intersects one surface object with itself
        // (the intersectors compare the two surfaces by identity)
        let other_surface = if !other_side && other == f {
            &surface
        } else {
            &other_copy
        };
        let (domain, other_domain) = (face2::uv_domain(b, f)?, face2::uv_domain(ob, other)?);
        let [this_caches, other_caches] = &mut face_caches;
        let taken = |slot: &mut Option<&mut FaceIntersectCaches>| {
            slot.as_deref_mut()
                .map(|c| core::mem::take(&mut c.surfaces))
                .unwrap_or_default()
        };
        let mut services = vec![BrepFaceServices::with_caches(this_brep, taken(this_caches))];
        if let Some(ob) = other_brep.as_deref_mut() {
            services.push(BrepFaceServices::with_caches(ob, taken(other_caches)));
        }
        let other_index = usize::from(other_side);
        let this_handle = SideObject(0, CacheObject::Surface(f));
        let other_handle = SideObject(other_index, CacheObject::Surface(other));
        let mut sided = SidedFaceServices(services);
        let step: Result<()> = (|| {
            let r = surface.global_surface_intersect_with_context(
                k,
                [Some(this_handle), Some(other_handle)],
                &mut sided,
                &domain,
                other_surface,
                &other_domain,
                use_surface_edges,
                Some(approx_tol_3d),
                Some(ang_tol_rad),
            )?;
            curves_3d = r.curves_3d;
            uv_curves1 = r.surface1_uv_curves;
            uv_curves2 = r.surface2_uv_curves;
            curve_types = r.curve_types;
            curve_own_edges.clear();
            curve_edge_tols.clear();

            // A crossing curve that bounds a cap within the tolerance is a touch at the
            // B-rep's tolerance (not upstream; WR-79, #2412): it becomes the touching point at
            // the cap's centre, once for all the pieces of one cap.
            let mut caps: Vec<Point3> = Vec::new();
            let mut ii = 0;
            while ii < curves_3d.len() {
                let touching = curve_types.get(ii) == Some(&TsectCurveType::Touching);
                let cap = match curves_3d.get(ii) {
                    Some(curve) if !touching => cap_centre_within_tolerance(
                        k,
                        curve,
                        [
                            (
                                &surface,
                                &domain,
                                uv_curves1.get(ii).and_then(Option::as_ref),
                                this_handle,
                            ),
                            (
                                other_surface,
                                &other_domain,
                                uv_curves2.get(ii).and_then(Option::as_ref),
                                other_handle,
                            ),
                        ],
                        &mut sided,
                        approx_tol_3d,
                    )?,
                    _ => None,
                };
                let Some(centre) = cap else {
                    ii += 1;
                    continue;
                };
                if caps.iter().any(|c| c.distance(centre) <= approx_tol_3d) {
                    // another piece of a cap already made a point
                    remove_intersection_entry(
                        &mut curves_3d,
                        &mut uv_curves1,
                        &mut uv_curves2,
                        &mut curve_types,
                        ii,
                    );
                    continue;
                }
                caps.push(centre);
                let point = BSplineCurve::create_degenerate_curve(3, centre)?;
                if let Some(slot) = curves_3d.get_mut(ii) {
                    *slot = Curve::from(point);
                }
                for uv in [&mut uv_curves1, &mut uv_curves2] {
                    if let Some(slot) = uv.get_mut(ii) {
                        *slot = None;
                    }
                }
                if let Some(slot) = curve_types.get_mut(ii) {
                    *slot = TsectCurveType::Touching;
                }
                ii += 1;
            }

            // (not upstream, #15049) a crossing beside a tangent curve of the same contact goes
            let surfaces = [
                (&surface, domain, this_handle),
                (other_surface, other_domain, other_handle),
            ];
            let mut ii = 0;
            while ii < curves_3d.len() {
                let crossing = matches!(
                    curve_types.get(ii),
                    Some(TsectCurveType::Crossing | TsectCurveType::NearTangent)
                );
                let mut beside = false;
                if crossing {
                    for (jj, keep) in curves_3d.iter().enumerate() {
                        if jj == ii || curve_types.get(jj) != Some(&TsectCurveType::Tangent) {
                            continue;
                        }
                        let Some(drop) = curves_3d.get(ii) else {
                            break;
                        };
                        if crossing_beside_tangent_contact(
                            k, drop, keep, &surfaces, &mut sided, zone_tol,
                        )? {
                            beside = true;
                            break;
                        }
                    }
                }
                if beside {
                    remove_intersection_entry(
                        &mut curves_3d,
                        &mut uv_curves1,
                        &mut uv_curves2,
                        &mut curve_types,
                        ii,
                    );
                    continue;
                }
                ii += 1;
            }
            Ok(())
        })();
        // hand the caches back for the next call
        for (service, slot) in sided.0.into_iter().zip(face_caches.iter_mut()) {
            if let Some(slot) = slot.as_deref_mut() {
                slot.surfaces = service.into_caches();
            }
        }
        step?;
    }
    for (ii, curve) in curves_3d.iter().enumerate() {
        let curve_type = curve_types
            .get(ii)
            .copied()
            .ok_or_else(|| null("FaceIntersect: fewer curve types than curves"))?;
        if curve_type == TsectCurveType::Touching {
            let Some(points) = out.points_3d.as_mut() else {
                continue;
            };
            // status ignored upstream, passed on by the fork
            let point = curve.evaluate_point(k, 0.5)?;
            // `Point3DClassify` on both faces, in place on their own B-reps
            let pct1 = point_3d_classify(k, this_brep, f, point, this_zone_tol)?;
            let ob = other_brep.as_deref_mut().unwrap_or(&mut *this_brep);
            let pct2 = point_3d_classify(k, ob, other, point, other_zone_tol)?;
            let on = |t: PointClassType| {
                matches!(
                    t,
                    PointClassType::Face | PointClassType::Edge | PointClassType::Vertex
                )
            };
            if on(pct1) && on(pct2) {
                points.push(point);
            }
            continue;
        }

        let uv1 = uv_curves1
            .get(ii)
            .and_then(Option::as_ref)
            .map(|_| IntersectObject::UvCurve(ii, false));
        let uv2 = uv_curves2
            .get(ii)
            .and_then(Option::as_ref)
            .map(|_| IntersectObject::UvCurve(ii, true));
        let ivl = curve.natural_interval();
        let mut cc1 = curve_classification(k, IntersectObject::Curve(ii), &ivl, uv1, zone_tol)?;
        let mut cc2 = curve_classification(k, IntersectObject::Curve(ii), &ivl, uv2, zone_tol)?;
        // (not upstream, #13645) a tolerant edge copied from one face lies off the other
        // face's surface as far as its tolerance allows: it meets that face's edges within
        // both edges' tolerances, as two edges do, or its crossings there are missed
        if let Some((side, tol)) = curve_edge_tols.get(ii).copied().flatten() {
            if side == 1 {
                cc1.set_source_edge_zone(Some(tol));
            } else {
                cc2.set_source_edge_zone(Some(tol));
            }
        }
        if seams.is_none() {
            // the other face's caches are its own B-rep's, or this one's for one B-rep
            let [this_caches, other_caches] = &mut face_caches;
            let this_seam = cached_face_has_seam(k, this_caches.as_deref_mut(), this_brep, f);
            let other_seam = match other_brep.as_deref() {
                Some(ob) => cached_face_has_seam(k, other_caches.as_deref_mut(), ob, other),
                None => cached_face_has_seam(k, this_caches.as_deref_mut(), this_brep, other),
            };
            seams = Some([this_seam, other_seam]);
        }
        let face_seams = seams.unwrap_or([None, None]);
        if !curves_are_edges {
            if let Some(support) = other_native_support {
                cc1.set_native_foreign_support(
                    IntersectObject::Topology(EntityRef::Face(f), false),
                    support,
                    other_zone_tol,
                );
            }
            if let Some(support) = this_native_support {
                cc2.set_native_foreign_support(
                    IntersectObject::Topology(EntityRef::Face(other), other_side),
                    support,
                    this_zone_tol,
                );
            }
            let reach = intersection_curve_reach(
                k,
                [
                    (&*this_brep, f),
                    (other_brep.as_deref().unwrap_or(this_brep), other),
                ],
                curve,
                &ivl,
                xsect_tol3d(k, zone_tol),
                face_seams,
            )?;
            cc1.set_source_reach(reach);
            cc2.set_source_reach(reach);
        }

        // the classifications' lazy face queries (UV trim curves, gap caches, tolerance
        // growth) edit the faces' own B-reps, as upstream's; they are queries, so the
        // kept face caches stay
        let mut objects = IntersectObjectsMut {
            b: &mut *this_brep,
            other: other_brep.as_deref_mut(),
            side: false,
            curves_3d: &curves_3d,
            uv1: &uv_curves1,
            uv2: &uv_curves2,
            edited: false,
        };
        // (WR-647) each classification names the other face, whose surface with the
        // classifying face's neighbours across an edge decides a tangency on that edge
        cc1.set_tangency_partner(Some(IntersectObject::Topology(
            EntityRef::Face(other),
            other_side,
        )));
        cc2.set_tangency_partner(Some(IntersectObject::Topology(EntityRef::Face(f), false)));
        let own_edge_0 = curve_own_edges
            .get(ii)
            .copied()
            .flatten()
            .and_then(|(s, e)| (s == 0).then_some(e));
        let own_edge_1 = curve_own_edges
            .get(ii)
            .copied()
            .flatten()
            .and_then(|(s, e)| (s == 1).then_some(e));
        qf2::curve_on_classify_mut_with_seams_and_own_edge(
            k,
            f,
            &mut objects,
            true,
            &mut cc1,
            false,
            false,
            true,
            face_seams[0],
            own_edge_0,
        )?;
        objects.side = other_side;
        qf2::curve_on_classify_mut_with_seams_and_own_edge(
            k,
            other,
            &mut objects,
            true,
            &mut cc2,
            false,
            false,
            true,
            face_seams[1],
            own_edge_1,
        )?;

        let extract = ExtractOptions {
            uv_curves1: true,
            uv_curves2: true,
            points_3d: true,
        };
        // the point drops of `Homogenize` make the faces' trimmed caches on their
        // B-reps (smsurf_GetSurfaceCache); keep `tangency_partner` live across
        // `extract_geometry_mut` so homogenization (`fix_end_point_class` /
        // `change_edge_point_class_to_near_vertex`) can evaluate the local surface
        // crossing reach at poles.
        let ex = {
            let mut objects = IntersectObjectsMut {
                b: &mut *this_brep,
                other: other_brep.as_deref_mut(),
                side: false,
                curves_3d: &curves_3d,
                uv1: &uv_curves1,
                uv2: &uv_curves2,
                edited: false,
            };
            let ex = cc1.extract_geometry_mut(k, &mut objects, &mut cc2, extract);
            // an edit of the B-reps (not a query) may change what the kept face
            // caches were made from
            if objects.edited {
                for slot in face_caches.iter_mut().flatten() {
                    slot.clear();
                }
                seams = None;
            }
            ex?
        };
        cc1.set_tangency_partner(None);
        cc2.set_tangency_partner(None);
        let found = !ex.curves_3d.is_empty();
        out.curves_3d.extend(ex.curves_3d);
        if let Some(v) = out.this_uv_curves.as_mut() {
            v.extend(ex.uv_curves1.into_iter().map(Some));
        }
        if let Some(v) = out.other_uv_curves.as_mut() {
            v.extend(ex.uv_curves2.into_iter().map(Some));
        }
        if let Some(v) = out.points_3d.as_mut() {
            v.extend(ex.points_3d);
        }
        if found {
            if let Some(v) = out.this_classes.as_mut() {
                v.push(cc1);
            }
            if let Some(v) = out.other_classes.as_mut() {
                v.push(cc2);
            }
        }
    }

    // The classifications refer to these curves by index, so they are returned whenever
    // classifications are requested too (upstream keeps them alive through the
    // classifications; `pOptCC3DCrvs` is then only the caller's cleanup list).
    if options.want_cc_curves || options.want_this_classes || options.want_other_classes {
        out.cc_curves_3d = Some(curves_3d);
        out.cc_this_uv_curves = Some(uv_curves1);
        out.cc_other_uv_curves = Some(uv_curves2);
    }
    Ok(out)
}
