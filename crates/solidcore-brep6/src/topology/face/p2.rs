// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p2` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::face::p2::*;
pub(crate) use ::solidcore_geometry3::topology::face::p2::*;
pub(crate) use ::solidcore_geometry4::topology::face::p2::*;
pub(crate) use ::solidcore_geometry6::topology::face::p2::*;
pub(crate) use ::solidcore_geometry8::topology::face::p2::*;
pub(crate) use ::solidcore_brep1::topology::face::p2::*;
pub(crate) use ::solidcore_brep2::topology::face::p2::*;
pub(crate) use ::solidcore_brep3::topology::face::p2::*;
use crate::methods::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{
    EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER, SM_FALSE, SM_TRUE,
};
use crate::geom::a_object;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::{self, NotifyOperation, ObjectRef};
use crate::geom::tol::{are_same, zone_tol3d};
use crate::geom::vector2d::{Point2, Vec2};
use crate::intersect::curve_class::p1::{CurveClassification, CurveInterval};
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::{Kernel, Rng};
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::{EvaluateFlags, OrientType};
use crate::nurbs::knots::Side;
use crate::query::face::p2::{
    curve_on_classify_cached, curve_on_classify_mut, CurveOnClassifyBrep, CurveOnClassifyCache,
    CurveOnClassifyObjects, FaceBrep,
};
use crate::query::face::p3 as qf3;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::surface::p1::map_to_2d;
use crate::surface::surface::p7::approx_derivative_lengths;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::Volume;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, LoopuseStart, RegionId,
    VertexId, VertexuseId,
};

/// `UNSURE`: the "not yet known" value of an `SmBoolean` such as
/// [`crate::topology::Face::rectangular_trim`].
pub(crate) use crate::error::SM_UNSURE as UNSURE;

/// The UV line `sm_FaceClassifyUVLine` made last (`sCurveClassification.GetCurve()`),
/// and the face `f` of `b` whose objects the other handles name.
pub struct UvLineObjects<B> {
    b: B,
    f: FaceId,
    line: Option<Curve>,
    resolve_topology: bool,
}

impl<B> UvLineObjects<B> {
    /// The objects of face `f` of `b` (`&Brep`, or `&mut Brep` to classify in place),
    /// before `sm_FaceClassifyUVLine` makes its line (also used by
    /// `topology::face::p4`'s `GlobalLineIntersect`).
    pub(crate) const fn new(b: B, f: FaceId) -> Self {
        Self {
            b,
            f,
            line: None,
            resolve_topology: true,
        }
    }
}

impl<B: FaceBrep> ClassGeometry<UvLineHandle> for UvLineObjects<B> {
    fn curve(&self, o: UvLineHandle) -> Option<&Curve> {
        match o {
            UvLineHandle::Line => self.line.as_ref(),
            UvLineHandle::EdgeCurve(e) => self.b.brep().edge(e).ok()?.curve.as_ref(),
            UvLineHandle::Trim(eu) => eu1::uv_trim_curve(self.b.brep(), eu).ok()?.0,
            _ => None,
        }
    }
    fn surface(&self, o: UvLineHandle) -> Option<&Surface> {
        match o {
            UvLineHandle::Surface => self.b.brep().face(self.f).ok()?.surface.as_ref(),
            _ => None,
        }
    }
    fn volume(&self, _o: UvLineHandle) -> Option<&Volume> {
        None
    }
    fn point(&self, _o: UvLineHandle) -> Option<Point3> {
        None
    }
    fn classification_vertex_point(&self, o: UvLineHandle) -> Option<Point3> {
        match o {
            UvLineHandle::Vertex(v) => self.b.brep().vertex(v).ok().map(|v| v.point),
            _ => None,
        }
    }
    fn topology_zone_tol_3d(&self, o: UvLineHandle) -> Option<f64> {
        match o {
            UvLineHandle::Vertex(v) => self.b.brep().vertex(v).ok().map(|v| v.tolerance),
            UvLineHandle::Edge(e) => self.b.brep().edge(e).ok().map(|e| e.tolerance),
            UvLineHandle::Face => self.b.brep().face(self.f).ok().map(|f| f.tolerance),
            _ => None,
        }
    }
    fn topology_entity(&self, o: UvLineHandle) -> Option<(&Brep, EntityRef)> {
        if !self.resolve_topology {
            return None;
        }
        let e = match o {
            UvLineHandle::Face => EntityRef::Face(self.f),
            UvLineHandle::Vertex(v) => EntityRef::Vertex(v),
            UvLineHandle::Edge(e) => EntityRef::Edge(e),
            UvLineHandle::Vertexuse(vu) => EntityRef::Vertexuse(vu),
            UvLineHandle::Edgeuse(eu) => EntityRef::Edgeuse(eu),
            UvLineHandle::Surface
            | UvLineHandle::Line
            | UvLineHandle::EdgeCurve(_)
            | UvLineHandle::Trim(_) => return None,
        };
        Some((self.b.brep(), e))
    }
    fn topology_handle(&self, e: EntityRef) -> Option<UvLineHandle> {
        if !self.resolve_topology {
            return None;
        }
        match e {
            EntityRef::Face(f) if f == self.f => Some(UvLineHandle::Face),
            EntityRef::Vertex(v) => Some(UvLineHandle::Vertex(v)),
            EntityRef::Edge(e) => Some(UvLineHandle::Edge(e)),
            EntityRef::Vertexuse(vu) => Some(UvLineHandle::Vertexuse(vu)),
            EntityRef::Edgeuse(eu) => Some(UvLineHandle::Edgeuse(eu)),
            _ => None,
        }
    }
}

impl<B: FaceBrep> CurveOnClassifyObjects<UvLineHandle> for UvLineObjects<B> {
    fn face(&self, _f: FaceId) -> UvLineHandle {
        UvLineHandle::Face
    }
    fn vertex(&self, v: VertexId) -> UvLineHandle {
        UvLineHandle::Vertex(v)
    }
    fn edge(&self, e: EdgeId) -> UvLineHandle {
        UvLineHandle::Edge(e)
    }
    fn vertexuse(&self, vu: VertexuseId) -> UvLineHandle {
        UvLineHandle::Vertexuse(vu)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> UvLineHandle {
        UvLineHandle::Edgeuse(eu)
    }
    fn edge_curve(&self, e: EdgeId) -> UvLineHandle {
        UvLineHandle::EdgeCurve(e)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> UvLineHandle {
        UvLineHandle::Trim(eu)
    }
    fn face_surface(&self, _f: FaceId) -> Option<UvLineHandle> {
        // (calculate_an_internal_point returns before classifying without surface)
        Some(UvLineHandle::Surface)
    }
    fn loop_id(&self, _tgt_loop: UvLineHandle) -> Option<LoopId> {
        None
    }
}

impl<B: FaceBrep> qf3::ClassifyCurveObjects<UvLineHandle> for UvLineObjects<B> {
    fn set_classify_curves(
        &mut self,
        curve: Curve,
        _uv_curve: Option<Curve>,
    ) -> Result<(UvLineHandle, Option<UvLineHandle>)> {
        self.line = Some(curve);
        Ok((UvLineHandle::Line, None))
    }
}

impl ClassGeometryMut<UvLineHandle> for UvLineObjects<&mut Brep> {
    fn curve_mut(&mut self, _o: UvLineHandle) -> Option<&mut Curve> {
        // ClassifyFaceInterval does not edit the classified line
        None
    }
    fn topology_entity_mut(&mut self, o: UvLineHandle) -> Option<(&mut Brep, EntityRef)> {
        let (_, e) = self.topology_entity(o)?;
        Some((&mut *self.b, e))
    }
}

impl<B: FaceBrep> FaceBrep for UvLineObjects<B> {
    fn brep(&self) -> &Brep {
        self.b.brep()
    }
}

impl CurveOnClassifyBrep<UvLineHandle> for UvLineObjects<&mut Brep> {
    fn brep_mut(&mut self) -> &mut Brep {
        self.b
    }
}

/// The objects behind the [`ClassHandle`]s of one `CurveOnClassify` call over the
/// face's B-rep `B` (`&Brep` for the snapshot entry, `&mut Brep` to classify in place).
pub struct FaceClassify<'c, B> {
    /// The B-rep of the face.
    brep: B,
    /// The classified curve.
    curve: &'c Curve,
}

/// [`FaceClassify`] over a shared B-rep (the `curve_on_classify_cached` snapshot entry).
type FaceClassifyObjects<'c> = FaceClassify<'c, &'c Brep>;

impl<B: FaceBrep> CurveOnClassifyObjects<ClassHandle> for FaceClassify<'_, B> {
    fn face(&self, f: FaceId) -> ClassHandle {
        ClassHandle::Face(f)
    }
    fn vertex(&self, v: VertexId) -> ClassHandle {
        ClassHandle::Vertex(v)
    }
    fn face_surface(&self, f: FaceId) -> Option<ClassHandle> {
        self.brep
            .brep()
            .face(f)
            .ok()
            .and_then(|r| r.surface.as_ref())
            .map(|_| ClassHandle::Surface(f))
    }
    fn edge(&self, e: EdgeId) -> ClassHandle {
        ClassHandle::Edge(e)
    }
    fn vertexuse(&self, vu: VertexuseId) -> ClassHandle {
        ClassHandle::Vertexuse(vu)
    }
    fn edgeuse(&self, eu: EdgeuseId) -> ClassHandle {
        ClassHandle::Edgeuse(eu)
    }
    fn edge_curve(&self, e: EdgeId) -> ClassHandle {
        ClassHandle::EdgeCurve(e)
    }
    fn trim_curve(&self, eu: EdgeuseId) -> ClassHandle {
        ClassHandle::Trim(eu)
    }
    fn loop_id(&self, tgt_loop: ClassHandle) -> Option<LoopId> {
        match tgt_loop {
            ClassHandle::Loop(l) => Some(l),
            _ => None,
        }
    }
}

impl<B: FaceBrep> ClassGeometry<ClassHandle> for FaceClassify<'_, B> {
    fn classification_vertex_point(&self, o: ClassHandle) -> Option<Point3> {
        match o {
            ClassHandle::Vertex(v) => self.brep.brep().vertex(v).ok().map(|v| v.point),
            _ => None,
        }
    }
    fn topology_zone_tol_3d(&self, o: ClassHandle) -> Option<f64> {
        match o {
            ClassHandle::Vertex(v) => self.brep.brep().vertex(v).ok().map(|v| v.tolerance),
            ClassHandle::Face(f) => self.brep.brep().face(f).ok().map(|f| f.tolerance),
            ClassHandle::Edge(e) => self.brep.brep().edge(e).ok().map(|e| e.tolerance),
            _ => None,
        }
    }
    fn curve(&self, o: ClassHandle) -> Option<&Curve> {
        match o {
            ClassHandle::Curve => Some(self.curve),
            ClassHandle::EdgeCurve(e) => self.brep.brep().edge(e).ok()?.curve.as_ref(),
            ClassHandle::Trim(eu) => eu1::uv_trim_curve(self.brep.brep(), eu).ok()?.0,
            _ => None,
        }
    }
    fn surface(&self, o: ClassHandle) -> Option<&Surface> {
        match o {
            ClassHandle::Surface(f) => self
                .brep
                .brep()
                .face(f)
                .ok()
                .and_then(|r| r.surface.as_ref()),
            _ => None,
        }
    }
    fn volume(&self, _o: ClassHandle) -> Option<&Volume> {
        None
    }
    fn point(&self, _o: ClassHandle) -> Option<Point3> {
        None
    }
    fn topology_entity(&self, o: ClassHandle) -> Option<(&Brep, EntityRef)> {
        let e = match o {
            ClassHandle::Face(f) => EntityRef::Face(f),
            ClassHandle::Vertex(v) => EntityRef::Vertex(v),
            ClassHandle::Loop(l) => EntityRef::Loop(l),
            ClassHandle::Edge(e) => EntityRef::Edge(e),
            ClassHandle::Faceuse(fu) => EntityRef::Faceuse(fu),
            ClassHandle::Edgeuse(eu) => EntityRef::Edgeuse(eu),
            ClassHandle::Vertexuse(vu) => EntityRef::Vertexuse(vu),
            ClassHandle::Surface(_)
            | ClassHandle::EdgeCurve(_)
            | ClassHandle::Trim(_)
            | ClassHandle::Curve => return None,
        };
        Some((self.brep.brep(), e))
    }
    fn topology_handle(&self, e: EntityRef) -> Option<ClassHandle> {
        match e {
            EntityRef::Face(f) => Some(ClassHandle::Face(f)),
            EntityRef::Vertex(v) => Some(ClassHandle::Vertex(v)),
            EntityRef::Loop(l) => Some(ClassHandle::Loop(l)),
            EntityRef::Edge(e) => Some(ClassHandle::Edge(e)),
            EntityRef::Faceuse(fu) => Some(ClassHandle::Faceuse(fu)),
            EntityRef::Edgeuse(eu) => Some(ClassHandle::Edgeuse(eu)),
            EntityRef::Vertexuse(vu) => Some(ClassHandle::Vertexuse(vu)),
            _ => None,
        }
    }
}

impl ClassGeometryMut<ClassHandle> for FaceClassify<'_, &mut Brep> {
    fn curve_mut(&mut self, _o: ClassHandle) -> Option<&mut Curve> {
        // the classified curve is the caller's (read-only); ClassifyFaceInterval does
        // not edit it
        None
    }
    fn topology_entity_mut(&mut self, o: ClassHandle) -> Option<(&mut Brep, EntityRef)> {
        let (_, e) = self.topology_entity(o)?;
        Some((&mut *self.brep, e))
    }
}

impl<B: FaceBrep> FaceBrep for FaceClassify<'_, B> {
    fn brep(&self) -> &Brep {
        self.brep.brep()
    }
}

impl CurveOnClassifyBrep<ClassHandle> for FaceClassify<'_, &mut Brep> {
    fn brep_mut(&mut self) -> &mut Brep {
        self.brep
    }
}

/// `SmCurveClassification(curve, curve->GetNaturalInterval(), uv_curve, tol, data_size,
/// data, FALSE, TRUE, surface)` (the UV curve, when given, is the curve itself; the surface
/// is the face's), followed by `SER(CurveOnClassify(TRUE, classification))` of face `f`:
/// the intervals.
#[allow(clippy::too_many_arguments)] // upstream's constructor arguments
fn classify_curve_on_face(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    curve: &Curve,
    with_uv_curve: bool,
    tol: f64,
    data_size: usize,
) -> Result<Vec<CurveInterval<ClassHandle>>> {
    let mut cache = CurveOnClassifyCache::default();
    classify_curve_on_face_cached(k, b, f, curve, with_uv_curve, tol, data_size, &mut cache)
}

/// [`classify_curve_on_face`] on the caller's B-rep in place
/// ([`curve_on_classify_mut`]): the UV trim curves (with their edge tolerance growth),
/// gap caches and trimmed surface cache the classification makes stay on `b`, as
/// upstream's `const` `CurveOnClassify` leaves them, also when it fails.
fn classify_curve_on_face_in_place(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    curve: &Curve,
    with_uv_curve: bool,
    tol: f64,
    data_size: usize,
) -> Result<Vec<CurveInterval<ClassHandle>>> {
    let mut objects = FaceClassify { brep: b, curve };
    let init = classification_init(k, &objects, f, curve, with_uv_curve, tol, data_size);
    let mut classification = CurveClassification::with_curve(k, &init)?;
    // bHasBigGaps, bDoCheck3d: FALSE; bUVSpaceOkay: TRUE (the defaults)
    curve_on_classify_mut(
        k,
        f,
        &mut objects,
        true,
        &mut classification,
        false,
        false,
        true,
    )?;
    Ok(classification.intervals().to_vec())
}

/// `SmCurveClassification(curve, curve->GetNaturalInterval(), uv_curve, tol, data_size,
/// data, FALSE, TRUE, this->GetSurface())`.
fn classification_init<B: FaceBrep>(
    k: &Kernel,
    objects: &FaceClassify<'_, B>,
    f: FaceId,
    curve: &Curve,
    with_uv_curve: bool,
    tol: f64,
    data_size: usize,
) -> ClassificationInit<ClassHandle> {
    ClassificationInit {
        curve: Some(ClassHandle::Curve),
        interval: curve.natural_interval(),
        uv_curve: with_uv_curve.then_some(ClassHandle::Curve),
        src_zone_tol_3d: zone_tol3d(k, tol),
        opt_data_size: data_size,
        is_curve_owned: false,
        is_curve_current: true,
        // this->GetSurface()
        surface1: CurveOnClassifyObjects::face_surface(objects, f),
        surface2: None,
        uv_curve2: None,
        ti: None,
    }
}

#[allow(clippy::too_many_arguments)] // upstream's constructor arguments
fn classify_curve_on_face_cached(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    curve: &Curve,
    with_uv_curve: bool,
    tol: f64,
    data_size: usize,
    cache: &mut CurveOnClassifyCache,
) -> Result<Vec<CurveInterval<ClassHandle>>> {
    let objects = FaceClassifyObjects { brep: b, curve };
    let init = classification_init(k, &objects, f, curve, with_uv_curve, tol, data_size);
    let mut classification = CurveClassification::with_curve(k, &init)?;
    // bHasBigGaps, bDoCheck3d: FALSE; bUVSpaceOkay: TRUE (the defaults)
    curve_on_classify_cached(
        k,
        b,
        f,
        &objects,
        true,
        &mut classification,
        false,
        false,
        true,
        cache,
    )?;
    Ok(classification.intervals().to_vec())
}

/// Classifies an explicit edge interval for the B-rep coincidence validator, on the
/// caller's B-rep in place ([`curve_on_classify_mut`]): the classification keeps the
/// caller's interval, and the trim/gap updates it makes stay on `b`, including those
/// made before a failed status.
pub fn classify_interval_on_face(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    curve: &Curve,
    interval: Extent1d,
    tol: f64,
) -> Result<Vec<PointClassType>> {
    let mut objects = FaceClassify { brep: b, curve };
    let init = ClassificationInit {
        curve: Some(ClassHandle::Curve),
        interval,
        uv_curve: None,
        src_zone_tol_3d: zone_tol3d(k, tol),
        opt_data_size: 0,
        is_curve_owned: false,
        is_curve_current: true,
        surface1: None,
        surface2: None,
        uv_curve2: None,
        ti: None,
    };
    let mut classification = CurveClassification::with_curve(k, &init)?;
    let result = curve_on_classify_mut(
        k,
        f,
        &mut objects,
        true,
        &mut classification,
        false,
        false,
        true,
    );
    if let Err(error) = result {
        if error.is_unported_or_cancelled() {
            return Err(error);
        }
    }
    Ok(classification
        .intervals()
        .iter()
        .map(|i| i.mid.point_class())
        .collect())
}

/// `SmCurveClassification sClass(&crCurve, interval, NULL, dTol)` followed by
/// `SER(face.CurveOnClassify(TRUE, sClass, bHasBigGaps))`, on the caller's B-rep in place
/// ([`curve_on_classify_mut`]: the UV trim curves, gap caches and trimmed surface cache the
/// classification makes stay on `b`, as upstream's `const` call leaves them): the
/// intervals, each end with the edge it lies on.
///
/// # Errors
///
/// Those of [`curve_on_classify_mut`].
pub fn classify_free_curve_on_face(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    curve: &Curve,
    interval: Extent1d,
    tol: f64,
    has_big_gaps: bool,
) -> Result<Vec<FaceCurveRun>> {
    let mut objects = FaceClassify { brep: b, curve };
    let init = ClassificationInit {
        curve: Some(ClassHandle::Curve),
        interval,
        uv_curve: None,
        src_zone_tol_3d: zone_tol3d(k, tol),
        opt_data_size: 0,
        is_curve_owned: false,
        is_curve_current: true,
        surface1: None,
        surface2: None,
        uv_curve2: None,
        ti: None,
    };
    let mut classification = CurveClassification::with_curve(k, &init)?;
    curve_on_classify_mut(
        k,
        f,
        &mut objects,
        true,
        &mut classification,
        has_big_gaps,
        false,
        true,
    )?;
    let edge_of = |o: Option<ClassHandle>| match o {
        Some(ClassHandle::Edge(e)) => Some(e),
        _ => None,
    };
    let vertex_of = |o: Option<ClassHandle>| match o {
        Some(ClassHandle::Vertex(v)) => Some(v),
        _ => None,
    };
    Ok(classification
        .intervals()
        .iter()
        .map(|i| FaceCurveRun {
            start_vertex: vertex_of(i.start.object()),
            end_vertex: vertex_of(i.end.object()),
            interval: i.interval,
            start: (i.start.point_class(), edge_of(i.start.object())),
            start_edge_param: edge_of(i.start.object()).map(|_| i.start.t_param()),
            mid: i.mid.point_class(),
            end: (i.end.point_class(), edge_of(i.end.object())),
            end_edge_param: edge_of(i.end.object()).map(|_| i.end.t_param()),
        })
        .collect())
}

// ---- interior points ----------------------------------------------------------------------

/// `CalculateAnInternalPoint`: a point of the face inside its boundaries, found by
/// classifying 20 constant-V then 20 constant-U UV lines across the face's UV domain
/// and evaluating the first interior interval at 45% of its range.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; `SM_ERR` (upstream: output `(0, 0, 0)`)
/// without surface, for a surface without owner, and when no line meets the face
/// interior; [`SolidError::Unported`] from the line classification.
pub fn calculate_an_internal_point(k: &Kernel, b: &mut Brep, f: FaceId) -> Result<Point3> {
    internal_point(k, b, f)
}

/// [`calculate_an_internal_point`] for a caller that holds only `&Brep`
/// (`query::api_queries`' `sm_CountContainedSamples`, whose sample B-rep is borrowed
/// next to the classified target): the line classifications run on a private copy of
/// the B-rep ([`qf3::face_classify_uv_line`]), so their lazy edits are dropped.
///
/// # Errors
///
/// As [`calculate_an_internal_point`].
pub fn calculate_an_internal_point_snapshot(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
) -> Result<Point3> {
    internal_point(k, b, f)
}

/// The B-rep forms the face queries `CalculateAnInternalPoint` and
/// `CreateCurvesByTrimming` classify on: `&mut Brep` in place
/// ([`curve_on_classify_mut`]), `&Brep` on the classification's snapshot.
trait QueryBrep: FaceBrep + Sized {
    /// `sm_FaceClassifyUVLine` of face `f` with `objects`.
    #[allow(clippy::too_many_arguments)] // sm_FaceClassifyUVLine's arguments
    fn classify_uv_line(
        k: &Kernel,
        f: FaceId,
        objects: &mut UvLineObjects<Self>,
        start: Point2,
        end: Point2,
        src_zone_tol_3d: f64,
        cc: &mut CurveClassification<UvLineHandle>,
    ) -> Result<()>;

    /// [`classify_curve_on_face`] of face `f`.
    #[allow(clippy::too_many_arguments)] // upstream's constructor arguments
    fn classify_curve(
        &mut self,
        k: &Kernel,
        f: FaceId,
        curve: &Curve,
        with_uv_curve: bool,
        tol: f64,
        data_size: usize,
    ) -> Result<Vec<CurveInterval<ClassHandle>>>;
}

impl QueryBrep for &Brep {
    fn classify_uv_line(
        k: &Kernel,
        f: FaceId,
        objects: &mut UvLineObjects<Self>,
        start: Point2,
        end: Point2,
        src_zone_tol_3d: f64,
        cc: &mut CurveClassification<UvLineHandle>,
    ) -> Result<()> {
        let b = objects.b;
        qf3::face_classify_uv_line(k, b, f, objects, start, end, src_zone_tol_3d, cc)
    }

    fn classify_curve(
        &mut self,
        k: &Kernel,
        f: FaceId,
        curve: &Curve,
        with_uv_curve: bool,
        tol: f64,
        data_size: usize,
    ) -> Result<Vec<CurveInterval<ClassHandle>>> {
        classify_curve_on_face(k, self, f, curve, with_uv_curve, tol, data_size)
    }
}

impl QueryBrep for &mut Brep {
    fn classify_uv_line(
        k: &Kernel,
        f: FaceId,
        objects: &mut UvLineObjects<Self>,
        start: Point2,
        end: Point2,
        src_zone_tol_3d: f64,
        cc: &mut CurveClassification<UvLineHandle>,
    ) -> Result<()> {
        qf3::face_classify_uv_line_mut(k, f, objects, start, end, src_zone_tol_3d, cc)
    }

    fn classify_curve(
        &mut self,
        k: &Kernel,
        f: FaceId,
        curve: &Curve,
        with_uv_curve: bool,
        tol: f64,
        data_size: usize,
    ) -> Result<Vec<CurveInterval<ClassHandle>>> {
        classify_curve_on_face_in_place(k, self, f, curve, with_uv_curve, tol, data_size)
    }
}

/// `CalculateAnInternalPoint` on `b` (see [`QueryBrep`]).
fn internal_point<B: QueryBrep>(k: &Kernel, b: B, f: FaceId) -> Result<Point3> {
    interior_line_points(k, b, f, 0.45, true)?
        .into_iter()
        .next()
        .ok_or_else(|| SolidError::topology(OP, TopologyFailure::NoInteriorPoint))
}

/// Points inside face `f`, one in every interior interval of `CalculateAnInternalPoint`'s
/// 20 constant-V then 20 constant-U UV lines, each at the fraction `at` of its interval: the
/// first only when `first_only` (that routine's point). A face no line meets inside gives none.
///
/// # Errors
///
/// As [`calculate_an_internal_point`], but for a face with no interior interval.
pub fn interior_line_samples(k: &Kernel, b: &mut Brep, f: FaceId, at: f64) -> Result<Vec<Point3>> {
    interior_line_points(k, b, f, at, false)
}

/// [`interior_line_samples`] on `b` (see [`QueryBrep`]).
fn interior_line_points<B: QueryBrep>(
    k: &Kernel,
    b: B,
    f: FaceId,
    at: f64,
    first_only: bool,
) -> Result<Vec<Point3>> {
    // locals
    let face = b.brep().face(f)?;
    let uv_dom = face.uv_domain;
    let u_min = uv_dom.u_min();
    let u_max = uv_dom.u_max();
    let v_min = uv_dom.v_min();
    let v_max = uv_dom.v_max();
    // SmTol::GetZoneTol3d(this): the face's tolerance (SM_USE_OLDTOL)
    let src_zone_tol_3d = face.tolerance;

    // no work - no surface
    let Some(surf) = face.surface.as_ref() else {
        return Err(Failure::new(OP, TopologyFailure::FaceWithoutSurface)
            .with_status(SM_ERR)
            .into_error());
    };

    // no work - Bspline surface with no owner
    if surf.owner().is_none() {
        return Err(Failure::new(
            OP,
            TopologyFailure::Defect {
                why: "the face's surface names no owner; the kernel sets a surface's \
                    owner when it attaches the surface to its face",
            },
        )
        .into_error());
    }

    let mut classification: CurveClassification<UvLineHandle> = CurveClassification::new(k);
    let mut uv_objects = UvLineObjects::new(b, f);
    let mut points = Vec::new();

    // first for constant U then V isoparameter lines
    for ii in 0..2 {
        for jj in 0..20_u32 {
            let param = f64::from(jj) / 21.0;
            let (start, end) = if ii == 0 {
                // constant V
                let v = (1.0 - param) * v_min + (param) * v_max;
                (Point2::new(u_min, v), Point2::new(u_max, v))
            } else {
                // constant U
                let u = (1.0 - param) * u_min + (param) * u_max;
                (Point2::new(u, v_min), Point2::new(u, v_max))
            };

            // classify the target UVLine (status ignored upstream; passed on as the fork,
            // tangency-labs/smlib 6997962, except for a line whose image is one point, such
            // as a sphere's pole row: dropping the face's vertices on it fails (#19189))
            if let Err(e) = B::classify_uv_line(
                k,
                f,
                &mut uv_objects,
                start,
                end,
                src_zone_tol_3d,
                &mut classification,
            ) {
                if e.is_unported_or_cancelled()
                    || !uv_line_collapses(k, uv_objects.brep(), f, start, end, src_zone_tol_3d)
                {
                    return Err(e);
                }
                continue;
            }

            // when intervals were found in the face
            for ivl in classification.intervals() {
                if ivl.mid.point_class() == PointClassType::Face {
                    // Found an interior point (on the classification's UV line).
                    let Some(uv_crv) = classification
                        .curve()
                        .and_then(|h| ClassGeometry::curve(&uv_objects, h))
                    else {
                        continue;
                    };
                    let curve_parameter = ivl.interval.evaluate(at);
                    let Ok(uv3) = uv_crv.evaluate_point(k, curve_parameter) else {
                        continue;
                    };
                    // pSurface: the face's surface, read after the classification's
                    // edits (it stays the same surface)
                    let Some(surf) = uv_objects.brep().face(f)?.surface.as_ref() else {
                        return Err(Failure::new(
                            OP,
                            TopologyFailure::Defect {
                                why: "the face has no surface after a UV line was \
                                    classified against it, though it had one \
                                    before; the classification adds UV trim \
                                    curves and does not change a face's surface",
                            },
                        )
                        .into_error());
                    };
                    let Ok(p) = surf.evaluate_point(k, Point2::new(uv3.x, uv3.y)) else {
                        continue;
                    };
                    points.push(p);
                    if first_only {
                        return Ok(points);
                    }
                }
            }
        }
    }

    // arrive here when no curve classify to face: none
    Ok(points)
}

/// `GetPointsInFace`: `point_count` points sampled inside the face with their
/// positions and normals. A rectangularly trimmed face is sampled on a grid of
/// constant-U columns; another face samples interior intervals of classified
/// constant-U UV lines. With more than one point the V values are dithered by a
/// random draw each, which keeps the samples off a face's symmetric lines. The draws come
/// from a generator the call makes from the kernel's seed ([`Kernel::seeded_rng`]): point
/// `i` takes draw `i` of that seed's sequence, so the points are a function of the face,
/// the count and the seed, and the same call gives the same points whatever the kernel
/// sampled before. (The inner-shell tests sample their faces through
/// [`points_in_face_drawing`], one generator per call for all of them.)
///
/// The rectangular branch starts at the domain's minimum and sizes its columns by the
/// domain's u length over the column count plus one (upstream samples fractions of the
/// UV domain's lengths from zero; WR-86). Counts above 30 still plan only
/// `min(count, 30)` columns and stop at the requested count, so when those rows do not
/// divide the requested count the last sampled column is truncated and later columns
/// are not sampled; this is not uniform coverage of the domain for every count.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; `SM_ERR` for a UV domain not longer than
/// `SM_EFF_ZERO` in either direction and when no interior line is found;
/// [`SolidError::InvalidInput`] for more than [`MAX_POINTS_IN_FACE`] points or a face
/// without surface; [`SolidError::Unported`] for the trimmed branch.
pub fn points_in_face(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    point_count: u64,
) -> Result<PointsInFace> {
    // this call's own draws, from the start of the seed's sequence
    let mut rng = k.seeded_rng();
    points_in_face_drawing(k, b, f, point_count, &mut rng)
}

/// [`points_in_face`] with its dithers drawn from `rng`, which the caller made for its own
/// call: a routine that samples several faces in one call (the inner-shell tests) draws
/// them all from one generator in its own order, so each face takes the next draws of
/// that call's sequence rather than the same first ones.
///
/// # Errors
///
/// Those of [`points_in_face`].
pub fn points_in_face_drawing(
    k: &mut Kernel,
    b: &mut Brep,
    f: FaceId,
    point_count: u64,
    rng: &mut Rng,
) -> Result<PointsInFace> {
    // init output
    let mut out = PointsInFace::default();

    // check input - return SM_ERR for degenerate surface
    let face = b.face(f)?;
    let dom = face.uv_domain;
    let mut u_interval = dom.u_interval();
    let v_interval = dom.v_interval();
    let u_len = u_interval.length();
    let mut v_inc = v_interval.length();
    if u_len <= EFF_ZERO || v_inc <= EFF_ZERO {
        return Err(SolidError::topology(
            OP,
            TopologyFailure::DegenerateUvDomain,
        ));
    }
    if point_count == 0 {
        return Ok(out);
    }
    if point_count > MAX_POINTS_IN_FACE {
        return Err(null("GetPointsInFace: point count too large"));
    }

    // locals (the surface is cloned: the face classifications below edit `b`)
    let rectangular_trim = face.rectangular_trim;
    let surf = surface_deref(b, f)?.clone();
    let count = point_count as usize;
    let mut trim_curve_cnt = (2 * point_count).min(30);

    if rectangular_trim == 1 {
        // when faced is rectangularly trimmed
        trim_curve_cnt = point_count.min(30);
        // column i at the domain's minimum u plus i + 1 increments of the domain's u
        // length over the column count plus one, row j likewise in v (WR-86; upstream
        // starts from zero with the search count's increment). Each is one product and
        // one sum from the minimum, not a running sum: added up from a large minimum,
        // the increments' roundings carry later columns past the domain's maximum.
        let u_min = u_interval.min();
        let v_min = v_interval.min();
        let u_inc = u_len / (trim_curve_cnt + 1) as f64;
        let j_cnt = if (point_count / trim_curve_cnt) * trim_curve_cnt < point_count {
            (point_count / trim_curve_cnt) + 1
        } else {
            point_count / trim_curve_cnt
        };
        v_inc /= (j_cnt + 1) as f64;

        // generate an array of sample points
        for i in 0..trim_curve_cnt {
            let u = u_min + (i + 1) as f64 * u_inc;
            for j in 0..j_cnt {
                if out.uv.len() == count {
                    break;
                }
                let v = v_min + (j + 1) as f64 * v_inc;
                let v_dither = if point_count > 1 {
                    rand_dither(rng) * v_inc
                } else {
                    0.0
                };
                out.uv.push(Point2::new(u, v + v_dither));
            }
        }
    } else {
        // face is trimmed - classify UV isoParameterUVTrimCurves
        let u_inc = 1.0 / ((trim_curve_cnt + 1) as f64);

        // set search range to face boundary domain
        // (status ignored upstream, where a failure still outputs the face's UV domain;
        // passed on as the fork, tangency-labs/smlib 6997962)
        let trim_uv_domain = calculate_uv_domain_from_uv_trim_curves(k, b, f)?;
        let srf_dom = surf.natural_uv_domain_with_nurb(k)?;
        // (SmExtent2d::Intersect fails when disjoint; status passed on as the fork)
        let uv_dom = srf_dom.intersect(&trim_uv_domain)?;
        // SetMinMax status passed on as the fork
        u_interval.set_min_max(uv_dom.min().x, uv_dom.max().x)?;

        // create isoParameter UVTrimCurve - we'll keep reusing it until done
        let uv_start = dom.evaluate(u_inc, 0.0);
        let uv_end = dom.evaluate(u_inc, 1.0);
        let mut uv_curve = BSplineCurve::create_line_segment(
            2,
            Point3::new(uv_start.x, uv_start.y, 0.0),
            Point3::new(uv_end.x, uv_end.y, 0.0),
        )
        .map_err(|e| {
            Failure::new(OP, TopologyFailure::IsoLineNotMade)
                .caused_by(e)
                .into_error()
        })?;

        // for all u values of interest - see if any map to inside the face
        let mut classes: Vec<(f64, Vec<CurveInterval<ClassHandle>>, Curve)> = Vec::new();
        let mut ii: u64 = 0;
        while ii < trim_curve_cnt && (classes.len() as u64) < point_count {
            // start in the middle work our way out
            let half = (trim_curve_cnt / 2) as f64;
            let off = if ii % 2 == 0 {
                (ii / 2) as f64
            } else {
                -(ii.div_ceil(2) as f64)
            };
            let u_param = (half + off) * u_inc;
            let u = u_interval.evaluate(u_param);

            // move pNurb to desired U param value
            {
                let cur = uv_curve.get_or_create_gw_nurb()?;
                for pw in cur.cpts_mut().iter_mut().take(2) {
                    pw.x = u;
                }
            }

            // classify the isoParameter UVTrimCurve against the face
            let tol = b.face(f)?.tolerance;
            let crv = Curve::from(uv_curve.clone());
            let intervals = classify_curve_on_face_in_place(k, b, f, &crv, true, tol, 0)?;
            if intervals
                .iter()
                .any(|ivl| ivl.mid.point_class() == PointClassType::Face)
            {
                classes.push((u, intervals, crv));
            }
            ii += 1;
        }

        // if we failed to find any U Params inside the face quit
        if classes.is_empty() {
            return Err(SolidError::topology(
                OP,
                TopologyFailure::NoIsoLineCrossesFace,
            ));
        }

        // number of points to sample from each iso curve
        let n_classes = classes.len() as u64;
        let smp_cnt = if (point_count / n_classes) * n_classes == point_count {
            point_count / n_classes
        } else {
            (point_count / n_classes) + 1
        };

        // for every Classified Curve
        for (u_param, intervals, crv) in &classes {
            // for every curve interval that's inside the face
            if let Some(ivl) = intervals
                .iter()
                .find(|ivl| ivl.mid.point_class() == PointClassType::Face)
            {
                for kk in 0..smp_cnt {
                    let v_dither = if point_count > 1 {
                        rand_dither(rng)
                    } else {
                        0.0
                    };
                    let v_norm = ((kk + 1) as f64 + v_dither) / ((smp_cnt + 1) as f64);
                    // status ignored upstream (the point keeps its default value);
                    // passed on as the fork
                    let uv_point = crv.evaluate_point(k, ivl.interval.evaluate(v_norm))?;
                    out.uv.push(Point2::new(*u_param, uv_point.y));
                }
            }
        }
    }

    // arrive here after picking a sUV Pnts to evaluate - set outputs (statuses ignored
    // upstream, passed on as the fork)
    for &uv in &out.uv {
        let pnt = surf.evaluate_point(k, uv)?;
        let nrm = surf.evaluate_normal(k, uv, Side::Left, Side::Left)?;
        out.pv.push(pnt);
        out.pv.push(nrm);
    }

    // all done
    Ok(out)
}

/// `CreateCurvesByTrimming`: the parts of the given curves on the face (inside or on
/// its boundary). With UV curves the trimming classifies them in UV space (3D curves,
/// when also given, are trimmed in sync), else the 3D curves are classified in 3D.
/// `curve_tolerance` is the tolerance the curves were built to (the face tolerance is
/// used when larger or not given). `want_3d` / `want_uv` ask for the outputs.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::InvalidInput`] for a face
/// without surface (UV trimming) or a missing 3D curve (3D trimming) or no curves
/// (upstream dereferences them); [`SolidError::Unported`] from the classification.
#[allow(clippy::too_many_arguments)]
pub fn create_curves_by_trimming(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    curve_tolerance: Option<f64>,
    curves_3d: Option<&[Option<Curve>]>,
    uv_curves: Option<&[Option<Curve>]>,
    want_3d: bool,
    want_uv: bool,
) -> Result<TrimmedCurves> {
    curves_by_trimming(
        k,
        b,
        f,
        curve_tolerance,
        curves_3d,
        uv_curves,
        want_3d,
        want_uv,
    )
}

/// [`create_curves_by_trimming`] for a caller that holds only `&Brep`
/// (`intersect::topology_solver`'s face silhouettes, whose objects lend the face's
/// B-rep read-only): the classifications run on a private copy of the B-rep
/// ([`classify_curve_on_face`]), so their lazy edits are dropped.
///
/// # Errors
///
/// As [`create_curves_by_trimming`].
#[allow(clippy::too_many_arguments)]
pub fn create_curves_by_trimming_snapshot(
    k: &Kernel,
    b: &Brep,
    f: FaceId,
    curve_tolerance: Option<f64>,
    curves_3d: Option<&[Option<Curve>]>,
    uv_curves: Option<&[Option<Curve>]>,
    want_3d: bool,
    want_uv: bool,
) -> Result<TrimmedCurves> {
    curves_by_trimming(
        k,
        b,
        f,
        curve_tolerance,
        curves_3d,
        uv_curves,
        want_3d,
        want_uv,
    )
}

/// `CreateCurvesByTrimming` on `b` (see [`QueryBrep`]).
#[allow(clippy::too_many_arguments)]
fn curves_by_trimming<B: QueryBrep>(
    k: &Kernel,
    mut b: B,
    f: FaceId,
    curve_tolerance: Option<f64>,
    curves_3d: Option<&[Option<Curve>]>,
    uv_curves: Option<&[Option<Curve>]>,
    want_3d: bool,
    want_uv: bool,
) -> Result<TrimmedCurves> {
    // locals
    let mut new_3d: Vec<Curve> = Vec::new();
    let mut new_uv: Vec<Option<Curve>> = Vec::new();

    // get max allowed distance from output 3DCurves to face
    let face_tol = tolerance(b.brep(), f)?;
    let tol_3d = match curve_tolerance {
        Some(t) => face_tol.max(t),
        None => face_tol,
    };

    if let Some(uv_list) = uv_curves {
        // a reasonable 2d tolerance based on the 3d tol
        let surf = surface_deref(b.brep(), f)?;
        let uv_scale = approx_derivative_lengths(k, surf, &uv_domain(b.brep(), f)?)?;
        let mut uv_scale_avg = 0.5 * (uv_scale.x + uv_scale.y);
        if uv_scale_avg < tol_3d / 1000.0 {
            uv_scale_avg = tol_3d / 1000.0;
        }
        let tol_uv = tol_3d / uv_scale_avg;

        // for every UVCurve
        for (i, uv) in uv_list.iter().enumerate() {
            // skip missing or degenerate UVTrimCurves
            let Some(curve) = uv else { continue };
            if curve.is_degenerate(k, EFF_ZERO, None)? {
                continue;
            }

            // classify the UVCurve against the face
            let intervals = b.classify_curve(k, f, curve, true, tol_uv, 20)?;

            // for every curve classification
            for ivl in &intervals {
                let scaled_zero = EFF_ZERO * (1.0 + ivl.interval.max().abs());

                // skip degenerate parametric length intervals
                if ivl.interval.max() - ivl.interval.min() < scaled_zero {
                    continue;
                }

                // when interval classifies to face or edge
                if ivl.mid.point_class() == PointClassType::Face
                    || ivl.mid.point_class() == PointClassType::Edge
                {
                    // When saving 3DCurves - place trimmed 3DCurve copy into s3DCurves array
                    if want_3d {
                        if let Some(list) = curves_3d {
                            let c3 = list
                                .get(i)
                                .and_then(Option::as_ref)
                                .ok_or_else(|| null("CreateCurvesByTrimming: missing 3D curve"))?;
                            let (copy, r) =
                                trimmed_slice(k, c3, &ivl.interval).ok_or_else(|| {
                                    null("CreateCurvesByTrimming: 3D curve is not a B-spline")
                                })?;
                            r?;
                            new_3d.push(copy);
                        }
                    }

                    // place trimmed UVcurve copy into sUVCurves array (added before
                    // trimming)
                    match trimmed_slice(k, curve, &ivl.interval) {
                        Some((copy, r)) => {
                            new_uv.push(Some(copy));
                            r?;
                        }
                        None => new_uv.push(None),
                    }
                }
            }
        }
    } else {
        // Must be 3D trimming only
        let list = curves_3d.ok_or_else(|| null("CreateCurvesByTrimming: no curves to trim"))?;

        // for every 3DCurve
        for c in list {
            let curve = c
                .as_ref()
                .ok_or_else(|| null("CreateCurvesByTrimming: missing 3D curve"))?;

            // skip degenerate curves
            if curve.is_degenerate(k, EFF_ZERO, None)? {
                continue;
            }

            // Classify the curve against the face
            let intervals = b.classify_curve(k, f, curve, false, tol_3d, 20)?;

            for ivl in &intervals {
                if ivl.mid.point_class() == PointClassType::Face
                    || ivl.mid.point_class() == PointClassType::Edge
                {
                    // place a trimmed curve copy into output
                    let (copy, r) = trimmed_slice(k, curve, &ivl.interval).ok_or_else(|| {
                        null("CreateCurvesByTrimming: 3D curve is not a B-spline")
                    })?;
                    r?;
                    new_3d.push(copy);
                }
            }
        }
    }

    // Now set output
    Ok(TrimmedCurves {
        curves_3d: want_3d.then_some(new_3d),
        uv_curves: want_uv.then_some(new_uv),
    })
}
