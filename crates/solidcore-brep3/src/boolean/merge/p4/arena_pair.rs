// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p4::arena_pair` has in this crate, besides all that the crates below have under this name.


use super::notification_keys::NotificationKeys;
use crate::boolean::topology_intersector::p1 as ti;
use crate::curve::curve::Curve as SmCurve;
use crate::error::boolean::BooleanFailure;
use crate::error::geom::GeomFailure;
use crate::geom::a_object::BREP_TYPE;
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{ObjectRef, ShapeMember};
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{update_object_tolerance_within, TopologyToUpdate};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p6::MergeContext;
use crate::intersect::point_class::{
    ClassGeometry, ClassObject, ClassObjectKind, MergeOutputs, PointClassType, PointClassification,
};
use crate::intersect::topology_solver::p1::TopologyObjects;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p2::point_classify;
use crate::query::face::p2::PointClassifyOptions;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p7;
use crate::topology::brep_cache::{arena_identity, BrepCache, CacheObject, CacheSource};
use crate::topology::edge as ed;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3 as eu3;
use crate::topology::face::p2 as fp2;
use crate::topology::face::p3 as fp3;
use crate::topology::face::p3::FaceIntersectCaches;
use crate::topology::face::p3::FaceIntersectOptions;
use crate::topology::loopuse as lu;
use crate::topology::vertex as vx;
use crate::topology::{
    Brep, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, RegionId, VertexId,
    VertexuseId,
};
use crate::{EntityRef, SolidError};
use std::cell::Cell;
use std::rc::Rc;
pub const K_VERTEX: u8 = 0;
pub const K_EDGE: u8 = 1;
pub const K_FACE: u8 = 2;
pub const K_EDGE_CURVE: u8 = 3;
pub const K_FACE_SURFACE: u8 = 4;
pub const K_CURVE: u8 = 5;
pub const K_BREP: u8 = 6;
pub const K_EXTRA: u8 = 7;
pub const K_EDGEUSE: u8 = 8;
pub const K_VERTEXUSE: u8 = 9;
pub const K_LOOP: u8 = 10;
const K_TI: u8 = 11;
pub const K_TRIM_CURVE: u8 = 12;
pub const K_NULL: u8 = 13;
pub const K_REGION: u8 = 14;
pub const K_LOOPUSE: u8 = 15;
pub const K_FACEUSE: u8 = 16;
/// An object handle: the B-rep (`2` for the curve stores, `-1` for the intersector),
/// the kind and the index. Ordered by operand, class and arena index. A
/// curve handle also carries its curve's natural interval (what `SmSolutionArray`
/// reads through `SmCurve::GetNaturalInterval`); it takes no part in identity.
#[derive(Debug, Clone, Copy)]
pub struct H {
    pub b: i8,
    pub kind: u8,
    pub i: u32,
    pub ivl: [f64; 2],
}

impl PartialEq for H {
    fn eq(&self, o: &Self) -> bool {
        (self.b, self.kind, self.i) == (o.b, o.kind, o.i)
    }
}

impl Eq for H {}

impl PartialOrd for H {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}

impl Ord for H {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        (self.b, self.kind, self.i).cmp(&(o.b, o.kind, o.i))
    }
}

pub const fn hd(b: i8, kind: u8, i: u32) -> H {
    H {
        b,
        kind,
        i,
        ivl: [f64::NAN, f64::NAN],
    }
}

/// A curve handle carrying the curve's natural interval.
pub fn curve_h(b: i8, kind: u8, i: u32, c: &SmCurve) -> H {
    let ivl = c.natural_interval();
    H {
        b,
        kind,
        i,
        ivl: [ivl.min(), ivl.max()],
    }
}

impl ClassObject for H {
    fn class_kind(&self) -> ClassObjectKind {
        match self.kind {
            K_VERTEX => ClassObjectKind::Vertex,
            K_EDGE => ClassObjectKind::Edge,
            K_FACE => ClassObjectKind::Face,
            K_EDGE_CURVE | K_CURVE | K_EXTRA | K_TRIM_CURVE => ClassObjectKind::Curve,
            K_FACE_SURFACE => ClassObjectKind::Surface,
            K_EDGEUSE => ClassObjectKind::Edgeuse,
            K_VERTEXUSE => ClassObjectKind::Vertexuse,
            K_LOOP => ClassObjectKind::Loop,
            K_REGION => ClassObjectKind::Region,
            _ => ClassObjectKind::Other,
        }
    }
}

impl SolutionObject for H {
    fn kind(&self) -> ObjectKind {
        match self.kind {
            K_VERTEX => ObjectKind::Vertex,
            K_EDGE => ObjectKind::Edge,
            K_FACE => ObjectKind::Face,
            K_EDGE_CURVE | K_CURVE | K_EXTRA | K_TRIM_CURVE => ObjectKind::Curve,
            K_FACE_SURFACE => ObjectKind::Surface,
            _ => ObjectKind::Other,
        }
    }
    fn natural_interval(&self) -> Option<Extent1d> {
        match self.kind {
            K_EDGE_CURVE | K_CURVE | K_EXTRA if self.ivl.first()?.is_finite() => Some(
                Extent1d::from_min_max(*self.ivl.first()?, *self.ivl.get(1)?),
            ),
            _ => None,
        }
    }
}

pub const TI_HANDLE: H = hd(-1, K_TI, 0);

pub const fn brep_h(b: i8) -> H {
    hd(b, K_BREP, b as u32)
}

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input("boolean::merge::p4::arena_pair", reason)
}

/// The Boolean refusal for a constructed update whose measured gap is past the bound its
/// inputs certify, keeping the geometry failure as its cause: the typed `needed`/`bound`
/// and where it was built stay reachable through [`std::error::Error::source`].
pub fn growth_past_bound(e: SolidError) -> SolidError {
    let Some((needed, bound)) = e.geom_failure().and_then(|failure| match failure {
        GeomFailure::ToleranceGrowthPastBound { needed, bound } => Some((*needed, *bound)),
        _ => None,
    }) else {
        return e;
    };
    let operation = e.operation();
    crate::error::Failure::new(
        operation,
        BooleanFailure::EdgeMergeOverreaches {
            needed,
            limit: bound,
        },
    )
    .caused_by(e)
    .into_error()
}
pub const fn vid(h: H) -> VertexId {
    VertexId::from_index(h.i)
}
pub const fn eid(h: H) -> EdgeId {
    EdgeId::from_index(h.i)
}
pub const fn fid(h: H) -> FaceId {
    FaceId::from_index(h.i)
}
pub const OP_FACE_CACHE: &str = "boolean::merge::p4::arena_pair::face_cache_target";

/// The handle of an entity of operand `b` a face's trimmed surface cache names (its
/// faces, edges, vertices, loop uses, edge uses and vertex uses).
pub fn cache_entity_h(b: i8, e: EntityRef) -> crate::Result<H> {
    Ok(match e {
        EntityRef::Face(f) => hd(b, K_FACE, f.index()),
        EntityRef::Edge(x) => hd(b, K_EDGE, x.index()),
        EntityRef::Vertex(v) => hd(b, K_VERTEX, v.index()),
        EntityRef::Loopuse(lu) => hd(b, K_LOOPUSE, lu.index()),
        EntityRef::Edgeuse(eu) => hd(b, K_EDGEUSE, eu.index()),
        EntityRef::Vertexuse(vu) => hd(b, K_VERTEXUSE, vu.index()),
        _ => return Err(invalid("entity a surface cache does not name")),
    })
}

/// The entity of operand `b` a surface cache handle names (inverse of
/// [`cache_entity_h`]).
pub fn cache_h_entity(b: i8, h: H) -> crate::Result<EntityRef> {
    if h.b != b {
        return Err(invalid("surface cache handle of another operand"));
    }
    Ok(match h.kind {
        K_FACE => EntityRef::Face(fid(h)),
        K_EDGE => EntityRef::Edge(eid(h)),
        K_VERTEX => EntityRef::Vertex(vid(h)),
        K_LOOPUSE => EntityRef::Loopuse(LoopuseId::from_index(h.i)),
        K_EDGEUSE => EntityRef::Edgeuse(EdgeuseId::from_index(h.i)),
        K_VERTEXUSE => EntityRef::Vertexuse(VertexuseId::from_index(h.i)),
        _ => return Err(invalid("handle a surface cache does not name")),
    })
}

pub fn encode(entity: EntityRef, other: bool) -> H {
    let (kind, i) = match entity {
        EntityRef::Face(f) => (K_FACE, f.index()),
        EntityRef::Edge(e) => (K_EDGE, e.index()),
        EntityRef::Vertex(v) => (K_VERTEX, v.index()),
        _ => (K_NULL, 0),
    };
    hd(i8::from(other), kind, i)
}
pub fn decode(h: H) -> EntityRef {
    match h.kind {
        K_FACE => EntityRef::Face(fid(h)),
        K_EDGE => EntityRef::Edge(eid(h)),
        K_VERTEX => EntityRef::Vertex(vid(h)),
        _ => EntityRef::Brep(BrepId::from_index(h.i)),
    }
}

pub fn surface_handle(other: bool, face: FaceId) -> H {
    hd(i8::from(other), K_FACE_SURFACE, face.index())
}

// A nonempty subset whose external identities match no surface must still
// exclude every actual surface. Operand 2 has no B-rep surfaces in this adapter.
pub fn unmatched_surface() -> H {
    hd(2, K_FACE_SURFACE, 0)
}

/// A face of `MergeCoincidentSurfaces`' output lists: the primary's (`other` false) or
/// the other operand's.
pub fn merged_face(h: H, other: bool) -> crate::Result<FaceId> {
    if h.kind == K_FACE && h.b == i8::from(other) {
        Ok(fid(h))
    } else {
        Err(invalid("merged face is not a face of its operand"))
    }
}

pub fn deleted_vertex(h: H) -> crate::Result<VertexId> {
    if h.b == 0 && h.kind == K_VERTEX {
        Ok(vid(h))
    } else {
        Err(invalid("deleted vertex is not a primary vertex"))
    }
}
pub fn deleted_edge(h: H) -> crate::Result<EdgeId> {
    if h.b == 0 && h.kind == K_EDGE {
        Ok(eid(h))
    } else {
        Err(invalid("deleted edge is not a primary edge"))
    }
}
