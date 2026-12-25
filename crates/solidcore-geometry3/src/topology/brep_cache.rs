// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep_cache` has in this crate, besides all that the crates below have under this name.


use crate::error::topology::TopologyFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::a_object::{BREP_TYPE, POLY_BREP_TYPE};
use crate::geom::extent3d::Extent3d;
use crate::geom::object;
use crate::geom::tree::{NodeGeomType, Tree, TreeOwner};
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::query::brep as qbrep;
use crate::query::poly::PolyEdgeId;
use crate::query::poly::PolyFaceId;
use crate::query::poly::PolyVertexId;
use crate::topology::edge;
use crate::topology::EdgeId;
use crate::topology::FaceId;
use crate::topology::VertexId;

/// Geometry held in a B-rep cache; curve and surface ids name their owning records.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CacheObject {
    /// An owner outside the adapter's exact topology records.
    Other(object::ObjectRef),
    /// The source B-rep of a topology solver.
    Brep,
    /// An edge record (distinct from its curve).
    Edge(EdgeId),
    /// A face record (distinct from its surface).
    Face(FaceId),
    /// An exact vertex.
    Vertex(VertexId),
    /// A curve belonging to an edge.
    Curve(EdgeId),
    /// A surface belonging to a face.
    Surface(FaceId),
    /// A polygon vertex.
    PolyVertex(PolyVertexId),
    /// A polygon edge.
    PolyEdge(PolyEdgeId),
    /// A polygon face.
    PolyFace(PolyFaceId),
}

impl crate::geom::solution_array::SolutionObject for CacheObject {
    fn kind(&self) -> crate::geom::solution_array::ObjectKind {
        use crate::geom::solution_array::ObjectKind;
        match self {
            Self::Vertex(_) => ObjectKind::Vertex,
            Self::Curve(_) => ObjectKind::Curve,
            Self::Surface(_) => ObjectKind::Surface,
            Self::Edge(_) => ObjectKind::Edge,
            Self::Face(_) => ObjectKind::Face,
            Self::PolyVertex(_) => ObjectKind::PolyVertex,
            Self::PolyEdge(_) => ObjectKind::PolyEdge,
            Self::PolyFace(_) => ObjectKind::PolyFace,
            Self::Brep | Self::Other(_) => ObjectKind::Other,
        }
    }
}

impl crate::intersect::point_class::ClassObject for CacheObject {
    fn class_kind(&self) -> crate::intersect::point_class::ClassObjectKind {
        use crate::intersect::point_class::ClassObjectKind;
        match self {
            Self::Vertex(_) => ClassObjectKind::Vertex,
            Self::Curve(_) => ClassObjectKind::Curve,
            Self::Surface(_) => ClassObjectKind::Surface,
            Self::Edge(_) => ClassObjectKind::Edge,
            Self::Face(_) => ClassObjectKind::Face,
            Self::Brep
            | Self::Other(_)
            | Self::PolyVertex(_)
            | Self::PolyEdge(_)
            | Self::PolyFace(_) => ClassObjectKind::Other,
        }
    }
}

/// Conventional identities for a single B-rep: the type code and raw arena index.
/// Callers using other `ObjectKey`s pass their own mapping to build/resize instead.
pub fn arena_identity(object: CacheObject) -> object::ObjectRef {
    use crate::geom::attribute::ObjectKey;
    let (type_code, key) = match object {
        CacheObject::Edge(e) | CacheObject::Curve(e) => (edge::TYPE, u64::from(e.index())),
        CacheObject::Face(f) | CacheObject::Surface(f) => {
            (crate::topology::face::p2::TYPE, u64::from(f.index()))
        }
        CacheObject::Vertex(v) => (crate::topology::vertex::TYPE, u64::from(v.index())),
        _ => (BREP_TYPE, 0),
    };
    object::ObjectRef {
        type_code,
        key: ObjectKey(key),
    }
}
