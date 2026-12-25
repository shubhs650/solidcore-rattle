// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p2` has in this crate, besides all that the crates below have under this name.


use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::point_set::PointContainment;
use crate::geom::tree::{NodeClass, NodeData};
use crate::intersect::point_class::ClassObject;
use crate::intersect::point_class::ClassObjectKind;
use crate::intersect::point_class::PointClassType;
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::topology::brep::validation::spatial::SpatialIndex;
use crate::topology::face::p2 as fp2;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

impl ClassObject for EntityRef {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Face(_) => ClassObjectKind::Face,
            Self::Edge(_) => ClassObjectKind::Edge,
            Self::Vertex(_) => ClassObjectKind::Vertex,
            Self::Loop(_) => ClassObjectKind::Loop,
            Self::Region(_) => ClassObjectKind::Region,
            Self::Faceuse(_) => ClassObjectKind::Faceuse,
            Self::Loopuse(_) => ClassObjectKind::Loopuse,
            Self::Edgeuse(_) => ClassObjectKind::Edgeuse,
            Self::Vertexuse(_) => ClassObjectKind::Vertexuse,
            Self::Brep(_) | Self::Shell(_) => ClassObjectKind::Other,
        }
    }
}
