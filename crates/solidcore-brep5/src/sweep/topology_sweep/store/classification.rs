// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::topology_sweep::store::classification` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::Curve;
use crate::error::{EntityRef, Result};
use crate::geom::object::ObjectRef;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, LoopId, VertexId, VertexuseId};

#[derive(Clone, Copy, PartialEq)]
pub enum Handle {
    Topology(EntityRef),
    Axis,
    EdgeCurve(EdgeId),
    Trim(EdgeuseId),
    Surface(FaceId),
}

impl ClassObject for Handle {
    fn class_kind(&self) -> ClassObjectKind {
        match self {
            Self::Topology(e) => e.class_kind(),
            Self::Axis | Self::EdgeCurve(_) | Self::Trim(_) => ClassObjectKind::Curve,
            Self::Surface(_) => ClassObjectKind::Surface,
        }
    }
}
