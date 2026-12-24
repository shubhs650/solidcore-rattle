// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::point_class` has in this crate, besides all that the crates below have under this name.


use crate::error::intersect::IntersectFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::math::{max2, Point2, Point3, Vec3, BIG_DOUBLE};
use crate::topology::edge;
use crate::topology::face;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::FaceId;

/// The kind of object a point is classified to (`SmPointClassificationType`). The
/// discriminants are the upstream values; `SmCurveClassification` depends on their
/// order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
#[repr(i32)]
pub enum PointClassType {
    /// `SM_PC_UNKNOWN`: not classified yet.
    #[default]
    Unknown = 100,
    /// `SM_PC_REGION`: in a topological region (`SmRegion`).
    Region = 101,
    /// `SM_PC_FACE`: on or near a face (`SmFace`).
    Face = 102,
    /// `SM_PC_EDGE`: on or near an edge (`SmEdge`).
    Edge = 103,
    /// `SM_PC_VERTEX`: on or near a vertex (`SmVertex`).
    Vertex = 104,
    /// `SM_PC_POINT`: on or near a geometric point (`SmPoint3d`).
    Point = 105,
    /// `SM_PC_CURVE`: on or near a curve (`SmCurve`).
    Curve = 106,
    /// `SM_PC_SURFACE`: on or near a surface (`SmSurface`).
    Surface = 107,
    /// `SM_PC_VOLUME`: on, in or near a volume (`SmVolume`).
    Volume = 108,
    /// `SM_PC_EDGEUSE`: on or near an edgeuse (`SmEdgeuse`).
    Edgeuse = 109,
    /// `SM_PC_NOTHING`: known not to map to any object.
    Nothing = 110,
}

impl PointClassType {
    /// The upstream enum value.
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }

    /// The type with upstream value `code`, if any.
    #[must_use]
    pub const fn from_code(code: i32) -> Option<Self> {
        Some(match code {
            100 => Self::Unknown,
            101 => Self::Region,
            102 => Self::Face,
            103 => Self::Edge,
            104 => Self::Vertex,
            105 => Self::Point,
            106 => Self::Curve,
            107 => Self::Surface,
            108 => Self::Volume,
            109 => Self::Edgeuse,
            110 => Self::Nothing,
            _ => return None,
        })
    }
}
