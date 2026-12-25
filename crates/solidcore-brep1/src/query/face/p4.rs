// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::face::p4` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeSet;

use crate::error::query::QueryFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::heal::face_props::LoopObject;
use crate::intersect::curve_class::p1::{
    get_connected_touches, remove_non_crossings, CrvDirOnFaceType, CurveClassification, TouchData,
};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::face::p3 as qf3;
use crate::topology::face::p2 as face_p2;
use crate::topology::{loopuse, vertex, Brep, FaceId, LoopId, LoopuseStart, VertexId};

impl LoopObject for EntityRef {
    fn from_loop(l: LoopId) -> Self {
        Self::Loop(l)
    }

    fn as_loop(&self) -> Option<LoopId> {
        match self {
            Self::Loop(l) => Some(*l),
            _ => None,
        }
    }

    fn as_vertex(&self) -> Option<VertexId> {
        match self {
            Self::Vertex(v) => Some(*v),
            _ => None,
        }
    }

    fn from_face(f: FaceId) -> Option<Self> {
        Some(Self::Face(f))
    }
}
