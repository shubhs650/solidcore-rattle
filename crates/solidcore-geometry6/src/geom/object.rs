// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::object` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::object::*;
pub(crate) use ::solidcore_geometry4::geom::object::*;

use std::collections::BTreeSet;

use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::CallbackEvent;
use crate::geom::context::Context;
use crate::geom::context::ALL_MARKS;
use crate::geom::extent3d::Extent3d;
use crate::geom::tree::{NodeGeomType, Tree};
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::query;
use crate::query::edge as qe;
use crate::query::face::p1 as qf1;
use crate::query::face::p2::face_vertices;
use crate::topology::brep::p1 as bp1;
use crate::topology::{edge, vertex, Brep, BrepId, EdgeId, FaceId, VertexId};

/// The B-reps behind a shape's `(BrepId, id)` keys (upstream's members are pointers
/// into their B-reps).
pub trait BrepStore {
    /// The B-rep `id` names, if any.
    fn brep(&self, id: BrepId) -> Option<&Brep>;
}

impl BrepStore for NoBreps {
    fn brep(&self, _id: BrepId) -> Option<&Brep> {
        None
    }
}

/// One B-rep under its id.
impl BrepStore for (BrepId, &Brep) {
    fn brep(&self, id: BrepId) -> Option<&Brep> {
        (id == self.0).then_some(self.1)
    }
}

/// The surface of face `f` (upstream dereferences a missing one).
pub fn face_surface(b: &Brep, f: FaceId) -> Result<()> {
    b.face(f)?
        .surface
        .as_ref()
        .map(|_| ())
        .ok_or_else(|| SolidError::invalid_input(OP_NEW, "face without surface"))
}
