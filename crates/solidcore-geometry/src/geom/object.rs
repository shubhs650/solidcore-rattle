// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::object` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::object::*;

use std::collections::BTreeSet;

use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::{with_mark_lock, CallbackEvent, Context, ALL_MARKS};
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
use crate::topology::topology_traverser as traverser;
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

/// The axis-aligned box only.
pub const NORMAL_BOX: BoundingBoxRequest = BoundingBoxRequest {
    normal: true,
    pseudo: false,
    polar: false,
};

/// The surface of face `f` (upstream dereferences a missing one).
pub fn face_surface(b: &Brep, f: FaceId) -> Result<()> {
    b.face(f)?
        .surface
        .as_ref()
        .map(|_| ())
        .ok_or_else(|| SolidError::invalid_input(OP_NEW, "face without surface"))
}

/// `SE(((SmEdge*)pE->GetCurve()->GetOwner())->CalculateBoundingBox(&sBBox))`: the
/// edge's loose box (initialised first, so a failure leaves the empty box); upstream
/// dereferences a missing curve.
pub fn edge_box(k: &Kernel, b: &Brep, e: EdgeId) -> Result<Extent3d> {
    b.edge(e)?
        .curve
        .as_ref()
        .ok_or_else(|| SolidError::invalid_input(OP_NEW, "edge without curve"))?;
    Ok(
        ignored(qe::calculate_bounding_box(k, b, e, NORMAL_BOX, false))?
            .and_then(|boxes| boxes.normal)
            .unwrap_or_default(),
    )
}
