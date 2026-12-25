// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::stitch::p1` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::{Curve, CurveKind};
use crate::error::heal::HealFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, Context, ALL_MARKS};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{self, TopologyToUpdate};
use crate::geom::tree::{NodeGeomType, Tree};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::topology::brep::p1 as bp1;
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as fp1;
use crate::topology::face::p2 as fp2;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{
    edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, VertexId,
};
use crate::{Result, SolidError};

/// The kernel's reused arena record map for `b` ([`Kernel::arena_notify_records`]) and
/// `b`'s progress tag to keep it under: the map kept for this B-rep value, or an empty
/// one when it was kept for another value (record keys are arena identities, which
/// repeat across B-reps).
pub fn take_arena_records(
    k: &mut Kernel,
    b: &mut Brep,
) -> (
    std::sync::Weak<()>,
    crate::topology::topology::NotifyRecords,
) {
    let tag = std::sync::Arc::downgrade(&b.progress_tag());
    let (bound, records) = std::mem::take(&mut k.arena_notify_records);
    if bound.ptr_eq(&tag) {
        (tag, records)
    } else {
        (tag, crate::topology::topology::NotifyRecords::new())
    }
}
