// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face::p3` has in this crate, besides all that the crates below have under this name.


use crate::error::{ignore_status, ignored, EntityRef, Result, SolidError};
use crate::geom::check_memo;
use crate::geom::content::{ContentId, Digest};
use crate::geom::extent1d::{Extent1d, ExtentPointType};
use crate::geom::extent2d::{Extent2d, SS_UMAX, SS_UMIN, SS_VMAX, SS_VMIN};
use crate::geom::extent3d::Extent3d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, MAX_TREES};
use crate::geom::vector2d::{Point2, Vec2};
use crate::geom::vector3d::sqrt as sm_sqrt;
use crate::intersect::point_class::PointClassType;
use crate::math::{Point3, Vec3, EFF_ZERO, PI};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::knots::Side;
use crate::topology::edge;
use crate::topology::face::p2 as face2;
use crate::topology::topology as topo;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;
use crate::topology::LoopuseId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;
use std::collections::BTreeMap;

#[cfg(feature = "test-support")]
#[allow(clippy::unwrap_used)]
pub mod tests {

    use crate::error::EntityRef;
    use crate::geom::attribute::AttributeStore;
    use crate::geom::context::{Context, NotifyCallback};
    use crate::geom::object::{NotifyOperation, ObjectRef};
    use crate::math::det;
    use crate::topology::topology::NotifyRecords;
    use std::cell::Cell;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::sync::Arc;

    thread_local! {
        /// Walks over a face's edge uses for its notifications ([`super::notify`]).
        pub static EDGE_USE_WALKS: Cell<u64> = const { Cell::new(0) };
        /// Vertex uses a face's notifications pass the notice to ([`super::notify_loops`]).
        pub static VERTEX_USE_NOTICES: Cell<u64> = const { Cell::new(0) };
        /// 3D walks of a face loop run ([`super::loop_orientation_3d`]).
        pub static LOOP_WALKS: Cell<u64> = const { Cell::new(0) };
    }
}
