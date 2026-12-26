// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::merge::p4` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep3::boolean::merge::p4::*;
pub(crate) use ::solidcore_brep4::boolean::merge::p4::*;
pub(crate) use ::solidcore_brep5::boolean::merge::p4::*;

use crate::math::det;
use std::collections::{BTreeMap, BTreeSet, HashSet, VecDeque};

use super::p1::{self, MergeOptions};
use crate::boolean::wall_strips::strip_witness;
use crate::error::boolean::{BooleanFailure, BooleanStage};
use crate::error::{Failure, Result, SolidError};
use crate::geom::a_object::BooleanOperation;
use crate::geom::attribute::{
    ids, Attribute, AttributeStore, Behavior, MergeRegionData, ObjectKey,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::context::{MarkLock, MarkType};
use crate::geom::extent3d::Extent3d;
use crate::intersect::point_class::PointClassType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::BrepQuery;
use crate::query::face::p1 as qf1;
use crate::topology::brep::p1 as bp;
use crate::topology::brep::p9::OrientSheetNote;
use crate::topology::edgeuse::p1 as eu;
use crate::topology::edgeuse::p3::TemporaryMove;
use crate::topology::face::p2 as face;
use crate::topology::topology_traverser::{self as traverser, Entity, Marks};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, FaceuseId, RegionId, VertexId};
use crate::EntityRef;

pub mod arena_pair;
pub(crate) mod kernel_adapter {
    pub(crate) use ::solidcore_brep3::boolean::merge::p4::kernel_adapter::*;
    pub(crate) use ::solidcore_brep4::boolean::merge::p4::kernel_adapter::*;
    pub(crate) use ::solidcore_brep5::boolean::merge::p4::kernel_adapter::*;
}
pub(crate) use kernel_adapter::{adopt_namespace_owners, entity_of_notification_key, notification_key};
pub(crate) use notification_keys::ManifoldNotificationKeys;
