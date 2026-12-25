// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::model` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeMap;

use crate::blend::hcr::Hcr;
use crate::boolean::topology_intersector::p1::Relations;
use crate::curve::composite_curve::OffsetMapAttribute;
use crate::error::primitive::PrimitiveFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, AttributeStore, AttributeValue, Behavior, TagData};
use crate::geom::context::{MarkLock, MarkType};
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::sweep::topology_sweep::access::BTreeEdgeMap;
use crate::sweep::topology_sweep::access::EdgeRef;
use crate::sweep::topology_sweep::access::FaceRef;
use crate::sweep::topology_sweep::access::SweepMergeId;
use crate::sweep::topology_sweep::SweepEntity;
use crate::topology::brep::p10::TrimType;
use crate::topology::brep::p2::ArenaNotifyState;
use crate::topology::edge::NotifyEnv;
use crate::topology::loopuse::notify_ref;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{Brep, BrepId, FaceId};

pub mod attributes;

use attributes::{notify_entity, source_entity, source_ref};
