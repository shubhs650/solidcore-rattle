// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion::geometry` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;

use super::super::FilletBody;
use super::curves::InsertionCurves;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{Failure, SM_ERR_NULL_POINTER};
use crate::geom::attribute::AttributeStore;
use crate::geom::attribute::ObjectKey;
use crate::geom::context::Context;
use crate::geom::object::ObjectRef;
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::point_class::ClassGeometry;
use crate::math::Point3;
use crate::surface::surface::Surface;
use crate::surface::volume::Volume;
use crate::topology::brep::p3::topology_ref;
use crate::topology::proto_topology::p1::{ProtoGeometry, ProtoTopology};
use crate::topology::{Brep, BrepId, FaceId};
use crate::{EntityRef, Result, SolidError};

/// One actual body in the insertion operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum InsertionBody {
    /// Original target.
    Target,
    /// Retained pseudo topology and curves.
    Pseudo,
    /// Constructed intermediate fillet body.
    Intermediate,
}

/// Actual retained edit stores and the already lent notification context.
pub struct InsertionNotifications<'a> {
    /// Actual topology notification records.
    pub records: &'a mut crate::topology::topology::NotifyRecords,
    /// Actual attributes, including executive E and active face markers.
    pub attributes: &'a mut AttributeStore,
    /// Actual context lease, supplied by `with_lent_context`.
    pub context: &'a mut Context,
}
