// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::object` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::object::*;

use std::collections::BTreeSet;

use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::attribute::ObjectKey;
use crate::geom::context::CallbackEvent;
use crate::geom::context::Context;
use crate::geom::context::ALL_MARKS;
use crate::geom::extent3d::Extent3d;
use crate::geom::tree::{NodeGeomType, Tree};
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::query;
use crate::query::edge as qe;
use crate::query::face::p1 as qf1;
use crate::topology::brep::p1 as bp1;
use crate::topology::edge;
use crate::topology::vertex;
use crate::topology::BrepId;
use crate::topology::EdgeId;
use crate::topology::FaceId;
use crate::topology::VertexId;

/// The axis-aligned box only.
pub const NORMAL_BOX: BoundingBoxRequest = BoundingBoxRequest {
    normal: true,
    pseudo: false,
    polar: false,
};
