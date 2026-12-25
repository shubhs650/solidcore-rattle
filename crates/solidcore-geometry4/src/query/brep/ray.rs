// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::brep::ray` has in this crate, besides all that the crates below have under this name.



use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet};
use crate::error::query::QueryFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::math::Point2;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::loopuse::notify_ref;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;

pub const OP: &str = "query::brep::ray";

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
/// What a ray query asks to have prepared before it can go on.
pub enum PreparationRequest {
    /// The UV trim of an edge use.
    UvTrim(EdgeuseId),
    /// The surface cache of a face.
    SurfaceCache(FaceId),
}
