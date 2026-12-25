// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::topology_sweep` has in this crate, besides all that the crates below have under this name.


pub mod access;
pub mod geometry;

use std::collections::BTreeMap;

use crate::error::sweep::{SweepFailure, SweepRecord};
use crate::error::{Result, SolidError};
use crate::topology::{BrepId, EdgeId, FaceId, RegionId, VertexId};

pub const OP: &str = "sweep::topology_sweep";

/// [`SweepFailure::MergeOfTwoSweptEntities`]: both entities a stitch would merge carry
/// `record`.
pub fn merge_of_two_swept(record: SweepRecord) -> SolidError {
    SolidError::sweep(OP, SweepFailure::MergeOfTwoSweptEntities { record })
}

use crate::geom::tol::ZONE_TOL_3D;

/// `SmSweepCheckType`: whether sweeping a curve gives a valid surface; the
/// discriminants are the upstream values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SweepCheckType {
    /// `SM_SC_OKAY`: sweeping the curve gives a valid swept surface.
    Okay = 0,
    /// `SM_SC_ROT_ON_CURVE`: rotating a curve about one of its interior points gives
    /// a cone apex or bow-tie surface.
    RotOnCurve = 1,
    /// `SM_SC_SWEEP_ALONG_LENGTH`: the curve is tangent to the sweep direction.
    SweepAlongLength = 2,
    /// `SM_SC_SELF_INTERSECT`: the swept surface intersects itself.
    SelfIntersect = 3,
    /// `SM_SC_UNKNOWN`: the check failed, validity unknown.
    Unknown = 4,
}

impl SweepCheckType {
    /// The upstream enum value.
    #[must_use]
    pub const fn code(self) -> i32 {
        self as i32
    }
}

/// The data of `SmSweepGeometryCreation`, the base of the sweep geometry creators.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepGeometryCreation {
    /// `m_bMakeAnalytics`: copy created surfaces as analytic surfaces where possible.
    pub make_analytics: bool,
    /// `m_dEps`: the tolerance of the base class.
    pub eps: f64,
}

impl Default for SweepGeometryCreation {
    /// `SmSweepGeometryCreation()`: `dEps = SM_ZONE_TOL_3D`.
    fn default() -> Self {
        Self::new(ZONE_TOL_3D)
    }
}

impl SweepGeometryCreation {
    /// `SmSweepGeometryCreation(dEps)`: analytics on.
    #[must_use]
    pub const fn new(eps: f64) -> Self {
        Self {
            make_analytics: true,
            eps,
        }
    }

    /// `SetMakeAnalytics`.
    pub fn set_make_analytics(&mut self, make_analytics: bool) {
        self.make_analytics = make_analytics;
    }
}

/// The kind and arena id of a mapped topology object.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SweepEntity {
    /// A vertex (dimension zero).
    Vertex(BrepId, VertexId),
    /// An edge (dimension one).
    Edge(BrepId, EdgeId),
    /// A face (dimension two).
    Face(BrepId, FaceId),
    /// A region (dimension three).
    Region(BrepId, RegionId),
}

/// One of the four upstream pointer maps, including possible null entries.
pub type SweepMap = BTreeMap<Option<SweepEntity>, Option<SweepEntity>>;

/// The stored (unsupported upstream) self-intersection-check flag.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SelfIntersectionCheck {
    /// Disabled (the upstream default).
    #[default]
    Disabled,
    /// Enabled; upstream asserts in debug builds, but stores it in release.
    Enabled,
}

/// Constructor options. Upstream's unused closed-sweep argument is omitted.
#[derive(Debug, Clone, Copy)]
pub struct TopologySweepOptions {
    /// Stitch the resulting topology.
    pub stitching: bool,
    /// Merge the resulting topology into the destination.
    pub merge: bool,
    /// Tag created faces and edges.
    pub tagging: bool,
    /// Primary tag id.
    pub tag_id: i64,
    /// Stored upstream flag.
    pub self_intersection: SelfIntersectionCheck,
}
impl Default for TopologySweepOptions {
    fn default() -> Self {
        Self {
            stitching: true,
            merge: false,
            tagging: false,
            tag_id: 0,
            self_intersection: SelfIntersectionCheck::Disabled,
        }
    }
}
