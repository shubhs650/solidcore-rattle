// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `primitive::primitive_creation::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep4::primitive::primitive_creation::p1::*;
pub(crate) use ::solidcore_brep5::primitive::primitive_creation::p1::*;

pub mod boolean;
pub mod offset_profile;
pub mod primitives;

pub use offset_profile::offset_profile;
pub use primitives::analytic_rotational_sweep;
pub use primitives::create_circle;
pub use primitives::create_rectangle;
pub(crate) use primitives::Boolean2d;

use std::collections::BTreeMap;

use crate::curve::curve::p2::Curve;
use crate::curve::curve::p3::compute_crvs_normal;
use crate::error::{EntityRef, Result};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::crv_adv::p1::CurveEnd;
use crate::topology::RegionId;

/// Target region, tag and associations of `SmPrimitiveCreation`.
#[derive(Debug, Clone, Default)]
pub struct PrimitiveCreation {
    region: Option<RegionId>,
    tag_id: i64,
    /// Topology associations from the latest operation.
    pub maps: EntityMaps,
}

impl PrimitiveCreation {
    /// Constructor. `use_analytics` is unused upstream too.
    #[must_use]
    pub fn new(region: Option<RegionId>, tag_id: i64, _use_analytics: bool) -> Self {
        Self {
            region,
            tag_id,
            maps: EntityMaps::default(),
        }
    }

    /// The target region (`NULL` for the protected default constructor).
    #[must_use]
    pub const fn region(&self) -> Option<RegionId> {
        self.region
    }

    /// The caller's tag (`0` means no tagging).
    #[must_use]
    pub const fn tag_id(&self) -> i64 {
        self.tag_id
    }

    /// Change the target region (`Become`).
    pub fn become_region(&mut self, region: Option<RegionId>) {
        self.region = region;
    }

    /// Empty all four maps, retaining the region and tag.
    pub fn init_entity_maps(&mut self) {
        self.maps = EntityMaps::default();
    }

    /// Replace the sweep's maps with this primitive's maps (`CopyEntityMaps`).
    pub fn copy_entity_maps(&self, sweep: &mut EntityMaps) {
        sweep.clone_from(&self.maps);
    }
}
