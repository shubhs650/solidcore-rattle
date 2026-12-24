// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::assert_valid::wrapped` has in this crate, besides all that the crates below have under this name.


use super::{Reporter, UNDEF};
use crate::error::{Result, SolidError};
use crate::geom::assert_array::labels::{OFFSET_SURFACE_TYPE, SRF_IN_VOLUME_TYPE};
use crate::geom::assert_array::ObjectKey;
use crate::kernel::Kernel;
use crate::surface::offset_surface::BASE_OWNER;
use crate::surface::surface::p2::{check_geometry_nesting, NestedGeometry};
use crate::surface::surface::{Surface, SurfaceKind};

pub const OP: &str = "surface::surface::assert_valid::wrapped";

pub fn invalid(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// The key of the contained object in `slot` (see the module docs) of the object `key`.
pub const fn contained_key(key: ObjectKey, slot: u64) -> ObjectKey {
    ObjectKey(key.0.wrapping_mul(8).wrapping_add(slot))
}
