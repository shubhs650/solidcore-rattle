// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_corner::topology::nx1_end::reach` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use std::collections::BTreeMap;
use crate::blend::fillet_geom::p1::{FilletBrep, FilletSolverId, FilletVertexType};
use crate::blend::fillet_geom::p4::rail_crossing_nearest;
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::surface::extend::{AxisRun, Continuity, ExtendRefusal};
use crate::surface::offset_surface::OffsetSurface;
use crate::surface::side::BoxSide;
use crate::surface::surface::Surface;
use crate::topology::{vertex, Brep, FaceId};

/// How a corner's topology continued its end face ([`Surface::extended_sides`]).
#[derive(Debug, Clone, Copy)]
pub struct EndExtension {
    /// The end face.
    pub face: FaceId,
    /// The sides of its surface continued.
    pub sides: &'static [BoxSide],
    /// The continuity asked.
    pub how: Continuity,
    /// The distance asked past each side.
    pub distance: f64,
}
