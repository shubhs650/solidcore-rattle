// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::foot_blend` has in this crate, besides all that the crates below have under this name.


pub mod bead_end;
pub use bead_end::BeadEnd;
use crate::blend::fillet_section::interval::Ivl;
use crate::error::blend::BlendFailure;
use crate::error::{Bound, Failure, Fit, FitMeasure, Result, Site, SolidError, TargetEdge};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::EFF_ZERO_RAD;
use crate::surface::procedural_blend::bead::BeadFace;
use crate::topology::edge;
use crate::topology::EdgeId;
use crate::topology::FaceId;
use crate::topology::LoopId;
