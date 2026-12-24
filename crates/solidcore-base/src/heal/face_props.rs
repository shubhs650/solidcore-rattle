// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::face_props` has in this crate, besides all that the crates below have under this name.


use crate::error::heal::HealFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::topology::edge as edge_mod;
use crate::topology::face::p2 as face_p2;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::LoopId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;

/// `SM_ERR_NOTYET_HEAL_FACE` (`SmMessages.h`): a face with a problem the healer does
/// not support yet.
pub use crate::error::SM_ERR_NOTYET_HEAL_FACE;
