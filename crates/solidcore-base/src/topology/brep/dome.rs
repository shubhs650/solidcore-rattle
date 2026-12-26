// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::brep::dome` has in this crate, besides all that the crates below have under this name.


pub(crate) use crate::error::dome::{DomeRefusal, DomeShape};
use crate::error::EntityRef;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::nurbs::math::NOW;
use crate::topology::face::p2 as face_p2;
use crate::topology::FaceId;
use crate::{Result, SolidError};
