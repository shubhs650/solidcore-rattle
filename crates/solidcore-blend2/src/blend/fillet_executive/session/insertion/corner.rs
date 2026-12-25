// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::insertion::corner` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::geometry::{InsertionBody, SurfaceBinding};
use super::live::LiveCurveBinding;
use super::FaceMarker;
use crate::blend::fillet_executive::session::FilletObject;
use crate::blend::fillet_geom::p1::{FilletBrep, FilletCornerId};
use crate::error::{Result, SolidError};
use crate::surface::surface::Surface;
use crate::topology::{edge, Brep, EdgeId, FaceId};

pub const OP: &str = "blend::fillet_executive::session::insertion::corner";
