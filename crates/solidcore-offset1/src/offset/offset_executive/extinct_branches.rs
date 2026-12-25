// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::offset_executive::extinct_branches` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


pub mod cell;

use std::collections::BTreeSet;
use crate::curve::curve::CurveKind;
use crate::error::{Result, SolidError};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, EFF_ZERO_DEG};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::api_queries::brep_is_manifold_solid;
use crate::surface::plane::Plane;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p3::{delete_face_with_body_identity, DeleteFaceOptions};
use crate::topology::edge::{self, NotificationStores, NotifyState};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::face::{p1 as face1, p2 as face, p4 as face4};
use crate::topology::{loopuse, Brep, FaceId, LoopId};

pub const OP: &str = "offset::offset_executive::extinct_branches";

pub fn missing(what: &'static str) -> SolidError {
    SolidError::invalid_input(OP, what)
}

#[derive(Clone, Copy)]
pub struct Halfspace {
    pub origin: Point3,
    pub outward: Vec3,
}
