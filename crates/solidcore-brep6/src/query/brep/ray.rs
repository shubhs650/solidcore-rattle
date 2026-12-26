// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `query::brep::ray` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::query::brep::ray::*;
pub(crate) use ::solidcore_geometry6::query::brep::ray::*;
pub(crate) use ::solidcore_brep1::query::brep::ray::*;
pub(crate) use ::solidcore_brep2::query::brep::ray::*;

pub mod live;
pub use live::solve_mutable_brep_point;
pub use live::solve_mutable_brep_point_kept;
pub use live::solve_mutable_ray;
pub(crate) use live::KeptFaceCaches;
pub(crate) use live::{
    BrepFaceServices, CurveFaceObject, CurveFaceServices, FaceCaches, LiveBrepObjects, SideObject,
    SidedFaceServices,
};

use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet};

use crate::curve::curve::Curve;
use crate::error::query::QueryFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::query::face::p2::BrepCacheFace;
use crate::surface::surface::p1::{get_surface_cache_with_face, SurfaceSolveContext};
use crate::surface::surface::Surface;
use crate::surface::surface_cache::face_context::{
    FaceQueries, MappedCacheFace, PreparedFaceQueries,
};
use crate::surface::surface_cache::SurfaceCache;
use crate::topology::brep_cache::CacheObject;
use crate::topology::edgeuse::{p1 as eu1, p3 as eu3};
use crate::topology::loopuse::{entity_of_notify_key, notify_ref};
use crate::topology::{Brep, EdgeuseId, FaceId};
