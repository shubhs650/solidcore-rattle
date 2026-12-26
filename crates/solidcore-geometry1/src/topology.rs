// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::*;
pub(crate) use ::solidcore_geom::topology::*;

pub mod brep;
pub mod face;
pub mod proto_topology;
pub mod stamped;
#[allow(clippy::module_inception)]
pub mod topology;

pub(crate) use ids::{
    ArenaId, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, RegionId, ShellId,
    VertexId, VertexuseId,
};

use core::marker::PhantomData;
use stamped::{Origin, Stamp, Stamped, WriteLog};
use std::sync::Arc;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{Attribute, AttributeHandle, AttributeStore, ObjectKey};
use crate::geom::context::IdentitySlot;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::tol::{USE_DEFAULT, ZONE_TOL_3D};
use crate::geom::vector2d::Point2;
use crate::math::{Point3, BIG_DOUBLE};
use crate::query::poly::PolyVertexId;
