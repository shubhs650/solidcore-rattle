// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology` has in this crate, besides all that the crates below have under this name.


pub mod brep;
pub mod brep_data;
pub mod database_io;
pub mod edge;
pub mod face;
#[cfg_attr(target_feature = "sse2", path = "topology/ids.rustc.rs")]
pub mod ids;
pub mod shell;

pub use ids::{
    ArenaId, BrepId, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, RegionId, ShellId,
    VertexId, VertexuseId,
};

use core::marker::PhantomData;
use std::sync::Arc;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::vector2d::Point2;
use crate::math::{Point3, BIG_DOUBLE};
