// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::vertex` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::topology::vertex::*;

use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::math::{Point3, Vec3, PI};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::poly::PolyVertexId;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::proto_topology::p1::owning_topology;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertexuse;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopId;
use crate::topology::LoopuseId;
use crate::topology::LoopuseStart;
use crate::topology::RegionId;
use crate::topology::ShellId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;
use crate::topology::VertexuseOwner;

const OP: &str = "topology::vertex";

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

/// Pushes `x` unless it is already in `v` (`SmTArray::AddUnique`).
pub fn add_unique<T: PartialEq>(v: &mut Vec<T>, x: T) {
    if !v.contains(&x) {
        v.push(x);
    }
}
