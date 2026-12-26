// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::loopuse` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::topology::loopuse::*;
pub(crate) use ::solidcore_geometry6::topology::loopuse::*;

use std::collections::BTreeSet;
use std::ops::Deref;

use crate::curve::curve::Curve;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_NONE};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::Surface;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p3 as face3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::{
    Brep, BrepEdit, EdgeId, EdgeuseId, EdgeuseOwner, FaceId, FaceuseId, LoopId, LoopuseId,
    LoopuseStart, ShellId, VertexId, VertexuseId, VertexuseOwner,
};

/// Topology access shared by mutable queries and queries over prepared UV trims.
/// Only the mutable view may create a missing trim, at the original lazy call site.
pub enum QueryTopology<'a> {
    /// The ordinary query path, which may attach missing UV trim curves lazily: written only
    /// through [`BrepEdit::edit`] (copy on write under [`Brep::with_rollback_on_write`]).
    Mutable(BrepEdit<'a>),
    /// A read-only query; missing trims are reported only when actually needed.
    Prepared(&'a Brep),
    /// A read-only solve that can ask its caller to create an actually visited trim.
    Requested(&'a Brep, &'a crate::query::brep::RayPreparation),
}

impl Deref for QueryTopology<'_> {
    type Target = Brep;

    fn deref(&self) -> &Self::Target {
        match self {
            Self::Mutable(b) => b,
            Self::Prepared(b) | Self::Requested(b, _) => b,
        }
    }
}
