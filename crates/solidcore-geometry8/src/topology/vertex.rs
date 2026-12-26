// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::vertex` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::topology::vertex::*;
pub(crate) use ::solidcore_geometry4::topology::vertex::*;
pub(crate) use ::solidcore_geometry6::topology::vertex::*;
use crate::methods::*;


use crate::curve::curve::{Curve, CurveEvaluate, CurveKind};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::Context;
use crate::geom::extent1d::Extent1d;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::heal::gap::{VertexEdgeGap, VertexFaceGap};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, PI};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::poly::PolyVertexId;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::proto_topology::p1::owning_topology;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology::{self as topo};
use crate::topology::vertexuse;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, LoopId, LoopuseId, LoopuseStart, RegionId, ShellId,
    VertexId, VertexuseId, VertexuseOwner,
};

/// The unique smooth closed material trim whose chart endpoint this vertex marks.
pub(crate) fn regular_periodic_trim_edge(
    k: &Kernel,
    b: &Brep,
    v: VertexId,
) -> Result<Option<EdgeId>> {
    let mut has_seam = false;
    let mut material = None;
    for edge in edges(b, v, None)? {
        if is_seam_edge(b, edge)? {
            has_seam = true;
        } else if material.replace(edge).is_some() {
            return Ok(None);
        }
    }
    let Some(edge) = material else {
        return Ok(None);
    };
    if !has_seam || !crate::topology::edge::is_closed(b, edge)? {
        return Ok(None);
    }
    let Some(curve) = crate::topology::edge::curve(b, edge)? else {
        return Ok(None);
    };
    Ok(
        (curve.dim() == 3 && curve.is_periodic(k, &crate::topology::edge::interval(b, edge)?)?)
            .then_some(edge),
    )
}
