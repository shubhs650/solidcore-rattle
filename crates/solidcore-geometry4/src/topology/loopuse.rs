// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::loopuse` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeSet;
use std::ops::Deref;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::{Extent2d, SS_NONE};
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol;
use crate::geom::vector2d::Point2;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edge::NotifyEnv;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p3 as face3;
use crate::topology::topology as topo;
use crate::topology::vertexuse as vu1;
use crate::topology::EdgeId;
use crate::topology::EdgeuseId;
use crate::topology::EdgeuseOwner;
use crate::topology::FaceId;
use crate::topology::FaceuseId;
use crate::topology::LoopId;
use crate::topology::LoopuseId;
use crate::topology::LoopuseStart;
use crate::topology::ShellId;
use crate::topology::VertexId;
use crate::topology::VertexuseId;
use crate::topology::VertexuseOwner;

pub const OP: &str = "topology::loopuse";

/// `pOptAttributeId`: whether an entity holds an attribute with the requested id
/// (upstream `FindAttribute(id) != NULL`).
pub type AttributeFilter<'a> = &'a dyn Fn(EntityRef) -> bool;

pub fn null(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP, reason)
}

// ---- CCW walks ------------------------------------------------------------------------

/// Where the CCW walks of a loop use start.
pub enum Walk {
    /// A vertex loop use: no walk.
    Vertex,
    /// An edge loop use (or an unbuilt one, whose `m_pEUorVU` is NULL): the walk from
    /// this start edge use (none: an empty walk).
    Edges(Option<EdgeuseId>),
}

pub fn keep(filter: Option<AttributeFilter<'_>>, e: EntityRef) -> bool {
    filter.is_none_or(|f| f(e))
}

/// The identity a topology entity is notified under by `face_notify_edit`: its type
/// code and arena index (the B-rep keeps no attributes for it to select). Public so a
/// caller that builds bodies itself (an importer) names their entities exactly as
/// solidcore's Euler operators and primitives do (#1766).
pub fn notify_ref(e: EntityRef) -> ObjectRef {
    let (type_code, kind, index) = match e {
        EntityRef::Brep(x) => (16011, 0u64, x.index()),
        EntityRef::Region(x) => (16012, 1, x.index()),
        EntityRef::Shell(x) => (16013, 2, x.index()),
        EntityRef::Faceuse(x) => (16022, 3, x.index()),
        EntityRef::Face(x) => (16002, 4, x.index()),
        EntityRef::Loopuse(x) => (16004, 5, x.index()),
        EntityRef::Loop(x) => (16003, 6, x.index()),
        EntityRef::Edgeuse(x) => (16005, 7, x.index()),
        EntityRef::Edge(x) => (16016, 8, x.index()),
        EntityRef::Vertexuse(x) => (16006, 9, x.index()),
        EntityRef::Vertex(x) => (16021, 10, x.index()),
    };
    ObjectRef {
        type_code,
        key: ObjectKey(1 + (kind << 32) + u64::from(index)),
    }
}

// ---- UV corners -----------------------------------------------------------------------

/// The result of [`uv_corner_boundaries`] (`GetUVCornerBoundaries`' return value and
/// out-params).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct UvCorners {
    /// `SM_SS_NONE` or an OR of `SM_SS_UMIN`, `SM_SS_VMIN`, `SM_SS_UMAX`, `SM_SS_VMAX`.
    pub boundaries: u32,
    /// `rOnEdges`: the edges with an end on a side, one entry per end.
    pub on_edges: Vec<Option<EdgeId>>,
    /// `rOnBndries`: the sides each of those ends is on.
    pub on_boundaries: Vec<u32>,
    /// `rOnParams`: the parameter of each of those ends (of the UV trim curve, or of
    /// the edge when the trim curve could not be built).
    pub on_params: Vec<f64>,
}

/// Ignores a status upstream ignores ([`SolidError::Unported`] still propagates).
pub fn ignored<T>(r: Result<T>) -> Result<Option<T>> {
    match r {
        Ok(v) => Ok(Some(v)),
        Err(e) if e.is_unported_or_cancelled() => Err(e),
        Err(_) => Ok(None),
    }
}

/// `sm_CalcQuadNum`: the quadrant of `test` in a 2D frame centred on `origin`
/// (`1 | 0` above, `2 | 3` below; the `y` axis belongs to the right half, the `x`
/// axis to the upper half).
#[must_use]
pub fn calc_quad_num(origin: Point3, test: Point3) -> u32 {
    if test.x >= origin.x {
        if test.y < origin.y {
            3
        } else {
            0
        }
    } else if test.y >= origin.y {
        1
    } else {
        2
    }
}
