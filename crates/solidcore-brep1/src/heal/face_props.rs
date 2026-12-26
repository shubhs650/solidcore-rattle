// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::face_props` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::heal::face_props::*;

use crate::error::heal::HealFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::global_solver::SolverOperation;
use crate::geom::tol::{brep_size_zone_tol_3d, xsect_tol_3d_from_zones, zone_tol3d};
use crate::geom::vector3d::{Point3, Vec3};
use crate::intersect::curve_class::p1::{
    get_connected_touches, get_winding_count, CrvDirOnFaceType, CurveClassification, TouchData,
};
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::ClassObject;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::topology::edge as edge_mod;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::face::p2 as face_p2;
use crate::topology::face::p4 as face_p4;
use crate::topology::loopuse;
use crate::topology::vertex as vertex_mod;
use crate::topology::{
    Brep, EdgeId, EdgeuseId, FaceId, LoopId, LoopuseStart, VertexId, VertexuseId,
};

/// `SM_ERR_NOTYET_HEAL_FACE` (`SmMessages.h`): a face with a problem the healer does
/// not support yet.
pub(crate) use crate::error::SM_ERR_NOTYET_HEAL_FACE;

/// An object handle that can name a loop (what `SmLoopProps::SetProps` hands
/// `GetConnectedTouches` as `(SmTopology*) cpLoop`).
pub trait LoopObject: ClassObject {
    /// The handle of loop `l`.
    fn from_loop(l: LoopId) -> Self;

    /// The loop this handle names, if it is a loop (`SmFace::ClassifyLoops` casts a
    /// touch's `m_pConnectedTo` to `SmLoop*`); `None` (the default) for a handle type
    /// that names no loops.
    fn as_loop(&self) -> Option<LoopId> {
        None
    }

    /// The vertex this handle names, if it is a vertex (`GetVertexObject` of a vertex
    /// point classification); `None` (the default) for a handle type that names no
    /// vertices.
    fn as_vertex(&self) -> Option<VertexId> {
        None
    }

    /// The handle of face `f` (the face a curve classification classifies against),
    /// `None` (the default) when this handle type cannot name faces. Used by
    /// [`crate::query::face::p3::LoopObjectCurves`].
    fn from_face(_f: FaceId) -> Option<Self> {
        None
    }

    /// The handle of face `f`'s surface (a classification's surface 1), `None` (the
    /// default) when this handle type cannot name it.
    fn from_face_surface(_f: FaceId) -> Option<Self> {
        None
    }

    /// The handle of a curve a classification makes and classifies: its 3D curve
    /// (`uv` false) or its UV curve (`uv` true); `None` (the default) when this handle
    /// type cannot name them.
    fn from_classify_curve(_uv: bool) -> Option<Self> {
        None
    }

    /// The handle of B-rep entity `t` (a vertex, edge, vertex use or edge use the
    /// boundary intersections of a classification name), `None` (the default) when
    /// this handle type cannot name it. A handle type names every entity of a kind or
    /// none.
    fn from_topology(_t: EntityRef) -> Option<Self> {
        None
    }

    /// The B-rep entity this handle names (the inverse of [`Self::from_topology`]),
    /// `None` (the default) for any other handle.
    fn as_topology(&self) -> Option<EntityRef> {
        None
    }

    /// The handle of edge `e`'s curve, `None` (the default) when this handle type
    /// cannot name it.
    fn from_edge_curve(_e: EdgeId) -> Option<Self> {
        None
    }

    /// The edge whose curve this handle names (the inverse of
    /// [`Self::from_edge_curve`]).
    fn as_edge_curve(&self) -> Option<EdgeId> {
        None
    }

    /// The handle of the UV trim curve of edge use `eu`, `None` (the default) when
    /// this handle type cannot name it.
    fn from_trim_curve(_eu: EdgeuseId) -> Option<Self> {
        None
    }

    /// The edge use whose UV trim curve this handle names (the inverse of
    /// [`Self::from_trim_curve`]).
    fn as_trim_curve(&self) -> Option<EdgeuseId> {
        None
    }
}
