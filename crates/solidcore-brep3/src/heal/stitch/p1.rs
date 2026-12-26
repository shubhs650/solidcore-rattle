// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::stitch::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::heal::stitch::p1::*;

use crate::curve::curve::{Curve, CurveKind};
use crate::error::heal::HealFailure;
use crate::error::{ignore_status, ignored, EntityRef, Failure, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{AttributeStore, ObjectKey};
use crate::geom::context::{with_mark_lock, Context, ALL_MARKS};
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::object::{NotifyOperation, ObjectRef};
use crate::geom::tol::{self, TopologyToUpdate};
use crate::geom::tree::{NodeGeomType, Tree};
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::query::brep::{self as qbrep, BoundingBoxOptions};
use crate::topology::brep::p1 as bp1;
use crate::topology::brep::p6::InfiniteHalf;
use crate::topology::brep_cache::{arena_identity, CacheObject};
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::edgeuse::p3::{self as eu3, BinormalOptions};
use crate::topology::face::p1 as fp1;
use crate::topology::face::p2 as fp2;
#[cfg(feature = "test-support")]
use crate::topology::topology::Topology;
use crate::topology::topology_traverser::{Entity, Marks};
use crate::topology::{
    edge, vertex, vertexuse, Brep, EdgeId, EdgeuseId, FaceId, FaceuseId, RegionId, VertexId,
};
use crate::{Result, SolidError};

pub const OP: &str = "heal::stitch::p1";

/// Actual notification services borrowed by a contextual stitch operation.
/// Implementations retain the caller's topology records, attributes and identities.
#[allow(clippy::too_many_arguments)]
pub trait StitchEditContext {
    /// Moves vertex `v` to `point`.
    fn set_point(&mut self, k: &mut Kernel, b: &mut Brep, v: VertexId, point: Point3)
        -> Result<()>;
    /// Glues vertex `delete` onto `keep`, along `wire` where one is given.
    fn glue_vertices(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        keep: VertexId,
        delete: VertexId,
        wire: Option<&[EdgeId]>,
    ) -> Result<()>;
    /// Removes `faces` from the body.
    fn remove_faces(&mut self, k: &mut Kernel, b: &mut Brep, faces: &[FaceId]) -> Result<()>;
    /// Glues edge `delete` onto `keep` in `orientation`, the two within `dist`.
    fn glue_edges(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        keep: EdgeId,
        orientation: OrientType,
        dist: f64,
        nest: bool,
        delete: EdgeId,
        inside: Option<&[FaceuseId]>,
    ) -> Result<()>;
    /// Squeezes edge `e` to its vertex `keep`.
    fn squeeze_edge(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        e: Option<EdgeId>,
        keep: VertexId,
    ) -> Result<()>;
    /// Splits edge `e` at parameter `t`: the two edges and the vertex between them.
    fn split_edge(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        e: EdgeId,
        t: f64,
    ) -> Result<(Option<EdgeId>, Option<EdgeId>, Option<VertexId>)>;
    /// Tells the body an edit begins.
    fn brep_pre_edit(&mut self, k: &mut Kernel, b: &mut Brep) -> Result<()>;
    /// Deletes face `f`, with its edges and vertices when `delete_ev`.
    fn delete_face(
        &mut self,
        k: &mut Kernel,
        b: &mut Brep,
        f: FaceId,
        delete_ev: bool,
        nest: bool,
        out: Option<&mut Vec<EntityRef>>,
        region: Option<RegionId>,
    ) -> Result<()>;
    /// Notifies `operation` on face `f` with its data.
    fn face_notify(
        &mut self,
        b: &mut Brep,
        f: FaceId,
        operation: NotifyOperation,
        data1: Option<EntityRef>,
        data3: Option<EntityRef>,
    ) -> Result<()>;
}
