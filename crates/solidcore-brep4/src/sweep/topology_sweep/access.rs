// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::topology_sweep::access` has in this crate, besides all that the crates below have under this name.


use super::SweepEntity;
use crate::blend::hcr::{Hcr, HcrOptions};
use crate::boolean::topology_intersector::p1::Relations;
use crate::curve::curve::Curve;
use crate::error::sweep::SweepFailure;
use crate::error::EntityRef;
use crate::error::{Result, SolidError};
use crate::geom::attribute::TagData;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::Surface;
use crate::topology::edge::NotifyEnv;
use crate::topology::{Brep, BrepId, EdgeId, EdgeuseId, FaceId, RegionId, ShellId, VertexId};

/// A region and its owning B-rep.
pub type RegionRef = (BrepId, RegionId);
/// A shell and its owning B-rep.
pub type ShellRef = (BrepId, ShellId);
/// A face and its owning B-rep.
pub type FaceRef = (BrepId, FaceId);
/// An edge and its owning B-rep.
pub type EdgeRef = (BrepId, EdgeId);
/// A vertex and its owning B-rep.
pub type VertexRef = (BrepId, VertexId);
/// An edge use and its owning B-rep.
pub type EdgeuseRef = (BrepId, EdgeuseId);

/// Owned inputs to `SmBrep::MakeFaceWithCurves`.
#[derive(Debug)]
pub struct FaceInput {
    /// Target region.
    pub region: RegionRef,
    /// Edge count of each non-vertex loop.
    pub loop_counts: Vec<usize>,
    /// Trimming curves in loop order.
    pub curves: Vec<Curve>,
    /// Optional UV trimming curves.
    pub uv_curves: Option<Vec<Curve>>,
    /// Orientations in loop order.
    pub orientations: Vec<OrientType>,
    /// Locations of vertex loops.
    pub loop_points: Vec<Point3>,
    /// Surface being bounded.
    pub surface: Surface,
    /// Domain of that surface.
    pub domain: Extent2d,
    /// Face/surface orientation.
    pub orientation: OrientType,
}

/// Outputs of `MakeFaceWithCurves`, retaining each input curve's new owner.
#[derive(Debug)]
pub struct FaceBuild {
    /// Created face.
    pub face: FaceRef,
    /// Owner of each input curve, in input order; null curves have no owner.
    pub curve_edges: Vec<Option<EdgeRef>>,
}

/// Identifies a caller-owned `SmMerge` port instance for its scoped notifications.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SweepMergeId(pub u32);

/// Hidden-curve-removal scene. The access implementation retains the HCR session
/// until `delete_brep(brep)`, so silhouettes are queried after copying the scene.
#[derive(Debug)]
pub struct SweepScene {
    /// HCR scene B-rep, owned by this scoped session.
    pub brep: BrepId,
}

/// Correspondence from source to copied edges, filled by the merge notifier.
pub type BTreeEdgeMap = std::collections::BTreeMap<EdgeId, EdgeId>;
