// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::topology_sweep::engine` has in this crate, besides all that the crates below have under this name.


use super::access::EdgeRef;
use super::access::EdgeuseRef;
use super::access::FaceBuild;
use super::access::FaceInput;
use super::access::FaceRef;
use super::access::RegionRef;
use super::access::VertexRef;
use super::geometry::SweepGeometry;
use super::SweepEntity as E;
use super::OP;
use crate::curve::curve::Curve;
use crate::error::sweep::{SweepFailure, SweptKind};
use crate::error::{ignore_status, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::attribute::{tag_ids, TagData};
use crate::geom::tol::ZONE_TOL_3D;
use crate::math::Point3;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::SurfaceKind;
use crate::topology::{
    edge, edgeuse::p1 as eu, face::p2 as face, loopuse, vertex, vertexuse, EdgeId, LoopuseStart,
};

/// Most repetitions one [`TopologySweep::do_sweep`] executes (not upstream).
pub const MAX_SWEEP_REPETITIONS: u64 = 4096;

/// [`SolidError::InvalidInput`] past [`MAX_SWEEP_REPETITIONS`], for `do_sweep` and for
/// callers whose own work before it grows with the count.
///
/// # Errors
///
/// `InvalidInput` for more than [`MAX_SWEEP_REPETITIONS`] repetitions.
pub fn check_sweep_repetitions(repetitions: u64) -> Result<()> {
    if repetitions > MAX_SWEEP_REPETITIONS {
        return Err(SolidError::invalid_input(
            OP,
            "sweep repetitions exceed 4096",
        ));
    }
    Ok(())
}

/// A topology link the sweep follows: upstream dereferences it unchecked, so its absence
/// is a reviewed defect with upstream's `SM_ERR_NULL_POINTER` (`why` says why the kernel
/// keeps the link).
pub fn linked<T>(value: Option<T>, why: &'static str) -> Result<T> {
    value.ok_or_else(|| SolidError::sweep_null_defect(OP, why))
}
/// An entity the caller's sweep targets name ([`SweepFailure::NullTarget`]).
pub fn target<T>(value: Option<T>) -> Result<T> {
    value.ok_or_else(|| SolidError::sweep(OP, SweepFailure::NullTarget))
}
/// Why an edge's vertex is linked: every edge of a B-rep the kernel keeps has its
/// vertices through its edge uses (its start vertex again when closed).
pub const EDGE_VERTEX: &str = "every edge of a B-rep the kernel keeps reaches its vertices through its edge uses (its start vertex again when closed)";
/// Why an edge use's links are present.
pub const EDGEUSE_LINK: &str =
    "every edge use of a B-rep the kernel keeps has its edge, vertex use and mate";
/// Why a vertex use's vertex is present.
pub const VERTEXUSE_VERTEX: &str = "every vertex use of a B-rep the kernel keeps belongs to a vertex";
/// Why a face's upward faceuse is present.
pub const FACE_FACEUSE: &str = "every face of a B-rep the kernel keeps has its upward faceuse";
/// Why a vertex loop's vertex use is present.
pub const VERTEX_LOOP_USE: &str = "a vertex loop of a B-rep the kernel keeps holds its one vertex use";
/// Why the new face has a vertex loop for each of the original face's.
pub const NEW_VERTEX_LOOPS: &str = "the new face was built with a vertex loop for each vertex loop of the original face, after its edge loops";
/// Why the silhouette edges' mates are present.
pub const SILHOUETTE: &str = "move_back_faces is called with a non-empty edge list, and copy_faces records a mate for every edge of the faces it copies, the silhouette edges among them";
pub fn v(v: VertexRef) -> E {
    E::Vertex(v.0, v.1)
}
pub fn e(e: EdgeRef) -> E {
    E::Edge(e.0, e.1)
}
pub fn f(f: FaceRef) -> E {
    E::Face(f.0, f.1)
}
/// [`SweepFailure::SweepImageOfOtherKind`]: a recorded same-dimension `image` that is not
/// of its original's `expected` kind. The maps are public and `set_same` does not check
/// kinds, so a caller can record one.
pub fn image_of_other_kind(image: E, expected: SweptKind) -> SolidError {
    let (image, found) = match image {
        E::Vertex(_, i) => (crate::error::EntityRef::Vertex(i), SweptKind::Vertex),
        E::Edge(_, i) => (crate::error::EntityRef::Edge(i), SweptKind::Edge),
        E::Face(_, i) => (crate::error::EntityRef::Face(i), SweptKind::Face),
        E::Region(_, i) => (crate::error::EntityRef::Region(i), SweptKind::Region),
    };
    SolidError::sweep(
        OP,
        SweepFailure::SweepImageOfOtherKind {
            image,
            expected,
            found,
        },
    )
}
pub fn mapped_vertex(value: Option<E>) -> Result<Option<VertexRef>> {
    match value {
        None => Ok(None),
        Some(E::Vertex(b, i)) => Ok(Some((b, i))),
        Some(other) => Err(image_of_other_kind(other, SweptKind::Vertex)),
    }
}
pub fn mapped_edge(value: Option<E>) -> Result<Option<EdgeRef>> {
    match value {
        None => Ok(None),
        Some(E::Edge(b, i)) => Ok(Some((b, i))),
        Some(other) => Err(image_of_other_kind(other, SweptKind::Edge)),
    }
}

pub fn add_unique<T: PartialEq>(list: &mut Vec<T>, item: T) {
    if !list.contains(&item) {
        list.push(item);
    }
}

/// `SweepEdgeHigh`'s outputs, initialised before topology construction.
#[derive(Debug, Clone, Default)]
pub struct SweptEdge {
    /// Created face.
    pub face: Option<FaceRef>,
    /// Upstream never assigns this output (it stays null).
    pub copied_edge: Option<EdgeRef>,
    /// Edge swept from the start vertex.
    pub start_edge: Option<EdgeRef>,
    /// Edge swept from the end vertex.
    pub end_edge: Option<EdgeRef>,
    /// Original edge at the final position.
    pub far_edge: Option<EdgeRef>,
    /// Start vertex at the final position.
    pub start_vertex: Option<VertexRef>,
    /// End vertex at the final position (upstream leaves null for a closed end edge).
    pub end_vertex: Option<VertexRef>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireSweep {
    Absent,
    Empty,
    Brep(crate::topology::BrepId),
}
