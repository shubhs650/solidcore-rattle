// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::mitres` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
pub mod edges;
pub mod sheets;
pub mod verify;
pub mod vertices;

use std::collections::{BTreeMap, BTreeSet};

use solidcore_kernel::curve::curve::{Curve, CurveKind};
use solidcore_kernel::curve::ellipse::{Ellipse, EllipseOptions};
use solidcore_kernel::curve::line::Line;
use solidcore_kernel::error::offset::OffsetFailure;
use solidcore_kernel::error::{
    ErrorKind, Failure, Result, SolidError, SM_ERR, SM_ERR_INVALID_INPUT,
};
use solidcore_kernel::geom::extent1d::Extent1d;
use solidcore_kernel::geom::extent2d::Extent2d;
use solidcore_kernel::geom::geom_utility::p2::ContinuityType;
use solidcore_kernel::geom::global_solver::{SolutionRequested, SolverOperation};
use solidcore_kernel::geom::vector2d::Point2;
use solidcore_kernel::geom::vector3d::{Point3, Vec3};
use solidcore_kernel::kernel::Kernel;
use solidcore_kernel::math::{EFF_ZERO_SQRT, PI};
use solidcore_kernel::nurbs::crv_adv::p1::CurveEnd;
use solidcore_kernel::nurbs::knots::Side;
use solidcore_kernel::offset::construction::sheets::SheetClass;
use solidcore_kernel::surface::surface::p2::{Surface, SurfaceKind};
use solidcore_kernel::surface::surface::p4::NoObject;
use solidcore_kernel::topology::brep::p1 as bp1;
use solidcore_kernel::topology::{
    edge, edgeuse::p1 as eu1, loopuse, vertex, Brep, EdgeId, EdgeuseId, FaceId, VertexId,
};

use self::edges::{
    build_step_wall_surface, classify_edge_pair, edgeuse_vertices, expected_edge_midpoint,
    expected_edge_point, is_lamina_edge, offset_edge_curve, orient_trimmed_curve,
    select_curve_for_endpoints, sharp_edge_tangent_line, sharp_mitre_curves,
    trim_curve_between_points, StepWallSurface,
};
use self::sheets::{build_offset_sheets, PreparedSheet, SheetPlan};
use self::vertices::solve_vertex_mitre;

pub use self::verify::{ClosednessDefect, ClosednessReport};

/// Dense index of a trimmed sheet inside [`RawOffsetSurface::sheets`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SheetId(pub usize);

/// Dense index of a mitre edge inside [`RawOffsetSurface::edges`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct MitreEdgeId(pub usize);

/// Dense index of a mitre vertex inside [`RawOffsetSurface::vertices`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct MitreVertexId(pub usize);

/// Which copy of an input face a sheet represents.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SheetSide {
    /// Primary side (all faces of a shell or solid offset, and the `max(d1, d2)` side of thicken).
    Forward,
    /// Opposite side (`min(d1, d2)` side of a two-sided thicken, oriented outward).
    Reversed,
}

/// How each face of the input B-rep is displaced for Stage S2 (§1.1, §1.5).
#[derive(Debug, Clone)]
pub enum OffsetSpec {
    /// Shell a solid by `thickness` (negative inward, positive outward); `open_faces`
    /// stay at displacement `0`.
    Shell {
        /// Signed displacement of non-open faces along their outward normals.
        thickness: f64,
        /// Input faces kept at displacement `0` (opened by the shell).
        open_faces: BTreeSet<FaceId>,
    },
    /// Thicken a sheet body between signed displacements `d1` and `d2` along its face
    /// normals (`d1 < d2` or `d2 < d1`), closing all lamina boundaries with unified step walls.
    Thicken {
        /// First signed displacement along the sheet's face normals.
        d1: f64,
        /// Second signed displacement along the sheet's face normals.
        d2: f64,
    },
    /// Offset every face of a solid by the same signed `distance`.
    SolidOffset {
        /// Signed displacement along every face's outward normal.
        distance: f64,
    },
    /// General per-face signed displacement (unlisted faces stay at `0`).
    PerFace {
        /// Signed displacement per input face along its outward normal.
        displacements: BTreeMap<FaceId, f64>,
    },
}

/// Pure options controlling Stage S2 sheet preparation and mitre tolerances.
#[derive(Debug, Clone, Copy)]
pub struct MitreOptions {
    /// Angular threshold (radians) below which two faces meeting at an edge are classified
    /// as tangent.
    pub tangency_tol_rad: f64,
    /// SSI tracer step-angle limit (radians) passed to surface-surface intersection.
    /// This controls marching step curvature during tracing, not a tangency or mitre tolerance.
    pub ssi_angle_tol_rad: f64,
}

impl Default for MitreOptions {
    fn default() -> Self {
        Self {
            tangency_tol_rad: 1e-3,
            ssi_angle_tol_rad: 20.0 * PI / 180.0,
        }
    }
}

/// Role of a [`TrimmedSheet`] inside [`RawOffsetSurface`].
#[derive(Debug, Clone, PartialEq)]
pub enum SheetRole {
    /// Exact analytic or S1-certified offset of an input face.
    OffsetFace {
        /// Original face in the input B-rep.
        source: FaceId,
        /// Signed displacement applied along the face's outward normal.
        displacement: f64,
        /// S1 regularity class (`Regular` or `Inverted` swallowtail; `Spine` faces are dropped).
        class: SheetClass,
        /// Which side copy this sheet represents (`Forward` or `Reversed`).
        side: SheetSide,
    },
    /// Unified step wall bridging two displacements across a tangent edge (open-face step
    /// D1/D2) or a free lamina edge (thicken side wall).
    StepWall {
        /// Input edge whose offset rails bound this step wall.
        edge: EdgeId,
        /// Displacement of the `from` rail.
        from_displacement: f64,
        /// Displacement of the `to` rail.
        to_displacement: f64,
    },
    /// Step closing a thicken's lamina corner where the two faces' free-edge rails meet their
    /// shared mitre at two points (#32027): bounded by the two walls' end rulings and the
    /// free mitre segment of the face reaching further (on each side that splits).
    CornerStep {
        /// Input vertex where the free edges meet the sharp edge.
        vertex: VertexId,
    },
    /// Spherical cap closing an outward-offset cone or sphere apex.
    ApexCap {
        /// Input apex vertex.
        vertex: VertexId,
        /// Radius of the cap sphere (`|d|`).
        radius: f64,
    },
}

/// Traversal sense of a [`MitreEdge`] inside a [`MitreLoop`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeDirection {
    /// Traversed from `MitreEdge::start` to `MitreEdge::end`.
    Forward,
    /// Traversed from `MitreEdge::end` to `MitreEdge::start`.
    Reversed,
}

impl EdgeDirection {
    /// Opposite traversal direction.
    #[must_use]
    pub const fn flip(self) -> Self {
        match self {
            Self::Forward => Self::Reversed,
            Self::Reversed => Self::Forward,
        }
    }
}

/// An oriented reference to a [`MitreEdge`] in a sheet boundary loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OrientedEdge {
    /// Referenced mitre edge.
    pub edge: MitreEdgeId,
    /// Traversal direction around the sheet loop.
    pub direction: EdgeDirection,
}

/// A closed loop of oriented mitre edges bounding a [`TrimmedSheet`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MitreLoop {
    /// Ordered oriented edges forming a closed cycle (`curr.end == next.start`).
    pub edges: Vec<OrientedEdge>,
    /// True for the outer boundary loop, false for inner hole loops.
    pub is_outer: bool,
}

/// One oriented trimmed sheet of the closed raw offset surface `Σ`.
#[derive(Debug, Clone)]
pub struct TrimmedSheet {
    /// Dense id of this sheet.
    pub id: SheetId,
    /// Provenance and role of this sheet.
    pub role: SheetRole,
    /// Surface geometry (exact analytic, certified B-spline offset, or ruled step wall).
    pub surface: Surface,
    /// Natural UV domain of `surface`.
    pub uv_domain: Extent2d,
    /// Geometric surface tolerance `τ_f` (`0.0` for exact analytics, certified bound for B-splines).
    pub tolerance: f64,
    /// Whether the sheet's outward normal in `Σ` is opposite to `surface`'s natural normal.
    pub outward_reversed: bool,
    /// Trimming boundary loops of this sheet in `Σ`.
    pub loops: Vec<MitreLoop>,
}

/// Classification of a [`MitreEdge`] in `Σ`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MitreKind {
    /// Sharp edge solved by surface-surface intersection of the two incident offset sheets.
    Sharp,
    /// Tangent edge with equal displacement: exact offset image `e + d n` on both sheets.
    TangentSame,
    /// Edge belonging to a unified step wall (rail or corner ruling).
    StepWall,
    /// Sharp SSI edge directly mating two surviving neighbours across a collapsed `Spine` face.
    AcrossSpine,
    /// Connecting edge minted by a `k >= 4` local vertex mitre graph split.
    VertexGraph,
    /// Periodic surface seam edge (both sides belong to the same sheet).
    Seam,
    /// Boundary edge of an outward cone/sphere apex cap.
    ApexCap,
    /// Free mitre segment of a split thicken lamina corner, between the face reaching further
    /// and the corner step (#32027).
    CornerStep,
}

/// One trimmed 3D curve edge of the closed raw offset surface `Σ`.
#[derive(Debug, Clone)]
pub struct MitreEdge {
    /// Dense id of this edge.
    pub id: MitreEdgeId,
    /// Geometric classification of this edge.
    pub kind: MitreKind,
    /// 3D curve geometry of the edge (oriented from `start` to `end`).
    pub curve_3d: Curve,
    /// Parameter interval of `curve_3d` matching `[start, end]`.
    pub interval: Extent1d,
    /// Start vertex (`curve_3d(interval.min())`).
    pub start: MitreVertexId,
    /// End vertex (`curve_3d(interval.max())`).
    pub end: MitreVertexId,
    /// Geometric tolerance `τ_e` carried by this edge.
    pub tolerance: f64,
}

impl MitreEdge {
    /// The edge's `(from, to)` vertices as `direction` takes it.
    #[must_use]
    pub const fn ends(&self, direction: EdgeDirection) -> (MitreVertexId, MitreVertexId) {
        match direction {
            EdgeDirection::Forward => (self.start, self.end),
            EdgeDirection::Reversed => (self.end, self.start),
        }
    }
}

/// Provenance of a [`MitreVertex`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VertexProvenance {
    /// Offset image of an input vertex (possibly one vertex of a `k >= 4` split graph).
    InputVertex(VertexId),
    /// Corner created at the end of a step-wall ruling.
    StepCorner(VertexId),
    /// Synthetic seam vertex on a closed curve without an input vertex.
    ClosedCurveSeam,
}

/// One vertex of the raw offset surface `Σ`.
#[derive(Debug, Clone)]
pub struct MitreVertex {
    /// Dense id of this vertex.
    pub id: MitreVertexId,
    /// 3D coordinates of this vertex.
    pub point: Point3,
    /// Geometric tolerance `τ_v` carried by this vertex.
    pub tolerance: f64,
    /// Origin of this vertex.
    pub provenance: VertexProvenance,
}

/// Stage S2 output: the closed, oriented (possibly self-intersecting) raw offset surface `Σ`
/// ready for Stage S3 (arrangement).
#[derive(Debug, Clone)]
pub struct RawOffsetSurface {
    /// Tolerance inherited from the input B-rep (invariants §8.6).
    pub tolerance: f64,
    /// Oriented trimmed sheets forming `Σ` (offset faces, step walls, and apex caps).
    pub sheets: Vec<TrimmedSheet>,
    /// Trimmed mitre edges forming the 1-skeleton of `Σ`.
    pub edges: Vec<MitreEdge>,
    /// Vertices forming the 0-skeleton of `Σ`.
    pub vertices: Vec<MitreVertex>,
    /// Input `(face, side)` pairs classified as [`SheetClass::Spine`] (`|r + d| < tol`) and
    /// omitted from `Σ`.
    pub dropped_spines: Vec<(FaceId, SheetSide)>,
    /// Lamina corners (tangency-labs/solidcraft#32027) the convention (α) could not solve,
    /// solved by the vertex graph instead (the construction's path before the convention), each
    /// with its cause. Empty where every lamina corner was solved by the convention.
    pub vertex_graph_corners: Vec<VertexGraphCorner>,
    /// A thicken's unmoved sheets whose extension failed, so they keep their face's own domain
    /// (an aid to the proof only, tangency-labs/solidcraft#32027): each with the failure's
    /// kind and the operation it came from, for a gap on such a sheet to name as its cause.
    pub unextended: Vec<(FaceId, SheetSide, ErrorKind, &'static str)>,
}

/// A lamina corner solved by the vertex graph because the convention (α) could not solve it
/// (tangency-labs/solidcraft#32027).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VertexGraphCorner {
    /// The input vertex at the corner.
    pub vertex: VertexId,
    /// Why the convention did not solve it: a rail that misses the other face's offset
    /// ([`OffsetFailure::FacesApart`]), crossings no one mitre branch holds or that cannot be
    /// ordered ([`OffsetFailure::NotCertified`]), or the corner's parts missing
    /// ([`OffsetFailure::Defect`]).
    pub cause: OffsetFailure,
}

impl RawOffsetSurface {
    /// Verifies that `Σ` is closed (`∂Σ = 0`: every mitre edge used once forward and once
    /// reversed, every loop chained end-to-end, no dangling references) and geometrically
    /// certified (edge endpoints within `τ_e + τ_v` and every edge proved on both incident
    /// sheets within `τ_e + τ_f` via [`crate::offset::curve_on_surfaces`]).
    ///
    /// # Errors
    ///
    /// Propagates kernel cancellation or curve/surface evaluation errors.
    pub fn verify_closed(&self, k: &Kernel) -> Result<ClosednessReport> {
        verify::verify_closed(k, self)
    }
}
