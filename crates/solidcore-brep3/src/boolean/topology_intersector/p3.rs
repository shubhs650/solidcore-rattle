// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `boolean::topology_intersector::p3` has in this crate, besides all that the crates below have under this name.


use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::boolean::{BooleanFailure, BooleanStage, ClassificationStep};
use crate::error::{Failure, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::SolutionObject;
use crate::geom::tol::{xsect_tol_3d_from_zones, zone_tol3d};
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p4::ClassificationInit;
use crate::intersect::point_class::{
    ClassObject, ClassObjectKind, PointClassType, PointClassification,
};
use crate::intersect::surface_drop_lib::boundary_moves::refused_projection;
use crate::kernel::Kernel;
use crate::math::{max2, BIG_DOUBLE};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::surface::SurfaceKind;

use super::p1::add_unique;
use super::p1::contains;
use super::p1::dangling;
use super::p1::ignore_soft;
use super::p1::split_soft;
use super::p2::SqueezeVertices;

/// Whether a pair is backed by caller metadata or the actual two local records.
#[derive(Clone, Copy)]
pub enum PairLink {
    Metadata,
    LocalLinked,
}

pub struct ClassificationPair<'a, O> {
    pub first: &'a mut CurveClassification<O>,
    pub second: &'a mut CurveClassification<O>,
    pub link: PairLink,
}

pub const OP_CLASSES: &str = "boolean::topology_intersector::p3::merge_curve_classes";
pub const OP_ON_SURFACES: &str = "boolean::topology_intersector::p3::merge_curve_on_surfaces";
pub const OP_COINCIDENT: &str = "boolean::topology_intersector::p3::merge_coincident_surfaces";

/// Most passes over the two faces' edges [`TopologyIntersector::merge_coincident_surfaces`]
/// makes while its merges keep changing the topology; a bound of the port.
pub const MAX_COINCIDENT_SURFACE_PASSES: usize = 1 << 16;

// ---- small helpers ----------------------------------------------------------------------------

/// A status upstream tests with `!= SM_SUCCESS`: `Ok(true)` for success, `Ok(false)`
/// for a failure, except [`SolidError::Unported`] and [`SolidError::InvalidInput`],
/// which propagate.
pub fn succeeded(r: Result<()>) -> Result<bool> {
    Ok(ignore_soft(r)?.is_some())
}

/// `if (call != SM_SUCCESS) { return SM_ERR; }`: the failed `step` names the cause and
/// keeps the step's error under it.
#[track_caller]
pub fn or_sm_err(r: Result<()>, op: &'static str, step: ClassificationStep) -> Result<()> {
    split_soft(r)?.map_err(|cause| {
        Failure::new(op, BooleanFailure::ClassificationStepFailed { step })
            .caused_by(cause)
            .into_error()
    })
}

/// `(SmEdge*)` / `(SmVertex*)` of a classification object: the object when it is of
/// `kind` (upstream uses whatever is there; another kind or none is undefined).
pub fn object_of<O: ClassObject + 'static>(pc: &PointClassification<O>, kind: ClassObjectKind) -> Result<O> {
    pc.object()
        .filter(|o| o.class_kind() == kind)
        .ok_or(dangling(
            "classification object is not of the expected kind",
        ))
}

/// The full `SmCurveClassification(cpCurve, crInterval, cpUVCurve, sSrcZoneTol3d)`
/// constructor with its other arguments at their defaults.
pub fn new_classification<O: ClassObject + 'static>(
    k: &Kernel,
    curve: O,
    interval: Extent1d,
    uv_curve: Option<O>,
    src_zone_tol_3d: f64,
) -> Result<CurveClassification<O>> {
    CurveClassification::with_curve(
        k,
        &ClassificationInit {
            curve: Some(curve),
            interval,
            uv_curve,
            src_zone_tol_3d,
            opt_data_size: 0,
            is_curve_owned: false,
            is_curve_current: true,
            surface1: None,
            surface2: None,
            uv_curve2: None,
            ti: None,
        },
    )
}

/// A failed projection gives no drop distance. Only discard its edge
/// when the entire curve is provably beyond the usual distance limit.
/// A single far point could hide a part of the edge on the face.
pub fn beyond_drop_limit(
    k: &Kernel,
    curve: &Curve,
    surface: &crate::surface::surface::Surface,
    domain: &crate::geom::extent2d::Extent2d,
    limit: f64,
) -> Result<bool> {
    use crate::geom::certified::next_up;
    use crate::surface::distance_bound::surface_solve_distance_lower_bound;
    let range = curve.natural_interval();
    let mut todo = vec![(range.min(), range.max())];
    for _ in 0..crate::curve::proximity::MAX_PIECES {
        let Some((a, b)) = todo.pop() else {
            return Ok(true);
        };
        k.check_cancelled(OP_COINCIDENT)?;
        let Some((centre, radius)) = curve.piece_ball(a, b)? else {
            return Ok(false);
        };
        let reach = next_up(limit + radius);
        if !reach.is_finite() {
            return Ok(false);
        }
        let Some(distance) = surface_solve_distance_lower_bound(k, surface, domain, centre, reach)?
        else {
            return Ok(false);
        };
        if distance >= reach {
            continue;
        }
        let mid = Extent1d::from_min_max(a, b).mid();
        if radius <= limit || !(a < mid && mid < b) {
            return Ok(false);
        }
        todo.extend([(mid, b), (a, mid)]);
    }
    Ok(todo.is_empty())
}

// ---- outputs and inputs ------------------------------------------------------------------------

/// What [`TopologyIntersector::merge_curve_classes`] returns.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CurveClassesMerge<O> {
    /// `rbTopologyWasDeleted`: edges or vertices were deleted (by squeezing or by the
    /// edge repair).
    pub topology_was_deleted: bool,
    /// `*paDeletedEdges`: `None` when upstream leaves the list untouched (an early
    /// return).
    pub deleted_edges: Option<Vec<O>>,
    /// `*paDeletedVertices`: `None` when upstream leaves the list untouched.
    pub deleted_vertices: Option<Vec<O>>,
}

impl<O> CurveClassesMerge<O> {
    /// The outputs as set on entry (`rbTopologyWasDeleted = FALSE`, lists untouched).
    pub const fn untouched() -> Self {
        Self {
            topology_was_deleted: false,
            deleted_edges: None,
            deleted_vertices: None,
        }
    }
}

/// The in-params of [`TopologyIntersector::merge_curve_on_surfaces`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveOnSurfaces<O> {
    /// `pSurface`: the 1st surface of the surface/surface intersection (may be `None`
    /// when `brep_edge` is given).
    pub surface: Option<O>,
    /// `pOtherSurface`: the 2nd surface (may be `None` when `other_edge` is given).
    pub other_surface: Option<O>,
    /// `dCurveTolerance`: the shortest non-degenerate curve; a shorter one is treated
    /// as a point.
    pub curve_tolerance: f64,
    /// `p3DCurve`: the 3D intersection curve.
    pub curve: O,
    /// `pUVCurve1`: its optional UV curve on the 1st surface.
    pub uv_curve1: Option<O>,
    /// `pUVCurve2`: its optional UV curve on the 2nd surface.
    pub uv_curve2: Option<O>,
    /// `pBrepEdge`: an existing edge of the B-rep corresponding to the curve.
    pub brep_edge: Option<O>,
    /// `pOtherEdge`: an existing edge of the other B-rep corresponding to the curve.
    pub other_edge: Option<O>,
    /// The intersector's own handle (`this`, passed to `SetIntersectData`).
    pub ti: Option<O>,
    /// Handles naming the two local curve classifications (`&sCrvClass2`,
    /// `&sCrvClass1` passed to `SetFilletData`); read only with `doing_fillets`.
    pub classifications: Option<(O, O)>,
}

/// What [`TopologyIntersector::merge_curve_on_surfaces`] returns.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CurveOnSurfacesMerge<O> {
    /// `rbDeletedTopology`: multiply mated vertices or edges were squeezed by the last
    /// `MergeCurveClasses`.
    pub deleted_topology: bool,
    /// `*paDeletedEdges`: `None` when no `MergeCurveClasses` wrote it.
    pub deleted_edges: Option<Vec<O>>,
    /// `*paDeletedVertices`: `None` when no `MergeCurveClasses` wrote it.
    pub deleted_vertices: Option<Vec<O>>,
    /// The handles of the temporary curves stored for the call (upstream deletes them).
    pub deleted_curves: Vec<O>,
}

/// Status and initialized/partial outputs of an actual linked merge attempt.
#[derive(Debug)]
pub struct CurveOnSurfacesAttempt<O> {
    /// Outputs written before the returned status, including cleanup curve handles.
    pub output: CurveOnSurfacesMerge<O>,
    /// The original status; output ownership is retained on error.
    pub status: Result<()>,
}

impl<O> CurveOnSurfacesMerge<O> {
    pub fn untouched() -> Self {
        Self {
            deleted_topology: false,
            deleted_edges: None,
            deleted_vertices: None,
            deleted_curves: Vec::new(),
        }
    }

    /// Takes the outputs of one `MergeCurveClasses` call: its flag replaces the last,
    /// its lists replace the last only when it wrote them.
    pub fn take(&mut self, m: CurveClassesMerge<O>) {
        self.deleted_topology = m.topology_was_deleted;
        if m.deleted_edges.is_some() {
            self.deleted_edges = m.deleted_edges;
        }
        if m.deleted_vertices.is_some() {
            self.deleted_vertices = m.deleted_vertices;
        }
    }
}

/// What [`TopologyIntersector::merge_coincident_surfaces`] returns.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CoincidentSurfacesMerge<O> {
    /// `rFaces`: the B-rep surface's faces coincident with other-surface faces.
    pub faces: Vec<O>,
    /// `rOFaces`: the other surface's faces coincident with B-rep-surface faces.
    pub other_faces: Vec<O>,
    /// The handles of the temporary curves stored by the call and its merges.
    pub deleted_curves: Vec<O>,
}

/// Which face's edges a pass of `MergeCoincidentSurfaces` merges into the other face.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// Step 1: the B-rep face's edges into the other face.
    Brep,
    /// Step 2: the other face's edges into the B-rep face.
    Other,
}

/// Deterministic incremental index over [`SqueezeVertices`]'s append-only deleted-edge and
/// deleted-vertex lists, avoiding linear scans and repeated multi-hop survivor chases while
/// preserving exact first-occurrence and cycle-detection semantics.
pub struct SqueezedIndex<O> {
    pub deleted_edges: std::collections::BTreeSet<O>,
    pub indexed_edges: usize,
    pub vertex_survivors: std::collections::BTreeMap<O, O>,
    pub indexed_vertices: usize,
}

impl<O> Default for SqueezedIndex<O> {
    fn default() -> Self {
        Self {
            deleted_edges: std::collections::BTreeSet::new(),
            indexed_edges: 0,
            vertex_survivors: std::collections::BTreeMap::new(),
            indexed_vertices: 0,
        }
    }
}

impl<O: Copy + Ord> SqueezedIndex<O> {
    pub fn sync_edges(&mut self, squeezed: &SqueezeVertices<O>) {
        if let Some(new_edges) = squeezed.deleted_edges.get(self.indexed_edges..) {
            for &edge in new_edges {
                self.deleted_edges.insert(edge);
            }
            self.indexed_edges = squeezed.deleted_edges.len();
        }
    }

    pub fn is_deleted_edge(&self, edge: O) -> bool {
        self.deleted_edges.contains(&edge)
    }

    fn sync_vertices(&mut self, squeezed: &SqueezeVertices<O>) -> Result<()> {
        let total = squeezed.deleted_vertices.len();
        while self.indexed_vertices < total {
            let Some(&deleted) = squeezed.deleted_vertices.get(self.indexed_vertices) else {
                break;
            };
            let &survivor = squeezed
                .surviving_vertices
                .get(self.indexed_vertices)
                .ok_or(dangling("deleted vertex without survivor"))?;
            self.vertex_survivors.entry(deleted).or_insert(survivor);
            self.indexed_vertices += 1;
        }
        Ok(())
    }

    pub fn resolve_vertex(&mut self, squeezed: &SqueezeVertices<O>, start: O) -> Result<O> {
        self.sync_vertices(squeezed)?;
        let mut v = start;
        let mut path = Vec::new();
        for _ in 0..=squeezed.deleted_vertices.len() {
            let Some(&next) = self.vertex_survivors.get(&v) else {
                for hop in path {
                    self.vertex_survivors.insert(hop, v);
                }
                return Ok(v);
            };
            path.push(v);
            v = next;
        }
        Err(dangling("cyclic deleted vertex survivors"))
    }
}
