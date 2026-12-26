// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::stitch::p1` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_brep2::heal::stitch::p1::*;
pub(crate) use ::solidcore_brep3::heal::stitch::p1::*;
use crate::methods::*;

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

use super::p2::{ClosedGap, ClosedGapKind};
/// The operation of the `SM_API` entry points' `SM_ERR_INVALID_INPUT` (null arguments).
pub const API_OP: &str = "heal::stitch::p1::api";

/// `smos_Max` of two doubles (`a > b ? a : b`).
pub fn smos_max(a: f64, b: f64) -> f64 {
    if a > b {
        a
    } else {
        b
    }
}

/// `smos_Min` of two doubles (`a < b ? a : b`).
pub fn smos_min(a: f64, b: f64) -> f64 {
    if a < b {
        a
    } else {
        b
    }
}

/// The stitch failed with a named cause, which keeps the status of the phrase it replaced.
#[track_caller]
pub fn named(cause: HealFailure) -> SolidError {
    SolidError::heal(OP, cause)
}

/// A defect ([`HealFailure::Defect`]) with the status `SM_ERR` of the `SE(SM_ERR)` it
/// replaces.
#[track_caller]
pub fn defect(why: &'static str) -> SolidError {
    Failure::new(OP, HealFailure::Defect { why }).into_error()
}

/// A defect ([`HealFailure::Defect`]) of `operation` with the status `SM_ERR_NULL_POINTER`
/// of the `NER` it replaces.
#[track_caller]
pub fn null_defect(operation: &'static str, why: &'static str) -> SolidError {
    Failure::new(operation, HealFailure::Defect { why })
        .with_status(SM_ERR_NULL_POINTER)
        .into_error()
}

/// Why an evaluation has no point.
const NO_POINT: &str = "the curve's evaluation returned no point, though an evaluation that \
                        succeeds returns the point and each derivative asked for";
/// Why an evaluation with one derivative has no tangent.
const NO_TANGENT: &str = "the curve's evaluation returned no first derivative, though an \
                          evaluation that succeeds returns the point and each derivative \
                          asked for";
/// Why a split has no edges.
pub const NO_SPLIT_EDGES: &str = "the edge split reported success without its two edges, though \
                              a split that succeeds always gives them";
/// Why a squeeze has no edge.
pub const NO_SQUEEZE_EDGE: &str = "the stitcher asked for a squeeze without the edge to squeeze, \
                               though it asks only once it has found the one short lamina or \
                               wire edge between the two vertices";
/// Why a curve box is missing.
pub const NO_BOX: &str = "the edge curve's bounding box came back without the axis-aligned box, \
                      though that box is computed whenever it is asked for";
/// The operation of the squeeze.
pub const SQUEEZE_OP: &str = "heal::stitch::p1::squeeze_edge_to";

/// A null pointer upstream dereferences (undefined behaviour there).
pub fn deref(what: &'static str) -> SolidError {
    SolidError::invalid_input(OP, what)
}

/// The edge's curve; upstream dereferences a null curve pointer.
pub fn curve_of(b: &Brep, e: EdgeId) -> Result<&Curve> {
    edge::curve(b, e)?.ok_or_else(|| deref("edge without curve"))
}

/// The edge's (non-null) vertex `GetVertex` / `GetOtherVertex` result.
fn vertex_of(v: Option<VertexId>) -> Result<VertexId> {
    v.ok_or_else(|| deref("edge without vertex"))
}

// ---- the stitch callback -------------------------------------------------------------

/// Which of two coincident objects to keep (the out-params of
/// `SelectTopologyToKeep`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KeepChoice {
    /// Max distance found between the two objects (`rdMaxDistance`).
    pub max_distance: f64,
    /// `TRUE` = keep the first object, `FALSE` = keep the second (`rbKeepElement1`).
    pub keep_first: bool,
}

/// Decides which of two coincident objects being stitched is kept
/// (`SmStitchCallback`). Implementors may override the selection; the default is
/// [`select_topology_to_keep`].
pub trait StitchCallback {
    /// Which of the coincident `first` and `second` (vertices or edges) to keep, given
    /// the max distance `dist_between` between them (`SelectTopologyToKeep`).
    ///
    /// # Errors
    ///
    /// Those of [`select_topology_to_keep`].
    fn select_topology_to_keep(
        &mut self,
        k: &Kernel,
        b: &Brep,
        first: EntityRef,
        second: EntityRef,
        dist_between: f64,
    ) -> Result<KeepChoice> {
        select_topology_to_keep(self, k, b, first, second, dist_between)
    }
}

/// The default stitching callback (`SmStitchCallback` itself).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DefaultStitchCallback;

impl DefaultStitchCallback {
    /// `SmStitchCallback()`.
    #[must_use]
    pub const fn new() -> Self {
        Self
    }
}

impl StitchCallback for DefaultStitchCallback {}

/// `SmStitchCallback::SelectTopologyToKeep`: two vertices keep the one with the most
/// edges (counting, when they are more than ten B-rep tolerances apart, the lamina
/// edges each would keep of the coincident lamina edge pairs, through `callback`); two
/// edges keep the one closer to the other's faces when their gap exceeds a third of
/// their summed tolerances, else the one with more faces, else the curve with fewer
/// knots. Any other object keeps `first`.
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` when `first` is a vertex (an edge) and `second` is not;
/// those of the curve distance measures (`SER`) and of `callback`; a null B-rep, curve
/// or surface pointer upstream dereferences.
pub fn select_topology_to_keep<C: StitchCallback + ?Sized>(
    callback: &mut C,
    k: &Kernel,
    b: &Brep,
    first: EntityRef,
    second: EntityRef,
    dist_between: f64,
) -> Result<KeepChoice> {
    // init output
    let mut out = KeepChoice {
        max_distance: dist_between,
        keep_first: true,
    };

    // Keep vertex which has the most selected edges.
    if let EntityRef::Vertex(vertex1) = first {
        // 2nd element is expected to be a vertex
        let EntityRef::Vertex(vertex2) = second else {
            return Err(named(HealFailure::PairOfDifferentKinds));
        };

        // get edges connected to each vertex
        let edges1 = vertex::edges(b, vertex1, None)?;
        let mut count1: u64 = 0;
        let edges2 = vertex::edges(b, vertex2, None)?;
        let mut count2: u64 = 0;

        // get Brep
        let brep = vertex::brep(b, vertex1)?.ok_or_else(|| deref("vertex without B-rep"))?;

        // when distance between vertices is much larger than Brep Tolerance
        if dist_between > brep.tolerance() * 10.0 {
            // for every v1 edge
            for &e1 in &edges1 {
                if edge::is_lamina(b, e1)? {
                    // for every v2->edge
                    for &e2 in &edges2 {
                        // skip edges between v1 and v2
                        if e2 == e1 {
                            continue;
                        }
                        // skip edges which don't connect to common vertices
                        if edge::other_vertex(b, e2, Some(vertex2))?
                            != edge::other_vertex(b, e1, Some(vertex1))?
                        {
                            continue;
                        }

                        // get curve/curve max distance
                        let ivl2 = edge::interval(b, e2)?;
                        let tol1 = edge::tolerance(b, e1)?;
                        let dist_to_curve = curve_of(b, e1)?
                            .curve_max_distance_between(
                                k,
                                &edge::interval(b, e1)?,
                                curve_of(b, e2)?,
                                ivl2.min(),
                                ivl2.max(),
                                10,
                                Some(tol1),
                            )?
                            .distance;

                        // skip coincident curves
                        if dist_to_curve < tol1 / 1000.0 {
                            continue;
                        }
                        // skip curves more than tol apart; they don't get stitched
                        if dist_to_curve > tol1 {
                            continue;
                        }

                        // count up the vertex with the most edges to keep
                        let c = callback.select_topology_to_keep(
                            k,
                            b,
                            EntityRef::Edge(e1),
                            EntityRef::Edge(e2),
                            dist_to_curve,
                        )?;
                        if c.keep_first {
                            count1 += 1;
                        }
                    }
                } else if !edge::is_wire(b, e1)? {
                    // count all nonWire-nonLamina edges
                    count1 += 1;
                }
            }

            // for every v2->edge - count all nonWire-nonLamina edges and preferred Lamina
            // Edges
            for &e2 in &edges2 {
                if edge::is_lamina(b, e2)? {
                    for &e1 in &edges1 {
                        // skip edges between v1 and v2
                        if e2 == e1 {
                            continue;
                        }
                        // skip edges which don't connect to common vertices
                        if edge::other_vertex(b, e2, Some(vertex2))?
                            != edge::other_vertex(b, e1, Some(vertex1))?
                        {
                            continue;
                        }

                        // get curve/curve max distance
                        let ivl2 = edge::interval(b, e2)?;
                        let tol1 = edge::tolerance(b, e1)?;
                        let dist_to_curve = curve_of(b, e1)?
                            .curve_max_distance_between(
                                k,
                                &edge::interval(b, e1)?,
                                curve_of(b, e2)?,
                                ivl2.min(),
                                ivl2.max(),
                                10,
                                Some(tol1),
                            )?
                            .distance;

                        // skip coincident curves
                        if dist_to_curve < tol1 / 1000.0 {
                            continue;
                        }
                        // skip curves more than tol apart; they don't get stitched
                        if dist_to_curve > tol1 {
                            continue;
                        }

                        // count up the vertex with the most edges to keep (upstream passes
                        // twice the vertex distance here, not the curve distance)
                        let c = callback.select_topology_to_keep(
                            k,
                            b,
                            EntityRef::Edge(e1),
                            EntityRef::Edge(e2),
                            dist_between * 2.0,
                        )?;
                        if !c.keep_first {
                            count2 += 1;
                        }
                    }
                } else if !edge::is_wire(b, e2)? {
                    // count all nonWire-nonLamina edges
                    count2 += 1;
                }
            }

            // keep the vertex with the highest keep-edge count
            if count2 > count1 {
                out.keep_first = false;
            }
        } else if edges2.len() > edges1.len() {
            // vertices are within 10*BrepTol: keep the vertex with the most edges
            out.keep_first = false;
        }

        // all done
        return Ok(out);
    }

    // Keep the edge with the most faces or the least number of knots.
    if let EntityRef::Edge(edge1) = first {
        // 2nd element is expected to be an edge
        let EntityRef::Edge(edge2) = second else {
            return Err(named(HealFailure::PairOfDifferentKinds));
        };

        let faces1 = edge::faces(b, edge1, None)?;
        let faces2 = edge::faces(b, edge2, None)?;

        // When edge tolerances are smaller than the specified max gap size check
        // distances between edges and otherEdge->faces to see if they can be stitched
        if dist_between > (edge::tolerance(b, edge1)? + edge::tolerance(b, edge2)?) / 3.0 {
            let mut e1_to_e2_faces = 0.0;
            let mut e2_to_e1_faces = 0.0;

            // Find the distance from pEdge1->Curve to each face in sEFaces2.
            for &face2 in &faces2 {
                // (upstream reads the surface pointer first but dereferences it only in the
                // distance call, after breaking on a null curve)
                let Some(curve1) = edge::curve(b, edge1)? else {
                    break;
                };
                let surface2 =
                    fp2::surface(b, face2)?.ok_or_else(|| deref("face without surface"))?;
                // 0 samples: do a precise measurement; no max distance (status ignored
                // upstream, which keeps the previous distance; fork e7ebc8d passes it on)
                let d = curve1
                    .surface_max_distance_between(
                        k,
                        &edge::interval(b, edge1)?,
                        surface2,
                        &fp2::uv_domain(b, face2)?,
                        0,
                        None,
                    )?
                    .max_distance;

                // remember the largest edge->Curve otherEdge->Face->Surface drop distance
                if d > e1_to_e2_faces {
                    e1_to_e2_faces = d;
                }
            }

            // Find the distance from pEdge2->Curve to each face in sEFaces1.
            for &face1 in &faces1 {
                // (upstream reads the surface pointer first but dereferences it only in the
                // distance call, after breaking on a null curve)
                let Some(curve2) = edge::curve(b, edge2)? else {
                    break;
                };
                let surface1 =
                    fp2::surface(b, face1)?.ok_or_else(|| deref("face without surface"))?;
                let d = curve2
                    .surface_max_distance_between(
                        k,
                        &edge::interval(b, edge2)?,
                        surface1,
                        &fp2::uv_domain(b, face1)?,
                        0,
                        Some(e1_to_e2_faces),
                    )?
                    .max_distance;

                // remember the largest edge->Curve otherEdge->Face->Surface drop distance
                if d > e2_to_e1_faces {
                    e2_to_e1_faces = d;
                }
            }

            // keep the edge with the smallest maxDropDistance as long as edge dropped to
            // every neighbor face
            if e2_to_e1_faces < e1_to_e2_faces && e2_to_e1_faces != BIG_DOUBLE {
                return Ok(KeepChoice {
                    max_distance: e2_to_e1_faces,
                    keep_first: false,
                });
            } else if e1_to_e2_faces != BIG_DOUBLE {
                return Ok(KeepChoice {
                    max_distance: e1_to_e2_faces,
                    keep_first: true,
                });
            }
        }

        // Otherwise just do the standard simple selection of the best edge defined as
        // the edge with the most faces or the curve with the fewest knots
        return simple_edge_choice(k, b, edge1, edge2, faces1.len(), faces2.len(), out);
    }

    // all done
    Ok(out)
}

/// The tail of [`select_topology_to_keep`] for two edges: the one with the most faces (of
/// `faces1` and `faces2`), else the curve with the fewest knots, else `out` as it is.
fn simple_edge_choice(
    k: &Kernel,
    b: &Brep,
    edge1: EdgeId,
    edge2: EdgeId,
    faces1: usize,
    faces2: usize,
    mut out: KeepChoice,
) -> Result<KeepChoice> {
    if faces2 > faces1 {
        out.keep_first = false;
        return Ok(out);
    }
    if faces1 > faces2 {
        return Ok(out);
    }

    // knot counts (statuses ignored upstream, where a failing call leaves its list
    // empty; passed on here, WR-658)
    let knots1 = curve_of(b, edge1)?.knots(k, None)?.0.len();
    let knots2 = curve_of(b, edge2)?.knots(k, None)?.0.len();

    // when knot counts vary - keep the smallest count
    if knots2 != knots1 {
        out.keep_first = knots1 < knots2;
    }
    Ok(out)
}

/// Not upstream: the keep choice of a stitch whose faces were built on shared curves (a
/// skin's walls and caps: each cap edge is its wall's iso curve, and neighbouring walls
/// share their boundary rows). Two edges on the same B-spline (equal degree, knots,
/// control points and weights) over the same interval are one curve: the drop distances
/// [`select_topology_to_keep`] measures from each to the other's faces then only weigh
/// rounding against rounding, and keeping either glues the same geometry, so the choice is
/// its simple selection (more faces, then fewer knots, then the first) without measuring,
/// at a distance of 0. Every other pair is [`select_topology_to_keep`]'s.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SharedCurveStitchCallback;

impl StitchCallback for SharedCurveStitchCallback {
    fn select_topology_to_keep(
        &mut self,
        k: &Kernel,
        b: &Brep,
        first: EntityRef,
        second: EntityRef,
        dist_between: f64,
    ) -> Result<KeepChoice> {
        if let (EntityRef::Edge(edge1), EntityRef::Edge(edge2)) = (first, second) {
            if one_curve(b, edge1, edge2)? {
                let faces1 = edge::faces(b, edge1, None)?.len();
                let faces2 = edge::faces(b, edge2, None)?.len();
                let out = KeepChoice {
                    max_distance: 0.0,
                    keep_first: true,
                };
                return simple_edge_choice(k, b, edge1, edge2, faces1, faces2, out);
            }
        }
        select_topology_to_keep(self, k, b, first, second, dist_between)
    }
}

/// Whether edges `edge1` and `edge2` lie on the same B-spline over the same interval, to
/// the bit.
fn one_curve(b: &Brep, edge1: EdgeId, edge2: EdgeId) -> Result<bool> {
    let (i1, i2) = (edge::interval(b, edge1)?, edge::interval(b, edge2)?);
    if i1.min() != i2.min() || i1.max() != i2.max() {
        return Ok(false);
    }
    let (Some(c1), Some(c2)) = (edge::curve(b, edge1)?, edge::curve(b, edge2)?) else {
        return Ok(false);
    };
    let (CurveKind::BSpline(s1), CurveKind::BSpline(s2)) = (c1.kind(), c2.kind()) else {
        return Ok(false);
    };
    let (Ok(a), Ok(z)) = (s1.canonical(), s2.canonical()) else {
        return Ok(false);
    };
    Ok(a.dim == z.dim
        && a.degree == z.degree
        && a.knot_multiplicities == z.knot_multiplicities
        && a.knots == z.knots
        && a.weights == z.weights
        && a.control_points == z.control_points)
}

// ---- file-static helpers -------------------------------------------------------------

/// `sm_CheckInteriorEdge`: whether `t` is in the interior of the edge to `tol`: inside
/// its interval by more than `SM_EFF_ZERO`, and either inside by twenty parametric
/// tolerances (when the curve speed exceeds 0.1) or farther than `tol` in 3d from both
/// vertices.
///
/// # Errors
///
/// Those of the curve evaluation (upstream then reports not interior); a null curve or
/// vertex pointer upstream dereferences.
pub fn check_interior_edge(k: &Kernel, b: &Brep, e: EdgeId, t: f64, tol: f64) -> Result<bool> {
    // Check common simple case first. Note, negative tol excludes the ends.
    let domain = edge::interval(b, e)?;
    if !domain.contains_value(t, -EFF_ZERO) {
        return Ok(false);
    }

    let pts = curve_of(b, e)?.evaluate(k, t, 1, false, true)?;
    let crv_pt = pts.first().copied().ok_or_else(|| defect(NO_POINT))?;
    let param_len = pts
        .get(1)
        .copied()
        .ok_or_else(|| defect(NO_TANGENT))?
        .length();
    if param_len > 0.1 {
        let mut param_tol = tol / param_len;

        // Because the param length can vary, use this test only as a rough guide: if
        // it's anywhere close, go on to the 3d test. So use a bigger tolerance.
        param_tol *= 20.0;
        if domain.contains_value(t, -param_tol) {
            return Ok(true);
        }
    }

    // Work in 3d. This is also more reliable in case of vertex/edge tolerance.
    let v = vertex_of(edge::vertex(b, e)?)?;
    if crv_pt.distance(vertex::point(b, v)?) <= tol {
        return Ok(false);
    }
    let v = vertex_of(edge::other_vertex(b, e, Some(v))?)?;
    if crv_pt.distance(vertex::point(b, v)?) <= tol {
        return Ok(false);
    }
    Ok(true)
}

/// Why [`test_and_split_edge`] did not split (`sReasonType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SplitReason {
    /// `NO_REASON`: the edge was split.
    NoReason = 0,
    /// `FAR_FROM_GEOM`: the point is not within tolerance of the edge.
    FarFromGeom = 1,
    /// `CLOSE_TO_BOUNDARY`: the point is near an end of the edge.
    CloseToBoundary = 2,
}

/// The result of [`test_and_split_edge`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeSplitTest {
    /// Why the edge was not split ([`SplitReason::NoReason`] when it was).
    pub reason: SplitReason,
    /// Distance from the point to the edge (always set).
    pub dist_to_edge: f64,
    /// The vertex the split created.
    pub new_vertex: Option<VertexId>,
    /// The edge the split created (the half that is not `e`).
    pub new_edge: Option<EdgeId>,
}

pub fn test_and_split_edge_with(
    k: &mut Kernel,
    b: &mut Brep,
    e: EdgeId,
    point: Point3,
    tol: f64,
    mut split: impl FnMut(
        &mut Kernel,
        &mut Brep,
        EdgeId,
        f64,
    ) -> Result<(Option<EdgeId>, Option<EdgeId>, Option<VertexId>)>,
) -> Result<EdgeSplitTest> {
    // Init outputs
    let mut out = EdgeSplitTest {
        reason: SplitReason::NoReason,
        dist_to_edge: BIG_DOUBLE,
        new_vertex: None,
        new_edge: None,
    };

    let record = b.edge_mut(e)?;
    let zone_tol_3d = record.tolerance;
    let curve = record
        .curve
        .as_mut()
        .ok_or_else(|| named(HealFailure::EdgeWithoutCurve))?;
    // The drop's cache uses half the owning edge's zone tolerance, not the
    // independent stitch/snap tolerance. Retain the actual curve and its memo.
    curve.set_owner_zone_tol_3d(Some(zone_tol_3d));
    let domain = record.interval;
    // This can't be too big. [B448]
    let dropped = curve.drop_point(
        k,
        &domain,
        point,
        None,
        tol,
        None,
        SolverOperation::Minimize,
    )?;
    out.dist_to_edge = dropped.distance;

    // Check far from curve.
    let this_tol = smos_max(tol, zone_tol_3d);
    if !dropped.success || dropped.distance > this_tol {
        out.reason = SplitReason::FarFromGeom;
        return Ok(out);
    }

    // Check on the interior (status ignored upstream, where a failure reports not
    // interior; passed on here, WR-658).
    let interior = check_interior_edge(k, b, e, dropped.parameter, this_tol)?;
    if !interior {
        out.reason = SplitReason::CloseToBoundary;
        return Ok(out);
    }

    // Must have a point which can split the Edge.
    let (e1, e2, new_v) = match split(k, b, e, dropped.parameter) {
        Ok(r) => r,
        Err(err) if err.is_unported_or_cancelled() => return Err(err),
        Err(_) => {
            // most probable reason; don't really care too much.
            out.reason = SplitReason::CloseToBoundary;
            return Ok(out);
        }
    };
    out.new_vertex = Some(new_v.ok_or_else(|| {
        null_defect(
            OP,
            "the edge split reported success without its new vertex, though a split that \
             succeeds always makes one",
        )
    })?);
    out.new_edge = if e2 == Some(e) { e1 } else { e2 };
    Ok(out)
}

/// Not upstream (#18166): the cover one join leaves pending until its operation ends
/// ([`Stitch::finish_joins`]): the faces the join gave the kept edge, whose distance from
/// the kept curve the edge's tolerance need not cover.
#[derive(Debug, Clone)]
pub struct JoinCover {
    /// The kept edge, or a piece split from it.
    pub edge: EdgeId,
    /// Each face the join gave the edge.
    pub faces: Vec<FaceId>,
}

/// The result of [`Stitch::do_simple_face_stitch`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimpleFaceStitch {
    /// Largest gap between paired vertices (`rdMaxVertexGap`).
    pub max_vertex_gap: f64,
    /// Largest gap between paired edges (`rdMaxEdgeGap`).
    pub max_edge_gap: f64,
    /// Number of edges stitched (`rlStitchedEdges`).
    pub stitched_edges: u64,
}

/// The result of [`Stitch::stitch_vertex_pairs`].
#[derive(Debug, Clone, PartialEq)]
pub struct VertexPairs {
    /// The surviving vertex of each glued pair (`rProcessedVerts`).
    pub processed: Vec<VertexId>,
    /// The deleted vertex of each glued pair (`rDeletedVerts`; stale ids).
    pub deleted: Vec<VertexId>,
    /// Largest gap between paired vertices (`rdMaxVertexGap`).
    pub max_vertex_gap: f64,
    /// Smallest gap between unpaired vertices (`rdMinUnstitchedVertGap`).
    pub min_unstitched_vert_gap: f64,
}

/// The result of [`Stitch::stitch_edges_of_vertices`].
#[derive(Debug, Clone, PartialEq)]
pub struct EdgesOfVertices {
    /// The surviving edge of each glued pair (`rGluedEdges`).
    pub glued: Vec<EdgeId>,
    /// The deleted edge of each glued pair (`rDeletedEdges`; stale ids).
    pub deleted: Vec<EdgeId>,
    /// Largest gap between glued edges (`rdMaxEdgeGap`).
    pub max_edge_gap: f64,
    /// Smallest gap between unglued edge pairs (`rdMinUnstitchedEdgeGap`).
    pub min_unstitched_edge_gap: f64,
}

/// The tangent of an `Evaluate(t, 1, ..)` result.
pub fn tangent(pv: &[Vec3]) -> Result<Vec3> {
    pv.get(1).copied().ok_or_else(|| defect(NO_TANGENT))
}

pub fn set_none<T>(list: &mut [Option<T>], i: usize) -> Result<()> {
    *list
        .get_mut(i)
        .ok_or_else(|| SolidError::invalid_input(OP, "index outside the list"))? = None;
    Ok(())
}

/// The insertion sort of `StitchVertexPairs`: indices `0..n` (skipping those `is_null`
/// reports) ordered by `param`, each inserted at the end, at the front or at its binary
/// search slot.
pub fn sort_by_param(
    n: usize,
    is_null: impl Fn(usize) -> bool,
    param: &[f64],
) -> Result<Vec<usize>> {
    let past = || SolidError::invalid_input(OP, "upstream reads past its parameter array");
    let p = |i: usize| param.get(i).copied().ok_or_else(past);
    let mut sorted: Vec<usize> = Vec::new();
    for ii in 0..n {
        if is_null(ii) {
            continue;
        }
        let t = p(ii)?;
        // init sSortedIndex with 1st entry
        let (Some(&first), Some(&last)) = (sorted.first(), sorted.last()) else {
            sorted.push(ii);
            continue;
        };
        let mut lmin = 0usize;
        let mut lmax = sorted.len() - 1;
        if t >= p(last)? {
            // add entry to end to list when its Param is largest seen
            sorted.push(ii);
        } else if t <= p(first)? {
            // add entry to begin of list when its param is smallest seen
            sorted.insert(0, ii);
        } else {
            // Binary search (unsigned arithmetic as upstream).
            while lmin != lmax.wrapping_sub(1) && lmin != lmax {
                let mid = (lmin + lmax) / 2;
                if t > p(sorted.get(mid).copied().ok_or_else(past)?)? {
                    lmin = mid;
                } else {
                    lmax = mid;
                }
            }
            if lmax > sorted.len() {
                return Err(past());
            }
            sorted.insert(lmax, ii);
        }
    }
    Ok(sorted)
}

/// `SmVertex::SetPoint`: the change notification (on records local to the call), then
/// the new position.
pub fn set_point(k: &mut Kernel, b: &mut Brep, v: VertexId, point: Point3) -> Result<()> {
    let mut records = crate::topology::topology::NotifyRecords::new();
    let mut attributes = AttributeStore::default();
    let this = arena_identity(CacheObject::Vertex(v));
    let vertexuse_ref = |vu: crate::topology::VertexuseId| ObjectRef {
        type_code: vertexuse::TYPE,
        key: ObjectKey(u64::from(vu.index())),
    };
    vertex::set_point(
        b,
        v,
        point,
        &mut records,
        &mut attributes,
        Some(&mut k.context),
        this,
        &vertexuse_ref,
    )
}

// ---- unported callees ----------------------------------------------------------------

/// `SmTol::UpdateObjectTolerance(SmTopology*, dThisGap, dThisTol, bCheckGaps)`:
/// [`tol::update_object_tolerance`] (co-ported by `boolean.topology_intersector_p1`)
/// on a vertex, edge or face; any other object is passed as `None` (no work).
pub fn update_object_tolerance(
    k: &Kernel,
    b: &mut Brep,
    object: EntityRef,
    gap: f64,
    this_tol: f64,
    check_gaps: bool,
) -> Result<()> {
    let topo = match object {
        EntityRef::Vertex(v) => Some(TopologyToUpdate::Vertex(v)),
        EntityRef::Edge(e) => Some(TopologyToUpdate::Edge(e)),
        EntityRef::Face(f) => Some(TopologyToUpdate::Face(f)),
        _ => None,
    };
    tol::update_object_tolerance(k, b, topo, gap, this_tol, check_gaps)
}

/// A call-local identity: the type code above the index, outside the arena identities'
/// key space (bare indices).
pub fn local_identity(type_code: i64, index: u32) -> ObjectRef {
    ObjectRef {
        type_code,
        key: ObjectKey((type_code.unsigned_abs() << 32) | u64::from(index)),
    }
}

/// Whether `SmFace::GetBrep()` is `b` (unit `topology.face_p4`): a face of this arena
/// whose shell's region is in the B-rep.
pub fn face_in_brep(b: &Brep, f: FaceId) -> Result<bool> {
    Ok(crate::topology::face::p4::brep(b, f)?.is_some())
}

/// `SmFace::GetVertices(rVertices)` (unit `topology.face_p4`; default arguments).
pub fn face_vertices(b: &Brep, f: FaceId) -> Result<Vec<VertexId>> {
    crate::topology::face::p4::vertices(b, f, None, false, None)
}

/// `SmFace::GetEdges(rEdges)` (unit `topology.face_p4`; default arguments).
pub fn face_edges(b: &Brep, f: FaceId) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, false, None)
}

/// `SmEdgeuse::NormalizedEvaluate(t, bParameterSpaceEval, rPoint, pOptFirstDeriv,
/// bOKToMakeUVTrimCurve)` (`topology::edgeuse::p3::normalized_evaluate`; header defaults
/// `pOptFirstDeriv = NULL`, `bOKToMakeUVTrimCurve = TRUE`): the point and, when
/// `want_first_deriv`, the first derivative.
pub fn normalized_evaluate(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    t: f64,
    parameter_space_eval: bool,
    want_first_deriv: bool,
    ok_to_make_uv_trim_curve: bool,
) -> Result<(Point3, Option<Vec3>)> {
    let eval = eu3::normalized_evaluate(
        k,
        b,
        eu,
        t,
        parameter_space_eval,
        want_first_deriv,
        ok_to_make_uv_trim_curve,
    )?;
    Ok((eval.point, eval.first_deriv))
}

/// `SmEdgeuse::EvaluateBinormal(t, bUse3DOnly, rBinormalPoint, rBinormal,
/// pOptEdgeuseTangent, pOptFaceuseNormal, pOptUVParameter, pOptUVDir)`
/// (`topology::edgeuse::p3::evaluate_binormal`; the four optional outputs default to
/// NULL): the point and the binormal (the stitch asks for neither optional output).
pub fn evaluate_binormal(
    k: &Kernel,
    b: &mut Brep,
    eu: EdgeuseId,
    t: f64,
    use_3d_only: bool,
) -> Result<(Point3, Vec3)> {
    let eval = eu3::evaluate_binormal(k, b, eu, t, use_3d_only, &BinormalOptions::default())?;
    Ok((eval.point, eval.binormal))
}

/// The outputs of the goal-directed and advanced stitch entry points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdvancedStitch {
    /// Whether the result is a solid (`rbProducesASolid`; [`api_stitch_into_solid`]
    /// only).
    pub produces_a_solid: bool,
    /// Number of edges stitched (`rlStitchedEdges`).
    pub stitched_edges: u64,
    /// Number of lamina edges left ([`api_stitch_advanced`] only).
    pub lamina_edges: u64,
    /// Largest vertex gap considered (`rdMaxVertexGap`).
    pub max_vertex_gap: f64,
    /// Largest edge gap considered (`rdMaxEdgeGap`).
    pub max_edge_gap: f64,
}

/// The options of [`api_stitch_advanced`] (the `SmStitch` flags it exposes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)] // upstream's flag arguments
pub struct AdvancedStitchOptions {
    /// `bSqueezeSmallEdges`.
    pub squeeze_small_edges: bool,
    /// `bSplitEdgesWithVertices`.
    pub split_edges_with_vertices: bool,
    /// `bMakingManifoldSolid`.
    pub making_manifold_solid: bool,
    /// `bRemoveLaminarSlivers`.
    pub remove_laminar_slivers: bool,
}
