// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! Curve classification, part 7: queries over the interval end classifications (point
//! classifications by boundary index and their mates, touches, vertices and edges met,
//! edge crossings, face crossings, near misses), interval collapse, the
//! coincident-maybe and partial-coincidence heuristics, face classification of an
//! interval and the fillet geometry hand-over.
//!
//! Upstream: `source/SMLib/src/SmCurveClass.cpp`, `source/SMLib/inc/SmCurveClass.h`.
//!
//! | Rust                                                        | Upstream                                              |
//! |-------------------------------------------------------------|-------------------------------------------------------|
//! | [`CurveClassification::point_class_by_index`], [`CurveClassification::point_class_by_index_mut`] | `GetPointClassByIndex` |
//! | [`CurveClassification::point_class_mate_by_index`]          | `GetPointClassMateByIndex`                            |
//! | [`CurveClassification::collapse_interval`]                  | `CollapseInterval`                                    |
//! | [`CurveClassification::point_classifies_connected_to`]      | `GetPointClassifiesConnectedTo`                       |
//! | [`CurveClassification::find_vertex_objects`], [`VertexObjects`] | `FindVertexObjects`                               |
//! | [`CurveClassification::find_edge_objects`]                  | `FindEdgeObjects`                                     |
//! | [`CurveClassification::is_crossed_by_edge`]                 | `IsCrossedByEdge`                                     |
//! | [`CurveClassification::is_crossing_face`]                   | `IsCrossingFace`                                      |
//! | [`CurveClassification::has_near_misses`]                    | `HasNearMisses`                                       |
//! | [`CurveClassification::are_coincident_maybe`], [`CoincidentMaybe`] | `AreCoincidentMaybe`                          |
//! | [`CurveClassification::classify_face_interval`], [`CurveClassification::classify_face_interval_mut`] | `ClassifyFaceInterval` |
//! | [`CurveClassification::test_for_partial_coincident_edges`], [`PartialCoincidence`] | `TestForPartialCoincidentEdges` |
//! | [`set_do_filleting_geometry`], [`set_do_filleting_geometry_mut`] | `sm_SetDoFilletingGeometry`                     |
//! | [`CurveClassification::curve`] of the owner                 | `SmCurveInterval::GetCurve`                           |
//! | [`curve_is_degenerate`] (`intersect.curve_class_p3`)        | `SmTol::IsDegenerate(const SmCurve*, SmExtent1d, SmXSectTol3d*)` (CO-PORTED from `geom.tol`, with the tolerance given) |
//! | `tol_is_closed_curve` (private)                             | `SmTol::IsClosed(const SmObject*, SmXSectTol3d*)` for a curve (CO-PORTED from `geom.tol`, with the tolerance given) |
//!
//! Deviations:
//! - **Handles.** As in part 1, every object is a caller handle `O` resolved through a
//!   [`ClassGeometry`]. `SmCurveInterval::GetCurve` reads the owner's curve through its
//!   back pointer, which is not ported: use [`CurveClassification::curve`] of the
//!   classification holding the interval.
//! - **Out-params** become return values: [`VertexObjects`], [`PartialCoincidence`],
//!   `(CoincidentMaybe, IntervalPosition)`, `(point classification, parameter)`. The
//!   touches of [`CurveClassification::point_classifies_connected_to`] carry
//!   `pt_classify = None` (a point classification inside a classification has no
//!   handle): `pt_classify_index` 0 is the first interval's start, `i > 0` the end of
//!   interval `i - 1`.
//! - **The other classification** of `sm_SetDoFilletingGeometry` is reached through
//!   `GetOtherClassification` upstream; here the caller passes the classification the
//!   handle names. `sm_SetDoFilletingGeometry` reads the target classification only
//!   (upstream edits the topology it classifies to).
//! - **`SmCrvOnSurf` in `AreCoincidentMaybe`** is built only where it is evaluated (the
//!   edge-coincidence branch), not at the top of each pass; it has no other effect.
//! - **`ClassifyFaceInterval`**: the `SmClassifyProblem` causes are not returned by the
//!   face queries (only the commented-out step 3 read them); `lFaceIndx` is passed on
//!   as upstream (debugging only).
//! - **`TestForPartialCoincidentEdges`** re-runs the coincidence check into the array
//!   it is iterating, and keeps reading its solution reference `rSol`: here `rSol` is
//!   the re-run's solution at the same index, or the old one when the re-run found
//!   fewer (upstream's fixed 16-entry buffer keeps the old entry).
//! - **Undefined behaviour upstream** is an error here (`InvalidInput`): interval or
//!   boundary indices past the intervals, the first interval of an empty
//!   classification, a missing curve where it is dereferenced, and a coincident edge
//!   whose curve is not of a kind derived from `SmBSplineCurve` (`SM_CAST_PTR` gives
//!   `NULL`; the copy slices a line or conic to its B-spline part).
//! - **An unclassified interval end** (not upstream, #17595). Once an interval is inside the
//!   face, `ClassifyFaceInterval` takes an end the boundary intersections left unclassified
//!   for a point inside the face too. Here such an end is first classified by the face's
//!   trims (`PointClassify` at its point of the classification's UV curve, when it has one
//!   and UV space is allowed), and stays on the edge or vertex that finds. An intersection
//!   curve that ends on its surface's natural boundary ends on the face's edge there, also
//!   where that edge's 3D curve lies farther from the surface than the edge's tolerance
//!   (3.3e-3 against 2.8e-3 on an imported edge), so that the curve/edge intersection finds
//!   no crossing; taken for inside the face, the end became a vertex 8.8e-3 short of the
//!   edge and the intersection loop stayed open there.
//! - **Debug-only work** (`SM_DEBUG_CODE`, `SM_DBG_WARN`, `bReportProb` messages, the
//!   unused `AreCoincidentMaybe` angle check) is dropped; the angle is still computed.
//! - **Topology members.** `SmEdge::GetCurve` / `GetInterval` / `IsConnectedTo`,
//!   `SmVertex::GetPoint` / `IsConnectedTo` and the edge tolerances of
//!   `SmTol::GetXSectTol3d(obj, obj)` are the ported ones (units `topology.edge`,
//!   `topology.vertex`), reached through [`ClassGeometry::topology_entity`]; a handle whose
//!   adapter lacks that hook keeps the earlier [`SolidError::Unported`] deferral, and a
//!   connection target in another B-rep is connected to nothing. `IsConnectedTo(NULL)` is
//!   `TRUE` before any member is read, as upstream. The edits of `sm_SetDoFilletingGeometry`
//!   (`SmVertex::SetPoint`, `SmEdge::SetCurve`) on the mutable path ([`set_do_filleting_geometry_mut`])
//!   update the B-rep entities directly; the read-only path ([`set_do_filleting_geometry`]) returns
//!   [`SolidError::Unported`].
//! - **Face classifiers.** `SmFace::EdgeCurveOnClassify` / `Point3DClassify`
//!   ([`crate::query::face::p1`]) run on the B-rep and face that the adapter resolves
//!   the face handle to. Upstream's members are `const` but may add UV trim curves and
//!   trimmed surface caches to the B-rep.
//!   [`CurveClassification::classify_face_interval_mut`] (a [`ClassGeometryMut`]) runs
//!   them on that B-rep itself, so those additions stay, in upstream's order.
//!   **Deviation (#614, kept):** the read-only
//!   [`CurveClassification::classify_face_interval`] runs them on a copy of the B-rep,
//!   so their additions are discarded. A handle the adapter cannot resolve keeps the
//!   [`SolidError::Unported`] dispatch-gap deferral. An edge of another B-rep has no
//!   use on the face: not inside, as upstream's use walk finds. **Cache history:** a
//!   face query on the mutable path may build the face surface's trimmed surface cache
//!   with the face (`smsurf_GetSurfaceCache`), whose UV trim curves raise vertex and
//!   edge tolerances, or reuse the one the surface already holds (made earlier, with or
//!   without the face). The surface's cache slot keeps that history
//!   ([`crate::query::face::p2::face_surface_cache`]), so the query does what upstream
//!   does and the raised tolerances stay on the B-rep (finding "trimmed
//!   surface cache history: tolerance-growth deferral removed").
//! - **`SmFace::FindVertexSector`** runs on the mutable path only; the read-only
//!   path returns [`SolidError::Unported`] (`topology.face_p4`).
//! - **`SmFace::PointClassify`** ([`crate::query::face::p2::point_classify`]) runs on
//!   the resolved B-rep on the mutable path, so the UV trim curves its loop walk makes
//!   stay there. The read-only path runs the same classification over the unchanged
//!   topology ([`crate::query::face::p2::point_classify_prepared`], no copy): a loop
//!   walk that needs a UV trim curve made returns [`SolidError::Unported`].
//! - **Callees in units not ported yet** return [`SolidError::Unported`]: the topology
//!   zone tolerances of point classifications (through `intersect.point_class`).
//! - **`HasNearMisses`** measures a vertex end's gap across the curve within surface 1
//!   when the classification has a surface 1 and a UV curve 1: upstream counts the
//!   whole gap (or, with `bInSurfaceGaps`, its part in the tangent plane), so two seams
//!   ending 1e-8 apart along the seam read as a near miss. A coincident edge's gap is
//!   counted as upstream. A vertex that ends a coincident edge lying on the curve (the
//!   seam's own edge) is that edge's end, so its gap across the curve is bounded by the
//!   vertex's tolerance, not by the fixed `1000 * SM_EFF_ZERO`: a near miss only past the
//!   tolerance. This applies at a shared interval boundary from either side of
//!   its coincident edge. Whole-definition control-polygon strip bounds or native
//!   derivative enclosures establish actual 3D across-seam coincidence. UV identity
//!   only locates the comparison; samples cannot grant relief.
//!   A cut wall whose seam edge ends on a body edge 1e-7 to 1e-5 across the
//!   seam (the cut's sketch circle that far off the edge) read as a near miss; its loop
//!   closes at the vertex within tolerance, and no sliver lies beside the seam. The
//!   tolerance is withheld where another edge at the vertex runs beside the seam and
//!   bounds a face with one of the seam's own edges (a sliver); an edge beside it on
//!   other faces, the tip of another hole touching the wall along the seam (#9216), does
//!   not withhold it.
//! - **Recursion.** None.
pub use ::solidcore_geometry::intersect::curve_class::p7::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::blend::fillet_section::certificate::{
    curve_derivs_over, nurbs_partials_over_box, NurbsCurve,
};
use crate::blend::fillet_section::interval::Ivl;
use crate::blend::fillet_section::station::{span, Nurbs};
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::curve::native_affine::{exact_four_products_zero, of_line};
use crate::error::intersect::IntersectFailure;
use crate::error::{ignored, EntityRef, Result, SolidError};
use crate::geom::expansion;
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, Solution, SolutionObject, SolutionType};
use crate::geom::tol::{eff_zero_ang_rad, scaled_zero, xsect_tol_3d_from_zones, ScaledZero};
use crate::intersect::curve_class::p3::{curve_is_degenerate, straight_run_on_line};
use crate::intersect::curve_class::p5::ClassGeometryMut;
use crate::intersect::point_class::{
    object_zone_tol_3d, ClassGeometry, ClassObject, ClassObjectKind, PointClassType,
    PointClassification, Precedence,
};
use crate::kernel::Kernel;
use crate::math::{max2, min2, Point2, Point3, Vec3, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::query::face::p1 as qf1;
use crate::query::face::p2 as qf2;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{edge, vertex, Brep, EdgeId, FaceId, VertexId};

use super::p1::{
    get_curve_curve_angle, missing_defect, src_zone_tol_3d_of,
    xsect_tol_2d_or_3d_for_classify_pair, CurveClassification, CurveInterval, IntervalPosition,
    TouchData, PC_NO_OBJECT,
};
const OP_PARTIAL: &str = "intersect::curve_class::p7::test_for_partial_coincident_edges";

/// How many roundings of a solve onto a seam a vertex may lie off the seam and still be
/// on it, for [`CurveClassification::has_near_misses`]: the surface intersector solves a
/// seam crossing to `SM_EFF_ZERO * (1 + size)` (`root_beside_seam`), and a vertex placed
/// so lies off the seam by that rounding times the crossing's conditioning. Two crossing
/// cylinders of radius 2000 to 5000 at a sine of 0.8 put their vertices 1.12 roundings
/// off; 16 leaves a margin of 14 over that, and keeps a real offset of a part's size
/// (a cut 2e-5 beside a seam 2e5 from the origin) a near miss.
const SOLVED_SEAM_ROUNDINGS: f64 = 16.0;

/// The vertices met by the classification curve and their curve parameters
/// (`FindVertexObjects`' `rVertices`, `pOptClassifyParams`; the count is
/// `vertices.len()`).
#[derive(Debug, Clone, PartialEq)]
pub struct VertexObjects<O> {
    /// The vertices, without repeats.
    pub vertices: Vec<O>,
    /// The curve parameter of every vertex end met (one per end, so repeats of a vertex
    /// add parameters).
    pub params: Vec<f64>,
}

/// The result of [`CurveClassification::test_for_partial_coincident_edges`]
/// (`rdMaxPartialCoinGap`, `rpNewCurveToTest`).
#[derive(Debug, Clone, Default)]
pub struct PartialCoincidence {
    /// The largest gap at the ends of the coincident range; `0.0` for none.
    pub max_partial_coin_gap: f64,
    /// A copy of the edge curve trimmed to the coincident range, when the curve is
    /// partially coincident to an edge.
    pub new_curve_to_test: Option<BSplineCurve>,
}

/// A solution object naming nothing (the coincidence checks here pass no objects).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NoObject;

impl SolutionObject for NoObject {
    fn kind(&self) -> ObjectKind {
        ObjectKind::Curve
    }
}

/// Methods of [`CurveClassification`] that need more than its own crate has.
pub trait CurveClassificationInBrep8<O: ClassObject>: Sized {
    fn find_vertex_objects(
        &self,
        geometry: &impl ClassGeometry<O>,
        connected_target: Option<O>,
    ) -> Result<VertexObjects<O>>;
    fn find_edge_objects(
        &self,
        geometry: &impl ClassGeometry<O>,
        connected_target: Option<O>,
        work_flag: u64,
    ) -> Result<Vec<O>>;
    fn is_crossed_by_edge(&self, geometry: &impl ClassGeometry<O>) -> Result<bool>;
    fn is_crossed_by_edge_unless(
        &self,
        geometry: &impl ClassGeometry<O>,
        separated: impl FnMut(Option<O>) -> Result<bool>,
    ) -> Result<bool>;
    fn has_near_misses(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        in_surface_gaps: bool,
    ) -> Result<bool>;
    fn coincident_span_lies_on_curve(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        interval: &CurveInterval<O>,
        threshold: f64,
    ) -> Result<Option<bool>>;
    #[allow(clippy::too_many_arguments)]
    fn seam_ends_at_neighbor(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pc: &PointClassification<O>,
        span: &CurveInterval<O>,
        t: f64,
        threshold: f64,
    ) -> Result<bool>;
    fn edge_runs_beside(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pc: &PointClassification<O>,
    ) -> Result<bool>;
    #[allow(clippy::too_many_arguments)]
    fn gap_across_curve(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pc: &PointClassification<O>,
        t: f64,
        end: bool,
        surface: &Surface,
    ) -> Result<Option<(f64, f64)>>;
    #[allow(clippy::too_many_arguments)]
    fn classify_face_interval_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        index: usize,
        do_point_classify: bool,
        face: O,
        old_face: Option<O>,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<()>;
    fn test_for_partial_coincident_edges(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        other: &Self,
    ) -> Result<PartialCoincidence>;
}

impl<O: ClassObject> CurveClassificationInBrep8<O> for CurveClassification<O> {
    /// The vertices the classification curve meets (`FindVertexObjects`; upstream
    /// default `pOptConnectedTarget = NULL`): the first start and every interval end
    /// classified to a vertex connected to `connected_target` (any, for `None`).
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an empty classification;
    /// [`SolidError::Unported`] for a vertex (`SmVertex::IsConnectedTo`, unit
    /// `topology.vertex`).
    fn find_vertex_objects(
        &self,
        geometry: &impl ClassGeometry<O>,
        connected_target: Option<O>,
    ) -> Result<VertexObjects<O>> {
        // init output
        let mut out = VertexObjects {
            vertices: Vec::new(),
            params: Vec::new(),
        };

        // locals
        let first = self.at(0).map_err(|_| empty_classification(OP_GEOM))?;

        // for the first CurveInterval Start - add any VertexObject
        if let Some(v) = first.start.vertex_object() {
            if vertex_is_connected_to(geometry, v, connected_target)? {
                out.vertices.push(v);
                out.params.push(first.interval.min());
            }
        }

        // for every interval
        for ivl in self.intervals() {
            if let Some(v) = ivl.end.vertex_object() {
                if vertex_is_connected_to(geometry, v, connected_target)? {
                    if !out.vertices.contains(&v) {
                        out.vertices.push(v);
                    }
                    out.params.push(ivl.interval.max());
                }
            }
        }

        Ok(out)
    }

    /// The edges the classification curve meets (`FindEdgeObjects`; upstream defaults
    /// `pOptConnectedTarget = NULL`, `lWorkFlag = 3`): with bit 1 of `work_flag` the
    /// edges an interval is coincident with, with bit 2 the edges crossed at an
    /// interval end not next to a coincident interval; only edges connected to
    /// `connected_target` (any, for `None`), each once.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an empty classification;
    /// [`SolidError::Unported`] for an edge tested for connection
    /// (`SmEdge::IsConnectedTo`, unit `topology.edge`).
    fn find_edge_objects(
        &self,
        geometry: &impl ClassGeometry<O>,
        connected_target: Option<O>,
        work_flag: u64,
    ) -> Result<Vec<O>> {
        // init output
        let mut edges: Vec<O> = Vec::new();

        // locals
        let get_coins = work_flag & 1 != 0;
        let get_xsects = work_flag & 2 != 0;
        let first = self.at(0).map_err(|_| empty_classification(OP_GEOM))?;
        let start_edge = first.start.edge_object();
        let mut mid_edge = first.mid.edge_object();
        let mut mid_edge_next = mid_edge;

        // for the first CurveInterval Start - add any XSecting EdgeObject
        if get_xsects {
            if let Some(e) = start_edge {
                if edge_is_connected_to(geometry, e, connected_target)? && mid_edge.is_none() {
                    edges.push(e);
                }
            }
        }

        // for every interval - add Mid and End Edges as appropriate
        let size = self.size();
        for ii in 0..size {
            mid_edge = mid_edge_next;
            let end_edge = self.at(ii)?.end.edge_object();
            mid_edge_next = if ii < size - 1 {
                self.at(ii + 1)?.mid.edge_object()
            } else {
                None
            };

            // when asked and appropriate - add Coincident mid edges
            if get_coins {
                if let Some(e) = mid_edge {
                    if edge_is_connected_to(geometry, e, connected_target)? && !edges.contains(&e) {
                        edges.push(e);
                    }
                }
            }

            // when asked and appropriate - add XSecting end edges
            if get_xsects {
                if let Some(e) = end_edge {
                    if edge_is_connected_to(geometry, e, connected_target)?
                        && mid_edge.is_none()
                        && mid_edge_next.is_none()
                        && !edges.contains(&e)
                    {
                        edges.push(e);
                    }
                }
            }
        }

        Ok(edges)
    }

    /// Whether an edge crosses the classification curve (`IsCrossedByEdge`): an
    /// interval end on an edge, away from the edge's ends, where neither the interval
    /// nor its neighbour on that side is coincident with the edge.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] for an interval end on an edge (`SmEdge::GetInterval`,
    /// unit `topology.edge`).
    fn is_crossed_by_edge(&self, geometry: &impl ClassGeometry<O>) -> Result<bool> {
        self.is_crossed_by_edge_unless(geometry, |_| Ok(false))
    }

    /// The same topological crossing candidates, excluding only edges for which the
    /// caller proves geometric separation from the classification curve.
    ///
    /// # Errors
    /// Those of the edge intervals and the separation proof.
    fn is_crossed_by_edge_unless(
        &self,
        geometry: &impl ClassGeometry<O>,
        mut separated: impl FnMut(Option<O>) -> Result<bool>,
    ) -> Result<bool> {
        let size = self.size();

        // for every classification interval
        for ii in 0..size {
            let ivl = self.at(ii)?;

            // When interval starts on an EDGE
            if ivl.start.point_class() == PointClassType::Edge {
                let t = ivl.start.t_param();
                let edge = ivl.start.edge_object();
                let edge_ivl = edge_interval(geometry, edge)?;
                let sz = t.scaled_zero();

                // not crossing when XSection happens at bndry of pEdge Interval
                if edge_ivl.is_value_on_boundary(t, sz).0 {
                    continue;
                }

                // not crossing if pEdge is coincident with Classification Curve
                if ivl.mid.point_class() == PointClassType::Edge && edge == ivl.mid.edge_object() {
                    continue;
                }

                // not crossing if previous CrvIvl is coincident with this Edge
                if ii > 0 {
                    let prev = self.at(ii - 1)?;
                    if prev.end.point_class() == PointClassType::Edge
                        && prev.end.edge_object() == edge
                        && prev.mid.point_class() == PointClassType::Edge
                        && prev.mid.edge_object() == edge
                    {
                        continue;
                    }
                }

                // an Edge was found crossing the Classification Curve
                if !separated(edge)? {
                    return Ok(true);
                }
            }

            // When Interval ends on an Edge
            if ivl.end.point_class() == PointClassType::Edge {
                let t = ivl.end.t_param();
                let edge = ivl.end.edge_object();
                let edge_ivl = edge_interval(geometry, edge)?;
                let sz = t.scaled_zero();

                // not crossing if the intersection happens at boundary of the pEdge Interval
                if edge_ivl.is_value_on_boundary(t, sz).0 {
                    continue;
                }

                // not crossing if pEdge is coincident with Classification Curve
                if ivl.mid.point_class() == PointClassType::Edge && edge == ivl.mid.edge_object() {
                    continue;
                }

                // not crossing if next CrvIvl is coincident with this Edge
                if ii < size - 1 {
                    let next = self.at(ii + 1)?;
                    if next.start.point_class() == PointClassType::Edge
                        && next.start.edge_object() == edge
                        && next.mid.point_class() == PointClassType::Edge
                        && next.mid.edge_object() == edge
                    {
                        continue;
                    }
                }

                // an Edge was found crossing the Classification Curve
                if !separated(edge)? {
                    return Ok(true);
                }
            }
        }

        Ok(false)
    }

    /// Whether a vertex end or a coincident edge is only a near miss of the curve
    /// (`HasNearMisses`; upstream default `bInSurfaceGaps = FALSE`): its gap is at
    /// least `1000 * SM_EFF_ZERO`, measured within the surface-1 tangent plane with
    /// `in_surface_gaps` and a surface 1 (see [`PointClassification::gap_3d`]). A vertex
    /// end that far off is measured again across the curve within surface 1, when the
    /// classification has a surface 1 and a UV curve 1 on it ([`Self::gap_across_curve`]),
    /// and is a near miss only when that gap reaches the threshold too, at least the
    /// rounding of a solve onto the seam at the vertex's size (`SOLVED_SEAM_ROUNDINGS`,
    /// within the vertex's zone tolerance): an offset along
    /// the curve or off the surface leaves no sliver beside the curve (deviation, see the
    /// file header). A coincident edge's gap is counted as upstream.
    ///
    /// # Errors
    ///
    /// Those of [`PointClassification::gap_3d`] with a surface;
    /// [`SolidError::InvalidInput`] for an unresolved surface handle with
    /// `in_surface_gaps`; [`SolidError::Unported`] and cancellation from
    /// [`Self::gap_across_curve`].
    fn has_near_misses(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        in_surface_gaps: bool,
    ) -> Result<bool> {
        // locals
        let surface = if in_surface_gaps {
            self.surface1_geometry(geometry)?
        } else {
            None
        };
        let near_miss_dist_3d = EFF_ZERO * 1000.0;
        // Only a potentially missed vertex needs the whole-span evidence for
        // its own-edge tolerance; ordinary endpoints require no extra drops.
        let vertex_misses = |pc: &PointClassification<O>,
                             t: f64,
                             end: bool,
                             own: Option<&CurveInterval<O>>|
         -> Result<bool> {
            if pc.point_class() != PointClassType::Vertex
                || pc.gap_3d(k, geometry, surface)? < near_miss_dist_3d
            {
                return Ok(false);
            }
            let across = match self.surface1().and_then(|s| geometry.surface(s)) {
                Some(s) => self.gap_across_curve(k, geometry, pc, t, end, s)?,
                None => None,
            };
            // a vertex the surface intersector solved onto the seam is off it by its
            // solve's rounding, `SM_EFF_ZERO` times `1 + size`, times the crossing's
            // conditioning; a large part's vertex is no nearer a miss for that. Past the
            // fixed floor the floor is `SOLVED_SEAM_ROUNDINGS` of those roundings at the
            // vertex's size (`max(1, size)`: nothing changes below unit size), never past
            // the vertex's zone tolerance
            let mut floor = near_miss_dist_3d;
            if let Some((_, size)) = across {
                let solved = SOLVED_SEAM_ROUNDINGS * EFF_ZERO * max2(1.0, size);
                if solved > floor {
                    floor = max2(
                        floor,
                        min2(solved, object_zone_tol_3d(k, geometry, pc.object())?),
                    );
                }
            }
            if across.is_some_and(|(gap, _)| gap < floor) {
                return Ok(false);
            }
            // A shared classification boundary is the same vertex from
            // either neighboring interval. Its coincident edge may be on
            // the other side of the interval being visited.
            // The interval's own coincident edge keeps the relief it had unless its
            // control polygon provably leaves the strip beside the seam; a shared
            // boundary's other side is relieved only by the whole-definition proof.
            let own_proof = match own {
                Some(ivl) => {
                    self.coincident_span_lies_on_curve(k, geometry, ivl, near_miss_dist_3d)?
                }
                None => None,
            };
            let mut on_curve = own.is_some() && own_proof != Some(false);
            let mut proved_span = own.filter(|_| own_proof == Some(true));
            if !on_curve && pc.object().is_some() {
                for adjacent in self.intervals() {
                    let shared_start =
                        adjacent.interval.min() == t && adjacent.start.object() == pc.object();
                    let shared_end =
                        adjacent.interval.max() == t && adjacent.end.object() == pc.object();
                    if (shared_start || shared_end)
                        && adjacent.mid.point_class() == PointClassType::Edge
                        && adjacent.mid.gap_3d(k, geometry, surface)? < near_miss_dist_3d
                        && self.coincident_span_lies_on_curve(
                            k,
                            geometry,
                            adjacent,
                            near_miss_dist_3d,
                        )? == Some(true)
                    {
                        on_curve = true;
                        proved_span = Some(adjacent);
                        break;
                    }
                }
            }
            if let Some(span) = proved_span {
                if self.seam_ends_at_neighbor(k, geometry, pc, span, t, near_miss_dist_3d)? {
                    return Ok(false);
                }
            }
            let threshold = if on_curve && !self.edge_runs_beside(k, geometry, pc)? {
                max2(floor, object_zone_tol_3d(k, geometry, pc.object())?)
            } else {
                floor
            };
            Ok(across.is_none_or(|(gap, _)| gap >= threshold))
        };

        for ivl in self.intervals() {
            let mid = &ivl.mid;
            let coincident = mid.point_class() == PointClassType::Edge;
            let beside = coincident && mid.gap_3d(k, geometry, surface)? >= near_miss_dist_3d;
            let own = (coincident && !beside).then_some(ivl);
            if vertex_misses(&ivl.start, ivl.interval.min(), false, own)?
                || beside
                || vertex_misses(&ivl.end, ivl.interval.max(), true, own)?
            {
                return Ok(true);
            }
        }

        Ok(false)
    }

    /// Proves coincidence over the entire native edge definition, not at stations.
    /// A positive-weight rational B-spline is a convex combination of its Euclidean
    /// control points. Thus a strip containing every control point contains the
    /// whole curve, regardless of degree, knot spacing or a bow between samples.
    /// On a plane with an affine source the across-seam direction is constant;
    /// `native_curve_in_strip` encloses its projection with outward arithmetic.
    /// On a curved surface, an exact constant UV coordinate of every trim control
    /// proves that the represented edge lies on the same isoparametric support as
    /// the seam. A derivative remainder must additionally bound the actual stored
    /// 3D edge's across-seam separation over every native knot span. This uses the
    /// same native surface definition, never a cached approximation. Unproved
    /// definitions receive no endpoint tolerance relief. `Some(false)` means a control
    /// point of the edge provably lies beyond the strip; `None` means no proof either way.
    fn coincident_span_lies_on_curve(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        interval: &CurveInterval<O>,
        threshold: f64,
    ) -> Result<Option<bool>> {
        let (Some(curve), Some(surface), Some(object)) = (
            self.curve().and_then(|c| geometry.curve(c)),
            self.surface1().and_then(|s| geometry.surface(s)),
            interval.mid.object(),
        ) else {
            return Ok(None);
        };
        let (other, domain) = if let Some((b, EntityRef::Edge(e))) =
            geometry.topology_entity(object)
        {
            let edge = b.edge(e)?;
            let Some(other) = edge.curve.as_ref() else {
                return Ok(None);
            };
            // Identity is a proof even for definitions with no polynomial form.
            if std::ptr::eq(curve, other) {
                return Ok(Some(true));
            }
            match curve.kind() {
                CurveKind::CrvOnSurf(source) if same_native_surface(source.surface(), surface) => {
                    for eu in &edge.edgeuses {
                        let on_surface = crate::topology::edgeuse::p1::face(b, *eu)?
                            .and_then(|f| b.face(f).ok())
                            .and_then(|f| f.surface.as_ref())
                            .is_some_and(|s| std::ptr::eq(s, surface));
                        if !on_surface {
                            continue;
                        }
                        let Some(trim) = b.edgeuse(*eu)?.uv_trim_curve.as_ref() else {
                            continue;
                        };
                        if native_edge_on_iso(
                            k,
                            surface,
                            source.uv_curve(),
                            other,
                            trim,
                            edge.interval,
                            threshold,
                        )? {
                            return Ok(Some(true));
                        }
                    }
                }
                _ => {}
            }
            (other, edge.interval)
        } else {
            let Some(other) = geometry.curve(object) else {
                return Ok(None);
            };
            (other, other.natural_interval())
        };
        if surface.procedural_definition().is_some() {
            return Ok(None);
        }
        k.check_cancelled(OP_GEOM)?;
        let (origin, across) = match surface.kind() {
            SurfaceKind::Plane(plane) => {
                let Some(line) = of_line(curve, interval.interval) else {
                    return Ok(None);
                };
                let (origin, tangent) = line.jet_over(Ivl::from(interval.interval.min()));
                let axes = plane.position();
                let normal =
                    interval_cross(interval_point(axes.x_axis()), interval_point(axes.y_axis()));
                (origin, interval_cross(normal, tangent))
            }
            SurfaceKind::Cone(_) => {
                let Some(uv_curve) = self.uv_curve1().and_then(|c| geometry.curve(c)) else {
                    return Ok(None);
                };
                let Some(frame) = ruling_frame(k, curve, uv_curve, surface, interval.interval)?
                else {
                    return Ok(None);
                };
                frame
            }
            _ => return Ok(None),
        };
        Ok(native_curve_in_strip(
            other, domain, origin, across, threshold,
        ))
    }

    /// A tolerance classification at a seam's end may pick the nearby endpoint
    /// of another face's seam. The short boundary edge joining the two splits
    /// the same material boundary at both seams. Use the certified seam span's
    /// actual endpoint if it lies at this parameter, the candidate does not
    /// end that span, and their connecting edge bounds both seam faces.
    #[allow(clippy::too_many_arguments)]
    fn seam_ends_at_neighbor(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pc: &PointClassification<O>,
        span: &CurveInterval<O>,
        t: f64,
        threshold: f64,
    ) -> Result<bool> {
        let (Some((b, EntityRef::Vertex(v))), Some((other_b, EntityRef::Edge(seam))), Some(curve)) = (
            pc.object().and_then(|o| geometry.topology_entity(o)),
            span.mid.object().and_then(|o| geometry.topology_entity(o)),
            self.curve().and_then(|o| geometry.curve(o)),
        ) else {
            return Ok(false);
        };
        if !std::ptr::eq(b, other_b) {
            return Ok(false);
        }
        let [start, end] = [edge::start_vertex(b, seam)?, edge::end_vertex(b, seam)?];
        if start == Some(v) || end == Some(v) {
            return Ok(false);
        }
        let faces = edge::faces(b, seam, None)?;
        let &[face] = faces.as_slice() else {
            return Ok(false);
        };
        if !edge::face_on_both_sides(b, seam, face)? {
            return Ok(false);
        }
        let Some(at) = ignored(curve.evaluate_point(k, t))? else {
            return Ok(false);
        };
        let incident = vertex::edges(b, v, None)?;
        for &bridge in &incident {
            let Some(neighbor) = edge::other_vertex(b, bridge, Some(v))? else {
                continue;
            };
            let on_seam = b.vertex(neighbor)?.point.distance(at) < threshold;
            if !on_seam || ![start, end].contains(&Some(neighbor)) {
                continue;
            }
            let bridge_faces = edge::faces(b, bridge, None)?;
            let across = match *bridge_faces.as_slice() {
                [first, second] if first == face => second,
                [first, second] if second == face => first,
                _ => continue,
            };
            for &e in &incident {
                if edge::face_on_both_sides(b, e, across)? {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    /// Whether an edge at the vertex end `pc` other than the curve's own edges runs beside
    /// the curve: its middle within the vertex's tolerance of the curve, and it bounds a
    /// face that one of the curve's own edges bounds too. Such an edge and the curve bound a
    /// sliver (a face between them a tolerance wide, which has the curve's edge on its
    /// boundary), where an edge that leaves the vertex across the curve makes a corner. An
    /// edge beside the curve on faces none of the curve's edges bound (the tip of another
    /// hole's wall touching the face's wall along the seam, #9216) bounds no such face.
    /// Where the own edges' faces cannot be resolved, every edge beside counts. `false`
    /// where the vertex, its edges or the curve cannot be resolved, or a drop fails.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] and cancellation from the evaluations and the drop; any
    /// other failure counts as no edge beside.
    fn edge_runs_beside(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pc: &PointClassification<O>,
    ) -> Result<bool> {
        let (Some((b, EntityRef::Vertex(v))), Some(curve)) = (
            pc.object().and_then(|o| geometry.topology_entity(o)),
            self.curve().and_then(|c| geometry.curve(c)),
        ) else {
            return Ok(false);
        };
        let (Some(first), Some(last)) = (self.intervals().first(), self.intervals().last()) else {
            return Ok(false);
        };
        let span = Extent1d::from_min_max(first.interval.min(), last.interval.max());
        let tolerance = object_zone_tol_3d(k, geometry, pc.object())?;
        // the curve's own edges: those coincident with it
        let own: Vec<_> = self
            .intervals()
            .iter()
            .filter(|i| i.mid.point_class() == PointClassType::Edge)
            .filter_map(|i| i.mid.object().and_then(|o| geometry.topology_entity(o)))
            .filter_map(|(_, e)| match e {
                EntityRef::Edge(e) => Some(e),
                _ => None,
            })
            .collect();
        // the faces an edge bounds (none where one cannot be resolved)
        let faces_of = |e: EdgeId| -> Result<Vec<FaceId>> {
            let Ok(edge) = b.edge(e) else {
                return Ok(Vec::new());
            };
            let mut faces = Vec::new();
            for eu in &edge.edgeuses {
                if let Some(Some(f)) = ignored(crate::topology::edgeuse::p1::face(b, *eu))? {
                    faces.push(f);
                }
            }
            Ok(faces)
        };
        let mut own_faces = Vec::new();
        for &e in &own {
            own_faces.extend(faces_of(e)?);
        }
        let Some(edges) = ignored(vertex::edges(b, v, None))? else {
            return Ok(false);
        };
        for e in edges.into_iter().filter(|e| !own.contains(e)) {
            if !own_faces.is_empty() && !faces_of(e)?.iter().any(|f| own_faces.contains(f)) {
                continue;
            }
            let Ok(edge) = b.edge(e) else { continue };
            let Some(other) = edge.curve.as_ref() else {
                continue;
            };
            let Some(middle) = ignored(other.evaluate_point(k, edge.interval.mid()))? else {
                continue;
            };
            let Some(dropped) = ignored(curve.drop_point(
                k,
                &span,
                middle,
                None,
                tolerance,
                None,
                SolverOperation::Minimize,
            ))?
            else {
                continue;
            };
            if dropped.success && dropped.distance <= tolerance {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// The gap of the vertex end `pc` at curve parameter `t` (the interval's end with
    /// `end`, its start without) across the curve within `surface`: the component of the
    /// vertex's offset from `C(t)` along `n × C'(t)`, `n` the surface normal at the UV
    /// curve 1's point, which shares the curve's parameter (the seam's `CrvOnSurf` and
    /// its UV curve), with the vertex's size (its largest coordinate). The tangent is the
    /// interval's own, from its side of `t`. `None`
    /// where that direction is not available: no curve or UV curve 1, a vanishing
    /// tangent or normal, or an evaluation that fails.
    ///
    /// # Errors
    ///
    /// [`SolidError::Unported`] and cancellation from the evaluations; any other failure
    /// is `None`.
    #[allow(clippy::too_many_arguments)]
    fn gap_across_curve(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        pc: &PointClassification<O>,
        t: f64,
        end: bool,
        surface: &Surface,
    ) -> Result<Option<(f64, f64)>> {
        let (Some(curve), Some(uv_curve)) = (
            self.curve().and_then(|c| geometry.curve(c)),
            self.uv_curve1().and_then(|c| geometry.curve(c)),
        ) else {
            return Ok(None);
        };
        let Some(derivs) = ignored(curve.evaluate(k, t, 1, end, false))? else {
            return Ok(None);
        };
        let (Some(&point), Some(&tangent)) = (derivs.first(), derivs.get(1)) else {
            return Ok(None);
        };
        let Some(uv) = ignored(uv_curve.evaluate_point(k, t))? else {
            return Ok(None);
        };
        let uv = Point2::new(uv.x, uv.y);
        let Some(normal) = ignored(surface.evaluate_normal(k, uv, Side::Left, Side::Left))? else {
            return Ok(None);
        };
        let Ok(across) = normal.cross(tangent).unitize() else {
            return Ok(None);
        };
        let Some(vertex) = ignored(pc.find_obj_point_3d(k, geometry))? else {
            return Ok(None);
        };
        Ok(Some((
            (vertex - point).dot(across).abs(),
            vertex.max_dimension(),
        )))
    }

    /// [`CurveClassification::classify_face_interval`] with mutable access to the
    /// B-rep behind the face handle: the face queries (`SmFace::EdgeCurveOnClassify`,
    /// `Point3DClassify`, `FindVertexSector`, `PointClassify`) run on the B-rep that
    /// [`ClassGeometryMut::topology_entity_mut`] resolves the face handle to, so the
    /// UV trim curves and caches they make stay there, as upstream's `const` members
    /// leave them on the face's B-rep.
    ///
    /// # Errors
    ///
    /// Those of [`CurveClassification::classify_face_interval`]; a face handle that
    /// resolves read-only but not mutably keeps the read-only path's behaviour.
    #[allow(clippy::too_many_arguments)] // upstream's arguments
    fn classify_face_interval_mut(
        &mut self,
        k: &Kernel,
        geometry: &mut impl ClassGeometryMut<O>,
        index: usize,
        do_point_classify: bool,
        face: O,
        old_face: Option<O>,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<()> {
        self.classify_face_interval_with(
            k,
            &mut Mutable(geometry),
            index,
            do_point_classify,
            face,
            old_face,
            uv_space_okay,
            face_index,
        )
    }

    /// Whether the classification and its partner `other` (`self` again to check one)
    /// are only partially coincident with an edge (`TestForPartialCoincidentEdges`):
    /// their first (or last) intervals lie on edges without starting (ending) on a
    /// vertex, or the single interval runs between vertices at one end pair only, and
    /// the two edges have a coincident range. The result then holds the largest gap at
    /// the range ends and a copy of the edge curve trimmed to the range; otherwise
    /// (empty classifications, a closed curve, complete coincidence) gap `0` and no
    /// curve.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] for an unresolved curve handle or a coincident
    /// edge curve that is not a B-spline; those of [`Curve::is_closed`] and the
    /// coincidence checks; [`SolidError::Unported`] where edges are examined (unit
    /// `topology.edge`).
    fn test_for_partial_coincident_edges(
        &self,
        k: &Kernel,
        geometry: &impl ClassGeometry<O>,
        other: &Self,
    ) -> Result<PartialCoincidence> {
        // init output
        let none = PartialCoincidence::default();
        let src_zone_tol_3d = src_zone_tol_3d_of(k, Some(self));
        let xsect_tol_3d = xsect_tol_3d_from_zones(k, src_zone_tol_3d, src_zone_tol_3d);

        // no work - one of the classifications has no segments
        if self.size() == 0 || other.size() == 0 {
            return Ok(none);
        }

        // no work - closed curve
        let curve = match self.curve() {
            Some(c) => Some(geometry.curve(c).ok_or(SolidError::invalid_input(
                OP_PARTIAL,
                "unresolved curve handle",
            ))?),
            None => None,
        };
        if tol_is_closed_curve(k, curve, xsect_tol_3d)? {
            return Ok(none);
        }

        // First check initial interval for edge coincidence that does not start on a
        // vertex.
        {
            let ivl = self.at(0)?;
            let o_ivl = other.at(0)?;
            if ivl.mid.point_class() == PointClassType::Edge
                && o_ivl.mid.point_class() == PointClassType::Edge
            {
                let vert_on_start = ivl.start.point_class() == PointClassType::Vertex
                    || o_ivl.start.point_class() == PointClassType::Vertex;
                if !vert_on_start {
                    if let Some(found) =
                        partial_coincidence(k, geometry, &ivl.mid, &o_ivl.mid, CoinCheck::Range)?
                    {
                        return Ok(found);
                    }
                }
            }
        }

        // Second, check last interval for edge coincidence that does not end on a
        // vertex.
        {
            let ivl = self.at(self.size() - 1)?;
            let o_ivl = other.at(other.size() - 1)?;
            if ivl.mid.point_class() == PointClassType::Edge
                && o_ivl.mid.point_class() == PointClassType::Edge
            {
                let vert_on_end = ivl.end.point_class() == PointClassType::Vertex
                    || o_ivl.end.point_class() == PointClassType::Vertex;
                if !vert_on_end {
                    if let Some(found) =
                        partial_coincidence(k, geometry, &ivl.mid, &o_ivl.mid, CoinCheck::Range)?
                    {
                        return Ok(found);
                    }
                }
            }
        }

        // when classification has just 1 segment
        if self.size() == 1 {
            let ivl = self.at(0)?;
            let o_ivl = other.at(0)?;

            if ivl.mid.point_class() == PointClassType::Edge
                && o_ivl.mid.point_class() == PointClassType::Edge
            {
                // remember if both segments start on a vertex (upstream tests this
                // interval's ends, then the other's)
                let coin1 = ivl.end.point_class() == PointClassType::Vertex
                    && ivl.start.point_class() == PointClassType::Vertex;
                let coin2 = o_ivl.start.point_class() == PointClassType::Vertex
                    && o_ivl.end.point_class() == PointClassType::Vertex;

                // both segments align to vertices - return no edge to check
                if coin1 && coin2 {
                    return Ok(none);
                }

                if coin1 {
                    if let Some(found) =
                        partial_coincidence(k, geometry, &ivl.mid, &o_ivl.mid, CoinCheck::Vertices)?
                    {
                        return Ok(found);
                    }
                }

                if coin2 {
                    if let Some(found) =
                        partial_coincidence(k, geometry, &ivl.mid, &o_ivl.mid, CoinCheck::Vertices)?
                    {
                        return Ok(found);
                    }
                }
            }
        }

        // all done
        Ok(none)
    }
}

/// [`set_do_filleting_geometry`] with mutable access to the B-rep behind the topology
/// handles: the vertex and edge modifications are applied directly to the entities.
///
/// # Errors
///
/// Those of [`set_do_filleting_geometry`].
pub fn set_do_filleting_geometry_mut<O: ClassObject>(
    k: &Kernel,
    geometry: &mut impl ClassGeometryMut<O>,
    index: usize,
    this: &CurveClassification<O>,
    other: Option<&CurveClassification<O>>,
    todo: u64,
) -> Result<()> {
    set_do_filleting_geometry_with(k, &mut Mutable(geometry), index, this, other, todo, false)
}

/// The linked-peer operation over actual mutable topology.
/// # Errors
/// The shared fillet geometry operation fails or lacks editing context.
pub(super) fn set_do_filleting_geometry_mut_linked<O: ClassObject>(
    k: &Kernel,
    geometry: &mut impl ClassGeometryMut<O>,
    index: usize,
    this: &CurveClassification<O>,
    other: &CurveClassification<O>,
    todo: u64,
) -> Result<()> {
    set_do_filleting_geometry_with(
        k,
        &mut Mutable(geometry),
        index,
        this,
        Some(other),
        todo,
        true,
    )
}

// ---- partial coincidence ---------------------------------------------------------------

/// Which return rule a coincidence block of `TestForPartialCoincidentEdges` follows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoinCheck {
    /// First / last interval: return the first coincident range.
    Range,
    /// Single interval between vertices at one end pair: stop at the first coincident
    /// range, reporting it only when its gap exceeds a third of the tolerance.
    Vertices,
}

/// One coincidence block of `TestForPartialCoincidentEdges` over the edges of two
/// interval interiors: `Some` to return (with or without a curve), `None` to go on.
fn partial_coincidence<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    mid: &PointClassification<O>,
    o_mid: &PointClassification<O>,
    check: CoinCheck,
) -> Result<Option<PartialCoincidence>> {
    let edge = mid
        .object()
        .ok_or_else(|| missing_defect(OP_PARTIAL, PC_NO_OBJECT))?;
    let o_edge = o_mid
        .object()
        .ok_or_else(|| missing_defect(OP_PARTIAL, PC_NO_OBJECT))?;
    let curve = edge_curve(geometry, edge)?;
    let o_curve = edge_curve(geometry, o_edge)?;
    let edge_ivl = edge_interval(geometry, Some(edge))?;
    let o_edge_ivl = edge_interval(geometry, Some(o_edge))?;
    let xsect_tol_3d = edge_pair_xsect_tol_3d(k, geometry, edge, o_edge)?;

    let coincide = |tol: f64| -> Result<Vec<Solution<NoObject>>> {
        Ok(curve
            .global_coincidence_checker(k, &edge_ivl, o_curve, &o_edge_ivl, tol, true, [None; 2])?
            .solutions)
    };

    // find coincident points and spans between the two segments with larger tol
    let mut solutions = coincide(3.0 * xsect_tol_3d)?;

    let mut i = 0;
    while i < solutions.len() {
        let Some(mut sol) = solutions.get(i).copied() else {
            break;
        };

        // skip points of coincidence
        if sol.solution_type != SolutionType::RangeOfValues {
            i += 1;
            continue;
        }

        // set maxTol to max deviation at coincident range end points
        let mut max_gap = max2(sol.start.solution_value, sol.end.solution_value);

        // when MaxGap is larger tol
        if max_gap > xsect_tol_3d {
            // check for coincidence with normal tolerance (into the same array:
            // rSol now reads the re-run's entry i, or keeps the old one)
            solutions = coincide(xsect_tol_3d)?;
            if let Some(s) = solutions.get(i) {
                sol = *s;
            }

            // when segments still have coincident regions
            if let Some(sol2) = solutions.first() {
                if sol2.solution_type == SolutionType::RangeOfValues {
                    max_gap = max2(sol.start.solution_value, sol.end.solution_value);
                }
            }
        }

        if check == CoinCheck::Vertices && max_gap <= xsect_tol_3d / 3.0 {
            return Ok(Some(PartialCoincidence::default()));
        }

        // return a copy of the edge curve trimmed to the coincident range
        // `new SmBSplineCurve(*pBSC)`: a line or conic is sliced to its B-spline part
        let bsc = as_b_spline(curve).ok_or(SolidError::invalid_input(
            OP_PARTIAL,
            "coincident edge curve is not a B-spline",
        ))?;
        let mut copy = bsc.clone();
        let mut coin_domain = Extent1d::from_min_max(
            sol.start.parameters.first().copied().unwrap_or(0.0),
            sol.end.parameters.first().copied().unwrap_or(0.0),
        );
        ignored(copy.trim(k, &mut coin_domain, TrimMode::Notify))?;

        return Ok(Some(PartialCoincidence {
            max_partial_coin_gap: max_gap,
            new_curve_to_test: Some(copy),
        }));
    }

    Ok(None)
}

// ---- helpers -----------------------------------------------------------------------------

/// `SM_CAST_PTR(SmBSplineCurve, ..)`: the B-spline (base) of the kinds derived from
/// `SmBSplineCurve` (`SmLine`, `SmEllipse`/`SmCircle`, `SmHyperbola`, `SmParabola`), `None`
/// for the others.
const fn as_b_spline(c: &Curve) -> Option<&BSplineCurve> {
    match c.kind() {
        CurveKind::BSpline(b) => Some(b),
        CurveKind::Line(l) => Some(l.base()),
        CurveKind::Ellipse(e) => Some(e.base()),
        CurveKind::Hyperbola(h) => Some(h.base()),
        CurveKind::Parabola(p) => Some(p.base()),
        CurveKind::Hermite(_)
        | CurveKind::Conic(_)
        | CurveKind::Projected(_)
        | CurveKind::Iso(_)
        | CurveKind::Offset(_)
        | CurveKind::CrvInVolume(_)
        | CurveKind::CrvOnSurf(_)
        | CurveKind::TangentField(_)
        | CurveKind::Composite(_) => None,
    }
}

/// `SmTol::IsClosed(const SmObject*, SmXSectTol3d*)` for a curve with the tolerance
/// given: closed over its natural interval; false for no curve.
fn tol_is_closed_curve(k: &Kernel, curve: Option<&Curve>, xsect_tol_3d: f64) -> Result<bool> {
    match curve {
        None => Ok(false),
        Some(c) => c.is_closed(k, &c.natural_interval(), xsect_tol_3d),
    }
}

/// The entity of connection target `target` in B-rep `b`; `None` for a target in
/// another B-rep, connected to nothing here.
fn connect_target<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    b: &Brep,
    target: O,
    upstream: &'static str,
    unit: &'static str,
) -> Result<Option<EntityRef>> {
    let (tb, e) = geometry
        .topology_entity(target)
        .ok_or_else(|| SolidError::unported(upstream, unit))?;
    Ok(std::ptr::eq(b, tb).then_some(e))
}

/// `SmEdge::IsConnectedTo`.
fn edge_is_connected_to<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    edge: O,
    target: Option<O>,
) -> Result<bool> {
    const UPSTREAM: &str = "SmEdge::IsConnectedTo";
    // no work - no Topo (IsConnectedTo(NULL) is TRUE before any member is read)
    let Some(target) = target else {
        return Ok(true);
    };
    let (b, e) = edge_of(geometry, edge, UPSTREAM)?;
    match connect_target(geometry, b, target, UPSTREAM, "topology.edge")? {
        Some(t) => edge::is_connected_to(b, e, Some(t)),
        None => Ok(false),
    }
}

/// `SmVertex::IsConnectedTo`.
fn vertex_is_connected_to<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    vertex: O,
    target: Option<O>,
) -> Result<bool> {
    const UPSTREAM: &str = "SmVertex::IsConnectedTo";
    // no work - no Topo (IsConnectedTo(NULL) is TRUE before any member is read)
    let Some(target) = target else {
        return Ok(true);
    };
    let (b, v) = vertex_of(geometry, vertex, UPSTREAM)?;
    match connect_target(geometry, b, target, UPSTREAM, "topology.vertex")? {
        Some(t) => vertex::is_connected_to(b, v, Some(t)),
        None => Ok(false),
    }
}

/// Not upstream (#21421, #31120): `point`, the fillet's vertex position that
/// [`set_do_filleting_geometry_with`] gives the body's vertex `v`, put on a seam of a face of
/// `v` when its point on that seam lies within the vertex's tolerance of `point` and
/// `1000 * EFF_ZERO` or more from it; otherwise `point` as it is. When `v` already sits on a
/// singular pole of a closed incident face (`vertex::poles_at`) and `point` leaves any of
/// those poles, `v`'s current pole position is kept unchanged instead of snapping off the pole
/// along the seam (which would expose an unedged seam stub). A `point` nearer the seam
/// than `1000 * EFF_ZERO` is on it as the seam check sees it, and keeps the incoming bits.
///
/// The seams are those `v` is on now (its point within `1000 * EFF_ZERO` of the face's seam,
/// `IsOnSeam`), so that taking the fillet's position does not move the vertex off a seam it
/// is on whenever that seam passes within the vertex's tolerance of the position. When it is on none, they are the seams of the edges at `v` (an edge use's UV trim curve
/// an iso curve on the face's seam, [`iso_curve_seam`](crate::topology::trimming_tools::iso_curve_seam)):
/// the body's vertex is where the fillet's rail split such an edge. Of these the nearest
/// seam point wins, the first in `GetFaces` (then `GetEdges`, `GetEdgeuses`) order on a tie.
/// A seam's point is the surface's point at the seam's exact bound and the parameter along
/// the seam of `point` dropped onto the surface.
///
/// The fillet's position is computed from the fillet's own surfaces (a round's end-cap corner)
/// and lies off the seam by the round's solve error. Off any other edge that offset is covered
/// by the vertex's tolerance and means nothing more; off a seam it is the face's boundary
/// leaving the seam by a sliver, which the seam check reports as a near miss
/// (`has_near_misses`: a vertex `1000 * EFF_ZERO` or more off it). The fillet's vertex is glued
/// into the body's later and the body's point is kept, so the fillet's edges then end within
/// the vertex's tolerance of it, as they do of any vertex the stitch glues. Two faces' seams
/// through one vertex can disagree by more than that (#21421's input: an exact sphere's seam,
/// and B-spline seams 2^-20 off it); the seam the vertex is on is kept, and the nearest one is
/// picked otherwise, so the vertex is never moved further than the nearest seam. Keeping the
/// seam the vertex is on keeps such a disagreement on the face the input has it on: #21421's
/// input vertex lies on the sphere's seam and its B-spline face already reports the near miss,
/// and upstream's position (on the B-spline's seam) would hand that near miss to the sphere.
///
/// # Errors
///
/// Those of the topology queries, of `IsIsoCurve`, `IsClosed` and `IsOnSeam`, and of the
/// surfaces' `DropPoint` and evaluation.
pub fn onto_seam(k: &Kernel, b: &Brep, v: VertexId, point: Point3) -> Result<Point3> {
    use crate::nurbs::b_spline_surface::p1::SurfParamType;
    use crate::surface::surface::p4::NoObject;
    use crate::surface::surface::p5::DropPointOptions;
    use crate::topology::edgeuse::p1 as eu1;
    use crate::topology::trimming_tools::iso_curve_seam;
    let near_miss = 1000.0 * EFF_ZERO;
    let tolerance = vertex::tolerance(b, v)?;
    let old = b.vertex(v)?.point;
    // Keep a vertex that already sits on a closed face's singular pole on that pole:
    // pulling it off along the seam exposes an unedged seam stub (`Face missing SeamEdge`).
    let on_poles = vertex::poles_at(k, b, v, old)?;
    if !on_poles.is_empty() {
        let after_poles = vertex::poles_at(k, b, v, point)?;
        return Ok(if on_poles.iter().any(|pole| !after_poles.contains(pole)) {
            old
        } else {
            point
        });
    }
    // The seams, as (face, constant direction).
    let mut seams: Vec<(FaceId, SurfParamType)> = Vec::new();
    for f in vertex::faces(b, v)? {
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            continue;
        };
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let was = surface.drop_point::<NoObject>(k, old, &domain, &DropPointOptions::default())?;
        // Written to accept: a NaN gap is not within the near miss.
        let on_surface = was.success && was.gap < near_miss;
        if !on_surface {
            continue;
        }
        let seam = surface.is_on_seam(k, was.result_uv, Some(near_miss))?;
        if seam.on_seam && matches!(seam.seam_dir, SurfParamType::U | SurfParamType::V) {
            seams.push((f, seam.seam_dir));
        }
    }
    if seams.is_empty() {
        for e in vertex::edges(b, v, None)? {
            for eu in edge::edgeuses(b, e, None, None)? {
                let Some(f) = eu1::face(b, eu)? else {
                    continue;
                };
                let (Some(surface), Some(uv)) =
                    (b.face(f)?.surface.as_ref(), eu1::uv_trim_curve(b, eu)?.0)
                else {
                    continue;
                };
                if let Some((side, _)) = iso_curve_seam(k, surface, uv)? {
                    if !seams.contains(&(f, side)) {
                        seams.push((f, side));
                    }
                }
            }
        }
    }
    let mut best: Option<(f64, Point3)> = None;
    for (f, side) in seams {
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            continue;
        };
        let domain = surface.natural_uv_domain_with_nurb(k)?;
        let dropped =
            surface.drop_point::<NoObject>(k, point, &domain, &DropPointOptions::default())?;
        if !dropped.success {
            continue;
        }
        let at = dropped.result_uv;
        let (lo, hi) = (domain.min(), domain.max());
        let nearer = |x: f64, lo: f64, hi: f64| {
            if (x - lo).abs() <= (x - hi).abs() {
                lo
            } else {
                hi
            }
        };
        let on = if side == SurfParamType::U {
            Point2::new(nearer(at.x, lo.x, hi.x), at.y)
        } else {
            Point2::new(at.x, nearer(at.y, lo.y, hi.y))
        };
        let on = surface.evaluate_point(k, on)?;
        let d = on.distance(point);
        // Written to accept: a NaN distance is not within the tolerance.
        if d <= tolerance && best.is_none_or(|(c, _)| d < c) {
            best = Some((d, on));
        }
    }
    // A point already within the near miss of the seam is on it as the seam check sees it,
    // and stays as it is: its vertex is then the fillet's exactly, as upstream's.
    Ok(match best {
        Some((d, on)) if d >= near_miss => on,
        _ => point,
    })
}

/// A mutable adapter: the face queries run on the B-rep that
/// [`ClassGeometryMut::topology_entity_mut`] resolves the face handle to. A face handle
/// it cannot resolve falls back to [`ReadOnly`].
pub struct Mutable<'g, G>(&'g mut G);

impl<O: ClassObject, G: ClassGeometryMut<O>> FaceQueries<O> for Mutable<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn find_vertex_sector(
        &mut self,
        k: &Kernel,
        face: O,
        vertex: O,
        curve: &Curve,
        uv_curve: Option<&Curve>,
        from: f64,
        to: f64,
        direction: OrientType,
        src_zone_tol_3d: f64,
        uv_space_okay: bool,
    ) -> Result<EndInside> {
        let unresolved = || {
            // DISPATCH GAP: the adapter cannot resolve the face or vertex handle to its
            // `Brep` entity (`ClassGeometry::topology_entity`).
            SolidError::unported("SmFace::FindVertexSector", "topology.face_p4")
        };
        let v = {
            let geometry = &*self.0;
            let (b, _) = resolve_face(geometry, face).ok_or_else(unresolved)?;
            same_brep_vertex(geometry, b, vertex).ok_or_else(unresolved)??
        };
        let Some(v) = v else {
            return Ok(EndInside::default());
        };
        let Some((b, f)) = resolve_face_mut(self.0, face) else {
            return ReadOnly(&*self.0).find_vertex_sector(
                k,
                face,
                vertex,
                curve,
                uv_curve,
                from,
                to,
                direction,
                src_zone_tol_3d,
                uv_space_okay,
            );
        };
        let r = find_vertex_sector_in(
            k,
            b,
            f,
            v,
            curve,
            uv_curve,
            from,
            to,
            direction,
            src_zone_tol_3d,
            uv_space_okay,
        )?;
        Ok(r)
    }
    fn edge_curve_on_classify(
        &mut self,
        k: &Kernel,
        face: O,
        edge: O,
        edge_param: f64,
        curve: &Curve,
        interval: &Extent1d,
        direction: OrientType,
        src_zone_tol_3d: f64,
        uv_space_okay: bool,
        face_index: Option<u64>,
    ) -> Result<EndInside> {
        let unresolved = || {
            // DISPATCH GAP: the adapter cannot resolve the face or edge handle to its
            // `Brep` entity (`ClassGeometry::topology_entity`).
            SolidError::unported("SmFace::EdgeCurveOnClassify", "query.face_p1")
        };
        let e = {
            let geometry = &*self.0;
            let (b, _) = resolve_face(geometry, face).ok_or_else(unresolved)?;
            same_brep_edge(geometry, b, edge).ok_or_else(unresolved)??
        };
        let Some(e) = e else {
            return Ok(EndInside::default());
        };
        let Some((b, f)) = resolve_face_mut(self.0, face) else {
            return ReadOnly(&*self.0).edge_curve_on_classify(
                k,
                face,
                edge,
                edge_param,
                curve,
                interval,
                direction,
                src_zone_tol_3d,
                uv_space_okay,
                face_index,
            );
        };
        let r = edge_curve_on_classify_in(
            k,
            b,
            f,
            e,
            edge_param,
            curve,
            interval,
            direction,
            src_zone_tol_3d,
            uv_space_okay,
            face_index,
        )?;
        Ok(r)
    }
    fn point_classify(
        &mut self,
        k: &Kernel,
        face: O,
        uv: Point2,
        src_zone_tol_3d: f64,
        do_xsects: bool,
        use_uv: bool,
        point_class: &mut PointClassification<O>,
    ) -> Result<()> {
        resolve_face(&*self.0, face).ok_or_else(unresolved_uv)?;
        let mut pc = point_class.map_objects(&mut |o| {
            self.0
                .topology_entity(o)
                .map(|(_, e)| e)
                .ok_or_else(unresolved_uv)
        })?;
        let Some((b, f)) = resolve_face_mut(self.0, face) else {
            return ReadOnly(&*self.0).point_classify(
                k,
                face,
                uv,
                src_zone_tol_3d,
                do_xsects,
                use_uv,
                point_class,
            );
        };
        let r = qf2::point_classify(
            k,
            b,
            f,
            uv,
            &mut pc,
            point_classify_options(src_zone_tol_3d, do_xsects, use_uv),
        );
        let geometry = &*self.0;
        let (b, _) = resolve_face(geometry, face).ok_or_else(unresolved_uv)?;
        *point_class =
            pc.map_objects(&mut |e| geometry.topology_handle_in(b, e).ok_or_else(unresolved_uv))?;
        r
    }
    fn point_3d_classify(
        &mut self,
        k: &Kernel,
        face: O,
        point: Point3,
        src_zone_tol_3d: f64,
        do_xsects: bool,
        point_class: &mut PointClassification<O>,
    ) -> Result<()> {
        resolve_face(&*self.0, face).ok_or_else(unresolved_3d)?;
        let mut pc = point_class.map_objects(&mut |o| {
            self.0
                .topology_entity(o)
                .map(|(_, e)| e)
                .ok_or_else(unresolved_3d)
        })?;
        let Some((b, f)) = resolve_face_mut(self.0, face) else {
            return ReadOnly(&*self.0).point_3d_classify(
                k,
                face,
                point,
                src_zone_tol_3d,
                do_xsects,
                point_class,
            );
        };
        let r = qf1::point_3d_classify(
            k,
            b,
            f,
            point,
            src_zone_tol_3d,
            do_xsects,
            &mut pc,
            qf1::Point3dClassifyOptions::default(),
        );
        let geometry = &*self.0;
        let (b, _) = resolve_face(geometry, face).ok_or_else(unresolved_3d)?;
        *point_class =
            pc.map_objects(&mut |e| geometry.topology_handle_in(b, e).ok_or_else(unresolved_3d))?;
        r
    }
}

impl<O: ClassObject, G: ClassGeometryMut<O>> FilletAccess<O> for Mutable<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn set_vertex_point(&mut self, k: &Kernel, vertex: O, point: Point3) -> Result<()> {
        match self.0.topology_entity_mut(vertex) {
            Some((b, EntityRef::Vertex(v))) => {
                // `onto_seam` only refines upstream's `point`: a query it cannot answer
                // leaves `point` as upstream sets it (cancellation still propagates).
                let point = ignored(onto_seam(k, b, v, point))?.unwrap_or(point);
                b.vertex_mut(v)?.point = point;
                Ok(())
            }
            _ => ReadOnly(&*self.0).set_vertex_point(k, vertex, point),
        }
    }
    fn set_edge_curve(&mut self, edge: O, curve: Curve) -> Result<()> {
        self.0.set_filleting_edge_curve(edge, curve)
    }
}

/// [`resolve_face`], mutably for the classification queries
/// ([`ClassGeometryMut::topology_entity_for_query`]).
fn resolve_face_mut<O: ClassObject>(
    geometry: &mut impl ClassGeometryMut<O>,
    face: O,
) -> Option<(&mut Brep, FaceId)> {
    match geometry.topology_entity_for_query(face)? {
        (b, EntityRef::Face(f)) => Some((b, f)),
        _ => None,
    }
}

/// The vertex behind vertex handle `vertex` when it is one of B-rep `b`'s: `Some(None)`
/// for a vertex of another B-rep (no vertex use on a face of `b`), `None` for a handle the
/// adapter cannot resolve.
fn same_brep_vertex<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    b: &Brep,
    vertex: O,
) -> Option<Result<Option<VertexId>>> {
    let (vertex_brep, entity) = geometry.topology_entity(vertex)?;
    let EntityRef::Vertex(v) = entity else {
        return Some(Err(SolidError::invalid_input(
            OP_FACE,
            "vertex class object not a vertex",
        )));
    };
    Some(Ok(core::ptr::eq(b, vertex_brep).then_some(v)))
}

/// [`crate::topology::face::p4::find_vertex_sector`] of face `f` of `b`.
#[allow(clippy::too_many_arguments)]
fn find_vertex_sector_in(
    k: &Kernel,
    b: &mut Brep,
    f: FaceId,
    v: VertexId,
    curve: &Curve,
    uv_curve: Option<&Curve>,
    from: f64,
    to: f64,
    direction: OrientType,
    src_zone_tol_3d: f64,
    uv_space_okay: bool,
) -> Result<EndInside> {
    let sector = crate::topology::face::p4::find_vertex_sector(
        k,
        b,
        f,
        crate::topology::face::p4::FindVertexSectorArgs {
            vertex: v,
            curve,
            uv_curve,
            param_at_vertex: from,
            param_ivl_end: to,
            orientation: direction,
            zone_tol_3d: src_zone_tol_3d,
            validate_sector: true,
            uv_space_okay,
        },
    )?;
    Ok(EndInside {
        inside: sector.vertexuse.is_some(),
        possible_problem: sector.possible_problem,
    })
}

/// Native surface identity is stricter than coincidence. A kept procedural
/// definition cannot be certified from its net, even when those nets are equal.
fn same_native_surface(a: &Surface, b: &Surface) -> bool {
    if a.procedural_definition().is_some() || b.procedural_definition().is_some() {
        return false;
    }
    match (a.kind(), b.kind()) {
        (SurfaceKind::BSpline(a), SurfaceKind::BSpline(b)) => {
            a.gw_nurb().is_some() && a.gw_nurb() == b.gw_nurb()
        }
        (SurfaceKind::Plane(a), SurfaceKind::Plane(b)) => {
            a.position().canonical() == b.position().canonical() && a.uv_scale() == b.uv_scale()
        }
        _ => false,
    }
}

/// Exact algebraic identity of the constant coordinate, including rational
/// controls: `P_i.axis = fixed * w_i`. Positive basis weights then give that same
/// coordinate for every parameter. No midpoint or fitted curve enters the proof.
pub fn same_iso_support(source: &Curve, trim: &Curve) -> bool {
    let CurveKind::Line(line) = source.kind() else {
        return false;
    };
    let (axis, fixed) = if line.line_vector().x == 0.0 && line.line_vector().y != 0.0 {
        (0, line.line_point().x)
    } else if line.line_vector().y == 0.0 && line.line_vector().x != 0.0 {
        (1, line.line_point().y)
    } else {
        return false;
    };
    let coordinate = |p: Vec3| if axis == 0 { p.x } else { p.y };
    let varying = |p: Vec3| if axis == 0 { p.y } else { p.x };
    let Some((lo, hi)) = line_coordinate_ends(line, varying) else {
        return false;
    };
    // Also prove the entire trim lies within the source UV line's finite image.
    // Multiplying by each positive weight avoids a rounded rational division.
    let covered = |value: f64, weight: f64| {
        let Some(low) = expansion::scale(&lo, weight) else {
            return false;
        };
        let Some(high) = expansion::scale(&hi, weight) else {
            return false;
        };
        expansion::sign(&expansion::sub(&[value], &low)) >= 0
            && expansion::sign(&expansion::sub(&high, &[value])) >= 0
    };
    match trim.kind() {
        CurveKind::Line(other) => {
            let Some((a, b)) = line_coordinate_ends(other, varying) else {
                return false;
            };
            coordinate(other.line_vector()) == 0.0
                && coordinate(other.line_point()) == fixed
                && expansion::sign(&expansion::sub(&a, &lo)) >= 0
                && expansion::sign(&expansion::sub(&hi, &b)) >= 0
        }
        CurveKind::BSpline(other) => {
            let Some(net) = convex_native_net(other) else {
                return false;
            };
            !net.cpts().is_empty()
                && net.cpts().iter().all(|p| {
                    let w = if p.w == crate::nurbs::math::NOW {
                        1.0
                    } else {
                        p.w
                    };
                    let value = if axis == 0 { p.x } else { p.y };
                    w > 0.0
                        && w.is_finite()
                        && covered(if axis == 0 { p.y } else { p.x }, w)
                        && exact_four_products_zero([
                            (value, 1.0, false),
                            (fixed, w, true),
                            (0.0, 0.0, false),
                            (0.0, 0.0, false),
                        ])
                })
        }
        _ => false,
    }
}

/// Nonnegative partition-of-unity basis over the whole public native domain:
/// finite ordered knots, clamped ends and no polynomial extrapolation. Positive
/// rational weights are checked by the caller before using the convex hull.
fn convex_native_net(spline: &BSplineCurve) -> Option<&crate::nurbs::crv_basic::Curve> {
    let net = spline.gw_nurb()?;
    let p = net.degree();
    let n = net.cpts().len();
    if spline.is_out_of_bounds_enabled()
        || net.counts_are_valid().is_err()
        || n <= p
        || n.checked_add(p).and_then(|v| v.checked_add(1)) != Some(net.knots().len())
        || net.knots().iter().any(|v| !v.is_finite())
        || net.knots().windows(2).any(|v| v.first() > v.last())
        || net.knots().first() != net.knots().get(p)
        || net.knots().last() != net.knots().get(n)
        || net.knots().first() >= net.knots().last()
    {
        return None;
    }
    Some(net)
}

/// Exact endpoints of one coordinate of a bounded native line, ordered by
/// value. Its native parameter map traverses its complete stored STEP interval;
/// reversing the map does not change this image. Expansions retain all product
/// and sum rounding, including the three factors in the line displacement.
fn line_coordinate_ends(
    line: &crate::curve::line::Line,
    coordinate: impl Fn(Vec3) -> f64,
) -> Option<(Vec<f64>, Vec<f64>)> {
    if !line.is_bounded()
        || line.natural_interval().length() <= 0.0
        || crate::geom::tol::is_zero(line.natural_interval().length())
    {
        return None;
    }
    let vector = expansion::product(coordinate(line.line_vector()), line.line_scale())?;
    let endpoint = |step| {
        let offset = expansion::scale(&vector, step)?;
        Some(expansion::add(&[coordinate(line.line_point())], &offset))
    };
    let a = endpoint(line.step_interval().min())?;
    let b = endpoint(line.step_interval().max())?;
    if expansion::sign(&expansion::sub(&b, &a)) < 0 {
        Some((b, a))
    } else {
        Some((a, b))
    }
}

/// Exact native curve data, retaining homogeneous controls without the rounded
/// Euclidean divide/remultiply performed by a convenience control-polygon API.
pub enum SeamCurveDefinition {
    Line(crate::curve::native_affine::LineDefinition),
    Nurbs(NurbsCurve),
}

impl SeamCurveDefinition {
    fn of(curve: &Curve, domain: Extent1d) -> Option<Self> {
        let natural = curve.natural_interval();
        if !(domain.min().is_finite()
            && domain.max().is_finite()
            && domain.min() < domain.max()
            && domain.min() >= natural.min()
            && domain.max() <= natural.max())
        {
            return None;
        }
        match curve.kind() {
            CurveKind::Line(_) => of_line(curve, domain).map(Self::Line),
            CurveKind::BSpline(bs) => {
                let net = convex_native_net(bs)?;
                if net.degree() == 0 || net.degree() > 18 {
                    return None;
                }
                let mut pw = Vec::new();
                for cp in net.cpts() {
                    let w = if cp.w == crate::nurbs::math::NOW {
                        1.0
                    } else {
                        cp.w
                    };
                    let z = if cp.z == crate::nurbs::math::NOZ {
                        0.0
                    } else {
                        cp.z
                    };
                    if !(w > 0.0
                        && w.is_finite()
                        && cp.x.is_finite()
                        && cp.y.is_finite()
                        && z.is_finite())
                    {
                        return None;
                    }
                    pw.extend([cp.x, cp.y, z, w]);
                }
                Some(Self::Nurbs(NurbsCurve {
                    p: net.degree(),
                    n: net.cpts().len(),
                    u: net.knots().to_vec(),
                    pw,
                }))
            }
            _ => None,
        }
    }

    fn cuts(&self) -> &[f64] {
        match self {
            Self::Line(_) => &[],
            Self::Nurbs(n) => &n.u,
        }
    }

    fn jets(&self, t: Ivl, station: f64) -> Result<[[Ivl; 3]; 4]> {
        let zero = [Ivl::from(0.0); 3];
        match self {
            Self::Line(line) => {
                let (p, d) = line.jet_over(t);
                Ok([p, d, zero, zero])
            }
            Self::Nurbs(n) => {
                // The caller splits at every curve knot. Use this cell's one
                // polynomial piece at both endpoints, including its left limit.
                let piece = span(&n.u, n.p, n.n, station);
                let d = curve_derivs_over(n, t, 3, Some(piece))?;
                let mut out = [zero; 4];
                for (to, from) in out.iter_mut().zip(d) {
                    *to = [from.x, from.y, from.z];
                }
                Ok(out)
            }
        }
    }
}

fn iv_add(a: [Ivl; 3], b: [Ivl; 3]) -> [Ivl; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ax + bx, ay + by, az + bz]
}

fn iv_sub(a: [Ivl; 3], b: [Ivl; 3]) -> [Ivl; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ax - bx, ay - by, az - bz]
}

fn iv_scale(a: [Ivl; 3], b: Ivl) -> [Ivl; 3] {
    a.map(|v| v * b)
}

/// A whole-cell enclosure of g, g'' and the across-seam direction's length,
/// where D = Q(t) - S(uv(t)), T = dS(uv(t))/dt, A = (Su x Sv) x T,
/// and g = D.A. Surface partials through order three and trim derivatives
/// through order three enclose every term of g'' by the product/chain rules.
pub struct SeamGapCertificate<'a> {
    edge: &'a SeamCurveDefinition,
    trim: &'a SeamCurveDefinition,
    surface: &'a Nurbs,
    fixed: (usize, f64),
}

impl SeamGapCertificate<'_> {
    fn over(&self, t: Ivl, station: f64) -> Result<(Ivl, Ivl, Ivl)> {
        let q = self.edge.jets(t, station)?;
        let mut uv = self.trim.jets(t, station)?;
        // Exact UV identity has proved these coordinates, so retaining a
        // dependency-widened interval here would lose the boundary identity.
        for (order, value) in uv.iter_mut().enumerate() {
            if let Some(v) = value.get_mut(self.fixed.0) {
                *v = Ivl::from(if order == 0 { self.fixed.1 } else { 0.0 });
            }
        }
        let [[u, v, _], [du, dv, _], [ddu, ddv, _], [dddu, dddv, _]] = uv;
        let n = self.surface;
        let (Some(&u0), Some(&u1), Some(&v0), Some(&v1)) =
            (n.u.get(n.p), n.u.get(n.nu), n.v.get(n.q), n.v.get(n.nv))
        else {
            return Err(SolidError::invalid_input(
                OP_GEOM,
                "missing native surface domain",
            ));
        };
        // Before this call, the complete native trim was proved inside this
        // domain by exact homogeneous comparisons. Clamping only removes
        // interval arithmetic's outward overshoot, never actual trim points.
        let s = nurbs_partials_over_box(
            n,
            u.lo.max(u0),
            u.hi.min(u1),
            v.lo.max(v0),
            v.hi.min(v1),
            3,
            2,
        )?;
        let partial = |i, j| {
            let p = s.at(i, j);
            [p.x, p.y, p.z]
        };
        let su = partial(1, 0);
        let sv = partial(0, 1);
        let along = |a, b| iv_add(iv_scale(a, du), iv_scale(b, dv));
        let su1 = along(partial(2, 0), partial(1, 1));
        let sv1 = along(partial(1, 1), partial(0, 2));
        let second = |a, b, c, d, e| {
            iv_add(
                iv_add(iv_scale(a, du * du), iv_scale(b, Ivl::from(2.0) * du * dv)),
                iv_add(
                    iv_scale(c, dv * dv),
                    iv_add(iv_scale(d, ddu), iv_scale(e, ddv)),
                ),
            )
        };
        let su2 = second(
            partial(3, 0),
            partial(2, 1),
            partial(1, 2),
            partial(2, 0),
            partial(1, 1),
        );
        let sv2 = second(
            partial(2, 1),
            partial(1, 2),
            partial(0, 3),
            partial(1, 1),
            partial(0, 2),
        );
        let p1 = along(su, sv);
        let p2 = iv_add(
            along(su1, sv1),
            iv_add(iv_scale(su, ddu), iv_scale(sv, ddv)),
        );
        let p3 = iv_add(
            along(su2, sv2),
            iv_add(
                iv_scale(
                    iv_add(iv_scale(su1, ddu), iv_scale(sv1, ddv)),
                    Ivl::from(2.0),
                ),
                iv_add(iv_scale(su, dddu), iv_scale(sv, dddv)),
            ),
        );
        let normal = interval_cross(su, sv);
        let normal1 = iv_add(interval_cross(su1, sv), interval_cross(su, sv1));
        let normal2 = iv_add(
            iv_add(interval_cross(su2, sv), interval_cross(su, sv2)),
            iv_scale(interval_cross(su1, sv1), Ivl::from(2.0)),
        );
        let a = interval_cross(normal, p1);
        let a1 = iv_add(interval_cross(normal1, p1), interval_cross(normal, p2));
        let a2 = iv_add(
            iv_add(interval_cross(normal2, p1), interval_cross(normal, p3)),
            iv_scale(interval_cross(normal1, p2), Ivl::from(2.0)),
        );
        let [q0, q1, q2, _] = q;
        let d = iv_sub(q0, partial(0, 0));
        let d1 = iv_sub(q1, p1);
        let d2 = iv_sub(q2, p2);
        let g2 = interval_dot(d2, a) + Ivl::from(2.0) * interval_dot(d1, a1) + interval_dot(d, a2);
        Ok((interval_dot(d, a), g2, interval_dot(a, a).sqrt()))
    }
}

/// Prove the native trim's entire image stays in the surface domain. Convexity
/// reduces this to homogeneous control comparisons, evaluated without rounding
/// the rational division. Lines use their exact finite-image endpoints.
fn trim_inside_surface(trim: &Curve, n: &Nurbs) -> bool {
    let (Some(&u0), Some(&u1), Some(&v0), Some(&v1)) =
        (n.u.get(n.p), n.u.get(n.nu), n.v.get(n.q), n.v.get(n.nv))
    else {
        return false;
    };
    let covered = |value: f64, weight: f64, lo: f64, hi: f64| {
        let (Some(low), Some(high)) = (
            expansion::product(lo, weight),
            expansion::product(hi, weight),
        ) else {
            return false;
        };
        expansion::sign(&expansion::sub(&[value], &low)) >= 0
            && expansion::sign(&expansion::sub(&high, &[value])) >= 0
    };
    match trim.kind() {
        CurveKind::Line(line) => {
            for (coordinate, lo, hi) in [(0, u0, u1), (1, v0, v1)] {
                let Some((a, b)) =
                    line_coordinate_ends(line, |p| if coordinate == 0 { p.x } else { p.y })
                else {
                    return false;
                };
                if expansion::sign(&expansion::sub(&a, &[lo])) < 0
                    || expansion::sign(&expansion::sub(&[hi], &b)) < 0
                {
                    return false;
                }
            }
            true
        }
        CurveKind::BSpline(bs) => convex_native_net(bs).is_some_and(|net| {
            net.cpts().iter().all(|p| {
                let w = if p.w == crate::nurbs::math::NOW {
                    1.0
                } else {
                    p.w
                };
                w > 0.0 && w.is_finite() && covered(p.x, w, u0, u1) && covered(p.y, w, v0, v1)
            })
        }),
        _ => false,
    }
}

/// A certificate for the ACTUAL stored 3D edge, not merely its isoparametric
/// pcurve. On each smooth native knot cell the scalar interpolation remainder
/// gives |g(t)| <= max(|g(lo)|,|g(hi)|) + (hi-lo)^2/8 sup|g''|. Dividing this
/// outward bound by inf|A| bounds across-seam displacement throughout that cell.
/// UV identity is only a prerequisite locating the comparison on this seam.
/// Unknown definitions, crossed surface knots below C2, poles and exhausted
/// subdivision budgets refuse relief; samples alone never grant it.
pub fn native_edge_on_iso(
    k: &Kernel,
    surface: &Surface,
    source_uv: &Curve,
    edge: &Curve,
    trim: &Curve,
    domain: Extent1d,
    threshold: f64,
) -> Result<bool> {
    if !same_iso_support(source_uv, trim) || surface.procedural_definition().is_some() {
        return Ok(false);
    }
    let (SurfaceKind::BSpline(surface), CurveKind::Line(source)) =
        (surface.kind(), source_uv.kind())
    else {
        return Ok(false);
    };
    if surface.is_out_of_bounds_enabled() {
        return Ok(false);
    }
    let Some(n) = ignored(Nurbs::of(surface))? else {
        return Ok(false);
    };
    if n.p > 18
        || n.q > 18
        || n.u.iter().chain(&n.v).chain(&n.pw).any(|x| !x.is_finite())
        || n.u.windows(2).any(|w| w.first() > w.last())
        || n.v.windows(2).any(|w| w.first() > w.last())
        || !trim_inside_surface(trim, &n)
    {
        return Ok(false);
    }
    let (Some(edge_def), Some(trim_def)) = (
        SeamCurveDefinition::of(edge, domain),
        SeamCurveDefinition::of(trim, domain),
    ) else {
        return Ok(false);
    };
    let fixed = if source.line_vector().x == 0.0 {
        (0, source.line_point().x)
    } else {
        (1, source.line_point().y)
    };
    let certificate = SeamGapCertificate {
        edge: &edge_def,
        trim: &trim_def,
        surface: &n,
        fixed,
    };
    let mut cuts = vec![domain.min(), domain.max()];
    cuts.extend(
        edge_def
            .cuts()
            .iter()
            .chain(trim_def.cuts())
            .copied()
            .filter(|t| *t > domain.min() && *t < domain.max()),
    );
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    if cuts.len() > 4096 {
        return Ok(false);
    }
    let mut work = Vec::new();
    for ends in cuts.windows(2) {
        if let [lo, hi] = ends {
            work.push((*lo, *hi, 0_u32));
        }
    }
    let mut visits = 0;
    while let Some((lo, hi, depth)) = work.pop() {
        k.check_cancelled(OP_GEOM)?;
        visits += 1;
        if visits > 4096 {
            return Ok(false);
        }
        let mid = lo + (hi - lo) * 0.5;
        if !(mid > lo && mid < hi) {
            return Ok(false);
        }
        let Some((_, g2, length)) = ignored(certificate.over(Ivl::new(lo, hi), mid))? else {
            return Ok(false);
        };
        let Some((glo, _, alo)) = ignored(certificate.over(Ivl::from(lo), mid))? else {
            return Ok(false);
        };
        let Some((ghi, _, ahi)) = ignored(certificate.over(Ivl::from(hi), mid))? else {
            return Ok(false);
        };
        // A certified bad endpoint already disproves whole-span coincidence.
        // Endpoint observations can refuse relief, but never grant it.
        if glo.mig() >= (Ivl::from(threshold) * alo).hi
            || ghi.mig() >= (Ivl::from(threshold) * ahi).hi
        {
            return Ok(false);
        }
        let h = Ivl::from(hi) - Ivl::from(lo);
        let bound = (Ivl::from(glo.mag().max(ghi.mag()))
            + h * h * Ivl::from(g2.mag()) / Ivl::from(8.0))
            / length;
        if length.lo > 0.0 && bound.hi < threshold {
            continue;
        }
        if depth >= 20 {
            return Ok(false);
        }
        work.push((mid, hi, depth + 1));
        work.push((lo, mid, depth + 1));
    }
    Ok(true)
}

fn interval_point(p: Vec3) -> [Ivl; 3] {
    [p.x, p.y, p.z].map(Ivl::from)
}

fn interval_cross([ax, ay, az]: [Ivl; 3], [bx, by, bz]: [Ivl; 3]) -> [Ivl; 3] {
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

fn interval_dot(a: [Ivl; 3], b: [Ivl; 3]) -> Ivl {
    a.into_iter()
        .zip(b)
        .fold(Ivl::from(0.0), |sum, (a, b)| sum + a * b)
}

/// Whether `uv_seam` is, exactly, a line of constant sweep angle on the cone or
/// cylinder: a native line whose direction has no component in the sweep parameter
/// (`u` normally, `v` when `swap_uv` is set). Read from the line's stored point and
/// vector, as [`same_iso_support`] reads a constant coordinate; no station is sampled.
fn constant_angle_uv_line(uv_seam: &Curve, swap_uv: bool) -> bool {
    let CurveKind::Line(line) = uv_seam.kind() else {
        return false;
    };
    let (point, vector) = (line.line_point(), line.line_vector());
    let (const_dir, run_dir) = if swap_uv {
        (vector.y, vector.x)
    } else {
        (vector.x, vector.y)
    };
    const_dir == 0.0
        && run_dir != 0.0
        && run_dir.is_finite()
        && point.x.is_finite()
        && point.y.is_finite()
}

/// The origin and across-seam direction of a cone's or cylinder's seam over `domain`,
/// as enclosures for [`native_curve_in_strip`]. The seam of such a surface is a
/// ruling, a straight line along which the surface normal is constant, so the
/// across-seam direction `n x t` is one vector for the whole seam. The relief is
/// granted only on proof: the classified curve is a native line, or its UV curve is an
/// exact constant-angle line on the analytic cone ([`constant_angle_uv_line`]).
/// Agreement at a few stations proves nothing between them, so it never grants the
/// relief; the stations only derive the frame (a point, the line's direction and a
/// normal perpendicular to it) of a seam already proven straight. The values are
/// floating point, so each is widened by a relative margin of `1e-12`, orders above
/// the rounding of these few operations.
/// `None` for a seam that is not so proven or whose normal cannot be evaluated.
pub fn ruling_frame(
    k: &Kernel,
    seam: &Curve,
    uv_seam: &Curve,
    surface: &Surface,
    domain: Extent1d,
) -> Result<Option<([Ivl; 3], [Ivl; 3])>> {
    const MARGIN: f64 = 1e-12;
    let SurfaceKind::Cone(cone) = surface.kind() else {
        return Ok(None);
    };
    let swap_uv = cone.rev.swap_uv();
    let const_angle = constant_angle_uv_line(uv_seam, swap_uv);
    if !(matches!(seam.kind(), CurveKind::Line(_)) || const_angle) {
        return Ok(None);
    }
    let stations = [domain.min(), domain.mid(), domain.max()];
    let mut points = Vec::with_capacity(3);
    for t in stations {
        let Some(point) = ignored(seam.evaluate_point(k, t))? else {
            return Ok(None);
        };
        points.push(point);
    }
    let (Some(&p0), Some(&p1), Some(&p2)) = (points.first(), points.get(1), points.get(2)) else {
        return Ok(None);
    };
    let line = p2 - p0;
    let length = line.length();
    if !(length > 0.0 && length.is_finite()) {
        return Ok(None);
    }
    let direction = line / length;
    let scale = 1.0 + length.max(p0.max_dimension()).max(p2.max_dimension());
    let straight_err = (p1 - p0).cross(direction).length();
    if !straight_err.is_finite() || straight_err > MARGIN * scale {
        return Ok(None);
    }
    // Derive the meridian plane directly from the cone's analytic placement when the
    // seam is a constant-angle ruling, before sampling NURB normals: on a small-radius
    // cylinder or cone far from the origin (`|origin| / radius >> 1`), NURB derivative
    // cancellation makes `evaluate_normal` vary by > `1e-12` across stations even though
    // the analytic meridian plane `(P - O) · (Z × R(u)) = 0` is exact, and the fallback's
    // `MARGIN * (1 + |p0|)` bloat swamps `near_miss_dist_3d` (1e-9).
    if const_angle {
        if let Some(frame) = analytic_cone_meridian_frame(k, cone, uv_seam, domain, p0, p2)? {
            return Ok(Some(frame));
        }
    }
    let mut normals = Vec::with_capacity(3);
    for t in stations {
        let Some(uv) = ignored(uv_seam.evaluate_point(k, t))? else {
            return Ok(None);
        };
        let Some(normal) =
            ignored(surface.evaluate_normal(k, Point2::new(uv.x, uv.y), Side::Left, Side::Left))?
        else {
            return Ok(None);
        };
        normals.push(normal);
    }
    let (Some(&n0), Some(&n1), Some(&n2)) = (normals.first(), normals.get(1), normals.get(2))
    else {
        return Ok(None);
    };
    let same_normal = (n1 - n0).length() <= MARGIN && (n2 - n0).length() <= MARGIN;
    let normal_length = n0.length();
    if !(same_normal && normal_length > 0.0 && (n0 / normal_length).dot(direction).abs() <= MARGIN)
    {
        return Ok(None);
    }
    let across = (n0 / normal_length).cross(direction);
    let widen = |v: f64| Ivl::new(v - MARGIN * (1.0 + v.abs()), v + MARGIN * (1.0 + v.abs()));
    Ok(Some((
        [p0.x, p0.y, p0.z].map(widen),
        [across.x, across.y, across.z].map(widen),
    )))
}

/// Exact interval enclosure of the meridian plane `(P - O) · (Z × R(u)) = 0` for a
/// constant-angle ruling on `cone` over `domain`, where `O, X, Y, Z` come from the cone's
/// stored analytic placement and `R(u) = cos(u) X + sin(u) Y`.
pub fn analytic_cone_meridian_frame(
    k: &Kernel,
    cone: &crate::surface::cone::Cone,
    uv_seam: &Curve,
    domain: Extent1d,
    p0: Point3,
    p2: Point3,
) -> Result<Option<([Ivl; 3], [Ivl; 3])>> {
    const MARGIN: f64 = 1e-12;
    let pos = cone.rev.position();
    let (r_o, r_x, r_y, s_z) = (pos.origin(), pos.x_axis(), pos.y_axis(), pos.z_axis());
    let finite_vec = |v: Vec3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
    if !(finite_vec(r_o) && finite_vec(r_x) && finite_vec(r_y) && finite_vec(s_z)) {
        return Ok(None);
    }
    let mut step_angles = [0.0_f64; 3];
    for (slot, t) in step_angles
        .iter_mut()
        .zip([domain.min(), domain.mid(), domain.max()])
    {
        let Some(uv) = ignored(uv_seam.evaluate_point(k, t))? else {
            return Ok(None);
        };
        let Some(step_uv) =
            ignored(cone.convert_uv_from_nurbs_to_step(k, Point2::new(uv.x, uv.y)))?
        else {
            return Ok(None);
        };
        if !step_uv.x.is_finite() {
            return Ok(None);
        }
        *slot = step_uv.x;
    }
    let u_deg = step_angles[0];
    if step_angles[1] != u_deg || step_angles[2] != u_deg {
        return Ok(None);
    }
    // Exact quadrant multiples avoid trig rounding completely (natural seams sit at 0° / 360°).
    let rem = u_deg.rem_euclid(360.0);
    let radial = if rem == 0.0 || rem == 360.0 {
        interval_point(r_x)
    } else if rem == 90.0 {
        interval_point(r_y)
    } else if rem == 180.0 {
        interval_point(-r_x)
    } else if rem == 270.0 {
        interval_point(-r_y)
    } else {
        let rad = rem * (std::f64::consts::PI / 180.0);
        let eps = 16.0 * f64::EPSILON;
        let c = crate::math::det::cos(rad);
        let s = crate::math::det::sin(rad);
        if !(c.is_finite() && s.is_finite()) {
            return Ok(None);
        }
        let ci = Ivl::new(c - eps, c + eps);
        let si = Ivl::new(s - eps, s + eps);
        let [rx_x, rx_y, rx_z] = interval_point(r_x);
        let [ry_x, ry_y, ry_z] = interval_point(r_y);
        [
            ci * rx_x + si * ry_x,
            ci * rx_y + si * ry_y,
            ci * rx_z + si * ry_z,
        ]
    };
    let origin = interval_point(r_o);
    let across = interval_cross(interval_point(s_z), radial);
    let across_len = interval_dot(across, across).sqrt();
    if !(across_len.lo > 0.0 && across_len.hi.is_finite()) {
        return Ok(None);
    }
    let mut seam_off = 0.0_f64;
    for p in [p0, p2] {
        let [px, py, pz] = interval_point(p);
        let [ox, oy, oz] = origin;
        let off = [px - ox, py - oy, pz - oz];
        let dist = interval_dot(off, across) / across_len;
        let bound = MARGIN * (1.0 + (p - r_o).length().max(p.max_dimension()));
        if !dist.lo.is_finite() || !dist.hi.is_finite() || dist.mig() > bound {
            return Ok(None);
        }
        seam_off = seam_off.max(dist.lo.abs().max(dist.hi.abs()));
    }
    // The strip is the analytic plane and the seam (a line, so its ends bound it) lies up
    // to seam_off from it: widen the origin with outward-rounded interval addition so
    // small seam offsets below half an ulp of `r_o` are never lost to nearest rounding.
    let origin = if seam_off > 0.0 {
        let pad = Ivl::new(-seam_off, seam_off);
        origin.map(|c| c + pad)
    } else {
        origin
    };
    Ok(Some((origin, across)))
}

/// Convex-hull strip bound. For `Q(t) = sum alpha_i(t) Q_i`, `alpha_i >= 0`,
/// `sum alpha_i = 1`: `|(Q(t)-O).A|/|A| <= max_i |(Q_i-O).A|/|A|`.
/// Every arithmetic operation is rounded outward, including rational division
/// and the direction's length. Only native polynomial/rational definitions qualify.
pub fn native_curve_in_strip(
    curve: &Curve,
    domain: Extent1d,
    origin: [Ivl; 3],
    across: [Ivl; 3],
    threshold: f64,
) -> Option<bool> {
    let length = interval_dot(across, across).sqrt();
    if !(length.lo > 0.0 && length.hi.is_finite()) {
        return None;
    }
    // `Some(true)` inside, `Some(false)` provably outside, `None` undecided.
    let in_strip = |point: [Ivl; 3]| {
        let [px, py, pz] = point;
        let [ox, oy, oz] = origin;
        let offset = [px - ox, py - oy, pz - oz];
        let distance = interval_dot(offset, across) / length;
        if distance.mag() < threshold {
            Some(true)
        } else if distance.mig() >= threshold {
            Some(false)
        } else {
            None
        }
    };
    match curve.kind() {
        CurveKind::Line(_) => {
            if !(domain.min().is_finite() && domain.max().is_finite()) {
                return None;
            }
            let line = of_line(curve, domain)?;
            let ends = [
                in_strip(line.jet_over(Ivl::from(domain.min())).0),
                in_strip(line.jet_over(Ivl::from(domain.max())).0),
            ];
            if ends.contains(&Some(false)) {
                Some(false)
            } else if ends == [Some(true); 2] {
                Some(true)
            } else {
                None
            }
        }
        CurveKind::BSpline(spline) => {
            let net = convex_native_net(spline)?;
            let mut proved = !net.cpts().is_empty();
            for cp in net.cpts() {
                let w = if cp.w == crate::nurbs::math::NOW {
                    1.0
                } else {
                    cp.w
                };
                if !(w > 0.0 && w.is_finite()) {
                    return None;
                }
                let z = if cp.z == crate::nurbs::math::NOZ {
                    0.0
                } else {
                    cp.z
                };
                match in_strip([cp.x, cp.y, z].map(|v| Ivl::from(v) / Ivl::from(w))) {
                    Some(true) => {}
                    Some(false) => return Some(false),
                    None => proved = false,
                }
            }
            proved.then_some(true)
        }
        _ => None,
    }
}
