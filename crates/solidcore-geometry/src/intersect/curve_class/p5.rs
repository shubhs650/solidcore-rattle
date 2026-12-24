// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p5` has in this crate, besides all that the crates below have under this name.


use super::p1::missing_defect;
use super::p1::EDGE_NO_VERTEX;
use super::p1::EVAL_1ST;
use super::p2::refine_cci_to_surfaces_in;
use super::p2::RefineCci;
use super::p6::Imprint;
use super::p6::ReadOnly as ReadOnlyImprint;
use super::src_zone_tol_3d_of;
use super::CurveClassification;
use super::CurveInterval;
use crate::curve::contact::NativeSupport;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p2::{Curve, CurveKind};
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent3d::Extent3d;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::solution_array::{
    ObjectKind, Solution, SolutionArray, SolutionObject, SolutionType,
};
use crate::geom::tol::{
    map_to_1d_on_curve, xsect_tol3d, xsect_tol_3d_from_zones, ANG_TOL_DEG, USE_DEFAULT,
};
use crate::intersect::point_class::{
    object_zone_tol_3d, periodic_trim_witness, ClassGeometry, ClassObject, ClassObjectKind,
    PointClassType, PointClassification,
};
use crate::kernel::Kernel;
use crate::math::{max3, Point2, Point3, BIG_DOUBLE, EFF_ZERO, PI};
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::math::NOW;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::Brep;
use crate::EntityRef;

/// The edits of part 5 over either kind of adapter.
pub trait Access<O: ClassObject> {
    type Geometry: ClassGeometry<O>;
    fn geometry(&self) -> &Self::Geometry;
    /// `pVtx->SetTolerance(tol)` (upstream defaults: only if larger).
    fn set_vertex_tolerance(&mut self, vertex: O, tol: f64) -> Result<()>;
    /// The classification curve `m_cpCurve`, for an in-place edit.
    fn curve_mut(&mut self, curve: O) -> Result<&mut Curve>;
    /// `pEdgeuse->SetUVTrimCurve(NULL, 0.0, TRUE)`.
    fn delete_uv_trim_curve(&mut self, edgeuse: O) -> Result<()>;
    /// `sm_RefineCCIToSurfaces(pCurveClassification, rSol, pEdge, ..)` with a fresh
    /// recursion counter and an undefined `vSSSPoint`: the read-only adapter defers its
    /// large-gap edits, the mutable one makes them.
    fn refine_cci_to_surfaces(
        &mut self,
        k: &Kernel,
        classification: &mut CurveClassification<O>,
        solution: &mut Solution<O>,
        edge: O,
    ) -> Result<RefineCci>;
}

/// A read-only adapter: every edit defers.
pub struct ReadOnly<'g, G>(pub &'g G);

impl<O: ClassObject, G: ClassGeometry<O>> Access<O> for ReadOnly<'_, G> {
    type Geometry = G;
    fn geometry(&self) -> &G {
        self.0
    }
    fn set_vertex_tolerance(&mut self, _vertex: O, _tol: f64) -> Result<()> {
        // DISPATCH GAP: SmBrep mutable owning context (read-only adapter without a Brep)
        Err(SolidError::unported(
            "SmBrep mutable owning context (SmVertex::SetTolerance)",
            "topology.brep_p1",
        ))
    }
    fn curve_mut(&mut self, _curve: O) -> Result<&mut Curve> {
        // DISPATCH GAP: SmBrep mutable owning context (read-only adapter without a Brep)
        Err(SolidError::unported(
            "SmBrep mutable owning context (sm_SetXSectCurveThroughPoint)",
            "topology.brep_p1",
        ))
    }
    fn delete_uv_trim_curve(&mut self, _edgeuse: O) -> Result<()> {
        // DISPATCH GAP: SmBrep mutable owning context (read-only adapter without a Brep)
        Err(SolidError::unported(
            "SmBrep mutable owning context (SmEdgeuse::SetUVTrimCurve)",
            "topology.brep_p1",
        ))
    }
    fn refine_cci_to_surfaces(
        &mut self,
        k: &Kernel,
        classification: &mut CurveClassification<O>,
        solution: &mut Solution<O>,
        edge: O,
    ) -> Result<RefineCci> {
        refine_cci_to_surfaces_in(k, self.0, classification, solution, edge, Point3::UNDEF, 0)
    }
}

pub const OP: &str = "intersect::curve_class::p5";

/// Not upstream: whether `vertex` is a pole of `face`, the face around it on every side
/// ([`crate::topology::vertex::inside_face`]); `false` where the adapter resolves either
/// to no topology or the two lie in different B-reps.
pub fn pole_of_face<O: ClassObject>(
    geometry: &impl ClassGeometry<O>,
    vertex: O,
    face: Option<O>,
) -> Result<bool> {
    let Some(face) = face else {
        return Ok(false);
    };
    match (
        geometry.topology_entity(vertex),
        geometry.topology_entity(face),
    ) {
        (Some((b, EntityRef::Vertex(v))), Some((fb, EntityRef::Face(f))))
            if std::ptr::eq(b, fb) =>
        {
            crate::topology::vertex::inside_face(b, v, f)
        }
        _ => Ok(false),
    }
}

impl<O: ClassObject> CurveClassification<O> {
    pub fn p5_closed(&self, k: &Kernel, geometry: &impl ClassGeometry<O>) -> Result<bool> {
        let Some(handle) = self.curve() else {
            return Ok(false);
        };
        let curve = geometry
            .curve(handle)
            .ok_or(SolidError::invalid_input(OP, "unresolved curve"))?;
        let zone = src_zone_tol_3d_of(k, Some(self));
        curve.is_closed(
            k,
            &curve.natural_interval(),
            xsect_tol_3d_from_zones(k, zone, zone),
        )
    }

    // Thin wrappers over the part-2/6/7 members.
    pub fn p5_point_class_by_index(
        classification: &Self,
        index: usize,
    ) -> Result<(&PointClassification<O>, f64)> {
        classification.point_class_by_index(index)
    }

    pub fn p5_classify_crv_loc_by_index(
        k: &Kernel,
        classification: &Self,
        geometry: &impl ClassGeometry<O>,
        index: usize,
    ) -> Result<(Point3, f64)> {
        classification.classify_crv_loc_by_index(k, geometry, index)
    }
}

/// Converts sub-tolerance ranges to points and inserts curve/edge/plane intersections,
/// over a read-only adapter: where an edge-end vertex tolerance would be raised to the
/// edge's (`SmVertex::SetTolerance`), this defers ([`insert_solutions_mut`] raises it).
/// With tangency ignored, a run under a twentieth of the classified interval is a tangent
/// touch (only its ends on the interval's ends are inserted) unless it reaches an end of
/// the interval or of the edge at each of its ends ([`run_reaches_ends`]).
///
/// `xsect_tolerance` defaults to the sum of source and target zones. Solutions are
/// modified in place when a range collapses; their end records are preserved.
///
/// # Errors
/// Invalid target kinds fail. Opaque edge topology, unavailable insertion callees and
/// the tolerance edit defer. Native short-range tangency filtering without an edge
/// dereferences a null pointer; Rust returns an invalid-input error for that branch.
pub fn insert_solutions<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    classification: &mut CurveClassification<O>,
    solutions: &mut [Solution<O>],
    object: O,
    xsect_tolerance: Option<f64>,
) -> Result<()> {
    insert_solutions_in(
        k,
        &mut ReadOnly(geometry),
        classification,
        solutions,
        object,
        xsect_tolerance,
    )
}

/// The edge curve of an edge target (`pEdge->GetCurve()`), or the target curve.
fn target_curve<O: ClassObject, G: ClassGeometry<O>>(
    geometry: &G,
    edge: Option<O>,
    object: O,
) -> Result<Option<&Curve>> {
    match edge {
        Some(e) => Ok(Some(
            super::p3::edge_curve(geometry, e)?
                .ok_or(SolidError::invalid_input(OP, "edge without a curve"))?,
        )),
        None => Ok(geometry.curve(object)),
    }
}

pub fn insert_solutions_in<O: ClassObject>(
    k: &Kernel,
    access: &mut impl Access<O>,
    classification: &mut CurveClassification<O>,
    solutions: &mut [Solution<O>],
    object: O,
    xsect_tolerance: Option<f64>,
) -> Result<()> {
    let geometry = access.geometry();
    classification.curve_geometry(geometry)?;
    let source_zone = src_zone_tol_3d_of(k, Some(classification));
    let target_zone = object_zone_tol_3d(k, geometry, Some(object))?;
    let tol = xsect_tolerance.map_or_else(
        || xsect_tol_3d_from_zones(k, source_zone, target_zone),
        |t| xsect_tol3d(k, t),
    );

    // when given an Edge - the target curve is Edge->Curve
    let edge = (object.class_kind() == ClassObjectKind::Edge).then_some(object);
    let has_target = target_curve(geometry, edge, object)?.is_some();
    let plane = edge.is_none()
        && geometry
            .surface(object)
            .is_some_and(|s| matches!(s.kind(), SurfaceKind::Plane(_)));
    // an edge without a curve was refused in target_curve, so this is any other object
    if !has_target && !plane {
        return Err(SolidError::intersect(
            OP,
            IntersectFailure::UnsupportedObjectKind,
        ));
    }
    for sol in solutions {
        collapse_short_range(k, access.geometry(), sol, tol)?;
        if sol.solution_type == SolutionType::SingleValue {
            // Not upstream (#26813): a tangent touch that reaches an end of the classified
            // interval is that end's
            if let Some(e) = edge {
                super::p3::snap_tangent_touch_to_end(
                    k,
                    access.geometry(),
                    classification,
                    sol,
                    e,
                    tol,
                )?;
            }
            // Check whether it should have classified to a vertex.
            if let Some(e) = edge {
                if edge_end_vertex_snap(k, access, classification, sol, e, source_zone, tol)? {
                    continue;
                }
            }
            // only try SSS for edge solutions: see if vertex should be placed at a
            // surf/surf/surf intersection (which may edit the curves and the solution)
            let refine = match edge {
                Some(e) => Some(access.refine_cci_to_surfaces(k, classification, sol, e)?),
                None => None,
            };
            let geometry = access.geometry();
            let source = classification.curve_geometry(geometry)?;
            let target = target_curve(geometry, edge, object)?;
            let sss_point_flag = refine.is_some_and(|r| r.sss_point_flag);

            let mut pc = PointClassification::new(source_zone);
            pc.set_class_object(
                if edge.is_some() {
                    PointClassType::Edge
                } else if target.is_some() {
                    PointClassType::Curve
                } else {
                    PointClassType::Surface
                },
                Some(object),
            );
            pc.set_gap_3d(match refine {
                Some(r) if r.sss_point_flag => r.deviation,
                _ => sol.start.solution_value,
            });
            pc.set_src_zone_tol_3d(source_zone);
            pc.set_pre_snap_param(sol.start.param(0)?);
            pc.set_t_param(sol.start.param(1)?, classification.doing_cross_hatch());
            if let (true, Some(r)) = (sss_point_flag, refine) {
                pc.set_sss_point(r.sss_point);
            }
            let mut do_insertion = true;
            if classification.ignore_tangency() {
                if let Some(target) = target {
                    let a = source.evaluate(k, sol.start.param(0)?, 1, true, true)?;
                    let b = target.evaluate(k, sol.start.param(1)?, 1, true, true)?;
                    let (Some(&ta), Some(&tb)) = (a.get(1), b.get(1)) else {
                        return Err(SolidError::intersect(
                            OP,
                            IntersectFailure::Defect { why: EVAL_1ST },
                        ));
                    };
                    let mut angle = tb.angle_between(ta).unwrap_or(1.0);
                    if angle > PI / 2.0 {
                        angle = PI - angle;
                    }
                    if angle < 5.0 * PI * ANG_TOL_DEG / 180.0 {
                        do_insertion = false;
                    }
                    if classification
                        .interval()
                        .is_value_on_boundary(sol.start.param(0)?, EFF_ZERO)
                        .0
                    {
                        do_insertion = true;
                    }
                }
            }
            if do_insertion {
                classification.insert_point_class(
                    k,
                    geometry,
                    &pc,
                    sol.start.param(0)?,
                    BIG_DOUBLE,
                    false,
                )?;
            }
        } else if sol.solution_type == SolutionType::RangeOfValues {
            if sol.start.param(0)? > sol.end.param(0)? {
                continue;
            }
            let geometry = access.geometry();
            let target = target_curve(geometry, edge, object)?;
            let mut ivl = CurveInterval::with_interval(
                k,
                &Extent1d::from_min_max(sol.start.param(0)?, sol.end.param(0)?),
                Some(classification),
            );
            // (with an edge the class object is the edge: upstream's 2D-curve case
            // needs a 2D target curve, which an edge target never sets)
            for pc in [&mut ivl.start, &mut ivl.mid, &mut ivl.end] {
                pc.set_class_object(
                    if edge.is_some() {
                        PointClassType::Edge
                    } else if target.is_some() {
                        PointClassType::Curve
                    } else {
                        PointClassType::Surface
                    },
                    Some(object),
                );
            }
            for (pc, end) in [(&mut ivl.start, &sol.start), (&mut ivl.end, &sol.end)] {
                pc.set_gap_3d(end.solution_value);
                pc.set_pre_snap_param(end.param(0)?);
                pc.set_t_param(end.param(1)?, classification.doing_cross_hatch());
            }
            let size_ratio = ivl.interval.length() / classification.interval().length();
            if classification.ignore_tangency() && size_ratio < 0.05 {
                // cancel the scheduled insertion; check for end point intersections and
                // insert them here (upstream maps the tolerance on pEdgeCurve, which a
                // curve or plane target leaves NULL)
                let (Some(e), Some(e_curve)) = (edge, target) else {
                    return Err(SolidError::invalid_input(
                        OP,
                        "native short-range tangency filtering requires an edge",
                    ));
                };
                // Not upstream: a run that reaches an end of the classified interval or of
                // the edge at each of its ends is the curve running along the edge, not a
                // tangent touch, and is inserted whatever its length
                // ([`run_reaches_ends`]).
                if run_reaches_ends(k, geometry, classification, sol, e, e_curve, tol)? {
                    classification.insert_curve_interval(k, geometry, &ivl)?;
                    continue;
                }
                let cc_ivl = classification.interval();
                let start_tol = map_to_1d_on_curve(k, tol, sol.start.param(0)?, e_curve)?;
                if cc_ivl
                    .is_value_on_boundary(sol.start.param(0)?, start_tol)
                    .0
                {
                    classification.insert_point_class(
                        k,
                        geometry,
                        &ivl.start,
                        sol.start.param(0)?,
                        BIG_DOUBLE,
                        false,
                    )?;
                }
                let end_tol = map_to_1d_on_curve(k, tol, sol.end.param(0)?, e_curve)?;
                if cc_ivl.is_value_on_boundary(sol.end.param(0)?, end_tol).0 {
                    classification.insert_point_class(
                        k,
                        geometry,
                        &ivl.end,
                        sol.end.param(0)?,
                        BIG_DOUBLE,
                        false,
                    )?;
                }
                continue;
            }
            classification.insert_curve_interval(k, geometry, &ivl)?;
        }
    }
    Ok(())
}

/// Not upstream: whether the run `sol` (a range of the classification's curve within `tol`
/// of `edge`, whose curve is `edge_curve`) runs along the edge: its pieces of both curves are
/// longer than `tol` end to end, and each of its ends lies on an end of the classification's
/// interval or of the edge's interval, within `tol` mapped to that curve's parameter there.
///
/// The intersector reports a run where the two curves lie within `tol` of each other, and
/// ends it where they part or where one of the two intervals ends. A tangent touch parts
/// the curves at both ends of its run, inside both intervals: there the distance between
/// them reaches `tol`. A run that ends at each end on an end of one of the intervals has no
/// end where the curves part: over its whole extent the curve runs within `tol` along the
/// edge (an arc of a circle split at a seam vertex and at a rail's vertex, along the edge
/// between those vertices), so it is the edge's coincidence, not a tangency, whatever its
/// length against the classified interval's. A run whose piece of either curve has its ends
/// within `tol` of each other (both ends dropping onto one end of the edge) is a touch at a
/// point, not a run along the edge.
///
/// # Errors
///
/// Those of the edge's interval lookup and of the curves' evaluations.
fn run_reaches_ends<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    classification: &CurveClassification<O>,
    sol: &Solution<O>,
    edge: O,
    edge_curve: &Curve,
    tol: f64,
) -> Result<bool> {
    let source = classification.curve_geometry(geometry)?;
    let source_ivl = classification.interval();
    let edge_ivl = super::p3::edge_interval(geometry, edge)?;
    for (curve, i) in [(source, 0), (edge_curve, 1)] {
        let a = curve.evaluate_point(k, sol.start.param(i)?)?;
        let b = curve.evaluate_point(k, sol.end.param(i)?)?;
        let length = a.distance(b);
        if length.is_nan() || length <= tol {
            return Ok(false);
        }
    }
    for end in [&sol.start, &sol.end] {
        let (t, s) = (end.param(0)?, end.param(1)?);
        let on_source = source_ivl
            .is_value_on_boundary(t, map_to_1d_on_curve(k, tol, t, source)?)
            .0;
        if on_source {
            continue;
        }
        let on_edge = edge_ivl
            .is_value_on_boundary(s, map_to_1d_on_curve(k, tol, s, edge_curve)?)
            .0;
        if !on_edge {
            return Ok(false);
        }
    }
    Ok(true)
}

/// The vertex check of `sm_InsertSolutions` for an edge target: a point solution within
/// the intersection tolerance of an edge end whose vertex is within the classification
/// curve / vertex tolerance is inserted as a vertex classification (unless that would
/// make a sub-tolerance interval with both ends at the vertex). A vertex tolerance below
/// the edge's is raised to it first when the classification allows it. `true` when the
/// solution is done with (inserted or skipped).
pub fn edge_end_vertex_snap<O: ClassObject>(
    k: &Kernel,
    access: &mut impl Access<O>,
    classification: &mut CurveClassification<O>,
    sol: &Solution<O>,
    edge: O,
    source_zone: f64,
    xsect_tol: f64,
) -> Result<bool> {
    let geometry = access.geometry();
    let edge_curve = super::p3::edge_curve(geometry, edge)?
        .ok_or(SolidError::invalid_input(OP, "edge without a curve"))?;
    let param = sol.start.param(1)?;
    let edge_dom = super::p3::edge_interval(geometry, edge)?;
    let (eb, e) = super::p7::edge_of(geometry, edge, "SmEdge::GetStartVertex")?;
    let start_vertex = crate::topology::edge::start_vertex(eb, e)?;
    let edge_zone = object_zone_tol_3d(k, geometry, Some(edge))?;
    let param_xsect_tol = map_to_1d_on_curve(k, xsect_tol, edge_dom.min(), edge_curve)?;

    let near_start = (param - edge_dom.min()).abs() < param_xsect_tol
        && (param - edge_dom.min()).abs() < (param - edge_dom.max()).abs();
    let near_end = (param - edge_dom.max()).abs() < param_xsect_tol
        && (param - edge_dom.max()).abs() < (param - edge_dom.min()).abs();

    // if Param is near EdgeIvlStart (then EdgeIvlEnd) avoiding probs with closed curves
    for (near, at_end) in [(near_start, false), (near_end, true)] {
        if !near {
            continue;
        }
        let geometry = access.geometry();
        let (eb, e) = super::p7::edge_of(geometry, edge, "SmEdge::GetOtherVertex")?;
        let vertex = if at_end {
            crate::topology::edge::other_vertex(eb, e, start_vertex)?
        } else {
            start_vertex
        };
        let vertex = vertex.ok_or_else(|| missing_defect(OP, EDGE_NO_VERTEX))?;
        let vtx = geometry
            .topology_handle_in(eb, EntityRef::Vertex(vertex))
            .ok_or(SolidError::invalid_input(OP, "vertex without handle"))?;
        let mut vtx_zone = object_zone_tol_3d(k, geometry, Some(vtx))?;

        if vtx_zone < edge_zone {
            if classification.ok_to_set_tolerance() {
                access.set_vertex_tolerance(vtx, edge_zone)?;
            }
            vtx_zone = edge_zone;
        }
        let geometry = access.geometry();
        let edge_curve = super::p3::edge_curve(geometry, edge)?
            .ok_or(SolidError::invalid_input(OP, "edge without a curve"))?;
        let source = classification.curve_geometry(geometry)?;

        // (GetXSectTol3d(src, vtx) at the start, (vtx, src) at the end: the same sum)
        let summed = xsect_tol_3d_from_zones(k, source_zone, vtx_zone);

        // check the EdgeEnd/Vertex distance (EvaluatePoint's status is ignored)
        let edge_end_pt = ignored(edge_curve.evaluate_point(k, param))?.unwrap_or(Point3::UNDEF);
        let vertex_point = super::p3::vertex_point(geometry, vtx)?;
        let dist = edge_end_pt.distance(vertex_point);

        // A pole vertex bounds no material: its tolerance adds nothing, so snap to it
        // only within the curve's own local reach there (matching `intersect_vertices_in`).
        let pole = dist < summed
            && !classification.face_known_seam_free()
            && pole_of_face(geometry, vtx, classification.face())?;
        let lifted_source = if pole && source.dim() == 2 {
            classification
                .face()
                .and_then(|f| geometry.topology_entity(f))
                .and_then(|(fb, ent)| match ent {
                    EntityRef::Face(face_id) => fb.face(face_id).ok()?.surface.as_ref(),
                    _ => None,
                })
                .map(|surf| super::p9::lifted(k, source, surf))
                .transpose()?
        } else {
            None
        };
        let working_source = lifted_source.as_ref().unwrap_or(source);
        let cc_vtx_xsect_tol = if pole {
            let reach =
                classification.source_reach_at_point(k, geometry, working_source, vertex_point)?;
            reach.contact_tolerance(xsect_tol3d(k, source_zone), summed)
        } else {
            summed
        };
        let snap_dist = if pole && working_source.dim() == 3 {
            let src_pt = ignored(working_source.evaluate_point(k, sol.start.param(0)?))?
                .unwrap_or(Point3::UNDEF);
            dist.max(src_pt.distance(vertex_point))
        } else {
            dist
        };

        // if EdgeEnd/Vertex distance < XSectTol3d(Vtx,ClassCurve) - snap to vertex
        if snap_dist < cc_vtx_xsect_tol {
            if classification.native_material_contacts() {
                if let Some(marker) = periodic_trim_witness(k, geometry, vtx)? {
                    if NativeSupport::curve(source, &classification.interval()).is_some_and(
                        |support| {
                            marker.excluded_by(
                                k,
                                &support,
                                source_zone,
                                vtx_zone,
                                classification.native_foreign_support(),
                            )
                        },
                    ) {
                        continue;
                    }
                }
            }
            // Don't add this vertex as a PointClassification if it would make a
            // sub-tolerant CurveInterval, where both ends are this vertex [B678]
            let touches = classification.point_classifies_connected_to(geometry, &[vtx])?;
            let vtx_vtx_zone = object_zone_tol_3d(k, geometry, Some(vtx))?;
            let xsect_vtx_vtx = xsect_tol_3d_from_zones(k, vtx_vtx_zone, vtx_vtx_zone);
            let s0 = sol.start.param(0)?;
            for touch in &touches {
                let lo = if touch.param < s0 { touch.param } else { s0 };
                let hi = if touch.param > s0 { touch.param } else { s0 };
                if source
                    .approximate_length(k, &Extent1d::from_min_max(lo, hi), 3, false)?
                    .0
                    < xsect_vtx_vtx
                {
                    return Ok(true);
                }
            }

            // Insert a Vertex classification.
            let mut pc = PointClassification::new(source_zone);
            pc.set_class_object(PointClassType::Vertex, Some(vtx));
            pc.set_gap_3d(sol.start.solution_value);
            pc.set_src_zone_tol_3d(source_zone);
            pc.set_pre_snap_param(s0);
            classification.insert_point_class(k, geometry, &pc, s0, BIG_DOUBLE, false)?;
            return Ok(true);
        }
    }
    Ok(false)
}

pub fn collapse_short_range<O: ClassObject>(
    k: &Kernel,
    geometry: &impl ClassGeometry<O>,
    sol: &mut Solution<O>,
    tolerance: f64,
) -> Result<()> {
    if sol.solution_type != SolutionType::RangeOfValues {
        return Ok(());
    }
    // GetPoint(0) advances no parameters. A curve uses the first parameter and
    // reports ordinary evaluation failure through status; that leaves the range intact.
    let Some(handle) = sol.objects.first().copied().flatten() else {
        return Ok(());
    };
    let Some(curve) = geometry.curve(handle) else {
        return Ok(());
    };
    let (Some(start), Some(end)) = (
        ignored(curve.evaluate_point(k, sol.start.param(0)?))?,
        ignored(curve.evaluate_point(k, sol.end.param(0)?))?,
    ) else {
        return Ok(());
    };
    if !start.closer_than(tolerance, end) {
        return Ok(());
    }
    let mut interval = Extent1d::from_value(sol.start.param(0)?);
    interval.add_value(sol.end.param(0)?);
    if curve.approximate_length(k, &interval, 6, false)?.0 < tolerance {
        sol.solution_type = SolutionType::SingleValue;
        if sol.end.solution_value < sol.start.solution_value * 0.8 {
            sol.start.solution_value = sol.end.solution_value;
            for j in 0..2 {
                *sol.start.param_mut(j)? = sol.end.param(j)?;
            }
        } else if sol.end.solution_value < sol.start.solution_value * 1.2 {
            sol.start.solution_value = 0.5 * (sol.start.solution_value + sol.end.solution_value);
            for j in 0..2 {
                *sol.start.param_mut(j)? = 0.5 * (sol.start.param(j)? + sol.end.param(j)?);
            }
        }
    }
    Ok(())
}
