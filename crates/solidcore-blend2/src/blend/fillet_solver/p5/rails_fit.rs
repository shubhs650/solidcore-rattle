// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver::p5::rails_fit` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::p5::rails_fit::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::LENT_CLASSIFICATION;
use super::OP;
use crate::blend::fillet_classification::FilletClassObject;
use crate::blend::fillet_geom::p1::FilletBrep;
use crate::blend::fillet_geom::p1::FilletGeomType;
use crate::blend::fillet_solver::p1::test_manifold_tangent_rollover_at;
use crate::blend::fillet_standard_solver::p1::FilletSurfaceGeneratorType;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, CrossingInput, FilletSetUp, SolverFailure};
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::global_solver::SolverOperation;
use crate::intersect::api_intersectors::curve_plane_parameters;
use crate::intersect::curve_class::p1::CurveClassification;
use crate::intersect::curve_class::p2::ResetOptions;
use crate::intersect::point_class::{PointClassType, PointClassification};
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::math::BIG_DOUBLE;
use crate::topology::edgeuse::p2 as eu2;
use crate::topology::face::p4 as face_p4;
use crate::topology::{edge, edgeuse::p1 as eu, Brep, EdgeId, FaceId};

/// What [`FilletSolver::rails_fit_their_faces_judged_with_ops`] finds of a solver's rails
/// (the fork's `RailsFitTheirFaces(rbFit, rbRollsOver, rbIntoMaterial)`).
#[derive(Debug, Clone, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)] // the fork's out-flags and the same runs' wrap/material judgements
pub struct RailsFit {
    /// `rbFit`: every rail stays on its face (`false` = a rail leaves its face between
    /// the filleted edge's ends, or is nowhere on it).
    pub fit: bool,
    /// `rbRollsOver`: a rail rolls over a tangent edge onto the next face.
    pub rolls_over: bool,
    /// `rbIntoMaterial`: a rail that leaves its face runs on inside the body (judged only
    /// when asked; `false` otherwise).
    pub into_material: bool,
    /// Every judged exit and return is locally concave at its classified parameter.
    /// False when material was not judged or a boundary was not classified.
    pub boundaries_into_material: bool,
    /// Not upstream (#10876): for each run of a rail off its face that makes `fit` false,
    /// the edge it leaves the face across (`None` where it leaves at no classified edge, or
    /// a rail nowhere on its face), in the order found: where the blend overflows, for the
    /// blend corner's Roll-over's second pass to tell an overflow across the cliff at V.
    pub left_across: Vec<Option<EdgeId>>,
    /// The classified return boundary of each judged off-face run between two on-face
    /// stretches. Kept separate so the corner Roll-over retains its exit-only contract.
    pub return_across: Vec<Option<EdgeId>>,
    /// Rail crossings handed to a cliff joined to the next blend span.
    pub continued_cliffs: Vec<(EdgeId, FaceId)>,
    /// Not the fork's (tangency-labs/solidcore#2175): a closed rail leaves its face past
    /// one end of the filleted edge and comes back onto it past the other, round the far
    /// side of the rail. On an open edge only a run off its face across the whole span,
    /// from one end's cross section to the other's, is one (#17646): a run wholly past the
    /// ends is trimmed there, and its face is smaller than the blend between the ends.
    /// On a closed edge the labels instead refer to its periodic seam. Only a certified
    /// concave crash on a closed edge may trim such a run at both boundaries.
    pub wraps_past_both_ends: bool,
    /// Not the fork's (owner 2026-12-06: overflow builds): [`Self::continued_cliffs`] holds
    /// walls a concave blend's run off its face is trimmed by (keep-surface overflow, only
    /// where [`RailClassificationContext::trims_concave_overflow`]).
    pub concave_overflow_trim: bool,
    /// Not the fork's (tangency-labs/solidcore#3466): whether a crossing in
    /// [`Self::continued_cliffs`] is a cliff join's rim (a corner's [`continued_cliff`]
    /// crossing), not a wall the concave overflow's trim found.
    ///
    /// [`continued_cliff`]: RailClassificationContext::continued_cliff
    pub across_cliff_join: bool,
}

/// `SmFilletSolver::IsKnifeEdge` (the fork's, tangency-labs/smlib `e418750`, WR-665):
/// whether `edge_id` is a knife edge, its two faces tangent along it and folded back on
/// each other, the body's material between them of zero angle (a hole whose wall
/// touches the bottom face along a line). The sector from the edge's primary edge use to
/// its radial at the middle of the edge's interval (`SmEdgeuse::CalcSectorAngle`) is
/// within `tangency_tol_rad` of none or a whole turn (a smooth edge's is a half turn).
/// An edge without primary edge use or radial, or whose sector cannot be computed, is
/// not one.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; [`SolidError::Unported`] from the binormal
/// evaluation (any other failure of the sector angle reads as not a knife edge, as the
/// fork's status test does).
pub fn is_knife_edge(
    k: &Kernel,
    target: &mut Brep,
    edge_id: EdgeId,
    tangency_tol_rad: f64,
) -> Result<bool> {
    let Some(primary) = eu::primary_edgeuse(target, edge_id)? else {
        return Ok(false);
    };
    if eu::radial(target, primary)?.is_none() {
        return Ok(false);
    }
    // the sector between the faces, a whole turn or none (a smooth edge's is a half turn)
    let parameter = edge::interval(target, edge_id)?.evaluate(0.5);
    let angle = match crate::topology::edgeuse::p3::calc_sector_angle(k, target, primary, parameter)
    {
        Ok(angle) => angle,
        Err(e)
            if matches!(
                e,
                SolidError::Unported { .. }
                    | SolidError::Cancelled { .. }
                    | SolidError::OutOfFuel { .. }
            ) || e.is_not_certified() =>
        {
            return Err(e);
        }
        Err(_) => return Ok(false),
    };
    // smos_Min
    let other = crate::math::TWO_PI - angle;
    let smaller = if angle < other { angle } else { other };
    Ok(smaller < tangency_tol_rad)
}

/// The material-side radial-sector test at an actual crossing, rather than the
/// whole-edge samples: a spline seam can change convexity along its length.
pub fn is_concave_edge_at(
    k: &Kernel,
    target: &mut Brep,
    edge_id: EdgeId,
    parameter: f64,
) -> Result<bool> {
    if !edge::is_manifold(target, edge_id)? {
        return Ok(false);
    }
    let Some(use_) = material_use(target, edge_id)? else {
        return Ok(false);
    };
    let radial = eu::radial(target, use_)?.ok_or_else(|| {
        SolidError::blend_crossing_input_missing(OP, CrossingInput::MaterialEdgeUseRadial)
    })?;
    let options = eu2::StepOffOptions::default();
    let first = eu2::evaluate_binormal_step_off(k, target, use_, parameter, 0.0, &options)?;
    let second = eu2::evaluate_binormal_step_off(k, target, radial, parameter, 0.0, &options)?;
    // The same sign criterion as IsConvexRadialSector at zero angular tolerance.
    concave_from_dots(
        second.face_normal.dot(first.binormal),
        first.face_normal.dot(second.binormal),
    )
}

/// The sign test of [`is_concave_edge_at`] on its two dot products. A non-finite one is
/// refused, not classified as concave.
///
/// # Errors
///
/// [`BlendFailure::CrossingNotFinite`] for a non-finite dot product.
pub fn concave_from_dots(first_dot: f64, second_dot: f64) -> Result<bool> {
    if !first_dot.is_finite() || !second_dot.is_finite() {
        return Err(SolidError::blend(OP, BlendFailure::CrossingNotFinite));
    }
    Ok(!(first_dot > -crate::math::EFF_ZERO && second_dot > -crate::math::EFF_ZERO))
}

/// Whether the edge bounds material: a use of it in a loop of a shell of a region that is
/// not a void (where [`is_concave_edge`] judges it). A sheet's edges bound none.
///
/// # Errors
///
/// Those of the topology queries.
pub fn edge_bounds_material(target: &Brep, edge_id: EdgeId) -> Result<bool> {
    Ok(material_use(target, edge_id)?.is_some())
}

/// [`edge_bounds_material`], but a loop edge use without a shell, or in a shell without a
/// region, is refused rather than taken for "no material" when no use bounds material: a
/// sheet's edges (loop uses in void regions) and a wire edge (no loop uses) bound none, a
/// broken ownership link is a failure. It refuses exactly the edges [`is_concave_edge`] refuses
/// and a sheet does not explain (#19829).
///
/// # Errors
///
/// [`SolverFailure::EdgeBoundsNoMaterial`] (as [`is_concave_edge`]) for an edge with no
/// material use and a loop use without a shell or region; those of the topology queries.
pub fn edge_bounds_material_linked(target: &Brep, edge_id: EdgeId) -> Result<bool> {
    if material_use(target, edge_id)?.is_some() {
        return Ok(true);
    }
    for use_ in edge::edgeuses(target, edge_id, None, None)? {
        if !eu::is_loop_edgeuse(target, use_)? {
            continue;
        }
        let linked = match eu::shell(target, use_)? {
            Some(shell) => crate::topology::shell::shell_region(target, shell)?.is_some(),
            None => false,
        };
        if !linked {
            return Err(SolidError::blend_solver(
                OP,
                SolverFailure::EdgeBoundsNoMaterial { edge: edge_id },
            ));
        }
    }
    Ok(false)
}

/// `sm_InsideMaterial` (fork, WR-631): whether a rail that leaves `face` near `point`
/// runs on into the body's material, judged by the face's boundary edge nearest
/// `point` ([`is_concave_edge`]).
///
/// # Errors
///
/// `SM_ERR_NULL_POINTER` when no edge of the face takes the point's drop; those of the
/// drops and of [`is_concave_edge`].
pub fn inside_material(k: &Kernel, target: &mut Brep, face: FaceId, point: Point3) -> Result<bool> {
    let mut nearest = None;
    let mut nearest_dist = BIG_DOUBLE;
    for e in face_p4::edges(target, face, None, false, None)? {
        let Some(curve) = edge::curve(target, e)? else {
            continue;
        };
        let ivl = edge::interval(target, e)?;
        let dropped = curve.drop_point(
            k,
            &ivl,
            point,
            None,
            BIG_DOUBLE,
            None,
            SolverOperation::Minimize,
        )?;
        if dropped.success && dropped.distance < nearest_dist {
            nearest_dist = dropped.distance;
            nearest = Some(e);
        }
    }
    let nearest = nearest
        .ok_or_else(|| SolidError::blend_solver(OP, SolverFailure::PointDropsOnNoFaceEdge))?;
    is_concave_edge(k, target, nearest)
}

/// The filleted edge's curve.
pub fn filleted_curve(target: &Brep, fil_edge: EdgeId) -> Result<&Curve> {
    edge::curve(target, fil_edge)?.ok_or_else(|| {
        SolidError::blend_at(
            OP,
            BlendFailure::EdgeWithoutCurve,
            EntityRef::Edge(fil_edge),
        )
    })
}

/// The filleted edge's point and tangent at the start and at the end of its interval, each
/// taken from the edge's own side.
pub fn end_jets(k: &Kernel, curve: &Curve, ivl: &Extent1d) -> Result<[(Point3, Point3); 2]> {
    let at_start = curve.evaluate(k, ivl.min(), 1, false, true)?;
    let at_end = curve.evaluate(k, ivl.max(), 1, true, true)?;
    let (Some(&p0), Some(&t0), Some(&p1), Some(&t1)) = (
        at_start.first(),
        at_start.get(1),
        at_end.first(),
        at_end.get(1),
    ) else {
        return Err(SolidError::blend_null_defect(OP, JET_SHORT));
    };
    Ok([(p0, t0), (p1, t1)])
}

/// The rail's point and tangent at `rail_param`, from the left or from the right.
pub fn rail_jet(
    k: &Kernel,
    rail: &Curve,
    rail_param: f64,
    from_left: bool,
) -> Result<(Point3, Point3)> {
    let on_rail = rail.evaluate(k, rail_param, 1, from_left, true)?;
    let (Some(&point), Some(&heading)) = (on_rail.first(), on_rail.get(1)) else {
        return Err(SolidError::blend_null_defect(OP, JET_SHORT));
    };
    Ok((point, heading))
}

/// A curve evaluated with one derivative returned fewer than two values
/// (`SolidError::blend_null_defect`).
const JET_SHORT: &str = "a curve evaluated with one derivative returned fewer than two values: \
                         `Curve::evaluate` returns the point and each derivative asked for";

/// The edge of the rail's face on which the End at an end of the filleted edge found the rail's
/// end past the face's side edge there ([`run_on_edges`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RunOnEdge {
    pub edge: EdgeId,
    /// The end of the filleted edge the End is at: 0 its start vertex, 1 its end vertex.
    pub end: usize,
}

/// The ends of the filleted edge (0 its start vertex, 1 its end vertex) whose side edge in
/// `face`'s loop (the edge before or after the filleted edge there) the rail crosses at
/// `at`, across it or through one of its vertices: none where `at` is on no side edge, both
/// where the side edge joins them (a loop of two edges).
///
/// Where the End at an end found the rail's end past its side edge, on the edge across which the
/// end face runs on (`run_on`, [`run_on_edges`]), that edge is the end's as its side edge is: the
/// End trims the rail there. It can dip below the end's cross section, so that the rail leaves
/// its face there before that section, beside the filleted edge: that is no cliff.
pub fn side_edge_ends(
    target: &Brep,
    fil_edge: EdgeId,
    face: FaceId,
    at: &PointClassification<FilletClassObject>,
    run_on: &[RunOnEdge],
) -> Result<Vec<usize>> {
    let (fil_start, fil_end) = edge::start_end_vertices(target, fil_edge)?;
    let (leave_edge, leave_vertex) = match (at.point_class(), at.object()) {
        (PointClassType::Edge, Some(o)) => match o.target_entity()? {
            EntityRef::Edge(e) => (Some(e), None),
            _ => (None, None),
        },
        (PointClassType::Vertex, Some(o)) => match o.target_entity()? {
            EntityRef::Vertex(v) => (None, Some(v)),
            _ => (None, None),
        },
        _ => (None, None),
    };
    for use_ in edge::edgeuses(target, fil_edge, None, None)? {
        if eu::face(target, use_)? != Some(face) || !eu::is_loop_edgeuse(target, use_)? {
            continue;
        }
        for next in [
            eu::cw_edgeuse(target, use_)?,
            eu::ccw_edgeuse(target, use_)?,
        ] {
            let Some(side) = next.map(|n| eu::edge(target, n)).transpose()?.flatten() else {
                continue;
            };
            if side == fil_edge {
                continue;
            }
            let (first, second) = edge::start_end_vertices(target, side)?;
            let crosses = leave_edge == Some(side)
                || leave_vertex.is_some_and(|v| first == Some(v) || second == Some(v));
            if !crosses {
                continue;
            }
            return Ok([fil_start, fil_end]
                .into_iter()
                .enumerate()
                .filter(|(_, v)| v.is_some() && (*v == first || *v == second))
                .map(|(end, _)| end)
                .collect());
        }
    }
    let mut ends = Vec::new();
    for &RunOnEdge { edge, end } in run_on {
        let (first, second) = edge::start_end_vertices(target, edge)?;
        let crosses = leave_edge == Some(edge)
            || leave_vertex.is_some_and(|v| first == Some(v) || second == Some(v));
        if crosses && !ends.contains(&end) {
            ends.push(end);
        }
    }
    Ok(ends)
}

/// The end of the filleted edge past which a rail crosses its face's side edge at that end
/// (at rail parameter `rail_param`, classified `at`), if it does: `leaving` the face, heading
/// out past the end; else coming back onto it, heading in from beyond the end. On a loop of
/// two edges, where the side edge joins both ends, the crossing is at the end nearer it.
///
/// A rail that crosses its face's side edge at an end has reached the boundary the corner at
/// that end owns, and the End there judges what lies past the crossing: an End on the end
/// face trims the blend there, a tangent end builds its end curve from the crossing, and an
/// End at a smooth vertex judges the rail on to its end on the cap plane. A rail run on round a
/// closed loop of edges can come back onto its face beyond a seam elsewhere on the loop,
/// and a closed rail's run is judged wherever its parameter starts (#17646), so the run off
/// the face across the side edge need not be a first or last one; and where the end face
/// slopes back over the face, the crossing lies before the end's cross section, so the
/// cross section test alone takes it for a rail leaving beside the edge.
#[allow(clippy::too_many_arguments)] // the run's crossing, as `leaves_past_an_end` takes it
pub fn past_end_through_side_edge(
    k: &Kernel,
    target: &Brep,
    fil_edge: EdgeId,
    face: FaceId,
    rail: &Curve,
    rail_param: f64,
    at: &PointClassification<FilletClassObject>,
    leaving: bool,
    run_on: &[RunOnEdge],
) -> Result<Option<usize>> {
    let ends = side_edge_ends(target, fil_edge, face, at, run_on)?;
    if ends.is_empty() {
        return Ok(None);
    }
    let curve = filleted_curve(target, fil_edge)?;
    let jets = end_jets(k, curve, &edge::interval(target, fil_edge)?)?;
    // the side it leaves toward, or comes from
    let (point, heading) = rail_jet(k, rail, rail_param, leaving)?;
    Ok(crossing_end(&ends, jets, point, heading, leaving))
}

/// Of the ends `ends` (0 the start, 1 the end) of a filleted edge whose point and tangent
/// there are `jets`, the one a rail crossing a side edge at `point`, heading `heading`, is
/// past: `leaving` its face heading out past that end, else coming back heading in from
/// beyond it. Where the side edge joins both ends (a loop of two edges), the crossing is at
/// the nearer one, and only that end is judged.
pub fn crossing_end(
    ends: &[usize],
    jets: [(Point3, Point3); 2],
    point: Point3,
    heading: Point3,
    leaving: bool,
) -> Option<usize> {
    let [(start, start_tangent), (end, end_tangent)] = jets;
    let nearer = if ends.len() > 1 {
        usize::from(point.distance(end) < point.distance(start))
    } else {
        *ends.first()?
    };
    // the edge's tangent at that end, pointing out past it
    let ahead = if nearer == 0 {
        -heading.dot(start_tangent)
    } else {
        heading.dot(end_tangent)
    };
    ((leaving && ahead > 0.0) || (!leaving && ahead < 0.0)).then_some(nearer)
}

/// A stretch of an off-face run of a closed rail on an open edge that lies in span, where
/// the edge point nearest the rail is not an end ([`beyond_end_section`] finds none). Each
/// bound is the run's own crossing of its face's boundary (`None`) or the cross section of
/// the end of the edge the rail lies past on the far side of that bound (`Some(end)`, 0 the
/// edge's interval's start, 1 its end).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InSpan {
    pub from: Option<usize>,
    pub to: Option<usize>,
}

/// A crossing of a rail with its face's side edge at an end of the filleted edge that
/// [`FilletSolver::rails_fit_their_faces_judged_with_ops`] passes as past that end (#17646):
/// where the End at that end takes the rail over. Nothing past the check reads it; the
/// session's tests pin it to the End's own rail end.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(not(feature = "test-support"), allow(dead_code))] // read only by the session's tests
pub struct PassedCrossing {
    /// The rail edge in the pseudo B-rep.
    pub rail: EdgeId,
    /// The crossing's rail parameter.
    pub rail_param: f64,
    /// The rail point there.
    pub point: Point3,
    /// The end it is passed to: 0 the filleted edge's interval's start, 1 its end.
    pub end: usize,
}
