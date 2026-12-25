// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::finish` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::original_trim::OriginalSurfaceDeletion;
use super::invalid;
use super::FilletBody;
use super::FilletObject;
use crate::blend::fillet_cliff_overflow::Refusal;
use crate::blend::fillet_corner::p1::keeping_cause;
use crate::blend::fillet_executive::p3::caught;
use crate::blend::fillet_executive::p3::ErrorInfo;
use crate::blend::fillet_executive::p3::FilletExecutive;
use crate::blend::fillet_executive::p3::StitchAttempt;
use crate::blend::fillet_executive::p3::StitchSettings;
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, Result, SolidError};
use crate::geom::attribute::{ids, Attribute, Behavior, TagData};
use crate::geom::object::NotifyOperation;
use crate::geom::tol::approx_tol3d;
use crate::kernel::Kernel;
use crate::surface::procedural_blend::NetScope;
use crate::topology::brep::{p1, p3};
use crate::topology::{Brep, BrepId, EdgeId};
use std::collections::BTreeSet;

/// (#29989) the session's lists of bands that cross past their ends, meet at free ends and
/// run on along rails.
pub type BandLists = (Vec<EdgeId>, Vec<EdgeId>, Vec<EdgeId>);

pub mod separate_ends;
pub use separate_ends::OP as SEPARATE_ENDS_OP;

pub const OP: &str = "blend::fillet_executive::session::finish";

/// The operation, status and entity of a failure the executive turns into a
/// [`SolidError::FilletRefused`] when a size builds (WR-696): one that answers with an
/// upstream status, by its status rather than its variant, so a typed failure that replaced
/// an [`SolidError::Upstream`] is refused alike (#13790). Failures that stand for no
/// upstream status are passed on as they are.
pub fn refusable(error: &SolidError) -> Option<(&'static str, i32, Option<EntityRef>)> {
    error
        .upstream_status()
        .map(|code| (error.operation(), code, error.entity()))
}

/// Whether `error` is the failure a missing corner produces in the live session: a solver
/// that looks up the corner of its vertex and finds none
/// (`SessionGeometryContext::corner`, the session's
/// [`BlendFailure::FilletVertexWithoutCorner`]),
/// keeping no cause. That failure names no vertex, so which missing corner it met is not
/// checked.
pub fn is_missing_corner(error: &SolidError) -> bool {
    error.cause().is_none()
        && error.operation() == "blend::fillet_executive::session"
        && matches!(
            error.blend_failure(),
            Some(BlendFailure::FilletVertexWithoutCorner)
        )
}

/// `error` with `cause`, the error of the classification that left a vertex without a
/// corner, kept as the cause of the root of its chain ([`SolidError::root_cause`]), only
/// where that root is the failure a missing corner produces ([`is_missing_corner`]; #19803).
/// Then the operation, reason, status and site of every error in the chain stay as they
/// were, but the error is no longer equal to the one given, its message gains
/// `"; caused by {cause}"` at its end, and the predicates that follow the chain
/// ([`SolidError::is_defect`], [`SolidError::is_refusal`], [`SolidError::sized`],
/// [`SolidError::is_port_failure`], [`SolidError::is_status_answer`]) read `cause` too. Any
/// other chain is returned as it is and `cause` is dropped (the error record still holds it,
/// [`ErrorInfo::unsupported_corner_cause`]).
pub fn rooted_in(mut error: SolidError, cause: SolidError) -> SolidError {
    if !is_missing_corner(error.root_cause()) {
        return error;
    }
    let mut slot = &mut error;
    while let SolidError::Failed(failure) = slot {
        if let Some(ref mut inner) = failure.cause {
            slot = inner;
        } else {
            failure.cause = Some(cause);
            break;
        }
    }
    error
}

/// The fillet body is not built, or has no faces: a step of the executive failed
/// ([`BlendFailure::ExecutiveStepFailed`], `FILEXEC_ERR`, `SM_ERR`). The session's error info
/// says which step and why; the step's own error, where there is one, is kept as the cause.
pub fn step_failed() -> SolidError {
    SolidError::blend(OP, BlendFailure::ExecutiveStepFailed)
}

/// [`step_failed`] for `stage`, the error of the step that failed: where that step, under the
/// executive's failures that only pass it on, is the computation of a corner's edges
/// ([`BlendFailure::CornerEdgesNotComputed`]), the session fails as that step, so its failure
/// keeps the step's kind ([`crate::error::ErrorKind::CornerEdgesNotComputed`]).
pub fn step_failed_in(stage: &SolidError) -> SolidError {
    let mut at = Some(stage);
    while let Some(e) = at {
        match e.blend_failure() {
            Some(BlendFailure::CornerEdgesNotComputed) => {
                return SolidError::blend(OP, BlendFailure::CornerEdgesNotComputed);
            }
            Some(BlendFailure::ExecutiveStepFailed) => at = e.cause(),
            _ => break,
        }
    }
    step_failed()
}

/// Ordinary statuses become `None`; deferrals propagate.
pub fn ignore<T>(result: Result<T>) -> Result<Option<T>> {
    match result {
        Ok(value) => Ok(Some(value)),
        Err(error) if error.is_unported_or_cancelled() => Err(error),
        Err(_) => Ok(None),
    }
}

pub fn target_edge(object: FilletObject) -> Result<EdgeId> {
    match object {
        FilletObject::Topology(FilletBody::Target, EntityRef::Edge(edge)) => Ok(edge),
        _ => Err(invalid("object is not an actual target edge")),
    }
}

/// The topology entity of an intersector mate (an intermediate or target object).
pub const fn mate_entity(object: FilletObject) -> Option<EntityRef> {
    match object {
        FilletObject::Topology(_, entity) | FilletObject::IntermediateTopology(entity) => {
            Some(entity)
        }
        _ => None,
    }
}

/// (not upstream, WR-661) The target's boundary before filleting (each lamina edge's
/// curve, the interval between its vertices and its tolerance) and its faces. An open
/// result is kept only when its boundary is this one, cut back where a fillet meets it
/// ([`OpenInput::keeps_open_result`]). A closed input has no boundary, so a result the
/// fillet left open is never kept.
#[derive(Debug, Clone, Default)]
pub struct OpenInput {
    pub boundary: Vec<BoundaryPiece>,
    /// The target's lamina edges, sorted by id, with their vertices and their piece's
    /// index in `boundary`.
    pub edges: Vec<(EdgeId, InputEdge)>,
    /// The target's faces before filleting, sorted. Ids are never reused, so a face of
    /// the result that is not here was made by the fillet.
    pub faces: Vec<crate::topology::FaceId>,
    /// The orientation's failure, when an open result was kept in its place: the
    /// finished body must pass the level-2 check ([`OpenInput::check_kept`]).
    pub kept: Option<SolidError>,
}

pub type InputEdge = (Vec<Option<crate::topology::VertexId>>, usize);

/// A lamina edge's curve, the interval between its vertices and its tolerance.
pub type BoundaryPiece = (
    crate::curve::curve::Curve,
    crate::geom::extent1d::Extent1d,
    f64,
);

/// The lamina edges of `b` with a curve, as [`BoundaryPiece`]s, and whether every lamina
/// edge has one.
pub fn boundary_of(b: &Brep) -> Result<(Vec<(EdgeId, BoundaryPiece)>, bool)> {
    let mut pieces = Vec::new();
    let mut all = true;
    for edge in p1::edges(b, None)? {
        if !crate::topology::edgeuse::p1::edge_is_lamina(b, edge)? {
            continue;
        }
        let Some(curve) = crate::topology::edge::curve(b, edge)? else {
            all = false;
            continue;
        };
        pieces.push((
            edge,
            (
                curve.clone(),
                crate::topology::edge::interval(b, edge)?,
                crate::topology::edge::tolerance(b, edge)?,
            ),
        ));
    }
    Ok((pieces, all))
}

/// Whether `point` lies on one of `pieces`: its drop point on the piece's curve, over the
/// piece's interval, is within the larger of the piece's tolerance and `tolerance`. A
/// piece the point cannot be measured against (a failed drop, a NaN distance) counts as
/// `unmeasured_is_on`, so each caller can take the side that refuses.
pub fn on_one_of<'a>(
    k: &Kernel,
    pieces: impl IntoIterator<Item = &'a BoundaryPiece>,
    point: crate::math::Point3,
    tolerance: f64,
    unmeasured_is_on: bool,
) -> Result<bool> {
    for (curve, interval, piece_tolerance) in pieces {
        let within = piece_tolerance.max(tolerance);
        let measured = match curve.drop_point(
            k,
            interval,
            point,
            None,
            within,
            None,
            crate::geom::global_solver::SolverOperation::Minimize,
        ) {
            Ok(dropped) if dropped.success && !dropped.distance.is_nan() => {
                Some(dropped.distance <= within)
            }
            Err(error) if error.is_unported_or_cancelled() => return Err(error),
            Ok(_) | Err(_) => None,
        };
        if measured.unwrap_or(unmeasured_is_on) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Whether `curve` over `interval` is a stretch of `piece` over `piece_interval` exactly:
/// both are B-splines with the same NURB and `interval` lies inside `piece_interval`. The
/// edge then runs along the piece by identity, which needs no bound; a long edge on a
/// tight tolerance would otherwise use up the certificate's pieces.
fn same_spline_within(
    curve: &crate::curve::curve::Curve,
    piece: &crate::curve::curve::Curve,
    interval: &crate::geom::extent1d::Extent1d,
    piece_interval: &crate::geom::extent1d::Extent1d,
) -> bool {
    use crate::curve::curve::CurveKind;
    let (CurveKind::BSpline(a), CurveKind::BSpline(b)) = (curve.kind(), piece.kind()) else {
        return false;
    };
    let (Ok(a), Ok(b)) = (a.nurb_ref(), b.nurb_ref()) else {
        return false;
    };
    a == b
        && piece_interval.contains_value(interval.min(), 0.0)
        && piece_interval.contains_value(interval.max(), 0.0)
}

/// Whether the curve `curve` over `interval` runs along one of `pieces`, certified (no
/// sampled acceptance): its two ends drop onto the piece within the larger of the
/// piece's tolerance and `tolerance`, and [`curves_stay_within`] certifies that the whole
/// stretch between them stays within that distance of the piece's curve between the two
/// drop parameters. The drops only choose which stretch of the piece is compared; the
/// acceptance is the certificate. A stretch that cannot be certified on any one piece
/// (a curve that leaves the piece between its ends, one that runs over two pieces, a
/// curve kind without a speed bound, a failed drop) does not run along `pieces`.
///
/// [`curves_stay_within`]: crate::curve::curve::p8::curves_stay_within
pub fn runs_along_one_of<'a>(
    k: &Kernel,
    pieces: impl IntoIterator<Item = &'a BoundaryPiece>,
    curve: &crate::curve::curve::Curve,
    interval: &crate::geom::extent1d::Extent1d,
    tolerance: f64,
) -> Result<bool> {
    let ends = [interval.min(), interval.max()];
    let points = [
        curve.evaluate_point(k, ends[0])?,
        curve.evaluate_point(k, ends[1])?,
    ];
    for (piece, piece_interval, piece_tolerance) in pieces {
        if same_spline_within(curve, piece, interval, piece_interval) {
            return Ok(true);
        }
        let within = piece_tolerance.max(tolerance);
        let mut on_piece = [0.0; 2];
        let mut dropped_both = true;
        for (at, point) in on_piece.iter_mut().zip(points) {
            match piece.drop_point(
                k,
                piece_interval,
                point,
                None,
                within,
                None,
                crate::geom::global_solver::SolverOperation::Minimize,
            ) {
                Ok(dropped) if dropped.success && dropped.distance <= within => {
                    *at = dropped.parameter;
                }
                Err(error) if error.is_unported_or_cancelled() => return Err(error),
                Ok(_) | Err(_) => dropped_both = false,
            }
        }
        if !dropped_both {
            continue;
        }
        match crate::curve::curve::p8::curves_stay_within(
            k,
            curve,
            piece,
            [ends[0], on_piece[0]],
            [ends[1], on_piece[1]],
            within,
        ) {
            Ok(true) => return Ok(true),
            Err(error) if error.is_unported_or_cancelled() => return Err(error),
            Ok(false) | Err(_) => {}
        }
    }
    Ok(false)
}

impl OpenInput {
    /// The boundary of `target` as it is now. A lamina edge with no curve cannot be
    /// matched, so nothing lies on it.
    ///
    /// # Errors
    /// Lookup failures.
    pub fn capture(target: &Brep) -> Result<Self> {
        let (pieces, _) = boundary_of(target)?;
        let mut faces = p1::faces(target, None)?;
        faces.sort_unstable();
        let mut edges = pieces
            .iter()
            .enumerate()
            .map(|(at, (edge, _))| {
                Ok((
                    *edge,
                    (crate::topology::edge::vertices(target, *edge, None)?, at),
                ))
            })
            .collect::<Result<Vec<_>>>()?;
        edges.sort_unstable_by_key(|(edge, _)| *edge);
        Ok(Self {
            boundary: pieces.into_iter().map(|(_, piece)| piece).collect(),
            edges,
            faces,
            kept: None,
        })
    }

    /// WR-661: a body kept open in place of the orientation's failure must pass the
    /// level-2 check once the filleting is done (the edges are not valid before then:
    /// the orientation runs before the last edge updates); if it does not, that failure
    /// is returned. Nothing is checked when no open result was kept.
    ///
    /// # Errors
    /// The kept failure; those of the check.
    pub fn check_kept(&mut self, k: &mut Kernel, result: &mut Brep) -> Result<()> {
        let Some(error) = self.kept.take() else {
            return Ok(());
        };
        let check = crate::topology::brep::validation::check_brep(
            k,
            result,
            crate::topology::brep::validation::CheckLevel::Level2,
        )?;
        if check.lines().is_empty() {
            Ok(())
        } else {
            Err(error)
        }
    }

    /// WR-661: whether `result`, which the stitch left open, is kept. All of these must hold:
    /// - the input was open (it had a boundary);
    /// - every end vertex of every lamina edge of `result` lies on the input's boundary
    ///   (to the result's tolerance);
    /// - a lamina edge on a face the input had runs along the input's boundary: the
    ///   whole edge stays within the tolerance of one boundary piece, certified
    ///   ([`runs_along_one_of`]). Only an edge whose faces the fillet made
    ///   (a blend's end) may leave the boundary, with both ends on it. So the result's
    ///   boundary is the input's, cut back where a fillet meets it, and a seam the stitch
    ///   left unjoined, at any distance, is refused whenever one side of it is an input
    ///   face: its edge there runs off the boundary;
    ///
    ///   A lamina edge the input already had, with the same vertices, curve and interval
    ///   and no larger tolerance, is the input's boundary and skips both tests (a closed
    ///   rim cannot be certified along a piece);
    /// - no lamina edge of `result` lies on another one (its curve's middle point is on
    ///   no other lamina edge, and one that cannot be measured counts as on): two such
    ///   edges are a seam within the tolerance that the stitch did not join;
    /// - and, checked when the filleting is done ([`Self::check_kept`]), the finished body
    ///   passes the level-2 check.
    ///
    /// Anything else is refused: a closed input left open, or an open input that gained
    /// a boundary along an input face (a gap the stitch left, a missing face).
    ///
    /// # Errors
    /// Lookup failures; unported or cancelled curve and check steps.
    pub fn keeps_open_result(&self, k: &mut Kernel, result: &mut Brep) -> Result<bool> {
        if self.boundary.is_empty() {
            return Ok(false);
        }
        let tolerance = result.tolerance();
        let (lamina, all_have_curves) = boundary_of(result)?;
        if !all_have_curves {
            return Ok(false);
        }
        for (edge, (curve, interval, edge_tolerance)) in &lamina {
            let vertices = crate::topology::edge::vertices(result, *edge, None)?;
            let unchanged = self
                .edges
                .binary_search_by_key(edge, |(input, _)| *input)
                .ok()
                .and_then(|at| self.edges.get(at))
                .and_then(|(_, (before, piece))| Some((before, self.boundary.get(*piece)?)))
                .is_some_and(
                    |(before, (before_curve, before_interval, before_tolerance))| {
                        *before == vertices
                            && before_interval == interval
                            && edge_tolerance <= before_tolerance
                            && matches!(curve.approx_eq(k, before_curve), Ok(true))
                    },
                );
            let ends = if unchanged { Vec::new() } else { vertices };
            for vertex in ends {
                let Some(vertex) = vertex else {
                    return Ok(false);
                };
                let point = crate::topology::vertex::point(result, vertex)?;
                if !on_one_of(k, &self.boundary, point, tolerance, false)? {
                    return Ok(false);
                }
            }
            let on_input_face = crate::topology::edge::faces(result, *edge, None)?
                .iter()
                .any(|face| self.faces.binary_search(face).is_ok());
            if on_input_face
                && !unchanged
                && !runs_along_one_of(k, &self.boundary, curve, interval, tolerance)?
            {
                return Ok(false);
            }
            let middle = curve.evaluate_point(k, interval.mid())?;
            let others = lamina
                .iter()
                .filter(|(other, _)| other != edge)
                .map(|(_, piece)| piece);
            if on_one_of(k, others, middle, tolerance, true)? {
                return Ok(false);
            }
        }
        Ok(true)
    }
}
