// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse::p3` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry::topology::edgeuse::p3::*;

use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::topology::TopologyFailure;
use crate::error::{ignored, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::content::{Content, ContentId, Digest};
use crate::geom::extent1d::Extent1d;
use crate::geom::geom_utility::p1::vec_lin_comb_two_vectors;
use crate::geom::global_solver::{SolutionRequested, SolverOperation};
use crate::geom::object::ObjectRef;
use crate::geom::solution_array::ObjectKind;
use crate::geom::tol::{
    approx_tol_3d, are_same, brep_calc_edge_zone_tol_3d, context_xsect_tol_3d, gap_gain,
    xsect_tol_3d_from_zones, zone_tol3d, SmallTopoType,
};
use crate::geom::vector2d::Vec2;
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQ, EFF_ZERO_SQRT, PI};
use crate::nurbs::b_spline_curve::p1::{BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::b_spline_curve::p2::BoundingBoxRequest;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::p1::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::crv_fit::p1::ParamMethod;
use crate::query::brep::LazyBrep;
use crate::surface::surface::p2::{
    CreateUvTrimCurvePathType, DropCurveFail, DropCurveFailArgs, DropOutcome,
};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::Surface;
use crate::topology::edgeuse::p1::{
    are_seam_curves, brep_handle, calc_dist_and_dev, delete_uv_trim_curve, drop_curve_fail, edge,
    faceuse, faceuse_face, mate, max_edge_face_gap, orientation, primary_edgeuse,
    set_uv_trim_curve, tolerance, uv_trim_curve, uv_trim_curve_pointer, UvTrimCurveArg,
};
use crate::topology::edgeuse::p2::BinormalEval;
use crate::topology::{Brep, EdgeId, EdgeuseId, FaceId, ObjectHandle};

// `UNSURE` of `SmBoolean`.
use crate::error::SM_UNSURE as UNSURE;

/// [`gap_sample_key`] of `curve` over `interval` on `surface`, the edge's curve and interval
/// and the face's surface as the B-rep holds them (or evaluation copies of them,
/// [`Curve::clone_for_evaluation`], [`Surface::clone_for_evaluation`], which keep every part the
/// key reads): the same key.
pub(crate) fn gap_sample_key_of(
    k: &Kernel,
    curve: &Curve,
    interval: &Extent1d,
    surface: &Surface,
) -> Option<ContentId> {
    let mut d = fit_gap_edge_digest_of(k, curve, interval)?;
    d.tag(0x5A_3D1E);
    fit_gap_surface_key_of(d, surface)
}

/// Not upstream: the largest distance seen between the image of `trim` on `surface` and `curve`
/// at equal parameters ([`same_parameter_gap_at`]), at the parameters [`sampled_trim_gap`]
/// samples (the ends of equal pieces of `ivl` and of each knot span of the trim and of a
/// B-spline curve within it). MEASURED, not a bound. For "Certify geometry" off:
/// [`trim_same_parameter_deviation_bound`]. `None` where the trim's interval does not hold
/// `ivl`, or where an evaluation fails or a distance is not finite.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
fn sampled_same_parameter_gap(
    k: &Kernel,
    surface: &Surface,
    curve: &Curve,
    trim: &Curve,
    ivl: &Extent1d,
) -> Result<Option<f64>> {
    let trim_ivl = trim.natural_interval();
    if !(trim_ivl.min() <= ivl.min() && ivl.max() <= trim_ivl.max()) {
        return Ok(None);
    }
    let mut most = 0.0_f64;
    for t in trim_gap_parameters(k, curve, trim, ivl)? {
        k.check_cancelled(OP)?;
        match same_parameter_gap_at(k, surface, curve, trim, t) {
            Ok(d) if d.is_finite() => most = most.max(d),
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            Ok(_) | Err(_) => return Ok(None),
        }
    }
    Ok(Some(most))
}

/// Not upstream (#19910): the UV trims of a B-rep's edges as they were before a rigid move
/// ([`trims_before_move`]), for [`cover_moved_trims`].
pub struct TrimsBeforeMove {
    pub edges: Vec<EdgeBeforeMove>,
}

/// One edge of [`TrimsBeforeMove`]: its tolerance, a copy of its curve and interval, and its
/// trims.
pub struct EdgeBeforeMove {
    pub e: EdgeId,
    pub tolerance: f64,
    pub curve: Curve,
    pub range: [f64; 2],
    pub trims: Vec<TrimBeforeMove>,
}

/// One UV trim of [`EdgeBeforeMove`]: its edge use, a copy of it and of its face's surface.
pub struct TrimBeforeMove {
    pub eu: EdgeuseId,
    pub trim: Curve,
    pub surface: Surface,
}

/// Not upstream (#19910): copies of the geometry [`cover_moved_trims`] proves `edges` of `b`
/// covered by before a rigid move: each edge's curve, interval and tolerance, and each UV
/// trim of its uses with its face's surface. `None` where no tolerance is proved
/// ([`Kernel::with_sampled_trim_raise`]: a file import takes upstream's tolerances) or the
/// B-rep only validates (its tolerances do not change).
///
/// # Errors
///
/// The kernel's unported and cancelled statuses (an edge whose copy fails otherwise is not checked).
pub(crate) fn trims_before_move(
    k: &Kernel,
    b: &Brep,
    edges: &[EdgeId],
) -> Result<Option<TrimsBeforeMove>> {
    if !k.caches.prove_lazy_trim_raise || b.validate_only() {
        return Ok(None);
    }
    let mut out = Vec::new();
    for &e in edges {
        // (the check is not upstream: an edge it cannot copy is not checked, as before it; only
        // unported and cancelled work is passed on)
        match edge_before_move(b, e) {
            Ok(Some(edge)) => out.push(edge),
            Err(err) if err.is_unported_or_cancelled() => return Err(err),
            Ok(None) | Err(_) => {}
        }
    }
    Ok(Some(TrimsBeforeMove { edges: out }))
}

/// [`trims_before_move`] for one edge: `None` without a curve or a trim.
pub fn edge_before_move(b: &Brep, e: EdgeId) -> Result<Option<EdgeBeforeMove>> {
    let rec = b.edge(e)?;
    let Some(curve) = rec.curve.as_ref() else {
        return Ok(None);
    };
    let mut trims = Vec::new();
    for &eu in &rec.edgeuses {
        let Some(trim) = b.edgeuse(eu)?.uv_trim_curve.as_ref() else {
            continue;
        };
        let Some((_, surface)) = trim_pair_surface(b, eu)? else {
            continue;
        };
        trims.push(TrimBeforeMove {
            eu,
            trim: trim.clone_for_evaluation()?,
            surface,
        });
    }
    if trims.is_empty() {
        return Ok(None);
    }
    Ok(Some(EdgeBeforeMove {
        e,
        tolerance: rec.tolerance,
        curve: curve.clone_for_evaluation()?,
        range: [rec.interval.min(), rec.interval.max()],
        trims,
    }))
}

/// Not upstream (#19910): raises the tolerance of each edge a rigid move left farther from
/// one of its UV trims than the tolerance covered before the move. `m` is the move's matrix
/// ([`crate::geom::axis2_placement::Axis2Placement::matrix`]) and `before` the B-rep's trims
/// before it ([`trims_before_move`]).
///
/// The move rounds every control point of the edge curve and of the face's surface, so the
/// distance a tolerance was proved to cover (#18166) can grow by that rounding. For each trim
/// whose distance `B0` before the move is proved within the edge tolerance `T`
/// ([`trim_image_gap_bound_within`]), the distance after it is at most `‖A‖ B0 + room`
/// ([`moved_pair_data`]: the control points' rounding measured from the data before and after,
/// enclosed, with the curve's slack and the net's residual after; `‖A‖` from
/// [`affine_linear_norm_upper`]). That bound over-states the distance by up to `room`, so where
/// it is above `T` the distance after the move is also proved directly on the moved geometry
/// (the same certified enclosure): the edge is left alone where that proof shows it within
/// `T`, and raised otherwise to the smaller of the two proved bounds
/// ([`crate::topology::edge::set_tolerance`], raising its vertices with it, as
/// `SetUVTrimCurve` raises). Where the trims' data before and after differ in structure
/// ([`moved_pair_data`] is `None`), the distance after the move is proved directly instead and
/// the edge raised to it the same way. A raise is kept only where neither the raised edge's
/// tube nor a raised vertex's ball may reach topology it does not bound ([`raise_moved_edge`],
/// as [`raise_joined_edge`] keeps one); a tube that already reached at `T` withholds every
/// raise of its edge.
///
/// The tolerance covers a distance. The evaluation rounding a lowering also had to cover where
/// it was made ([`lowered_covers_rounding`]) grows with the distance from the origin and is
/// not added here: upstream's own raise does not cover it far from the origin either.
///
/// Left as the move leaves it (as upstream): a trim not proved within `T` before the move
/// (nothing was covered), a raise past the B-rep check's limit
/// ([`within_edge_tolerance_limit`]: a body the check refuses), a raise withheld because its
/// tube or a vertex ball may reach other topology, and the edge curve's distance to a face
/// whose uses hold no trim (a follow-up).
///
/// The bounds are cut at [`TRIM_BOUND_FLOOR`] of `T` (of `room` where that is larger; the
/// direct proof after the move at the raise less `T` where that is smaller), not of the fit
/// tolerance ([`fit_tolerance`] measures gaps): a bound only matters here where it is close to
/// `T`, or to the raise.
///
/// [`trim_image_gap_bound_within`]: crate::query::curve_surface_gap::trim_image_gap_bound_within
/// [`moved_pair_data`]: crate::query::curve_surface_gap::moved_pair_data
/// [`affine_linear_norm_upper`]: crate::query::curve_surface_gap::affine_linear_norm_upper
///
/// # Errors
///
/// The kernel's unported and cancelled statuses (an edge whose check fails otherwise keeps what the
/// move left it).
pub(crate) fn cover_moved_trims(
    k: &Kernel,
    b: &mut Brep,
    before: &TrimsBeforeMove,
    m: [[f64; 4]; 4],
) -> Result<()> {
    cover_moved_trims_in(k, b, before, m, false, None)
}

/// [`cover_moved_trims`]; with `direct_past_tol` (#22596: a temporary move's round trip,
/// [`prove_temporary_move`]), a trim whose data before and after differ by the tolerance or
/// more (`room`, an edge the operation in between changed) is proved directly on the data
/// after, as where they differ in structure, instead of bisecting the data before down to a
/// cutoff at or below zero. With `left` (#22596: the move back's proof after the round trip's,
/// [`prove_temporary_move`]), each edge's tolerance as the move left it, before an earlier
/// proof raised it: an edge that proof raised is still proved, against the tolerance its trims
/// were covered within before the move, and raised further only past the earlier raise.
fn cover_moved_trims_in(
    k: &Kernel,
    b: &mut Brep,
    before: &TrimsBeforeMove,
    m: [[f64; 4]; 4],
    direct_past_tol: bool,
    left: Option<&std::collections::BTreeMap<EdgeId, f64>>,
) -> Result<()> {
    let Some(norm) = crate::query::curve_surface_gap::affine_linear_norm_upper(m) else {
        return Ok(());
    };
    let limit = crate::geom::tol::LARGE_SMALL_SIZE_RATIO * b.tolerance();
    for edge in &before.edges {
        // (the check is not upstream: an edge it cannot read or raise keeps what the move left
        // it, as before it; only unported and cancelled work is passed on)
        let moved_left = left.and_then(|l| l.get(&edge.e)).copied();
        if let Err(err) = cover_moved_edge(k, b, edge, m, norm, limit, direct_past_tol, moved_left)
        {
            if err.is_unported_or_cancelled() {
                return Err(err);
            }
        }
    }
    Ok(())
}

/// Not upstream (#22596): what a temporary move of a B-rep keeps between the move away and the
/// move back ([`crate::topology::brep::p5::transform_temporarily`]): the geometry the move back
/// sets back where the operation in between left it as the move away left it, and the trims the
/// move back proves against.
///
/// A boolean whose operands lie far from the origin moves both to the origin and back
/// (`boolean::merge::p1::temporary_brep_transform`). Each rigid move proves every trim of the
/// moved body covered again ([`cover_moved_trims`]), so the trims of every earlier cut were
/// bisected on both moves of every later boolean, and the round trip rounded the body's
/// geometry a little each time: far from the origin, each cut cost more than the one before.
/// Empty until the move away, which fills it; the move back takes it.
#[derive(Default)]
pub struct TemporaryMove {
    away: Option<MovedAway>,
    /// The geometry before the move away and its content after it
    /// ([`crate::topology::brep::p5`]'s `KeptGeometry`).
    pub(crate) geometry: Option<crate::topology::brep::p5::KeptGeometry>,
}

/// [`TemporaryMove`] after the move away: the trims as they were before it of the edges the
/// move away left unproved (for the move back's proof, [`TrimsBeforeMove`]; `None` where the
/// B-rep proves no trims), and the content of each of those edges before and after it
/// ([`edge_move_content`]).
pub struct MovedAway {
    pub before: Option<TrimsBeforeMove>,
    pub contents: std::collections::BTreeMap<EdgeId, [ContentId; 2]>,
}

/// Not upstream (#22596): the content of edge `e` that its trim proof ([`cover_moved_edge`])
/// reads, bit for bit ([`crate::geom::content`]): the edge's tolerance, interval and curve, and
/// each use's UV trim and its face's surface, in the edge's use order. Two edges with equal
/// contents lie at the same distances from their trims' images. `None` where a part has no
/// digest, the edge no curve, or a face's surface keeps a definition (it moves with its net, so
/// the move back does not set it back: [`crate::surface::surface::Surface::restore_kind`]).
pub fn edge_move_content(b: &Brep, e: EdgeId) -> Result<Option<ContentId>> {
    let rec = b.edge(e)?;
    let Some(curve) = rec.curve.as_ref() else {
        return Ok(None);
    };
    let mut d = Digest::new();
    d.tag(0x7E_AD_5A_1F);
    d.f64(rec.tolerance);
    if rec.interval.content(&mut d).is_none() || curve.content(&mut d).is_none() {
        return Ok(None);
    }
    d.usize(rec.edgeuses.len());
    for &eu in &rec.edgeuses {
        let surface = match faceuse(b, eu)? {
            Some(fu) => match faceuse_face(b, fu)? {
                Some(f) => b.face(f)?.surface.as_ref(),
                None => None,
            },
            None => None,
        };
        if surface.is_some_and(Surface::keeps_definition) {
            return Ok(None);
        }
        if b.edgeuse(eu)?.uv_trim_curve.content(&mut d).is_none()
            || surface.content(&mut d).is_none()
        {
            return Ok(None);
        }
    }
    Ok(Some(d.finish()))
}

/// [`edge_move_content`] of each of `edges` that has one.
fn edge_move_contents(
    b: &Brep,
    edges: &[EdgeId],
) -> Result<std::collections::BTreeMap<EdgeId, ContentId>> {
    let mut out = std::collections::BTreeMap::new();
    for &e in edges {
        if let Some(c) = edge_move_content(b, e)? {
            out.insert(e, c);
        }
    }
    Ok(out)
}

/// What [`prove_temporary_move`] needs from before a temporary move: the trims to prove
/// against and, on the move away, the edges' contents before it.
pub struct BeforeTemporaryMove {
    pub trims: Option<TrimsBeforeMove>,
    pub contents: Option<std::collections::BTreeMap<EdgeId, ContentId>>,
    /// On the move back: what the move away kept, and the edges the operation in between left
    /// as the move away left them.
    pub back: Option<(MovedAway, std::collections::BTreeSet<EdgeId>)>,
}

/// Not upstream (#22596): [`trims_before_move`] for a temporary move of `b` (`kept`, see
/// [`TemporaryMove`]). On the move away, every edge's trims and the content of each edge that
/// has one. On the move back, only the trims of the edges the operation in between changed (or
/// that the move away could not keep): an edge whose content is the one the move away left it
/// (the operation did not touch it) is set back, or proved against its trims from before the
/// move away instead ([`prove_temporary_move`]).
///
/// # Errors
///
/// As [`trims_before_move`].
pub(crate) fn before_temporary_move(
    k: &Kernel,
    b: &Brep,
    kept: &mut TemporaryMove,
) -> Result<BeforeTemporaryMove> {
    let edges = crate::topology::brep::p5::brep_edges(b)?;
    let Some(away) = kept.away.take() else {
        let trims = trims_before_move(k, b, &edges)?;
        let contents = match trims {
            Some(_) => Some(edge_move_contents(b, &edges)?),
            None => None,
        };
        return Ok(BeforeTemporaryMove {
            trims,
            contents,
            back: None,
        });
    };
    let now = edge_move_contents(b, &edges)?;
    let (untouched, changed): (Vec<EdgeId>, Vec<EdgeId>) =
        edges
            .iter()
            .copied()
            .partition(|e| match (now.get(e), away.contents.get(e)) {
                (Some(now), Some([_, after_away])) => now == after_away,
                _ => false,
            });
    Ok(BeforeTemporaryMove {
        trims: trims_before_move(k, b, &changed)?,
        contents: None,
        back: Some((away, untouched.into_iter().collect())),
    })
}

/// Not upstream (#22596): [`cover_moved_trims`] for a temporary move of `b` by `m`, with what
/// [`before_temporary_move`] kept before it.
///
/// The move away proves, as any move, the trims of each edge it cannot keep: an edge without a
/// content ([`edge_move_content`]: a curve or surface without a digest, such as a blend's, or a
/// surface that keeps a definition). The move back cannot set such an edge back, and proves it
/// again as any move. The move away keeps the trims and contents of every other edge for the
/// move back, which proves:
///
/// - each edge the operation in between changed, first against its trims before the move away
///   with the identity for the map: the bound is measured from the data before the move away
///   and after the move back ([`moved_pair_data`]'s `room`, which holds for any map the data
///   after lies within that room of, and where the data differ in structure, or by more than the
///   tolerance, the distance after is proved directly on the data after), so it covers both
///   moves and the operation's change; then against its trims before the move back, as any move
///   proves it, against the tolerance the move back left the edge where the first raised it
///   (those trims include the uses the operation made, which the first does not know), and
///   raised only past the first's raise;
/// - each edge it did not change whose content is again the one it had before the move away
///   (the move back set it back bit for bit): nothing, since its distances to its trims'
///   images are the ones before the move away;
/// - each other edge it did not change (the round trip still rounded its data, which setting
///   back makes the exception) against its trims before the move away, with the identity.
///
/// While the operands lie away, the trims of the edges kept are not proved: the operation works
/// on the tolerances those edges had before the move away, as it does on operands near the
/// origin, which do not move.
///
/// A trim kept from before the move away whose edge use the edge no longer has (the operation
/// rebuilt the edge's uses) is not proved against: the proof reads the trim by its use. An edge
/// the operation did not change keeps its uses, so this drops trims of changed edges only
/// (checked in debug builds); those are proved against their trims before the move back.
///
/// [`moved_pair_data`]: crate::query::curve_surface_gap::moved_pair_data
///
/// # Errors
///
/// As [`cover_moved_trims`].
pub fn prove_temporary_move(
    k: &Kernel,
    b: &mut Brep,
    before: BeforeTemporaryMove,
    m: [[f64; 4]; 4],
    kept: &mut TemporaryMove,
) -> Result<()> {
    let BeforeTemporaryMove {
        trims,
        contents,
        back,
    } = before;
    let Some((away, untouched)) = back else {
        let (Some(trims), Some(before_away)) = (trims, contents) else {
            return Ok(());
        };
        let edges: Vec<EdgeId> = before_away.keys().copied().collect();
        let after = edge_move_contents(b, &edges)?;
        let contents: std::collections::BTreeMap<EdgeId, [ContentId; 2]> = before_away
            .into_iter()
            .filter_map(|(e, c0)| after.get(&e).map(|&c1| (e, [c0, c1])))
            .collect();
        let (keep, prove): (Vec<EdgeBeforeMove>, Vec<EdgeBeforeMove>) = trims
            .edges
            .into_iter()
            .partition(|edge| contents.contains_key(&edge.e));
        cover_moved_trims(k, b, &TrimsBeforeMove { edges: prove }, m)?;
        kept.away = Some(MovedAway {
            before: Some(TrimsBeforeMove { edges: keep }),
            contents,
        });
        return Ok(());
    };
    // (the edges kept from before the move away that the round trip did not bring back bit for
    // bit: those the operation changed, and any it did not that setting back missed)
    let mut round_trip = away.before.unwrap_or(TrimsBeforeMove { edges: Vec::new() });
    let mut proved = Vec::new();
    for mut edge in std::mem::take(&mut round_trip.edges) {
        let Some([before_away, _]) = away.contents.get(&edge.e) else {
            continue;
        };
        let Ok(rec) = b.edge(edge.e) else {
            continue;
        };
        let is_untouched = untouched.contains(&edge.e);
        if is_untouched && edge_move_content(b, edge.e)? == Some(*before_away) {
            continue;
        }
        let uses = rec.edgeuses.clone();
        let had = edge.trims.len();
        edge.trims.retain(|t| uses.contains(&t.eu));
        debug_assert!(
            !is_untouched || edge.trims.len() == had,
            "an edge the operation did not change lost an edge use"
        );
        if !edge.trims.is_empty() {
            proved.push(edge);
        }
    }
    round_trip.edges = proved;
    // (the tolerances the move back left the edges it proves next: the round trip's proof
    // below may raise one of them, and that edge's trims before the move back, which include
    // the uses the operation made and the round trip does not know, are still proved against
    // the tolerance they were covered within; CodeRabbit on #26342)
    let left: std::collections::BTreeMap<EdgeId, f64> = match &trims {
        Some(trims) => trims
            .edges
            .iter()
            .filter_map(|edge| Some((edge.e, b.edge(edge.e).ok()?.tolerance)))
            .collect(),
        None => std::collections::BTreeMap::new(),
    };
    cover_moved_trims_in(k, b, &round_trip, ROUND_TRIP, true, None)?;
    if let Some(trims) = &trims {
        cover_moved_trims_in(k, b, trims, m, false, Some(&left))?;
    }
    Ok(())
}

/// The map [`prove_temporary_move`] proves a temporary move's round trip as: the identity, the
/// data after the move back measured from the data before the move away.
pub const ROUND_TRIP: [[f64; 4]; 4] = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

/// Not upstream (#22467): the most pieces [`cover_moved_edge`]'s pre-move bound bisects a trim
/// into while its evaluated endpoints stay within its cutoff (`covered`, or the step
/// [`pre_move_cutoff`] gives; as `KEEP_COVERED_PIECES` in `topology::face::p2`): enough to close smooth arcs in one halving of the 32 first pieces
/// (`32 + 64 = 96 <= 128`) while stopping trims running into a collapsed pole from bisecting
/// to `MAX_PIECES`. Once any endpoint exceeds the cutoff, the bisection lifts the cap to
/// `MAX_PIECES` and proves the full bound.
pub const MOVE_COVER_PIECES: usize = 128;

/// Not upstream (solidcore#3513): the steps of [`pre_move_cutoff`]'s ladder, in
/// [`TRIM_BOUND_FLOOR`]s of `T` below `T`. The last is about half of `T`: a move whose rounding
/// takes more than half of the tolerance (far from the origin) is asked at its own `covered`,
/// as every move was before.
const PRE_MOVE_CUTOFF_STEPS: [f64; 10] =
    [1.0, 2.0, 4.0, 8.0, 16.0, 32.0, 64.0, 128.0, 256.0, 512.0];

/// Not upstream (solidcore#3513): the cutoff [`cover_moved_edge`] asks the bound before a move
/// at, for an edge tolerance `tol` that the move leaves a distance `covered` of: the largest step
/// `tol - s TRIM_BOUND_FLOOR tol` ([`PRE_MOVE_CUTOFF_STEPS`]) at most `covered`, or `None` where
/// none is (the caller asks at `covered`).
///
/// The bound before the move is a question about the trims before it, which every copy of one
/// body holds bit for bit; it depends on the move only through its cutoff, and `covered` comes
/// from the move's rounding and its norm. Asked at `covered`, the memo of trim bounds (keyed by
/// the cutoff bit for bit) answered it for no other move, so each instance of an assembly placed
/// by its own move proved every trim of its body again. A step depends on `tol` alone: moves
/// whose `covered` falls between the same two steps ask the same question, and the memo answers
/// it after the first. A bound within the step is within `covered`. The caller asks a bound
/// above `covered` and an unproved trim again at `covered`, and raises on that answer. It takes
/// two other answers from the step, as asking at `covered` would take them, leaving the edge as
/// the move left it: a capped bisection (every end it evaluated is within the step, so within
/// `covered`) and a gap past `T`. Asked at `covered`, whose bisection cuts fewer pieces, such a
/// trim may instead close within `T` above `covered` and be raised; asking again for these
/// would bisect them for every move again. The step's margin below `T` is at most twice the
/// one `covered` leaves, or one [`TRIM_BOUND_FLOOR`] of `T` where that is smaller. The step
/// needs no enclosure: it is only compared with `covered`, exactly.
pub fn pre_move_cutoff(tol: f64, covered: f64) -> Option<f64> {
    PRE_MOVE_CUTOFF_STEPS
        .iter()
        .map(|&s| tol - s * TRIM_BOUND_FLOOR * tol)
        .find(|&step| step <= covered)
}

/// Whether the upper 3x3 linear block of `m` is the exact identity (a pure translation).
pub fn is_identity_linear(m: [[f64; 4]; 4]) -> bool {
    let [[a, b, c, _], [d, e, f, _], [g, h, i, _], _] = m;
    a == 1.0
        && b == 0.0
        && c == 0.0
        && d == 0.0
        && e == 1.0
        && f == 0.0
        && g == 0.0
        && h == 0.0
        && i == 1.0
}

/// [`cover_moved_trims`] for one edge: `m` is the move's matrix, `norm` its `‖A‖` and `limit`
/// the B-rep check's edge tolerance limit; `direct_past_tol` as [`cover_moved_trims_in`];
/// `moved_left`, where an earlier proof may have raised the edge since the move, the
/// tolerance the move left it ([`cover_moved_trims_in`]'s `left`).
#[allow(clippy::too_many_arguments)]
fn cover_moved_edge(
    k: &Kernel,
    b: &mut Brep,
    edge: &EdgeBeforeMove,
    m: [[f64; 4]; 4],
    norm: f64,
    limit: f64,
    direct_past_tol: bool,
    moved_left: Option<f64>,
) -> Result<()> {
    use crate::blend::fillet_section::interval::Ivl;
    use crate::query::curve_surface_gap::{
        moved_pair_data, trim_image_gap_bound_for_move, TrimBoundOutcome,
    };

    // (each of a sum's or product's roundings is at most one `EPSILON` relative: `4 EPSILON`
    // rounds the few here up)
    let up = |x: f64| x * (1.0 + 4.0 * f64::EPSILON);
    let pure_translation = is_identity_linear(m);
    let rec = b.edge(edge.e)?;
    // (`now` the edge's tolerance; `tol` the one the move left it, which an earlier proof of
    // the same move back may have raised to `now`: the trims are proved against `tol`, and the
    // edge raised only past `now`)
    let now = rec.tolerance;
    let tol = moved_left.unwrap_or(now);
    let range = [rec.interval.min(), rec.interval.max()];
    let Some(curve) = rec.curve.as_ref() else {
        return Ok(());
    };
    let curve = curve.clone_for_evaluation()?;
    // (a tolerance the move changed is not the one proved; nor one lowered since)
    if tol.to_bits() != edge.tolerance.to_bits() || !(tol.is_finite() && tol > 0.0) || now < tol {
        return Ok(());
    }
    let floor = TRIM_BOUND_FLOOR * tol;
    let mut need = 0.0_f64;
    for t in &edge.trims {
        let Some(trim) = b.edgeuse(t.eu)?.uv_trim_curve.as_ref() else {
            continue;
        };
        k.work_counters.add_moved_trim_proved();
        let trim = trim.clone_for_evaluation()?;
        let Some((_, surface)) = trim_pair_surface(b, t.eu)? else {
            continue;
        };
        let moved = if range == edge.range {
            moved_pair_data(
                k,
                (&t.surface, &edge.curve, &t.trim),
                (&surface, &curve, &trim),
                range,
                m,
            )?
        } else {
            None
        }
        .filter(|p| !(direct_past_tol && p.room() >= tol));
        if let Some(moved) = moved {
            let room = moved.room();
            // (a pure translation with zero rounding room cannot enlarge any covered distance)
            if pure_translation && room == 0.0 {
                continue;
            }
            // (a distance before the move within `covered` stays within `T` after it)
            let covered = ((Ivl::from(tol) - Ivl::from(room)) / Ivl::from(norm)).lo;
            // (the raise `‖A‖ B0 + room` is wanted to [`TRIM_BOUND_FLOOR`] of itself, not
            // of `T`: where `room` passes `T`, a `B0` cut finer than a thousandth of
            // `room` changes the raise by less, and a floor of `T` cuts each piece of a
            // tightly lowered edge down to its own rounding)
            let bound_floor = TRIM_BOUND_FLOOR * tol.max(room);
            // (while `covered > bound_floor`, every bound <= `covered` skips without using its
            // value, and capping bisection to [`MOVE_COVER_PIECES`] stops trims that never close
            // — such as a ball corner's collapsed-pole trims — from spending `MAX_PIECES`,
            // lifting the cap to `MAX_PIECES` as soon as any endpoint exceeds the cutoff, as
            // `keep_trim_covered` in `topology::face::p2` caps at `KEEP_COVERED_PIECES` and
            // raises nothing when stopped. Where `room` itself threatens `T`
            // (`covered <= bound_floor`), run uncapped and without the within-`enough` fast
            // paths so `b0`'s exact value matches upstream.)
            let can_fast_cover = covered > bound_floor;
            let budget = can_fast_cover.then_some(MOVE_COVER_PIECES);
            let ask = |enough: f64| {
                moved.bound_before(
                    k,
                    &t.surface,
                    &edge.curve,
                    &t.trim,
                    bound_floor,
                    [enough, tol],
                    budget,
                    can_fast_cover,
                )
            };
            // (solidcore#3513: asked first at a step of `T` at most `covered`, so later copies
            // moved by other moves read it back from the memo of trim bounds. Only a bound
            // within `covered`, a capped bisection and a gap past `T` are taken from the step
            // ([`pre_move_cutoff`]); a bound above `covered` and an unproved trim are asked
            // again at `covered`, so a raise is decided on the answer asking at `covered` gives.)
            let at_covered = covered.max(bound_floor);
            let step = pre_move_cutoff(tol, covered).filter(|_| can_fast_cover);
            let mut outcome = ask(step.unwrap_or(at_covered))?;
            let settled = |o: TrimBoundOutcome| match o {
                TrimBoundOutcome::Proved(b0) => b0 <= covered,
                TrimBoundOutcome::BudgetStopped | TrimBoundOutcome::ExceedsOver => true,
                TrimBoundOutcome::Unproved => false,
            };
            if step.is_some() && !settled(outcome) {
                outcome = ask(at_covered)?;
            }
            let b0 = match outcome {
                TrimBoundOutcome::Proved(b0) if b0.is_finite() => b0,
                TrimBoundOutcome::BudgetStopped
                | TrimBoundOutcome::ExceedsOver
                | TrimBoundOutcome::Unproved
                | TrimBoundOutcome::Proved(_) => continue,
            };
            let raise = up((Ivl::from(norm) * Ivl::from(b0) + Ivl::from(room)).hi);
            if b0 <= covered || !(raise.is_finite() && raise > tol) {
                continue;
            }
            // (`‖A‖ B0 + room` encloses the distance after the move from the one before it,
            // and over-states it by up to `room`: where it passes `T`, the distance after the
            // move is proved directly too, on the moved geometry, and the edge is raised only
            // where that proof does not show it within `T`, to the smaller of the two proved
            // bounds. The direct bound is the same certified enclosure over the whole trim as
            // `B0` (rounded interval arithmetic, outward); its floor only says where pieces
            // stop being cut, never what the bound is. It is `raise - T`, at most
            // [`TRIM_BOUND_FLOOR`] of `T`: a direct bound coarser than the raise itself cannot
            // replace it. `topology.brep_mirror` edge 13: `T` 6.931683163198159e-3,
            // `‖A‖ B0 + room` 6.931683163276889e-3, proved directly within
            // 6.9316831631875565e-3, so not raised.)
            let direct_floor = (raise - tol).min(TRIM_BOUND_FLOOR * tol);
            let direct = moved.bound_after(
                k,
                &surface,
                &curve,
                &trim,
                direct_floor,
                [tol, raise],
                None,
                true,
            )?;
            match direct {
                TrimBoundOutcome::Proved(b1) if b1.is_finite() && b1 <= tol => {}
                TrimBoundOutcome::Proved(b1) if b1.is_finite() => need = need.max(b1.min(raise)),
                _ => need = need.max(raise),
            }
            continue;
        }
        // (the structure changed or the trim's control points lie outside the net's knot
        // box: the distance after the move is proved directly, for a trim covered before it,
        // using the same `MOVE_COVER_PIECES` budget as the `moved` branch so trims that never
        // close on a pole or C^0 knot line do not spend `MAX_PIECES` while every endpoint
        // stays within `tol`, while lifting the cap to `MAX_PIECES` if any endpoint of `b1`
        // exceeds `tol`)
        let covered_before = trim_image_gap_bound_for_move(
            k,
            &t.surface,
            &edge.curve,
            &t.trim,
            edge.range,
            floor,
            [tol, tol],
            Some(MOVE_COVER_PIECES),
        )?;
        if !matches!(covered_before, Some(b0) if b0.is_finite()) {
            continue;
        }
        let b1 = trim_image_gap_bound_for_move(
            k,
            &surface,
            &curve,
            &trim,
            range,
            floor,
            [tol, limit],
            Some(MOVE_COVER_PIECES),
        )?;
        if let Some(b1) = b1.filter(|&b1| b1.is_finite() && b1 > tol) {
            need = need.max(b1);
        }
    }
    if need > now && need.is_finite() && within_edge_tolerance_limit(b, need) {
        raise_moved_edge(k, b, edge.e, need)?;
    }
    Ok(())
}

/// [`cover_moved_edge`]'s raise of `e` to `need`, as [`raise_joined_edge`] keeps one: the edge
/// is raised with its end vertices ([`crate::topology::edge::set_tolerance`]), and the raise is
/// kept only where neither the edge's tube nor a raised vertex's ball may reach topology it
/// does not bound (a proof that fails counts as reaching); otherwise the edge and its end
/// vertices get back the tolerances the move left them.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; the reach proofs' unported and cancelled
/// statuses (the tolerances restored first).
fn raise_moved_edge(k: &Kernel, b: &mut Brep, e: EdgeId, need: f64) -> Result<()> {
    let was = b.edge(e)?.tolerance;
    let mut ends = Vec::new();
    let (v0, v1) = crate::topology::edge::start_end_vertices(b, e)?;
    for v in [v0, v1].into_iter().flatten() {
        if !ends.iter().any(|&(u, _)| u == v) {
            ends.push((v, b.vertex(v)?.tolerance));
        }
    }
    let restore = |b: &mut Brep| -> Result<()> {
        b.edge_mut(e)?.tolerance = was;
        for &(v, t) in &ends {
            b.vertex_mut(v)?.tolerance = t;
        }
        Ok(())
    };
    let reaches = (|| -> Result<bool> {
        crate::topology::edge::set_tolerance(b, e, need, true, true)?;
        let mut reaches = ignored(crate::topology::brep::validation::edge_tube_reaches(
            k, b, e,
        ))?
        .unwrap_or(true);
        for &(v, t) in &ends {
            if !reaches && b.vertex(v)?.tolerance > t {
                reaches = ignored(crate::topology::brep::validation::vertex_ball_reaches(
                    k, b, v,
                ))?
                .unwrap_or(true);
            }
        }
        Ok(reaches)
    })();
    match reaches {
        Ok(false) => Ok(()),
        Ok(true) => restore(b),
        Err(err) => {
            restore(b)?;
            Err(err)
        }
    }
}

/// Not upstream (#18166): raises `e`'s tolerance to cover the proved distance of its curve to
/// the surface of each face of `faces` that a stitch's joins gave it (`GlueEdges`: the faces
/// of the edges they deleted), where none of `e`'s uses on that face holds a UV trim (a trim
/// raised the tolerance for its own face when it was set). The stitch runs this when its
/// operation ends, on the final trims, faces and curve
/// ([`crate::heal::stitch::p1::Stitch::finish_joins`]). A join keeps `e`'s curve for the
/// deleted edge's faces and raises the tolerance to the two curves' distance only
/// (`UpdateObjectTolerance`), which does not cover that curve's distance to those faces: the
/// deleted edge's own tolerance covered its own curve there (`heal.stitch_p2` `cov_tjunc8`: a
/// face joined 2.43e-4 from the kept curve under a tolerance of 2.18e-4). A face with no
/// finite bound, or whose bound is within the tolerance, is left as upstream leaves it, and
/// so is one whose bound is past the B-rep check's edge tolerance limit
/// ([`within_edge_tolerance_limit`]) and either more than [`COVER_CONVERGED`] times the largest
/// distance sampled from the edge to its surface ([`sampled_face_gap`]) or not sampled at all
/// (no curve or surface, or a sample not evaluated or dropped): UNPROVED, below. A bound past
/// the limit within that factor of the samples is still a proved raise: the tolerance goes to
/// the proved bound, which covers the face whatever the samples say, and the samples only rule
/// out a bound so loose it is an enclosure that did not converge (a bound the samples let
/// through is still a proved cover, at worst a loose one).
///
/// The tolerance is raised to the face's proved bound only, never to a sample (a raise covers a
/// proved distance, never an assumed one: `primitive.api_primitives` gen0353, an ellipse at
/// `z = 4.5e8` 1.2e-7 from its faces by samples, is bounded far from the origin only at
/// 4.76e4, and to 1e-6 by the enclosure moved to the curve, `query::curve_surface_gap`
/// `recentred_retry`). The join's own distance is no bound: the stitch samples it (five or
/// ten points, none for two lines), and on `cov_tjunc8` it is 0 under a deleted-edge
/// tolerance of 1e-5, where the kept curve is 2.43e-4 from the face.
///
/// After a raise, the faces' own bounds are settled at the raised tolerance
/// ([`settle_face_bounds`]): each bound is cut to a thousandth of the fit, and the fit after
/// the raise is the raised tolerance, at which a bound can come out a rounding above the one
/// it raised to, leaving the edge short of the face by its own measure. The raised edge is
/// then raised to cover its UV trims ([`cover_raised_trims`]) and its vertices the ends of
/// their edges ([`cover_vertex_ends`]). A joined edge no face raised covers its trims after
/// the stitch's orientation, on the trims the B-rep ends with ([`cover_joined_trims`]).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of `curve_face_gap_bound_within`.
pub(crate) fn cover_joined_faces(
    k: &Kernel,
    b: &mut Brep,
    e: EdgeId,
    faces: &[FaceId],
    ahead: &mut JoinedBoundsAhead,
) -> Result<()> {
    let trimmed = trimmed_faces(b, e)?;
    let mut done: Vec<FaceId> = Vec::new();
    // (the faces with a proved bound, and whether any face raised)
    let mut settle: Vec<(FaceId, f64)> = Vec::new();
    let mut raised = false;
    for &f in faces {
        if done.contains(&f) || trimmed.contains(&f) {
            continue;
        }
        done.push(f);
        if !crate::topology::edge::faces(b, e, None)?.contains(&f) {
            continue;
        }
        let tol = b.edge(e)?.tolerance;
        let fit = fit_tolerance(k, b, e)?;
        // (the bound worked out ahead where it was taken at this tolerance and fit, else here:
        // the same query on the same curve and surface, so the same bound)
        let bound = match ahead.take(k, e, f, tol, fit) {
            Some(taken) => taken.gap,
            None => edge_face_gap_bound(k, b, e, f, fit, [tol, f64::INFINITY])?,
        };
        let Some(gap) = bound.filter(|g| g.is_finite()) else {
            continue;
        };
        // Past the limit (#18166): a bound the B-rep check refuses as an edge tolerance is a
        // proved raise taken only where the edge is seen that far from the face: at least
        // `1 / COVER_CONVERGED` (half) of it at a sample ([`sampled_face_gap`]; a stitch
        // over a real gap, as in `heal.stitch_p1`/`heal.stitch_p2`, where the gaps measured
        // 1.01e-2 to 1.02; the edge then covers
        // the face, and fails the B-rep check's test 59 as
        // [`within_edge_tolerance_limit`] says). Otherwise (the UNPROVED fallback) it is the
        // enclosure not converging (`create_cylindrical_box` at radius 1e4, thickness 1e-3:
        // 3.49 for a joined arc whose samples lie within rounding of the cylinder, B-rep
        // tolerance 1e-5), and the edge is left as upstream leaves it, not proved to cover the
        // face. The sample never stands in for a proof: it only chooses between the proved bound
        // and upstream's value, and the tolerance is set to one of those, never to a sample.
        // It may choose because the distance from a point of the curve to the surface is a
        // lower bound on the greatest gap, which the proved bound encloses: a bound within
        // twice it has converged. A sample as computed is that distance only when the
        // surface's drop finds the nearest point, which it does not certify; otherwise it is
        // larger (see [`sampled_face_gap`]). An overstated sample can only take the proved
        // bound (covering the face, if loosely), never an unproved value.
        // (the settling's re-bound, at the coarser fit of the raised tolerance, is held to the
        // same rule: under the limit for a bound taken under it, within the sampled gate's
        // reach for one taken past it)
        let reach = if within_edge_tolerance_limit(b, gap) {
            crate::geom::tol::LARGE_SMALL_SIZE_RATIO * b.tolerance()
        } else {
            match sampled_face_gap(k, b, e, f)? {
                Some(seen) if gap <= COVER_CONVERGED * seen => COVER_CONVERGED * seen,
                _ => continue,
            }
        };
        settle.push((f, reach));
        if gap > tol {
            crate::topology::edge::set_tolerance(b, e, gap, true, true)?;
            raised = true;
        }
    }
    if raised {
        settle_face_bounds(k, b, e, &settle)?;
        cover_raised_trims(k, b, e, true)?;
        cover_vertex_ends(k, b, e)?;
    }
    Ok(())
}

/// The faces of `e` whose edge use has a UV trim (the faces [`cover_joined_faces`] leaves to
/// [`cover_joined_trims`]).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
fn trimmed_faces(b: &Brep, e: EdgeId) -> Result<Vec<FaceId>> {
    let mut trimmed: Vec<FaceId> = Vec::new();
    for &x in &b.edge(e)?.edgeuses {
        if b.edgeuse(x)?.uv_trim_curve.is_none() {
            continue;
        }
        if let Some(fu) = faceuse(b, x)? {
            if let Some(f) = faceuse_face(b, fu)? {
                trimmed.push(f);
            }
        }
    }
    Ok(trimmed)
}

/// Not upstream: the face bounds [`cover_joined_faces`] takes for the edges a stitch joined,
/// worked out ahead, beside each other ([`crate::beside::work_out_beside`]), on the B-rep as the
/// stitch's covers start. Each is kept with the edge tolerance and fit it was taken at
/// ([`edge_face_gap_bound`]'s only inputs besides the edge's curve and interval and the face's
/// surface and domain, which no cover changes: a cover only raises edge and vertex
/// tolerances). The cover takes a bound from here only where its edge's tolerance and fit are
/// still those, bit for bit, so it takes the same bound it would work out itself, with the work
/// that bound counted; any other is worked out by the cover as before.
#[derive(Default)]
pub struct JoinedBoundsAhead {
    pub bounds: std::collections::BTreeMap<(EdgeId, FaceId), BoundAhead>,
}

/// A bound [`JoinedBoundsAhead::take`] gave: `gap` as [`edge_face_gap_bound`] answers (`None`
/// where it is not enclosed).
pub struct TakenBound {
    pub gap: Option<f64>,
}

/// One bound of [`JoinedBoundsAhead`]: the tolerance and fit it was taken at (their bits) and
/// the bound with the work it counted.
pub struct BoundAhead {
    tolerance: u64,
    fit: u64,
    bound: crate::beside::Beside<Option<f64>>,
}

impl JoinedBoundsAhead {
    /// The bounds of `edges` (each with the faces the stitch joined it to, as
    /// [`cover_joined_faces`] is given them) worked out beside each other on `b`: those the
    /// covers will ask for first, each edge's faces that hold it without a UV trim, at the
    /// edge's tolerance and fit as they stand. Empty where the kernel works alone
    /// ([`crate::beside::works_alone`]), for fewer than two bounds, or where the workers do
    /// not run. Nothing here fails: an edge whose faces, trims or fit cannot be read, and a
    /// bound that fails, are left out, and the cover works them out (and fails) itself.
    pub fn new(k: &Kernel, b: &mut Brep, edges: &[(EdgeId, Vec<FaceId>)]) -> Self {
        if crate::beside::works_alone(k) {
            return Self::default();
        }
        let mut pairs: Vec<(EdgeId, FaceId, f64, f64)> = Vec::new();
        for (e, faces) in edges {
            let e = *e;
            let (Ok(tol), Ok(trimmed), Ok(holding)) = (
                b.edge(e).map(|edge| edge.tolerance),
                trimmed_faces(b, e),
                crate::topology::edge::faces(b, e, None),
            ) else {
                continue;
            };
            let mut asked: Vec<FaceId> = Vec::new();
            for &f in faces {
                if asked.contains(&f) || trimmed.contains(&f) || !holding.contains(&f) {
                    continue;
                }
                asked.push(f);
            }
            if asked.is_empty() {
                continue;
            }
            let Ok(fit) = fit_tolerance(k, b, e) else {
                continue;
            };
            pairs.extend(asked.into_iter().map(|f| (e, f, tol, fit)));
        }
        if pairs.len() < 2 {
            return Self::default();
        }
        let b: &Brep = b;
        let made = crate::beside::work_out_beside(k, pairs.len(), |wk, i| {
            let &(e, f, tol, fit) = pairs.get(i)?;
            edge_face_gap_bound(wk, b, e, f, fit, [tol, f64::INFINITY]).ok()
        });
        let Some(made) = made else {
            return Self::default();
        };
        let mut bounds = std::collections::BTreeMap::new();
        for (&(e, f, tol, fit), answer) in pairs.iter().zip(made) {
            if answer.answer().is_none() {
                continue;
            }
            bounds.insert(
                (e, f),
                BoundAhead {
                    tolerance: tol.to_bits(),
                    fit: fit.to_bits(),
                    bound: answer.map(Option::flatten),
                },
            );
        }
        Self { bounds }
    }

    /// The bound of `e` on face `f` worked out ahead, its counted work added to `k`'s, where it
    /// was taken at tolerance `tol` and fit `fit`; `None` (and the bound dropped) otherwise.
    pub fn take(&mut self, k: &Kernel, e: EdgeId, f: FaceId, tol: f64, fit: f64) -> Option<TakenBound> {
        let ahead = self.bounds.remove(&(e, f))?;
        (ahead.tolerance == tol.to_bits() && ahead.fit == fit.to_bits()).then(|| TakenBound {
            gap: ahead.bound.take(k),
        })
    }
}

/// How many times the largest sampled distance ([`sampled_face_gap`]) a face bound past the
/// B-rep check's edge tolerance limit may be and still be taken by [`cover_joined_faces`]: a
/// bound within a small factor of what is seen is an enclosure that converged (the goal
/// #19784 sets for trim bounds), one far above it is not.
const COVER_CONVERGED: f64 = 2.0;

/// Not upstream (#18166, #20373): for an edge `e` the cover raised ([`cover_joined_faces`]),
/// or an edge the stitch joined ([`cover_joined_trims`]), raises it once to the largest
/// proved bound of its UV trims ([`raised_trim_bound`]) that its tolerance does not cover. With
/// `within`, a bound shown within the tolerance is taken as soon as it is shown (as every
/// cover in the stitch takes it); without, as [`cover_joined_edge_trims`] settles a raise,
/// each bound is taken in full at the fit, and only up to [`SETTLE_RISE`] above the tolerance
/// (an acceptance cap: a bound above it is not taken). In the stitch each bound is taken
/// once: a proved bound holds whatever the edge's tolerance, and bounding again at each
/// raised tolerance only coarsens the fit (gen1108 edge 9 climbed 2.48e-5, 2.97e-5, ...
/// 5.83e-5 in eight such rounds, for one trim bounded at 2.48e-5). A joined edge covers
/// everything it lies on: a trim set by an edit raised the tolerance when it was set
/// (`keep_trim_covered`), but a trim the operation was given is bounded only here
/// (`primitive.api_primitives` gen1108: a line 5.5e8 long, proved within its tolerance of
/// 1e-5 of its trimless plane face, with a trim bounded at 2.8e-5 under that tolerance).
/// A trim whose bound is not enclosed, or is past the B-rep check's limit
/// ([`within_edge_tolerance_limit`]), is left as upstream leaves it (UNPROVED; stricter
/// than [`cover_joined_faces`], which takes a face bound past the limit where it is seen).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`trim_deviation_bound`].
pub fn cover_raised_trims(k: &Kernel, b: &mut Brep, e: EdgeId, within: bool) -> Result<()> {
    let tol = b.edge(e)?.tolerance;
    let cap = if within {
        f64::INFINITY
    } else {
        tol * (1.0 + SETTLE_RISE) * (1.0 + 4.0 * f64::EPSILON)
    };
    let mut reach = tol;
    for &x in &b.edge(e)?.edgeuses {
        let Some(trim) = b.edgeuse(x)?.uv_trim_curve.as_ref() else {
            continue;
        };
        if let Some(bound) = raised_trim_bound(k, b, x, trim, tol, within)? {
            // (UNPROVED fallback: a bound past the B-rep check's limit is left as upstream
            // leaves it, with no sampled gate as [`cover_joined_faces`] has for a face; after a
            // raise past the limit no bound above the raised tolerance is taken, and a trim
            // whose bound is above it stays uncovered)
            if bound.is_finite()
                && bound > reach
                && bound <= cap
                && within_edge_tolerance_limit(b, bound)
            {
                reach = bound;
            }
        }
    }
    if reach > tol {
        crate::topology::edge::set_tolerance(b, e, reach, true, true)?;
    }
    Ok(())
}

/// The proved bound of the UV trim `trim` of `eu` ([`trim_deviation_bound`] at the fit `tol`,
/// shown within `tol` where `within`; in full otherwise, except that a bound within `tol` that
/// the trim's structure gives at once, whatever the fit, is taken as it is
/// ([`structured_trim_deviation_bound`]: the trim is covered either way, and the bisection it
/// spares is the cost #20373 removed), for [`cover_raised_trims`]. A UV line is bounded by
/// [`line_trim_bound`]. `None` where it is not enclosed (a UV line on another surface).
///
/// # Errors
///
/// Those of [`trim_deviation_bound`].
pub fn raised_trim_bound(
    k: &Kernel,
    b: &Brep,
    eu: EdgeuseId,
    trim: &Curve,
    tol: f64,
    within: bool,
) -> Result<Option<f64>> {
    let reach = if within { tol } else { 0.0 };
    let over = [reach, f64::INFINITY];
    let CurveKind::Line(l) = trim.kind() else {
        if within && !k.uncertified() && tol.is_finite() && tol >= 0.0 {
            if let Some(bound) = plane_affine_trim_bound_ref(b, eu, trim, tol)? {
                if bound <= tol {
                    k.check_cancelled(OP)?;
                    k.work_counters.add_trim_deviation_bound();
                    return Ok(Some(bound));
                }
            }
        }
        if !within {
            if let Some(at_once) = structured_trim_deviation_bound(k, b, eu, trim)? {
                if at_once <= tol {
                    return Ok(Some(at_once));
                }
            }
        }
        // "Certify geometry" off (`Kernel::uncertified`): a trim whose sampled distance from
        // the edge is within half of `tol` is covered by it, not proved (twice what is seen is
        // the distance taken, as `keep_trim_covered` takes it, #25181). One seen past that, or
        // not sampled, is proved as with the setting on, so every raise is the proved one.
        if k.uncertified() {
            if let Some(seen) = sampled_trim_gap(k, b, eu, trim)? {
                if 2.0 * seen <= tol {
                    return Ok(Some(2.0 * seen));
                }
            }
        }
        // (its only caller, `cover_raised_trims`, raises past `tol` alone: any bound at most
        // `tol` is alike to it, so the bisection may leap, [`trim_deviation_bound_with`])
        return trim_deviation_bound_with(k, b, eu, trim, tol, over, None, true, true);
    };
    if within && tol.is_finite() && tol >= 0.0 {
        if let Some(bound) = plane_affine_line_bound_ref(b, eu, l, tol)? {
            if bound <= tol {
                k.check_cancelled(OP)?;
                k.work_counters.add_trim_deviation_bound();
                return Ok(Some(bound));
            }
        }
    }
    line_trim_bound(k, b, eu, l, tol, over)
}

/// Not upstream (#18166): raises each vertex of `e` to cover its distance to the ends of all
/// its edges, after the cover raised `e` ([`cover_joined_faces`]): a vertex stands for the
/// ends of its edges, and the stitch's joins can leave an edge's end farther from its vertex
/// than the vertex's tolerance (`heal.stitch_p1` `cov_tjunc9_into_shell`: a vertex 1.02 from
/// the end of an edge the stitch joined, under a tolerance of 1.1e-3). Each distance is the
/// evaluated end point's distance plus the evaluation's error, bounded per coordinate from
/// the curve's own data ([`Curve::point_error_bound`]: its control points, not the size of
/// the point it returns) times `√3`, each step rounded up. An end not evaluated, or with no
/// such bound, raises nothing.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
fn cover_vertex_ends(k: &Kernel, b: &mut Brep, e: EdgeId) -> Result<()> {
    let (v0, v1) = crate::topology::edge::start_end_vertices(b, e)?;
    let mut vertices: Vec<crate::topology::VertexId> = Vec::new();
    for v in [v0, v1].into_iter().flatten() {
        if !vertices.contains(&v) {
            vertices.push(v);
        }
    }
    for v in vertices {
        // (an end not evaluated, or with no bound on its evaluation's error, raises
        // nothing: the vertex is left as upstream leaves it for that end)
        let reach = crate::topology::vertex::edge_end_reach(k, b, v)?;
        if reach > b.vertex(v)?.tolerance {
            crate::topology::vertex::set_tolerance(b, v, reach, true, true)?;
        }
    }
    Ok(())
}

/// The faces of `e` none of whose uses of `e` holds a UV trim, in the order of the edge's uses.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id.
fn trimless_faces(b: &Brep, e: EdgeId) -> Result<Vec<FaceId>> {
    let mut faces: Vec<(FaceId, bool)> = Vec::new();
    for &x in &b.edge(e)?.edgeuses {
        let Some(fu) = faceuse(b, x)? else {
            continue;
        };
        let Some(f) = faceuse_face(b, fu)? else {
            continue;
        };
        let trimmed = b.edgeuse(x)?.uv_trim_curve.is_some();
        match faces.iter_mut().find(|(g, _)| *g == f) {
            Some(slot) => slot.1 |= trimmed,
            None => faces.push((f, trimmed)),
        }
    }
    Ok(faces
        .into_iter()
        .filter(|(_, trimmed)| !trimmed)
        .map(|(f, _)| f)
        .collect())
}

/// Not upstream (#18166): of each edge of `edges`, the faces it holds no UV trim on whose
/// proved distance from its curve, bounded at its tolerance ([`edge_face_gap_bound`] with the
/// tolerance as fit and target), is within that tolerance. [`keep_trimless_faces_covered`]
/// keeps them covered across an edit of the faces' surfaces.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`edge_face_gap_bound`].
pub(crate) fn covered_trimless_faces(
    k: &Kernel,
    b: &Brep,
    edges: &[EdgeId],
) -> Result<Vec<(EdgeId, FaceId)>> {
    let mut out = Vec::new();
    for &e in edges {
        let tol = b.edge(e)?.tolerance;
        for f in trimless_faces(b, e)? {
            if matches!(edge_face_gap_bound(k, b, e, f, tol, [tol, tol])?, Some(g) if g <= tol) {
                out.push((e, f));
            }
        }
    }
    Ok(out)
}

/// Not upstream (#20373): raises each edge of `edges` (the edges a stitch joined,
/// [`crate::topology::brep::p5`]'s `StitchRaises`) that holds a UV trim to cover its
/// trims ([`cover_raised_trims`]), and, where that raised it, its vertices the ends of their
/// edges ([`cover_vertex_ends`]). It runs after the stitch's orientation, which rewrites the
/// trims of the surfaces it reverses: a UV line trim, bounded with the slack of its analytic
/// evaluation, comes out of it a B-spline without that slack (`primitive.api_primitives`
/// gen1108 edges 0 to 3: 3.29e-5 to 3.90e-5 on the lines, 3.13e-5 to 3.54e-5 on the trims
/// the body ends with). A joined edge covers everything it lies on; before #20373 its trims
/// were covered only through a face raise, which a face bound proved within the tolerance no
/// longer makes (gen1108 edges 6, 9 and 15), and an edge the join itself raised
/// (`UpdateObjectTolerance`) but no face bound did had them covered nowhere. An edge a face
/// bound raised is covered again here, on its final trims. An edge that is gone, or whose
/// cover fails (other than unported or cancelled), is left as it stands.
///
/// # Errors
///
/// The kernel's unported and cancelled statuses.
pub(crate) fn cover_joined_trims(k: &Kernel, b: &mut Brep, edges: &[EdgeId]) -> Result<()> {
    for &e in edges {
        ignored(cover_joined_edge_trims(k, b, e))?;
    }
    Ok(())
}

/// [`cover_joined_trims`] of one edge. A raise is settled as [`settle_face_bounds`] settles a
/// face's: each trim bound is cut to a thousandth of the fit, the fit after a raise is the
/// raised tolerance, and at it a bound can come out a rounding above the one found before
/// (gen1108 edge 0: 3.12378e-5 at the fit 1e-5, 3.12542e-5 at the fit 3.12378e-5), so after a
/// raise the cover is taken again, each bound in full at the raised tolerance and taken only
/// up to [`SETTLE_RISE`] above it (a heuristic cap; a bound refused leaves the edge at the
/// tolerance proved before), for at most
/// [`SETTLE_ROUNDS`] rounds, until it raises no further. Each bound is proved, so each raise
/// covers a proved distance. A raise is kept only where the raised edge's tube
/// ([`edge_tube_reaches`](crate::topology::brep::validation::edge_tube_reaches)) and each
/// vertex ball it grew ([`vertex_ball_reaches`](crate::topology::brep::validation::vertex_ball_reaches))
/// are proved not to reach topology they do not bound: otherwise the edge and its vertices
/// keep the tolerances they came with, the gap left for validation to see, as before #20373.
/// They keep them too where any step after the snapshot fails: the error is returned with
/// the old tolerances put back, so no raise stays without its reach proof.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`cover_raised_trims`],
/// [`cover_vertex_ends`] and the reach proofs' unported and cancelled statuses.
pub fn cover_joined_edge_trims(k: &Kernel, b: &mut Brep, e: EdgeId) -> Result<()> {
    let rec = b.edge(e)?;
    let before = rec.tolerance;
    let mut trimmed = false;
    for &x in &rec.edgeuses {
        trimmed |= b.edgeuse(x)?.uv_trim_curve.is_some();
    }
    if !trimmed {
        return Ok(());
    }
    // (the edge's vertices and their tolerances, put back if the raise is withheld)
    let (v0, v1) = crate::topology::edge::start_end_vertices(b, e)?;
    let mut ends: Vec<(crate::topology::VertexId, f64)> = Vec::new();
    for v in [v0, v1].into_iter().flatten() {
        if !ends.iter().any(|&(w, _)| w == v) {
            ends.push((v, b.vertex(v)?.tolerance));
        }
    }
    // (any error once the edge may be raised puts the old tolerances back before it is
    // returned: no raise is kept without the reach proof, #20373 review r4)
    let restore = |b: &mut Brep| -> Result<()> {
        b.edge_mut(e)?.tolerance = before;
        for &(v, was) in &ends {
            b.vertex_mut(v)?.tolerance = was;
        }
        Ok(())
    };
    match raise_joined_edge(k, b, e, before, &ends) {
        Ok(true) => Ok(()),
        Ok(false) => restore(b),
        Err(err) => {
            restore(b)?;
            Err(err)
        }
    }
}

/// The raise of [`cover_joined_edge_trims`]: covers the trims of `e` (tolerance `before`,
/// its end vertices and their tolerances `ends`) and its vertex ends, and answers whether
/// the raise may be kept: `true` where nothing was raised or neither the edge's tube nor
/// a raised vertex's ball may reach topology it does not bound (a proof that fails counts
/// as reaching).
///
/// # Errors
///
/// Those of [`cover_raised_trims`], [`cover_vertex_ends`] and the reach proofs' unported
/// and cancelled statuses.
fn raise_joined_edge(
    k: &Kernel,
    b: &mut Brep,
    e: EdgeId,
    before: f64,
    ends: &[(crate::topology::VertexId, f64)],
) -> Result<bool> {
    for round in 0..SETTLE_ROUNDS {
        let was = b.edge(e)?.tolerance;
        cover_raised_trims(k, b, e, round == 0)?;
        if b.edge(e)?.tolerance <= was {
            break;
        }
    }
    if b.edge(e)?.tolerance <= before {
        return Ok(true);
    }
    cover_vertex_ends(k, b, e)?;
    let mut reaches = ignored(crate::topology::brep::validation::edge_tube_reaches(
        k, b, e,
    ))?
    .unwrap_or(true);
    for &(v, was) in ends {
        if !reaches && b.vertex(v)?.tolerance > was {
            reaches = ignored(crate::topology::brep::validation::vertex_ball_reaches(
                k, b, v,
            ))?
            .unwrap_or(true);
        }
    }
    Ok(!reaches)
}

/// Not upstream (#18166): keeps each edge of `covered` ([`covered_trimless_faces`]) covering
/// its face after an edit that rewrote the face's surface without moving it
/// (`OrientTrimmedSurfaces` reverses a surface: its knots are reflected, with rounding), where
/// the edge is still on the face and still holds no trim there: the face's bound, which
/// comes out a rounding apart on the rewritten surface (`heal.stitch_p1` `cov_tjunc11_stitch`
/// edge 12: 1.0687382852519145e-5 before the stitch's orientation, 1.0687382852519804e-5
/// after it), is settled at the edge's tolerance ([`settle_face_bounds`]), up to twice the
/// tolerance the edge had (a bound past that is no rounding, and is left as upstream leaves
/// it).
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; those of [`edge_face_gap_bound`].
pub(crate) fn keep_trimless_faces_covered(
    k: &Kernel,
    b: &mut Brep,
    covered: &[(EdgeId, FaceId)],
) -> Result<()> {
    let mut edges: Vec<EdgeId> = Vec::new();
    for &(e, _) in covered {
        if !edges.contains(&e) {
            edges.push(e);
        }
    }
    for e in edges {
        if b.edge(e).is_err() {
            continue;
        }
        let now = trimless_faces(b, e)?;
        let cap = 2.0 * b.edge(e)?.tolerance;
        let faces: Vec<(FaceId, f64)> = covered
            .iter()
            .filter(|&&(x, f)| x == e && now.contains(&f))
            .map(|&(_, f)| (f, cap))
            .collect();
        settle_face_bounds(k, b, e, &faces)?;
    }
    Ok(())
}

/// The most rounds [`settle_face_bounds`] takes.
const SETTLE_ROUNDS: usize = 8;

/// Not upstream (#20373): how far above the tolerance `t` a bound taken in full at the fit `t`
/// may come out in a settle round of [`cover_joined_edge_trims`] and still be taken: an
/// acceptance cap, a heuristic, not a proved limit. Each round rebuilds the bound at its own
/// fit (the floor is [`TRIM_BOUND_FLOOR`] times the fit), so it bounds a different function
/// from the one the round before proved within `t`, and nothing proves how far above `t` a
/// bound at the coarser fit may come out: the stitch's cover, bounding again at each raise,
/// climbed gen1108 edge 9 from 2.48e-5 to 5.83e-5 in eight rounds. The cap admits the
/// rounding-sized rises the settle is for (gen1108 edge 0: 3.12378e-5 at the fit 1e-5,
/// 3.12542e-5 at the fit 3.12378e-5, a rise of 5e-4) and refuses the larger ones. It is safe
/// either way: every bound taken is proved, and a bound refused leaves the edge at the
/// tolerance it has, which covers the bound proved in the round before (round 0 takes its
/// bounds uncapped). The [`SETTLE_ROUNDS`] rounds raise by at most 1.6 % together.
pub const SETTLE_RISE: f64 = 2.0e-3;

/// Not upstream (#18166): after a raise of `e`, makes its tolerance cover each face of
/// `faces` (each with a bound past which it is not raised) by the face's own bound, as that
/// bound comes out at the raised tolerance: the bound is cut to a thousandth of the fit, and the
/// fit after the raise is the raised tolerance ([`edge_face_gap_bound`] with the tolerance as
/// both fit and target), at which a bound can come out a rounding above the one found before
/// (the bisection stops at a coarser floor). Raised again to such a bound (below the
/// face's cap: for a joined face the B-rep check's edge tolerance limit, or past it the
/// sampled gate's reach, [`cover_joined_faces`]; the one [`keep_trimless_faces_covered`]
/// gives) for at most
/// [`SETTLE_ROUNDS`] rounds; each bound is proved, so each raise covers a proved distance.
///
/// # Errors
///
/// Those of [`edge_face_gap_bound`].
fn settle_face_bounds(k: &Kernel, b: &mut Brep, e: EdgeId, faces: &[(FaceId, f64)]) -> Result<()> {
    for _ in 0..SETTLE_ROUNDS {
        let mut raised = false;
        for &(f, reach) in faces {
            let tol = b.edge(e)?.tolerance;
            match edge_face_gap_bound(k, b, e, f, tol, [tol, f64::INFINITY])? {
                Some(again) if again.is_finite() && again > tol && again < reach => {
                    crate::topology::edge::set_tolerance(b, e, again, true, true)?;
                    raised = true;
                }
                _ => {}
            }
        }
        if !raised {
            break;
        }
    }
    Ok(())
}

/// Not upstream (WR-450, #18923): [`trim_deviation_bound`] at equal parameters
/// ([`trim_same_parameter_gap_bound_within`]): a proved bound on how far the image of the UV
/// trim `trim` of `eu` at each parameter of its edge's interval is from the edge curve's point
/// at that parameter, so also how far the two parameters slip. `fit`, `enough`, `over` and
/// `budget` mean what they mean there. `None` where the pair has no exact data to bound it
/// from (no surface or curve, or as [`trim_same_parameter_gap_bound_within`] says);
/// `Some(f64::INFINITY)` where it has but the gap is not enclosed.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; the kernel's unported and cancelled statuses.
///
/// [`trim_same_parameter_gap_bound_within`]: crate::query::curve_surface_gap::trim_same_parameter_gap_bound_within
pub fn trim_same_parameter_deviation_bound(
    k: &Kernel,
    b: &Brep,
    eu: EdgeuseId,
    trim: &Curve,
    fit: f64,
    [enough, over]: [f64; 2],
    budget: Option<usize>,
) -> Result<Option<f64>> {
    if !k.uncertified() && fit.is_finite() && fit >= 0.0 && enough.is_finite() && enough >= 0.0 {
        if let Some(bound) = analytic_affine_trim_bound_ref(b, eu, trim, enough.min(over))? {
            if bound <= enough && bound <= over {
                k.check_cancelled(OP)?;
                k.work_counters.add_trim_deviation_bound();
                return Ok(Some(bound));
            }
        }
    }
    let Some((e, surface)) = trim_pair_surface(b, eu)? else {
        return Ok(None);
    };
    let edge_rec = b.edge(e)?;
    let Some(curve) = edge_rec.curve.as_ref() else {
        return Ok(None);
    };
    let ivl = edge_rec.interval;
    // "Certify geometry" off (`Kernel::uncertified`): twice the largest gap sampled at equal
    // parameters is the bound taken, where it is within `enough`, as the setting takes a trim's
    // sampled distance (`keep_trim_covered`, #25181). A trim seen past half of `enough`, or not
    // sampled, is proved as with the setting on, so every bound past it is the proved one.
    if k.uncertified() {
        if let Some(seen) = sampled_same_parameter_gap(k, &surface, curve, trim, &ivl)? {
            if 2.0 * seen <= enough {
                return Ok(Some(2.0 * seen));
            }
        }
    }
    let floor = TRIM_BOUND_FLOOR * fit;
    k.work_counters.add_trim_deviation_bound();
    crate::query::curve_surface_gap::trim_same_parameter_gap_bound_within(
        k,
        &surface,
        curve,
        trim,
        [ivl.min(), ivl.max()],
        floor,
        [enough, over],
        budget,
    )
}

/// Not upstream (#20373): the bound of the UV trim `trim` of `eu` that its structure gives at
/// once, whatever the fit ([`crate::query::curve_surface_gap::structured_trim_image_gap_bound`],
/// the one [`trim_deviation_bound`] takes first where it is within `enough`); `None` where the
/// trim has no such structure.
///
/// # Errors
///
/// [`SolidError::NotFound`] for a dangling id; the kernel's unported and cancelled statuses.
pub fn structured_trim_deviation_bound(
    k: &Kernel,
    b: &Brep,
    eu: EdgeuseId,
    trim: &Curve,
) -> Result<Option<f64>> {
    let Some((e, surface)) = trim_pair_surface(b, eu)? else {
        return Ok(None);
    };
    let edge_rec = b.edge(e)?;
    let Some(curve) = edge_rec.curve.as_ref() else {
        return Ok(None);
    };
    let ivl = edge_rec.interval;
    crate::query::curve_surface_gap::structured_trim_image_gap_bound(
        k,
        &surface,
        curve,
        trim,
        [ivl.min(), ivl.max()],
    )
}

/// Zero-clone certified analytic-affine bound (planes and constant-sweep cone rulings) for a
/// [`CurveKind::BSpline`] UV trim on `eu` in same-parameter checks.
fn analytic_affine_trim_bound_ref(
    b: &Brep,
    eu: EdgeuseId,
    trim: &Curve,
    target: f64,
) -> Result<Option<f64>> {
    if !matches!(trim.kind(), CurveKind::BSpline(_)) {
        return Ok(None);
    }
    let Some((e, surface)) = trim_pair_surface_ref(b, eu)? else {
        return Ok(None);
    };
    let edge_rec = b.edge(e)?;
    let Some(curve) = edge_rec.curve.as_ref() else {
        return Ok(None);
    };
    let ivl = edge_rec.interval;
    Ok(
        crate::query::curve_surface_gap::analytic_affine_trim_gap_bound(
            surface,
            curve,
            trim,
            [ivl.min(), ivl.max()],
            target,
        ),
    )
}

/// [`normalized_evaluate`] in UV space with `ok_to_make_uv_trim_curve` of an edge use
/// whose UV trim curve exists (its own or its mate's): the same evaluation, reading the
/// B-rep only.
///
/// # Errors
///
/// As [`normalized_evaluate`]; [`SolidError::PreparationRequired`] where the edge use
/// has no UV trim curve (nothing is made).
pub(crate) fn normalized_evaluate_existing_uv(
    k: &Kernel,
    b: &Brep,
    eu: EdgeuseId,
    normalized_parameter: f64,
    want_first_deriv: bool,
) -> Result<NormalizedEval> {
    orientation(b, eu)?;
    if existing_uv_trim_curve(b, eu, true)?.is_none() {
        return Err(SolidError::PreparationRequired { operation: OP });
    }
    evaluate_with_trim(k, b, eu, normalized_parameter, want_first_deriv)
}

/// `SmEdgeuse::CalcSectorAngle`: the sector angle, in radians, from `eu` to its radial
/// edge use at the edge parameter `parameter` (in the edge's interval). The two
/// binormals are evaluated with `bUse3DOnly = FALSE` (a missing UV trim curve is built);
/// the angle between them is taken through the binormals' average when it lies inside
/// the sector from `eu`'s binormal round its face normal, otherwise its complement to a
/// whole turn. Where the average vanishes the angle between the binormals stands.
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an edge use without radial (upstream dereferences
/// null) or zero binormals (`AngleBetween`); those of [`evaluate_binormal`].
pub fn calc_sector_angle(k: &Kernel, b: &mut Brep, eu: EdgeuseId, parameter: f64) -> Result<f64> {
    let eu2 = crate::topology::edgeuse::p1::radial(b, eu)?.ok_or(SolidError::InvalidInput {
        operation: OP,
        reason: "CalcSectorAngle: edge use without radial",
    })?;

    // sBinormalAvg will always point into the acute angle between sBinormal1 and
    // sBinormal2. If sBinormalAvg IsInsideSector( sBinormal1, sNormal1, sBinormal2 ),
    // then the sector angle is the angle returned by AngleBetween. Else, the sector
    // angle is 2pi - AngleBetween.
    let first = evaluate_binormal(k, b, eu, parameter, false, &BinormalOptions::default())?;
    let second = evaluate_binormal(k, b, eu2, parameter, false, &BinormalOptions::default())?;
    let (binormal1, normal1, binormal2) = (first.binormal, first.face_normal, second.binormal);

    let mut angle = binormal1.angle_between(binormal2)?;

    let average = (binormal1 + binormal2) / 2.0;
    // If Unitize fails, then dAngle = pi
    if let Ok(average) = average.unitize() {
        if !average.is_inside_sector(binormal1, normal1, binormal2) {
            angle = crate::math::TWO_PI - angle;
        }
    }
    Ok(angle)
}
