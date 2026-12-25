// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::law_corners` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;
use super::SolverObject;
use crate::blend::definition_check::{BlendFaceKind, CornerKind};
use crate::blend::fillet_corner::p1::nurbs_curve;
use crate::blend::law_corners::{
    curve_between, find_law_corner_pieces, sphere_zone, LawCornerKind, LawCornerPieces,
};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::blend::{BlendFailure, LawCornerSearch};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR, SM_ERR_NULL_POINTER};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::object::ObjectRef;
use crate::kernel::Kernel;
use crate::math::{Point3, EFF_ZERO_SQRT};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_curve_n_lib::TrimMode;
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::surface::procedural_blend::corner::CornerDefinition;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::brep::p1::faces as brep_faces;
use crate::topology::brep::p2::OldSurface;
use crate::topology::brep::p3::brep_copy;
use crate::topology::brep::p3::{self, orient_trimmed_surfaces};
use crate::topology::brep::p4::stitch_faces;
use crate::topology::brep::p7::{make_face_with_curves, unstitch, FaceCurvesInput};
use crate::topology::brep::{outward_solid_failure, solid_allowing_kinks_failure, SolidTest};
use crate::topology::edge::{self, NotificationStores};
use crate::topology::face::p1::{calculate_uv_domain_from_uv_trim_curves, shrink_geometry};
use crate::topology::topology_traverser::Marks;
use crate::topology::vertex;
use crate::topology::{Brep, EdgeId, FaceId};

const OP: &str = "blend::fillet_executive::session::law_corners";

/// A reviewed defect of the law corners' split or exact round, `why` saying why, with the
/// status the fork returns there (`SM_ERR`, or `SM_ERR_NULL_POINTER` for its `NER`).
pub fn defect(why: &'static str, status: i32) -> SolidError {
    Failure::new(OP, BlendFailure::Defect { why })
        .with_status(status)
        .into_error()
}

/// The exact round's search for `what` at law corner `corner` found nothing
/// ([`BlendFailure::LawCornerNotFound`], the fork's `NER`).
pub fn not_found(corner: usize, what: LawCornerSearch) -> SolidError {
    SolidError::blend(OP, BlendFailure::LawCornerNotFound { corner, what })
}

/// Why a face split from a law round has a surface: the split gives each face a piece of
/// the round's surface, which the face had (a face without one is not split).
pub const SPLIT_FACE_SURFACE: &str = "a face split from a round at its law corners has no surface: \
     the split gives each face a piece of the round's surface";

/// A fillet surface noted before the merge to be split where it turns.
#[derive(Debug)]
pub struct RadiusCornerSurface {
    /// A copy of the surface, to find its faces again after the merge.
    pub surface: Surface,
    /// Its kept pieces where a law corner dips or peaks: the faces are rebuilt there.
    pub pieces: Option<LawCornerPieces>,
    /// The knots `(u, v)` it turns at: a round's law corners (#22141), (#16651) a chamfer's
    /// creases, or a round's rail creases at a C0 station of a tangent chain.
    pub knots: (Vec<f64>, Vec<f64>),
    /// Which of those it is noted for.
    pub noted_for: NotedFor,
}

/// What a fillet surface is noted to be split for ([`RadiusCornerSurface`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NotedFor {
    /// Its radius law's corners (#22141).
    LawCorners,
    /// A chamfer's chord creases (#16651): found again by its definition too, and it must be.
    ChordCreases,
    /// A round's rail creases: found again by its definition too, and split only where the body
    /// is refused for them ([`FilletSession::split_at_rail_creases`]).
    RailCreases,
}

/// `sm_PieceOfFace` (the fork's 7babe17) for each of `faces`, as `BuildLawCorners` maps
/// them: the face of each of `kept`'s pieces, the piece whose joined end is first past the
/// middle of the face's uv box in u.
///
/// # Errors
///
/// A [`BlendFailure::Defect`]: `SM_ERR` for a face past every piece or a piece with two
/// faces, `SM_ERR_NULL_POINTER` for a piece without a face; those of the uv box.
pub fn faces_of_pieces(
    k: &Kernel,
    b: &mut Brep,
    faces: impl Iterator<Item = FaceId>,
    kept: &LawCornerPieces,
) -> Result<Vec<FaceId>> {
    let mut of: Vec<Option<FaceId>> = kept.pieces.iter().map(|_| None).collect();
    for f in faces {
        let bx = calculate_uv_domain_from_uv_trim_curves(k, b, f, true, false, false)?.domain;
        let mid = 0.5 * (bx.min().x + bx.max().x);
        let piece = kept.joined_ends.iter().position(|&end| mid < end);
        match piece.and_then(|piece| of.get_mut(piece)) {
            Some(slot @ None) => *slot = Some(f),
            _ => {
                return Err(defect(
                    "a face of a round split at its law corners lies on no free piece: the \
                     round is split at the pieces' joined ends, a face per piece",
                    SM_ERR,
                ))
            }
        }
    }
    of.into_iter().collect::<Option<Vec<_>>>().ok_or_else(|| {
        defect(
            "a law corner piece has no face: the round is split at the pieces' joined \
                 ends, a face per piece",
            SM_ERR_NULL_POINTER,
        )
    })
}

/// Not the fork's (#16651): whether `a` and `b` are both blends by their definitions with
/// the same definition and nets equal as B-spline surfaces (the fork's
/// `SmProceduralBlend` is an `SmBSplineSurface`, whose `operator==` compares the nets;
/// [`Surface::approx_eq`] answers false for the pair), as a noted chamfer is found again
/// after the merge.
///
/// # Errors
///
/// Those of [`crate::surface::procedural_blend::ProceduralBlend::same_definition`].
pub fn same_procedural_blend(k: &Kernel, a: &Surface, b: &Surface) -> Result<bool> {
    let (SurfaceKind::ProceduralBlend(a), SurfaceKind::ProceduralBlend(b)) = (a.kind(), b.kind())
    else {
        return Ok(false);
    };
    Ok(a.net().approx_eq(b.net()) && a.same_definition(k, b)?)
}

/// Whether `target` is a closed solid facing out but for kinks: the solid check refuses it, and
/// takes it with a curve or a surface turning at an interior knot allowed
/// ([`solid_allowing_kinks_failure`]). `false` where the check cannot tell. Asked of a copy: the
/// check may edit what it reads.
///
/// # Errors
///
/// Those of the copy, and a cancellation.
pub fn solid_but_for_kinks(k: &mut Kernel, target: &Brep) -> Result<bool> {
    let mut copy = brep_copy(k, target)?;
    let kinks_alone = match outward_solid_failure(k, &mut copy) {
        Ok(Some(SolidTest::Invalid)) => {
            solid_allowing_kinks_failure(k, &mut copy).map(|failure| failure.is_none())
        }
        Ok(_) => Ok(false),
        Err(e) => Err(e),
    };
    match kinks_alone {
        Err(e) if e.is_cancelled() => Err(e),
        answer => Ok(answer.unwrap_or(false)),
    }
}

/// Whether `target` passes the solid check ([`outward_solid_failure`]), asked of a copy as
/// [`solid_but_for_kinks`] asks it.
///
/// # Errors
///
/// Those of the copy and of the check.
pub fn passes_solid_check(k: &mut Kernel, target: &Brep) -> Result<bool> {
    let mut copy = brep_copy(k, target)?;
    Ok(outward_solid_failure(k, &mut copy)?.is_none())
}

/// The edges of face `f`, in the face's order (`SmFace::GetEdges`).
pub fn face_edges(b: &Brep, f: FaceId) -> Result<Vec<EdgeId>> {
    crate::topology::face::p4::edges(b, f, None, false, None)
}

/// The points of edge `e`'s start and end vertices.
///
/// # Errors
///
/// A [`BlendFailure::Defect`] (`SM_ERR_NULL_POINTER`, the fork's `NER`) for an edge without
/// both.
pub fn edge_ends(b: &Brep, e: EdgeId) -> Result<(Point3, Point3)> {
    let null = || {
        defect(
            "an edge of a round's law corner faces has no end vertex: the split and the \
             stitch give every edge of the faces both its vertices",
            SM_ERR_NULL_POINTER,
        )
    };
    let start = edge::start_vertex(b, e)?.ok_or_else(null)?;
    let end = edge::end_vertex(b, e)?.ok_or_else(null)?;
    Ok((vertex::point(b, start)?, vertex::point(b, end)?))
}

/// `sm_EdgeBetween` (the fork's 7babe17): the edge of face `f` between the points `a` and
/// `b` (either way round, each end within `tol`), `None` when it has none; edges without
/// both vertices are passed over.
pub fn edge_between(brep: &Brep, f: FaceId, a: Point3, b: Point3, tol: f64) -> Result<Option<EdgeId>> {
    for e in face_edges(brep, f)? {
        let (Some(start), Some(end)) = (edge::start_vertex(brep, e)?, edge::end_vertex(brep, e)?)
        else {
            continue;
        };
        let (s, t) = (vertex::point(brep, start)?, vertex::point(brep, end)?);
        if (s.closer_than(tol, a) && t.closer_than(tol, b))
            || (s.closer_than(tol, b) && t.closer_than(tol, a))
        {
            return Ok(Some(e));
        }
    }
    Ok(None)
}

/// `sm_ReplaceIsoCrvOnSurf` (the fork's 6eecf04): an edge whose curve is a curve on a
/// surface along an iso line of that surface gets that iso curve, exactly, as its curve
/// (its part between the edge's ends, its way round), where it runs between the edge's
/// own ends within the edge's tolerance; other edges are left as they are.
///
/// # Errors
///
/// Those of the evaluations, the iso curve, its trim and reversal, and
/// [`crate::topology::brep::p2::replace_curve`].
pub fn replace_iso_crv_on_surf(
    k: &mut Kernel,
    b: &mut Brep,
    stores: &mut NotificationStores<'_>,
    e: EdgeId,
) -> Result<()> {
    let Some(curve) = edge::curve(b, e)? else {
        return Ok(());
    };
    let CurveKind::CrvOnSurf(cos) = curve.kind() else {
        return Ok(());
    };
    // the edge's ends in the surface's parameters
    let ivl = edge::interval(b, e)?;
    let uv0 = cos.uv_curve().evaluate_point(k, ivl.min())?;
    let uv1 = cos.uv_curve().evaluate_point(k, ivl.max())?;
    let surface = cos.surface();
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let tol = EFF_ZERO_SQRT * (1.0 + domain.size().length());
    let (param, iso, from, to) = if (uv0.x - uv1.x).abs() <= tol {
        (SurfParamType::U, uv0.x, uv0.y, uv1.y)
    } else if (uv0.y - uv1.y).abs() <= tol {
        (SurfParamType::V, uv0.y, uv0.x, uv1.x)
    } else {
        return Ok(()); // not along an iso line
    };
    if (to - from).abs() <= tol {
        return Ok(());
    }
    let mut iso_curve: Curve = surface
        .create_iso_parametric_curve(k, param, iso, 0.0, None, false)?
        .curve;

    // the iso curve runs along the other parameter: keep the edge's part, its way round
    let natural = iso_curve.natural_interval();
    let mut part = Extent1d::from_min_max(
        natural.min().max(from.min(to)),
        natural.max().min(from.max(to)),
    );
    if part.length() <= tol {
        return Ok(());
    }
    iso_curve.trim(k, &mut part, TrimMode::Notify)?;
    if to < from {
        let whole = iso_curve.natural_interval();
        iso_curve.reverse_parameterization(k, &whole)?;
    }

    // it must run between the edge's own ends
    let end0 = curve.evaluate_point(k, ivl.min())?;
    let end1 = curve.evaluate_point(k, ivl.max())?;
    let iso_ivl = iso_curve.natural_interval();
    let iso0 = iso_curve.evaluate_point(k, iso_ivl.min())?;
    let iso1 = iso_curve.evaluate_point(k, iso_ivl.max())?;
    let edge_tol = edge::tolerance(b, e)?;
    if !iso0.closer_than(edge_tol, end0) || !iso1.closer_than(edge_tol, end1) {
        return Ok(());
    }
    crate::topology::brep::p2::replace_curve(k, b, e, iso_curve, stores)
}
