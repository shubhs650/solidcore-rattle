// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::offset` has in this crate, besides all that the crates below have under this name.


use super::exact::ExactRound;
use super::{BlendDefinitionInput, ProceduralBlend};
use crate::blend::fillet_section::recertify::net_of_definition;
use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_section::station::as_b_spline;
use crate::error::surface::SurfaceFailure;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::{Point2, Vec3};
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::implicit::canal_of_radius;
use crate::surface::surface::{Surface, SurfaceKind};

pub const OP: &str = "surface::procedural_blend::offset";

/// The offset of a round by its definition.
#[derive(Debug)]
pub enum BlendOffset {
    /// The round of the moved radius on the offset supports.
    Round(Box<Surface>),
    /// The round collapses onto its spine (its radius moved to zero or past it).
    Collapsed,
}

/// The ball's side of the round `s` at `uv` along its normal `S_u x S_v`: +1 where the
/// normal points away from the ball's centre, -1 where it points at it. Across the
/// section the round is the ball's circle of radius `r`, a principal curvature of
/// `-tau / r`; the principal curvature nearest `+-1 / r` names `tau`.
///
/// # Errors
///
/// `InvalidInput` where no principal curvature is the ball's (the surface is not a round
/// of radius `r` there); those of the evaluation.
pub fn ball_side(k: &Kernel, s: &Surface, uv: Point2, r: f64) -> Result<f64> {
    let d = s.evaluate(k, uv, 2, 2, EvaluateFlags::default())?;
    let at = |i: usize, j: usize| -> Vec3 {
        d.get(i)
            .and_then(|row| row.get(j))
            .copied()
            .unwrap_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN))
    };
    let (su, sv) = (at(1, 0), at(0, 1));
    let n = su.cross(sv);
    let len = n.length();
    let not_a_round = || SolidError::invalid_input(OP, "the surface is not its round's ball's");
    if !(len > 0.0 && len.is_finite()) {
        return Err(not_a_round());
    }
    let n = n * (1.0 / len);
    let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let (l, m, nn) = (at(2, 0).dot(n), at(1, 1).dot(n), at(0, 2).dot(n));
    let det = e * g - f * f;
    let mean = (e * nn - 2.0 * f * m + g * l) / (2.0 * det);
    let gauss = (l * nn - m * m) / det;
    let disc = (mean * mean - gauss).max(0.0).sqrt();
    let curvatures = [mean + disc, mean - disc];
    // tau = -sign of the ball's curvature: the one of +-1/r nearest a principal curvature
    let away = curvatures
        .iter()
        .fold(f64::INFINITY, |a, &c| a.min((c + 1.0 / r).abs()));
    let toward = curvatures
        .iter()
        .fold(f64::INFINITY, |a, &c| a.min((c - 1.0 / r).abs()));
    // (the ball's curvature is one of them to rounding; the other sign is 2 / r off)
    let near = 0.5 / r;
    if away < near && away < toward {
        Ok(1.0)
    } else if toward < near && toward < away {
        Ok(-1.0)
    } else {
        Err(not_a_round())
    }
}

/// The middle of a surface's natural domain.
pub fn middle(k: &Kernel, s: &Surface) -> Result<Point2> {
    Ok(s.natural_uv_domain_with_nurb(k)?.evaluate(0.5, 0.5))
}

/// The new radius `r + tau d`, or `None` where the round collapses (at most `tol`).
pub fn moved_radius(r: f64, tau: f64, distance: f64, tol: f64) -> Option<f64> {
    let moved = r + tau * distance;
    (moved > tol).then_some(moved)
}

/// Whether the offset of a procedural round `p` (the definition of `surface`) by
/// `distance` collapses onto its spine ([`procedural_offset`]'s [`BlendOffset::Collapsed`]),
/// or `None` where its definition has no offset identity.
///
/// # Errors
///
/// `InvalidInput` for a surface that is not its round's ball's; those of the evaluation.
pub fn procedural_collapses(
    k: &Kernel,
    surface: &Surface,
    p: &ProceduralBlend,
    distance: f64,
    tol: f64,
) -> Result<Option<bool>> {
    if !(p.order() == 1 && p.law().is_none()) {
        return Ok(None);
    }
    let r = p.definition().offsets[0];
    let tau = ball_side(k, surface, middle(k, surface)?, r)?;
    Ok(Some(moved_radius(r, tau, distance, tol).is_none()))
}

/// Whether the offset of an exact round `round` (the definition of `surface`) by `distance`
/// collapses onto its spine: [`exact_offset`]'s [`BlendOffset::Collapsed`] for the moved
/// radius, whatever the round's kind (a round on a conic spine is its B-spline net, whose
/// kind alone never collapses).
///
/// # Errors
///
/// `InvalidInput` for a surface that is not its round's ball's; those of the evaluation.
pub fn exact_collapses(
    k: &Kernel,
    surface: &Surface,
    round: &ExactRound,
    distance: f64,
    tol: f64,
) -> Result<bool> {
    let r = round.radius();
    let tau = ball_side(k, surface, middle(k, surface)?, r)?;
    Ok(moved_radius(r, tau, distance, tol).is_none())
}

/// Puts `made`, a procedural blend over its definition's own (s, t), into the parameters
/// of `like`: `like`'s map from its (u, v) to (s, t), the net swapped, reversed and
/// reparametrized to match, so that the face's uv curves on `like` lie on `made` at the
/// same (u, v). The map is then `like`'s exactly (the net's knots are the reparametrized
/// ones, to rounding, which the re-certification takes in).
pub fn into_parameters_of(k: &Kernel, made: &mut Surface, like: &ProceduralBlend) -> Result<()> {
    let (a, b, swapped) = like.definition_map();
    if swapped {
        made.swap_uv(k)?;
    }
    let SurfaceKind::ProceduralBlend(pb) = made.kind_mut() else {
        return Err(SolidError::surface(
            OP,
            SurfaceFailure::Defect {
                why: "the surface made is not a procedural blend, though its caller made it as one and swapping its UV keeps its kind",
            },
        ));
    };
    // (p, q) drive (s, t): u and v, or v and u when swapped
    for (c, (&ac, &bc)) in a.iter().zip(&b).enumerate() {
        let drives_u = (c == 0) != swapped;
        let param = if drives_u {
            SurfParamType::U
        } else {
            SurfParamType::V
        };
        let (_, now_b, _) = pb.definition_map();
        let now_bc = now_b.get(c).copied().unwrap_or(f64::NAN);
        if (now_bc > 0.0) != (bc > 0.0) {
            pb.reverse(param)?;
        }
        let (now_a, now_b, _) = pb.definition_map();
        let (Some(&na), Some(&nb)) = (now_a.get(c), now_b.get(c)) else {
            return Err(SolidError::surface(
                OP,
                SurfaceFailure::Defect {
                    why: "the definition map has no entry for the parameter, though both its arrays hold one for each of the two parameters walked",
                },
            ));
        };
        // the net's range in this parameter, then the same s in like's parameter
        let dom = pb.net().natural_uv_domain();
        let (p0, p1) = if drives_u {
            (dom.min().x, dom.max().x)
        } else {
            (dom.min().y, dom.max().y)
        };
        let to_like = |p: f64| (na + nb * p - ac) / bc;
        let (l0, l1) = (to_like(p0), to_like(p1));
        let (lo, hi) = if l0 <= l1 { (l0, l1) } else { (l1, l0) };
        let new_domain = if drives_u {
            Extent2d::from_points(Point2::new(lo, dom.min().y), Point2::new(hi, dom.max().y))
        } else {
            Extent2d::from_points(Point2::new(dom.min().x, lo), Point2::new(dom.max().x, hi))
        };
        pb.reparameterize(&new_domain)?;
    }
    pb.def.map_a = a;
    pb.def.map_b = b;
    pb.def.swapped = swapped;
    Ok(())
}
