// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::distance_bound` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::distance_bound::*;
pub(crate) use ::solidcore_geometry5::surface::distance_bound::*;
pub(crate) use ::solidcore_geometry8::surface::distance_bound::*;
use crate::methods::*;

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use cad_geom::interval::norm3_upper;

use crate::blend::fillet_section::interval::{round_down, round_up, Ivl};
use crate::blend::fillet_section::station::as_b_spline;
use crate::error::query::QueryFailure;
use crate::geom::certified::above;
use crate::geom::extent2d::Extent2d;
use crate::kernel::Kernel;
use crate::math::Point3;
use crate::nurbs::knots::BEZIER_POLL_MASK;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::nurbs::srf_tool::p1::decompose_to_bez_with_poll;
use crate::offset::construction::bernstein::Bernstein2;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::surface_cache::p3::definition_bound;
use crate::{Result, SolidError};

/// Whether [`surface_distance_lower_bound`] can bound the distance to `surf`: it has a NURBS
/// form, three-dimensional, every coefficient finite, every weight positive (the hull holds
/// with positive weights, and subdivision keeps them so). The one test the bound and the
/// callers that must refuse before a search ([`crate::offset::wall_room`]) share.
///
/// # Errors
///
/// Those of making the NURB.
pub fn measurable(k: &Kernel, surf: &Surface) -> Result<bool> {
    measurable_with_poll(k, surf, || Ok(()))
}

/// A certified lower bound of the distance from `p` to a clamped 3D B-spline curve.
/// The curve is represented as a tensor-product patch constant in its second
/// parameter: duplicating each homogeneous coefficient preserves the point
/// set exactly, including rational weights. This reuses the surface bound's
/// extraction, subdivision and rounding allowances. The same patch budget
/// applies; subdivision in the redundant direction can limit its tightness.
///
/// # Errors
/// Invalid spline dimensions or knot data, unsupported non-clamped curves,
/// and the errors of [`surface_distance_lower_bound`].
pub fn bspline_curve_distance_lower_bound(
    k: &Kernel,
    curve: &crate::nurbs::crv_basic::Curve,
    p: Point3,
    want: f64,
) -> Result<f64> {
    const OP: &str = "query::distance_bound::bspline_curve_distance_lower_bound";
    let degree = curve.degree();
    let points = curve.cpts();
    let knots = curve.knots();
    if degree == 0
        || points.len() <= degree
        || points
            .len()
            .checked_add(degree)
            .and_then(|n| n.checked_add(1))
            != Some(knots.len())
        || knots.iter().any(|x| !x.is_finite())
        || knots.windows(2).any(|pair| matches!(pair, [a, b] if a > b))
    {
        return Err(SolidError::invalid_input(OP, "invalid spline data"));
    }
    let (&lo, &hi) = knots
        .first()
        .zip(knots.last())
        .ok_or_else(|| SolidError::invalid_input(OP, "empty knot vector"))?;
    if lo >= hi
        || !knots.iter().take(degree + 1).all(|x| *x == lo)
        || !knots.iter().rev().take(degree + 1).all(|x| *x == hi)
    {
        return Err(SolidError::Unsupported {
            operation: OP,
            reason: "a curve without a clamped knot domain",
        });
    }
    let net = points.iter().map(|point| vec![*point, *point]).collect();
    let surface = crate::nurbs::srf_basic::Surface::new(
        net,
        degree,
        1,
        knots.to_vec(),
        vec![0.0, 0.0, 1.0, 1.0],
    )?;
    // Preserve the curve's knots, rather than applying a surface constructor's
    // knot fixup to the lifted representation.
    let surface = Surface::from(crate::nurbs::b_spline_surface::BSplineSurface::from_nurb(
        surface, true,
    ));
    surface_distance_lower_bound(k, &surface, None, p, want)
}

/// The pieces of `surf` over `uv_box` (as [`surface_distance_lower_bound`] takes it) about
/// `p`: its NURBS form's Bézier patches restricted to the box, translated by `-p`, each
/// with its coefficients' error (the form's against its definition, the extraction's and
/// the translation's, module docs); and the slack every distance from them is to lose (a
/// net's certified bound from its definition, 0 for a surface that evaluates on its net).
/// The one construction of the face pieces that [`surface_distance_lower_bound`] and the
/// contact test between bodies ([`crate::query::contact`]) bound distances with.
///
/// # Errors
///
/// As [`surface_distance_lower_bound`]'s, but for `want`.
pub fn pieces_about(
    k: &Kernel,
    surf: &Surface,
    uv_box: Option<&Extent2d>,
    p: Point3,
) -> Result<(Vec<Piece>, f64)> {
    if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
        return Err(SolidError::invalid_input(OP, "point not finite"));
    }
    BezierPatches::of(k, surf)?.pieces_about(uv_box, p)
}
