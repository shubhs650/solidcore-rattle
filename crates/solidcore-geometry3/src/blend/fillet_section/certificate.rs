// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::certificate::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::certificate::*;

use super::form::{binom, gn_form_normalized, GnSectionFormT};
use super::interval::{cmax, cmin, round_down, round_up, Ivl};
use super::series::{GnScalar, Ser, Trunc, VSer, MAX_E, MAX_S, TAYLOR, VZ};
use super::shared_profile::{SharedProfile, StationRule};
use super::station::gn_evaluate_point_ref;
use super::station::gn_evaluate_vn;
use super::station::gn_jacobian_ref;
use super::station::gn_top_jets;
use super::station::knot;
use super::station::smax;
use super::station::solve4;
use super::station::span;
use super::station::GnIncremental;
use super::station::GnStation;
use super::station::GnSystem;
use super::station::Nurbs;
use super::station::Partials;
use super::station::StationOptions;
use super::tay::gn_half_angle;
use super::tay::gn_invert;
use super::tay::gn_target;
use super::tay::tay_sqrt;
use super::tay::Ring;
use super::tay::Tay;
use super::tay::TayN;
use super::tay::TayScalar;
use super::tay::TAY;
use super::taylor_model::{Tm, TmN};
use crate::error::blend::{BlendFailure, SectionLimit, SectionProof};
use crate::error::{Result, SolidError};
use crate::geom::krawczyk::{contraction_in, k_operator, radii_in};
pub(crate) use crate::geom::nurbs_enclosure::{
    at1, below_continuity, knot_cuts, partials_hull, partials_over_piece, pw_at, Shift, IZ,
};
pub(crate) use crate::geom::nurbs_enclosure::{
    nurbs_partials_over_box, nurbs_partials_over_box_about, nurbs_partials_over_box_centred,
    nurbs_partials_over_piece, nurbs_partials_over_piece_about,
};
use crate::nurbs::b_spline_curve::BSplineCurve;
pub(crate) use crate::nurbs::curve_enclosure::{
    curve_derivs_over, curve_derivs_over_about, curve_derivs_over_centred, NurbsCurve,
};

/// The piece's control weights' range where the box lies inside its closed knot span (the
/// weight there is a convex combination of them), else `None`.
#[allow(clippy::too_many_arguments)]
pub fn span_weights(
    cn: &Nurbs,
    ku: usize,
    kv: usize,
    ua: f64,
    ub: f64,
    va: f64,
    vb: f64,
) -> Option<Ivl> {
    let inside = |u: &[f64], k: usize, a: f64, b: f64| {
        knot(u, k as isize) <= a && b <= knot(u, k as isize + 1)
    };
    if !(inside(&cn.u, ku, ua, ub) && inside(&cn.v, kv, va, vb)) {
        return None;
    }
    let mut h: Option<Ivl> = None;
    for i in (ku + 1).saturating_sub(cn.p + 1)..=ku {
        for j in (kv + 1).saturating_sub(cn.q + 1)..=kv {
            let w = Ivl::from(pw_at(&cn.pw, 4 * (i * cn.nv + j) + 3));
            h = Some(h.map_or(w, |x| x.hull(w)));
        }
    }
    h
}

/// [`nurbs_partials_within_span`], the quotient taken about the box's middle point: the
/// partials of `S` itself, enclosed as `(S − o) + o` with `o` the surface's point at the
/// box's middle (rounded to doubles).
///
/// The partials of order above 0 of `S − o` and `S` are the same functions, and `P[0][0]`
/// is `S − o` plus the constant `o`, so the result encloses exactly what
/// [`nurbs_partials_within_span`] encloses. It is an enclosure for any finite `o`: the
/// homogeneous net of `S − o` is `(w_i (P_i − o), w_i)`, so its point derivatives are the
/// net's `A − o w`, taken in rounded interval arithmetic ([`Ivl`]'s products and
/// differences round outward) and then put through the same quotient, and the last `+ o`
/// rounds outward too. Only the width depends on `o`: the quotient's `w_ij P[a−i][b−j]`
/// terms are of the size of `S − o` over the box, not of `S`'s distance from the origin,
/// so on a rational face far from the origin every partial is far narrower. A box that is
/// one point, and a box where `o` is not finite (the weight's middle value 0 or not
/// finite), are enclosed as [`nurbs_partials_within_span`] encloses them, bit for bit: at
/// a point every term is of rounding's size whatever `o` is, and the shift would only add
/// its own two roundings.
///
/// # Errors
///
/// As [`nurbs_partials_over_piece`].
#[allow(clippy::too_many_arguments)]
pub fn nurbs_partials_within_span_centred(
    cn: &Nurbs,
    ku: usize,
    kv: usize,
    ua: f64,
    ub: f64,
    va: f64,
    vb: f64,
    lk: usize,
) -> Result<Partials<Ivl>> {
    let hull = span_weights(cn, ku, kv, ua, ub, va, vb);
    // a point has no Taylor terms over the box to narrow: the shift would only add its
    // two roundings to P[0][0]
    let shift = if ua == ub && va == vb {
        Shift::None
    } else {
        Shift::Middle
    };
    partials_over_piece(cn, ku, kv, ua, ub, va, vb, lk, hull, shift)
}
