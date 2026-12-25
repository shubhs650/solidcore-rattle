// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::corner` has in this crate, besides all that the crates below have under this name.


use std::sync::Arc;

use crate::blend::blend_corner::mixed::algebra::{self, Crv, Side, V4};
use crate::blend::blend_corner::tight_spec::TightCornerSpec;
use crate::blend::blend_setback::valid_spring_lifts;
use crate::blend::blend_setback::Face;
use crate::blend::blend_setback::Fill;
use crate::blend::blend_setback::FillStats;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::surface::ball_patch::ON_SPHERE_REL_TOL;
use crate::surface::implicit::lies_on;

pub const OP_CREATE: &str = "surface::procedural_blend::corner::CornerDefinition::create";
const OP_RECERTIFY: &str = "surface::procedural_blend::corner::CornerDefinition::recertify";
pub const OP_TRANSFORM: &str = "surface::procedural_blend::corner::CornerDefinition::transform";

/// The kind of a blend corner's face.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CornerKind {
    /// The Ball's patch on its sphere.
    Ball,
    /// A Swept turn's torus.
    Swept,
    /// An End's patch on its support face.
    End,
    /// A Setback's fill patch.
    Setback,
    /// A Mixed corner's face.
    Mixed,
    /// A tight-corner bridge patch (#17346 / solidcore#2546).
    TightCorner,
}

impl CornerKind {
    /// Its name, for a refusal.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Ball => "ball",
            Self::Swept => "swept",
            Self::End => "end",
            Self::Setback => "setback",
            Self::Mixed => "mixed",
            Self::TightCorner => "tight-corner",
        }
    }
}

pub fn refuse(reason: &'static str) -> SolidError {
    SolidError::invalid_input(OP_RECERTIFY, reason)
}

/// Whether two NURBS forms are the same numbers: degrees, knots, points and weights.
pub fn same_form(a: &BSplineSurface, b: &BSplineSurface) -> bool {
    match (a.gw_nurb(), b.gw_nurb()) {
        (Some(a), Some(b)) => {
            a.p() == b.p()
                && a.q() == b.q()
                && a.u_knots() == b.u_knots()
                && a.v_knots() == b.v_knots()
                && a.rows().eq(b.rows())
        }
        _ => false,
    }
}

/// A certified distance between two NURBS forms that are one parametrization up to the
/// symmetries of the parameter square (`u`, `v` swapped, either reversed: the edits a face's
/// net takes, `SwapUV` and the reversals, which keep the set): over the orientations of `b`
/// with `a`'s degrees and knot vectors, the least of [`control_distance`]'s bounds: with the
/// same weights (bit for bit) the largest distance between their control points, the
/// difference of the two a convex combination of the control points' differences (the
/// weights positive), so no point of one is farther from the other's at the same
/// parameters. `None` where no orientation matches but for the control points and weights
/// (another parametrization, a piece).
pub fn net_distance(a: &BSplineSurface, b: &BSplineSurface) -> Option<f64> {
    let (a, b) = (a.gw_nurb()?, b.gw_nurb()?);
    let grid = |s: &crate::nurbs::srf_basic::Surface| -> Vec<Vec<crate::nurbs::math::CPoint>> {
        s.rows().map(<[_]>::to_vec).collect()
    };
    let reversed = |k: &[f64]| -> Option<Vec<f64>> {
        let (lo, hi) = (*k.first()?, *k.last()?);
        Some(k.iter().rev().map(|x| lo + hi - x).collect())
    };
    let (ga, gb) = (grid(a), grid(b));
    let mut best: Option<f64> = None;
    for swap in [false, true] {
        // b in a's (u, v): its rows, degrees and knots, swapped or not
        let (pts, p, q, uk, vk) = if swap {
            let cols = gb.first().map_or(0, Vec::len);
            let t: Vec<Vec<_>> = (0..cols)
                .map(|j| gb.iter().filter_map(|r| r.get(j).copied()).collect())
                .collect();
            (t, b.q(), b.p(), b.v_knots().to_vec(), b.u_knots().to_vec())
        } else {
            (
                gb.clone(),
                b.p(),
                b.q(),
                b.u_knots().to_vec(),
                b.v_knots().to_vec(),
            )
        };
        if p != a.p() || q != a.q() {
            continue;
        }
        for (rev_u, rev_v) in [(false, false), (true, false), (false, true), (true, true)] {
            let uk = if rev_u { reversed(&uk)? } else { uk.clone() };
            let vk = if rev_v { reversed(&vk)? } else { vk.clone() };
            if uk != a.u_knots() || vk != a.v_knots() {
                continue;
            }
            let mut rows = pts.clone();
            if rev_u {
                rows.reverse();
            }
            if rev_v {
                for r in &mut rows {
                    r.reverse();
                }
            }
            if let Some(d) = control_distance(&ga, &rows) {
                best = Some(best.map_or(d, |x: f64| x.min(d)));
            }
        }
    }
    best
}

/// The largest distance between two control nets of one shape and the same weights (bit
/// for bit, positive). Where their positive weights differ (a curved Setback's fill made
/// again after a move, its weights computed afresh, #2343), within a ratio `rho < 1`
/// (`|w_a / w_b - 1| <= rho`), the largest distance between their Euclidean points plus
/// `2 rho / (1 - rho)` times the radius R of b's points about their centroid: with the
/// patches' convex weights `l = B w / sum B w`, `S_a - S_b = sum l_a (P_a - P_b) +
/// sum (l_a - l_b) (P_b - c)`, and `l_a = l_b (1 + d) / (1 + dbar)` (`|d|, |dbar| <= rho`)
/// gives `sum |l_a - l_b| <= 2 rho / (1 - rho)`. `None` otherwise.
fn control_distance(
    a: &[Vec<crate::nurbs::math::CPoint>],
    b: &[Vec<crate::nurbs::math::CPoint>],
) -> Option<f64> {
    use crate::nurbs::math::NOW;
    if a.len() != b.len() {
        return None;
    }
    let weight = |w: f64| if w == NOW { 1.0 } else { w };
    let mut worst = 0.0_f64;
    let mut same = true;
    for (ra, rb) in a.iter().zip(b) {
        if ra.len() != rb.len() {
            return None;
        }
        for (pa, pb) in ra.iter().zip(rb) {
            let (wa, wb) = (weight(pa.w), weight(pb.w));
            if wa.is_nan() || wa <= 0.0 || wb.is_nan() || wb <= 0.0 {
                return None;
            }
            if pa.w.to_bits() != pb.w.to_bits() {
                same = false;
                continue;
            }
            let d = Vec3::new(pa.x - pb.x, pa.y - pb.y, pa.z - pb.z).length() / wa;
            worst = worst.max(d);
        }
    }
    if same {
        return Some(worst);
    }
    let euclid = |p: &crate::nurbs::math::CPoint| {
        let w = weight(p.w);
        Vec3::new(p.x / w, p.y / w, p.z / w)
    };
    let (mut far, mut rho, mut count) = (0.0_f64, 0.0_f64, 0.0_f64);
    let mut centre = Vec3::ZERO;
    for (ra, rb) in a.iter().zip(b) {
        for (pa, pb) in ra.iter().zip(rb) {
            far = far.max((euclid(pa) - euclid(pb)).length());
            rho = rho.max((weight(pa.w) / weight(pb.w) - 1.0).abs());
            centre += euclid(pb);
            count += 1.0;
        }
    }
    if rho.is_nan() || rho >= 1.0 || count == 0.0 {
        return None;
    }
    centre *= 1.0 / count;
    let mut radius = 0.0_f64;
    for rb in b {
        for pb in rb {
            radius = radius.max((euclid(pb) - centre).length());
        }
    }
    Some(far + 2.0 * rho / (1.0 - rho) * radius)
}

/// `|a x b| <= sin`, `a` and `b` unit: the two directions are parallel to within `sin`.
pub fn parallel(a: Vec3, b: Vec3, sin: f64) -> bool {
    a.cross(b).length() <= sin
}
