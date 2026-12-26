// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::b_spline_curve::trim_image` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::nurbs::b_spline_curve::trim_image::*;
use crate::methods::*;

use std::collections::VecDeque;

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::series::V3;
use crate::blend::fillet_section::station::ders_basis;
use crate::blend::fillet_section::station::span;
use crate::blend::fillet_section::station::Nurbs;
use crate::error::Result;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::curve_enclosure::{curve_derivs_over, curve_derivs_over_about, NurbsCurve};
use crate::surface::surface::{Surface, SurfaceKind};

/// Certify a polynomial space curve directly, using the same homogeneous
/// polynomial radius enclosure as a surface image.
pub fn radius_clears_in_space(
    k: &Kernel,
    trim: &BSplineCurve,
    lo: f64,
    hi: f64,
    tol: f64,
) -> Result<bool> {
    let curve = NurbsCurve::of(trim)?;
    if curve.pw.len() % 4 != 0
        || !curve.pw.iter().skip(3).step_by(4).all(|w| *w == 1.0)
        || has_corner_knot(&curve, lo, hi)
    {
        return Ok(false);
    }
    // Center the enclosure at the nearer endpoint. Its collapsed controls
    // then subtract to zero before basis derivatives are summed, preserving
    // the tiny cross product near a zero-speed end far from the origin.
    let Some(about) = nearer_end_control(&curve, 0.5 * (lo + hi)) else {
        return Ok(false);
    };
    let mut cuts = vec![lo];
    for &u in &curve.u {
        if u > lo && u < hi && cuts.last().is_some_and(|&v| u > v) {
            cuts.push(u);
        }
    }
    cuts.push(hi);
    let mut pieces: VecDeque<_> = cuts
        .windows(2)
        .filter_map(|w| match w {
            [a, b] => Some((*a, *b, 0)),
            _ => None,
        })
        .collect();
    let mut count = 0;
    while let Some((a, b, depth)) = pieces.pop_front() {
        k.check_cancelled(OP)?;
        count += 1;
        if count > MAX_PIECES {
            return Ok(false);
        }
        let m = 0.5 * (a + b);
        let h = Ivl::from(round_up((b - m).max(m - a)));
        let span_t = span(&curve.u, curve.p, curve.n, m);
        let d = curve_derivs_over_about(&curve, Ivl::from(m), curve.p, Some(span_t), about)?;
        let mut q = [Poly::new(), Poly::new(), Poly::new()];
        let mut scale = Ivl::from(1.0);
        for (j, dj) in d.iter().enumerate() {
            if j > 0 {
                scale = scale * h / Ivl::from(j as f64);
            }
            for (p, coord) in q.iter_mut().zip([dj.x, dj.y, dj.z]) {
                p.push(coord * scale);
            }
        }
        let one: Poly = vec![Ivl::from(1.0)];
        if polynomial_image_clears(&q, &one, h, ImageBound::Radius(tol)) {
            continue;
        }
        if depth >= MAX_HALVINGS || !(a < m && m < b) {
            return Ok(false);
        }
        pieces.push_back((a, m, depth + 1));
        pieces.push_back((m, b, depth + 1));
    }
    Ok(true)
}
