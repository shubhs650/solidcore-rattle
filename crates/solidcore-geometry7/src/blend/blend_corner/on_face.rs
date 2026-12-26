// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::blend_corner::on_face` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::blend::blend_corner::on_face::*;

use std::borrow::Cow;
use std::collections::VecDeque;

use cad_geom::interval::{round_up, Ivl};
use crate::curve::curve::{Curve, CurveKind};
use crate::error::Result;
use crate::geom::extent3d::Extent3d;
use crate::geom::vector3d::sqrt;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};

/// Whether the rational Bézier curve `curve` (its homogeneous Bernstein coefficients) comes
/// within `gap` of any of `pieces` (each such a curve too): [`Clearance::Clear`] only where
/// that is proved on the pieces' control points (module docs).
///
/// # Errors
///
/// The kernel's cancellation.
pub fn clear_of(k: &Kernel, curve: &[Hom], pieces: &[Vec<Hom>], gap: f64) -> Result<Clearance> {
    let Some(a) = Piece::new(curve) else {
        return Ok(Clearance::Near);
    };
    let mut stack = Vec::new();
    for p in pieces {
        let Some(b) = Piece::new(p) else {
            return Ok(Clearance::Near);
        };
        stack.push((a.clone(), b));
    }
    let mut tried = 0;
    while let Some((a, b)) = stack.pop() {
        k.check_cancelled(OP)?;
        tried += 1;
        if tried > PAIRS {
            return Ok(Clearance::Near);
        }
        let (Some(pa), Some(pb)) = (a.euclidean(), b.euclidean()) else {
            return Ok(Clearance::Near);
        };
        if apart(&pa, &pb) > gap + a.rounding + b.rounding {
            continue;
        }
        let (wa, wb) = (width(&pa), width(&pb));
        // the wider is halved, where it may be; neither: undecided
        let halve_a = a.depth > 0 && (wa >= wb || b.depth == 0);
        if halve_a {
            let (a0, a1) = a.halves();
            stack.push((a1, b.clone()));
            stack.push((a0, b));
        } else if b.depth > 0 {
            let (b0, b1) = b.halves();
            stack.push((a.clone(), b1));
            stack.push((a, b0));
        } else {
            return Ok(Clearance::Near);
        }
    }
    Ok(Clearance::Clear)
}
