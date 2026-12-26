// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::side` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::surface::side::*;
pub(crate) use ::solidcore_geometry4::surface::side::*;
use crate::methods::*;

use std::borrow::Cow;

use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::{BSplineSurface, IsoCurveOptions, SurfParamType};
use crate::nurbs::math::{gamma, CPoint, NOW};
use crate::nurbs::srf_basic::Surface as Net;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::surface::{Surface, SurfaceKind};

/// The Bezier pieces of the iso curve of `form` at `fixed` (constant v when `along_u`, else
/// constant u) between the parameters `from` and `to`, in order from `from`, and how many
/// rounding levels made them.
pub fn iso_pieces(
    k: &Kernel,
    form: &BSplineSurface,
    along_u: bool,
    fixed: f64,
    from: f64,
    to: f64,
) -> Result<(Vec<Piece>, usize)> {
    let param = if along_u {
        SurfParamType::V
    } else {
        SurfParamType::U
    };
    // within the form's knots, exactly: the iso extraction clamps a parameter outside them
    // (by up to 1e-6) and the pieces would be cut to them, neither said
    let nurb = form.gw_nurb().ok_or_else(|| {
        SolidError::surface(
            OP_LENGTH,
            SurfaceFailure::Defect {
                why: "the form the iso's pieces are cut from has no NURB, though its caller read the form's NURB to size its rounding, or built the differenced form from a NURB",
            },
        )
    })?;
    let (held, along) = if along_u {
        (nurb.v_knots(), nurb.u_knots())
    } else {
        (nurb.u_knots(), nurb.v_knots())
    };
    let inside = |x: f64, k: &[f64]| matches!((k.first(), k.last()), (Some(&a), Some(&b)) if x >= a && x <= b);
    if !(inside(fixed, held) && inside(from, along) && inside(to, along)) {
        return Err(SolidError::invalid_input(
            OP_LENGTH,
            "a parameter is outside the surface's knots",
        ));
    }
    let opts = IsoCurveOptions {
        domain: None,
        uv_iso_curve: false,
    };
    let iso = form
        .create_iso_parametric_curve(k, param, fixed, opts)?
        .curve;
    let nurb = iso.nurb.as_ref().ok_or_else(|| {
        SolidError::surface(
            OP_LENGTH,
            SurfaceFailure::Defect {
                why: "the iso curve has no NURB, though the iso extraction without a domain always makes its curve from a NURB",
            },
        )
    })?;
    let (a, b) = if from <= to { (from, to) } else { (to, from) };
    let mut out = Vec::new();
    let mut p = 0;
    for seg in nurb.decompose_bez()? {
        p = seg.degree();
        let (Some(&s0), Some(&s1)) = (seg.knots().first(), seg.knots().last()) else {
            continue;
        };
        let (lo, hi) = (a.max(s0), b.min(s1));
        if lo.partial_cmp(&hi) != Some(core::cmp::Ordering::Less) {
            continue;
        }
        let h: Piece = seg
            .cpts()
            .iter()
            .map(|c| {
                if c.w == NOW {
                    [c.x, c.y, c.z, 1.0]
                } else {
                    [c.x, c.y, c.z, c.w]
                }
            })
            .collect();
        out.push(cut(&h, (lo - s0) / (s1 - s0), (hi - s0) / (s1 - s0)));
    }
    if from > to {
        out.reverse();
        for piece in &mut out {
            piece.reverse();
        }
    }
    // the iso extraction (at most the fixed direction's degree + 1 levels), the
    // decomposition (p) and the cut (2 p)
    let q = form.degree(param);
    Ok((out, q + 1 + 3 * p))
}
