// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `eval::pcurve` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::eval::pcurve::*;
pub(crate) use ::solidcore_geom::eval::pcurve::*;
pub(crate) use ::solidcore_geometry3::eval::pcurve::*;
use super::boundary_reparam::reparametrised;
use super::spline::{EvalSurface, Nurbs};
use super::uv::{self, Domain};
use super::vec::{v3, VecExt};
use super::{Axes, Curve, Curve2, CurveEval, EvalError, Surface, SurfaceEval};
use crate::math::det;
use crate::math::Vec3;
use crate::nurbs::crv_basic::Curve as NlCurve;
use crate::nurbs::crv_deviation::{certified_distance, norm_up};
use crate::nurbs::math::{gamma, CPoint, NOW, UNIT};
use crate::nurbs::srf_basic::{Direction, Surface as NlSurface};
use crate::nurbs::srf_tool::p1::extract_iso_crv;
use crate::SolidError;
use std::collections::HashMap;

/// Whether the oriented pcurves wind clockwise, using a certified signed area. `None`
/// means the bounds on the signed area could not establish its sign.
///
/// # Errors
/// Invalid pcurves or cancellation, as in [`crate::mass::loop_area::loop_area_sign`].
pub fn loop_is_clockwise(
    k: &crate::Kernel,
    pcurves: &[(&Curve2, bool)],
) -> crate::Result<Option<bool>> {
    use crate::blend::fillet_section::certificate::NurbsCurve;
    use crate::mass::loop_area::{loop_area_sign, LoopAreaSign};

    let mut nurbs = Vec::new();
    for &(curve, forward) in pcurves {
        let (u, n, pw) = match curve {
            Curve2::Spline { knots, points } => (
                knots,
                points.len(),
                points.iter().flat_map(|&[x, y]| [x, y, 0.0, 1.0]).collect(),
            ),
            Curve2::RationalSpline { knots, homogeneous } => (
                knots,
                homogeneous.len(),
                homogeneous
                    .iter()
                    .flat_map(|&[xw, yw, w]| [xw, yw, 0.0, w])
                    .collect(),
            ),
        };
        let p = u
            .len()
            .checked_sub(n)
            .and_then(|d| d.checked_sub(1))
            .ok_or_else(|| {
                SolidError::invalid_input("pcurve::loop_is_clockwise", "pcurve degree")
            })?;
        nurbs.push((
            NurbsCurve {
                p,
                n,
                u: u.clone(),
                pw,
            },
            forward,
        ));
    }
    let curves: Vec<_> = nurbs
        .iter()
        .map(|(curve, forward)| (curve, *forward))
        .collect();
    Ok(match loop_area_sign(k, &curves)? {
        LoopAreaSign::Positive(_) => Some(false),
        LoopAreaSign::Negative(_) => Some(true),
        LoopAreaSign::Undecided(_) => None,
    })
}

/// Most knots a cut takes (the neutral `solidcore-nurbs`' bound, which its cut checks).
use solidcore_nurbs::knot_cut::MAX_KNOTS;

/// The knot span of a parameter (moved to the neutral `solidcore-nurbs`, re-exported here).
pub(crate) use solidcore_nurbs::find_span;

/// Boehm insertion and the exact cut (moved to the neutral `solidcore-nurbs`, re-exported here).
pub(crate) use solidcore_nurbs::knot_cut::insert_guide_knot;
#[cfg(feature = "test-support")]
use solidcore_nurbs::knot_cut::insert_knot;
pub(crate) use solidcore_nurbs::knot_cut::{drop_unsupported_knots, segment};
use solidcore_nurbs::knot_cut::{segment_data, SegmentError};
