// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::b_spline_volume_n_lib` has in this crate, besides all that the crates below have under this name.


use crate::error::surface::SurfaceFailure;
use crate::error::{ignored, Result, SolidError};
use crate::geom::extent3d::Extent3d;
use crate::geom::geom_utility::p2::ContinuityType;
use crate::geom::pseudo_box::PseudoBox;
use crate::geom::tol::ANG_TOL_DEG;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BoundingBoxRequest;
use crate::surface::b_spline_volume::VolumeParam;
use crate::surface::b_spline_volume::VolumeParams;
use crate::surface::volume::p1::{DirectionDiscontinuities, Discontinuities3d};

pub const OP_CONTS: &str =
    "surface::b_spline_volume_n_lib::BSplineVolume::calculate_continuities_simple";

/// `SM_CONTINUITY_ANGLE` (degrees): the default angle tolerance of
/// `SmCurve::CalculateContinuities`.
pub const CONTINUITY_ANGLE: f64 = ANG_TOL_DEG;

/// `a < b` in upstream's `SmContinuityType` order.
pub const fn lower(a: ContinuityType, b: ContinuityType) -> bool {
    (a as i32) < (b as i32)
}

/// The representational continuity of a knot of multiplicity `mult` in degree
/// `degree`.
pub fn knot_continuity(degree: usize, mult: usize) -> ContinuityType {
    // A negative continuity order permits a jump across the knot.
    let Some(cont) = degree.checked_sub(mult) else {
        return ContinuityType::Discontinuous;
    };
    match cont {
        0 => ContinuityType::C0,
        1 => ContinuityType::C1,
        2 => ContinuityType::C1C2,
        3 => ContinuityType::C1C2C3,
        _ => ContinuityType::CInfinity,
    }
}

/// `sKnots[i]`, or `InvalidInput` where upstream reads past the array.
pub fn knot(k: &[f64], i: usize) -> Result<f64> {
    k.get(i).copied().ok_or(SolidError::InvalidInput {
        operation: OP_CONTS,
        reason: "sample knot index past the knot list (upstream reads stale memory)",
    })
}

/// Pads a single-span sample list with its midpoint and reduces a long one to five
/// samples (`[k0, .655 k0 + .345 kn, .5 k0 + .5 kn, .155 k0 + .845 kn, kn]`).
pub fn sample_knots(k: &mut Vec<f64>) {
    // add midKnot to singleSpan KnotVectors to avoid degenerate computations
    if let [a, b] = k[..] {
        *k = vec![a, 0.5 * (a + b), b];
    }
    // reduce large knot counts to 5 sample points (don't need more)
    if k.len() > 5 {
        if let (Some(&k0), Some(&kn)) = (k.first(), k.last()) {
            k.truncate(5);
            if let [_, k1, k2, k3, k4] = &mut k[..] {
                *k4 = kn;
                *k3 = 0.155 * k0 + 0.845 * *k4;
                *k2 = 0.5 * k0 + 0.5 * *k4;
                *k1 = 0.655 * k0 + 0.345 * *k4;
            }
        }
    }
}
