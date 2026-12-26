// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::surface::fold_certificate` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::surface::fold_certificate::*;

use crate::error::Result;
use crate::geom::certified::above;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::math::det;
use crate::math::Vec3;
use crate::nurbs::b_spline_surface::p1::{BSplineSurface, BSplineSurfaceForm};
use crate::nurbs::math::{gamma, CPoint, NOW, NOZ};
use crate::nurbs::srf_basic::Surface as NlSurface;
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::offset::construction::bernstein::{Bernstein2, Binomials, MAX_DEGREE};

/// Closed-form certificates of the analytic kinds. In their STEP parameters (`u` the
/// angle about the axis, `v` the latitude, height or minor angle; angles in degrees)
/// `Du x Dv = lambda(v) n(u, v)` with `n` a normal field that never vanishes:
/// - sphere: `Du = r cos(v) t`, `Dv = r (-sin(v) rho + cos(v) z)`: `lambda = r^2 cos(v)`;
/// - cone: `Du = r(v) t`, `Dv = r' rho + z` (`|Dv| >= 1`): `lambda = r(v)`, linear;
/// - torus: `Du = (R + r cos(v)) t`, `Dv = r (-sin(v) rho + cos(v) z)`:
///   `lambda = r (R + r cos(v))`.
///
/// So the continuation folds exactly where `lambda` changes sign; `lambda` is shown not
/// to vanish over the merge domain except on the natural domain's closed `v` interval
/// (a pole or apex the face itself has). Its rounding is bounded by `gamma_16` of the
/// terms' sizes, a generous count of the operations in each closed form.
pub mod analytic {

    use super::{FoldCertificate, NotProvedReason};
    use crate::error::Result;
    use crate::geom::certified::above;
    use crate::geom::extent2d::Extent2d;
    use crate::math::det;
    use crate::nurbs::math::gamma;

    /// `v0`, `v1` and every multiple of 180 degrees between them (the extremes of
    /// `cos`), with `cos` at each: every value of `cos` on `[v0, v1]` lies between
    /// the least and the greatest of them, and a sign change of `a + b cos` shows at
    /// them. At most 64 extremes (an interval of more than 32 turns is refused by the
    /// caller seeing an undecided sign).
    pub fn cos_extremes(v0: f64, v1: f64) -> Vec<(f64, f64)> {
        let cos = |v: f64| det::cos(v * core::f64::consts::PI / 180.0);
        let mut out = vec![(v0, cos(v0)), (v1, cos(v1))];
        let turns = (v1 - v0) / 180.0;
        if turns.is_nan() || turns > 64.0 {
            // too many turns (or no width): an undecided entry off the natural domain
            out.push((f64::NAN, 0.0));
            return out;
        }
        let first = (v0 / 180.0).ceil();
        let mut m = first;
        while m * 180.0 < v1 && out.len() < 66 {
            // the exact extreme: +-1 at a multiple of 180 degrees
            // (`m` is an integer: halving and doubling it is exact)
            let c = if (0.5 * m).floor() * 2.0 == m {
                1.0
            } else {
                -1.0
            };
            out.push((m * 180.0, c));
            m += 1.0;
        }
        if m * 180.0 < v1 {
            // too many turns: an undecided entry off the natural domain
            out.push((f64::NAN, 0.0));
        }
        out
    }
}
