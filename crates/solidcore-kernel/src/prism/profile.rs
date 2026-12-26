// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `prism::profile` has in this crate, besides all that the crates below have under this name.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub use ::solidcore_base::prism::profile::*;
pub use ::solidcore_geometry2::prism::profile::*;
pub use ::solidcore_geometry3::prism::profile::*;
pub use ::solidcore_geometry4::prism::profile::*;
pub use ::solidcore_geometry5::prism::profile::*;
pub use ::solidcore_geometry6::prism::profile::*;
pub use ::solidcore_geometry7::prism::profile::*;
pub use ::solidcore_geometry9::prism::profile::*;
pub use ::solidcore_geometry10::prism::profile::*;
 // NaN-refusing tests, kept as written

pub mod line_family;

use crate::math::det;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::fmt;

use crate::curve::curve::Curve;
use crate::curve::ellipse::Ellipse;
use crate::curve::line::Line;
use crate::error::{Result, SolidError};
use crate::eval::Frame;
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::certified::Bounded;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, Vec2};
use crate::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use crate::nurbs::crv_basic::CONIC_ANGLE_TOL_DEG;
use crate::nurbs::crv_common::DEFAULT_ANGLE_TOL;

pub mod crossing;

pub use crossing::{loop_crosses, loops_meet, near_miss};
pub use crossing::{on_arc, on_seg};

/// `gamma_k = k u / (1 - k u)` (Higham §3.1): the kernel's one copy.
pub use crate::nurbs::math::gamma;

#[cfg(test)]
pub mod conic_factor_tests {

    use super::conic_factor;
    use crate::math::det;

    /// A parabola (`w = 1`) takes 2/3 of its control triangle; a hyperbola (`w = cosh 1`) takes
    /// `cosh 1 (sinh 1 cosh 1 - 1) / sinh³ 1`; across `w = 1` the share is continuous; a weight
    /// that isn't positive has none.
    #[test]
    fn a_conics_share_of_its_control_triangle_is_its_closed_form() {
        let share = |w: f64| conic_factor(w).map(|(value, _)| value);
        assert!(share(1.).is_some_and(|v| (v - 2. / 3.).abs() < 1e-15));
        let (c, sh) = (det::cosh(1.), det::sinh(1.));
        assert!(share(c).is_some_and(|v| (v - c * (sh * c - 1.) / (sh * sh * sh)).abs() < 1e-12));
        for w in [1. - 1.1e-4, 1. - 0.9e-4, 1. + 0.9e-4, 1. + 1.1e-4] {
            assert!(
                share(w).is_some_and(|v| (v - (2. / 3. - 4. / 15. * (1. - w))).abs() < 1e-8),
                "{w}"
            );
        }
        for w in [0., -0.5, f64::NAN] {
            assert!(share(w).is_none(), "{w}");
        }
    }
}
