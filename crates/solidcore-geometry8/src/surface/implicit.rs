// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::implicit` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry2::surface::implicit::*;
pub(crate) use ::solidcore_geometry3::surface::implicit::*;
pub(crate) use ::solidcore_geometry6::surface::implicit::*;

use crate::blend::fillet_section::interval::Ivl;
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::axis2_placement::{axes_are_orthonormal, Axis2Placement};
use crate::geom::extent2d::Extent2d;
use crate::kernel::{CancelToken, Kernel};
use crate::math::det;
use crate::math::{Vec2, Vec3, PI};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::{gamma, NOW, NOZ};
use crate::nurbs::srf_tool::p1::decompose_to_bez;
use crate::surface::cone::Cone;
use crate::surface::plane::Plane;
use crate::surface::sphere::Sphere;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::torus::Torus;

/// Methods of [`AnalyticSupport`] that need more than its own crate has.
pub trait AnalyticSupportInGeometry8: Sized {
    fn label_stands(k: &Kernel, s: &Surface) -> Result<bool>;
}

impl AnalyticSupportInGeometry8 for AnalyticSupport {
    /// Whether `s`'s form proves its analytic label ([`Self::check`]'s test): true where it
    /// has no label or no form, so nothing to prove.
    ///
    /// # Errors
    ///
    /// Those of making the form and of [`lies_on`].
    fn label_stands(k: &Kernel, s: &Surface) -> Result<bool> {
        let Some(a) = Self::of(s) else {
            return Ok(true);
        };
        match crate::blend::fillet_section::station::as_b_spline(k, s)? {
            Some(form) => lies_on(&form, &a.implicit()),
            None => Ok(true),
        }
    }
}
