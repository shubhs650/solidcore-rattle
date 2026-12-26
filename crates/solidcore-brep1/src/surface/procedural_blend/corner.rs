// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::corner` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry8::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry9::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry10::surface::procedural_blend::corner::*;
use crate::methods::*;

use std::sync::Arc;

use crate::blend::blend_corner::mixed::algebra::{self, Crv, Side, V4};
use crate::blend::blend_corner::tight_spec::TightCornerSpec;
use crate::blend::blend_setback::{
    containment_kept, fill_hole_with_spring_lifts, valid_spring_lifts, Face, Fill, FillStats, Round,
};
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::surface::ball_patch::{BallPatch, ON_SPHERE_REL_TOL};
use crate::surface::implicit::{lies_on, AnalyticSupport};
use crate::surface::surface::{Surface, SurfaceKind};

/// Methods of [`TightCornerDefinition`] that need more than its own crate has.
pub trait TightCornerDefinitionInBrep1: Sized {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64>;
}

impl TightCornerDefinitionInBrep1 for TightCornerDefinition {
    /// Re-certifies `net` against the four actual support surfaces (`base`, `cylinder`, `walls`):
    /// re-derives the corner centre (intersection of `base` and both walls offset by `R`), virtual
    /// sharp corner, and exact `3 x 3` rational biquadratic patch directly from the supports,
    /// verifies agreement with the stored specification, and proves `net` matches the derived
    /// patch within `self.tol`. As an exact corner kind, returns `Ok(0.0)`.
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        let (derived, v_sharp, p_apex) = TightCornerSpec::derive_from_supports(
            k,
            &self.base,
            &self.cylinder,
            [&self.walls[0], &self.walls[1]],
            self.spec.round_radius,
            self.spec.base_normal,
            self.spec.wall_normals,
            self.tol,
        )
        .map_err(|e| {
            if e.is_unported_or_cancelled() {
                e
            } else {
                refuse("a tight corner's supports do not match its exact corner geometry")
            }
        })?;
        if derived.axis_origin.distance(self.spec.axis_origin) > self.tol
            || (derived.corner_radius - self.spec.corner_radius).abs() > self.tol
        {
            return Err(refuse(
                "a tight corner's stored spec disagrees with its support faces",
            ));
        }
        let patch = derived.patch_from_points(false, v_sharp, p_apex)?;
        match net_distance(&patch, &form_of(k, net)?) {
            Some(d) if d <= self.tol => Ok(0.0),
            _ => Err(refuse(
                "a tight corner's net is not its exact biquadratic patch",
            )),
        }
    }
}

/// Methods of [`CornerDefinition`] that need more than its own crate has.
pub trait CornerDefinitionInBrep1: Sized {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64>;
}

impl CornerDefinitionInBrep1 for CornerDefinition {
    /// Re-certifies `net` against this definition: the distance proved (0 for an exact
    /// kind).
    ///
    /// # Errors
    ///
    /// `InvalidInput` naming what fails; those of the checks' evaluations.
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        match self {
            Self::Ball(d) => d.recertify(k, net),
            Self::Swept(d) => d.recertify(k, net),
            Self::End(d) => d.recertify(k, net),
            Self::Setback(d) => d.recertify(k, net),
            Self::Mixed(d) => d.recertify(k, net),
            Self::TightCorner(d) => d.recertify(k, net),
        }
    }
}
