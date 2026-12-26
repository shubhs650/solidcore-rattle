// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::corner` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry8::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry9::surface::procedural_blend::corner::*;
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

/// Methods of [`SetbackFill`] that need more than its own crate has.
pub trait SetbackFillInGeometry10: Sized {
    fn refill(&self, k: &Kernel, certify: bool) -> Result<Fill>;
}

impl SetbackFillInGeometry10 for SetbackFill {
    /// The fill the definition gives: the rule run on it ([`fill_hole`]), and its
    /// containment certified within the tolerance ([`containment_kept`]).
    ///
    /// # Errors
    ///
    /// The rule's refusal; `InvalidInput` for a fill that stands past a face farther than
    /// the tolerance; those of the rule's evaluations.
    fn refill(&self, k: &Kernel, certify: bool) -> Result<Fill> {
        let rounds: Vec<Round<'_>> = self
            .rounds
            .iter()
            .map(|r| Round {
                surface: &r.surface,
                along: r.along,
                end: r.end,
                corner_above: r.corner_above,
            })
            .collect();
        // the refill verifies the definition's geometry (it rebuilds the same patches):
        // a fill built with the certificate must refill with it (the degree it picked),
        // and a fill built without it (the growth's fallback, #13775) without
        let fill = fill_hole_with_spring_lifts(
            k,
            &self.faces,
            &rounds,
            self.order,
            self.tol,
            certify,
            &self.spring_lifts,
            &mut FillStats::default(),
        )
        .map_err(|r| r.error)?;
        if containment_kept(k, &fill, &self.faces, self.tol)? > self.tol {
            return Err(refuse("a setback's fill stands past a face it meets"));
        }
        Ok(fill)
    }
}

/// Methods of [`SetbackDefinition`] that need more than its own crate has.
pub trait SetbackDefinitionInGeometry10: Sized {
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64>;
}

impl SetbackDefinitionInGeometry10 for SetbackDefinition {
    /// The rule run again from the definition, and the net's certified distance from its
    /// patch ([`net_distance`]: 0 where it is the patch), held to the fill's tolerance.
    fn recertify(&self, k: &Kernel, net: &Surface) -> Result<f64> {
        let fill = self.fill.refill(k, self.fill.certified)?;
        let patch = fill
            .patches
            .get(self.patch)
            .ok_or_else(|| refuse("a setback's patch is not one of its fill's"))?;
        match net_distance(patch, &form_of(k, net)?) {
            Some(d) if d <= self.fill.tol => Ok(d),
            _ => Err(refuse("a setback's patch is not its fill's")),
        }
    }
}
