// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::offset_definition` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::offset_definition::*;
pub(crate) use ::solidcore_geometry6::surface::offset_definition::*;
use crate::methods::*;

use crate::blend::fillet_section::interval::{round_up, Ivl};
use crate::blend::fillet_section::recertify::transform_rounding;
use crate::blend::fillet_section::station::as_b_spline;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::Point2;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::math::MAX_DERIVATIVE;
use crate::nurbs::srf_basic::Surface as Nurb;
use crate::offset::construction::sheets::{offset_net_bound, offset_net_bound_unrounded, AxisMap};
use crate::surface::procedural_blend::convert::{surface_of, surface_record};
use crate::surface::procedural_blend::record::{OffsetDefinitionRecord, ParameterMapRecord};
use crate::surface::procedural_blend::{Proof, UNCERTIFIED_CEILING};
use crate::surface::procedural_sweep::ProceduralSweep;
use crate::surface::surface::p2::{Surface, SurfaceKind};

/// Methods of [`OffsetDefinition`] that need more than its own crate has.
pub trait OffsetDefinitionInGeometry8: Sized {
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
}

impl OffsetDefinitionInGeometry8 for OffsetDefinition {
    /// Moves the definition with its net by `rotate_n_move` after the scale `scale` (one it
    /// [`OffsetDefinition::follows`]). With `f` the scale and `eps = 3 eta` (`eta` the
    /// largest of `| |X|^2 - 1 |`, `| |Y|^2 - 1 |`, `|X . Y|`, enclosed with the rounding of
    /// computing it), the motion is `f (R + E) + t`,
    /// `R` a rotation and `|E| <= eps`; the moved net is then within
    /// `f (1 + eps) bound + f |d| 3 eps / (1 - eps)` of the moved base's offset by `f d`
    /// (the image of `n` is within `eps` of `R n`, the moved base's unit normal within
    /// `2 eps / (1 - eps)` of it), to which the rounding of moving a B-spline base adds
    /// its own ([`transform_rounding`]).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a scale it does not follow or a placement too far from a rotation
    /// (`eps >= 1`); those of the base's motion.
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        if !Self::follows(scale) {
            return Err(SolidError::invalid_input(
                OP,
                "an offset's definition moves rigidly or by a uniform scale",
            ));
        }
        let f = scale.map_or(1.0, |s| s.x);
        // (a placement too far from a rotation refuses before the base moves)
        motion_deviation(rotate_n_move)?;
        let mut base = self.base.clone();
        base.transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
        let rounding = match base.kind() {
            SurfaceKind::BSpline(net) => transform_rounding(net)?,
            _ => 0.0,
        };
        let bound = moved_offset_bound(rotate_n_move, f, self.bound, self.distance, rounding)?;
        self.base = base;
        self.distance *= f;
        self.bound = bound;
        Ok(())
    }
}
