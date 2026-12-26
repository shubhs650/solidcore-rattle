// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::corner` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::surface::procedural_blend::corner::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_blend::corner::*;
use crate::methods::*;

use std::sync::Arc;

use crate::blend::blend_corner::mixed::algebra::{self, Crv, Side, V4};
use crate::blend::blend_corner::tight_spec::TightCornerSpec;
use crate::blend::blend_setback::valid_spring_lifts;
use crate::blend::blend_setback::Face;
use crate::blend::blend_setback::Fill;
use crate::blend::blend_setback::FillStats;
use crate::blend::blend_setback::Round;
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

/// Methods of [`CornerDefinition`] that need more than its own crate has.
pub trait CornerDefinitionInGeometry8: Sized {
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()>;
}

impl CornerDefinitionInGeometry8 for CornerDefinition {
    /// Moves the definition with its net (`Transform`): its surfaces, curves, points and
    /// directions by the same motion; a uniform scale scales its lengths with them.
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a scale that is not uniform and positive (a corner's construction
    /// is not kept under it); those of the surfaces' and curves' transforms.
    fn transform(
        &mut self,
        k: &Kernel,
        rotate_n_move: &Axis2Placement,
        scale: Option<Vec3>,
        depth: usize,
    ) -> Result<()> {
        let mut factor = 1.0;
        if let Some(sc) = scale {
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // refuses NaN too
            if !are_same(sc.x, sc.y) || !are_same(sc.x, sc.z) || !(sc.x > EFF_ZERO) {
                return Err(SolidError::invalid_input(
                    OP_TRANSFORM,
                    "a corner's face moves rigidly or by a uniform scale",
                ));
            }
            factor = sc.x;
        }
        let point = |p: Point3| rotate_n_move.transform_point(p * factor);
        match self {
            Self::Ball(d) => {
                // the centre as the patch moves its own (BallPatch::transform), to its bits
                d.centre = BallPatch::move_centre(d.centre, rotate_n_move, scale)?;
                d.radius *= factor;
                for c in &mut d.boundary {
                    c.transform(rotate_n_move, scale)?;
                }
            }
            Self::Swept(d) => {
                d.common
                    .transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
                d.axis_point = point(d.axis_point);
                d.axis = rotate_n_move.transform_vector(d.axis).unitize()?;
                for c in &mut d.centres {
                    *c = point(*c);
                }
                d.radius *= factor;
                d.tol *= factor;
            }
            Self::End(d) => {
                d.support
                    .transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
                for c in &mut d.boundary {
                    c.transform(rotate_n_move, scale)?;
                }
            }
            Self::Setback(d) => {
                let fill = Arc::make_mut(&mut d.fill);
                for f in &mut fill.faces {
                    f.point = point(f.point);
                    f.normal = rotate_n_move.transform_vector(f.normal).unitize()?;
                    // a quadric's axis turns with it and its radius scales; a cone's slope,
                    // a ratio, and the side the material is on are kept (#2343)
                    if f.is_curved() {
                        f.axis = rotate_n_move.transform_vector(f.axis).unitize()?;
                        f.radius *= factor;
                    }
                }
                for r in &mut fill.rounds {
                    r.surface
                        .transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
                }
                fill.tol *= factor;
                fill.containment *= factor;
                for lift in &mut fill.spring_lifts {
                    *lift *= factor;
                }
            }
            Self::Mixed(d) => {
                // (its ribbons' scalars are not kept under a scale)
                if scale.is_some() {
                    return Err(SolidError::invalid_input(
                        OP_TRANSFORM,
                        "a mixed corner's face moves rigidly",
                    ));
                }
                for b in &mut d.blends {
                    b.transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
                }
                d.common
                    .transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
                d.transform(rotate_n_move);
            }
            Self::TightCorner(d) => {
                d.base
                    .transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
                d.cylinder
                    .transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
                for w in &mut d.walls {
                    w.transform_at_depth(k, rotate_n_move, scale, depth + 1)?;
                }
                d.spec.axis_origin = point(d.spec.axis_origin);
                d.spec.base_normal = rotate_n_move
                    .transform_vector(d.spec.base_normal)
                    .unitize()?;
                for n in &mut d.spec.wall_normals {
                    *n = rotate_n_move.transform_vector(*n).unitize()?;
                }
                d.spec.corner_radius *= factor;
                d.spec.round_radius *= factor;
                d.tol *= factor;
            }
        }
        Ok(())
    }
}
