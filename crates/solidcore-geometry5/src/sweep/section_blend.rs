// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::section_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::sweep::section_blend::*;

use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::math::det;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::crv_fit::p1::{interp_given_params, interp_knot_vector};
use crate::nurbs::knots::KnotVector;
use crate::nurbs::math::NOW;

/// A section blend's definition, kept on its face's surface (its net): the sections, the end
/// orders and crowns, and the motions the net took since it was made, in order. The net is
/// [`section_blend`] of them with each motion applied by [`BSplineSurface::transform`], bit for
/// bit (bound 0). A motion is kept, not applied to the sections: moving the sections and
/// building again rounds differently from moving the net, so only the replay is exact.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionBlendDefinition {
    sections: Vec<Vec<SectionFrame>>,
    orders: [EndOrder; 2],
    crown: [f64; 2],
    motions: Vec<Motion>,
}

impl SectionBlendDefinition {
    /// The blend through `sections` ([`section_blend`]) and its definition, no motion yet.
    ///
    /// # Errors
    ///
    /// Those of [`section_blend`].
    pub fn create(
        sections: Vec<Vec<SectionFrame>>,
        orders: [EndOrder; 2],
        crown: [f64; 2],
    ) -> Result<(Self, BSplineSurface)> {
        let net = section_blend(&sections, orders, crown)?;
        Ok((
            Self {
                sections,
                orders,
                crown,
                motions: Vec::new(),
            },
            net,
        ))
    }

    /// A definition from its parts, as a record holds them; not checked here: the rebuild
    /// ([`SectionBlendDefinition::rebuild`]) refuses what [`section_blend`] refuses, and
    /// [`SectionBlendDefinition::recertify`] a net that is not the rebuilt one.
    #[must_use]
    pub const fn from_parts(
        sections: Vec<Vec<SectionFrame>>,
        orders: [EndOrder; 2],
        crown: [f64; 2],
        motions: Vec<Motion>,
    ) -> Self {
        Self {
            sections,
            orders,
            crown,
            motions,
        }
    }

    /// The cross-sections, as the blend was made through them (before any motion).
    #[must_use]
    pub fn sections(&self) -> &[Vec<SectionFrame>] {
        &self.sections
    }

    /// The continuity held at the first and the last section.
    #[must_use]
    pub const fn orders(&self) -> [EndOrder; 2] {
        self.orders
    }

    /// The crowns at the first and the last section.
    #[must_use]
    pub const fn crown(&self) -> [f64; 2] {
        self.crown
    }

    /// The motions the net took since it was made, in order.
    #[must_use]
    pub fn motions(&self) -> &[Motion] {
        &self.motions
    }

    /// The net's certified distance from the definition: 0, the net is the rebuilt surface.
    #[must_use]
    pub const fn bound(&self) -> f64 {
        0.0
    }

    /// The net the definition gives: [`section_blend`] of the sections, then each motion.
    ///
    /// # Errors
    ///
    /// Those of [`section_blend`] and of the transforms.
    pub fn rebuild(&self) -> Result<BSplineSurface> {
        let mut net = section_blend(&self.sections, self.orders, self.crown)?;
        for m in &self.motions {
            net.transform(&m.rotate_n_move, m.scale)?;
        }
        Ok(net)
    }

    /// Moves the definition with its net (`Transform`): the motion is kept, to be replayed on
    /// the rebuilt surface. Any motion the net takes is followed, a scale that is not uniform
    /// among them: the definition is the blend then its motions, whatever they are.
    pub fn transform(&mut self, rotate_n_move: &Axis2Placement, scale: Option<Vec3>) {
        self.motions.push(Motion {
            rotate_n_move: *rotate_n_move,
            scale,
        });
    }
}
