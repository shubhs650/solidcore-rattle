// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `sweep::section_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry4::sweep::section_blend::*;
pub(crate) use ::solidcore_geometry5::sweep::section_blend::*;

use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::math::det;
use crate::math::{Point3, Vec3};
use crate::nurbs::b_spline_curve::KnotType;
use crate::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use crate::nurbs::crv_fit::p1::{interp_given_params, interp_knot_vector};
use crate::nurbs::knots::KnotVector;
use crate::nurbs::math::NOW;
use crate::surface::surface::{Surface, SurfaceKind};

/// The blend surface through `sections` ([`section_blend`]) as a surface keeping its
/// definition ([`SectionBlendDefinition`]): what a face of the blend carries, and what
/// [`Surface::procedural_blend`] reads back and re-certifies.
///
/// # Errors
///
/// Those of [`section_blend`].
pub fn section_blend_surface(
    sections: Vec<Vec<SectionFrame>>,
    orders: [EndOrder; 2],
    crown: [f64; 2],
) -> Result<Surface> {
    let (definition, net) = SectionBlendDefinition::create(sections, orders, crown)?;
    let mut surface = Surface::from(net);
    surface.set_section_blend_definition(definition);
    Ok(surface)
}

/// Methods of [`SectionBlendDefinition`] that need more than its own crate has.
pub trait SectionBlendDefinitionInGeometry6: Sized {
    fn recertify(&self, net: &Surface) -> Result<f64>;
}

impl SectionBlendDefinitionInGeometry6 for SectionBlendDefinition {
    /// Re-certifies `net` against this definition: the net is a B-spline surface, and the
    /// rebuilt surface ([`SectionBlendDefinition::rebuild`]) is it exactly, the same degrees,
    /// knots, control points and weights bit for bit in some orientation of the parameter
    /// square (the swap and reversals a face's net takes). Returns the distance proved, 0.
    ///
    /// # Errors
    ///
    /// `InvalidInput` naming what fails; those of the rebuild.
    fn recertify(&self, net: &Surface) -> Result<f64> {
        let refuse = |why| SolidError::invalid_input(OP_RECERTIFY, why);
        let SurfaceKind::BSpline(form) = net.kind() else {
            return Err(refuse("a section blend's net is a B-spline surface"));
        };
        let rebuilt = self.rebuild()?;
        match crate::surface::procedural_blend::corner::net_distance(&rebuilt, form) {
            Some(d) if d <= 0.0 => Ok(0.0),
            _ => Err(refuse("a section blend's net is not its definition's")),
        }
    }
}

/// One edge of a walked chain: the edge, its curve and interval, and whether it runs backwards
/// in the chain.
pub struct Run {
    pub edge: crate::topology::EdgeId,
    pub curve: crate::curve::curve::Curve,
    pub ivl: crate::geom::extent1d::Extent1d,
    pub backwards: bool,
}
