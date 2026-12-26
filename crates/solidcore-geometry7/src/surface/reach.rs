// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::reach` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::surface::reach::*;

use crate::blend::fillet_section::station::Nurbs;
use crate::curve::curve::Curve;
use crate::error::{Result, SolidError};
use crate::geom::extent2d::Extent2d;
use crate::geom::extent3d::Extent3d;
use crate::geom::nurbs_enclosure::nurbs_partials_over_box;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::nurbs::b_spline_surface::{BSplineSurface, SurfParamType};
use crate::offset::construction::sheets::{certify_regular, Regularity};
use crate::surface::extend::SideExtension;
use crate::surface::extend::{Continuity, ExtendRefusal};
use crate::surface::side::BoxSide;
use crate::surface::surface::Surface;

/// A surface continued past some sides of its box ([`continued_across`]).
#[derive(Debug, Clone)]
pub struct Continued {
    /// The whole continued surface: over the source's own box the source, within
    /// [`Continued::source`] of it (bit for bit where that is 0), and the continuation past the
    /// sides.
    pub surface: Surface,
    /// The pieces of [`Continued::surface`] outside the source's box: a strip past each side
    /// continued and a corner where two meet, each its own surface over its own box.
    pub pieces: Vec<Surface>,
    /// How far each side of the source's box was continued, in [`BoxSide::ALL`]'s order
    /// (`None`: not continued).
    pub reach: [Option<f64>; 4],
    /// How far the result over the source's box is from the source
    /// ([`crate::surface::extend::ExtendedSides::source`]): 0 where the source's net is kept bit
    /// for bit; a rational net whose end weights differ in ratio may move by a proved bound, at
    /// most a quarter of the tolerance ([`continued_across`] refuses past it).
    pub source: f64,
}
