// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::extend::*;
pub(crate) use ::solidcore_geometry3::surface::extend::*;
pub(crate) use ::solidcore_geometry4::surface::extend::*;
pub(crate) use ::solidcore_geometry5::surface::extend::*;
pub(crate) use ::solidcore_geometry6::surface::extend::*;
pub(crate) use ::solidcore_geometry7::surface::extend::*;
use crate::methods::*;

use crate::math::det;
use std::cell::Cell;

use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError, SM_ERR};
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::scaled_zero2;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::Vec3;
use crate::kernel::Kernel;
use crate::math::EFF_ZERO_PARAM;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::bezier::product_matrix;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::knots::MAX_DEGREE;
use crate::nurbs::math::gamma;
use crate::nurbs::math::{CPoint, RealMatrix, NOW};
use crate::nurbs::srf_basic::{Direction, Surface as Net};
use crate::nurbs::srf_tool::p1::insert_knot;
use crate::surface::implicit::AnalyticSupport;
use crate::surface::offset_surface::{OffsetSurface, SS_UNKNOWN};
use crate::surface::side::{Across, BoxSide};
use crate::surface::surface::{Surface, SurfaceKind};

/// Methods of [`Surface`] that need more than its own crate has.
pub trait SurfaceInGeometry8Part3: Sized {
    fn is_whole_box(&self, k: &Kernel, dom: &Extent2d) -> Result<bool>;
}

impl SurfaceInGeometry8Part3 for Surface {
    /// Whether `dom` is exactly the box of the surface's NURBS form, as
    /// [`Surface::extended_by_distance`] needs a spline's face box to be: every bound equal.
    ///
    /// # Errors
    ///
    /// Those of the natural box query.
    fn is_whole_box(&self, k: &Kernel, dom: &Extent2d) -> Result<bool> {
        let n = self.natural_uv_domain_with_nurb(k)?;
        Ok(n.min().x == dom.min().x
            && n.min().y == dom.min().y
            && n.max().x == dom.max().x
            && n.max().y == dom.max().y)
    }
}

pub(crate) mod analytic {
    pub(crate) use ::solidcore_geometry5::surface::extend::analytic::*;
    pub(crate) use ::solidcore_geometry7::surface::extend::analytic::*;
}
pub(crate) mod blend {
    pub(crate) use ::solidcore_geometry5::surface::extend::blend::*;
    pub(crate) use ::solidcore_geometry7::surface::extend::blend::*;
}
pub(crate) mod measure {
    pub(crate) use ::solidcore_geometry3::surface::extend::measure::*;
    pub(crate) use ::solidcore_geometry4::surface::extend::measure::*;
}
pub(crate) mod sides {
    pub(crate) use ::solidcore_geometry5::surface::extend::sides::*;
    pub(crate) use ::solidcore_geometry7::surface::extend::sides::*;
}
pub(crate) use sides::round_the_axis;
pub(crate) use sides::{AxisRun, ExtendedSides, SideExtension};
