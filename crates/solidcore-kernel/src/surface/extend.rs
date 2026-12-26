// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::extend` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::surface::extend::*;
pub use ::solidcore_geometry3::surface::extend::*;
pub use ::solidcore_geometry4::surface::extend::*;
pub use ::solidcore_geometry5::surface::extend::*;
pub use ::solidcore_geometry6::surface::extend::*;
pub use ::solidcore_geometry7::surface::extend::*;
pub use ::solidcore_geometry8::surface::extend::*;
pub use ::solidcore_geometry9::surface::extend::*;
pub use ::solidcore_geometry10::surface::extend::*;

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

pub mod analytic;
pub mod ball;
pub mod blend {
    pub use ::solidcore_geometry5::surface::extend::blend::*;
    pub use ::solidcore_geometry7::surface::extend::blend::*;
    pub use ::solidcore_geometry10::surface::extend::blend::*;
}
pub mod measure {
    pub use ::solidcore_geometry3::surface::extend::measure::*;
    pub use ::solidcore_geometry4::surface::extend::measure::*;
}
pub mod sides {
    pub use ::solidcore_geometry5::surface::extend::sides::*;
    pub use ::solidcore_geometry7::surface::extend::sides::*;
    pub use ::solidcore_geometry10::surface::extend::sides::*;
}
pub mod uniform;
pub use sides::round_the_axis;
pub use sides::{AxisRun, ExtendedSides, SideExtension};

#[cfg(any(test, feature = "test-support"))]
#[allow(
    clippy::all,
    clippy::pedantic,
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    dead_code,
    missing_docs,
    reason = "test support: test code, built outside `cfg(test)` only for the unit tests of the layer crates above"
)]
pub mod test_support;
#[cfg(test)]
pub mod tests;
