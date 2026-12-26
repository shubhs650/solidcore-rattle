// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry1::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry2::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry4::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry5::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry6::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry7::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry8::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry9::surface::procedural_blend::*;
pub(crate) use ::solidcore_geometry10::surface::procedural_blend::*;
pub(crate) use ::solidcore_brep1::surface::procedural_blend::*;
pub(crate) use ::solidcore_brep4::surface::procedural_blend::*;
pub(crate) use ::solidcore_brep6::surface::procedural_blend::*;

pub(crate) mod bead {
    pub(crate) use ::solidcore_base::surface::procedural_blend::bead::*;
    pub(crate) use ::solidcore_geometry2::surface::procedural_blend::bead::*;
}
pub(crate) mod convert {
    pub(crate) use ::solidcore_geometry5::surface::procedural_blend::convert::*;
    pub(crate) use ::solidcore_geometry7::surface::procedural_blend::convert::*;
    pub(crate) use ::solidcore_geometry10::surface::procedural_blend::convert::*;
    pub(crate) use ::solidcore_brep6::surface::procedural_blend::convert::*;
}
pub(crate) mod corner {
    pub(crate) use ::solidcore_geometry4::surface::procedural_blend::corner::*;
    pub(crate) use ::solidcore_geometry6::surface::procedural_blend::corner::*;
    pub(crate) use ::solidcore_geometry8::surface::procedural_blend::corner::*;
    pub(crate) use ::solidcore_geometry9::surface::procedural_blend::corner::*;
    pub(crate) use ::solidcore_geometry10::surface::procedural_blend::corner::*;
    pub(crate) use ::solidcore_brep1::surface::procedural_blend::corner::*;
}
pub(crate) mod exact {
    pub(crate) use ::solidcore_geometry4::surface::procedural_blend::exact::*;
    pub(crate) use ::solidcore_geometry6::surface::procedural_blend::exact::*;
    pub(crate) use ::solidcore_geometry8::surface::procedural_blend::exact::*;
    pub(crate) use ::solidcore_geometry9::surface::procedural_blend::exact::*;
}
pub mod offset;

use crate::math::det;
use std::cell::Cell;
use std::sync::Arc;

use crate::blend::fillet_section::section::GnSectionFsg;
use crate::blend::fillet_section::shared_profile::SharedProfile;
use crate::curve::curve::{Curve, CurveKind};
use crate::error::surface::SurfaceFailure;
use crate::error::{Failure, Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent2d::Extent2d;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::{Point2, EFF_ZERO};
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::p2::EditNotify;
use crate::nurbs::b_spline_surface::{
    BSplineSurface, BoundingBoxRequest, BoundingBoxes, SurfParamType,
};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::database_io::{DatabaseReader, FileType, InputStream};
use chamfer::{ChamferDefinition, ChamferSize};
use record::{ChamferKindRecord, ChamferRecord, ChamferSizeRecord};
