// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_exact` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::fillet_exact::class::{
    across, circle_offset_meridian, classify_faces, coaxial, curve_crosses_quadric, curves_cross,
    inscribed_radius, lines_meet, meet, meridians_cross, pair_plane_form, point_and_normal, OP,
};
pub(crate) use crate::blend::fillet_exact::class::{
    arc_section_implicit, chord_implicit, circle_chord_feet, circle_chord_implicit, class_surface,
    classify_ball_on_collapsed_offset, classify_blend_spine, classify_supports, BlendQuadric,
    BlendSpine, ClassInputs, ExactBlend, QuadricKind,
};
use crate::blend::fillet_geom::p1::FilletGeomId;
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::error::blend::{BlendFailure, BlendInput};
use crate::error::{Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::geom::vector2d::Point2;
use crate::intersect::surface_intersector::p1::{SrfIndex, TsectPnt};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, Vec3, BIG_DOUBLE, EFF_ZERO, EFF_ZERO_SQRT};
use crate::nurbs::knots::Side;
use crate::surface::procedural_blend::exact::{ExactClass, ExactRound};
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::edgeuse::p1 as eu;
use crate::topology::{Brep, EdgeId, FaceId};

pub use solidcore_kernel::blend::fillet_exact::class;
pub mod past_end;
pub use solidcore_kernel::blend::fillet_exact::rational;
