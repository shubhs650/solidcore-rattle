// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::foot_blend` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::blend::foot_blend::*;
pub(crate) use ::solidcore_geometry4::blend::foot_blend::*;
pub(crate) use ::solidcore_geometry6::blend::foot_blend::*;
pub(crate) use ::solidcore_brep2::blend::foot_blend::*;

pub mod bead_end;
pub use bead_end::bead_pair;
pub use bead_end::face_holds;
pub use bead_end::face_holds_except;
pub use bead_end::face_holds_over_holes;
pub use bead_end::hole_loops;
pub use bead_end::read_edge_use;
pub(crate) use bead_end::BeadEnd;
use bead_end::continuing_faces;
use bead_end::held_on_any;
use bead_end::reach_box;
use bead_end::with_holes;
use bead_end::FacesWithHoles;

use crate::blend::fillet_executive::supported::is_radius_supported;
use crate::blend::fillet_section::interval::Ivl;
use crate::curve::curve::Curve;
use crate::error::blend::BlendFailure;
use crate::error::{Bound, Failure, Fit, FitMeasure, Result, Site, SolidError, TargetEdge};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::EFF_ZERO_RAD;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::b_spline_surface::BSplineSurface;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::surface::procedural_blend::bead::{
    half_bound, half_sagitta_bound, overhang_bound, planar_half_bound, sagitta_bound, BeadFace,
    BeadFaceExt, HALF_WEIGHT_ROUNDING, MIN_HALF_WEIGHT,
};
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;
use crate::sweep::section_blend::Motion;
use crate::topology::edge;
use crate::topology::edgeuse::p1 as eu1;
use crate::topology::{Brep, EdgeId, FaceId, LoopId};
