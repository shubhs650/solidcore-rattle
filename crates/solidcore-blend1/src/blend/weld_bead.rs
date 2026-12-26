// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::weld_bead` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use crate::blend::blend_refusal::setback_below_resolution;
use crate::blend::fillet_exact::ClassInputs;
use crate::blend::fillet_executive::p1::is_radius_supported;
use crate::blend::fillet_executive::NoRoomReason;
pub(crate) use crate::blend::foot_blend::bead_end::BeadEnd;
use crate::blend::foot_blend::bead_end::{bead_pair, dropped, face_holds, read_edge_use, OP};
use crate::blend::foot_blend::bead_end::{continuing_faces, held_on_any, reach_box, with_holes};
use crate::boolean::api_brep::boolean_difference;
use crate::curve::curve::p2::CurveKind;
use crate::curve::curve::Curve;
use crate::error::blend::{BlendFailure, WeldGap};
use crate::error::{
    Bound, ErrorKind, Failure, Fit, FitMeasure, Result, Site, SolidError, TargetEdge, TargetFace,
    TargetVertex,
};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::vector2d::Point2;
use crate::geom::vector3d::{Point3, Vec3};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::Vec2;
use crate::math::EFF_ZERO_RAD;
use crate::nurbs::b_spline_curve::{BSplineCurve, NurbCircleParam};
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::knots::Side;
use crate::primitive::api_curves::create_line_segment;
use crate::surface::plane::Plane;
pub(crate) use crate::surface::procedural_blend::bead::BeadSpan;
use crate::surface::procedural_blend::bead::{BeadArc, BeadDefinition, BeadFace, BeadFaceExt};
use crate::surface::procedural_blend::chamfer::{ChamferDefinition, ChamferSize};
use crate::surface::procedural_blend::exact::ExactRound;
use crate::surface::surface::p2::SurfaceKind;
use crate::surface::surface::Surface;
use crate::sweep::api_brep::create_linear_sweep;
use crate::sweep::blended_revolve::blended_revolve;
use crate::topology::edge;
use crate::topology::{Brep, EdgeId, FaceId, LoopId, VertexId};

/// Why a bead stops short, where, and a stretch it runs on (#24180 W20): `solidcore-weld-values`'
/// plain values, so an application's kernel interface names them without naming solidcore.
pub use solidcore_weld_values::{BeadStop, BeadStretch, StopCause};
