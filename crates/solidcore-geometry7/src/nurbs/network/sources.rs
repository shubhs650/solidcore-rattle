// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::network::sources` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry5::nurbs::network::sources::*;

use crate::curve::curve::{Curve as KCurve, CurveKind};
use crate::error::{Result, SolidError};
use crate::eval::{Curve as CurveRecord, CurveEval, EvalError, Surface as SurfaceRecord};
use crate::geom::extent1d::Extent1d;
use crate::geom::vector2d::Point2;
use crate::kernel::Kernel;
use crate::math::Vec3;
use crate::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use crate::nurbs::crv_basic::Curve;
use crate::nurbs::crv_fit::p1::{interp_given_params, interp_knot_vector};
use crate::nurbs::knots::{KnotVector, Side};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::Surface;

use super::{dist_to_segment, finite, unit, CrossFace, FaceFrame, NetCurve};

/// The curve of a piece: the kernel's, or a traced intersection curve by its definition.
pub enum PieceCurve {
    /// The kernel's curve, on the kernel's parameter.
    Kernel(Box<KCurve>),
    /// A traced intersection curve (which the kernel cannot make from its numbers), on its
    /// record's parameter: the point of both surfaces in the plane through its leader's point
    /// normal to the leader there ([`CurveEval`]).
    Traced(CurveEval),
}

pub struct Side3 {
    pub pts: Vec<Vec3>,
    pub surface: Surface,
    pub along: bool,
    pub hint: Option<Point2>,
}
