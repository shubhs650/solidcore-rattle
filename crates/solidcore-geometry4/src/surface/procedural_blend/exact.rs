// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `surface::procedural_blend::exact` has in this crate, besides all that the crates below have under this name.


use crate::blend::fillet_exact::class::arc_section_implicit;
use crate::blend::fillet_exact::class::circle_chord_implicit;
use crate::blend::fillet_exact::class::class_surface;
use crate::blend::fillet_exact::class::BlendSpine;
use crate::blend::fillet_exact::class::ClassInputs;
use crate::blend::fillet_exact::class::QuadricKind;
use crate::error::{Result, SolidError};
use crate::geom::axis2_placement::Axis2Placement;
use crate::geom::tol::are_same;
use crate::geom::vector3d::{Point3, Vec3};
use crate::math::det;
use crate::math::EFF_ZERO;
use crate::nurbs::b_spline_curve::BSplineCurve;
use crate::nurbs::knots::Side;
use crate::surface::implicit::lies_on;
use crate::surface::implicit::ClassSurface;
use crate::surface::implicit::ExactNetCheck;
use crate::surface::implicit::Implicit;
use crate::surface::implicit::LeaderMap;
use crate::surface::procedural_blend::bead::BeadDefinition;
use crate::surface::procedural_blend::chamfer::ChamferDefinition;

pub const OP_TRANSFORM: &str = "surface::procedural_blend::exact::ExactRound::transform";
pub const OP_CIRCLE: &str = "surface::procedural_blend::exact::ExactRound::supports_distance";
pub const OP_CIRCLE_CHORD: &str = "surface::procedural_blend::exact::ExactRound::circle_chord_distance";

/// The exact class of a round whose net is its definition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExactClass {
    /// A straight spine: the cylinder of the ball's radius about it.
    Line,
    /// A circle about the supports' common axis: the ball's section turned about it.
    Circle,
    /// One point: a piece of the ball.
    Point,
    /// A chamfer (order 0): between planes (#2486) the chord between the feet of the line
    /// its offsets meet in, the plane through them; round a circle (#17875) the chord
    /// between the feet of the circle its offsets meet in, turned about the faces' axis.
    Chord,
    /// A plane section of a cylinder or cone: the canal surface on the conic.
    Conic,
    /// One of two plane conics of two cylinders or cones: the canal surface on it.
    ConicPair,
    /// A quartic with a node where the offsets touch: the canal surface on it.
    NodalQuartic,
}

impl ExactClass {
    /// The class of a classified spine, if it is one kept as a definition.
    #[must_use]
    pub const fn of_spine(spine: BlendSpine) -> Option<Self> {
        match spine {
            BlendSpine::Line => Some(Self::Line),
            BlendSpine::Circle => Some(Self::Circle),
            BlendSpine::Point => Some(Self::Point),
            BlendSpine::Conic => Some(Self::Conic),
            BlendSpine::ConicPair => Some(Self::ConicPair),
            BlendSpine::NodalQuartic => Some(Self::NodalQuartic),
            BlendSpine::Traced => None,
        }
    }

    /// Its name, for a refusal.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Line => "line",
            Self::Circle => "circle",
            Self::Point => "point",
            Self::Chord => "chord",
            Self::Conic => "conic",
            Self::ConicPair => "conic pair",
            Self::NodalQuartic => "nodal quartic",
        }
    }
}
