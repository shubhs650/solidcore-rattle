// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::round_room` has in this crate, besides all that the crates below have under this name.


use std::collections::BTreeSet;
use solidcore_failure::ErrorKind;

use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, SolidError, SM_ERR};
use crate::math::Point3;
use crate::topology::{edge, face, EdgeId, FaceId, VertexId};
use crate::Result;

/// Why a round was refused, and what was found.
#[derive(Debug, Clone, PartialEq)]
pub enum RoundRefusal {
    /// The rounds left a face whose boundary crosses itself (rounds overlapping where a wall
    /// is thinner than both): the points where it does, and the largest size that leaves no
    /// crossing where it was found.
    RoundsCross {
        /// Points where a face's boundary crosses itself.
        at: Vec<Point3>,
        /// The largest size that leaves no crossing, when found.
        fit: Option<f64>,
    },
    /// An end of a straight edge between planes where a side of a face leans away from the
    /// edge, or is not straight: a variable round's band has no room there that is known.
    TaperEndUnsupported {
        /// The edge's vertex at that end.
        vertex: VertexId,
        /// How far the side's far end lies past the plane square to the edge at the vertex,
        /// along the edge's outward direction, when the side is straight.
        lean: Option<f64>,
    },
    /// The faces of a straight edge between planes close to a point at both its ends: a
    /// band of any radius takes the whole of a face there.
    FacesCloseAtBothEnds {
        /// The edge.
        edge: EdgeId,
    },
    /// A variable round's radius is larger than the room its band has at a station of the
    /// edge.
    RoomRunsOut {
        /// The edge.
        edge: EdgeId,
        /// The station: the fraction of the way from the edge's start vertex to its end.
        at: f64,
        /// A radius whose band is proved to fit there (the room's certified lower bound).
        largest: f64,
    },
    /// A variable round's radius law, continued past the end of its curve to a station of
    /// the edge's run-on, gives a radius or slope there that is not finite (#2706): a law
    /// is continued as the polynomial of its end span, which can overflow.
    LawRadiusUnusable {
        /// The station: the fraction of the way along the edge's interval from its start,
        /// below 0 before it and above 1 past it.
        at: f64,
        /// The radius the continued law gives there.
        radius: f64,
    },
}

impl RoundRefusal {
    /// The stable [`ErrorKind`] of this refusal.
    #[must_use]
    pub const fn kind(&self) -> ErrorKind {
        match *self {
            Self::FacesCloseAtBothEnds { .. } => ErrorKind::FaceConsumed,
            Self::LawRadiusUnusable { .. } => ErrorKind::InvalidInput,
            Self::RoomRunsOut { .. } | Self::RoundsCross { .. } => ErrorKind::FilletTooLarge,
            Self::TaperEndUnsupported { .. } => ErrorKind::Unsupported,
        }
    }
}
