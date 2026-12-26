// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `datum` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::error::ErrorKind;
use solidcore::geom::datum as kd;
use solidcore_record::brep::{Brep, Curve, Surface};
use crate::label::edge_curve_interval;
use crate::{Error, Result};

pub use cad_refusals::DatumRefusal;

/// What solidcore-ops adds to the neutral [`DatumRefusal`]: the refusal of a kernel datum failure,
/// and its stable kind.
pub trait DatumRefusalExt: Sized {
    /// The refusal of a kernel datum failure, with no record index (the record call that reads
    /// one fills it: [`at_edge`], [`at_face`]).
    fn of_kernel(failure: &kd::DatumFailure) -> Self;
    /// The stable kind of the refusal, as the kernel's failure of the same reason states it:
    /// [`ErrorKind::OutsideDomain`] for [`DatumRefusal::PastEnd`]; [`ErrorKind::InvalidInput`]
    /// for a curve or face that is not of the kind asked, for [`DatumRefusal::NoVertex`] and for
    /// [`DatumRefusal::ChainNotConnected`];
    /// [`ErrorKind::Degenerate`] for the rest.
    fn kind(&self) -> ErrorKind;
}

impl DatumRefusalExt for DatumRefusal {
    fn of_kernel(failure: &kd::DatumFailure) -> Self {
        match *failure {
            kd::DatumFailure::ParallelPlanes => Self::ParallelPlanes,
            kd::DatumFailure::ParallelLines => Self::ParallelLines,
            kd::DatumFailure::LineParallelToPlane => Self::LineParallelToPlane,
            kd::DatumFailure::LineSquareToPlane => Self::LineSquareToPlane,
            kd::DatumFailure::CoincidentPoints => Self::CoincidentPoints,
            kd::DatumFailure::CollinearPoints => Self::CollinearPoints,
            kd::DatumFailure::PointOnAxis => Self::PointOnAxis,
            kd::DatumFailure::NotCoplanar => Self::NotCoplanar,
            kd::DatumFailure::NotStraight => Self::NotStraight { edge: None },
            kd::DatumFailure::NotCircular => Self::NotCircular { edge: None },
            kd::DatumFailure::NoAxis => Self::NoAxis { face: None },
            kd::DatumFailure::NoCentre => Self::NoCentre { face: None },
            kd::DatumFailure::NotAnalytic => Self::NotAnalytic { face: None },
            kd::DatumFailure::PastEnd { fraction } => Self::PastEnd { fraction },
            kd::DatumFailure::ReferenceAlongAxis => Self::ReferenceAlongAxis,
            kd::DatumFailure::BehindApex => Self::BehindApex,
            kd::DatumFailure::ArcLengthNotSolved => Self::ArcLengthNotSolved,
            kd::DatumFailure::LengthBelowFloor { asked, floor } => {
                Self::LengthBelowFloor { asked, floor }
            }
            kd::DatumFailure::NoDirection => Self::NoDirection,
            kd::DatumFailure::NoPoints => Self::NoVertex,
            kd::DatumFailure::ChainNotConnected { after } => Self::ChainNotConnected { after },
        }
    }

    // The explicit arm lists today's degenerate refusals; the wildcard gives the same kind to
    // one cad-refusals adds before it is given its own here.
    #[allow(clippy::match_same_arms)]
    fn kind(&self) -> ErrorKind {
        match self {
            Self::PastEnd { .. } => ErrorKind::OutsideDomain,
            Self::NotStraight { .. }
            | Self::NotCircular { .. }
            | Self::NoAxis { .. }
            | Self::NoCentre { .. }
            | Self::NotAnalytic { .. }
            | Self::NoVertex
            | Self::ChainNotConnected { .. } => ErrorKind::InvalidInput,
            Self::ParallelPlanes
            | Self::ParallelLines
            | Self::LineParallelToPlane
            | Self::LineSquareToPlane
            | Self::CoincidentPoints
            | Self::CollinearPoints
            | Self::PointOnAxis
            | Self::NotCoplanar
            | Self::ReferenceAlongAxis
            | Self::BehindApex
            | Self::ArcLengthNotSolved
            | Self::LengthBelowFloor { .. }
            | Self::NoDirection => ErrorKind::Degenerate,
            // The refusal is non-exhaustive and now lives in cad-refusals; a variant added there
            // without a kind here is a degenerate input until it is given one.
            _ => ErrorKind::Degenerate,
        }
    }
}
