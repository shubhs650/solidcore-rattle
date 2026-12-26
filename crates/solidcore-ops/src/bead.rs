// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `bead` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::bead::*;
pub use ::solidcore_ops6::bead::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::blend::foot_blend::{foot_end, FootBlend};
/// How two beads round an outside corner meet ([`beads_with`]): the kernel's.
pub use solidcore::blend::weld_bead::OutsideCorner;
/// How each outside corner meets, single corners picked ([`weld_body_within`]): the kernel's.
pub use solidcore::blend::weld_bead::OutsideCorners;
use solidcore::blend::weld_bead::{
    angle_at_share, bead_body_with, bead_body_within, bead_stretches, beads_among_within,
    built_middle_angle, joint_stretches, joints_found_between, longest_middle,
    span_lengths as span_lengths_on, BeadEnd, BeadJoint, BeadNotice,
};
/// Where a bead builds along its edge and how it stops ([`run_stretches`]): the kernel's.
pub use solidcore::blend::weld_bead::{BeadStop, BeadStretch, StopCause};
use solidcore::curve::curve::Curve;
use solidcore::curve::line::Line;
use solidcore::error::{FitMeasure, TargetEdge};
use solidcore::surface::procedural_blend::bead::{
    half_fit_at_throats, legs_for_throat, planar_half_bound, throat_of, BeadDefinition,
    BeadFaceExt, BeadSpan,
};
use solidcore::surface::procedural_blend::chamfer::{ChamferDefinition, ChamferSize};
use solidcore::topology::face::p2 as face_p2;
use solidcore::topology::FaceId;
use solidcore::{Brep, Kernel, Point3, SolidError};
/// A bead's face: one arc at a sagitta, or two halves meeting at the chord's middle, each at
/// its own sagitta ([`weld_body`], [`weld_among`], [`legs_and_throat`]): the kernel's.
pub use solidcore_weld_values::BeadFace;
/// A bead's plain values (`solidcore-weld-values`), named here as before.
pub use solidcore_weld_values::{
    AngleRange, Between, CutShort, End, HoleUnder, JointRead, Meet, MeetRead, Placed, PlacedStop,
    Run, Size,
};

use crate::blend::{sized_on, MAX_SIZE};
use crate::body::{finish_under, Body, Contract, Expect};
use crate::session::{measure_body, run_on, with_body};
use crate::{Error, FitKind, Order, Result};

/// Joints meeting end to end as one path and the points along it (#24180 W10): cad-geom's
/// maths, as plain numbers.
pub use cad_geom::chain::{chain, chain_place, chain_point, chain_stretches, Chain};

#[cfg(test)]
pub mod tests {

    use super::*;
    use solidcore::blend::fillet_executive::NoRoomReason;
    use solidcore::error::blend::BlendFailure;
    use solidcore::error::{Bound, Failure, Fit};
    use solidcore::primitive::api_primitives::create_box;
    use solidcore::Point3;

    /// A fit of 0 (the kernel's "no size builds") is no room, not a size to retry with: a
    /// face narrower than its own tolerance is not a part a test can build, so the refusal is
    /// made as the kernel makes it.
    #[test]
    fn a_fit_of_zero_is_no_room() {
        let mut k = Kernel::default();
        let b = create_box(&mut k, Point3::new(0.0, 0.0, 0.0), 1.0, 1.0, 1.0).unwrap();
        for (reason, measure) in [
            (NoRoomReason::LegPastFace, FitMeasure::Leg),
            (NoRoomReason::BeadCutsFace, FitMeasure::Sagitta),
        ] {
            for size in [0.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                let e = Failure::new("test", BlendFailure::NoRoom(reason))
                    .with_fit(Fit::closed(size, measure, Bound::AtMost, None))
                    .into_error();
                assert!(
                    matches!(refused(&k, &b, e), Ok(Error::NoRoom)),
                    "{measure:?} {size}"
                );
            }
        }
    }
}
