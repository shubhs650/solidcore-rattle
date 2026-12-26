// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::finish::separate_ends` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_blend5::blend::fillet_executive::session::finish::separate_ends::*;
pub use ::solidcore_blend7::blend::fillet_executive::session::finish::separate_ends::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::{FilletBody, FilletObject, FilletSession, NetScope};
use crate::blend::blend_corner::separate_ends::{plan, SectionKind, SeparateEndPlan};
use crate::blend::blend_corner::TurnChoice;
use crate::blend::fillet_executive::p3::{FitKind, FitSize, NoRoomReason};
use crate::blend::fillet_geom::p1::FilletErrorType;
use crate::blend::fillet_solver::p1::{FilletSurfaceGenerator, FilletSurfaceGeneratorType};
use crate::error::blend::BlendFailure;
use crate::error::topology::TopologyFailure;
use crate::error::{EntityRef, Failure, Result, SolidError};
use crate::kernel::Kernel;
use crate::topology::brep::p5::{stitch_and_orient, StitchAndOrientOptions};
use crate::topology::{edgeuse::p1 as eu1, Brep, EdgeId};

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn a_group_refusal_does_not_report_a_fit_on_a_reverted_edge() {
        let edge = EdgeId::from_index(42);
        let operation = "separate_ends::test_group";
        let code = crate::error::SM_ERR;
        let error = without_group_fit(SolidError::FilletRefused {
            operation,
            code,
            entity: Some(EntityRef::Edge(edge)),
            reason: Some(NoRoomReason::RailLeavesFace),
            fit: FitSize {
                size: 3.0,
                edge: Some(edge),
                kind: FitKind::Radius,
            },
        });
        assert!(matches!(
            error.blend_failure(),
            Some(BlendFailure::NoRoom(NoRoomReason::RailLeavesFace))
        ));
        assert_eq!(error.operation(), operation);
        assert_eq!(error.sm_status(), Some(code));
        assert_eq!(error.entity(), None);
        assert!(!matches!(error, SolidError::FilletRefused { .. }));
    }
}
