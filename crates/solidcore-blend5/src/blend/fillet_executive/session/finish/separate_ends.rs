// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::finish::separate_ends` has in this crate, besides all that the crates below have under this name.

#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::FilletBody;
use super::FilletObject;
use super::NetScope;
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

pub const OP: &str = "blend::fillet_executive::session::separate_ends";

pub struct Selection {
    pub kind: SectionKind,
    pub edges: Vec<EdgeId>,
    pub sizes: Vec<f64>,
}

/// A group's fit is measured on only part of the selection, possibly after the
/// other group changed its supports. The joint plan alone can name a size for
/// the original selection. Rollback can also remove the group's reported edge.
pub fn without_group_fit(error: SolidError) -> SolidError {
    let SolidError::FilletRefused {
        operation,
        code,
        reason,
        ..
    } = error
    else {
        return error;
    };
    let failure = reason.map_or(BlendFailure::CornerRefused, BlendFailure::NoRoom);
    Failure::new(operation, failure)
        .with_status(code)
        .into_error()
}
