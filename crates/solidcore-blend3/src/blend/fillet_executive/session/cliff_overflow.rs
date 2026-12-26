// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive::session::cliff_overflow` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend2::blend::fillet_executive::session::cliff_overflow::*;
#[allow(unused_imports)]
use ::solidcore_kernel::methods::*;


use super::invalid;
use super::FilletExecutive;
use super::FilletObject;
use super::SolverObject;
use crate::blend::fillet_cliff_overflow::Refusal;
use crate::blend::fillet_executive::p3::FaceFit;
use crate::blend::fillet_executive::p3::NoRoomReason;
use crate::blend::fillet_geom::p1::{FilletErrorType, FilletGeomId, FilletSurfaceStorage};
use crate::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use crate::error::blend::{BlendFailure, OverflowInput};
use crate::error::{EntityRef, Failure, Result, SolidError, SM_ERR_NULL_POINTER};
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Vec3, EFF_ZERO, EFF_ZERO_SQRT, PI};
use crate::surface::surface::p4::NoObject;
use crate::surface::surface::p5::DropPointOptions;
use crate::topology::{edge, edgeuse::p1 as eu1, FaceId};

impl FilletExecutive<FilletObject> {
    /// Preserve the cause and fit metadata of the sheet boundary construction.
    pub fn note_trim_refusal(&mut self, refusal: Refusal) {
        self.error.code = refusal.code as i32;
        self.error.comment = refusal.comment.into();
        self.error.no_room = refusal.reason;
        self.error.no_room_without_site = true;
        // (not upstream) a refusal noted here is not an earlier classification's
        self.error.corner_cause = None;
    }
}
