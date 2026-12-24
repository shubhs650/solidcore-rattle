// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::round_room` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::blend::round_room::*;

use std::collections::BTreeSet;

use crate::curve::curve::p8::CurveIntersectOptions;
use solidcore_failure::ErrorKind;

use crate::error::blend::BlendFailure;
use crate::error::{EntityRef, SolidError, SM_ERR};
use crate::geom::extent1d::Extent1d;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::math::Point3;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::topology::{edge, face, EdgeId, FaceId, VertexId};
use crate::{Brep, Kernel, Result};

/// [`SolidError::RoundRefused`] of `refusal`, by `operation`.
#[must_use]
pub fn refused(operation: &'static str, refusal: RoundRefusal) -> SolidError {
    SolidError::RoundRefused {
        operation,
        code: SM_ERR,
        refusal,
    }
}
