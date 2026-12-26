// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs::srf_adv` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::nurbs::srf_adv::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub mod p5;
pub mod p6;

use crate::error::{nurbs::NurbsFailure, Result, SolidError};
