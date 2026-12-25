// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `offset::construction::sheets::revolution` has in this crate, besides all that the crates below have under this name.


pub mod joint;

pub use joint::MAX_ORDER;

use super::invalid;
use super::positive;
use super::Binomials;
use super::OP;
use crate::error::{Result, SolidError};
use crate::math::{Vec3, EFF_ZERO};
use crate::nurbs::knots::Side;
use crate::nurbs::math::{CPoint, MAX_DERIVATIVE};
use crate::nurbs::srf_basic::{Direction, Surface as Nurb};
use crate::nurbs::srf_tool::p1::insert_knots;
use crate::nurbs::srf_tool::p2::elevate_degree;
