// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::tay` has in this crate, besides all that the crates below have under this name.


use crate::math::det;
use core::ops::{Add, Div, Mul, Sub};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock, PoisonError};

use super::interval::Ivl;
use super::series::{GnScalar, VSer};

/// The ring `Z` of the fork's templates: `double`, `sm_Ivl` and series over either.
pub trait Ring:
    Copy + Add<Output = Self> + Sub<Output = Self> + Mul<Output = Self> + Div<Output = Self>
{
    /// `Z(double)`.
    fn lift(d: f64) -> Self;
}

impl Ring for f64 {
    fn lift(d: f64) -> Self {
        d
    }
}

impl Ring for Ivl {
    fn lift(d: f64) -> Self {
        Ivl::from(d)
    }
}
