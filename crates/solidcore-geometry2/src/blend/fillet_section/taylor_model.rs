// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::taylor_model` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry1::blend::fillet_section::taylor_model::*;

use core::ops::{Add, Div, Mul, Sub};

use super::interval::Ivl;
use super::series::GnScalar;
use super::tay::{Ring, TayScalar};

impl<const N: usize> TayScalar for TmN<N> {
    fn sqrt_s(self) -> Self {
        self.sqrt_tm()
    }
    /// The range's arc cosine, a constant (the certificate's rows take none).
    fn acos_s(self) -> Self {
        Self::constant(self.range().acos_s())
    }
    /// The range's sine and cosine, constants (the certificate's rows take none).
    fn sin_cos_s(self) -> (Self, Self) {
        let (s, c) = self.range().sin_cos_s();
        (Self::constant(s), Self::constant(c))
    }
}
