//! The functions of the `libm` crate that `cad_geom::det` calls, taken from version 0.2.16.
//!
//! Only the f64 functions that solidcore needs are here, over the same algorithms, constants and
//! order of operations, so each result has the same bits as the crate's. See README.md for what
//! was changed.
#![allow(
    clippy::all,
    non_snake_case,
    unused_assignments,
    clippy::excessive_precision,
    clippy::approx_constant
)]

mod acos;
mod acosh;
mod asin;
mod asinh;
mod atan;
mod atan2;
mod atanh;
mod cbrt;
mod cos;
mod cosh;
mod exp;
mod exp2;
mod expm1;
mod expo2;
mod hypot;
mod k_cos;
mod k_expo2;
mod k_sin;
mod k_tan;
mod log;
mod log10;
mod log1p;
mod log2;
mod pow;
mod rem_pio2;
mod rem_pio2_large;
mod sin;
mod sincos;
mod sinh;
mod tan;
mod tanh;

pub use acos::acos;
pub use acosh::acosh;
pub use asin::asin;
pub use asinh::asinh;
pub use atan::atan;
pub use atan2::atan2;
pub use atanh::atanh;
pub use cbrt::cbrt;
pub use cos::cos;
pub use cosh::cosh;
pub use exp::exp;
pub use exp2::exp2;
pub use expm1::expm1;
use expo2::expo2;
pub use hypot::hypot;
use k_cos::k_cos;
use k_expo2::k_expo2;
use k_sin::k_sin;
use k_tan::k_tan;
pub use log::log;
pub use log10::log10;
pub use log1p::log1p;
pub use log2::log2;
pub use pow::pow;
use rem_pio2::rem_pio2;
use rem_pio2_large::rem_pio2_large;
pub use sin::sin;
pub use sincos::sincos;
pub use sinh::sinh;
pub use tan::tan;
pub use tanh::tanh;

/// `x * y + z`, rounded once. The hardware's instruction gives the same bits as the crate's code.
#[inline]
pub fn fma(x: f64, y: f64, z: f64) -> f64 {
    x.mul_add(y, z)
}

#[inline]
fn sqrt(x: f64) -> f64 {
    x.sqrt()
}

#[inline]
fn fabs(x: f64) -> f64 {
    x.abs()
}

/// `x * 2^n`, by at most three multiplications by a power of two, so it rounds once.
fn scalbn(mut x: f64, mut n: i32) -> f64 {
    const EXP_MAX: i32 = 1023;
    const EXP_MIN: i32 = -1022;
    // 2^1023 and 2^(-1022 + 53)
    let f_exp_max = f64::from_bits(0x7fe0000000000000);
    let mul = f64::from_bits(0x0360000000000000);

    if n > EXP_MAX {
        x *= f_exp_max;
        n -= EXP_MAX;
        if n > EXP_MAX {
            x *= f_exp_max;
            n -= EXP_MAX;
            if n > EXP_MAX {
                n = EXP_MAX;
            }
        }
    } else if n < EXP_MIN {
        // `x * mul` is never subnormal, which avoids rounding twice.
        let add = -EXP_MIN - 53;
        x *= mul;
        n += add;
        if n < EXP_MIN {
            x *= mul;
            n += add;
            if n < EXP_MIN {
                n = EXP_MIN;
            }
        }
    }

    x * f64::from_bits(((1023 + n) as u64) << 52)
}

#[inline]
fn get_high_word(x: f64) -> u32 {
    (x.to_bits() >> 32) as u32
}

#[inline]
fn get_low_word(x: f64) -> u32 {
    x.to_bits() as u32
}

#[inline]
fn with_set_high_word(f: f64, hi: u32) -> f64 {
    let mut tmp = f.to_bits();
    tmp &= 0x00000000_ffffffff;
    tmp |= (hi as u64) << 32;
    f64::from_bits(tmp)
}

#[inline]
fn with_set_low_word(f: f64, lo: u32) -> f64 {
    let mut tmp = f.to_bits();
    tmp &= 0xffffffff_00000000;
    tmp |= lo as u64;
    f64::from_bits(tmp)
}

#[inline]
fn combine_words(hi: u32, lo: u32) -> f64 {
    f64::from_bits(((hi as u64) << 32) | lo as u64)
}
