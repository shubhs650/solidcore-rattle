// SPDX-License-Identifier: Apache-2.0
//! The part of the crate `num-traits` 0.2.19 that spade uses, for `f32` and `f64`.
//!
//! The logarithm, `exp2`, `powf` and the like are those of `support/libm`, so they don't depend on the
//! compiler's own library.

use core::fmt::Debug;
use core::ops::{Add, Div, Mul, Neg, Rem, Sub};

pub trait Zero: Sized + Add<Self, Output = Self> {
    fn zero() -> Self;
}

pub trait One: Sized + Mul<Self, Output = Self> {
    fn one() -> Self;
}

pub fn zero<T: Zero>() -> T {
    T::zero()
}

pub fn one<T: One>() -> T {
    T::one()
}

pub trait Num:
    PartialEq + Zero + One + Sub<Self, Output = Self> + Div<Self, Output = Self> + Rem<Self, Output = Self>
{
}

pub trait Signed: Num + Neg<Output = Self> {
    fn abs(&self) -> Self;
    fn signum(&self) -> Self;
}

pub trait NumCast: Sized {
    fn from(n: f64) -> Option<Self>;
}

pub trait Float: Num + Copy + NumCast + PartialOrd + Neg<Output = Self> + Debug {
    fn infinity() -> Self;
    fn neg_infinity() -> Self;
    fn epsilon() -> Self;
    fn max_value() -> Self;
    fn min_value() -> Self;
    fn is_nan(self) -> bool;
    fn is_infinite(self) -> bool;
    fn is_finite(self) -> bool;
    fn abs(self) -> Self;
    fn signum(self) -> Self;
    fn max(self, other: Self) -> Self;
    fn min(self, other: Self) -> Self;
    fn floor(self) -> Self;
    fn ceil(self) -> Self;
    fn round(self) -> Self;
    fn sqrt(self) -> Self;
    fn powf(self, n: Self) -> Self;
    fn log2(self) -> Self;
    fn exp2(self) -> Self;
}

macro_rules! float_impls {
    ($($ty:ident)*) => {$(
        impl Zero for $ty {
            fn zero() -> $ty {
                0.0
            }
        }

        impl One for $ty {
            fn one() -> $ty {
                1.0
            }
        }

        impl Num for $ty {}

        impl Signed for $ty {
            fn abs(&self) -> $ty {
                <$ty>::abs(*self)
            }

            fn signum(&self) -> $ty {
                <$ty>::signum(*self)
            }
        }

        impl NumCast for $ty {
            fn from(n: f64) -> Option<$ty> {
                Some(n as $ty)
            }
        }

        impl Float for $ty {
            fn infinity() -> $ty {
                $ty::INFINITY
            }

            fn neg_infinity() -> $ty {
                $ty::NEG_INFINITY
            }

            fn epsilon() -> $ty {
                $ty::EPSILON
            }

            fn max_value() -> $ty {
                $ty::MAX
            }

            fn min_value() -> $ty {
                $ty::MIN
            }

            fn is_nan(self) -> bool {
                <$ty>::is_nan(self)
            }

            fn is_infinite(self) -> bool {
                <$ty>::is_infinite(self)
            }

            fn is_finite(self) -> bool {
                <$ty>::is_finite(self)
            }

            fn abs(self) -> $ty {
                <$ty>::abs(self)
            }

            fn signum(self) -> $ty {
                <$ty>::signum(self)
            }

            fn max(self, other: $ty) -> $ty {
                <$ty>::max(self, other)
            }

            fn min(self, other: $ty) -> $ty {
                <$ty>::min(self, other)
            }

            fn floor(self) -> $ty {
                <$ty>::floor(self)
            }

            fn ceil(self) -> $ty {
                <$ty>::ceil(self)
            }

            fn round(self) -> $ty {
                <$ty>::round(self)
            }

            fn sqrt(self) -> $ty {
                <$ty>::sqrt(self)
            }

            fn powf(self, n: $ty) -> $ty {
                libm::pow(self as f64, n as f64) as $ty
            }

            fn log2(self) -> $ty {
                libm::log2(self as f64) as $ty
            }

            fn exp2(self) -> $ty {
                libm::exp2(self as f64) as $ty
            }
        }
    )*};
}

float_impls! { f32 f64 }
