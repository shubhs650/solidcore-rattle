// Modified from spade 2.15.1 (MIT OR Apache-2.0). See support/spade/README.md.
#![allow(missing_docs)]
use crate::Point2;
use rand::{
    distr::{Distribution, Uniform},
    SeedableRng,
};

/// What a test returns that can fail in several ways.
pub type TestResult = Result<(), std::boxed::Box<dyn std::error::Error>>;

pub const SEED: &[u8; 32] = b"wPYxAkIiHcEmSBAxQFoXFrpYToCe1B71";
pub const SEED2: &[u8; 32] = b"14LzG37Y9EHTcmLW8vBDqWwtYsCeVVyF";

use alloc::vec::Vec;

pub fn random_points_in_range(range: f64, size: usize, seed: &[u8; 32]) -> Vec<Point2<f64>> {
    let mut rng = rand::rngs::StdRng::from_seed(*seed);
    let range = Uniform::new(-range, range).unwrap();
    let mut points = Vec::with_capacity(size);
    for _ in 0..size {
        let x = range.sample(&mut rng);
        let y = range.sample(&mut rng);
        points.push(Point2::new(x, y));
    }
    points
}

pub fn random_points_with_seed(size: usize, seed: &[u8; 32]) -> Vec<Point2<f64>> {
    random_points_in_range(1.0, size, seed)
}

/// The part of the crate `rand` that the tests use. Its numbers aren't those of `rand` for the same seed.
pub mod rand {
    /// A generator of random numbers: xoshiro256++ by David Blackman and Sebastiano Vigna, in the public domain.
    pub trait Rng {
        fn next_u64(&mut self) -> u64;

        fn fill_bytes(&mut self, bytes: &mut [u8]) {
            for part in bytes.chunks_mut(8) {
                let number = self.next_u64().to_le_bytes();
                part.copy_from_slice(&number[..part.len()]);
            }
        }

        fn random<T: Standard>(&mut self) -> T {
            T::of(self.next_u64())
        }

        fn random_bool(&mut self, p: f64) -> bool {
            f64::of(self.next_u64()) < p
        }
    }

    pub trait Standard {
        fn of(bits: u64) -> Self;
    }

    impl Standard for bool {
        fn of(bits: u64) -> bool {
            bits >> 63 == 1
        }
    }

    impl Standard for f64 {
        fn of(bits: u64) -> f64 {
            (bits >> 11) as f64 / 9_007_199_254_740_992.0
        }
    }

    pub trait SeedableRng: Sized {
        fn from_seed(seed: [u8; 32]) -> Self;
    }

    pub mod rngs {
        pub struct StdRng {
            state: [u64; 4],
        }

        impl super::SeedableRng for StdRng {
            fn from_seed(seed: [u8; 32]) -> StdRng {
                let mut state = [0; 4];
                for (at, byte) in seed.iter().enumerate() {
                    state[at / 8] |= u64::from(*byte) << (8 * (at % 8));
                }
                StdRng { state }
            }
        }

        impl super::Rng for StdRng {
            fn next_u64(&mut self) -> u64 {
                let [a, b, c, d] = &mut self.state;
                let result = a.wrapping_add(*d).rotate_left(23).wrapping_add(*a);
                let shifted = *b << 17;
                *c ^= *a;
                *d ^= *b;
                *b ^= *c;
                *a ^= *d;
                *c ^= shifted;
                *d = d.rotate_left(45);
                result
            }
        }
    }

    pub mod distr {
        use super::{Rng, Standard};

        pub trait Distribution<T> {
            fn sample<R: Rng>(&self, rng: &mut R) -> T;
        }

        pub struct Uniform<T> {
            low: T,
            high: T,
        }

        impl<T: PartialOrd> Uniform<T> {
            pub fn new(low: T, high: T) -> Result<Uniform<T>, std::string::String> {
                if low < high {
                    Ok(Uniform { low, high })
                } else {
                    Err(std::string::String::from("empty range"))
                }
            }
        }

        impl Distribution<f64> for Uniform<f64> {
            fn sample<R: Rng>(&self, rng: &mut R) -> f64 {
                self.low + (self.high - self.low) * f64::of(rng.next_u64())
            }
        }

        impl Distribution<f32> for Uniform<f32> {
            fn sample<R: Rng>(&self, rng: &mut R) -> f32 {
                self.low + (self.high - self.low) * (f64::of(rng.next_u64()) as f32)
            }
        }

        impl Distribution<i64> for Uniform<i64> {
            fn sample<R: Rng>(&self, rng: &mut R) -> i64 {
                self.low + (rng.next_u64() % (self.high - self.low) as u64) as i64
            }
        }

        impl Distribution<usize> for Uniform<usize> {
            fn sample<R: Rng>(&self, rng: &mut R) -> usize {
                self.low + (rng.next_u64() % (self.high - self.low) as u64) as usize
            }
        }
    }

    pub mod seq {
        use super::Rng;

        pub trait SliceRandom {
            fn shuffle<R: Rng>(&mut self, rng: &mut R);
        }

        impl<T> SliceRandom for [T] {
            fn shuffle<R: Rng>(&mut self, rng: &mut R) {
                for at in (1..self.len()).rev() {
                    self.swap(at, (rng.next_u64() % (at as u64 + 1)) as usize);
                }
            }
        }

        pub trait IndexedRandom<T> {
            fn choose<R: Rng>(&self, rng: &mut R) -> Option<&T>;
        }

        impl<T> IndexedRandom<T> for [T] {
            fn choose<R: Rng>(&self, rng: &mut R) -> Option<&T> {
                if self.is_empty() {
                    return None;
                }
                self.get((rng.next_u64() % self.len() as u64) as usize)
            }
        }
    }
}

/// The checks of the crate `approx` that the tests use, with its default limits.
pub mod approx {
    pub fn is_ulps_eq(a: f64, b: f64, epsilon: f64) -> bool {
        let is_near = (a - b).abs() <= epsilon;
        is_near || (a.is_sign_negative() == b.is_sign_negative() && a.to_bits().abs_diff(b.to_bits()) <= 4)
    }

    pub fn is_relative_eq(a: f64, b: f64) -> bool {
        let distance = (a - b).abs();
        a == b || distance <= f64::EPSILON || distance <= a.abs().max(b.abs()) * f64::EPSILON
    }

    macro_rules! assert_ulps_eq {
        ($a:expr, $b:expr) => {
            $crate::test_utilities::approx::assert_ulps_eq!($a, $b, epsilon = f64::EPSILON)
        };
        ($a:expr, $b:expr, epsilon = $epsilon:expr) => {{
            let (a, b) = ($a, $b);
            assert!($crate::test_utilities::approx::is_ulps_eq(a, b, $epsilon), "{a:?} is not near {b:?}");
        }};
    }

    macro_rules! assert_relative_eq {
        ($a:expr, $b:expr) => {{
            let (a, b) = ($a, $b);
            assert!($crate::test_utilities::approx::is_relative_eq(a, b), "{a:?} is not near {b:?}");
        }};
    }

    macro_rules! assert_abs_diff_eq {
        ($a:expr, $b:expr, epsilon = $epsilon:expr) => {{
            let (a, b) = ($a, $b);
            assert!((a - b).abs() <= $epsilon, "{a:?} is not near {b:?}");
        }};
    }

    pub(crate) use {assert_abs_diff_eq, assert_relative_eq, assert_ulps_eq};
}
