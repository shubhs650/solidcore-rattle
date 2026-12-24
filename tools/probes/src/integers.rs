//! Wrapping, checked and wide integer operations
use std::hint::black_box as b;
use std::num::{NonZeroU32, Wrapping};
fn main() {
    println!("{:?} {:?} {:?}", b(200u8).checked_add(100), b(200u8).wrapping_add(100), b(200u8).saturating_add(100));
    println!("{:?} {:?}", b(i32::MIN).overflowing_neg(), b(i32::MIN).unsigned_abs());
    println!("{} {}", b(u64::MAX) as u128 * b(u64::MAX) as u128, (b(-7i128) << 70) / 3);
    println!("{} {} {}", b(-7i32).div_euclid(2), b(-7i32).rem_euclid(2), b(7u32).div_ceil(2));
    println!("{} {} {}", b(40u64).leading_zeros(), b(40u64).trailing_zeros(), b(255u16).count_ones());
    println!("{} {:?}", b(10u32).pow(9), b(10u32).checked_pow(10));
    println!("{:?} {:?}", u8::try_from(b(300i32)).is_err(), usize::try_from(b(-1i64)).is_err());
    println!("{:?} {}", NonZeroU32::new(0), Wrapping(250u8) + Wrapping(10));
    println!("{:?} {:?}", "ff".parse::<u8>().is_err(), u32::from_str_radix("ff", 16));
    println!("{:?} {}", b(1234u32).to_be_bytes(), u16::from_le_bytes([1, 2]));
    println!("{} {} {}", b(9u64).isqrt(), b(10u8).abs_diff(12), b(5i32).signum());
}
