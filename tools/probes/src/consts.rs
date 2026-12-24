//! Constants: `const fn`, tables that are computed, statics with inner mutability, `const` blocks
use std::sync::atomic::{AtomicU32, Ordering};
const fn squares<const N: usize>() -> [u64; N] {
    let mut table = [0; N];
    let mut i = 0;
    while i < N {
        table[i] = (i * i) as u64;
        i += 1;
    }
    table
}
const TABLE: [u64; 10] = squares::<10>();
static CALLS: AtomicU32 = AtomicU32::new(0);
static NAMES: &[(&str, fn(f64) -> f64)] = &[("half", |x| x / 2.0), ("floor", f64::floor)];
const TINY: f64 = f64::from_bits(0x3ca0_0000_0000_0000) * 4.0;
const SPAN: [f64; 2] = [-1.0 / 3.0, 1.0 / 3.0];
fn main() {
    CALLS.fetch_add(2, Ordering::SeqCst);
    println!("{:?} {}", TABLE, CALLS.load(Ordering::SeqCst));
    println!("{:?} {TINY:e} {SPAN:?}", NAMES.iter().map(|(name, f)| (*name, f(5.0))).collect::<Vec<_>>());
    println!("{}", const { usize::MAX.count_ones() });
}
