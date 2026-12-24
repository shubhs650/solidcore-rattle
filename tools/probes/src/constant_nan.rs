//! The sign of a NaN that the compiler computes
fn main() {
    println!("{:016x}", (f64::INFINITY - f64::INFINITY).to_bits());
}
