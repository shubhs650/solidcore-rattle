//! `powi`, whose order of multiplications Rust leaves open
use std::hint::black_box as b;
fn main() {
    let mut hash = 0u64;
    for n in -20..=20 {
        for i in 0..200 {
            let x = 0.37 + f64::from(i) * 0.0173;
            hash = hash.wrapping_mul(31).wrapping_add(b(x).powi(b(n)).to_bits());
        }
        println!("{n} {hash:016x}");
    }
    let x = b(1.1f64);
    println!("{:016x} {:016x} {:016x} {:016x}", x.powi(2).to_bits(), x.powi(3).to_bits(), x.powi(4).to_bits(), x.powi(5).to_bits());
}
