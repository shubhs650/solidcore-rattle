//! `std`'s own `sin`, `exp` and so on, which solidcore calls through `det` and not directly
use std::hint::black_box as b;
fn main() {
    let functions: [(&str, fn(f64) -> f64); 8] = [
        ("sin", f64::sin), ("cos", f64::cos), ("tan", f64::tan), ("exp", f64::exp),
        ("ln", f64::ln), ("atan", f64::atan), ("cbrt", f64::cbrt), ("sinh", f64::sinh),
    ];
    for (name, function) in functions {
        let mut hash = 0u64;
        for i in 1..5000 {
            hash = hash.wrapping_mul(31).wrapping_add(function(b(f64::from(i) * 0.00317)).to_bits());
        }
        println!("{name} {hash:016x}");
    }
}
