//! `f64` operations that IEEE 754 rounds exactly, and conversions
use std::hint::black_box as b;
fn main() {
    for (x, y, z) in [(0.1, 0.2, -0.02), (1e300, 1e10, -1.0), (-7.5, 2.0, 0.5), (3.0, -0.0, 1.0)] {
        let (x, y, z): (f64, f64, f64) = (b(x), b(y), b(z));
        let all: [f64; 16] = [
            x.mul_add(y, z), x.abs().sqrt(), x % y, x.rem_euclid(3.0), x.floor(), x.ceil(), x.round(), x.trunc(),
            x.fract(), x.copysign(z), x.min(y), x.max(y), x.clamp(-1.0, 1.0), x.signum(), x.recip(), x.to_radians(),
        ];
        println!("{}", all.map(|x| format!("{:016x}", x.to_bits())).join(" "));
        println!("{} {} {} {:?}", x as i32, x as u8, x as f32, (x as i64).checked_rem(3));
    }
    println!("{:?} {:?}", 5e-324f64, f64::MAX);
    println!("{:e} {:.3} {:>10.2} {:+}", 1234.5, 2.0005, 1.005, 0.0);
    println!("{:?} {:?}", "1e-400".parse::<f64>(), "abc".parse::<f64>().is_err());
    println!("{:?}", "0.1000000000000000055511151231257827".parse::<f64>());
    println!("{:?} {:?}", 0.1f32 as f64, f64::EPSILON.next_up());
    println!("{:?} {:?}", 2.5f64.round_ties_even(), (0.5f64).total_cmp(&f64::NAN));
}
