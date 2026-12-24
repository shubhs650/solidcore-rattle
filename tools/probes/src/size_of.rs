//! `size_of` and `align_of` for structs and enums, which each compiler lays out in its own way
use std::mem::{align_of, size_of};
struct Mixed { _a: u8, _b: u64, _c: u16 }
enum Shape { _Line([f64; 6]), _Arc { _r: f64, _n: u32 }, _None }
fn main() {
    println!("{} {}", size_of::<Mixed>(), align_of::<Mixed>());
    println!("{} {}", size_of::<Shape>(), size_of::<Option<Shape>>());
    println!("{} {} {}", size_of::<Option<Box<u8>>>(), size_of::<Option<u32>>(), size_of::<Option<Vec<u8>>>());
    println!("{} {}", size_of::<Vec<u8>>(), size_of::<String>());
}
