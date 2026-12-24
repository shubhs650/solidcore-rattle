//! An overflow in a debug build
fn main() {
    println!("before");
    let x = std::hint::black_box(250u8);
    println!("{}", x + 10);
}
