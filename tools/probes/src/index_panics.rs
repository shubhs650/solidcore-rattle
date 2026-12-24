//! An index out of range, in a safe function
fn main() {
    let list = vec![1, 2, 3];
    println!("before");
    println!("{}", list[std::hint::black_box(3)]);
}
