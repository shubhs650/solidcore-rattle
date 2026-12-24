//! `catch_unwind` around a panic
fn main() {
    println!("{:?}", std::panic::catch_unwind(|| 5).is_ok());
    let caught = std::panic::catch_unwind(|| -> u32 { panic!("inside") });
    println!("caught: {}", caught.is_err());
}
