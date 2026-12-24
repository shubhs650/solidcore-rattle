//! `std::panic::set_hook`, and what a panic writes
fn main() {
    std::panic::set_hook(Box::new(|info| println!("hook: {}", info.payload().is::<&str>())));
    let list: Vec<u32> = Vec::new();
    println!("{:?}", list.first().copied().unwrap_or_default());
    panic!("over");
}
