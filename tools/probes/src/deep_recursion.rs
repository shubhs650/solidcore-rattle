//! A recursion 100,000 calls deep, on the main thread and on one with a stack of its own size
fn depth(n: u32) -> u32 {
    if n == 0 { 0 } else { std::hint::black_box(depth(n - 1)) + 1 }
}
fn main() {
    println!("{}", depth(10_000));
    let thread = std::thread::Builder::new().name("deep".into()).stack_size(64 << 20).spawn(|| depth(100_000));
    println!("{:?}", thread.unwrap().join().unwrap());
}
