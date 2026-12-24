//! The order in which a `HashMap` with the default hasher gives its entries, twice in a program
use std::collections::HashMap;
fn main() {
    let first: HashMap<u32, u32> = (0..50).map(|i| (i, i)).collect();
    let second: HashMap<u32, u32> = (0..50).map(|i| (i, i)).collect();
    println!("{}", first.len());
    println!("same order twice: {}", first.keys().eq(second.keys()));
}
