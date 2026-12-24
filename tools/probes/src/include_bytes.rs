//! `include_bytes!`
static BYTES: &[u8] = include_bytes!("include_bytes.rs");
fn main() {
    println!("{}", BYTES.len());
}
