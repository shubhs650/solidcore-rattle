//! `OnceLock` and `LazyLock` in statics
use std::sync::{LazyLock, OnceLock};
static TABLE: OnceLock<Vec<f64>> = OnceLock::new();
static LAZY: LazyLock<String> = LazyLock::new(|| {
    println!("made once");
    "lazy".to_owned()
});
fn table() -> &'static [f64] {
    TABLE.get_or_init(|| (0..4).map(|i| f64::from(i) * 0.5).collect())
}
fn main() {
    println!("{:?} {:?}", table(), TABLE.get().map(Vec::len));
    println!("{} {}", *LAZY, LAZY.len());
    println!("{:?}", TABLE.set(Vec::new()).is_err());
}
