//! Items inside functions, shadowed names, nested modules with `use super::*`, and glob imports of enums
mod outer {
    pub const N: i32 = 1;
    pub mod inner { use super::*; pub fn n() -> i32 { N + 1 } #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)] pub enum Kind { #[default] A, B(u8) } }
}
use outer::inner::Kind::{self, *};
fn main() {
    #[derive(Debug, Default, Clone, PartialEq)]
    struct Local { a: Option<Box<Local>>, n: i32, t: (u8, f32) }
    fn helper(n: i32) -> Local { Local { n, ..Local::default() } }
    let x = 5;
    let x = x + outer::inner::n();
    println!("{:?} {:?} {}", helper(x), Kind::default(), A < B(3));
    println!("{:?}", { let mut it = helper(1); it.a = Some(Box::new(helper(2))); it.clone() == it });
}
