//! `macro_rules!` with repetition, recursion, hygiene, and items from a macro
macro_rules! count {
    () => { 0usize };
    ($head:tt $($rest:tt)*) => { 1usize + count!($($rest)*) };
}
macro_rules! ids {
    ($($(#[$doc:meta])* $name:ident($prefix:literal);)*) => {
        $($(#[$doc])* #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(pub u32);
        impl std::fmt::Display for $name {
            fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                write!(f, concat!($prefix, "{}"), self.0)
            }
        })*
    };
}
ids! {
    /// A face
    FaceId("f");
    EdgeId("e");
}
macro_rules! largest {
    ($x:expr) => { $x };
    ($x:expr, $($rest:expr),+) => {{ let a = $x; let b = largest!($($rest),+); if a > b { a } else { b } }};
}
fn main() {
    let a = 5;
    println!("{} {} {} {}", count!(a b c d), FaceId(3), EdgeId(4), largest!(a, 9, 7));
    println!("{} {}", stringify!(a + b), concat!("x", 1, true));
    println!("{}", matches!(Some(3), Some(n) if n > 2));
    assert!(a == 5, "a is {a}");
    debug_assert_eq!(a, 5);
    println!("{:>5}|{:<5}|{:^5}|{:05}|{:#x}|{:#?}", a, a, a, a, 255, Some(1));
    println!("{0} {name} {0:?} {width:>1$}", "t", 4, name = "n", width = 2);
}
