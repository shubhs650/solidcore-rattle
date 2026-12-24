//! `{:?}` of `PhantomData`
fn main() {
    println!("{:?}", std::marker::PhantomData::<u8>);
}
