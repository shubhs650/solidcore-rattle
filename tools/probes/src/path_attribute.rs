//! `#[path]` on a module, whose own modules are then looked for beside its file
#[path = "path_attribute/part/first.rs"]
mod renamed;
fn main() {
    println!("{}", renamed::name());
}
