//! When values are dropped: order in a scope, temporaries, partial moves, `mem::take`
struct Loud(&'static str);
impl Drop for Loud {
    fn drop(&mut self) {
        println!("drop {}", self.0);
    }
}
impl Loud {
    fn size(&self) -> usize {
        self.0.len()
    }
}
struct Both { a: Loud, b: Loud }
fn main() {
    let _first = Loud("first");
    let _ = Loud("ignored");
    let both = Both { a: Loud("a"), b: Loud("b") };
    let moved = both.a;
    println!("{}", Loud("temporary").size());
    match Loud("scrutinee").size() { n => println!("{n}") }
    if Loud("condition").size() > 3 { println!("then"); }
    let mut list = vec![Loud("x"), Loud("y")];
    let taken = std::mem::take(&mut list);
    println!("{} {}", list.len(), taken.len());
    drop(moved);
    let _again = Loud("second");
    let _b = both.b;
    println!("end");
}
