//! `dyn` traits: boxed, borrowed, with generic callers, supertraits, upcasts and `Any`
use std::any::Any;
use std::fmt::Debug;
use std::rc::Rc;
trait Shape: Debug {
    fn area(&self) -> f64;
    fn name(&self) -> String {
        format!("{self:?}")
    }
    fn as_any(&self) -> &dyn Any;
}
#[derive(Debug)]
struct Square(f64);
#[derive(Debug)]
struct Disc(f64);
impl Shape for Square {
    fn area(&self) -> f64 {
        self.0 * self.0
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
impl Shape for Disc {
    fn area(&self) -> f64 {
        self.0 * self.0 * std::f64::consts::PI
    }
    fn name(&self) -> String {
        "disc".into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn total(shapes: &[Box<dyn Shape>]) -> f64 {
    shapes.iter().map(|shape| shape.area()).sum()
}
fn twice(f: &dyn Fn(f64) -> f64, x: f64) -> f64 {
    f(f(x))
}
fn count(f: &mut dyn FnMut() -> bool) -> u32 {
    let mut count = 0;
    while f() {
        count += 1;
    }
    count
}
fn main() {
    let shapes: Vec<Box<dyn Shape>> = vec![Box::new(Square(2.0)), Box::new(Disc(1.0))];
    println!("{} {:?}", total(&shapes), shapes);
    for shape in &shapes {
        println!("{} {}", shape.name(), shape.as_any().downcast_ref::<Square>().is_some());
    }
    let debug: &dyn Debug = &*shapes[0];
    println!("{debug:?}");
    println!("{}", twice(&|x| x * 3.0, 1.0));
    let mut left = 3;
    println!("{}", count(&mut || { left -= 1; left > 0 }));
    let shared: Rc<dyn Shape> = Rc::new(Square(3.0));
    println!("{} {}", shared.area(), Rc::strong_count(&shared));
    let makers: [(&str, fn(f64) -> Box<dyn Shape>); 2] = [("a", |x| Box::new(Square(x))), ("b", |x| Box::new(Disc(x)))];
    println!("{:?}", makers.iter().map(|(name, make)| (*name, make(1.0).name())).collect::<Vec<_>>());
}
