//! A trait of one's own for `str` and `[T]`, used through a bound with `?Sized`
trait Measure { fn measure(&self) -> usize; }
impl Measure for str { fn measure(&self) -> usize { self.len() } }
impl<T> Measure for [T] { fn measure(&self) -> usize { self.len() * 2 } }
fn of<M: ?Sized + Measure>(it: &M) -> usize { it.measure() }
fn main() {
    println!("{} {}", of("abc"), of(&[1, 2, 3][..]));
}
